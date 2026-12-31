//! The Bluetooth LE link.

use std::pin::Pin;
use std::time::Duration;

use async_trait::async_trait;
use btleplug::api::{
    Central, CentralEvent, CharPropFlags, Characteristic, Manager as _, Peripheral as _,
    ScanFilter, WriteType,
};
use btleplug::platform::{Adapter, Manager, Peripheral};
use futures::{Stream, StreamExt};
use tokio::time::{Instant, sleep, timeout};
use uuid::{Uuid, uuid};

use crate::protocol::ADVERTISED_NAME;
use crate::transport::{LinkError, Transport};

/// Commands go out here, and replies come back as notifications.
const SERIAL: Uuid = uuid!("0000ffe1-0000-1000-8000-00805f9b34fb");
/// A second notifying characteristic. Listening to it is optional.
const VENDOR: Uuid = uuid!("02f00000-0000-0000-0000-00000000ff02");

const CONNECT_ATTEMPTS: u32 = 5;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(20);
const SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(6);
/// A command sent the moment notifications are on can lose its reply.
const SUBSCRIBE_SETTLE: Duration = Duration::from_millis(400);

/// A Bluetooth device seen during a scan.
#[derive(Debug, Clone)]
pub struct Seen {
    /// What to pass as the device: an address, or on macOS a system-made id.
    pub id: String,
    pub name: Option<String>,
    pub rssi: Option<i16>,
}

impl Seen {
    pub fn is_turntable(&self) -> bool {
        self.matches(ADVERTISED_NAME)
    }

    fn matches(&self, wanted: &str) -> bool {
        self.id.eq_ignore_ascii_case(wanted)
            || self.name.as_deref().is_some_and(|name| name.trim().eq_ignore_ascii_case(wanted))
    }
}

async fn adapter() -> Result<Adapter, LinkError> {
    Manager::new()
        .await?
        .adapters()
        .await?
        .into_iter()
        .next()
        .ok_or_else(|| LinkError::Other("this computer has no Bluetooth adapter".into()))
}

async fn describe(peripheral: &Peripheral) -> Result<Seen, LinkError> {
    let properties = peripheral.properties().await?.unwrap_or_default();
    // macOS hides real addresses and hands out its own ids instead.
    let id = if cfg!(target_vendor = "apple") {
        peripheral.id().to_string()
    } else {
        peripheral.address().to_string()
    };
    Ok(Seen { id, name: properties.local_name, rssi: properties.rssi })
}

/// List every device heard within `duration`, strongest first.
pub async fn scan(duration: Duration) -> Result<Vec<Seen>, LinkError> {
    let adapter = adapter().await?;
    adapter.start_scan(ScanFilter::default()).await?;
    sleep(duration).await;
    let mut seen = Vec::new();
    for peripheral in adapter.peripherals().await? {
        seen.push(describe(&peripheral).await?);
    }
    adapter.stop_scan().await?;
    seen.sort_by_key(|device| std::cmp::Reverse(device.rssi));
    Ok(seen)
}

type Events = Pin<Box<dyn Stream<Item = Option<String>> + Send>>;

struct Link {
    peripheral: Peripheral,
    serial: Characteristic,
    write_type: WriteType,
    /// Text from the table, or `None` when it disconnects.
    events: Events,
}

pub struct BleTransport {
    device: String,
    scan_timeout: Duration,
    link: Option<Link>,
}

impl BleTransport {
    /// `device` is a name, an address or an id from [`scan`].
    pub fn new(device: impl Into<String>, scan_timeout: Duration) -> Self {
        Self { device: device.into(), scan_timeout, link: None }
    }

    async fn find(&mut self, adapter: &Adapter) -> Result<Peripheral, LinkError> {
        // No service filter: the table advertises FFE1, not the service it offers.
        adapter.start_scan(ScanFilter::default()).await?;
        let deadline = Instant::now() + self.scan_timeout;
        let mut found = None;
        while found.is_none() && Instant::now() < deadline {
            sleep(Duration::from_millis(250)).await;
            for peripheral in adapter.peripherals().await? {
                if describe(&peripheral).await?.matches(&self.device) {
                    found = Some(peripheral);
                    break;
                }
            }
        }
        adapter.stop_scan().await?;
        found.ok_or_else(|| {
            LinkError::NotFound(format!(
                "nothing called {} answered. Is it on, and is every other app that uses it closed?",
                self.device
            ))
        })
    }

    async fn try_connect(&mut self, adapter: &Adapter) -> Result<Link, LinkError> {
        let peripheral = self.find(adapter).await?;
        let link = async {
            timeout(CONNECT_TIMEOUT, peripheral.connect())
                .await
                .map_err(|_| LinkError::Other("connecting took too long".into()))??;
            peripheral.discover_services().await?;
            open_channel(adapter, &peripheral).await
        }
        .await;
        if link.is_err() {
            // The table takes one connection at a time, so never leave one half open.
            let _ = peripheral.disconnect().await;
        }
        link
    }
}

async fn open_channel(adapter: &Adapter, peripheral: &Peripheral) -> Result<Link, LinkError> {
    let characteristics = peripheral.characteristics();
    let find = |uuid| characteristics.iter().find(|c| c.uuid == uuid).cloned();
    let serial = find(SERIAL).ok_or_else(|| {
        LinkError::Other("this device has no FFE1 characteristic, so it isn't the turntable".into())
    })?;
    let write_type = if serial.properties.contains(CharPropFlags::WRITE_WITHOUT_RESPONSE) {
        WriteType::WithoutResponse
    } else {
        WriteType::WithResponse
    };

    let id = peripheral.id();
    let lost = adapter.events().await?.filter_map(move |event| {
        let gone = matches!(&event, CentralEvent::DeviceDisconnected(other) if *other == id);
        std::future::ready(gone.then_some(None))
    });
    let text = peripheral
        .notifications()
        .await?
        .map(|notification| Some(String::from_utf8_lossy(&notification.value).into_owned()));
    let events: Events = Box::pin(futures::stream::select(text, lost));

    timeout(SUBSCRIBE_TIMEOUT, peripheral.subscribe(&serial))
        .await
        .map_err(|_| LinkError::Other("the table didn't accept notifications in time".into()))??;
    if let Some(vendor) = find(VENDOR) {
        let _ = timeout(SUBSCRIBE_TIMEOUT, peripheral.subscribe(&vendor)).await;
    }
    sleep(SUBSCRIBE_SETTLE).await;
    Ok(Link { peripheral: peripheral.clone(), serial, write_type, events })
}

#[async_trait]
impl Transport for BleTransport {
    async fn connect(&mut self) -> Result<(), LinkError> {
        let adapter = adapter().await?;
        let mut attempt = 1;
        loop {
            match self.try_connect(&adapter).await {
                Ok(link) => {
                    self.link = Some(link);
                    return Ok(());
                }
                // A full scan already gave it every chance to show up.
                Err(error @ LinkError::NotFound(_)) => return Err(error),
                Err(error) if attempt == CONNECT_ATTEMPTS => return Err(error),
                Err(_) => attempt += 1,
            }
            sleep(Duration::from_secs(1)).await;
        }
    }

    async fn write(&mut self, frame: &str) -> Result<(), LinkError> {
        let link = self.link.as_mut().ok_or(LinkError::Dropped)?;
        // A write without response can't exceed the negotiated size. The firmware
        // joins the pieces up again at the closing `;`.
        let room = usize::from(link.peripheral.mtu()).saturating_sub(3).max(20);
        for piece in frame.as_bytes().chunks(room) {
            link.peripheral.write(&link.serial, piece, link.write_type).await?;
        }
        Ok(())
    }

    async fn read(&mut self) -> Result<String, LinkError> {
        let link = self.link.as_mut().ok_or(LinkError::Dropped)?;
        match link.events.next().await.flatten() {
            Some(text) => Ok(text),
            None => {
                self.link = None;
                Err(LinkError::Dropped)
            }
        }
    }

    async fn disconnect(&mut self) {
        if let Some(link) = self.link.take() {
            let _ = link.peripheral.disconnect().await;
        }
    }
}

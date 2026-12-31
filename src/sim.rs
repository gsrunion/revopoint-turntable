//! A stand-in for the table that behaves the way the real one was observed to.
//!
//! It answers in raw text chunks, so the decoder is exercised too, and runs on
//! tokio's clock, so tests can skip through the waits.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use async_trait::async_trait;
use tokio::time::{Instant, sleep_until};

use crate::protocol::{self as proto};
use crate::transport::{LinkError, Transport};

const REPLY_DELAY: Duration = Duration::from_millis(30);
const TILT_RATE: f64 = 8.8;

/// Ways to misbehave. All off by default, except those seen on every run.
#[derive(Debug, Clone, Default)]
pub struct Faults {
    /// Ignore this many commands after each connect.
    pub deaf_commands: u32,
    /// Answer nothing at all on the first links.
    pub deaf_links: u32,
    /// Put a late tilt answer in the same chunk, ahead of every heading.
    pub glued_replies: bool,
    /// Drop the link when this many commands have arrived.
    pub drop_after: Option<usize>,
    /// Turn this far short of what was asked.
    pub short_by: f64,
}

/// A move at constant speed.
#[derive(Debug, Clone, Copy)]
struct Motion {
    from: f64,
    to: f64,
    rate: f64,
    start: Instant,
}

impl Motion {
    fn still(at: f64) -> Self {
        Self { from: at, to: at, rate: 1.0, start: Instant::now() }
    }

    fn at(&self, now: Instant) -> f64 {
        let travelled = self.rate * (now - self.start).as_secs_f64();
        let distance = self.to - self.from;
        self.from + distance.signum() * travelled.min(distance.abs())
    }
}

#[derive(Debug)]
struct State {
    faults: Faults,
    connected: bool,
    links: u32,
    heard_on_link: u32,
    turn_s: f64,
    rotation: Motion,
    tilt: Motion,
    readings: u32,
    chunks: VecDeque<(Instant, String)>,
    log: Vec<String>,
}

/// Clones share one table, so a test can keep a handle to inspect it.
#[derive(Debug, Clone)]
pub struct SimTable(Arc<Mutex<State>>);

impl Default for SimTable {
    fn default() -> Self {
        Self::new(Faults::default())
    }
}

impl SimTable {
    pub fn new(faults: Faults) -> Self {
        Self(Arc::new(Mutex::new(State {
            faults,
            connected: false,
            links: 0,
            heard_on_link: 0,
            turn_s: 35.0,
            rotation: Motion::still(0.0),
            tilt: Motion::still(0.0),
            readings: 0,
            chunks: VecDeque::new(),
            log: Vec::new(),
        })))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().expect("no simulator code panics while holding the lock")
    }

    /// Every command received so far.
    pub fn log(&self) -> Vec<String> {
        self.state().log.clone()
    }

    /// Total platter travel, not wrapped.
    pub fn rotation(&self) -> f64 {
        self.state().rotation.at(Instant::now())
    }

    pub fn tilt(&self) -> f64 {
        self.state().tilt.at(Instant::now())
    }

    /// Put the table at an angle this session doesn't know about.
    pub fn set_tilt(&self, degrees: f64) {
        self.state().tilt = Motion::still(degrees);
    }

    pub fn links(&self) -> u32 {
        self.state().links
    }

    pub fn is_connected(&self) -> bool {
        self.state().connected
    }
}

impl State {
    fn respond(&mut self, frame: &str) -> String {
        let now = Instant::now();
        let (rotation, tilt) = (self.rotation.at(now), self.tilt.at(now));
        let turning = rotation != self.rotation.to;
        let argument =
            |prefix: &str| frame.strip_prefix(prefix)?.strip_suffix(';')?.parse::<f64>().ok();
        let ok = || "+OK;".to_string();

        if let Some(degrees) = argument("+CT,TURNANGLE=") {
            let to = rotation + degrees - self.faults.short_by * degrees.signum();
            self.rotation = Motion { from: rotation, to, rate: 360.0 / self.turn_s, start: now };
            return ok();
        }
        if let Some(seconds) = argument("+CT,TURNSPEED=") {
            if turning {
                return "+FAIL,ERR=004;".into();
            }
            if seconds < proto::FASTEST_TURN_S {
                return "+FAIL,ERR=007;".into();
            }
            self.turn_s = seconds;
            return ok();
        }
        if let Some(degrees) = argument("+CR,TILTVALUE=") {
            self.tilt = Motion { from: tilt, to: degrees, rate: TILT_RATE, start: now };
            return ok();
        }
        match frame {
            proto::STOP_ROTATION => self.rotation = Motion::still(rotation),
            proto::STOP_TILT => self.tilt = Motion::still(tilt),
            proto::LEVEL_TILT => {
                self.tilt = Motion { from: tilt, to: 0.0, rate: TILT_RATE, start: now };
            }
            proto::QUERY_ROTATION => {
                // The same heading comes back in different spellings.
                self.readings += 1;
                let angle = match self.readings % 3 {
                    0 => rotation % 360.0,
                    1 => rotation.rem_euclid(360.0),
                    _ => proto::normalize(rotation),
                };
                let glued = if self.faults.glued_replies { "+DATA=-30,30,0.3;" } else { "" };
                return format!("{glued}+DATA={angle:.1};");
            }
            // Does not echo a speed that was just set.
            proto::QUERY_ROTATION_SPEED => return "+DATA=17.5;".into(),
            // Stuck, whatever the tilt.
            proto::QUERY_TILT_ANGLE => return "+DATA=-30,30,0.3;".into(),
            _ => return "+FAIL,ERR=001;".into(),
        }
        ok()
    }
}

#[async_trait]
impl Transport for SimTable {
    async fn connect(&mut self) -> Result<(), LinkError> {
        let mut state = self.state();
        state.connected = true;
        state.links += 1;
        state.heard_on_link = 0;
        state.chunks.clear();
        Ok(())
    }

    async fn write(&mut self, frame: &str) -> Result<(), LinkError> {
        let mut state = self.state();
        if !state.connected {
            return Err(LinkError::Dropped);
        }
        state.log.push(frame.into());
        state.heard_on_link += 1;
        if state.faults.drop_after.is_some_and(|n| state.log.len() >= n) {
            state.connected = false;
            return Ok(());
        }
        if state.heard_on_link <= state.faults.deaf_commands
            || state.links <= state.faults.deaf_links
        {
            return Ok(());
        }
        let reply = state.respond(frame);
        // Split each reply in two to keep the decoder honest.
        let (head, tail) = reply.split_at(reply.len() / 2);
        let due = Instant::now() + REPLY_DELAY;
        state.chunks.push_back((due, head.into()));
        state.chunks.push_back((due, tail.into()));
        Ok(())
    }

    async fn read(&mut self) -> Result<String, LinkError> {
        let due = {
            let state = self.state();
            if !state.connected {
                return Err(LinkError::Dropped);
            }
            state.chunks.front().map(|(due, _)| *due)
        };
        match due {
            Some(due) => sleep_until(due).await,
            // Only a write, which needs this borrow back, can change anything.
            None => std::future::pending().await,
        }
        Ok(self.state().chunks.pop_front().map(|(_, chunk)| chunk).unwrap_or_default())
    }

    async fn disconnect(&mut self) {
        self.state().connected = false;
    }
}

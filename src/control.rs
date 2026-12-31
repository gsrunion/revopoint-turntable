//! The control layer shared by the web page and the window.
//!
//! One task owns the [`Table`]. Control surfaces send it [`Action`]s over a
//! channel and read [`Status`] snapshots, so two surfaces can't fight over the
//! link, and a slow move never blocks whoever is just watching.
//!
//! The STOP button works differently from the rest: it presses the
//! [`StopSwitch`] the table watches, so it interrupts a move that is already
//! under way instead of queueing behind it.
//!
//! The actor runs on its own thread, on a current-thread runtime inside a
//! [`tokio::task::LocalSet`]. Its futures then never have to be `Send`, which
//! matters: nested deeply enough, the compiler can't prove the table's futures
//! `Send` however plainly `Send` every part is, and a `tokio::spawn` would
//! reject them for that reason alone.

use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::Serialize;
use tokio::process::Command as Process;
use tokio::sync::mpsc;

use crate::ble::BleTransport;
use crate::sim::SimTable;
use crate::sweep::{Pose, Sweep};
use crate::table::{StopSwitch, Table, TableError, Tuning};
use crate::transport::Transport;

/// How to reach the table, and with what timings.
#[derive(Debug, Clone)]
pub struct Options {
    pub device: String,
    pub simulate: bool,
    pub tuning: Tuning,
    pub scan_time: Duration,
    pub verbose: bool,
}

/// One request from a control surface. The actor runs them one at a time.
#[derive(Debug, Clone)]
pub enum Action {
    Rotate {
        degrees: f64,
    },
    Tilt {
        degrees: f64,
    },
    Level,
    /// Stop both axes where they are. Also reachable as `Controller::halt`,
    /// which works mid-move.
    Halt,
    SetTurnS {
        seconds: f64,
    },
    Sweep(SweepRequest),
    /// Ask the table for its heading again.
    Refresh,
    /// Drop the link; the next command reconnects.
    Reconnect,
}

/// A sweep to run, mirroring the CLI's `sweep` options.
#[derive(Debug, Clone)]
pub struct SweepRequest {
    pub stops: u32,
    pub tilts: Vec<f64>,
    pub dwell: Duration,
    /// Shell command run at each stop, as the CLI's `--exec`.
    pub exec: Option<String>,
}

impl SweepRequest {
    /// Reject what the CLI would reject, before the table starts moving.
    pub fn check(&self, tilt_limit_deg: f64) -> Result<(), String> {
        if !(1..=3600).contains(&self.stops) {
            return Err("stops must be between 1 and 3600".into());
        }
        if self.tilts.is_empty() {
            return Err("give at least one tilt".into());
        }
        for &tilt in &self.tilts {
            if !(-tilt_limit_deg..=tilt_limit_deg).contains(&tilt) {
                return Err(format!("{tilt} is outside the tilt limit of {tilt_limit_deg}"));
            }
        }
        Ok(())
    }
}

/// What the surfaces show. The actor owns it; readers take short locks.
#[derive(Debug, Clone, Serialize)]
pub struct Status {
    pub connected: bool,
    pub simulate: bool,
    pub device: String,
    pub turn_s: f64,
    pub tilt_limit_deg: f64,
    pub heading: Option<f64>,
    /// The tilt the software believes the table is at, if it knows.
    pub tilt: Option<f64>,
    /// What the table is doing right now, if anything.
    pub busy: Option<String>,
    pub sweep: Option<SweepProgress>,
    pub error: Option<String>,
    pub log: Vec<LogLine>,
}

#[derive(Debug, Clone, Serialize)]
pub struct SweepProgress {
    pub index: u32,
    pub total: u32,
    pub tilt_deg: f64,
    pub rotation_deg: f64,
    pub heading_deg: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct LogLine {
    /// Seconds since the epoch, for the web page to format.
    pub at: u64,
    pub text: String,
}

const LOG_LIMIT: usize = 200;

/// A move's failure: either the table's own, or a failed `--exec` command.
#[derive(Debug, thiserror::Error)]
enum MoveError {
    #[error(transparent)]
    Table(#[from] TableError),
    #[error("{0}")]
    Exec(String),
}

/// One end of the shared status: short locks, no waiting.
#[derive(Clone)]
struct Sink(Arc<Mutex<Status>>);

impl Sink {
    fn edit(&self, change: impl FnOnce(&mut Status)) {
        change(&mut self.0.lock().unwrap());
    }

    fn note(&self, text: impl Into<String>) {
        let text = text.into();
        let at = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |since| since.as_secs());
        self.edit(|s| {
            s.log.push(LogLine { at, text });
            if s.log.len() > LOG_LIMIT {
                s.log.drain(..s.log.len() - LOG_LIMIT);
            }
        });
    }
}

/// The handle control surfaces hold. Cheap to clone.
#[derive(Clone)]
pub struct Controller {
    tx: mpsc::UnboundedSender<Action>,
    status: Arc<Mutex<Status>>,
    stop: StopSwitch,
}

impl Controller {
    /// Start the actor, on its own thread. Safe to call from anywhere.
    pub fn spawn(options: Options) -> Self {
        let (tx, rx) = mpsc::unbounded_channel();
        let status = Arc::new(Mutex::new(Status {
            connected: false,
            simulate: options.simulate,
            device: options.device.clone(),
            turn_s: options.tuning.turn_s,
            tilt_limit_deg: options.tuning.tilt_limit_deg,
            heading: None,
            tilt: None,
            busy: None,
            sweep: None,
            error: None,
            log: Vec::new(),
        }));
        let stop = StopSwitch::default();
        let controller = Self { tx: tx.clone(), status: status.clone(), stop: stop.clone() };
        let actor = Actor { sink: Sink(status), stop, options, table: None };
        std::thread::Builder::new()
            .name("turntable-control".into())
            .spawn(move || {
                let runtime = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .expect("can't build the control runtime");
                tokio::task::LocalSet::new().block_on(&runtime, actor.run(rx));
            })
            .expect("can't start the control thread");
        controller
    }

    pub fn status(&self) -> Status {
        self.status.lock().unwrap().clone()
    }

    pub fn send(&self, action: Action) {
        let _ = self.tx.send(action);
    }

    /// Stop now, even mid-move.
    pub fn halt(&self) {
        self.stop.press();
        self.send(Action::Halt);
    }

    /// Show a problem a surface caught before sending anything, in the same
    /// place table errors appear. Cleared by the next finished action.
    pub fn report(&self, problem: String) {
        self.status.lock().unwrap().error = Some(problem);
    }
}

/// The task that owns the table.
struct Actor {
    sink: Sink,
    stop: StopSwitch,
    options: Options,
    table: Option<Table>,
}

impl Actor {
    async fn run(mut self, mut rx: mpsc::UnboundedReceiver<Action>) {
        // Try now, so a table that isn't there shows up before the first click.
        let _ = self.ensure().await;
        while let Some(action) = rx.recv().await {
            if matches!(action, Action::Reconnect) {
                self.disconnect().await;
                self.sink.note("disconnected; the next command reconnects");
                continue;
            }
            // A press that landed between moves would stop the next one too.
            self.stop.reset();
            if self.ensure().await.is_err() {
                continue;
            }
            if let Err(error) = self.perform(action).await {
                match error {
                    MoveError::Table(TableError::Stopped) => {
                        self.stop.reset();
                        self.sink.note("stopped");
                    }
                    MoveError::Table(TableError::Link(_)) => {
                        // The link is gone; the next command will reconnect.
                        self.disconnect().await;
                        self.sink.note(error.to_string());
                    }
                    other => self.sink.note(other.to_string()),
                }
            }
            self.refresh().await;
        }
        self.disconnect().await;
    }

    /// Get a live table, connecting if needed.
    async fn ensure(&mut self) -> Result<(), ()> {
        if self.table.is_some() {
            return Ok(());
        }
        self.sink.edit(|s| s.busy = Some("connecting".into()));
        let options = self.options.clone();
        let link: Box<dyn Transport> = if options.simulate {
            Box::new(SimTable::default())
        } else {
            Box::new(BleTransport::new(options.device.clone(), options.scan_time))
        };
        let mut fresh = Table::new(link, options.tuning.clone(), self.stop.clone());
        fresh.trace = options.verbose;
        match fresh.open().await {
            Ok(()) => {
                self.sink.edit(|s| {
                    s.connected = true;
                    s.error = None;
                    s.busy = None;
                });
                self.sink.note(if options.simulate {
                    "connected to the simulated table".to_string()
                } else {
                    format!("connected to {}", options.device)
                });
                self.table = Some(fresh);
                Ok(())
            }
            Err(error) => {
                self.sink.edit(|s| {
                    s.connected = false;
                    s.error = Some(error.to_string());
                    s.busy = None;
                });
                Err(())
            }
        }
    }

    async fn perform(&mut self, action: Action) -> Result<(), MoveError> {
        match action {
            Action::Rotate { degrees } => {
                self.sink.edit(|s| s.busy = Some(format!("turning {degrees}\u{b0}")));
                let table = self.table.as_mut().expect("ensure kept one");
                let turned = table.rotate_by(degrees).await?;
                self.sink
                    .note(format!("turned {degrees}\u{b0}, heading {:.1}\u{b0}", turned.heading));
            }
            Action::Tilt { degrees } => {
                self.sink.edit(|s| s.busy = Some(format!("tilting to {degrees}\u{b0}")));
                let table = self.table.as_mut().expect("ensure kept one");
                table.tilt_to(degrees).await?;
                self.sink.note(format!("tilted to {degrees}\u{b0}, going by time"));
            }
            Action::Level => {
                self.sink.edit(|s| s.busy = Some("levelling".into()));
                let table = self.table.as_mut().expect("ensure kept one");
                table.level().await?;
                self.sink.note("level");
            }
            Action::Halt => {
                // Best effort: if the axes can't be reached there is nothing to say.
                let table = self.table.as_mut().expect("ensure kept one");
                let _ = table.halt().await;
            }
            Action::SetTurnS { seconds } => {
                let table = self.table.as_mut().expect("ensure kept one");
                table.set_turn_s(seconds).await?;
                self.sink.note(format!("a full turn now takes {seconds} s"));
            }
            Action::Sweep(request) => self.sweep(request).await?,
            Action::Refresh => {}
            Action::Reconnect => unreachable!("handled in run"),
        }
        Ok(())
    }

    async fn sweep(&mut self, request: SweepRequest) -> Result<(), MoveError> {
        let sweep =
            Sweep { stops: request.stops, tilts: request.tilts.clone(), dwell: request.dwell };
        self.sink.edit(|s| {
            s.busy = Some(format!("sweep: {} stops", sweep.total()));
            s.sweep = Some(SweepProgress {
                index: 0,
                total: sweep.total(),
                tilt_deg: 0.0,
                rotation_deg: 0.0,
                heading_deg: 0.0,
            });
        });
        let sink = self.sink.clone();
        let exec = request.exec.clone();
        let table = self.table.as_mut().expect("ensure kept one");
        let outcome = sweep
            .run(table, async |pose: &Pose| -> Result<(), MoveError> {
                sink.edit(|s| {
                    s.sweep = Some(SweepProgress {
                        index: pose.index,
                        total: pose.total,
                        tilt_deg: pose.tilt_deg,
                        rotation_deg: pose.rotation_deg,
                        heading_deg: pose.heading_deg,
                    });
                });
                sink.note(format!(
                    "stop {}/{}  tilt {}\u{b0}  heading {:.1}\u{b0}",
                    pose.index, pose.total, pose.tilt_deg, pose.heading_deg
                ));
                if let Some(command) = &exec {
                    run_hook(command.clone(), pose.clone()).await.map_err(MoveError::Exec)?;
                }
                Ok(())
            })
            .await;
        self.sink.edit(|s| s.sweep = None);
        let summary = outcome?;
        self.sink.note(format!(
            "sweep done: {} stops, closing error {:.2}\u{b0}",
            summary.poses, summary.closing_error_deg
        ));
        Ok(())
    }

    /// Read the table's idle state into the status after every action.
    async fn refresh(&mut self) {
        let Some(table) = self.table.as_mut() else { return };
        let heading = table.heading().await.ok();
        let tilt = table.tilt();
        let turn_s = table.tuning().turn_s;
        self.sink.edit(|s| {
            s.heading = heading.or(s.heading);
            s.tilt = tilt;
            s.turn_s = turn_s;
            s.busy = None;
            s.error = None;
        });
    }

    async fn disconnect(&mut self) {
        if let Some(table) = self.table.as_mut() {
            table.close().await;
        }
        self.table = None;
        self.sink.edit(|s| s.disconnected());
    }
}

impl Status {
    fn disconnected(&mut self) {
        self.connected = false;
        self.busy = None;
        self.sweep = None;
    }
}

/// Run the per-stop command with the same variables the CLI gives it.
async fn run_hook(command: String, pose: Pose) -> Result<(), String> {
    let (shell, flag) = if cfg!(windows) { ("cmd", "/C") } else { ("sh", "-c") };
    let status = Process::new(shell)
        .args([flag, command.as_str()])
        .env("TABLE_INDEX", pose.index.to_string())
        .env("TABLE_TOTAL", pose.total.to_string())
        .env("TABLE_TILT", pose.tilt_deg.to_string())
        .env("TABLE_ROTATION", format!("{:.4}", pose.rotation_deg))
        .env("TABLE_HEADING", format!("{:.1}", pose.heading_deg))
        .kill_on_drop(true)
        .status()
        .await
        .map_err(|error| format!("can't start the command: {error}"))?;
    if !status.success() {
        return Err(format!("the command failed at stop {} ({status})", pose.index));
    }
    Ok(())
}

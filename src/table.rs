//! Motion on top of the wire protocol: the rules that make the table dependable.
//!
//! - The first command after connecting may go unanswered, so contact starts with
//!   `STOP`, retried, then a fresh link.
//! - A turn sends no "done" message, so the heading is polled until it holds still.
//! - Tilt has no trusted readback and no speed control, so it moves in small steps
//!   with timed waits, and the software remembers where it is.

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

use futures::FutureExt;
use tokio::sync::watch;
use tokio::time::{Instant, sleep, timeout_at};

use crate::protocol::{self as proto, Decoder, Reply};
use crate::transport::{LinkError, Transport};

#[derive(Debug, thiserror::Error)]
pub enum TableError {
    #[error(transparent)]
    Link(#[from] LinkError),
    #[error("the table did not answer {0}")]
    Silent(String),
    #[error("the table rejected {frame} with error {code}{}", explain(code))]
    Rejected { frame: String, code: String },
    #[error("stopped")]
    Stopped,
    #[error("the platter was still moving after {0:.0?}")]
    StillMoving(Duration),
    #[error("{0}")]
    OutOfRange(String),
}

fn explain(code: &str) -> &'static str {
    match code {
        "004" => " (speed can't change while the table is moving)",
        "007" => " (value below the accepted minimum)",
        _ => "",
    }
}

pub type Result<T> = std::result::Result<T, TableError>;

/// Timings and limits. The defaults come from measurements on a real table.
#[derive(Debug, Clone)]
pub struct Tuning {
    /// Seconds per full turn. Bigger is slower.
    pub turn_s: f64,
    /// Refuse to tilt further than this either side of level.
    pub tilt_limit_deg: f64,
    /// Wait between connecting and the first command.
    pub grace: Duration,

    pub reply_timeout: Duration,
    pub first_reply_timeout: Duration,
    pub first_attempts: u32,
    pub first_backoff: Duration,
    /// Fresh links to try when a link stays silent.
    pub relinks: u32,

    pub poll_every: Duration,
    pub poll_timeout: Duration,
    /// The heading counts as still once it stays within `still_deg` this long.
    pub still_for: Duration,
    pub still_deg: f64,
    /// Allowance on top of the time a turn should take.
    pub settle_timeout: Duration,

    pub tilt_step_deg: f64,
    /// Measured speed of the tilt motor, in degrees per second.
    pub tilt_rate: f64,
    /// Multiplier on the calculated travel time of a tilt step.
    pub tilt_safety: f64,
    pub tilt_margin: Duration,
    /// Pause after each tilt step, so the object stops wobbling.
    pub tilt_pause: Duration,
    /// Pause at the end of a whole tilt move.
    pub tilt_dwell: Duration,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            turn_s: proto::FASTEST_TURN_S,
            tilt_limit_deg: proto::TILT_SAFE_LIMIT_DEG,
            grace: Duration::from_secs(5),
            reply_timeout: Duration::from_secs(10),
            first_reply_timeout: Duration::from_secs(3),
            first_attempts: 3,
            first_backoff: Duration::from_secs(1),
            relinks: 2,
            poll_every: Duration::from_millis(250),
            poll_timeout: Duration::from_secs(2),
            still_for: Duration::from_millis(500),
            still_deg: 0.3,
            settle_timeout: Duration::from_secs(60),
            tilt_step_deg: 2.0,
            tilt_rate: 8.8,
            tilt_safety: 1.3,
            tilt_margin: Duration::from_millis(300),
            tilt_pause: Duration::from_millis(800),
            tilt_dwell: Duration::from_secs(1),
        }
    }
}

impl Tuning {
    /// Time to allow for the motor to cover `degrees` of tilt.
    fn tilt_travel(&self, degrees: f64) -> Duration {
        Duration::from_secs_f64(degrees.abs() / self.tilt_rate * self.tilt_safety)
            + self.tilt_margin
    }

    /// How long `Table::tilt_to` takes between two known angles.
    pub fn tilt_time(&self, from: f64, to: f64) -> Duration {
        let mut at = from;
        let walk: Duration = proto::tilt_waypoints(from, to, self.tilt_step_deg)
            .into_iter()
            .map(|next| {
                let step = next - at;
                at = next;
                self.tilt_travel(step) + self.tilt_pause
            })
            .sum();
        if walk.is_zero() { walk } else { walk + self.tilt_dwell }
    }

    /// Roughly how long `Table::rotate_by` takes.
    pub fn turn_time(&self, degrees: f64) -> Duration {
        Duration::from_secs_f64(degrees.abs() / 360.0 * self.turn_s)
            + self.still_for
            + self.poll_every
    }

    /// Reject speeds the table refuses, or that are too slow to tell from still.
    pub fn check_turn_s(seconds: f64) -> Result<()> {
        if (proto::FASTEST_TURN_S..=300.0).contains(&seconds) {
            return Ok(());
        }
        Err(TableError::OutOfRange(format!(
            "rotation speed is in seconds per turn and must be between {} (fastest) and 300, not {seconds}",
            proto::FASTEST_TURN_S
        )))
    }
}

/// A shared "stop now" switch. Every wait in [`Table`] watches it.
#[derive(Debug, Clone)]
pub struct StopSwitch(Arc<watch::Sender<bool>>);

impl Default for StopSwitch {
    fn default() -> Self {
        Self(Arc::new(watch::Sender::new(false)))
    }
}

impl StopSwitch {
    pub fn press(&self) {
        self.0.send_replace(true);
    }

    pub fn reset(&self) {
        self.0.send_replace(false);
    }

    /// Resolves once the switch is pressed.
    pub async fn pressed(&self) {
        // Can't fail: `self` keeps the sender alive.
        let _ = self.0.subscribe().wait_for(|pressed| *pressed).await;
    }
}

/// Result of a turn, judged by the table's own readings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turned {
    /// Heading now, in `(-180, 180]`, relative to where the table powered up.
    pub heading: f64,
    /// Turned angle minus requested angle.
    pub error_deg: f64,
}

#[derive(Debug, Clone, Copy)]
enum Want {
    Ok,
    Data,
    Heading,
    Anything,
}

impl Want {
    fn accepts(self, reply: &Reply) -> bool {
        match self {
            Want::Ok => *reply == Reply::Ok,
            Want::Data => reply.value().is_some(),
            Want::Heading => reply.value().is_some() && !reply.is_tilt_shaped(),
            Want::Anything => true,
        }
    }
}

pub struct Table {
    link: Box<dyn Transport>,
    decoder: Decoder,
    inbox: VecDeque<Reply>,
    tuning: Tuning,
    stop: StopSwitch,
    /// Last commanded tilt. `None` until the table has been levelled.
    tilt: Option<f64>,
    /// Print every frame to stderr.
    pub trace: bool,
}

impl Table {
    pub fn new(link: Box<dyn Transport>, tuning: Tuning, stop: StopSwitch) -> Self {
        Self {
            link,
            decoder: Decoder::default(),
            inbox: VecDeque::new(),
            tuning,
            stop,
            tilt: None,
            trace: false,
        }
    }

    pub fn tuning(&self) -> &Tuning {
        &self.tuning
    }

    /// Where the table is tilted, if this session knows.
    pub fn tilt(&self) -> Option<f64> {
        self.tilt
    }

    /// Take the caller's word for the current tilt instead of levelling first.
    pub fn assume_tilt(&mut self, degrees: f64) {
        self.tilt = Some(degrees);
    }

    // -- link ---------------------------------------------------------------

    /// Connect, stop both axes and set the rotation speed.
    ///
    /// Leaves tilt alone, so that reading a value or turning the platter never
    /// tips the object.
    pub async fn open(&mut self) -> Result<()> {
        Tuning::check_turn_s(self.tuning.turn_s)?;
        let mut grace = self.tuning.grace;
        let mut relinks = 0;
        loop {
            match self.first_contact(grace).await {
                Ok(()) => break,
                Err(TableError::Silent(_) | TableError::Link(LinkError::Dropped))
                    if relinks < self.tuning.relinks =>
                {
                    relinks += 1;
                    if self.trace {
                        eprintln!("   no answer, reconnecting ({relinks}/{})", self.tuning.relinks);
                    }
                    self.link.disconnect().await;
                    grace = grace.min(Duration::from_secs(2));
                }
                Err(error) => return Err(error),
            }
        }
        self.set_turn_s(self.tuning.turn_s).await
    }

    async fn first_contact(&mut self, grace: Duration) -> Result<()> {
        self.decoder = Decoder::default();
        self.link.connect().await?;
        self.pause(grace).await?;
        for frame in [proto::STOP_ROTATION, proto::STOP_TILT] {
            let mut backoff = self.tuning.first_backoff;
            let mut attempt = 1;
            while let Err(error) = self.ask(frame, Want::Ok, self.tuning.first_reply_timeout).await
            {
                if attempt == self.tuning.first_attempts || !matches!(error, TableError::Silent(_))
                {
                    return Err(error);
                }
                attempt += 1;
                self.pause(backoff).await?;
                backoff *= 2;
            }
        }
        Ok(())
    }

    pub async fn close(&mut self) {
        self.link.disconnect().await;
    }

    // -- commands and replies -------------------------------------------------

    /// Send a frame as is and return the first reply. For experiments.
    pub async fn raw(&mut self, frame: &str) -> Result<Reply> {
        self.ask(frame, Want::Anything, self.tuning.reply_timeout).await
    }

    async fn command(&mut self, frame: &str) -> Result<()> {
        self.ask(frame, Want::Ok, self.tuning.reply_timeout).await.map(drop)
    }

    /// One exchange, cut short and followed by a halt if stop is pressed.
    async fn ask(&mut self, frame: &str, want: Want, patience: Duration) -> Result<Reply> {
        let stop = self.stop.clone();
        let outcome = tokio::select! {
            biased;
            () = stop.pressed() => None,
            outcome = self.exchange(frame, want, patience) => Some(outcome),
        };
        match outcome {
            Some(outcome) => outcome,
            None => self.interrupted().await,
        }
    }

    async fn exchange(&mut self, frame: &str, want: Want, patience: Duration) -> Result<Reply> {
        // Whatever arrived before this command can't be its answer.
        self.inbox.clear();
        while let Some(chunk) = self.link.read().now_or_never() {
            self.decoder.feed(&chunk?);
        }
        if self.trace {
            eprintln!("-> {frame}");
        }
        self.link.write(frame).await?;

        let deadline = Instant::now() + patience;
        loop {
            while let Some(reply) = self.inbox.pop_front() {
                if self.trace {
                    eprintln!("<- {reply}");
                }
                if let Reply::Fail(code) = &reply
                    && !matches!(want, Want::Anything)
                {
                    return Err(TableError::Rejected { frame: frame.into(), code: code.clone() });
                }
                if want.accepts(&reply) {
                    return Ok(reply);
                }
            }
            match timeout_at(deadline, self.link.read()).await {
                Ok(chunk) => self.inbox.extend(self.decoder.feed(&chunk?)),
                Err(_) => return Err(TableError::Silent(frame.into())),
            }
        }
    }

    /// Stop both axes where they are. There is no resume: the rest is dropped.
    pub async fn halt(&mut self) -> Result<()> {
        let patience = self.tuning.first_reply_timeout;
        let rotation = self.exchange(proto::STOP_ROTATION, Want::Ok, patience).await;
        // Try the second axis even if the first one failed.
        let tilt = self.exchange(proto::STOP_TILT, Want::Ok, patience).await;
        rotation.and(tilt).map(drop)
    }

    async fn interrupted<T>(&mut self) -> Result<T> {
        self.halt().await?;
        Err(TableError::Stopped)
    }

    /// Wait, but halt the table and give up if stop is pressed.
    pub async fn pause(&mut self, duration: Duration) -> Result<()> {
        let stop = self.stop.clone();
        tokio::select! {
            biased;
            () = stop.pressed() => {}
            () = sleep(duration) => return Ok(()),
        }
        self.interrupted().await
    }

    // -- rotation -------------------------------------------------------------

    /// Set how long a full turn takes. The table must be still.
    pub async fn set_turn_s(&mut self, seconds: f64) -> Result<()> {
        Tuning::check_turn_s(seconds)?;
        self.command(&proto::rotation_speed(seconds)).await?;
        self.tuning.turn_s = seconds;
        Ok(())
    }

    /// Current heading in `(-180, 180]`. Zero is wherever the table powered up.
    pub async fn heading(&mut self) -> Result<f64> {
        self.read_heading(self.tuning.reply_timeout).await
    }

    async fn read_heading(&mut self, patience: Duration) -> Result<f64> {
        let reply = self.ask(proto::QUERY_ROTATION, Want::Heading, patience).await?;
        Ok(proto::normalize(
            reply.value().expect("Want::Heading only accepts replies with a value"),
        ))
    }

    /// Turn by `degrees` and wait until the platter is still.
    pub async fn rotate_by(&mut self, degrees: f64) -> Result<Turned> {
        let before = self.heading().await?;
        self.start_rotation(degrees).await?;
        // Even at top speed the turn can't be over yet. Without this wait, a slow
        // start or a full turn could read as "still" right away.
        let at_least = degrees.abs() / 360.0 * proto::FASTEST_TURN_S * 0.8;
        self.pause(Duration::from_secs_f64(at_least)).await?;
        let expected = Duration::from_secs_f64(degrees.abs() / 360.0 * self.tuning.turn_s);
        let heading = self.settle(expected + self.tuning.settle_timeout).await?;
        Ok(Turned { heading, error_deg: proto::normalize(heading - before - degrees) })
    }

    /// Start a turn and return as soon as the table accepts it.
    pub async fn start_rotation(&mut self, degrees: f64) -> Result<()> {
        if !degrees.is_finite() {
            return Err(TableError::OutOfRange(format!("can't turn by {degrees} degrees")));
        }
        self.command(&proto::rotate(degrees)).await
    }

    /// Poll the heading until it holds still, and return it.
    async fn settle(&mut self, limit: Duration) -> Result<f64> {
        let started = Instant::now();
        let mut anchor: Option<(f64, Instant)> = None;
        while started.elapsed() < limit {
            self.pause(self.tuning.poll_every).await?;
            let heading = match self.read_heading(self.tuning.poll_timeout).await {
                Ok(heading) => heading,
                // One lost answer says nothing about motion.
                Err(TableError::Silent(_)) => continue,
                Err(error) => return Err(error),
            };
            match anchor {
                Some((angle, since))
                    if proto::normalize(heading - angle).abs() <= self.tuning.still_deg =>
                {
                    if since.elapsed() >= self.tuning.still_for {
                        return Ok(heading);
                    }
                }
                _ => anchor = Some((heading, Instant::now())),
            }
        }
        Err(TableError::StillMoving(limit))
    }

    // -- tilt -----------------------------------------------------------------

    /// Tilt to an absolute angle in small steps, so the object doesn't slide.
    ///
    /// Levels the table first if this session doesn't know its tilt yet.
    pub async fn tilt_to(&mut self, degrees: f64) -> Result<()> {
        let limit = self.tuning.tilt_limit_deg.min(proto::TILT_HARD_LIMIT_DEG);
        if !(-limit..=limit).contains(&degrees) {
            return Err(TableError::OutOfRange(format!(
                "{degrees} degrees is outside the tilt limit of {limit} either side of level"
            )));
        }
        let start = match self.tilt {
            Some(tilt) => tilt,
            None => self.level_by_hardware().await?,
        };
        let waypoints = proto::tilt_waypoints(start, degrees, self.tuning.tilt_step_deg);
        if waypoints.is_empty() {
            return Ok(());
        }
        for next in waypoints {
            let step = next - self.tilt.unwrap_or(start);
            self.command(&proto::tilt(next)).await?;
            // If stop lands mid-step this is off by one step at most, and the next
            // move is absolute, so the error doesn't carry over.
            self.tilt = Some(next);
            self.pause(self.tuning.tilt_travel(step) + self.tuning.tilt_pause).await?;
        }
        self.pause(self.tuning.tilt_dwell).await
    }

    /// Return to level: in small steps if the tilt is known, in one move if not.
    pub async fn level(&mut self) -> Result<()> {
        match self.tilt {
            Some(_) => self.tilt_to(0.0).await,
            None => self.level_by_hardware().await.map(drop),
        }
    }

    async fn level_by_hardware(&mut self) -> Result<f64> {
        self.command(proto::LEVEL_TILT).await?;
        // Nothing reports arrival, so allow for the longest possible way back.
        let travel = self.tuning.tilt_travel(proto::TILT_HARD_LIMIT_DEG);
        self.pause(travel + self.tuning.tilt_dwell).await?;
        self.tilt = Some(0.0);
        Ok(0.0)
    }

    /// One query expecting a data reply, returned whole.
    pub async fn query(&mut self, frame: &str) -> Result<Reply> {
        self.ask(frame, Want::Data, self.tuning.poll_timeout).await
    }
}

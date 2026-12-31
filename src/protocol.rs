//! The table's wire protocol. Pure functions and types: no I/O, no clocks.
//!
//! Frames are upper-case ASCII with no spaces, starting with `+` and ending
//! with `;`. The second letter pair picks the axis: `CT`/`QT` command and query
//! the turning axis, `CR`/`QR` the tilting axis.
//!
//! See `docs/PROTOCOL.md` for where each rule comes from.

use std::fmt;

/// Name the table advertises over Bluetooth LE.
pub const ADVERTISED_NAME: &str = "REVO_DUAL_AXIS_TABLE";

/// Tilt travel the hardware allows, in degrees either side of level.
pub const TILT_HARD_LIMIT_DEG: f64 = 30.0;

/// Tilt that keeps a loose object from sliding off, in degrees.
pub const TILT_SAFE_LIMIT_DEG: f64 = 20.0;

/// Fastest accepted rotation. The unit is seconds per turn, so bigger is slower.
pub const FASTEST_TURN_S: f64 = 17.5;

pub const STOP_ROTATION: &str = "+CT,STOP;";
pub const STOP_TILT: &str = "+CR,STOP;";
pub const LEVEL_TILT: &str = "+CR,TOZERO;";
pub const QUERY_ROTATION: &str = "+QT,CHANGEANGLE;";
pub const QUERY_ROTATION_SPEED: &str = "+QT,TURNSPEED;";
/// Reads as a constant on the table these notes come from.
pub const QUERY_TILT_ANGLE: &str = "+QR,TILTANGLE;";
/// Read live on a 2022 firmware. Not yet tried on the table these notes come from.
pub const QUERY_TILT_VALUE: &str = "+QR,TILTVALUE;";
pub const QUERY_TILT_SPEED: &str = "+QR,TILTSPEED;";

/// Turn by `degrees` from wherever the platter is now. The sign is the direction.
pub fn rotate(degrees: f64) -> String {
    format!("+CT,TURNANGLE={};", number(degrees))
}

/// Set how long a full turn takes. Only accepted while the platter is still.
pub fn rotation_speed(seconds_per_turn: f64) -> String {
    format!("+CT,TURNSPEED={};", number(seconds_per_turn))
}

/// Tilt to an absolute angle, clamped to what the hardware can reach.
pub fn tilt(degrees: f64) -> String {
    let clamped = degrees.clamp(-TILT_HARD_LIMIT_DEG, TILT_HARD_LIMIT_DEG);
    format!("+CR,TILTVALUE={};", number(clamped))
}

/// Fixed-point, at most four decimals, no trailing zeros and never `-0`.
fn number(value: f64) -> String {
    debug_assert!(value.is_finite());
    let text = format!("{value:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}

/// One reply frame. Replies never say which command they answer.
#[derive(Debug, Clone, PartialEq)]
pub enum Reply {
    Ok,
    Data(Vec<f64>),
    /// `+FAIL,ERR=nnn;`
    Fail(String),
    /// Anything unrecognised, kept verbatim.
    Other(String),
}

impl Reply {
    fn parse(body: &str) -> Self {
        let text = body.trim();
        let upper = text.trim_start_matches('+').to_ascii_uppercase();
        if upper == "OK" {
            return Reply::Ok;
        }
        if upper.starts_with("FAIL") {
            let code = upper.split_once("ERR=").map_or("", |(_, code)| code.trim());
            return Reply::Fail(code.into());
        }
        if let Some(fields) = upper.strip_prefix("DATA=") {
            return Reply::Data(fields.split(',').filter_map(|f| f.trim().parse().ok()).collect());
        }
        Reply::Other(text.into())
    }

    /// The live value of a data reply is its last field: some answers are
    /// `min,max,current`.
    pub fn value(&self) -> Option<f64> {
        match self {
            Reply::Data(fields) => fields.last().copied(),
            _ => None,
        }
    }

    /// True for a `-30,30,x` reply, which can only be about tilt. One of these
    /// arriving late must never be taken for a platter heading.
    pub fn is_tilt_shaped(&self) -> bool {
        matches!(self, Reply::Data(f) if f.len() >= 3
            && (f[0] + TILT_HARD_LIMIT_DEG).abs() < 0.5
            && (f[1] - TILT_HARD_LIMIT_DEG).abs() < 0.5)
    }
}

impl fmt::Display for Reply {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Reply::Ok => write!(f, "+OK;"),
            Reply::Data(fields) => {
                let fields: Vec<_> = fields.iter().map(|v| v.to_string()).collect();
                write!(f, "+DATA={};", fields.join(","))
            }
            Reply::Fail(code) => write!(f, "+FAIL,ERR={code};"),
            Reply::Other(text) => write!(f, "{text};"),
        }
    }
}

/// Splits notification chunks into replies.
///
/// A Bluetooth notification can hold part of a frame or several frames, so
/// chunks and replies do not line up one to one. Taking only the first reply of
/// a chunk loses the second and costs a full timeout waiting for it.
#[derive(Debug, Default)]
pub struct Decoder {
    partial: String,
}

impl Decoder {
    pub fn feed(&mut self, chunk: &str) -> Vec<Reply> {
        self.partial.push_str(chunk);
        let mut replies = Vec::new();
        while let Some(end) = self.partial.find(';') {
            let frame: String = self.partial.drain(..=end).collect();
            let body = frame.trim_end_matches(';').trim();
            if !body.is_empty() {
                replies.push(Reply::parse(body));
            }
        }
        // No real frame comes near this length: drop line noise.
        if self.partial.len() > 1024 {
            self.partial.clear();
        }
        replies
    }
}

/// Wrap an angle into `(-180, 180]`.
///
/// The same heading can be reported as `-156.5` or `203.5`, so readings are only
/// ever compared after going through this.
pub fn normalize(degrees: f64) -> f64 {
    let wrapped = degrees.rem_euclid(360.0);
    if wrapped > 180.0 { wrapped - 360.0 } else { wrapped }
}

/// Absolute angles that walk from `from` to `to` in steps of at most `step`,
/// ending exactly on `to`. Empty when already there.
pub fn tilt_waypoints(from: f64, to: f64, step: f64) -> Vec<f64> {
    let distance = to - from;
    let count = (distance.abs() / step - 1e-9).ceil().max(0.0) as usize;
    (1..=count)
        .map(|i| if i == count { to } else { from + step * i as f64 * distance.signum() })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_match_the_documented_form() {
        assert_eq!(rotate(30.0), "+CT,TURNANGLE=30;");
        assert_eq!(rotate(-51.428571), "+CT,TURNANGLE=-51.4286;");
        assert_eq!(rotate(-0.00001), "+CT,TURNANGLE=0;");
        assert_eq!(rotate(100.0), "+CT,TURNANGLE=100;");
        assert_eq!(rotation_speed(17.5), "+CT,TURNSPEED=17.5;");
        assert_eq!(tilt(-12.5), "+CR,TILTVALUE=-12.5;");
    }

    #[test]
    fn tilt_frames_never_exceed_the_hardware() {
        assert_eq!(tilt(45.0), "+CR,TILTVALUE=30;");
        assert_eq!(tilt(-90.0), "+CR,TILTVALUE=-30;");
    }

    #[test]
    fn decoder_joins_split_frames_and_keeps_every_reply_of_a_chunk() {
        let mut decoder = Decoder::default();
        assert_eq!(decoder.feed("+DA"), []);
        assert_eq!(decoder.feed("TA=-15"), []);
        assert_eq!(
            decoder.feed("6.5;+OK;+FAIL,ERR=004;+O"),
            [Reply::Data(vec![-156.5]), Reply::Ok, Reply::Fail("004".into())]
        );
        assert_eq!(decoder.feed("K;"), [Reply::Ok]);
    }

    #[test]
    fn live_value_is_the_last_field() {
        let reply = Decoder::default().feed("+DATA=35.7,90.0,2.0;").remove(0);
        assert_eq!(reply.value(), Some(2.0));
        assert!(!reply.is_tilt_shaped());
    }

    #[test]
    fn tilt_answers_are_recognised_by_shape() {
        assert!(Reply::Data(vec![-30.0, 30.0, 0.3]).is_tilt_shaped());
        assert!(!Reply::Data(vec![0.3]).is_tilt_shaped());
    }

    #[test]
    fn both_spellings_of_a_heading_agree() {
        assert!((normalize(-156.5) - normalize(203.5)).abs() < 1e-9);
        assert_eq!(normalize(180.0), 180.0);
        assert_eq!(normalize(-180.0), 180.0);
        assert_eq!(normalize(-354.0), 6.0);
        assert_eq!(normalize(720.0), 0.0);
    }

    #[test]
    fn tilt_waypoints_land_exactly_on_target() {
        assert_eq!(tilt_waypoints(0.0, 5.0, 2.0), [2.0, 4.0, 5.0]);
        assert_eq!(tilt_waypoints(4.0, -1.0, 2.0), [2.0, 0.0, -1.0]);
        assert_eq!(tilt_waypoints(0.0, 6.0, 2.0), [2.0, 4.0, 6.0]);
        assert!(tilt_waypoints(3.0, 3.0, 2.0).is_empty());
    }
}

//! Visit every camera position of a scan: full turns at a series of tilts.

use std::time::Duration;

use serde::Serialize;

use crate::protocol::normalize;
use crate::table::{Table, TableError, Tuning};

#[derive(Debug, Clone)]
pub struct Sweep {
    /// Stops per full turn.
    pub stops: u32,
    /// Tilts to do a full turn at, in order.
    pub tilts: Vec<f64>,
    /// Wait at each stop before the photo.
    pub dwell: Duration,
}

/// One place to take a photo from.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Pose {
    /// Counts from 1.
    pub index: u32,
    pub total: u32,
    pub tilt_deg: f64,
    /// Planned rotation from the start of the sweep, `0..360`.
    pub rotation_deg: f64,
    /// What the table reported. Zero is where it powered up.
    pub heading_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Summary {
    pub poses: u32,
    /// Worst gap between the heading at the start and end of a full turn.
    pub closing_error_deg: f64,
}

impl Sweep {
    pub fn total(&self) -> u32 {
        self.stops * self.tilts.len() as u32
    }

    pub fn step_deg(&self) -> f64 {
        360.0 / f64::from(self.stops)
    }

    /// Expected time, without whatever happens at each stop.
    pub fn estimate(&self, tuning: &Tuning) -> Duration {
        let ring = (tuning.turn_time(self.step_deg()) + self.dwell) * self.stops;
        let mut at = 0.0;
        let mut tilting = Duration::ZERO;
        for &tilt in self.tilts.iter().chain(&[0.0]) {
            tilting += tuning.tilt_time(at, tilt);
            at = tilt;
        }
        ring * self.tilts.len() as u32 + tilting
    }

    /// Run the sweep, calling `at_pose` with the table still at each stop.
    ///
    /// Each tilt gets a complete turn, so every one starts from the same heading.
    /// Finishes level. If anything fails, the table stays where it is.
    pub async fn run<E: From<TableError>>(
        &self,
        table: &mut Table,
        mut at_pose: impl AsyncFnMut(&Pose) -> Result<(), E>,
    ) -> Result<Summary, E> {
        let mut index = 0;
        let mut closing_error_deg: f64 = 0.0;
        for &tilt_deg in &self.tilts {
            table.tilt_to(tilt_deg).await?;
            let start = table.heading().await?;
            let mut heading_deg = start;
            for stop in 0..self.stops {
                index += 1;
                table.pause(self.dwell).await?;
                at_pose(&Pose {
                    index,
                    total: self.total(),
                    tilt_deg,
                    rotation_deg: f64::from(stop) * self.step_deg(),
                    heading_deg,
                })
                .await?;
                heading_deg = table.rotate_by(self.step_deg()).await?.heading;
            }
            closing_error_deg = closing_error_deg.max(normalize(heading_deg - start).abs());
        }
        table.level().await?;
        Ok(Summary { poses: index, closing_error_deg })
    }
}

//! `check`: try the assumptions this tool rests on against a real table.

use std::time::Duration;

use anyhow::{Result, bail};
use revopoint_turntable::protocol as proto;
use revopoint_turntable::table::{Table, TableError};
use tokio::time::Instant;

struct Report {
    failed: u32,
}

impl Report {
    fn result(&mut self, passed: bool, text: String) {
        println!("{}  {text}", if passed { "PASS" } else { "FAIL" });
        self.failed += u32::from(!passed);
    }

    fn note(&self, text: String) {
        println!("NOTE  {text}");
    }
}

pub async fn run(table: &mut Table, tilt: bool) -> Result<()> {
    let mut report = Report { failed: 0 };
    report.result(true, "connected, and both axes answered STOP".into());

    turn_and_return(table, &mut report).await?;
    speed(table, &mut report).await?;
    stop_midway(table, &mut report).await?;
    if tilt {
        tilt_readback(table, &mut report).await?;
    } else {
        report.note("tilt not checked. Clear the table and add --tilt to check it".into());
    }

    println!();
    println!("Only you can see these:");
    println!("- Which way, seen from above, did the first turn go? It was +90 degrees.");
    if tilt {
        println!("- Which edge dropped at +10 degrees, and was the table level at the end?");
    }
    if report.failed > 0 {
        bail!("{} check(s) failed", report.failed);
    }
    Ok(())
}

async fn turn_and_return(table: &mut Table, report: &mut Report) -> Result<(), TableError> {
    for degrees in [90.0, -90.0] {
        let turned = table.rotate_by(degrees).await?;
        report.result(
            turned.error_deg.abs() <= 0.5,
            format!("asked to turn {degrees:+}, and the reading is {:+.2} off", turned.error_deg),
        );
    }
    Ok(())
}

async fn speed(table: &mut Table, report: &mut Report) -> Result<(), TableError> {
    let set = table.tuning().turn_s;
    table.start_rotation(-90.0).await?;
    // Measure the middle of the turn, away from speeding up and slowing down.
    table.pause(Duration::from_secs_f64(set / 360.0 * 20.0)).await?;
    let (first, started) = (table.heading().await?, Instant::now());
    table.pause(Duration::from_secs_f64(set / 360.0 * 40.0)).await?;
    let (last, elapsed) = (table.heading().await?, started.elapsed());
    table.pause(Duration::from_secs_f64(set / 360.0 * 40.0) + Duration::from_secs(1)).await?;

    let measured = elapsed.as_secs_f64() * 360.0 / proto::normalize(last - first).abs();
    report.result(
        (measured / set - 1.0).abs() < 0.1,
        format!("a full turn is set to take {set} s, and measures {measured:.1} s"),
    );
    table.rotate_by(90.0).await.map(drop)
}

async fn stop_midway(table: &mut Table, report: &mut Report) -> Result<(), TableError> {
    let before = table.heading().await?;
    table.start_rotation(90.0).await?;
    table.pause(Duration::from_secs(1)).await?;
    table.halt().await?;
    let stopped = table.heading().await?;
    table.pause(Duration::from_secs(1)).await?;
    let later = table.heading().await?;

    let turned = proto::normalize(later - before);
    report.result(
        turned < 80.0 && proto::normalize(later - stopped).abs() < 1.0,
        format!("STOP during a 90 degree turn held it at {turned:.1} degrees"),
    );
    table.rotate_by(-turned).await.map(drop)
}

/// Does `+QR,TILTVALUE;` follow the tilt? If so, the timed waits could go.
async fn tilt_readback(table: &mut Table, report: &mut Report) -> Result<(), TableError> {
    table.level().await?;
    let mut live = true;
    for target in [10.0, -10.0, 0.0] {
        table.tilt_to(target).await?;
        let mut answers = Vec::new();
        for query in [proto::QUERY_TILT_VALUE, proto::QUERY_TILT_ANGLE] {
            let answer = match table.query(query).await {
                Ok(reply) => {
                    if query == proto::QUERY_TILT_VALUE {
                        live &= reply.value().is_some_and(|value| (value - target).abs() <= 1.0);
                    }
                    reply.to_string()
                }
                Err(error @ (TableError::Rejected { .. } | TableError::Silent(_))) => {
                    live &= query != proto::QUERY_TILT_VALUE;
                    match error {
                        TableError::Rejected { code, .. } => format!("error {code}"),
                        _ => "no answer".into(),
                    }
                }
                Err(error) => return Err(error),
            };
            answers.push(format!("{query} gave {answer}"));
        }
        report.note(format!("tilted to {target:+}: {}", answers.join(", ")));
    }
    report.note(if live {
        "+QR,TILTVALUE; follows the tilt on this table, so it could replace the timed waits".into()
    } else {
        "+QR,TILTVALUE; does not follow the tilt on this table, so the timed waits stay".into()
    });
    Ok(())
}

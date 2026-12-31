//! The motion rules, run against the simulated table on a paused clock.

use std::time::Duration;

use revopoint_turntable::sim::{Faults, SimTable};
use revopoint_turntable::sweep::{Pose, Sweep};
use revopoint_turntable::table::{StopSwitch, Table, TableError, Tuning};
use revopoint_turntable::transport::LinkError;
use tokio::time::{Instant, sleep};

fn table(sim: &SimTable) -> (Table, StopSwitch) {
    let stop = StopSwitch::default();
    (Table::new(Box::new(sim.clone()), Tuning::default(), stop.clone()), stop)
}

async fn opened(faults: Faults) -> (Table, SimTable, StopSwitch) {
    let sim = SimTable::new(faults);
    let (mut table, stop) = table(&sim);
    table.open().await.unwrap();
    (table, sim, stop)
}

fn tilts(sim: &SimTable) -> Vec<String> {
    sim.log().into_iter().filter(|frame| frame.starts_with("+CR,T")).collect()
}

#[tokio::test(start_paused = true)]
async fn opening_stops_both_axes_before_anything_else_and_leaves_tilt_alone() {
    let (_, sim, _) = opened(Faults::default()).await;
    assert_eq!(sim.log(), ["+CT,STOP;", "+CR,STOP;", "+CT,TURNSPEED=17.5;"]);
}

#[tokio::test(start_paused = true)]
async fn an_unanswered_first_command_is_retried() {
    let (_, sim, _) = opened(Faults { deaf_commands: 1, ..Faults::default() }).await;
    assert_eq!(sim.log()[..3], ["+CT,STOP;", "+CT,STOP;", "+CR,STOP;"]);
    assert_eq!(sim.links(), 1);
}

#[tokio::test(start_paused = true)]
async fn a_silent_link_is_replaced() {
    let (_, sim, _) = opened(Faults { deaf_links: 2, ..Faults::default() }).await;
    assert_eq!(sim.links(), 3);
}

#[tokio::test(start_paused = true)]
async fn a_table_that_never_answers_is_an_error() {
    let sim = SimTable::new(Faults { deaf_links: 99, ..Faults::default() });
    let error = table(&sim).0.open().await.unwrap_err();
    assert!(matches!(error, TableError::Silent(_)), "{error}");
}

#[tokio::test(start_paused = true)]
async fn turns_finish_before_returning() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    // Includes headings that wrap, and full turns that read the same at both ends.
    for degrees in [30.0, 170.0, -300.0, 360.0, -720.0, 0.0] {
        let before = sim.rotation();
        let turned = table.rotate_by(degrees).await.unwrap();
        assert!((sim.rotation() - before - degrees).abs() < 1e-6, "{degrees}");
        assert!(turned.error_deg.abs() < 0.2, "{degrees}: {turned:?}");
    }
}

#[tokio::test(start_paused = true)]
async fn a_turn_that_falls_short_is_reported() {
    let (mut table, ..) = opened(Faults { short_by: 5.0, ..Faults::default() }).await;
    let turned = table.rotate_by(30.0).await.unwrap();
    assert!((turned.error_deg + 5.0).abs() < 0.2, "{turned:?}");
}

/// Losing the second of two replies in one chunk used to cost seconds per stop.
#[tokio::test(start_paused = true)]
async fn two_replies_in_one_chunk_cost_no_time() {
    let mut times = Vec::new();
    for glued_replies in [false, true] {
        let (mut table, ..) = opened(Faults { glued_replies, ..Faults::default() }).await;
        let started = Instant::now();
        assert!(table.rotate_by(10.0).await.unwrap().error_deg.abs() < 0.2);
        times.push(started.elapsed());
    }
    assert_eq!(times[0], times[1]);
}

#[tokio::test(start_paused = true)]
async fn first_tilt_levels_the_table_then_walks_in_small_steps() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    sim.set_tilt(-30.0);
    table.tilt_to(5.0).await.unwrap();
    assert_eq!(
        tilts(&sim),
        ["+CR,TOZERO;", "+CR,TILTVALUE=2;", "+CR,TILTVALUE=4;", "+CR,TILTVALUE=5;"]
    );
    assert_eq!(sim.tilt(), 5.0);

    // Now the tilt is known, so going back needs no levelling.
    table.level().await.unwrap();
    assert_eq!(tilts(&sim)[4..], ["+CR,TILTVALUE=3;", "+CR,TILTVALUE=1;", "+CR,TILTVALUE=0;"]);
}

#[tokio::test(start_paused = true)]
async fn every_tilt_step_has_arrived_before_the_next_one_starts() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    table.assume_tilt(0.0);
    let started = Instant::now();
    table.tilt_to(10.0).await.unwrap();
    assert_eq!(sim.tilt(), 10.0);
    // Replies add to the calculated time, but nothing takes away from it.
    let expected = Tuning::default().tilt_time(0.0, 10.0);
    assert!(started.elapsed() >= expected && started.elapsed() < expected + Duration::from_secs(1));
}

#[tokio::test(start_paused = true)]
async fn tilts_past_the_limit_are_refused_without_moving() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    for degrees in [20.5, -21.0, f64::NAN] {
        assert!(matches!(table.tilt_to(degrees).await, Err(TableError::OutOfRange(_))));
    }
    assert_eq!(tilts(&sim), [""; 0]);
}

#[tokio::test(start_paused = true)]
async fn speeds_the_table_would_reject_are_refused() {
    let (mut table, ..) = opened(Faults::default()).await;
    assert!(matches!(table.set_turn_s(10.0).await, Err(TableError::OutOfRange(_))));
}

#[tokio::test(start_paused = true)]
async fn changing_speed_mid_turn_reports_the_tables_own_error() {
    let (mut table, ..) = opened(Faults::default()).await;
    table.start_rotation(90.0).await.unwrap();
    let error = table.set_turn_s(30.0).await.unwrap_err();
    assert!(matches!(&error, TableError::Rejected { code, .. } if code == "004"), "{error}");
}

#[tokio::test(start_paused = true)]
async fn stop_halts_a_turn_partway() {
    let (mut table, sim, stop) = opened(Faults::default()).await;
    tokio::spawn({
        let stop = stop.clone();
        async move {
            sleep(Duration::from_secs(2)).await;
            stop.press();
        }
    });
    assert!(matches!(table.rotate_by(180.0).await, Err(TableError::Stopped)));
    let halted = sim.rotation();
    assert!((30.0..60.0).contains(&halted), "{halted}");
    sleep(Duration::from_secs(30)).await;
    assert_eq!(sim.rotation(), halted);

    stop.reset();
    table.rotate_by(10.0).await.unwrap();
}

#[tokio::test(start_paused = true)]
async fn stop_halts_a_tilt_partway() {
    let (mut table, sim, stop) = opened(Faults::default()).await;
    table.assume_tilt(0.0);
    tokio::spawn(async move {
        sleep(Duration::from_secs(4)).await;
        stop.press();
    });
    assert!(matches!(table.tilt_to(20.0).await, Err(TableError::Stopped)));
    assert!((2.0..10.0).contains(&sim.tilt()), "{}", sim.tilt());
}

#[tokio::test(start_paused = true)]
async fn a_dropped_link_ends_the_move() {
    let (mut table, ..) = opened(Faults { drop_after: Some(8), ..Faults::default() }).await;
    let error = table.rotate_by(180.0).await.unwrap_err();
    assert!(matches!(error, TableError::Link(LinkError::Dropped)), "{error}");
}

#[tokio::test(start_paused = true)]
async fn a_sweep_visits_every_pose_and_ends_level() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    let sweep = Sweep { stops: 7, tilts: vec![-10.0, 0.0, 10.0], dwell: Duration::from_secs(1) };
    let mut poses: Vec<Pose> = Vec::new();
    let started = Instant::now();
    let summary = sweep
        .run(&mut table, async |pose: &Pose| -> Result<(), TableError> {
            // Where the platter really is, against where the pose says it is.
            assert!((sim.rotation() % 360.0 - pose.rotation_deg).abs() < 0.01, "{pose:?}");
            assert!((sim.tilt() - pose.tilt_deg).abs() < 1e-6, "{pose:?}");
            poses.push(pose.clone());
            Ok(())
        })
        .await
        .unwrap();

    assert_eq!(summary.poses, 21);
    assert_eq!(poses.last().unwrap().index, 21);
    assert!(summary.closing_error_deg < 0.2, "{summary:?}");
    assert_eq!(sim.tilt(), 0.0);

    // The first levelling isn't in the estimate. Everything else should be close.
    let ratio = started.elapsed().as_secs_f64() / sweep.estimate(table.tuning()).as_secs_f64();
    assert!((0.9..1.15).contains(&ratio), "{ratio}");
}

#[tokio::test(start_paused = true)]
async fn a_failing_step_ends_the_sweep_there() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    let sweep = Sweep { stops: 4, tilts: vec![0.0], dwell: Duration::ZERO };
    let outcome = sweep
        .run(&mut table, async |pose: &Pose| match pose.index {
            3 => Err(TableError::OutOfRange("camera failed".into())),
            _ => Ok(()),
        })
        .await;
    assert!(outcome.is_err());
    assert!((sim.rotation() - 180.0).abs() < 0.01);
}

#[tokio::test(start_paused = true)]
async fn closing_disconnects() {
    let (mut table, sim, _) = opened(Faults::default()).await;
    table.close().await;
    assert!(!sim.is_connected());
}

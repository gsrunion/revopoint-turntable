use std::fs::File;
use std::io::{BufRead, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand};
use revopoint_turntable::ble::{self, BleTransport};
use revopoint_turntable::control::Options as ControlOptions;
use revopoint_turntable::gui;
use revopoint_turntable::protocol::{self as proto, ADVERTISED_NAME};
use revopoint_turntable::sim::SimTable;
use revopoint_turntable::sweep::{Pose, Sweep};
use revopoint_turntable::table::{StopSwitch, Table, TableError, Tuning};
use revopoint_turntable::transport::Transport;
use revopoint_turntable::web;
use tokio::process::Command as Process;
use tokio::sync::mpsc;
use tokio::time::Instant;

mod check;

/// Drive a Revopoint Dual Axis Turntable over Bluetooth LE.
///
/// Ctrl-C stops the table where it is.
#[derive(Parser)]
#[command(version)]
struct Cli {
    #[command(flatten)]
    options: Options,
    #[command(subcommand)]
    command: Command,
}

#[derive(Args)]
struct Options {
    /// Table to use: its Bluetooth name, address, or id from `scan`
    #[arg(long, global = true, default_value = ADVERTISED_NAME)]
    device: String,
    /// Use a simulated table instead of Bluetooth
    #[arg(long, global = true)]
    simulate: bool,
    /// Seconds per full turn. Bigger is slower, and 17.5 is the fastest
    #[arg(long, global = true, value_name = "SECONDS", default_value_t = proto::FASTEST_TURN_S)]
    turn_time: f64,
    /// Allow tilts up to 30 degrees instead of 20. Loose objects can slide off
    #[arg(long, global = true)]
    full_tilt: bool,
    /// Seconds to wait after connecting before the first command
    #[arg(long, global = true, value_name = "SECONDS", default_value = "5", value_parser = seconds)]
    grace: Duration,
    /// Seconds to look for the table before giving up
    #[arg(long, global = true, value_name = "SECONDS", default_value = "10", value_parser = seconds)]
    scan_time: Duration,
    /// Show every command and reply
    #[arg(short, long, global = true)]
    verbose: bool,
}

#[derive(Subcommand)]
enum Command {
    /// List the turntables in range
    Scan {
        /// Include every other Bluetooth device
        #[arg(long)]
        all: bool,
    },
    /// Show what the table reports about itself
    Status,
    /// Turn by an angle from where the platter is now
    #[command(allow_negative_numbers = true)]
    Rotate { degrees: f64 },
    /// Tilt to an angle, where 0 is level
    ///
    /// The table can't say how far it is tilted, so this levels it first unless
    /// you pass --from.
    #[command(allow_negative_numbers = true)]
    Tilt {
        degrees: f64,
        /// Current tilt, if you know it, to skip levelling first
        #[arg(long, value_name = "DEGREES")]
        from: Option<f64>,
    },
    /// Return the tilt to level
    Level,
    /// Stop both axes where they are
    Stop,
    /// Turn in equal steps at one or more tilts, pausing at each stop
    #[command(allow_negative_numbers = true)]
    Sweep(SweepArgs),
    /// Type commands over one connection, so the tilt is remembered between them
    Shell,
    /// Test the behaviour this tool relies on against a real table
    Check {
        /// Also tilt 10 degrees each way. Take everything off the table first
        #[arg(long)]
        tilt: bool,
    },
    /// Serve a web page to drive the table from a browser
    Web {
        /// Address to listen on. Only your own machine by default
        #[arg(long, default_value = "127.0.0.1:8712", value_name = "ADDR")]
        addr: String,
        /// Don't open a browser window
        #[arg(long)]
        no_browser: bool,
    },
    /// Open a window to drive the table
    Ui,
    /// Send one frame as is, such as "+QT,CHANGEANGLE;", and show the reply
    Raw { frame: String },
}

#[derive(Args)]
struct SweepArgs {
    /// Stops per full turn
    #[arg(long, default_value_t = 36, value_parser = clap::value_parser!(u32).range(1..=3600))]
    stops: u32,
    /// Tilts to make a full turn at, in order
    #[arg(long, value_delimiter = ',', allow_hyphen_values = true, default_value = "0")]
    tilts: Vec<f64>,
    /// Seconds to stand still at each stop before the command runs
    #[arg(long, value_name = "SECONDS", default_value = "1", value_parser = seconds)]
    dwell: Duration,
    /// Shell command to run at each stop, such as one that takes a photo
    ///
    /// It gets TABLE_INDEX, TABLE_TOTAL, TABLE_TILT, TABLE_ROTATION and
    /// TABLE_HEADING. The sweep ends if it fails.
    #[arg(long, value_name = "COMMAND")]
    exec: Option<String>,
    /// Write each stop's angles to this file, one JSON object a line
    #[arg(long, value_name = "FILE")]
    log: Option<PathBuf>,
    /// Show the plan and how long it should take, without connecting
    #[arg(long)]
    dry_run: bool,
}

fn seconds(text: &str) -> Result<Duration, String> {
    text.parse()
        .ok()
        .and_then(|seconds| Duration::try_from_secs_f64(seconds).ok())
        .ok_or_else(|| "expected a number of seconds".into())
}

#[tokio::main]
async fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(cli).await {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) if matches!(error.downcast_ref(), Some(TableError::Stopped)) => {
            eprintln!("Stopped.");
            ExitCode::from(130)
        }
        Err(error) => {
            eprintln!("Error: {error:#}");
            ExitCode::FAILURE
        }
    }
}

async fn run(cli: Cli) -> Result<()> {
    let options = cli.options;
    let tuning = Tuning {
        turn_s: options.turn_time,
        // Someone who wants it stopped wants it stopped now.
        grace: if matches!(cli.command, Command::Stop) { Duration::ZERO } else { options.grace },
        tilt_limit_deg: if options.full_tilt {
            proto::TILT_HARD_LIMIT_DEG
        } else {
            proto::TILT_SAFE_LIMIT_DEG
        },
        ..Tuning::default()
    };
    Tuning::check_turn_s(tuning.turn_s)?;

    match &cli.command {
        Command::Scan { all } => return scan(options.scan_time, *all).await,
        Command::Web { addr, no_browser } => {
            let addr = addr
                .parse()
                .with_context(|| format!("\"{addr}\" isn't an address like 127.0.0.1:8712"))?;
            return web::serve(control_options(&options, tuning), addr, !*no_browser).await;
        }
        Command::Ui => return gui::run(control_options(&options, tuning)),
        Command::Sweep(args) => {
            let sweep = args.sweep();
            for tilt in &sweep.tilts {
                check_tilt(*tilt, &tuning)?;
            }
            println!(
                "{} stops, {:.2} degrees apart, at {} tilt(s): about {} plus the time each photo takes",
                sweep.total(),
                sweep.step_deg(),
                sweep.tilts.len(),
                minutes(sweep.estimate(&tuning)),
            );
            if args.dry_run {
                return Ok(());
            }
        }
        // Refuse before connecting, not after.
        Command::Tilt { degrees, from } => {
            check_tilt(*degrees, &tuning)?;
            check_tilt(
                from.unwrap_or(0.0),
                &Tuning { tilt_limit_deg: proto::TILT_HARD_LIMIT_DEG, ..tuning.clone() },
            )?;
        }
        _ => {}
    }

    let stop = StopSwitch::default();
    let link: Box<dyn Transport> = if options.simulate {
        Box::new(SimTable::default())
    } else {
        Box::new(BleTransport::new(options.device, options.scan_time))
    };
    let mut table = Table::new(link, tuning, stop.clone());
    table.trace = options.verbose;

    let ctrl_c = tokio::spawn({
        let stop = stop.clone();
        async move {
            while tokio::signal::ctrl_c().await.is_ok() {
                stop.press();
            }
        }
    });

    eprintln!("Connecting...");
    let outcome = async {
        connect(&mut table, &stop).await?;
        perform(cli.command, &mut table, &stop).await
    }
    .await;
    table.close().await;
    ctrl_c.abort();
    outcome
}

fn control_options(options: &Options, tuning: Tuning) -> ControlOptions {
    ControlOptions {
        device: options.device.clone(),
        simulate: options.simulate,
        tuning,
        scan_time: options.scan_time,
        verbose: options.verbose,
    }
}

/// Connect, but let Ctrl-C break off a scan that is going nowhere.
async fn connect(table: &mut Table, stop: &StopSwitch) -> Result<(), TableError> {
    tokio::select! {
        outcome = table.open() => outcome,
        () = async {
            stop.pressed().await;
            // Once a link is up, `open` halts the table and returns by itself.
            tokio::time::sleep(Duration::from_secs(7)).await;
        } => Err(TableError::Stopped),
    }
}

async fn perform(command: Command, table: &mut Table, stop: &StopSwitch) -> Result<()> {
    match command {
        Command::Scan { .. } => unreachable!("handled before connecting"),
        Command::Status => status(table).await?,
        Command::Rotate { degrees } => rotate(table, degrees).await?,
        Command::Tilt { degrees, from } => {
            if let Some(from) = from {
                table.assume_tilt(from);
            }
            tilt(table, degrees).await?;
        }
        Command::Level => {
            table.level().await?;
            println!("Level.");
        }
        // Connecting already stopped both axes. Say it again in case that was early.
        Command::Stop => {
            table.halt().await?;
            println!("Both axes stopped.");
        }
        Command::Sweep(args) => sweep(table, &args).await?,
        Command::Shell => shell(table, stop).await?,
        Command::Check { tilt } => check::run(table, tilt).await?,
        Command::Raw { frame } => println!("{}", table.raw(&frame).await?),
        Command::Web { .. } | Command::Ui => unreachable!("handled before connecting"),
    }
    Ok(())
}

async fn scan(duration: Duration, all: bool) -> Result<()> {
    eprintln!("Looking for {:.0} seconds...", duration.as_secs_f64());
    let seen = ble::scan(duration).await?;
    let mut shown = 0;
    for device in seen.iter().filter(|device| all || device.is_turntable()) {
        let signal = device.rssi.map_or("?".into(), |rssi| rssi.to_string());
        println!("{}  {signal} dBm  {}", device.id, device.name.as_deref().unwrap_or("(no name)"));
        shown += 1;
    }
    if shown == 0 {
        bail!("no turntable in range. Is it on, and is every other app that uses it closed?");
    }
    Ok(())
}

async fn status(table: &mut Table) -> Result<(), TableError> {
    println!("Heading: {:.1} degrees from where it powered up", table.heading().await?);
    for (label, query) in [
        ("Rotation speed", proto::QUERY_ROTATION_SPEED),
        ("Tilt angle", proto::QUERY_TILT_ANGLE),
        ("Tilt value", proto::QUERY_TILT_VALUE),
        ("Tilt speed", proto::QUERY_TILT_SPEED),
    ] {
        match table.query(query).await {
            Ok(reply) => println!("{label}: {reply}"),
            Err(TableError::Rejected { code, .. }) => {
                println!("{label}: rejected with error {code}")
            }
            Err(TableError::Silent(_)) => println!("{label}: no answer"),
            Err(error) => return Err(error),
        }
    }
    println!("The last four are raw replies. The table is known to report some of them wrongly.");
    Ok(())
}

async fn rotate(table: &mut Table, degrees: f64) -> Result<(), TableError> {
    let turned = table.rotate_by(degrees).await?;
    println!("Turned {degrees} degrees. Heading {:.1}.", turned.heading);
    if turned.error_deg.abs() > 1.0 {
        eprintln!("Warning: by its own reading, the table is {:.1} degrees off.", turned.error_deg);
    }
    Ok(())
}

fn check_tilt(degrees: f64, tuning: &Tuning) -> Result<()> {
    let limit = tuning.tilt_limit_deg;
    if (-limit..=limit).contains(&degrees) {
        return Ok(());
    }
    if degrees.abs() <= proto::TILT_HARD_LIMIT_DEG {
        bail!(
            "a tilt of {degrees} can make a loose object slide off. Add --full-tilt if that's fine"
        );
    }
    bail!("the table can't tilt further than {} degrees", proto::TILT_HARD_LIMIT_DEG)
}

async fn tilt(table: &mut Table, degrees: f64) -> Result<(), TableError> {
    if table.tilt().is_none() {
        eprintln!("Levelling first, because the current tilt isn't known...");
    }
    table.tilt_to(degrees).await?;
    println!("Tilted to {degrees} degrees, going by time. The table doesn't confirm it.");
    Ok(())
}

impl SweepArgs {
    fn sweep(&self) -> Sweep {
        Sweep { stops: self.stops, tilts: self.tilts.clone(), dwell: self.dwell }
    }
}

async fn sweep(table: &mut Table, args: &SweepArgs) -> Result<()> {
    let mut log = match &args.log {
        Some(path) => {
            Some(File::create(path).with_context(|| format!("can't write {}", path.display()))?)
        }
        None => None,
    };
    let started = Instant::now();
    let summary = args
        .sweep()
        .run(table, async |pose: &Pose| -> Result<()> {
            println!(
                "{}/{}  tilt {}  rotation {:.2}",
                pose.index, pose.total, pose.tilt_deg, pose.rotation_deg
            );
            if let Some(command) = &args.exec {
                run_hook(command, pose).await?;
            }
            // Logged after the command, so the file only lists stops that worked.
            if let Some(file) = &mut log {
                writeln!(file, "{}", serde_json::to_string(pose)?)?;
            }
            Ok(())
        })
        .await?;
    println!(
        "Done: {} stops in {}. After a full turn the heading was at most {:.2} degrees off.",
        summary.poses,
        minutes(started.elapsed()),
        summary.closing_error_deg,
    );
    Ok(())
}

async fn run_hook(command: &str, pose: &Pose) -> Result<()> {
    let (shell, flag) = if cfg!(windows) { ("cmd", "/C") } else { ("sh", "-c") };
    let status = Process::new(shell)
        .args([flag, command])
        .env("TABLE_INDEX", pose.index.to_string())
        .env("TABLE_TOTAL", pose.total.to_string())
        .env("TABLE_TILT", pose.tilt_deg.to_string())
        .env("TABLE_ROTATION", format!("{:.4}", pose.rotation_deg))
        .env("TABLE_HEADING", format!("{:.1}", pose.heading_deg))
        .kill_on_drop(true)
        .status()
        .await
        .context("can't start the --exec command")?;
    if !status.success() {
        bail!("the --exec command failed at stop {} ({status})", pose.index);
    }
    Ok(())
}

fn minutes(duration: Duration) -> String {
    let seconds = duration.as_secs_f64().round() as u64;
    format!("{} min {:02} s", seconds / 60, seconds % 60)
}

const SHELL_HELP: &str = "\
rotate <degrees>   turn from here         tilt <degrees>   tilt, 0 is level
level              back to level          speed <seconds>  time for a full turn
status             what the table says    stop             stop both axes
+...;              send a raw frame       quit             disconnect and leave
Ctrl-C stops a move that is under way.";

async fn shell(table: &mut Table, stop: &StopSwitch) -> Result<()> {
    // Reading a terminal can't be cancelled, so it gets a thread the program can
    // leave behind.
    let (lines, mut input) = mpsc::channel(16);
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if lines.blocking_send(line).is_err() {
                break;
            }
        }
    });

    println!("Connected. Type help for the commands.");
    loop {
        print!("> ");
        std::io::stdout().flush()?;
        let line = tokio::select! {
            line = input.recv() => line,
            () = stop.pressed() => None,
        };
        let Some(line) = line else {
            println!();
            return Ok(());
        };
        let words: Vec<_> = line.split_whitespace().collect();
        let outcome = match words[..] {
            [] => Ok(()),
            ["quit" | "exit"] => return Ok(()),
            ["help"] => {
                println!("{SHELL_HELP}");
                Ok(())
            }
            ["stop"] => table.halt().await,
            ["level"] => table.level().await,
            ["status"] => status(table).await,
            [name @ ("rotate" | "tilt" | "speed"), value] => match value.parse() {
                Ok(value) => match name {
                    "rotate" => rotate(table, value).await,
                    "tilt" => tilt(table, value).await,
                    _ => table.set_turn_s(value).await,
                },
                Err(_) => {
                    println!("{value} isn't a number.");
                    Ok(())
                }
            },
            [frame] if frame.starts_with('+') => {
                table.raw(frame).await.map(|reply| println!("{reply}"))
            }
            _ => {
                println!("I don't know that one. Type help for the commands.");
                Ok(())
            }
        };
        match outcome {
            Ok(()) => {}
            Err(TableError::Stopped) => {
                println!("Stopped.");
                stop.reset();
            }
            Err(error @ TableError::Link(_)) => return Err(error.into()),
            Err(error) => println!("{error}"),
        }
    }
}

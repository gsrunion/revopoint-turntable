//! A window that drives the table, for when a terminal isn't at hand.
//!
//! It is a thin skin over [`Controller`], the same actor the web page talks to,
//! so the two can't drift apart. The actor brings its own runtime thread, so
//! all that's left here is the eframe event loop.

use std::time::Duration;

use eframe::egui::{self, RichText, Vec2};

use crate::control::{self, Action, Controller, SweepRequest};

/// Open the window and block until it closes.
pub fn run(options: control::Options) -> anyhow::Result<()> {
    let controller = Controller::spawn(options);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([460.0, 760.0])
            .with_min_inner_size([400.0, 560.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Revopoint Turntable",
        options,
        Box::new(move |_| Ok(Box::new(TableApp::new(controller)))),
    )
    .map_err(|error| anyhow::anyhow!("the window could not open: {error}"))?;
    Ok(())
}

struct TableApp {
    controller: Controller,
    rotate_deg: f64,
    tilt_deg: f64,
    turn_s: f64,
    sweep_stops: u32,
    sweep_tilts: String,
    sweep_dwell: f64,
    sweep_exec: String,
}

impl TableApp {
    fn new(controller: Controller) -> Self {
        let status = controller.status();
        Self {
            controller,
            rotate_deg: 30.0,
            tilt_deg: 10.0,
            turn_s: status.turn_s,
            sweep_stops: 36,
            sweep_tilts: "0".into(),
            sweep_dwell: 1.0,
            sweep_exec: String::new(),
        }
    }
}

impl eframe::App for TableApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let status = self.controller.status();
        // Poll the actor even when nothing was clicked, so a finished move shows up.
        ctx.request_repaint_after(Duration::from_millis(250));
        let busy = status.busy.is_some();

        egui::TopBottomPanel::top("status").show(ctx, |ui| {
            ui.horizontal(|ui| {
                let (dot, text) = if status.connected {
                    (egui::Color32::from_rgb(63, 191, 111), "connected")
                } else {
                    (egui::Color32::from_rgb(224, 85, 85), "disconnected")
                };
                let (dot, _) = if status.simulate {
                    (egui::Color32::from_rgb(224, 160, 60), "simulated")
                } else {
                    (dot, text)
                };
                ui.colored_label(dot, "●");
                ui.label(format!("{} · {text}", status.device));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(format!("{:.1} s/turn", status.turn_s));
                });
            });
            if let Some(error) = &status.error {
                ui.colored_label(egui::Color32::from_rgb(240, 120, 120), error);
            }
        });

        egui::TopBottomPanel::bottom("stop").show(ctx, |ui| {
            ui.add_space(4.0);
            let stop = ui.add(
                egui::Button::new(RichText::new("STOP").size(22.0).strong())
                    .min_size(Vec2::new(ui.available_width(), 44.0))
                    .fill(egui::Color32::from_rgb(124, 36, 48)),
            );
            if stop.clicked() {
                self.controller.halt();
            }
            if let Some(busy_text) = &status.busy {
                ui.label(RichText::new(busy_text).color(egui::Color32::from_rgb(224, 160, 60)));
            }
            if let Some(sweep) = &status.sweep {
                let fraction = sweep.index as f32 / sweep.total.max(1) as f32;
                ui.add(
                    egui::ProgressBar::new(fraction)
                        .text(format!("sweep {}/{}", sweep.index, sweep.total)),
                );
            }
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
                rotation(ui, &status, self, busy);
                ui.add_space(8.0);
                tilt(ui, &status, self, busy);
                ui.add_space(8.0);
                speed(ui, self, busy);
                ui.add_space(8.0);
                sweep(ui, &status, self, busy);
                ui.add_space(8.0);
                log(ui, &status);
            });
        });
    }
}

fn rotation(ui: &mut egui::Ui, status: &control::Status, app: &mut TableApp, busy: bool) {
    ui.group(|ui| {
        ui.label(RichText::new("Rotation").strong());
        let heading = status.heading.map_or("–".into(), |h| format!("{h:.1}°"));
        ui.label(RichText::new(heading).size(34.0).strong());
        ui.horizontal(|ui| {
            for degrees in [-90.0, -45.0, -10.0, -1.0] {
                let button = ui.add_enabled(!busy, egui::Button::new(format!("{degrees}")));
                if button.clicked() {
                    app.controller.send(Action::Rotate { degrees });
                }
            }
            for degrees in [1.0, 10.0, 45.0, 90.0] {
                let button = ui.add_enabled(!busy, egui::Button::new(format!("+{degrees}")));
                if button.clicked() {
                    app.controller.send(Action::Rotate { degrees });
                }
            }
        });
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut app.rotate_deg).speed(0.5).suffix("°"));
            if ui.add_enabled(!busy, egui::Button::new("Turn by that")).clicked() {
                app.controller.send(Action::Rotate { degrees: app.rotate_deg });
            }
            if ui.button("Refresh").clicked() {
                app.controller.send(Action::Refresh);
            }
        });
    });
}

fn tilt(ui: &mut egui::Ui, status: &control::Status, app: &mut TableApp, busy: bool) {
    let limit = status.tilt_limit_deg;
    ui.group(|ui| {
        ui.label(RichText::new("Tilt").strong());
        let shown = status.tilt.map_or("unknown".into(), |t| format!("{t:.1}°"));
        ui.label(format!("{shown}  (by time, not measured)"));
        ui.horizontal(|ui| {
            for degrees in [-limit, -10.0, 0.0, 10.0, limit] {
                let label = if degrees == 0.0 { "Level".into() } else { format!("{degrees:+}") };
                let button = ui.add_enabled(!busy, egui::Button::new(label));
                if button.clicked() {
                    app.controller.send(Action::Tilt { degrees });
                }
            }
        });
        ui.horizontal(|ui| {
            ui.add_enabled(
                !busy,
                egui::DragValue::new(&mut app.tilt_deg)
                    .range(-limit..=limit)
                    .speed(0.5)
                    .suffix("°"),
            );
            if ui.add_enabled(!busy, egui::Button::new("Tilt to that")).clicked() {
                app.controller.send(Action::Tilt { degrees: app.tilt_deg });
            }
        });
    });
}

fn speed(ui: &mut egui::Ui, app: &mut TableApp, busy: bool) {
    ui.group(|ui| {
        ui.label(RichText::new("Speed").strong());
        ui.horizontal(|ui| {
            ui.label("seconds per full turn");
            ui.add(
                egui::DragValue::new(&mut app.turn_s)
                    .range(crate::protocol::FASTEST_TURN_S..=300.0)
                    .speed(0.5)
                    .suffix(" s"),
            );
            if ui.add_enabled(!busy, egui::Button::new("Set")).clicked() {
                app.controller.send(Action::SetTurnS { seconds: app.turn_s });
            }
        });
    });
}

fn sweep(ui: &mut egui::Ui, status: &control::Status, app: &mut TableApp, busy: bool) {
    ui.group(|ui| {
        ui.label(RichText::new("Sweep").strong());
        ui.horizontal(|ui| {
            ui.label("stops");
            ui.add(egui::DragValue::new(&mut app.sweep_stops).range(1..=3600));
            ui.label("dwell");
            ui.add(egui::DragValue::new(&mut app.sweep_dwell).range(0.0..=60.0).suffix(" s"));
        });
        ui.horizontal(|ui| {
            ui.label("tilts");
            ui.add(egui::TextEdit::singleline(&mut app.sweep_tilts).hint_text("-20, 0, 20"));
        });
        ui.horizontal(|ui| {
            ui.label("per-stop");
            ui.add(
                egui::TextEdit::singleline(&mut app.sweep_exec)
                    .hint_text("shell command, optional (localhost only over web)"),
            );
        });
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new("Start sweep")).clicked() {
                let tilts: Option<Vec<f64>> =
                    app.sweep_tilts.split(',').map(|t| t.trim().parse::<f64>().ok()).collect();
                let request = SweepRequest {
                    stops: app.sweep_stops,
                    tilts: tilts.unwrap_or_default(),
                    dwell: Duration::from_secs_f64(app.sweep_dwell.max(0.0)),
                    exec: (!app.sweep_exec.trim().is_empty()).then(|| app.sweep_exec.clone()),
                };
                if let Err(problem) = request.check(status.tilt_limit_deg) {
                    app.controller.report(problem);
                } else {
                    app.controller.send(Action::Sweep(request));
                }
            }
            if status.sweep.is_some() && ui.button("Stop sweep").clicked() {
                app.controller.halt();
            }
        });
    });
}

fn log(ui: &mut egui::Ui, status: &control::Status) {
    ui.group(|ui| {
        ui.label(RichText::new("Log").strong());
        egui::ScrollArea::vertical().max_height(160.0).show(ui, |ui| {
            for line in status.log.iter().rev().take(60) {
                ui.label(RichText::new(&line.text).monospace().size(12.0));
            }
        });
    });
}

//! Serve a control page and a small JSON API over HTTP.
//!
//! The page is one embedded file with no build step; the API is a handful of
//! `POST`s that queue an [`Action`] and a `GET` that reads the [`Status`].
//! Everything is answered from the control actor, so the browser and the CLI
//! rules can't disagree.

use std::net::SocketAddr;
use std::time::Duration;

use anyhow::{Context, Result};
use axum::extract::{Query, State};
use axum::http::StatusCode;
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::Deserialize;

use crate::control::{self, Action, Controller, SweepRequest};

const PAGE: &str = include_str!("../web/index.html");

#[derive(Clone)]
struct AppState {
    controller: Controller,
    /// Whether a per-stop shell command is allowed: only from localhost.
    allow_exec: bool,
}

/// Start serving and never return, until the process is stopped.
pub async fn serve(options: control::Options, addr: SocketAddr, open_browser: bool) -> Result<()> {
    let controller = Controller::spawn(options);
    let state = AppState { controller: controller.clone(), allow_exec: addr.ip().is_loopback() };
    let app = Router::new()
        .route("/", get(page))
        .route("/api/state", get(state_json))
        .route("/api/rotate", post(rotate))
        .route("/api/tilt", post(tilt))
        .route("/api/level", post(level))
        .route("/api/stop", post(stop))
        .route("/api/speed", post(speed))
        .route("/api/sweep", post(sweep))
        .route("/api/reconnect", post(reconnect))
        .with_state(state);

    let listener = tokio::net::TcpListener::bind(addr)
        .await
        .with_context(|| format!("can't listen on {addr}"))?;
    let addr = listener.local_addr()?;
    println!("Turntable control: http://{addr}");
    println!("Ctrl-C stops the web page; the STOP button stops the table.");
    if open_browser {
        open_in_browser(&format!("http://{addr}"));
    }
    axum::serve(listener, app).await.context("the web server stopped")?;
    Ok(())
}

fn open_in_browser(url: &str) {
    let (program, args): (&str, &[&str]) = if cfg!(target_os = "macos") {
        ("open", &[url])
    } else if cfg!(windows) {
        ("cmd", &["/C", "start", "", url])
    } else {
        ("xdg-open", &[url])
    };
    let _ = std::process::Command::new(program).args(args).spawn();
}

async fn page() -> impl IntoResponse {
    Html(PAGE)
}

async fn state_json(State(state): State<AppState>) -> impl IntoResponse {
    Json(state.controller.status())
}

#[derive(Deserialize)]
struct Degrees {
    degrees: f64,
}

async fn rotate(State(state): State<AppState>, Query(q): Query<Degrees>) -> Response {
    if !q.degrees.is_finite() {
        return bad("degrees must be a number");
    }
    state.controller.send(Action::Rotate { degrees: q.degrees });
    accepted()
}

async fn tilt(State(state): State<AppState>, Query(q): Query<Degrees>) -> Response {
    if !q.degrees.is_finite() {
        return bad("degrees must be a number");
    }
    state.controller.send(Action::Tilt { degrees: q.degrees });
    accepted()
}

async fn level(State(state): State<AppState>) -> Response {
    state.controller.send(Action::Level);
    accepted()
}

async fn stop(State(state): State<AppState>) -> Response {
    state.controller.halt();
    accepted()
}

#[derive(Deserialize)]
struct Seconds {
    seconds: f64,
}

async fn speed(State(state): State<AppState>, Query(q): Query<Seconds>) -> Response {
    if !q.seconds.is_finite() {
        return bad("seconds must be a number");
    }
    state.controller.send(Action::SetTurnS { seconds: q.seconds });
    accepted()
}

#[derive(Deserialize)]
struct SweepQuery {
    stops: u32,
    /// Comma-separated tilts, as on the command line.
    tilts: String,
    #[serde(default)]
    dwell: Option<f64>,
    #[serde(default)]
    exec: Option<String>,
}

async fn sweep(State(state): State<AppState>, Query(q): Query<SweepQuery>) -> Response {
    let Ok(tilts) = q.tilts.split(',').map(|t| t.trim().parse::<f64>()).collect::<Result<_, _>>()
    else {
        return bad("tilts must be a comma-separated list of numbers");
    };
    let exec = q.exec.filter(|e| !e.trim().is_empty());
    if exec.is_some() && !state.allow_exec {
        return bad("a per-stop command is only accepted when listening on localhost");
    }
    let request = SweepRequest {
        stops: q.stops,
        tilts,
        dwell: Duration::try_from_secs_f64(q.dwell.unwrap_or(1.0)).unwrap_or_default(),
        exec,
    };
    let limit = state.controller.status().tilt_limit_deg;
    if let Err(problem) = request.check(limit) {
        return bad(&problem);
    }
    state.controller.send(Action::Sweep(request));
    accepted()
}

async fn reconnect(State(state): State<AppState>) -> Response {
    state.controller.send(Action::Reconnect);
    accepted()
}

fn accepted() -> Response {
    (StatusCode::ACCEPTED, Json(serde_json::json!({ "ok": true }))).into_response()
}

fn bad(problem: &str) -> Response {
    (StatusCode::BAD_REQUEST, Json(serde_json::json!({ "ok": false, "error": problem })))
        .into_response()
}

# revopoint-turntable

[![CI](https://github.com/gsrunion/revopoint-turntable/actions/workflows/ci.yml/badge.svg)](https://github.com/gsrunion/revopoint-turntable/actions/workflows/ci.yml)
[![Release](https://github.com/gsrunion/revopoint-turntable/actions/workflows/release.yml/badge.svg)](https://github.com/gsrunion/revopoint-turntable/releases/tag/continuous)

Drive the Revopoint Dual Axis Turntable over Bluetooth LE, from the command
line or from a web page. It turns the platter, tilts it, and steps through
every camera position of a scan, running a command of yours at each stop.
The web surface also speaks plain JSON, so scripts and home automation can
drive the table too.

It also writes down what is known about the table's protocol: see [docs/PROTOCOL.md](docs/PROTOCOL.md).

> **This program has not been run on a real table yet.** The protocol rules and timings come from other software that has. Everything here has been tested only against the simulated table in `src/sim.rs`. Start with [First run on a real table](#first-run-on-a-real-table).

## Install

Prebuilt binaries for macOS, Windows and Linux are in [the latest
release](https://github.com/gsrunion/revopoint-turntable/releases/tag/continuous):
unpack one and put `revopoint-turntable` on your PATH. The Linux builds run on
Debian 12 / Ubuntu 24.04 and newer, on 64-bit x86 and on ARM (Raspberry Pi 3,
4 and 5 running 64-bit Raspberry Pi OS).

Or build it yourself. You need [Rust](https://rustup.rs) 1.89 or later. On Debian or Ubuntu, also run `sudo apt install libdbus-1-dev pkg-config`.

```sh
git clone https://github.com/gsrunion/revopoint-turntable
cd revopoint-turntable
cargo install --path .
```

On macOS, allow your terminal app under System Settings > Privacy & Security > Bluetooth.

The table accepts one connection at a time, so close any other app that uses it.

## Use

```sh
revopoint-turntable scan                 # find the table
revopoint-turntable rotate 90            # turn from where it is, and wait until it is still
revopoint-turntable tilt -10             # tilt, where 0 is level
revopoint-turntable level
revopoint-turntable stop
revopoint-turntable shell                # several commands over one connection
```

Ctrl-C stops the table where it is.

Add `--simulate` to try any of these, except `scan`, without a table. Add `--verbose` to see each command and reply.

### Web page

```sh
revopoint-turntable web            # serves http://127.0.0.1:8712 and opens a browser
revopoint-turntable web --addr 0.0.0.0:8712 --no-browser   # reachable from the LAN
```

One page, no install on the phone or laptop you point at it: heading and tilt
readouts, turn and tilt buttons, speed, a sweep form with a progress bar, a
big STOP, and a log. It polls the table's state twice a second. A per-stop
sweep command is accepted only when listening on localhost, since it runs a
shell command on this machine.

The page is just a client of a small JSON API, which is there for scripts and
home automation as well:

```sh
curl -X POST 'localhost:8712/api/rotate?degrees=90'
curl -s localhost:8712/api/state          # heading, tilt, busy, sweep progress, log
```

`/api/rotate`, `/api/tilt`, `/api/level`, `/api/stop`, `/api/speed`,
`/api/sweep` and `/api/reconnect` take a request and return at once; the
result shows up in `/api/state`. The web surface and the CLI obey the same
motion rules, and the table accepts one connection at a time, so run one
surface at a time.

### Scan sweep

```sh
revopoint-turntable sweep --stops 36 --tilts -20,-10,0,10,20 \
    --exec 'gphoto2 --capture-image-and-download --filename "$TABLE_INDEX.jpg"' \
    --log poses.jsonl
```

This makes a full turn at each tilt. At each stop it waits for the platter to be still, waits another second (`--dwell`), and runs the command. The command gets these variables:

| Variable | Meaning |
| --- | --- |
| `TABLE_INDEX`, `TABLE_TOTAL` | Stop number, from 1, and how many there are |
| `TABLE_TILT` | Tilt in degrees |
| `TABLE_ROTATION` | Planned rotation since the start of the turn |
| `TABLE_HEADING` | Rotation the table reported, from -180 to 180. Zero is where it powered up |

If the command fails, the sweep ends there and the table stays put. `--dry-run` shows the number of stops and the expected time.

### Things to know

- **Tilt is blind.** The table's tilt reading is stuck, so the tool goes by time. A new connection doesn't know the current tilt, so `tilt` levels the table first. If you know the tilt, `--from` skips that. In `shell` and `sweep` the tilt is remembered.
- **Levelling from an unknown tilt is one quick move.** Other tilt moves go in 2 degree steps, so an object doesn't slide.
- **Tilt stops at 20 degrees** either side of level. `--full-tilt` allows the full 30.
- **Speed is seconds per turn.** `--turn-time 17.5` is the fastest, and bigger is slower.
- **Zero is wherever the table powered up.** Losing power resets it.

## First run on a real table

`check` tries the assumptions this tool rests on and says which ones hold:

```sh
revopoint-turntable --verbose check           # turning, speed and stopping
revopoint-turntable --verbose check --tilt    # tilt too. Take everything off the table first
```

These are still open:

1. **First contact.** The retries were tuned on Apple's Bluetooth stack. Linux may behave differently.
2. **Direction.** Which way the platter turns for a positive angle, and which edge drops for a positive tilt.
3. **Stopping.** Whether `STOP` halts a turn and a tilt partway, and what the table reads afterwards.
4. **Tilt timing.** Whether 8.8 degrees a second holds with a load on.
5. **A live tilt reading.** `+QR,TILTVALUE;` followed the tilt on a 2022 firmware. If it does so on yours, the timed waits can go. `check --tilt` tests this.
6. **After a dropped link.** The tool ends with an error. Whether the table finishes its move is unknown.

## Library

The motion rules are a library too, for apps that want the table inside
something bigger. Depend on it by git for now:

```toml
[dependencies]
revopoint-turntable = { git = "https://github.com/gsrunion/revopoint-turntable" }
```

Two levels to enter at: `table::Table` is the motion rules over any
`transport::Transport`, and `control::Controller` is the actor the web surface
uses, for programs that must not block on a long move.

```rust
use revopoint_turntable::{ble::BleTransport, protocol::ADVERTISED_NAME, table::*};
use std::time::Duration;

let link = BleTransport::new(ADVERTISED_NAME, Duration::from_secs(10));
let mut table = Table::new(Box::new(link), Tuning::default(), StopSwitch::default());
table.open().await?;
table.rotate_by(30.0).await?;
table.tilt_to(10.0).await?;
table.close().await;
```

| File | Holds |
| --- | --- |
| `src/protocol.rs` | Frames, replies and angle arithmetic, with no I/O |
| `src/table.rs` | Motion rules: first contact, settling, tilt steps, stopping |
| `src/sweep.rs` | Camera positions of a scan |
| `src/ble.rs` | Bluetooth link, using [btleplug](https://github.com/deviceplug/btleplug) |
| `src/sim.rs` | Simulated table |
| `src/control.rs` | One actor that owns the table; the web surface sends it actions |
| `src/web.rs` | HTTP server: the page and a small JSON API |
| `web/index.html` | The control page, one file with no build step |

`cargo test` runs the motion rules against the simulated table. It needs no Bluetooth.

## Licence

MIT, see [LICENSE](LICENSE). Not affiliated with Revopoint.

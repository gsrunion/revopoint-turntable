# Turntable protocol

What is known about driving the Revopoint Dual Axis Turntable (A230 and A230-II) over Bluetooth LE, and how well each part is known.

- **Measured:** observed on our table with other software, and written up in the [OpenScan3 fork's notes](https://github.com/gsrunion/OpenScan3/blob/feat/revopoint-turntable/docs/REVOPOINT_TURNTABLE.md).
- **Logged:** seen in a [serial log from 2022](https://github.com/opensourcemanufacturing/Revopoint-Dual-Turntable/blob/main/revoscan-turntable-serial-dump.txt) that opensourcemanufacturing published. It shows Revopoint's own app driving another table, with firmware V202208061110.
- **Assumed:** a guess that fits, not yet tested.

## Link

| Fact | Known from |
| --- | --- |
| The table advertises the name `REVO_DUAL_AXIS_TABLE` | Measured, logged |
| It advertises `FFE1`, not the service `FFE0`, so scan without a service filter | Measured |
| Commands are written to characteristic `FFE1` without a response | Measured |
| Replies arrive as notifications on `FFE1`. `02F00000-0000-0000-0000-00000000FF02` notifies too | Measured |
| A command sent before notifications are on loses its reply. Wait 0.4 s after subscribing | Measured |
| The first command can go unanswered. Retry `STOP`, then reconnect | Measured |
| One connection at a time | Measured |
| A command may be split over several writes. The firmware joins it up at the `;` | Logged |
| After power-up the table runs its tilt from end to end, and starts advertising about 18 s in | Logged |

## Frames

Upper-case ASCII, no spaces, from `+` to `;`.

| Command | Does |
| --- | --- |
| `+CT,TURNANGLE=<degrees>;` | Turns by a signed angle from where it is |
| `+CT,TURNSPEED=<seconds>;` | Sets the time for a full turn. Bigger is slower |
| `+CT,TURNCONTINUE=<-1, 0 or 1>;` | Turns without end. From [librevolve](https://github.com/gyordanov/librevolve), not used here |
| `+CT,TOZERO;` | Turns back to the power-up heading. Not used here |
| `+CT,STOP;` | Stops turning |
| `+CR,TILTVALUE=<degrees>;` | Tilts to an absolute angle, from -30 to 30 |
| `+CR,TILTSPEED=<seconds>;` | Sets the time for 60 degrees of tilt. See below |
| `+CR,TOZERO;` | Levels the table |
| `+CR,STOP;` | Stops tilting |

| Query | Answers |
| --- | --- |
| `+QT,CHANGEANGLE;` | Heading |
| `+QT,TURNSPEED;` | `35.7,90.0,2.0` (logged). Doesn't show a speed that was just set (measured) |
| `+QR,TILTANGLE;` | `-30,30,0.3` whatever the tilt (measured) |
| `+QR,TILTVALUE;` | Live tilt (logged). Not yet tried on our table |
| `+QR,TILTSPEED;` | `6.8,90.0,1.0` (logged) |

Replies are `+OK;`, `+DATA=<value>[,<value>...];` or `+FAIL,ERR=<code>;`. They never say which command they answer.

- With several values, the last one is current. The first two look like the allowed range.
- `-30,30,x` can only be about tilt. Never accept it as a heading.
- One notification can carry part of a reply, or two replies. An earlier app that missed the second one lost about 3 s at each stop.
- Error `004` means the speed can't change while the table moves. Error `007` came back for a tilt speed below the minimum.

## Turning

- There is no "finished" message. Poll the heading every 0.25 s and call it still once it stays within 0.3 degrees for 0.5 s (measured).
- The same heading can read as `-156.5` or `203.5` (measured). Wrap every reading before comparing.
- Zero is the heading at power-up, and losing power resets it (measured).
- A reading takes the sign of the commanded turn (logged). Which way that is, seen from above, is not written down anywhere yet.
- On our table, a turn of 8 stops came back within 0.02 degrees by its own reading.

**This tool adds one rule:** it doesn't trust "still" until the turn could have finished at top speed. Otherwise a slow start, or a full turn that ends where it began, could pass for a finished move.

## Tilting

- The reading is stuck, so nothing confirms where the table is (measured, for `+QR,TILTANGLE;`).
- The motor runs at about 8.8 degrees a second, whatever speed is set (measured).
- So a move goes in steps of 2 degrees. Each waits `step / 8.8 x 1.3 + 0.3 s`, plus 0.8 s for the object to settle, and the whole move ends with 1 s more.
- Levelling from an unknown tilt waits as if it came from 30 degrees.
- Our notes recommend staying within 20 degrees, because a loose object can slide off beyond that.

## Where the sources disagree

| | Our table | 2022 log and community notes |
| --- | --- | --- |
| Fastest turn | 17.5 s | 35.64 s |
| Tilt speed setting | Accepted from 40 up, and ignored | Works. Set to 10, the table tilted at about 6 degrees a second |
| Tilt reading | Stuck, using `+QR,TILTANGLE;` | Live, using `+QR,TILTVALUE;` |

Different firmware could explain all three. The third might only be a matter of which query was used.

Because the tilt speed setting may work on other tables, **this tool never sends it**. The timed waits rely on the tilt running at full speed.

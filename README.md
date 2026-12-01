# devrel:mentorpi

Viam module for the Hiwonder MentorPi (M1 mecanum, A1 Ackermann). Talks directly to the RRC Lite STM32 board on `/dev/rrc`; no ROS.

## Models

### devrel:mentorpi:base

```json
{ "drive": "mecanum" }
```

| Attribute | Default | Notes |
|---|---|---|
| `drive` | required | `mecanum` (M1) or `ackermann` (A1) |
| `serial_path` | `/dev/rrc` | |
| `wheelbase_m`, `track_m`, `wheel_diameter_m` | M1: 0.1368 / 0.1446 / 0.065; A1: 0.145 / 0.133 / 0.067 | |
| `linear_scale`, `angular_scale` | 1.0 | commanded ÷ measured; e.g. asked 1000 mm, went 930 mm → 1.075 |
| `max_linear_mps`, `max_angular_rads` | 0.2, 0.5 | full-scale for `SetPower` |
| `watchdog_ms` | 500 | 0 disables; otherwise ≥ 200 |

A1 cannot spin in place: `Spin`, and `SetVelocity` with zero linear and nonzero angular, return an error. `SetPower` with only angular steers the front wheels without driving.

### devrel:mentorpi:imu, devrel:mentorpi:battery

```json
{}
```

Optional `serial_path`. All three models share one serial connection.

## Setup notes

- `/dev/rrc` is a udev symlink from Hiwonder's image. On a stock OS the board (CH9102, USB id `1a86:55d4`) shows up as `/dev/ttyACM0` or `/dev/ttyUSB0`: set `serial_path`, or add a rule such as `SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", SYMLINK+="rrc"` in `/etc/udev/rules.d/99-rrc.rules`.
- On Ubuntu, `brltty` can grab CH34x/CH910x serial chips and make the device disappear; `sudo apt remove brltty` if so.
- If keyboard driving from the control tab stops after ~0.5 s per keypress, the control tab isn't resending commands; set `"watchdog_ms": 0`.
- Mecanum strafe direction and Ackermann steering direction/centre are fixed in code (`base.go`, `kinematics.go`); if the bench shows one reversed, it's a one-character sign change.

## Develop

`make test` runs the unit tests. `make module.tar.gz` cross-compiles for the Pi.
`testdata/vectors.json` comes from Hiwonder's own code; see `testdata/gen_vectors.py`.

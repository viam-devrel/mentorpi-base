# devrel:mentorpi

Viam module for the Hiwonder MentorPi (M1 mecanum, A1 Ackermann). Talks directly to the RRC Lite STM32 board over USB serial (`/dev/ttyACM0`); no ROS.

## Models

### devrel:mentorpi:base

```json
{ "drive": "mecanum" }
```

| Attribute | Default | Notes |
|---|---|---|
| `drive` | required | `mecanum` (M1) or `ackermann` (A1) |
| `serial_path` | `/dev/ttyACM0` | |
| `wheelbase_m`, `track_m`, `wheel_diameter_m` | M1: 0.1368 / 0.1446 / 0.065; A1: 0.145 / 0.133 / 0.067 | |
| `linear_scale`, `angular_scale` | 1.0 | commanded ÷ measured; e.g. asked 1000 mm, went 930 mm → 1.075 |
| `max_linear_mps`, `max_angular_rads` | 0.2, 0.5 | full-scale for `SetPower` |
| `watchdog_ms` | 0 (off) | stop if no command arrives for this long; 0 or ≥ 200. viam-server already stops the base when the commanding client disconnects |
| `max_steer_deg` | 29 | A1 only. 29 for 2024 hardware; up to 40 for the 2025 A1 |

A1 cannot spin in place: `Spin`, and `SetVelocity` with zero linear and nonzero angular, return an error. `SetPower` with only angular steers the front wheels without driving. Steering is limited to `max_steer_deg` (default 29°, ±322 µs around 1500, as in Hiwonder's 2024 code; the 2025 A1 supports 40°).

### devrel:mentorpi:imu, devrel:mentorpi:battery

```json
{}
```

Optional `serial_path`. The base, imu, battery and odometry models share one serial connection.

### devrel:mentorpi:odometry

```json
{}
```

Optional `serial_path`; shares the board connection.
- **LinearVelocity:** the base's last requested velocity.
- **AngularVelocity:** the gyro z rate with its learned bias removed.
- **Orientation:** yaw integrated from the gyro at the IMU's rate.

All values are in Viam axes: +Y forward, +X right, yaw counterclockwise from where the module started. Readings also carry `odom_yaw_deg`.

There are no wheel encoders, so this is dead reckoning. While the base has been commanded to zero for 1 s, yaw is held and the gyro bias is re-learned, so a robot pushed by hand doesn't register. Built for [nav-stack](https://github.com/viam-labs/nav-stack): use it as both `movement_sensor` and `heading_sensor`.

### devrel:mentorpi:lidar

```json
{ "serial_path": "/dev/ttyUSB0" }
```

`serial_path` is optional and defaults to `/dev/ttyUSB0`. Works with the LDROBOT LD19 and the YDLIDAR T-mini Plus/Pro, both at 230400 baud. The protocol is detected from the first valid packet. `GetPointCloud` returns the latest full revolution (~10 Hz). In the lidar's own frame, +X is the lidar's 0° mark and +Y is 90° counterclockwise from it. Place it on the robot with the component's frame config (see `fragments/mentorpi-m1-nav.json`).

The MentorPi M1's T-mini sits behind a CH340 adapter (`1a86:7523`), and an LD19 uses a CP2102 (`10c4:ea60`). Both show up as `ttyUSB*`. If another USB serial device could take `ttyUSB0`, pin the lidar with a udev symlink and set `serial_path` to it:

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ldlidar"
```

Don't point the lidar at the board's port. viam-server runs as root, which can open a port another process already holds. The lidar would reset the board link to 230400 baud, and the IMU would go stale and base commands would be garbled with no clear error.

Check the vendor and product IDs with `lsusb` first: other CH340 or CP210x devices share them. If so, match `KERNELS==` on the USB port path instead, as Hiwonder's rule does.

### devrel:mentorpi:depth_camera

```json
{}
```

The M1's Angstrong HP60C RGB-D camera (USB `3482:6723`). Optional `video_path` (`/dev/videoN`); by default the module finds the camera by its USB id. Disable any webcam component using the same device first.

The camera's images arrive flipped top to bottom, so every output is flipped back.

- `color`: the camera's 640x480 JPEG, flipped and re-encoded.
- `depth`: 640x480 depth in mm, aligned to the colour image.
- `GetPointCloud`: one coloured point per depth sample, in mm in the colour camera's optical frame (x right, y down, z forward). Place it on the robot with the component's `frame` config.
- `GetProperties`: the colour camera's intrinsics, read from the camera's own per-unit calibration.

No vendor SDK is used. The frame format comes from the clean-room [jcfurey/hp60c_driver](https://github.com/jcfurey/hp60c_driver) (`docs/FRAME_FORMAT.md`, Apache-2.0). Depth isn't filtered (about ±20 mm frame-to-frame noise), and camera controls such as exposure aren't exposed yet.

### devrel:mentorpi:servo

```json
{ "channel": 1, "min_angle_deg": 45, "max_angle_deg": 135, "invert": true }
```

A hobby servo on one of the board's four PWM channels, such as the A1's camera pan (channel 1) and tilt (channel 2).

| Attribute | Default | Notes |
|---|---|---|
| `channel` | required | 1–4 |
| `min_angle_deg`, `max_angle_deg` | 0, 180 | `Move` outside this range returns an error |
| `invert` | false | sends 180° − angle |
| `serial_path` | `/dev/ttyACM0` | shares the board connection |

`Move` maps 0–180° to 500–2500 µs and blocks for the board's 100 ms sweep. `Position` is the last commanded angle (the servos have no feedback). A newly configured servo doesn't move until told to. Each channel can belong to one component only: an Ackermann base holds channel 3 for steering, and a second claim fails with an error naming the holder.

## Navigation (M1)

`fragments/mentorpi-m1-nav.json` sets up the M1 for nav-stack mapping and navigation, and is the source for the Viam fragment `mentorpi-m1-nav`.
Override `serial_path` for `base` and `lidar` if your devices enumerate elsewhere, and the `slam` `mode` (`mapping` to `localizing`), with fragment overrides.
The A1 is not supported by nav-stack (no Ackermann planner).

## Setup notes

- On stock Raspberry Pi OS the board (CH9102, USB id `1a86:55d4`) is `/dev/ttyACM0`, the default. Hiwonder's image also has a `/dev/rrc` symlink to it, which works as `serial_path`. If ModemManager is installed, stop it probing the board with a rule such as `SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ENV{ID_MM_PORT_IGNORE}="1"` in `/etc/udev/rules.d/99-rrc.rules`, as Hiwonder's own rule does.
- On Ubuntu, `brltty` can grab CH34x/CH910x serial chips and make the device disappear; `sudo apt remove brltty` if so.
- On the bench A1, both the rear motors and the steering ran opposite to Hiwonder's `ackermann.py`. `ackermannDriveSign` and `benchSteer` in `base.go` reverse them. Mecanum strafe direction and Ackermann steering centre are fixed in code (`base.go`, `kinematics.go`); if the bench shows one reversed, it's a one-character sign change.

## Develop

`make test` runs the unit tests. `make module.tar.gz` cross-compiles for the Pi.
`testdata/vectors.json` comes from Hiwonder's own code; see `testdata/gen_vectors.py`.

To release, publish a GitHub release whose tag is the version in plain semver (`0.1.0`, no `v`). `.github/workflows/deploy.yml` pushes `meta.json` to the registry and cloud-builds and uploads that version.

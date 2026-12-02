# devrel:mentorpi

Viam module for the Hiwonder MentorPi (M1 mecanum, A1 Ackermann). Talks directly to the RRC Lite STM32 board over USB serial (`/dev/ttyACM0`); no ROS.

## Models

| Model | API | Robot | Description |
|---|---|---|---|
| [`devrel:mentorpi:base`](#model-devrelmentorpibase) | `rdk:component:base` | M1, A1 | Mecanum (M1) or Ackermann (A1) drive |
| [`devrel:mentorpi:imu`](#model-devrelmentorpiimu) | `rdk:component:movement_sensor` | M1, A1 | The board's IMU: acceleration and angular velocity |
| [`devrel:mentorpi:battery`](#model-devrelmentorpibattery) | `rdk:component:power_sensor` | M1, A1 | Battery voltage |
| [`devrel:mentorpi:odometry`](#model-devrelmentorpiodometry) | `rdk:component:movement_sensor` | M1, A1 | Dead-reckoning velocity and gyro heading, for nav-stack |
| [`devrel:mentorpi:lidar`](#model-devrelmentorpilidar) | `rdk:component:camera` | M1 | LD19 or YDLIDAR T-mini 2D lidar point clouds |
| [`devrel:mentorpi:depth_camera`](#model-devrelmentorpidepth_camera) | `rdk:component:camera` | M1 | Angstrong HP60C RGB-D camera: colour, depth, point cloud |
| [`devrel:mentorpi:servo`](#model-devrelmentorpiservo) | `rdk:component:servo` | A1 | A PWM servo, such as the camera pan and tilt |

The base, IMU, battery, odometry and servo models share one serial connection to the board. The lidar and depth camera have their own USB devices.

## Model devrel:mentorpi:base

### Configuration

```json
{ "drive": "mecanum" }
```

### Attributes

| Attribute | Default | Notes |
|---|---|---|
| `drive` | required | `mecanum` (M1) or `ackermann` (A1) |
| `serial_path` | `/dev/ttyACM0` | |
| `wheelbase_m`, `track_m`, `wheel_diameter_m` | M1: 0.1368 / 0.1446 / 0.065; A1: 0.145 / 0.133 / 0.067 | |
| `linear_scale`, `angular_scale` | 1.0 | commanded ÷ measured; e.g. asked 1000 mm, went 930 mm → 1.075 |
| `max_linear_mps`, `max_angular_rads` | 0.2, 0.5 | full-scale for `SetPower` |
| `watchdog_ms` | 0 (off) | stop if no command arrives for this long; 0 or ≥ 200. viam-server already stops the base when the commanding client disconnects |
| `max_steer_deg` | 29 | A1 only. 29 for 2024 hardware; up to 40 for the 2025 A1 |

### Behaviour

The A1 can't spin in place: `Spin`, and `SetVelocity` with zero linear and nonzero angular, return an error. `SetPower` with only angular steers the front wheels without driving. Steering is limited to `max_steer_deg` (default 29°, as in Hiwonder's 2024 code; the 2025 A1 supports 40°). An Ackermann base holds PWM channel 3 for steering, so no servo component can use it.

## Model devrel:mentorpi:imu

### Configuration

```json
{}
```

Optional `serial_path`; shares the board connection.

### Behaviour

`LinearAcceleration` (m/s²) and `AngularVelocity` (°/s) straight from the IMU chip, in the chip's own frame. The chip is mounted rotated, so give the component a `frame` with a −90° rotation about z to line it up with the robot. Calls return an error if the board hasn't sent IMU data in the last second.

## Model devrel:mentorpi:battery

### Configuration

```json
{}
```

Optional `serial_path`; shares the board connection.

### Behaviour

`Voltage` in volts, as the board reports it. Current and power aren't measured. Calls return an error if the board hasn't reported in the last second.

## Model devrel:mentorpi:odometry

### Configuration

```json
{}
```

Optional `serial_path`; shares the board connection.

### Behaviour

- **LinearVelocity:** the base's last requested velocity.
- **AngularVelocity:** the gyro z rate with its learned bias removed.
- **Orientation:** yaw integrated from the gyro at the IMU's rate.

All values are in Viam axes: +Y forward, +X right, yaw counterclockwise from where the module started. Readings also carry `odom_yaw_deg`.

There are no wheel encoders, so this is dead reckoning. While the base has been commanded to zero for 1 s, yaw is held and the gyro bias is re-learned, so a robot pushed by hand doesn't register. Built for [nav-stack](https://github.com/viam-labs/nav-stack): use it as both `movement_sensor` and `heading_sensor`.

## Model devrel:mentorpi:lidar

### Configuration

```json
{ "serial_path": "/dev/ttyUSB0" }
```

`serial_path` is optional and defaults to `/dev/ttyUSB0`.

### Behaviour

Works with the LDROBOT LD19 and the YDLIDAR T-mini Plus/Pro, both at 230400 baud. The protocol is detected from the first valid packet. `GetPointCloud` returns the latest full revolution (~10 Hz). In the lidar's own frame, +X is the lidar's 0° mark and +Y is 90° counterclockwise from it. Place it on the robot with the component's frame config (see `fragments/mentorpi-m1-nav.json`).

### DoCommand

`{"command": "get_laser_scan"}` returns the latest revolution in the shape [nav-stack](https://github.com/viam-labs/nav-stack) reads with `scan_source: "get_laser_scan"` (or `"auto"`): `{"scans": [{"topic": "scan", "age_s": …, "message": {…}}]}`. The message is a ROS-style LaserScan in the lidar's frame: 720 ranges in metres at 0.5° steps, counter-clockwise from `angle_min` = −π, 0 where there was no return. `age_s` is how long ago the revolution completed. nav-stack places the scan by the lidar's frame config, like the point cloud.

### Device path

The MentorPi M1's T-mini sits behind a CH340 adapter (`1a86:7523`), and an LD19 uses a CP2102 (`10c4:ea60`). Both show up as `ttyUSB*`. If another USB serial device could take `ttyUSB0`, pin the lidar with a udev symlink and set `serial_path` to it:

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ldlidar"
```

Don't point the lidar at the board's port. viam-server runs as root, which can open a port another process already holds. The lidar would reset the board link to 230400 baud, and the IMU would go stale and base commands would be garbled with no clear error.

Check the vendor and product IDs with `lsusb` first: other CH340 or CP210x devices share them. If so, match `KERNELS==` on the USB port path instead, as Hiwonder's rule does.

## Model devrel:mentorpi:depth_camera

### Configuration

```json
{}
```

### Attributes

| Attribute | Default | Notes |
|---|---|---|
| `video_path` | found by USB id | `/dev/videoN`. By default the module finds the HP60C (USB `3482:6723`) itself |

Disable any webcam component using the same device first; the camera can only be opened once.

### Behaviour

The M1's Angstrong HP60C RGB-D camera. The camera's colour JPEG arrives flipped top to bottom, so it is flipped back; depth is already upright.

- `color`: the camera's 640x480 JPEG, flipped and re-encoded.
- `depth`: 640x480 depth in mm, aligned to the colour image.
- `GetPointCloud`: one coloured point per depth sample, in mm in the colour camera's optical frame (x right, y down, z forward). Place it on the robot with the component's `frame` config.
- `GetProperties`: the colour camera's intrinsics, read from the camera's own per-unit calibration.

No vendor SDK is used. The frame format comes from the clean-room [jcfurey/hp60c_driver](https://github.com/jcfurey/hp60c_driver) (`docs/FRAME_FORMAT.md`, Apache-2.0). Depth isn't filtered (about ±20 mm frame-to-frame noise), and camera controls such as exposure aren't exposed yet.

## Model devrel:mentorpi:servo

### Configuration

```json
{ "channel": 1, "min_angle_deg": 45, "max_angle_deg": 135, "invert": true }
```

### Attributes

| Attribute | Default | Notes |
|---|---|---|
| `channel` | required | 1–4 |
| `min_angle_deg`, `max_angle_deg` | 0, 180 | `Move` outside this range returns an error |
| `invert` | false | sends 180° − angle |
| `serial_path` | `/dev/ttyACM0` | shares the board connection |

### Behaviour

A hobby servo on one of the board's four PWM channels. On the A1, the camera pan is channel 1 and tilt is channel 2. With the configuration above on the A1 (and tilt as `{ "channel": 2, "min_angle_deg": 63, "max_angle_deg": 117, "invert": true }`), a larger pan angle turns the camera right and a larger tilt angle tilts it up.

`Move` maps 0–180° to 500–2500 µs and blocks for the board's 100 ms sweep. `Position` is the last commanded angle (the servos have no feedback). A newly configured servo doesn't move until told to. Each channel can belong to one component only: an Ackermann base holds channel 3 for steering, and a second claim fails with an error naming the holder.

## Navigation (M1)

`fragments/mentorpi-m1-nav.json` sets up the M1 for nav-stack mapping and navigation, and is the source for the Viam fragment `mentorpi-m1-nav`.
Override `serial_path` for `base` and `lidar` if your devices enumerate elsewhere, and the `slam` `mode` (`mapping` to `localizing`), with fragment overrides.
The fragment is M1-only. nav-stack has since added car-like (Ackermann) bases, but the A1 hasn't been set up or tested with it.

## Setup notes

- On stock Raspberry Pi OS the board (CH9102, USB id `1a86:55d4`) is `/dev/ttyACM0`, the default. Hiwonder's image also has a `/dev/rrc` symlink to it, which works as `serial_path`. If ModemManager is installed, stop it probing the board with a rule such as `SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ENV{ID_MM_PORT_IGNORE}="1"` in `/etc/udev/rules.d/99-rrc.rules`, as Hiwonder's own rule does.
- On Ubuntu, `brltty` can grab CH34x/CH910x serial chips and make the device disappear; `sudo apt remove brltty` if so.
- On the bench A1, both the rear motors and the steering ran opposite to Hiwonder's `ackermann.py`. `ackermannDriveSign` and `benchSteer` in `base.go` reverse them. Mecanum strafe direction and Ackermann steering centre are fixed in code (`base.go`, `kinematics.go`); if the bench shows one reversed, it's a one-character sign change.

## Develop

`make test` runs the unit tests. `make module.tar.gz` cross-compiles for the Pi.
`testdata/vectors.json` comes from Hiwonder's own code; see `testdata/gen_vectors.py`.

To release, publish a GitHub release whose tag is the version in plain semver (`0.1.0`, no `v`). `.github/workflows/deploy.yml` pushes `meta.json` to the registry and cloud-builds and uploads that version.

#!/usr/bin/env python3
"""Golden vectors from Hiwonder's MentorPi code.

Usage (from repo root):
  python3 -I testdata/gen_vectors.py "$HW_M1" "$HW_A1" > testdata/vectors.json

HW_M1 is a checkout of github.com/Hiwonder/MentorPi-ROS, branch MentorPi-M1.
HW_A1 is the `src` directory of the A1 kit's "Source Code.zip" from Hiwonder's
customer download (personal-use licence: never commit it). The GitHub
MentorPi-A1 branch is stale: it clamps at 45 deg and has the steering sign
reversed relative to what ships on the robot. Rerun only when Hiwonder's code changes.
"""
import json
import math
import struct
import sys
import types

m1, a1 = sys.argv[1], sys.argv[2]

# Stubs: the SDK imports pyserial; the kinematics import ROS messages.
sys.modules["serial"] = types.ModuleType("serial")


class MotorState:
    pass


class MotorsState:
    pass


msg = types.ModuleType("ros_robot_controller_msgs.msg")
msg.MotorState, msg.MotorsState = MotorState, MotorsState
pkg = types.ModuleType("ros_robot_controller_msgs")
pkg.msg = msg
sys.modules["ros_robot_controller_msgs"] = pkg
sys.modules["ros_robot_controller_msgs.msg"] = msg

sys.path.insert(0, m1 + "/driver/ros_robot_controller/ros_robot_controller")
sys.path.insert(0, m1 + "/driver/controller/controller")
import ros_robot_controller_sdk as sdk  # noqa: E402
import mecanum  # noqa: E402

sys.path.insert(0, a1 + "/driver/controller/controller")
import ackermann  # noqa: E402


class Capture:
    def __init__(self):
        self.buf = bytearray()

    def write(self, b):
        self.buf.extend(b)


board = sdk.Board.__new__(sdk.Board)
board.port = Capture()


def frame(name, call):
    board.port.buf.clear()
    call()
    return {"name": name, "hex": board.port.buf.hex()}


out = {
    "frames": [
        frame("motor_mixed", lambda: board.set_motor_speed([[1, -0.6], [2, -0.6], [3, 0.6], [4, 0.6]])),
        frame("motor_zero", lambda: board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])),
        frame("servo3_1500", lambda: board.pwm_servo_set_position(0.02, [[3, 1500]])),
        frame("servo3_1944", lambda: board.pwm_servo_set_position(0.02, [[3, 1944]])),
        # Board-to-host frames use the same layout; build them with buf_write.
        frame("imu", lambda: board.buf_write(7, struct.pack("<6f", 0.01, -0.02, 1.0, 0.5, -1.5, 2.25))),
        frame("sys_battery", lambda: board.buf_write(0, bytes([0x04]) + struct.pack("<H", 7400))),
    ],
    "mecanum": [],
    "ackermann": [],
}

mc = mecanum.MecanumChassis(wheelbase=0.1368, track_width=0.1446, wheel_diameter=0.065)
for vx, vy, w in [(0.2, 0, 0), (0, 0.2, 0), (0, 0, 0.5), (0.1, -0.05, 0.3), (-0.15, 0.1, -0.4), (0, 0, 0)]:
    rps = [m.rps for m in mc.set_velocity(vx, vy, w).data]
    out["mecanum"].append({"vx": vx, "vy": vy, "w": w, "rps": rps})

ac = ackermann.AckermannChassis()  # defaults 0.145 / 0.133 / 0.067
for vx, w in [(0.2, 0), (0.2, 0.5), (0.2, -0.5), (0.1, 0.3), (-0.15, 0.3), (-0.1, -0.2), (0.2, 1.0)]:
    if abs(math.atan(0.145 * w / vx)) > math.radians(29):
        continue  # Hiwonder's clamp is one-sided (always +29); we diverge on purpose
    servo, motors = ac.set_velocity(vx, w)
    out["ackermann"].append({"vx": vx, "w": w, "servo": servo, "rps": [m.rps for m in motors.data]})

json.dump(out, sys.stdout, indent=1)
print()

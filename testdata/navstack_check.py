#!/usr/bin/env python3
"""Cross-check our odometry/lidar outputs against nav-stack's own parsers (spec 2, Testing).

Usage (from repo root), after `go test -run WriteNavstackInputs -update .`:
  VENV=$(mktemp -d)/navcheck   # anywhere outside the repo
  python3 -m venv "$VENV" && "$VENV/bin/pip" install -r "$NAV/requirements.txt"
  "$VENV/bin/python" -I testdata/navstack_check.py "$NAV"

NAV is a checkout of github.com/viam-labs/nav-stack. Rerun when nav-stack changes.
"""
import asyncio
import base64
import json
import math
import os
import sys
from types import SimpleNamespace as NS

HERE = os.path.dirname(os.path.abspath(__file__))
NAV = os.path.abspath(sys.argv[1])
sys.path.insert(0, NAV)

from viam.proto.common import Orientation  # noqa: E402

from src import viam_frames  # noqa: E402
from src.config import SlamConfig  # noqa: E402
from src.geom.conversions import parse_pcd  # noqa: E402
from src.odom import source  # noqa: E402

D = json.load(open(os.path.join(HERE, "navstack_inputs.json")))
failed = False


def report(name, fn):
    global failed
    try:
        msg = fn()
    except Exception as e:  # noqa: BLE001
        failed = True
        print(f"FAIL {name}: {e!r}")
        return
    print(msg if msg and msg.startswith("SKIP") else f"ok   {name}" + (f" ({msg})" if msg else ""))


class Stub:
    def __init__(self, **kw):
        self.kw = kw

    async def get_properties(self):
        return NS(
            linear_velocity_supported="lv" in self.kw,
            angular_velocity_supported="av" in self.kw,
            linear_acceleration_supported=False,
            orientation_supported="orient" in self.kw,
            position_supported=False,
            compass_heading_supported=False,
        )

    async def get_linear_velocity(self):
        return NS(x=self.kw["lv"][0], y=self.kw["lv"][1], z=self.kw["lv"][2])

    async def get_angular_velocity(self):
        return NS(x=0.0, y=0.0, z=self.kw["av"])

    async def get_orientation(self):
        return self.kw["orient"]

    async def get_readings(self):
        return self.kw["readings"]


def forward_drive():
    t = [0.0]
    odom = source.TypedMovementSensorOdom(
        Stub(lv=D["linear_velocity"], av=D["angular_velocity_z"]), clock=lambda: t[0]
    )
    pose = None
    for _ in range(10):
        t[0] += 0.1
        pose = asyncio.run(odom.read()).pose
    assert pose.x > 0 and abs(pose.y) < 1e-6, f"pose x={pose.x} y={pose.y}"
    return f"x={pose.x:.3f} y={pose.y:.1e}"


def heading_degrees():
    ov = D["orientation_ov_deg"]
    o = Orientation(o_x=ov["x"], o_y=ov["y"], o_z=ov["z"], theta=ov["th"])
    readings = {"orientation": o}
    if "odom_yaw_deg" in D:
        readings["odom_yaw_deg"] = D["odom_yaw_deg"]
    s = Stub(orient=o, readings=readings)
    yaw, src, _ = asyncio.run(source.read_typed_heading(s))
    want = math.radians(3)
    assert yaw is not None and abs(yaw - want) < 1e-6, f"got {yaw} rad via {src}, want {want}"
    return f"{yaw:.6f} rad via {src}"


def lidar_mount(path=os.path.join(HERE, "..", "fragments", "mentorpi-m1-nav.json")):
    if not os.path.exists(path):
        return "SKIP lidar_mount: fragments/mentorpi-m1-nav.json not found"
    frag = json.load(open(path))
    f = next(c for c in frag["components"] if c["name"] == "lidar")["frame"]
    tr, o = f.get("translation", {}), f.get("orientation", {}).get("value", {})
    pose = NS(x=tr.get("x", 0), y=tr.get("y", 0), z=tr.get("z", 0),
              o_x=o.get("x", 0), o_y=o.get("y", 0), o_z=o.get("z", 1), theta=o.get("th", 0))
    cfgs = [NS(frame=NS(reference_frame="lidar",
                        pose_in_observer_frame=NS(reference_frame=f["parent"], pose=pose)))]
    attrs = next(s for s in frag["services"] if s["name"] == "slam")["attributes"]
    cfg = SlamConfig.from_dict(attrs)
    viam_frames.apply_framesystem_to_slam_cfg(cfg, cfgs, raw_attrs=attrs)
    m = cfg.lidars[0]
    assert abs(abs(m.theta) - math.pi) < 1e-6 and abs(m.x - -0.012) < 1e-6, (
        f"mount theta={m.theta} x={m.x}")
    return f"theta={m.theta:.4f} x={m.x:.4f}"


def pcd_meters():
    pts = parse_pcd(base64.b64decode(D["pcd_binary"]))
    got = sorted(map(tuple, pts.round(9).tolist()))
    want = sorted(map(tuple, D["pcd_points_m"]))
    assert len(got) == len(want) and all(
        abs(a - b) < 1e-6 for g, w in zip(got, want) for a, b in zip(g, w)
    ), f"got {got}"


report("1 forward drive integrates to +x", forward_drive)
report("2 3 deg heading reads as 3 deg", heading_degrees)
report("3 lidar mount is backward", lidar_mount)
report("4 PCD is in meters", pcd_meters)
sys.exit(1 if failed else 0)

#!/usr/bin/env python3
"""
mission_upload.py
─────────────────
Upload a QGroundControl .plan mission to a PX4 / ArduPilot autopilot
via MAVLink, then verify the item count matches.

Usage
-----
    python mission_upload.py --device /dev/ttyUSB0 --plan missions/example_circuit.plan
    python mission_upload.py --device udpin:0.0.0.0:14550 --plan missions/example_circuit.plan

Supports
--------
    • .plan  (QGC JSON format)
    • .waypoints  (APM plain-text format)
"""

import argparse
import json
import sys
import time
from pathlib import Path

try:
    from pymavlink import mavutil, mavwp
except ImportError:
    sys.exit("pymavlink not found. Run: pip install pymavlink")


# ── Loaders ──────────────────────────────────────────────────────────────────

def load_qgc_plan(path: Path) -> list[dict]:
    """Parse a QGroundControl .plan file and return a list of waypoint dicts."""
    with open(path) as f:
        data = json.load(f)

    items = []
    mission = data.get("mission", {})

    # Planned home position
    home = mission.get("plannedHomePosition")
    if home:
        items.append({
            "seq": 0,
            "frame": mavutil.mavlink.MAV_FRAME_GLOBAL,
            "command": mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            "current": 0,
            "autocontinue": 1,
            "param1": 0, "param2": 0, "param3": 0, "param4": 0,
            "lat": home[0], "lon": home[1], "alt": home[2],
        })

    for i, item in enumerate(mission.get("items", []), start=len(items)):
        params = item.get("params", [0, 0, 0, 0, 0, 0, 0])
        while len(params) < 7:
            params.append(0)
        items.append({
            "seq": i,
            "frame": item.get("frame", mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT),
            "command": item.get("command", mavutil.mavlink.MAV_CMD_NAV_WAYPOINT),
            "current": 0,
            "autocontinue": item.get("autoContinue", 1),
            "param1": params[0], "param2": params[1],
            "param3": params[2], "param4": params[3],
            "lat":  params[4], "lon":  params[5], "alt":  params[6],
        })

    return items


def load_apm_waypoints(path: Path) -> list[dict]:
    """Parse a plain-text APM .waypoints file."""
    items = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("QGC WPL"):
                continue
            parts = line.split("\t")
            if len(parts) < 12:
                continue
            items.append({
                "seq":          int(parts[0]),
                "current":      int(parts[1]),
                "frame":        int(parts[2]),
                "command":      int(parts[3]),
                "param1":       float(parts[4]),
                "param2":       float(parts[5]),
                "param3":       float(parts[6]),
                "param4":       float(parts[7]),
                "lat":          float(parts[8]),
                "lon":          float(parts[9]),
                "alt":          float(parts[10]),
                "autocontinue": int(parts[11]),
            })
    return items


def load_mission(path: Path) -> list[dict]:
    ext = path.suffix.lower()
    if ext == ".plan":
        return load_qgc_plan(path)
    elif ext in (".waypoints", ".txt"):
        return load_apm_waypoints(path)
    else:
        sys.exit(f"Unsupported file type: {ext}  (expected .plan or .waypoints)")


# ── Upload ────────────────────────────────────────────────────────────────────

def upload_mission(mav, items: list[dict], timeout: float = 5.0) -> bool:
    """
    Upload mission items using the MAVLink mission protocol v1.
    Returns True on success.
    """
    count = len(items)
    print(f"[UPLOAD] Sending MISSION_COUNT = {count}")
    mav.mav.mission_count_send(
        mav.target_system,
        mav.target_component,
        count,
    )

    ack_received = False
    for _ in range(count):
        msg = mav.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT"],
                             blocking=True, timeout=timeout)
        if msg is None:
            print("[ERROR] Timeout waiting for MISSION_REQUEST")
            return False

        seq = msg.seq
        wp = items[seq]
        print(f"  → Sending item {seq:3d}  cmd={wp['command']}  "
              f"lat={wp['lat']:.6f}  lon={wp['lon']:.6f}  alt={wp['alt']:.1f} m")

        mav.mav.mission_item_int_send(
            mav.target_system,
            mav.target_component,
            seq,
            wp["frame"],
            wp["command"],
            wp["current"],
            wp["autocontinue"],
            wp["param1"],
            wp["param2"],
            wp["param3"],
            wp["param4"],
            int(wp["lat"] * 1e7),
            int(wp["lon"] * 1e7),
            wp["alt"],
        )

    # Wait for MISSION_ACK
    ack = mav.recv_match(type="MISSION_ACK", blocking=True, timeout=timeout)
    if ack is None:
        print("[ERROR] No MISSION_ACK received")
        return False

    if ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
        print(f"[OK]  Mission accepted by autopilot ({count} items)")
        return True
    else:
        print(f"[FAIL] MISSION_ACK error code: {ack.type}")
        return False


def verify_count(mav, expected: int, timeout: float = 5.0) -> bool:
    """Request mission count back from the autopilot and compare."""
    mav.mav.mission_request_list_send(mav.target_system, mav.target_component)
    msg = mav.recv_match(type="MISSION_COUNT", blocking=True, timeout=timeout)
    if msg is None:
        print("[WARN] Could not verify — no MISSION_COUNT response")
        return False
    match = msg.count == expected
    symbol = "✓" if match else "✗"
    print(f"[{symbol}]  Autopilot reports {msg.count} items (expected {expected})")
    return match


# ── Main ──────────────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(description="Upload a QGC/APM mission via MAVLink")
    ap.add_argument("--device", default="udpin:0.0.0.0:14550")
    ap.add_argument("--baud",   type=int, default=57600)
    ap.add_argument("--plan",   required=True, help="Path to .plan or .waypoints file")
    args = ap.parse_args()

    plan_path = Path(args.plan)
    if not plan_path.exists():
        sys.exit(f"Mission file not found: {plan_path}")

    items = load_mission(plan_path)
    print(f"[INFO] Loaded {len(items)} waypoints from {plan_path.name}")

    mav = mavutil.mavlink_connection(args.device, baud=args.baud)
    print("[INFO] Waiting for heartbeat …", end=" ", flush=True)
    mav.wait_heartbeat()
    print(f"OK  (sys={mav.target_system})")

    success = upload_mission(mav, items)
    if success:
        time.sleep(0.5)
        verify_count(mav, len(items))
    else:
        sys.exit(1)


if __name__ == "__main__":
    main()

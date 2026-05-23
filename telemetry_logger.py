#!/usr/bin/env python3
"""
telemetry_logger.py
───────────────────
Real-time MAVLink telemetry logger for PX4 fixed-wing UAV.
Captures ATTITUDE, GPS_RAW_INT, VFR_HUD, SERVO_OUTPUT_RAW, and
SYS_STATUS messages; writes a timestamped CSV for post-flight analysis.

Usage
-----
    python telemetry_logger.py --device /dev/ttyUSB0 --baud 57600 --out flight_log.csv
    python telemetry_logger.py --device udpin:0.0.0.0:14550 --out sitl_log.csv

Dependencies
------------
    pip install pymavlink
"""

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink not found. Run: pip install pymavlink")

# ── Message types to subscribe to ────────────────────────────────────────────
WATCHED_MSGS = {
    "ATTITUDE",
    "GPS_RAW_INT",
    "VFR_HUD",
    "SERVO_OUTPUT_RAW",
    "SYS_STATUS",
    "GLOBAL_POSITION_INT",
    "BATTERY_STATUS",
}

# ── CSV column definitions (msg_type.field_name) ─────────────────────────────
CSV_COLUMNS = [
    "timestamp_s",
    "boot_time_ms",
    # Attitude
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "rollspeed_dps",
    "pitchspeed_dps",
    "yawspeed_dps",
    # GPS
    "lat_degE7",
    "lon_degE7",
    "alt_mm",
    "gps_fix_type",
    "satellites_visible",
    "eph_cm",
    # VFR HUD
    "airspeed_ms",
    "groundspeed_ms",
    "heading_deg",
    "throttle_pct",
    "climb_ms",
    # Battery
    "voltage_mv",
    "current_ma",
    # System
    "flight_mode",
]


def rad2deg(r: float) -> float:
    import math
    return math.degrees(r)


class TelemetryLogger:
    """Connects to a MAVLink source and streams data to CSV."""

    def __init__(self, device: str, baud: int, output_path: Path, rate_hz: int = 10):
        self.device = device
        self.baud = baud
        self.output_path = output_path
        self.rate_hz = rate_hz
        self._state: dict = {}
        self._row_count = 0

    # ── Connection ────────────────────────────────────────────────────────────
    def connect(self) -> None:
        print(f"[INFO] Connecting to {self.device} @ {self.baud} baud …")
        self.mav = mavutil.mavlink_connection(self.device, baud=self.baud)
        print("[INFO] Waiting for heartbeat …", end=" ", flush=True)
        self.mav.wait_heartbeat()
        print(f"OK  (system {self.mav.target_system}, component {self.mav.target_component})")
        self._request_streams()

    def _request_streams(self) -> None:
        """Ask the autopilot to send data at the requested rate."""
        streams = [
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,   # ATTITUDE
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,   # VFR_HUD
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,  # GPS
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
        ]
        for stream_id in streams:
            self.mav.mav.request_data_stream_send(
                self.mav.target_system,
                self.mav.target_component,
                stream_id,
                self.rate_hz,
                1,  # start
            )
        print(f"[INFO] Requested {self.rate_hz} Hz data streams.")

    # ── Message parsing ───────────────────────────────────────────────────────
    def _parse(self, msg) -> None:
        mtype = msg.get_type()

        if mtype == "ATTITUDE":
            self._state.update({
                "boot_time_ms": msg.time_boot_ms,
                "roll_deg":      round(rad2deg(msg.roll), 3),
                "pitch_deg":     round(rad2deg(msg.pitch), 3),
                "yaw_deg":       round(rad2deg(msg.yaw), 3),
                "rollspeed_dps": round(rad2deg(msg.rollspeed), 3),
                "pitchspeed_dps":round(rad2deg(msg.pitchspeed), 3),
                "yawspeed_dps":  round(rad2deg(msg.yawspeed), 3),
            })

        elif mtype == "GPS_RAW_INT":
            self._state.update({
                "lat_degE7":          msg.lat,
                "lon_degE7":          msg.lon,
                "alt_mm":             msg.alt,
                "gps_fix_type":       msg.fix_type,
                "satellites_visible": msg.satellites_visible,
                "eph_cm":             msg.eph,
            })

        elif mtype == "VFR_HUD":
            self._state.update({
                "airspeed_ms":   round(msg.airspeed, 2),
                "groundspeed_ms":round(msg.groundspeed, 2),
                "heading_deg":   msg.heading,
                "throttle_pct":  msg.throttle,
                "climb_ms":      round(msg.climb, 3),
            })

        elif mtype == "BATTERY_STATUS":
            if msg.voltages and msg.voltages[0] != 65535:
                self._state["voltage_mv"] = msg.voltages[0]
            if msg.current_battery != -1:
                self._state["current_ma"] = msg.current_battery * 10  # cA → mA

        elif mtype == "HEARTBEAT":
            mode_id = msg.custom_mode
            self._state["flight_mode"] = mode_id

    # ── CSV helpers ───────────────────────────────────────────────────────────
    def _flush_row(self, writer: csv.DictWriter) -> None:
        row = {"timestamp_s": round(time.time(), 3)}
        for col in CSV_COLUMNS:
            row[col] = self._state.get(col, "")
        writer.writerow(row)
        self._row_count += 1

    # ── Main loop ─────────────────────────────────────────────────────────────
    def run(self) -> None:
        interval = 1.0 / self.rate_hz
        self.output_path.parent.mkdir(parents=True, exist_ok=True)

        with open(self.output_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
            writer.writeheader()

            print(f"[INFO] Logging to {self.output_path}  (Ctrl-C to stop)")
            next_tick = time.monotonic()

            try:
                while True:
                    msg = self.mav.recv_match(blocking=False)
                    if msg and msg.get_type() in WATCHED_MSGS | {"HEARTBEAT"}:
                        self._parse(msg)

                    now = time.monotonic()
                    if now >= next_tick:
                        self._flush_row(writer)
                        f.flush()
                        next_tick += interval
                        if self._row_count % (self.rate_hz * 10) == 0:
                            print(
                                f"  [{datetime.now().strftime('%H:%M:%S')}] "
                                f"{self._row_count} rows | "
                                f"Alt {self._state.get('alt_mm', 0)/1000:.1f} m | "
                                f"AS {self._state.get('airspeed_ms', 0):.1f} m/s | "
                                f"Hdg {self._state.get('heading_deg', 0)}°"
                            )

            except KeyboardInterrupt:
                print(f"\n[INFO] Stopped. {self._row_count} rows saved → {self.output_path}")


# ── CLI ───────────────────────────────────────────────────────────────────────
def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="MAVLink telemetry logger")
    p.add_argument("--device", default="udpin:0.0.0.0:14550",
                   help="Serial port (e.g. /dev/ttyUSB0) or UDP string")
    p.add_argument("--baud",   type=int, default=57600)
    p.add_argument("--out",    default=f"logs/flight_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
                   help="Output CSV path")
    p.add_argument("--rate",   type=int, default=10, help="Log rate in Hz (default 10)")
    return p.parse_args()


if __name__ == "__main__":
    args = parse_args()
    logger = TelemetryLogger(
        device=args.device,
        baud=args.baud,
        output_path=Path(args.out),
        rate_hz=args.rate,
    )
    logger.connect()
    logger.run()

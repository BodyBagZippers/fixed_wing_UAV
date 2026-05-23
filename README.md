# Autonomous Fixed-Wing UAV – Full Avionics Integration

A 1.4 m fixed-wing airframe with full PX4-based avionics: auto-takeoff, waypoint navigation,
and auto-landing, plus a Python telemetry logger for post-flight analysis.

## Hardware

| Component | Part |
|-----------|------|
| Flight Controller | Pixhawk 6C |
| GPS | u-blox M9N |
| IMU | ICM-42688-P |
| Airspeed | Matek ASPD-4525 |
| Autopilot Stack | PX4 v1.14 |
| GCS | QGroundControl |

## Repository Structure

```
fixed-wing-uav/
├── telemetry_logger.py     # Real-time MAVLink telemetry capture & CSV export
├── mission_upload.py       # Upload / verify a QGC-compatible mission via pymavlink
├── params/
│   └── px4_fixed_wing.params   # PX4 parameter snapshot (tuned)
├── missions/
│   └── example_circuit.plan    # Sample QGC mission file
└── requirements.txt
```

## Quick Start

```bash
pip install -r requirements.txt

# Log telemetry over USB / radio (default /dev/ttyUSB0 @ 57600)
python telemetry_logger.py --device /dev/ttyUSB0 --baud 57600 --out flight_log.csv

# Upload a mission plan
python mission_upload.py --device /dev/ttyUSB0 --plan missions/example_circuit.plan
```

## PID Tuning Notes

- **Roll**: P=0.45, I=0.04, D=0.008 — tightened from defaults to fix oscillation on roll-out
- **Pitch**: P=0.6, I=0.06, D=0.01 — added D to damp phugoid tendency
- **Altitude hold (TECS)**: TECS_PTCH_DAMP=0.3, FW_T_CLMB_R_SP=3 m/s
- Stable cruise achieved at ±1.5 m altitude hold in 8–12 m/s wind conditions

## Flight Modes Used

`MANUAL` → `FBWA` (stabilised) → `AUTO` (full autonomy) → `RTL`

## Results

- 3 successful autonomous circuits, ~800 m each
- Auto-landing touchdown within 5 m of target repeatedly
- Telemetry logger tested at 10 Hz with zero packet loss over 915 MHz radio link

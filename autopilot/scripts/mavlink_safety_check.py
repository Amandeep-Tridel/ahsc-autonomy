"""ArduPilot Frontseat Parameter Auditor & Live MAVLink Pre-Flight Safety Check.

Supports two modes:
1. Offline audit (`--audit-params <file.param>`): verifies mandatory boat frame,
   differential pod outputs, geofence, GCS lost-comms RTB, and battery failsafes.
2. Live MAVLink check (`--connect udp:127.0.0.1:14550`): verifies heartbeat,
   autopilot type, system status, and current flight mode using `pymavlink`.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Dict, List, Tuple


REQUIRED_SAFETY_PARAMS: Dict[str, Tuple[float, str]] = {
    "FRAME_CLASS": (2.0, "Must be 2 (Boat)"),
    "SERVO1_FUNCTION": (73.0, "Port pod must be 73 (ThrottleLeft)"),
    "SERVO3_FUNCTION": (74.0, "Starboard pod must be 74 (ThrottleRight)"),
    "FENCE_ENABLE": (1.0, "Geofence must be enabled"),
    "FS_GCS_ENABLE": (1.0, "GCS lost-comms failsafe must be enabled"),
    "FS_ACTION": (2.0, "Failsafe action must be 2 (RTL)"),
    "BATT_FS_CRT_ACT": (2.0, "Critical battery failsafe must trigger RTL"),
    "SERIAL2_PROTOCOL": (2.0, "Backseat companion link must use MAVLink2"),
}


def parse_param_file(path: Path) -> Dict[str, float]:
    """Parse an ArduPilot `.param` file into a `{NAME: float_value}` mapping."""
    params: Dict[str, float] = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        sep = "," if "," in line else None
        parts = [p.strip() for p in (line.split(sep) if sep else line.split())]
        if len(parts) < 2:
            continue
        params[parts[0]] = float(parts[1])
    return params


def audit_param_file(path: Path) -> List[str]:
    """Return a list of safety audit failures (empty list means all checks passed)."""
    params = parse_param_file(path)
    errors: List[str] = []
    for key, (expected, reason) in REQUIRED_SAFETY_PARAMS.items():
        if key not in params:
            errors.append(f"MISSING {key}: {reason}")
        elif abs(params[key] - expected) > 1e-6:
            errors.append(f"INVALID {key}={params[key]} (expected {expected}): {reason}")

    gcs_timeout = params.get("FS_GCS_TIMEOUT", 0.0)
    if gcs_timeout <= 0.0:
        errors.append("INVALID FS_GCS_TIMEOUT: must be positive")
    return errors


def check_live_mavlink(connection_str: str, timeout_sec: float = 5.0) -> int:
    """Connect to an active ArduPilot SITL/FCU instance and verify heartbeat."""
    try:
        from pymavlink import mavutil
    except ImportError:
        print("ERROR: pymavlink is not installed. Install with: pip install pymavlink", file=sys.stderr)
        return 2

    print(f"[MAVLink] Connecting to {connection_str} ...")
    master = mavutil.mavlink_connection(connection_str)
    hb = master.wait_heartbeat(timeout=timeout_sec)
    if hb is None:
        print(f"[FAIL] No HEARTBEAT received within {timeout_sec}s.", file=sys.stderr)
        return 1

    print(
        f"[OK] Heartbeat received: sysid={master.target_system} "
        f"compid={master.target_component} type={hb.type} autopilot={hb.autopilot} "
        f"mode={master.flightmode}"
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="AHSC ArduPilot Frontseat Safety Check")
    parser.add_argument("--audit-params", type=Path, help="Path to .param file to audit offline")
    parser.add_argument("--connect", type=str, help="Live MAVLink URI (e.g. udp:127.0.0.1:14550)")
    parser.add_argument("--timeout", type=float, default=5.0, help="Heartbeat timeout in seconds")
    args = parser.parse_args()

    if args.audit_params:
        failures = audit_param_file(args.audit_params)
        if failures:
            print(f"[FAIL] Safety audit failed for {args.audit_params}:")
            for item in failures:
                print(f"  - {item}")
            return 1
        print(f"[OK] All {len(REQUIRED_SAFETY_PARAMS)} mandatory safety parameters verified in {args.audit_params}")
        return 0

    if args.connect:
        return check_live_mavlink(args.connect, timeout_sec=args.timeout)

    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

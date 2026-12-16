#!/usr/bin/env python3
"""Read-only MAVLink PX4 parameter auditor for KITE H7 + Pi 5 / Pi 3 hardware testing.

Connects to KITE H7 (USB /dev/ttyACM0, UART /dev/ttyAMA0 or /dev/serial0, or UDP),
requests the critical PX4 parameters without modifying flight controller flash,
and reports PASS / WARN / FAIL against Daloft autonomous mission requirements.
"""
import argparse
import os
os.environ.setdefault("MAVLINK20", "1")
import sys
import time


COMMON_CHECKS = {
    # Offboard safety & link loss behavior
    "COM_OBL_RC_ACT": ("eq", 0, "Position mode (0) if companion stops sending setpoints while RC is present"),
    "COM_OF_LOSS_T": ("between", (0.2, 2.0), "Offboard loss timeout (0.5s recommended)"),
    "COM_RC_IN_MODE": ("in", (0, 1, 2, 4), "RC input mode valid"),
    "NAV_RCL_ACT": ("in", (0, 1, 2, 3), "RC loss failsafe action configured (keep 1=PosCtl or 2=Hold/RTL for field)"),
    # Descent & moving landing detector tuning
    "MPC_Z_VEL_MAX_DN": ("between", (0.6, 2.5), "Max descent speed allows 0.5-0.65 m/s companion approach"),
    "MPC_LAND_SPEED": ("between", (0.5, 1.8), "Native AUTO.LAND final descent speed"),
    "LNDMC_TRIG_TIME": ("between", (0.2, 1.0), "Land detector trigger time (0.3-0.5s prevents bouncing on QR/deck)"),
    "SDLOG_PROFILE": ("ge", 1, "PX4 SD card flight logging enabled on KITE H7"),
}

MODE_CHECKS = {
    "gnss": {
        "EKF2_GPS_CTRL": ("ge", 1, "GNSS fusion enabled (bitmask >= 1, typically 7)"),
        "EKF2_HGT_REF": ("in", (0, 1, 2), "Height reference Baro (0), GPS (1), or Range (2)"),
        "COM_ARM_WO_GPS": ("in", (0, 1), "Arming GPS requirement"),
    },
    "optical_flow": {
        "EKF2_GPS_CTRL": ("eq", 0, "GPS disabled in GPS-denied Optical Flow test (0)"),
        "EKF2_OF_CTRL": ("eq", 1, "Optical flow fusion enabled (1)"),
        "EKF2_RNG_CTRL": ("in", (1, 2), "Rangefinder fusion enabled (1=conditional or 2=always)"),
        "EKF2_HGT_REF": ("eq", 2, "Rangefinder primary height reference (2) for flow scaling"),
        "COM_ARM_WO_GPS": ("eq", 1, "Allow arming without GPS (1)"),
    },
    "vio": {
        "EKF2_GPS_CTRL": ("eq", 0, "GPS disabled in GPS-denied VIO test (0)"),
        "EKF2_EV_CTRL": ("eq", 15, "External Vision 3D pos+vel+yaw fusion enabled (15)"),
        "EKF2_HGT_REF": ("in", (2, 3), "Height reference Range (2) or Vision (3)"),
        "COM_ARM_WO_GPS": ("eq", 1, "Allow arming without GPS (1)"),
    },
}


def evaluate_params(params: dict[str, float], mode: str) -> tuple[list[tuple[str, str, str]], dict]:
    """Evaluate fetched PX4 parameters cleanly without requiring a live connection."""
    results = []
    counts = {"PASS": 0, "WARN": 0, "MISSING": 0}
    spec = dict(COMMON_CHECKS)
    spec.update(MODE_CHECKS[mode])

    for name, (op, expected, desc) in spec.items():
        if name not in params:
            results.append(("MISSING", name, f"Not received from FC ({desc})"))
            counts["MISSING"] += 1
            continue
        val = params[name]
        ok = False
        if op == "eq":
            ok = abs(float(val) - float(expected)) < 1e-4
        elif op == "ge":
            ok = float(val) >= float(expected) - 1e-4
        elif op == "in":
            ok = any(abs(float(val) - float(x)) < 1e-4 for x in expected)
        elif op == "between":
            ok = (float(expected[0]) - 1e-4) <= float(val) <= (float(expected[1]) + 1e-4)
        status = "PASS" if ok else "WARN"
        counts[status] += 1
        results.append((status, name, f"actual={val} | expected={op} {expected} ({desc})"))

    # Check at least one MAV_*_MODE is configured for Onboard (2) at high baud when using UART
    onboard_ports = [
        k for k in ("MAV_0_MODE", "MAV_1_MODE", "MAV_2_MODE")
        if k in params and int(round(params[k])) == 2
    ]
    if onboard_ports:
        results.append(("PASS", "MAV_x_MODE", f"Onboard (2) active on {', '.join(onboard_ports)}"))
        counts["PASS"] += 1
    else:
        results.append(("WARN", "MAV_x_MODE", "No MAV_0/1/2_MODE == 2 (Onboard) found; set TELEM port running Pi to Onboard @ 921600"))
        counts["WARN"] += 1

    return results, counts


def run_self_test() -> int:
    sample_of = {
        "COM_OBL_RC_ACT": 0,
        "COM_OF_LOSS_T": 0.5,
        "COM_RC_IN_MODE": 0,
        "NAV_RCL_ACT": 1,
        "MPC_Z_VEL_MAX_DN": 1.0,
        "MPC_LAND_SPEED": 0.7,
        "LNDMC_TRIG_TIME": 0.3,
        "SDLOG_PROFILE": 1,
        "MAV_1_MODE": 2,
        "EKF2_GPS_CTRL": 0,
        "EKF2_OF_CTRL": 1,
        "EKF2_RNG_CTRL": 2,
        "EKF2_HGT_REF": 2,
        "COM_ARM_WO_GPS": 1,
    }
    res, counts = evaluate_params(sample_of, "optical_flow")
    assert counts["WARN"] == 0 and counts["MISSING"] == 0, f"Unexpected self-test result: {res}"
    print(f"[SELF-TEST PASS] Audited {len(res)} KITE H7 PX4 checks (optical_flow profile).")
    return 0


def fetch_and_audit(telemetry: str, baud: int, mode: str, timeout_s: float) -> int:
    from pymavlink import mavutil

    spec = dict(COMMON_CHECKS)
    spec.update(MODE_CHECKS[mode])
    wanted = sorted(set(spec) | {"MAV_0_MODE", "MAV_1_MODE", "MAV_2_MODE", "SER_TEL1_BAUD", "SER_TEL2_BAUD", "SER_TEL3_BAUD"})

    print(f"[KITE H7 Audit] Connecting to {telemetry} (baud={baud}, mode={mode})...")
    link = mavutil.mavlink_connection(telemetry, baud=baud, autoreconnect=False)
    hb = link.wait_heartbeat(timeout=8)
    if hb is None:
        print("[FAIL] No MAVLink HEARTBEAT received from KITE H7 within 8s.")
        link.close()
        return 2
    sys_id = hb.get_srcSystem()
    print(f"[OK] Heartbeat from system {sys_id} (autopilot={hb.autopilot})")

    params: dict[str, float] = {}
    for pname in wanted:
        link.mav.param_request_read_send(sys_id, 1, pname.encode("ascii"), -1)
        time.sleep(0.02)

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and len(params) < len(wanted):
        msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.25)
        if msg is None:
            continue
        pid = msg.param_id.decode("ascii", errors="ignore").rstrip("\x00") if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip("\x00")
        params[pid] = float(msg.param_value)

    link.close()
    results, counts = evaluate_params(params, mode)
    print("\n=== KITE H7 PX4 Parameter Audit ===")
    for st, k, detail in results:
        print(f"  [{st:7s}] {k:18s} -> {detail}")
    print(f"\nSummary: PASS={counts['PASS']} WARN={counts['WARN']} MISSING={counts['MISSING']}")
    return 1 if counts["WARN"] > 0 else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--telemetry", default="/dev/ttyACM0", help="KITE H7 endpoint (/dev/ttyACM0, /dev/ttyAMA0, /dev/serial0, udpin:0.0.0.0:14540)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--mode", choices=("gnss", "optical_flow", "vio"), default="gnss")
    ap.add_argument("--timeout", type=float, default=6.0)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    return fetch_and_audit(args.telemetry, args.baud, args.mode, args.timeout)


if __name__ == "__main__":
    sys.exit(main())

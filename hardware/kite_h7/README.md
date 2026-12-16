# KITE H7 + PX4 Integration & Pre-Flight Tuning Guide

Hardware wiring, PX4 parameter checklist, and power isolation guide for running **Daloft Companion (`Pi 5` or `Pi 3`)** on the **KITE H7** STM32H753 (`ICM-42688 + BMI088`, `BMP388`, `BMM350`, 3× TELEM UART, 2× CAN, 2× GPS) flight controller.

---

## 1. Wiring KITE H7 <-> Companion (`Pi 5` / `Pi 3`)

### Option A — Dedicated Telemetry UART (Preferred on Drone)
Wire KITE H7 **TELEM2** (or **TELEM3**) to the Raspberry Pi GPIO UART (**GND + TX<->RX crossover only — DO NOT connect the 5V pin!**):

| KITE H7 TELEM Pin | Raspberry Pi 5 / Pi 3 GPIO |
|---|---|
| `TX` | **GPIO 15 (`RXD0`, Pin 10)** |
| `RX` | **GPIO 14 (`TXD0`, Pin 8)** |
| `GND` | **Pin 6 / Pin 9 (`GND`)** |
| `5V` | **LEAVE UNCONNECTED** (power Pi from its own `5V 3A` (Pi 3) or `5V 5A` (Pi 5) BEC) |

### Option B — Quick USB-CDC Bench Link (`/dev/ttyACM0`)
For rapid desk / props-off verification without custom JST-GH crimp cables, plug USB-C from KITE H7 directly into Pi 3 / Pi 5 USB (`DALOFT_TELEMETRY=/dev/ttyACM0`):
```bash
DALOFT_TELEMETRY=/dev/ttyACM0 bash hardware/pi3/start_pi3.sh observe px4 8080 imx219
```

### Optical Flow + Rangefinder Wiring (for GPS-Denied Flight)
KITE H7 exposes **2 × CAN buses** and **2 × GPS / UART ports + 1 × I²C**:
- Connect a **DroneCAN** Optical Flow + 30 m ToF sensor (e.g., ARK Flow / Raksham Flow Pro) directly to **CAN1** or **CAN2** (with 120 Ω bus termination) — keeps `TELEM1` free for ground telemetry radio and `TELEM2` free for Raspberry Pi.
- Or connect a **UART / I²C** rangefinder (e.g., Benewake `TFmini-S` / `TF02-Pro`) + `HereFlow`/`Matek 3901-L0X` to spare UART/CAN ports.

---

## 2. Critical PX4 Parameters for KITE H7

Verify all parameters automatically (read-only) before flight using:
```bash
# Bench / USB test:
~/daloft-pi3-venv/bin/python hardware/kite_h7/audit_px4_params.py --telemetry /dev/ttyACM0 --mode gnss

# UART GPS-denied Optical Flow check:
~/daloft-pi3-venv/bin/python hardware/kite_h7/audit_px4_params.py --telemetry /dev/serial0 --mode optical_flow
```

Recommended QGroundControl values on **KITE H7 (PX4)**:
- **Companion Link (e.g. TELEM2):** `MAV_1_CONFIG = TELEM2`, `MAV_1_MODE = Onboard (2)`, `SER_TEL2_BAUD = 921600`, `MAV_1_RATE = 46080`
- **Fail-safe & Land Detector:** `COM_OBL_RC_ACT = Position mode (0)`, `COM_OF_LOSS_T = 0.5`, `MPC_Z_VEL_MAX_DN = 1.0`, `MPC_LAND_SPEED = 0.7`, `LNDMC_TRIG_TIME = 0.3`, `SDLOG_PROFILE = Default`
- **GPS-Denied Optical Flow + Rangefinder:** `EKF2_GPS_CTRL = 0`, `EKF2_OF_CTRL = 1`, `EKF2_RNG_CTRL = 2 (Always)`, `EKF2_HGT_REF = Range sensor (2)`, `COM_ARM_WO_GPS = 1`
- **GPS-Denied External VIO:** `EKF2_GPS_CTRL = 0`, `EKF2_EV_CTRL = 15`, `EKF2_HGT_REF = Vision (3)`, `COM_ARM_WO_GPS = 1`
- **Dual-IMU Check:** Verify both `ICM-42688` and `BMI088` are calibrated and healthy in QGC Sensors; verify `SENS_BOARD_ROT` matches your physical KITE H7 mounting arrow on the frame!

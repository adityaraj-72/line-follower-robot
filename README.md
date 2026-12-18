# Autonomous Line Follower Robot (Arduino + PID + L298N)

An autonomous embedded line-following robot built with **Arduino Uno (Embedded C/C++)**, a **5-channel analog IR sensor array**, and an **L298N dual H-bridge motor driver**. Features EEPROM-persisted sensor calibration, weighted-average line position estimation, a 200 Hz discrete PID controller for smooth dynamic PWM speed control, and line-loss recovery logic.

---

## Key Features

- **Calibrated 5-Channel IR Sensing:** Records per-sensor min/max reflectance bounds, stores calibration persistently in EEPROM, and normalizes readings to a `0–1000` scale to compensate for uneven ambient light and surface variation.
- **200 Hz Discrete PID Control:** Computes continuous weighted line error (`-2000` to `+2000`) and adjusts left/right motor PWM dynamically (`Kp`, `Ki`, `Kd` with integral anti-windup clamping) to minimize deviation and oscillation.
- **Precision Motor Control (L298N):** Supports smooth forward cruising, differential turning, reverse pivoting on tight corners, and zero-speed braking.
- **Line-Loss Recovery:** Remembers the last side where the track was seen and pivots back toward the path if the robot briefly leaves a sharp curve.
- **Hardware Utilities & Simulation:** Includes standalone sensor calibration and motor direction test sketches, plus a zero-dependency Python simulator comparing PID vs Bang-Bang cross-track RMS error.

---

## Project Structure

```text
line-follower-robot/
├── sketches/
│   ├── line_follower/
│   │   ├── line_follower.ino          # Main autonomous PID line follower firmware
│   │   └── config.h                   # Pins, PID gains, PWM limits & EEPROM layout
│   ├── sensor_calibration/
│   │   └── sensor_calibration.ino     # 6s min/max IR calibrator + live readout
│   └── motor_test/
│       └── motor_test.ino             # L298N direction & PWM ramp test sketch
├── simulation/
│   └── pid_simulator.py               # Python PID vs Bang-Bang deviation simulator
├── docs/
│   ├── WIRING_DIAGRAM.md              # ASCII schematic & pin-to-pin wiring table
│   ├── BILL_OF_MATERIALS.md           # Full component list & specifications
│   └── CALIBRATION_AND_TUNING.md      # Sensor height, calibration & PID guide
├── platformio.ini                     # PlatformIO build configuration (Uno)
├── .github/workflows/ci.yml           # Compiles all 3 sketches via arduino-cli
└── LICENSE
```

---

## Quick Start

### 1. Wire the Hardware
Follow the complete pinout table and ASCII diagram in [`docs/WIRING_DIAGRAM.md`](docs/WIRING_DIAGRAM.md).  
Make sure to **remove the `ENA`/`ENB` jumpers** on the L298N and connect a **common ground** between battery, L298N, and Arduino.

### 2. Verify Motor Wiring
Open `sketches/motor_test/motor_test.ino` in **Arduino IDE**, select **Arduino Uno**, upload, and verify forward / reverse / pivot directions with the chassis lifted off the ground.

### 3. Calibrate IR Sensors
Upload `sketches/sensor_calibration/sensor_calibration.ino`, open **Serial Monitor (`115200` baud)**, and sweep all 5 sensors across the track line and white background for 6 seconds. Calibration bounds are saved to EEPROM automatically.

### 4. Upload Main Firmware
Upload `sketches/line_follower/line_follower.ino` (or compile via PlatformIO / `arduino-cli`):

```bash
# Using arduino-cli
arduino-cli compile --fqbn arduino:avr:uno sketches/line_follower

# Or using PlatformIO
pio run
```

### 5. Run the PID Simulation (No Hardware Required)

```bash
python simulation/pid_simulator.py
```

---

## Tuning Defaults (`config.h`)

| Parameter | Default | Description |
| --- | --- | --- |
| `PID_KP` | `0.065` | Proportional gain |
| `PID_KI` | `0.0002` | Integral gain (clamped) |
| `PID_KD` | `0.42` | Derivative damping gain |
| `BASE_SPEED` | `145` | Nominal forward PWM (`0–255`) |
| `MAX_SPEED` | `220` | Maximum cornering PWM |
| `CONTROL_LOOP_US` | `5000` | Control loop period (`200 Hz`) |

See [`docs/CALIBRATION_AND_TUNING.md`](docs/CALIBRATION_AND_TUNING.md) for a step-by-step tuning walkthrough.

---

## Author

**Aditya Raj** — B.Tech Electrical Engineering, National Institute of Technology, Patna  
GitHub: [@adityaraj-72](https://github.com/adityaraj-72) · LinkedIn: [aditya-raj-268302380](https://linkedin.com/in/aditya-raj-268302380)

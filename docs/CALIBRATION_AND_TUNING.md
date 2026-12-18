# IR Sensor Calibration & PID Tuning Guide

## 1. Sensor Mounting Height

Mount the 5-channel IR sensor array **6–10 mm** above the track surface, perpendicular to the direction of travel, and roughly **2–4 cm** ahead of the drive axle.

- Too high → weak contrast between black tape and white floor.
- Too low → drags on surface irregularities and increases sensitivity to shadows.

## 2. Running Sensor Calibration

1. Upload `sketches/sensor_calibration/sensor_calibration.ino` and open **Serial Monitor** at `115200` baud.
2. When the onboard LED starts blinking rapidly (6-second window), sweep the sensor array side-to-side so **every sensor** passes over both the white background and the black line.
3. Minimum and maximum readings are saved automatically to **Arduino EEPROM** (survives power cycles).
4. Verify normalized values printed in parentheses:
   - Over white floor: close to `0–150`
   - Over black tape: close to `800–1000`

*(With `line_follower.ino` already uploaded, hold the optional button on `D2` to re-run calibration anytime without reflashing.)*

## 3. Step-by-Step PID Tuning

Start with `BASE_SPEED = 130`, `PID_KI = 0`, and `PID_KD = 0` inside `sketches/line_follower/config.h`:

1. **Tune `PID_KP` (Proportional):** Increase `KP` from `0.03` upward until the robot tracks smooth curves firmly and begins to oscillate slightly on straightaways.
2. **Tune `PID_KD` (Derivative):** Increase `KD` (typically `5×` to `10×` `KP`) to damp overshoot and straighten oscillation after curves.
3. **Tune `PID_KI` (Integral):** Keep `KI` tiny (e.g. `0.0001–0.0005`) or `0` to eliminate small steady-state bias on long sweeping turns without causing integral windup.
4. **Raise `BASE_SPEED`:** Gradually increase from `130` to `170+`, re-tweaking `KD` if high-speed wobble appears.

## 4. Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot spins in place on start | Inverted motor polarity | Swap wires on the reversed motor at L298N |
| Ignores line under bright sunlight | Ambient IR interference | Lower sensor bar or shield with dark tape skirt |
| Overshoots sharp 90° corners | `BASE_SPEED` too high or `KD` too low | Lower `BASE_SPEED` by 20 and raise `KD` |
| Stops or crawls | Weak battery voltage | Recharge 7.4V pack (> 7.4V under load) |

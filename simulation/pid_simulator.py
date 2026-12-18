"""
Lightweight PID vs Bang-Bang line-following path deviation simulator.

Pure Python standard library (zero external packages required).
Demonstrates how proportional-integral-derivative control reduces cross-track
RMS deviation and oscillation compared to simple on/off threshold steering.

Run:
    python simulation/pid_simulator.py
"""

import math
from typing import Dict, List


def reference_line_y(x_pos: float) -> float:
    """Curved S-track centerline (millimeters) over travel distance x_pos (cm)."""
    if x_pos < 40.0:
        return 0.0
    if x_pos < 160.0:
        return 120.0 * math.sin((x_pos - 40.0) * math.pi / 60.0)
    return 80.0 * math.sin((x_pos - 160.0) * math.pi / 40.0)


def simulate(controller: str, dt: float = 0.02, duration: float = 8.0) -> Dict[str, float]:
    steps = int(duration / dt)
    speed = 35.0  # cm/s forward speed
    y = 0.0
    heading = 0.0
    integral = 0.0
    prev_error = 0.0

    # PID gains scaled to millimeter cross-track error
    kp, ki, kd = 0.018, 0.002, 0.006
    errors: List[float] = []
    max_abs_err = 0.0

    for step in range(steps):
        x = step * dt * speed
        target_y = reference_line_y(x)
        error = target_y - y  # mm lateral deviation
        errors.append(error)
        max_abs_err = max(max_abs_err, abs(error))

        if controller == "bang_bang":
            if error > 12.0:
                angular_rate = 1.6
            elif error < -12.0:
                angular_rate = -1.6
            else:
                angular_rate = 0.0
        else:
            integral = max(-200.0, min(200.0, integral + error * dt))
            derivative = (error - prev_error) / dt
            prev_error = error
            angular_rate = max(-2.4, min(2.4, kp * error + ki * integral + kd * derivative))

        heading += angular_rate * dt
        heading = max(-1.1, min(1.1, heading))
        # Lateral velocity in mm/s (10 mm per cm)
        y += speed * 10.0 * math.sin(heading) * dt

    rms_error = math.sqrt(sum(e * e for e in errors) / len(errors))
    return {"rms_mm": rms_error, "max_mm": max_abs_err}


def main() -> None:
    bang = simulate("bang_bang")
    pid = simulate("pid")
    improvement = ((bang["rms_mm"] - pid["rms_mm"]) / bang["rms_mm"]) * 100.0

    print("Line Follower Controller Comparison (8.0s S-curve track)")
    print("-" * 56)
    print(f"Bang-Bang Control | RMS error: {bang['rms_mm']:6.2f} mm | Max: {bang['max_mm']:6.2f} mm")
    print(f"PID Control       | RMS error: {pid['rms_mm']:6.2f} mm | Max: {pid['max_mm']:6.2f} mm")
    print("-" * 56)
    print(f"RMS deviation reduction with PID: {improvement:.1f}%")


if __name__ == "__main__":
    main()

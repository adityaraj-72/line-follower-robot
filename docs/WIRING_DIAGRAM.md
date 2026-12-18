# Wiring Diagram & Pinout Mapping

## ASCII System Block Diagram

```text
               ┌────────────────────────────────┐
               │       7.4V 2S LiPo / 9V        │
               │        (+ Batt / - GND)        │
               └──────────┬──────────┬──────────┘
                          │          │
                   +V (12V│in)   GND │ (COMMON GROUND)
                          ▼          │
┌───────────────┐   ┌─────┴──────────┴─────┐   ┌─────────────────┐
│ Left BO Motor ├───┤ OUT1, OUT2   OUT3, 4 ├───┤ Right BO Motor  │
└───────────────┘   │   L298N Motor Driver │   └─────────────────┘
                    │ ENA IN1 IN2 IN3 IN4  │
                    │ ENB   +5V Out   GND  │
                    └──┬───┬───┬───┬───┬───┘
                       │   │   │   │   │
             D5 (PWM)──┘   D7  D8  D9  D10  D6 (PWM)
                       ┌───┴───┴───┴───┴───┐
     D2 (Cal Button)───┤    Arduino Uno    ├─── GND (tied to L298N GND)
                       │  A0 A1 A2 A3 A4   │
                       └───┬──┬──┬──┬──┬───┘
                           │  │  │  │  │
                     ┌─────┴──┴──┴──┴──┴─────┐
                     │ 5-Channel IR Sensor   │
                     │   Array (VCC=5V, GND) │
                     └───────────────────────┘
```

## Pin Mapping Table

| Module | Module Pin | Arduino Uno Pin | Notes |
| --- | --- | --- | --- |
| 5-Ch IR Array | `S1` (Far Left) | `A0` | Weight `-2000` |
| 5-Ch IR Array | `S2` (Left) | `A1` | Weight `-1000` |
| 5-Ch IR Array | `S3` (Center) | `A2` | Weight `0` |
| 5-Ch IR Array | `S4` (Right) | `A3` | Weight `+1000` |
| 5-Ch IR Array | `S5` (Far Right) | `A4` | Weight `+2000` |
| 5-Ch IR Array | `VCC` / `GND` | `5V` / `GND` | Regulated 5V logic |
| L298N Driver | `ENA` | `D5` (PWM) | Remove jumper cap before wiring |
| L298N Driver | `IN1` | `D7` | Left motor direction A |
| L298N Driver | `IN2` | `D8` | Left motor direction B |
| L298N Driver | `ENB` | `D6` (PWM) | Remove jumper cap before wiring |
| L298N Driver | `IN3` | `D9` | Right motor direction A |
| L298N Driver | `IN4` | `D10` | Right motor direction B |
| L298N Driver | `12V` | Battery `+` | 7.4V–9V motor supply |
| L298N Driver | `GND` | Battery `-` & Arduino `GND` | **Common ground is mandatory** |
| Calib. Button | Leg 1 / Leg 2 | `D2` / `GND` | Uses internal `INPUT_PULLUP` |

## Wiring Safety Notes

1. **Always share a common ground** between the battery negative terminal, L298N `GND`, and Arduino `GND`.
2. **Remove the `ENA` and `ENB` jumpers** on the L298N board so Arduino PWM pins `D5`/`D6` can dynamically modulate motor speed.
3. If a wheel spins backward during `motor_test.ino`, swap that motor's two wires at `OUT1`/`OUT2` (or `OUT3`/`OUT4`).

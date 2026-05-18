# Line Follower PID

Open-source competition line follower robot with a fully 3D-printed chassis, controlled by an Arduino Nano. The final competition firmware uses a Pololu QTR-8A analog sensor array and a PD regulator with dynamic speed scaling.

---

## Hardware

| Component | Quantity |
|-----------|----------|
| Arduino Nano | 1 |
| L298N Motor Driver | 1 |
| DC Motor 5V | 2 |
| Pololu QTR-8A Analog IR Sensor Array | 1 |
| Li-Po Battery 3.7V | 2 |

## Pin Mapping

| Pin | Function |
|-----|----------|
| D2 | Left Motor IN1 |
| D4 | Left Motor IN2 |
| D9 | Left Motor PWM |
| D7 | Right Motor IN1 |
| D8 | Right Motor IN2 |
| D10 | Right Motor PWM |
| A0–A7 | QTR-8A sensor outputs (left → right) |

---

## Control System Architecture

The robot implements a **discrete-time closed-loop control system**. At each loop iteration the sensor provides a position measurement, an error signal is computed relative to the setpoint, and the PD regulator drives the motors to minimize that error.

```
Setpoint (3500)
      │
      ▼
  [ − ] ──► error ──► [ PD Controller ] ──► correction
      ▲                                          │
      │                                          ▼
   position ◄── [ QTR-8A + readLineBlack ] ◄── [ Motors / Plant ]
```

### 1. Sensor — Measurement Element

The **Pololu QTR-8A** provides 8 analog reflectance values (A0–A7). The `QTRSensors` library computes a **weighted centroid position** in the range **0–7000**, where 0 is the far-left sensor and 7000 is the far-right sensor.

To improve sampling rate the ADC prescaler is reduced from 128 to 64 at startup:

```cpp
ADCSRA = (ADCSRA & ~0x07) | 0x06;
```

Before the first run, 200 calibration readings are taken automatically (LED on during calibration) so the library normalizes each sensor's min/max range to the actual track surface.

### 2. Error Signal

```
error = position − setpoint
setpoint = 3500  (center of the 8-sensor array)
```

A negative error means the line is to the left; positive means to the right. The error is **continuous** (not a discrete look-up table), which gives finer resolution than binary sensor patterns.

### 3. PD Regulator

```
correction = Kp · error + Kd · (error − lastError)
```

| Term | Gain | Role |
|------|------|------|
| P | 0.10 | Proportional — steers toward the line |
| D | 0.60 | Derivative — damps oscillation, anticipates curve exit |

No integral term is used: at competition speed, steady-state offset is negligible and integral windup would introduce lag on sharp turns.

### 4. Dynamic Base Speed (Gain Scheduling)

The base speed is reduced proportionally to the magnitude of the error:

```cpp
dynamicBase = baseSpeed − abs(error) / 38
dynamicBase = max(dynamicBase, 85)   // hard floor
```

This acts as a simple **gain scheduler**: the robot runs at full speed (150 PWM) on straight sections and automatically slows to a minimum of 85 PWM in tight curves, reducing the risk of overshoot without manual tuning for each track layout.

### 5. Hard Turn Mode (Mode Switching / Saturation Override)

For very sharp turns or W-shaped track segments, when `|error| > 2200` the regulator output is bypassed entirely and fixed motor commands are applied:

```
error > +2200  →  drive(185, −100)   // hard right
error < −2200  →  drive(−90,  170)   // hard left
```

This is a **switched control mode**: the continuous PD law is replaced by a bang-bang command when the system state leaves the linear operating region.

### 6. Line Recovery

If the sum of all 8 sensor readings falls below 200, the line is considered lost. The robot rotates in the last known direction of deviation until reflectance is restored:

```cpp
if (lineLost()) { searchLine(); return; }
```

`lastDirection` is updated continuously (+1 / −1) based on the sign of the error, so recovery always turns toward the side the line was last seen on.

---

## 3D Printed Parts

| File | Part |
|------|------|
| `Main_body.stl` | Main chassis body |
| `front_sensor_mount.stl` | Front sensor holder (height-adjustable) |
| `caster_rake_bracket.stl` | Rear caster bracket |
| `rear_rake.stl` | Rear skid |
| `rake_nut.stl` | Rake nut insert |

---

## Getting Started

1. Print all STL parts and assemble the chassis.
2. Wire the components according to the pin mapping above.
3. Open the final firmware in the Arduino IDE:
   ```
   tuning_algorithm/Line_follower_PID/Line_follower_PID.ino
   ```
4. Upload to the Arduino Nano (board: **Arduino Nano**, processor: **ATmega328P**).
5. Place the robot on the track — calibration runs automatically on power-up (built-in LED indicates calibration in progress). The robot starts following immediately after calibration.

---

## Folder Structure

```
Line_follower_PID/
├── tuning_algorithm/
│   └── Line_follower_PID/
│       └── Line_follower_PID.ino  # ★ Final competition firmware (QTR-8A, PD)
├── Line_follower_PID.ino          # Earlier prototype (5 digital IR sensors, PID)
├── *.stl                          # 3D printable parts
└── README.md
```

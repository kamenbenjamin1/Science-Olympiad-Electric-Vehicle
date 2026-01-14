# Ben Drag Racer (Arduino NANO) — Dual DC Motor + Encoders + LCD Distance Run

This sketch drives a two-motor “drag racer” platform using an Arduino UNO, a dual H-bridge motor driver, quadrature encoders (A/B channels), and a 20x4 I2C LCD.  
It executes a simple **speed profile** (ramp up → cruise → ramp down), estimates **RPM** from encoder pulses, integrates RPM to estimate **distance traveled**, and **stops automatically** after a target distance.

## Features

- **Two DC motors** with PWM speed control
- **Direction control** via a shared IN1/IN2 pair (both motors go same direction)
- **Encoder pulse counting via interrupts** (A channel interrupt on pins 2 and 3)
- **RPM estimation** from encoder pulses over a fixed control timestep
- **Distance estimation** using wheel circumference and measured RPM
- **Target motion profile**:
  - Start-up ramp to 500 RPM
  - Cruise at 500 RPM
  - Slow-down ramp to 0 RPM
- **LCD display** showing left/right distance (meters)
- **Serial output** for plotting: target_rpm, Lrpm, Rrpm, dist_target, dist_L, dist_R

---
## Hardware Requirements

- Arduino UNO (or compatible)
- 2x DC gear motors with quadrature encoders
- Dual H-bridge motor driver (e.g., TB6612FNG / L298N / similar)
- 20x4 I2C LCD (address `0x27` in this sketch)
- External motor power supply (recommended; do not power motors from UNO 5V)


## Wiring / Pin Map (Arduino UNO)

### Motor Driver
| Signal | Arduino Pin | Notes |
|---|---:|---|
| MOTOR_L_PWM | D11 | Left motor PWM |
| MOTOR_R_PWM | D6  | Right motor PWM |
| MOTORS_IN1  | D7  | Shared direction line |
| MOTORS_IN2  | D8  | Shared direction line |

> **Direction note:** This code uses a **shared direction** (IN1/IN2) for both motors.  
> Both motors will always drive forward/stop together. If you need independent direction, you must assign separate IN1/IN2 pairs per motor.

### Encoders
| Encoder | Channel | Arduino Pin | Notes |
|---|---|---:|---|
| Left  | A | D2 | Interrupt (INT0) |
| Left  | B | D4 | Read as input (not used for direction in this sketch) |
| Right | A | D3 | Interrupt (INT1) |
| Right | B | D5 | Read as input (not used for direction in this sketch) |

> **Important:** The code currently uses **only channel A** pulse counting (RISING).  
> Channel B is configured but not used to compute direction or x2/x4 decoding.

### LCD (I2C)
- SDA → A4 (UNO)
- SCL → A5 (UNO)
- Address: `0x27` (change if your LCD uses `0x3F` or another address)

---

## Key Parameters to Configure

These constants determine how accurate the RPM/distance estimates are.

** 1) Encoder pulses per revolution***

const int NUM_PULSES_ROUND = 100;
Set this to the actual number of pulses per wheel revolution as measured by your counting method.

If your encoder spec gives pulses per motor shaft revolution, but your gearmotor has a gearbox, you must convert to output shaft / wheel.

Since this code counts only A-channel rising edges, you are effectively using x1 decoding.

If you later switch to x2/x4 decoding, you must update this value accordingly.

**2) Wheel radius**

float const WHEEL_RADIUS_M = 0.0415f;
Used to compute circumference:

float const WHEEL_CIRC_M = 2.0f * PI * WHEEL_RADIUS_M;
3) Target distance

static const float DISTANCE = 10.0f; // meters
The robot stops when average distance (dist_L + dist_R)/2 exceeds this value.

**4) Motion profile timing**
The profile duration is computed automatically based on a weighted “average RPM”:


averageRPM = (1.0f*250.0f + 3.0f*500.0f + 1.0f*250.0f)/5.0f;
Then it computes:

DURATION, START_UP, SLOW_DOWN

You can change the averageRPM weighting or rewrite the timing logic if you want the run duration to be explicitly set.

How It Works
Control loop timing
Runs every 10 ms (Ts_ms = 10)

Counts encoder pulses during that window

Computes RPM:


RPM= NUM_PULSES_ROUND⋅dt⋅pulses⋅60
​
 
Distance integration
For each motor:

dist+=RPM⋅60⋅dt⋅wheel_circumference

Speed control
Uses a simple proportional controller per motor:

delta = Kp * (target_rpm - measured_rpm)
speed = speed + delta
PWM is clamped to [0, 255].

Note: Integral and derivative terms are present in the code but currently commented out.

# Vehicle profile: CoVAPSy 2026-27, yellow car

<!-- What the simulator must imitate to behave like the real yellow car
     as it is in 2026-27: Tamiya TT02 chassis, ENS Saclay / IUT Cachan board,
     Raspberry Pi + Arduino, running the 2024-25 robot code (lmartim4/Voiture-Autonome).
     The message formats are defined in CONTRACT.md; this file only holds
     the hardware data behind them. -->

Every value says where it comes from:

- **code**: read in the 2024-25 robot code or Arduino firmware
- **report**: written in a project document (named in the cell)
- **measured**: measured on the yellow car (with the date)
- **unknown**: not known yet; the value is a placeholder until it is measured

## Sensors

### LiDAR (`/scan`)

| Parameter                                   | Value                                                                             | Source                                           |
| ------------------------------------------- | --------------------------------------------------------------------------------- | ------------------------------------------------ |
| Model                                       | RPLidar A2M12 (black and purple), 256000 baud                                     | report (tutorial 25-26, hardware overview 24-25) |
| Possible replacement                        | RPLidar C1, being considered because of a known fault on the yellow car's LiDAR   | report (intro 26-27)                             |
| Rate                                        | 10 Hz                                                                             | unknown                                          |
| Heading offset (`LIDAR_HEADING_OFFSET_DEG`) | -89° (2024-25 default); -90° in the 2025-26 `config.json`                         | code                                             |
| Restart                                     | the LiDAR only restarts with an empty buffer: after an abrupt stop, cut all power | report (tutorial 25-26)                          |

**Open questions:** Will the A2M12 be replaced by a C1 this year? Real range, points per revolution and rate of the mounted LiDAR? Real `LIDAR_HEADING_OFFSET_DEG` in the yellow car's `config.json`? On the real car, are robot indices 60–120 really on the left? What is the known fault (the intro mentions bad detection of the green wall)?

### Camera (`/camera/image_raw`)

| Parameter  | Value                                                 | Source                           |
| ---------- | ----------------------------------------------------- | -------------------------------- |
| Model      | unknown (Camera Module 3 Wide requested in 2024-25)   | report (camera team 24-25)       |
| Resolution | 160×120                                               | code                             |
| Mounting   | upside down; the robot code rotates the image by 180° | code, report (camera team 24-25) |
| Rate       | 30 Hz                                                 | unknown                          |

**Open questions:** Which camera module is mounted on the yellow car? Its real horizontal field of view at 160×120? Real frame rate?

### Speed encoder (`/encoder/angular_speed`)

| Parameter                    | Value                                                                                  | Source                                               |
| ---------------------------- | -------------------------------------------------------------------------------------- | ---------------------------------------------------- |
| Sensor                       | optical fork + slotted disc (2023-24); "encoder attached to the car's wheel" (2024-25) | report (final report 23-24, hardware overview 24-25) |
| Rate                         | ~14 Hz (firmware loop: 20 ms + 50 ms delays)                                           | code                                                 |
| Speed computation            | from the interval between the last two pulses                                          | code                                                 |
| Zero speed                   | no pulse for 250 ms → 0                                                                | code                                                 |
| Conversion used by the robot | 213 pulses per metre (`TICKS_TO_METER`)                                                | code                                                 |

**Open questions:** Which shaft is it on: motor shaft or a wheel? Slots per revolution? Gear ratio motor → wheel? Wheel radius?

### Rear ultrasonic (`/ultrasonic/rear`)

| Parameter | Value | Source |
| --- | --- | --- |
| Model | SRF10 (I2C, address 0x70) | report (final report 23-24), code |
| Rate | ~14 Hz (firmware loop) | code |
| Resolution | integer cm | code |
| Error value | -1 (no answer within 10 ms) | code |

**Open questions:** What does the real SRF10 return when nothing is in range (0 would stop every reverse manoeuvre immediately)? Mounting position (height, offset from the rear)? Real range and beam cone on the car?

### Battery voltage (`/battery`)

| Parameter | Value | Source |
| --- | --- | --- |
| Type | NiMH, 7.2 V nominal; 3600 mAh (×2) and 3300 mAh (×1) | report (tutorial 25-26) |
| Full | ~8.2 V | report (tutorial 25-26, hardware overview 24-25) |
| Minimum for correct operation | 7.3 V (hardware overview 24-25 says ~7.0 V) | report (tutorial 25-26) |
| Power split | since 2026 a power bank feeds the Raspberry Pi; the battery feeds the motors | report (tutorial 25-26) |
| Rate | ~14 Hz (firmware loop) | code |
| Measurement | `analogRead(A3) × 9.1 / 1023` | code |
| Simulated behaviour | constant value for now | — |

**Open questions:** Which constant value to use? Should the simulator later model the speed loss as the battery discharges?

## Actuators

### Steering (`/cmd/steering_angle`)

| Parameter | Value | Source |
| --- | --- | --- |
| Servo PWM range | 50 Hz, duty 5–10 %; calibrated with `test_pwm_direction.py` (official competition repository) | report (tutorial 25-26) |
| Duty used by the robot | 5.0–8.6 %, centre 6.8 %, 0.1 %/° (defaults) | code; the real values are in the yellow car's `config.json` |
| Software limit | 18° (`STEER_LIMIT`, default) | code |
| Angle requested by reverse manoeuvres | ±30° | code |

**Open questions:** Real maximum wheel angle? Servo speed and delay? In the 2024-25 code, is a positive angle left or right? Does 1° in the 2024-25 code really give 1° at the wheel?

### Throttle (`/cmd/throttle`)

| Parameter | Value | Source |
| --- | --- | --- |
| ESC | Maverick MSC-30BR-WP (brushed) | report (tutorial 25-26), code |
| PWM | 50 Hz, duty 5 % (full reverse) – 7.5 % (neutral) – 10 % (full forward) | report (tutorial 25-26), code |
| Reverse | the ESC needs full reverse → short neutral → reverse; without the neutral step it only brakes | report (tutorial 25-26) |
| Calibration | neutral, maximum and waiting time must be recalibrated after every battery change (`test_pwm_propulsion.py`) | report (tutorial 25-26) |
| Deadband applied by the robot | \|s\| < 0.1 (of ±3) → neutral | code |
| Reverse entry sent by the robot | 7.0 % for 30 ms → neutral for 30 ms → reverse | code |
| Reverse exit sent by the robot | neutral for 100 ms | code |

**Open questions:** Real throttle → speed curve (and how much it changes with the battery)? Real ESC deadband? How long does the reverse entry take on the real ESC? In neutral, does the car coast or brake (drag brake)?

## Robot side notes

<!-- What the 2024-25 ROS adapter must do to talk to the contract.
     Not the simulator's job: kept here as a reminder until the adapter has its own docs. -->

- **LiDAR:** apply the heading offset, fill the gaps, apply the 180° FOV filter and the timeout, and turn the scan into the 360-value array `get_lidar_data()` returns (0 = invalid).
- **Camera:** do not rotate the image (the contract image is already upright). Wait for the first image: `extract_info()` crashes on a `None` frame.
- **Speed encoder:** convert rad/s to m/s (depends on the shaft, slots and wheel radius above).
- **Rear ultrasonic:** convert m to integer cm, map `NaN` to -1 and `+inf` to the value the real SRF10 returns with no echo.
- **Steering:** convert degrees to rad and fix the sign so that positive = left.
- **Throttle:** convert the robot scale `s ∈ [-3, 3]` to `s / 3`.

# Vehicle profile: CoVAPSy 2026-27, ENSTA yellow car

<!-- The data the simulator needs to imitate the real ENSTA yellow car
     (Tamiya TT02) as it is in 2026-27. The message formats are in CONTRACT.md.

     Only data the simulator uses is listed here: data that changes what the
     robot reads on a contract topic, or how the car moves after a command.
     Data the robot side needs (calibrations, conversions) is listed at the end,
     for the robot adapter.

     Sorted by what each group unlocks in the simulator code, so the data can be
     collected step by step while the code is written. -->

How to read the columns:

- **Expected**: a hint from past code, reports, datasheets or the race rules (source in brackets). It may be outdated or not match the part really mounted: **never use it as a value**. It tells what to look for, and shows when something has changed.
- **Measured**: the only value the simulator uses, with the date. Empty = not measured yet.

## 1. Build the car and the track

Unlocks: the vehicle model and the world.

### Components

In code, name each component by its **role** (first column), never by its model.

| Role (name in code) | Component | Expected model | Measured model |
| --- | --- | --- | --- |
| `chassis` | Chassis | Tamiya TT02, shaft-driven 4WD (CoVAPSy rules, Tamiya) | |
| `motor` | Drive motor | ? (TT02 kits ship a 540 brushed motor) | |
| `esc` | Electronic speed controller | Maverick MSC-30BR-WP, brushed, 40 A (tutorial 25-26, retailer listing) | |
| `servo` | Steering servo | ? | |
| `lidar` | LiDAR | RPLidar A2M12 (tutorial 25-26); a C1 is being considered (intro 26-27) | |
| `camera` | Camera | Camera Module 3 Wide requested (camera team 24-25) | |
| `encoder` | Speed encoder | optical fork + slotted disc (final report 23-24) | |
| `ultrasonic_rear` | Rear ultrasonic sensor | SRF10 (final report 23-24) | |
| `battery` | Drive battery | NiMH 7.2 V, at most 5000 mAh (tutorial 25-26, CoVAPSy rules) | |
| `imu` | Inertial unit (not used by the 2024-25 code) | LSM6DS3, built into an Arduino Nano 33 IoT (Deep-Drive-APEX docs) | |

### Vehicle

Lengths in mm. Origin: centre of the rear axle, on the ground (CONTRACT.md).

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Drive: 4WD, or front drive removed? | which wheels push | 4WD as shipped; the rules suggest removing front drive to turn tighter (CoVAPSy rules) | |
| Wheelbase | turning radius (bicycle model) | ~257–258 (Tamiya TT02 kits) | |
| Front track | splitting the steering angle between the wheels (Ackermann) | ? | |
| Rear track | wheel contact, stability | ? | |
| Wheel radius | wheel rotation ↔ car speed, encoder | ~33 (67 mm tyres on some TT02 kits) | |
| Overall length, width, height | collision box | within the rules: 400–480 × 160–190 × 115–190 (final report 23-24) | |
| Front overhang, rear overhang | position of the collision box | ? | |
| Body shape seen from the side and from behind | what other cars' LiDAR sees; collisions | body covers > 80 %, opaque rear rectangle ≥ 150 × 110 (CoVAPSy rules) | |
| Maximum wheel angle, left | steering saturation | ? | |
| Maximum wheel angle, right | steering saturation | ? | |

### Track

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Track width (between the walls) | world | > 700 mm everywhere (CoVAPSy rules) | |
| Wall height | world, what the LiDAR and camera see | 200 mm (CoVAPSy rules) | |
| Smallest wall curve radius | world | R ≥ 400 mm; straight elements and arcs (CoVAPSy rules) | |
| Wall colours | world, camera | green on the right, red on the left in one direction, swapped in the other; green RAL 6024, red RAL 3020 (CoVAPSy rules) | |
| Floor | world, grip, camera | grey linoleum, Gerflor "concrete effect leone anthracite" (CoVAPSy rules) | |
| Shape of the ENS test track | world | ? (the race layout is unknown before race day) | |
| Obstacles | world | car-sized fixed obstacles; other cars (4–8 per race) (CoVAPSy rules) | |

## 2. Drive the simulated car with the robot code

Unlocks: actuator models and the sensors the robot code needs to run (LiDAR, encoder, ultrasonic).

### Throttle → speed

Contract throttle = robot `s / 3` (2024-25 code drives at s = 0.5–1.1, reverses at s = -1.2 to -2.0). Measure with a stopwatch over 2 m **and** log the encoder at the same time: the stopwatch gives the true speed, which checks the encoder conversion.

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Speed at throttle 0.10 (s = 0.3) | motor model | ? | |
| Speed at throttle 0.17 (s = 0.5) | motor model | ? | |
| Speed at throttle 0.27 (s = 0.8) | motor model | ? | |
| Speed at throttle 0.37 (s = 1.1) | motor model | ? | |
| Speed at throttle -0.40 (s = -1.2) | motor model, reverse | ? | |
| Speed at throttle -0.67 (s = -2.0) | motor model, reverse | ? | |
| Smallest throttle that moves the car, forward / reverse | ESC deadband | ? | |
| Battery voltage during these measurements | context of the curve | ? | |

### LiDAR

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Model | everything below | A2M12 (tutorial 25-26) | |
| Range min / max | invalid readings | A2M12: 0.2–12 m; C1: 0.05–12 m white, 6 m black (Slamtec datasheets) | |
| Points per revolution | scan resolution | A2M12: 16 000 samples/s → 1600 points at 10 Hz (0.225°); C1: 5000 samples/s → 500 points (0.72°) (Slamtec datasheets) | |
| Rate | scan rate | 10 Hz typical; A2M12 5–15 Hz, C1 8–12 Hz (Slamtec datasheets) | |
| Position x, y, z | origin of the scan | z must be below the 200 mm walls | |
| Blind sectors (angles hidden by the car itself: cabin, mast, camera, cables) | what the scan cannot see | ~60° at the back (measured on another car, Deep-Drive-APEX) | |

### Speed encoder

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Shaft it is mounted on | which rotation to publish | a drilled gear of the drivetrain, next to the motor (CoVAPSy kit items 15, 23, 24; final report 23-24: "roue dentée située sur l'axe du moteur"); the hardware overview 24-25 says a wheel | |
| Gear ratio drilled gear → wheel | shaft speed from wheel speed | less than motor → wheel (8.27 : 1 with the stock TT02 pinion); pulses per wheel turn = holes × ratio, ~44 from `TICKS_TO_METER` = 213 | |
| Rate | publishing rate | ~14 Hz (Arduino firmware) | |

### Rear ultrasonic

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Position x, y, z | origin of the measurement | ? | |
| Distance read vs real distance (5–200 cm) | bias and noise: the 2024-25 code stops reversing at 15 cm | ? | |
| Minimum range | below it: no valid reading | ~3–4 cm (SRF10 datasheet) | |
| Maximum range | beyond it: `+inf` | ~6 m detection; 11 m listening window by default (SRF10 datasheet) | |
| What it sends with nothing in range, and with an obstacle touching it | `no_echo`, `too_close` in `srf10.yaml` (now `+inf`, `-inf`) | ? (the firmware sends cm, -1 on an I2C timeout) | |
| Rate | publishing rate | ~14 Hz (Arduino firmware); one SRF10 ranging takes 65 ms by default (SRF10 datasheet) | |

## 3. Behave like the real car

Unlocks: realistic timings and dynamics. The simulation already runs without them.

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Servo delay (command → wheel starts to move) | servo model | ? | |
| Servo travel time (stop to stop) | servo model | ? | |
| Acceleration: speed over time from standstill at s = 0.5 and 1.1 (encoder log) | motor model (time constant) | ? | |
| Top speed with no load: maximum throttle, car on the stand (encoder) | motor model (top of the curve) | ? | |
| Reverse entry time | ESC model | the ESC needs reverse → neutral → reverse (tutorial 25-26) | |
| Behaviour at throttle 0: coast or brake? Stopping distance from s = 1.1 | ESC model (drag brake), rolling resistance | ? | |
| Mass (g), and front / rear split | acceleration, collisions, weight transfer | ? | |
| Tyre grip on the track floor | sliding in fast turns and collisions | ? | |
| Encoder slots per revolution | smallest measurable speed (no pulse for 250 ms → 0) | 250 ms timeout (Arduino firmware) | |
| Ultrasonic beam width | what the sensor sees off-axis | conical, fixed by the transducers (SRF10 datasheet) | |

## 4. Fine fidelity

| Parameter | Used for | Expected | Measured |
| --- | --- | --- | --- |
| Camera horizontal field of view | camera model | Module 3: ~66°, Module 3 Wide: ~102° (Raspberry Pi datasheet) | |
| Camera resolution | camera model | 160×120 (code) | |
| Camera rate | camera model | ? | |
| Camera position x, y, z and tilt | camera model | mounted upside down (camera team 24-25) | |
| Camera images of the walls under the track lighting | colours in the simulated image | ? | |
| LiDAR distance error and noise (flat wall at 0.5, 1, 2 m) | LiDAR model | C1: ±30 mm (Slamtec datasheet) | |
| LiDAR on the green and red walls (fault of the yellow car) | LiDAR model | bad detection of green (intro 26-27) | |
| Full throttle → speed curve, full and low battery | motor model | ? | |
| Battery voltage during a run | battery model | 8.2 V full, 7.3 V minimum (tutorial 25-26) | |
| Yaw rate in a constant-radius turn (IMU) | checks the turning model | ? (needs a test firmware reading the IMU) | |

## Open decisions

Not measurable: ask the team or the professor.

- Will the yellow car's A2M12 be replaced by an RPLidar C1 this year? When?
- Which constant battery voltage should the simulator publish for now?
- Should the simulator later model the speed loss as the battery discharges?
- Will a future robot code use the IMU (e.g. for SLAM)? Then the contract needs an `/imu` topic.
- Simulation engine: the organisers provide a Webots R2025a project with a standard car and the official track elements (CoVAPSy simulator page). Reuse it, or not?

## For the robot adapter

Measured on the car, but used by the robot side, not by the simulator. Move to the adapter's documentation when it exists.

- **What runs on the car:** is the code on the Raspberry Pi the 2024-25 code from GitHub, with local changes? Which firmware is on the Arduino? Which Arduino board?
- **`config.json`:** servo and ESC PWM values, `TICKS_TO_METER`. The LiDAR heading offset is not needed: the contract scan is already aligned with the car, and the adapter replaces the driver that applied it.
- **Steering:** does a positive angle in the robot code turn left or right? Are the wheels straight at 0°? Does 1° in the robot code give 1° at the wheel?
- **LiDAR array:** are indices 60–120 of the robot's array on the left?
- **SRF10 with nothing in range:** which value reaches the robot? The datasheet says the SRF10 returns **0** (or its maximum) when it hears no echo. With the 2024-25 rule "stop reversing if distance ≤ 15 and ≠ -1", a 0 would stop every reverse at once. The adapter maps `+inf` to the real value, so the simulation reproduces that behaviour.
- **SRF10 read timing:** the 2024-25 firmware reads the result 20 ms after starting a ranging, but a default SRF10 ranging takes 65 ms, and the sensor does not answer on I2C while ranging. The firmware may then often send -1 (timeout) or a stale value. Check the values on the serial line.

# Doublure ROS Contract

<!-- The only interface between the simulator and the robot code.
     Anything not written here is not part of the contract.
     Vehicle-specific data (sensor models, rates, limits, calibrations)
     lives in the vehicle profiles, in profiles/. -->

**Version:** 0.5 (draft)

## Sensors (simulator → robot)

| Sensor | Topic | ROS type | Unit | Conventions |
| --- | --- | --- | --- | --- |
| LiDAR | /scan | sensor_msgs/LaserScan | m (ranges), rad (angles) | Raw scan, as a real LiDAR driver would publish it. `frame_id: laser`. Angle 0 = vehicle forward, counter-clockwise positive (REP 103). Invalid reading = `inf` or outside `[range_min, range_max]`. The robot side does all preprocessing. |
| Camera | /camera/image_raw | sensor_msgs/Image | pixels | Raw image; colour detection is done on the robot side. Encoding `rgb8`. Upright image (first row = top of the scene). `frame_id: camera_optical`. The robot side must cope with no image having arrived yet. |
| Speed encoder | /encoder/angular_speed | std_msgs/Float32 | rad/s | Angular speed of the shaft the encoder is mounted on, taken from that shaft rotation (not from the chassis motion: a wheel spinning against a wall reads > 0). Always ≥ 0 (no direction: reversing reads as positive). 0 below the minimum measurable speed. The robot side converts to linear speed. |
| Rear ultrasonic | /ultrasonic/rear | sensor_msgs/Range | m | Pointing backwards, `frame_id: ultrasonic_rear`, `radiation_type: ULTRASOUND`. Nothing detected = `+inf`, obstacle nearer than `min_range` = `-inf`, error = `NaN` (REP 117). |
| Battery voltage | /battery | sensor_msgs/BatteryState | V | Only the `voltage` field is required; other fields may be `NaN`. |

## Commands (robot → simulator)

| Actuator | Topic | ROS type | Unit | Range | Conventions |
| --- | --- | --- | --- | --- | --- |
| Steering | /cmd/steering_angle | std_msgs/Float32 | rad | Any value; the simulator saturates at the physical limit | Requested front-wheel angle (not the servo horn angle), relative to the vehicle axis, as a single virtual wheel at the centre of the front axle (bicycle model); the simulator splits it between the two wheels (Ackermann). 0 = straight, positive = left (REP 103). The simulator models the servo: delay, maximum turning speed and saturation. The robot side converts its own units and sign to this convention. |
| Throttle | /cmd/throttle | std_msgs/Float32 | dimensionless | [-1, 1]; values outside are saturated | Fraction of the maximum throttle: 1 = full forward, -1 = full reverse, 0 = neutral. Open loop: this is an effort, not a speed. Negative = the motor pushes backwards (brakes when moving forward, reverses when stopped). The simulator models the ESC and the motor: throttle → force curve, deadband, delay before entering reverse. The robot side converts its own scale to this range. |

## General conventions

- **Coordinate frames:** Vehicle axes follow REP 103: x forward, y left, z up. The vehicle frame is `base_link` (REP 105), with its origin at the centre of the rear axle, on the ground (z = 0). Sensor frames (`laser`, `camera`, `ultrasonic_rear`) are children of `base_link`. `laser` and `camera` have x forward, like the vehicle; `ultrasonic_rear` has x backwards, the direction it measures. The camera has a second frame, `camera_optical`, child of `camera`: same position, with the image axes of REP 103 (x right, y down, z forward). The simulator publishes their mounting poses on `/tf_static`; the robot side may ignore them.
- **Angles:** rad, counter-clockwise positive seen from above, 0 = vehicle forward.
- **Units:** SI everywhere (m, s, rad, rad/s, V). Explicit exceptions: throttle (dimensionless) and images (pixels).
- **Time:** The simulator aims at real-time factor 1.0 but may run slower. `header.stamp` is simulation time, also published on `/clock` (rosgraph_msgs/Clock). The robot side must time its pauses, timeouts and loops with `/clock`, not with the system clock (wall time). `std_msgs/Float32` has no header: for those topics, the reception time is the measurement time.
- **Rates and sensor parameters:** Defined by the vehicle profiles in `profiles/`, not by this contract. The robot side must not depend on an exact rate, resolution or range.
- **QoS:** Every publisher uses `RELIABLE`, `KEEP_LAST 1`, `VOLATILE` (compatible with any subscriber; only the latest value matters). Exception: `/tf_static` uses `TRANSIENT_LOCAL`, as ROS requires.
- **Commands:** No fixed rate: the robot publishes when it decides. The last value received stays applied until a new one arrives, like a real PWM signal. Before the first command, steering = 0 and throttle = 0.
- **Topics:** Absolute names, no namespace. If several vehicles are simulated later, each one gets its own namespace (e.g. `/car1/scan`).

## Rationale

<!-- The non-obvious choices. Read before changing them. -->

- **Contract vs profile:** if changing a value would *break* the robot code, it belongs here; if it would only make the robot *work worse*, it belongs in a profile.
- **Commands are physical quantities, not PWM:** the brain says what it wants; turning that into PWM (calibration, ESC reverse sequence) is driver code and depends on the hardware. Cost: the robot's PWM calibration is not tested in simulation.
- **Throttle is an open-loop effort, not a speed:** a servo guarantees an angle (closed loop inside), an ESC does not guarantee a speed (it depends on battery, friction, slope). A command in m/s needs a speed controller on the robot side; add one before adding a m/s topic.
- **The encoder measures its own shaft, not the chassis:** a wheel spinning against a wall must read > 0, as on the real car; robot code may detect crashes from "motor pushes, encoder reads ~0".
- **`/clock`, not the system clock:** the real-time factor depends on the PC, the world and the number of cars, so it cannot be promised. With `/clock`, a pause of 1 s lasts 1 s for the simulated car at any speed. One effect remains: the computing time of the robot code is not slowed down, so below 1.0 the robot reacts a little faster than it would in reality.

## Open questions

<!-- Questions about the contract or the simulator itself.
     Questions about a specific car go in its profile. -->

- **Real-time factor:** How low can it fall before the computing time of the robot code makes the results too optimistic?

## Changelog

- 0.5: The robot side must use `/clock` for its timing; a real-time factor of 1.0 is a goal, no longer a promise.
- 0.4: `/clock` (simulation time) is part of the contract; it was already published.
- 0.3: Rear ultrasonic: an obstacle nearer than `min_range` reads `-inf` (was undefined: a car touching a wall read as nothing detected).
- 0.2: Camera images use `frame_id: camera_optical` (was `camera`), a new frame with the image axes of REP 103.
- 0.1: First draft: sensors (LiDAR, camera, speed encoder, rear ultrasonic, battery voltage), commands (steering angle, throttle) and general conventions (frames, angles, units, time, QoS, commands, topics). Vehicle-specific data lives in `profiles/`.

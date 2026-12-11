# Doublure ROS Contract

<!-- The only interface between the simulator and the robot code.
     Anything not written here is not part of the contract.
     Vehicle-specific data (sensor models, rates, limits, calibrations)
     lives in the vehicle profiles, in profiles/. -->

**Version:** 0.1 (draft)

## Sensors (simulator → robot)

| Sensor | Topic | ROS type | Unit | Conventions |
| --- | --- | --- | --- | --- |
| LiDAR | /scan | sensor_msgs/LaserScan | m (ranges), rad (angles) | Raw scan, as a real LiDAR driver would publish it. `frame_id: laser`. Angle 0 = vehicle forward, counter-clockwise positive (REP 103). Invalid reading = `inf` or outside `[range_min, range_max]`. The robot side does all preprocessing. |
| Camera | /camera/image_raw | sensor_msgs/Image | pixels | Raw image; colour detection is done on the robot side. Encoding `rgb8`. Upright image (first row = top of the scene). `frame_id: camera`. The robot side must cope with no image having arrived yet. |
| Speed encoder | /encoder/angular_speed | std_msgs/Float32 | rad/s | Angular speed of the shaft the encoder is mounted on, taken from that shaft rotation (not from the chassis motion: a wheel spinning against a wall reads > 0). Always ≥ 0 (no direction: reversing reads as positive). 0 below the minimum measurable speed. The robot side converts to linear speed. |
| Rear ultrasonic | /ultrasonic/rear | sensor_msgs/Range | m | Pointing backwards, `frame_id: ultrasonic_rear`, `radiation_type: ULTRASOUND`. Nothing detected = `+inf`, error = `NaN` (REP 117). |
| Battery voltage | /battery | sensor_msgs/BatteryState | V | Only the `voltage` field is required; other fields may be `NaN`. |

## Commands (robot → simulator)

| Actuator | Topic | ROS type | Unit | Range | Conventions |
| --- | --- | --- | --- | --- | --- |
| Steering | /cmd/steering_angle | std_msgs/Float32 | rad | Any value; the simulator saturates at the physical limit | Requested front-wheel angle (not the servo horn angle), relative to the vehicle axis, as a single virtual wheel at the centre of the front axle (bicycle model); the simulator splits it between the two wheels (Ackermann). 0 = straight, positive = left (REP 103). The simulator models the servo: delay, maximum turning speed and saturation. The robot side converts its own units and sign to this convention. |
| Throttle | /cmd/throttle | std_msgs/Float32 | dimensionless | [-1, 1]; values outside are saturated | Fraction of the maximum throttle: 1 = full forward, -1 = full reverse, 0 = neutral. Open loop: this is an effort, not a speed. Negative = the motor pushes backwards (brakes when moving forward, reverses when stopped). The simulator models the ESC and the motor: throttle → force curve, deadband, delay before entering reverse. The robot side converts its own scale to this range. |

## General conventions

- **Coordinate frames:** Vehicle axes follow REP 103: x forward, y left, z up. The vehicle frame is `base_link` (REP 105), with its origin at the centre of the rear axle, on the ground (z = 0). Sensor frames (`laser`, `camera`, `ultrasonic_rear`) are children of `base_link`. The simulator publishes their mounting poses on `/tf_static`; the robot side may ignore them.
- **Angles:** rad, counter-clockwise positive seen from above, 0 = vehicle forward.
- **Units:** SI everywhere (m, s, rad, rad/s, V). Explicit exceptions: throttle (dimensionless) and images (pixels).
- **Time:** The simulator runs at real-time factor 1.0, because the robot side may rely on the system clock (wall time). `header.stamp` is simulation time. `std_msgs/Float32` has no header: for those topics, the reception time is the measurement time.
- **Rates and sensor parameters:** Defined by the vehicle profiles in `profiles/`, not by this contract. The robot side must not depend on an exact rate, resolution or range.
- **QoS:** Every publisher uses `RELIABLE`, `KEEP_LAST 1`, `VOLATILE` (compatible with any subscriber; only the latest value matters). Exception: `/tf_static` uses `TRANSIENT_LOCAL`, as ROS requires.
- **Commands:** No fixed rate: the robot publishes when it decides. The last value received stays applied until a new one arrives, like a real PWM signal. Before the first command, steering = 0 and throttle = 0.
- **Topics:** Absolute names, no namespace. If several vehicles are simulated later, each one gets its own namespace (e.g. `/car1/scan`).

## Open questions

<!-- Questions about the contract or the simulator itself.
     Questions about a specific car go in its profile. -->

- **Simulation PC:** Can it keep a real-time factor of 1.0 with the camera enabled?

## Changelog

- 0.1: First draft: sensors (LiDAR, camera, speed encoder, rear ultrasonic, battery voltage), commands (steering angle, throttle) and general conventions (frames, angles, units, time, QoS, commands, topics). Vehicle-specific data lives in `profiles/`.

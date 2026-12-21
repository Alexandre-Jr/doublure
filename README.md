<p align="center"><img src="assets/logo.png" alt="Doublure logo: two cars on a track, seen from above" width="160"></p>

<h1 align="center">Doublure</h1>

<p align="center"><b>ROS 2 simulator for the 1/10 autonomous cars of the CoVAPSy race.</b></p>

<p align="center">
  <a href="#quick-start">Quick start</a> |
  <a href="#use-it">Use it</a> |
  <a href="#tracks-and-cars">Tracks and cars</a> |
  <a href="CONTRACT.md">Contract</a> |
  <a href="#repository">Repository</a>
</p>

![A race on the CoVAPSy 2025 track, in Gazebo: the yellow car, driven by the 2024-25 robot code, among seven opponents](assets/simulator.gif)

Doublure is a pure simulator: it contains no robot code. It talks to the
robot code only through ROS topics, so the same robot code can drive the
simulated car or the real one.

## Quick start

On any Linux, with Docker (or [without it, on Ubuntu 24.04](#install-without-docker)):

```bash
docker/build.sh       # build the image, once
docker/run.sh         # open a terminal in the container
```

In that terminal:

```bash
scripts/build.sh && source install/setup.bash
ros2 launch doublure_bringup sim.launch.py
```

And in a second one, also opened with `docker/run.sh`, to drive the car:

```bash
ros2 run doublure_teleop keyboard
```

New terminals load the workspace by themselves; the `source` is only for one that
was open before the first build, or before a new package.

## Use it

### Start the simulation

```bash
ros2 launch doublure_bringup sim.launch.py
```

| Argument | Chooses | Default |
| --- | --- | --- |
| `world:=` | the track: a file of [`tracks/`](src/doublure_worlds/tracks/), without `.yaml` | `covapsy_2026` |
| `car:=` | the car: a file of [`config/`](src/doublure_description/config/), without `.yaml` | `ensta_yellow_covapsy2627` |
| `start_position:=` | where the car starts on the grid of the track: `0` at the front, then `1`, `2`... | `0` |
| `opponents:=` | [opponents](#opponents) on the other places of the grid | `0` |
| `opponent_speed:=` | their top speed, m/s: each one a little more or less | `2.0` |
| `gui:=` | `false`: no Gazebo window, lighter; everything else works the same | `true` |
| `referee:=` | `true`: [the referee](#the-referee) times the laps, tells the collisions and the faults | `false` |
| `ideal:=` | `false`: the commands and the sensors make [the errors of the real ones](#the-errors-of-the-real-car) | `true` |
| `battery:=` | the battery at the start, in volts at rest, as a voltmeter reads it: the motor is stronger with a fuller one; `0` takes the `drive: voltage` of the car | `0` |
| `seed:=` | a number: the same errors each time with `ideal:=false`, and the same lines of the opponents; -1 draws a new one, shown in the terminal | `-1` |
| `record:=` | `true`: [records the run](#record-and-replay) | `false` |

### The errors of the real car

With `ideal:=false`, each part makes the errors of the real one; their values are
in the car file and in the files of its components, most of them still guessed:

| Part | Errors |
| --- | --- |
| LiDAR | noise, scale error, lost rays; each turn measured while the car moves, received 30 ms after its end |
| Steering | gain, offset, play of the linkage |
| Motor | weaker in reverse, the push builds up slowly |
| Battery | it empties, its voltage drops under load; the motor follows its voltage |
| Encoder | noise; the reading changes only at each pulse, 0 after the firmware timeout |
| Ultrasonic | noise, lost echoes, whole centimetres |
| Camera | white balance, saturation, noise of the pixels |

`/sim/scan_perfect`, `/sim/camera/image_raw` and `/sim/ultrasonic_perfect` keep the
LiDAR, the camera and the ultrasonic sensor without their errors, to compare.

### Opponents

With `opponents:=3`, three other cars wait on the grid, and start with the first
throttle the robot sends. They are the generic car in fixed paints (never red or green,
the colours of the walls), without sensors, and driven by the simulator: they keep
their own line along the track (drawn with `seed:=`, as the errors of the sensors:
a place across the track, waving slowly), speed up and brake smoothly, slow down
before the turns, each one daring a little more or less, and brake behind a car. They follow their path and nothing pushes them:
moving obstacles, cheap for the computer (7 of them cost a few percent). The reset
puts them back on the grid too. A track has room for as many as its start positions
minus one.

```bash
ros2 launch doublure_bringup sim.launch.py world:=covapsy_2025 start_position:=2 opponents:=3
```

### Connect the robot code

The robot code reads the sensors and sends two commands:

| | Topic | Type |
| --- | --- | --- |
| LiDAR | `/scan` | `sensor_msgs/LaserScan` |
| Camera | `/camera/image_raw` | `sensor_msgs/Image` |
| Speed encoder | `/encoder/angular_speed` | `std_msgs/Float32`, rad/s |
| Rear ultrasonic | `/ultrasonic/rear` | `sensor_msgs/Range` |
| Battery | `/battery` | `sensor_msgs/BatteryState` |
| **Throttle** (command) | `/cmd/throttle` | `std_msgs/Float32`, from -1 to 1 |
| **Steering** (command) | `/cmd/steering_angle` | `std_msgs/Float32`, rad, positive = left |

![The car driven by the 2024-25 code of the ENSTA Paris team](assets/robot.gif)

*The car driven by the 2024-25 code of the ENSTA Paris team.*

[`CONTRACT.md`](CONTRACT.md) has the details: units, conventions, time. Topics
under `/sim/` are not part of it: a real car does not have them.

### Drive by hand

```bash
ros2 run doublure_teleop keyboard
```

<img src="assets/teleop.png" alt="The teleop window: keys, Drive button, sliders and meters" width="520">

Turn on **Drive**, then hold WASD or the arrow keys. While it is off, the window
sends no command, so it can stay open while the robot drives. The car gets no
throttle once the keys are released, the window loses the keyboard or it closes.

**R** puts the car back at the start, with or without Drive. A program can do the same:

```bash
ros2 service call /sim/reset std_srvs/srv/Trigger
```

### The referee

With `referee:=true`, the terminal shows the time of each lap (also on `/sim/lap_time`),
and these events (also on `/sim/event`):

| Event | When |
| --- | --- |
| collision | the body of the car hits a wall, an obstacle or an opponent (`car`): which side, at what speed |
| scrape | the same, but going along it: at less than 30 degrees |
| wrong way | it goes back more than 2 m (CoVAPSy rules) |
| stopped | it does not move for 10 s (CoVAPSy rules) |
| flipped, off track | it cannot race any more: reset it |

### See what the sensors measure

```bash
ros2 launch doublure_bringup sensors.launch.py
```

RViz shows the car with its LiDAR (red points; in light blue the scan without its
errors), its rear ultrasonic sensor (blue cone; the paler one without its errors)
and its camera, with and without its errors.

### Record and replay

Start the simulation with `record:=true`; Ctrl+C ends the recording, in a folder
`rosbag2_<date>/`. With Docker, do it from `/ws`: a folder created elsewhere is lost
with the container.

```bash
cd /ws
ros2 launch doublure_bringup sim.launch.py referee:=true record:=true
```

To replay it, close the simulation first: both use the same topics.

```bash
ros2 launch doublure_replay replay.launch.py bag:=rosbag2_<date>
```

<img src="assets/replay.gif" alt="RViz with the sensors, above the replay window and its list of events" width="800">

RViz shows the sensors. The window shows the true speed of the car along the
recording (the wave), with which errors it was recorded (under the wave), and at
each instant:

- the commands: throttle, and steering with a thin mark where the wheels really point;
- what the car did: its true speed, with a thin mark at what the encoder read, and
  the battery voltage, from empty to full;
- what is behind it: what the ultrasonic sensor read, up to 2 m, with a thin mark at
  the true distance.

Click or drag the wave to go anywhere. The marks are the
laps and the events of the referee: the mouse on one tells what it is, a click goes
there. The button at the top right, or E, opens the list of them all. Space pauses,
the left and right arrows jump 5 s.

## Tracks and cars

**A track** is a YAML file of [`doublure_worlds/tracks/`](src/doublure_worlds/tracks/):
the guide to write, check and build one is in
[`doublure_worlds`](src/doublure_worlds/README.md).

**A car** is a YAML file of [`doublure_description/config/`](src/doublure_description/config/).
Build once after adding one; after editing it, launch again (build only to redraw its
body, if a size changed). To check its shape and where its sensors are, without
simulation:

```bash
ros2 launch doublure_description view.launch.py car:=generic
```

`look: {body: <name>}` chooses how it is drawn: a file of
[`scripts/bodies/`](src/doublure_description/scripts/bodies/), which several cars can
share; `generic` fits any size. It only changes what is seen: the sizes, the masses
and the collisions come from the car file.

## Repository

| | |
| --- | --- |
| [`CONTRACT.md`](CONTRACT.md) | the interface between the simulator and the robot code |
| [`profiles/`](profiles/) | the hardware data of each real car, and where each value comes from |
| [`docker/`](docker/), [`scripts/`](scripts/) | the container; build and clean (`scripts/clean.sh`) the workspace |

The ROS 2 packages, in [`src/`](src/):

| Package | |
| --- | --- |
| [`doublure_bringup`](src/doublure_bringup/) | the launch files of the simulation |
| [`doublure_description`](src/doublure_description/) | the cars: shape, mass, joints, sensor positions |
| [`doublure_worlds`](src/doublure_worlds/) | the tracks |
| [`doublure_actuators`](src/doublure_actuators/) | turns the commands of the robot into those of the simulated car |
| [`doublure_sensors`](src/doublure_sensors/) | what the real sensors send, from what Gazebo measures |
| [`doublure_referee`](src/doublure_referee/) | times the laps, tells the collisions and the faults |
| [`doublure_reset`](src/doublure_reset/) | puts the car back at the start |
| [`doublure_traffic`](src/doublure_traffic/) | the opponents, and their simple pilot |
| [`doublure_teleop`](src/doublure_teleop/) | drives the car by hand |
| [`doublure_replay`](src/doublure_replay/) | replays a recording |
| [`doublure_ui`](src/doublure_ui/) | what the windows share: colours, symbols, meters |

## Install without Docker

Doublure needs **ROS 2 Jazzy** and **Gazebo Harmonic**, so Ubuntu 24.04.

1. Install ROS 2 Jazzy, `ros-jazzy-desktop` and `ros-dev-tools`, following the
   [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
2. Install the dependencies the packages declare in their `package.xml`:

   ```bash
   sudo rosdep init      # once per machine; skip if it says it is already initialised
   rosdep update
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -y
   ```

3. Build and load the workspace:

   ```bash
   scripts/build.sh
   source install/setup.bash
   ```

   In every new terminal, load both ROS 2 and the workspace again:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ```

## Status

Draft. Every topic of the contract works: the two commands (steering, and
throttle through a model of the ESC, the motor and the battery) and the five
sensors (LiDAR, camera, speed encoder, rear ultrasonic, battery voltage), plus
`/tf_static`. With `ideal:=false`, the commands and every sensor make the
errors of the real ones. Most values of the car, errors included, are provisional,
not measured (see the comments in its YAML file and its profile).

## Context

Started by the ENSTA Paris team (PIE 21, 2026-27).

## License

Apache License 2.0, see [`LICENSE`](LICENSE).

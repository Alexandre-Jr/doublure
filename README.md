<p align="center"><img src="assets/logo.png" alt="Doublure logo: two cars on a track, seen from above" width="160"></p>

<h1 align="center">Doublure</h1>

<p align="center"><b>ROS 2 simulator for the 1/10 autonomous cars of the CoVAPSy race.</b></p>

<p align="center">
  <a href="#getting-started">Getting started</a> |
  <a href="CONTRACT.md">Contract</a> |
  <a href="#repository">Repository</a> |
  <a href="#status">Status</a> |
  <a href="#license">License</a>
</p>

Doublure is a pure simulator: it contains no robot code. It talks to the
robot code only through ROS topics, so the same robot code can drive the
simulated car or the real one.

## Repository

- [`CONTRACT.md`](CONTRACT.md): the interface between the simulator and the
  robot code (topics, message types, units, conventions). Anything not written
  there is not part of the interface.
- [`profiles/`](profiles/): one file per real car, with the hardware data the
  simulator imitates (sensor models, rates, limits, calibrations) and where
  each value comes from.
- [`src/`](src/): the ROS 2 packages (the repository root is the workspace):
  - [`doublure_description`](src/doublure_description/): the cars (shape, mass,
    joints, sensor positions), one YAML file per car.
  - [`doublure_worlds`](src/doublure_worlds/): the Gazebo worlds, without any car:
    race tracks described in `tracks/<name>.yaml` (straights and arcs); the
    build checks them against the CoVAPSy rules and turns each one into a world.
  - [`doublure_actuators`](src/doublure_actuators/): turns the commands of the
    robot into commands of the simulated car.
  - [`doublure_sensors`](src/doublure_sensors/): the sensors Gazebo does not
    simulate, computed from the state of the simulated car.
  - [`doublure_bringup`](src/doublure_bringup/): the launch files that put a car
    in a world.
  - [`doublure_teleop`](src/doublure_teleop/): drive the car by hand.
  - [`doublure_reset`](src/doublure_reset/): puts the car back at the start.
  - [`doublure_referee`](src/doublure_referee/): watches the race (optional).
  - [`doublure_replay`](src/doublure_replay/): replays a recording like a video, in RViz and a window.
  - [`doublure_ui`](src/doublure_ui/): what the windows share: colours, symbols, meters, sizes.
- [`docker/`](docker/): the development container.
- [`scripts/`](scripts/): build and clean the workspace.

## Getting started

Doublure targets **ROS 2 Jazzy** with **Gazebo Harmonic**. Jazzy runs on
Ubuntu 24.04 only: on Ubuntu 24.04 install it directly, on any other system
use Docker.

### With Docker (any Linux)

```bash
docker/build.sh       # build the image doublure:jazzy (once, and after changing the Dockerfile)
docker/run.sh         # open a terminal in the container; run it again for more terminals
scripts/build.sh      # build the packages (works from the host too)
```

Every new terminal in the container loads the workspace by itself. After the
first build, or after adding a package, open a new terminal or run
`source install/setup.bash`.

### Without Docker (Ubuntu 24.04)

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

`scripts/clean.sh` removes the build output (`build/`, `install/`, `log/`).

### Start the simulation

In Gazebo, a car in a world:

```bash
ros2 launch doublure_bringup sim.launch.py
```

| Argument | Chooses | Default |
| --- | --- | --- |
| `car:=` | a file of [`doublure_description/config/`](src/doublure_description/config/), without `.yaml`: `ensta_yellow_covapsy2627`, `ensta_blue_covapsy2627`, `marquinhos` (a parody), `generic` (a plain car of no team) | `ensta_yellow_covapsy2627` |
| `world:=` | a track of [`doublure_worlds/tracks/`](src/doublure_worlds/tracks/), without `.yaml`: `stadium`, `stadium_obstacles`, `covapsy_2023`, `covapsy_2024`, `covapsy_2025`, `covapsy_2025_obstacles`, `covapsy_2026` | `stadium` |
| `gui:=` | `false`: no Gazebo window, lighter; everything else works the same | `true` |
| `referee:=` | `true`: times the laps, shows them in the terminal and publishes `/sim/lap_time` | `false` |
| `record:=` | `true`: records the commands, the sensors and the events in `rosbag2_<date>/`, in the current folder | `false` |

To add a car or a track, add its file and build once. After editing a car,
launch again: no rebuild is needed, except to redraw its body after a change of
size. After editing a track, build again: the build generates its world (except
for a change of `start` alone).

In a car file, `look: {body: <name>}` chooses how the car is drawn: a file of
[`scripts/bodies/`](src/doublure_description/scripts/bodies/). Two cars can share
one; a car with a look of its own needs a new file there. It only changes what is
seen: the sizes, the masses and the collisions come from the car file. `generic`
fits any size.

### Drive the car by hand

With the simulation running, in another terminal (`docker/run.sh` again with
Docker):

```bash
ros2 run doublure_teleop keyboard
```

Click on the round **Drive** button to turn it on, then hold the arrow keys or
WASD: up to go forward, down to brake and reverse, left and right to steer. While
it is off, the window sends no command, so it can stay open while the robot
drives. Two sliders set the force and the steering angle of the keys. The car gets
no throttle once the keys are released, the window loses the keyboard or it closes.
The window can be resized.

**R** puts the car back at the start of the track, stopped; it works with or
without Drive. Any program can ask for the same through the service `/sim/reset`:

```bash
ros2 service call /sim/reset std_srvs/srv/Trigger
```

### See what the sensors measure

With the simulation running, in another terminal:

```bash
ros2 launch doublure_bringup sensors.launch.py
```

RViz shows the car with its LiDAR (red points), its rear ultrasonic sensor
(blue cone) and its camera. For the camera alone, in a larger window:

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

### Record and replay

Add `record:=true` to record a run:

```bash
cd /ws      # with Docker: a folder created elsewhere is lost with the container
ros2 launch doublure_bringup sim.launch.py world:=covapsy_2026 referee:=true record:=true
```

Ctrl+C ends the recording, in `rosbag2_<date>/`: the commands, the sensors, the
true state of the car, the laps and the resets. To see what it contains:

```bash
ros2 bag info rosbag2_<date>
```

To replay it, close the simulation first (both use the same topics), then:

```bash
ros2 launch doublure_replay replay.launch.py bag:=rosbag2_<date>
```

RViz shows the sensors, and a window the commands the car received at each instant:

| Control | Does |
| --- | --- |
| the round button, or space | plays or pauses |
| the double triangles, or left and right arrows | jumps 5 s |
| the wave (the speed of the car) | click or drag to go to any instant; it marks the laps and the resets |
| **0.25x** to **2x** | changes the speed |

The window can be resized; closing it closes the replay.

### Add a race track

A track file in [`doublure_worlds/tracks/`](src/doublure_worlds/tracks/) gives
the track in one of three ways. The first two give its centre line and one
`width` (m, between the walls), with red walls on its left and green on its right:

- `segments:`, a list of `straight: <m>`, or `arc: <degrees>` (positive = left)
  with `radius: <m>`. It starts at the origin, facing +x, and must come back to it.
  The simplest way to invent a track. See `stadium.yaml`.
- `corners:`, a closed polygon: `[x, y, radius]` at each corner, in m. Each
  corner becomes a turn of that radius, and the track always closes:

  ```yaml
  width: 0.8
  wall: {height: 0.2, thickness: 0.02}
  start: {x: 2.0, y: 0.0, yaw: 0}
  corners:
    - [0.0, 0.0, 0.8]
    - [5.0, 0.0, 0.8]
    - [5.0, 4.0, 1.0]
    - [3.0, 4.0, 0.8]
    - [3.0, 2.0, 0.8]
    - [0.0, 2.0, 0.8]
  ```

The third gives the walls themselves, so the width can change along the track:

- `walls:`, each one a closed polygon (`corners:` as above, along the middle of
  the wall), with `colour: red` or `green` and `paint: inside` (a wall around
  the track) or `outside` (an island). The way to copy a real track 1:1 from a
  photo or a plan; it needs a `start`. See `covapsy_2025.yaml`.

`start: {x, y, yaw}` (m, m, degrees) says where the car is created (its rear
axle); without it, at the origin. `obstacles:` adds fixed boxes
(`box: {x, y, yaw, size: [length, width, height]}`) and cylinders
(`cylinder: {x, y, radius, height}`), at absolute positions, each with an
optional `colour: [r, g, b]`. `markings:` paints white lines on the floor
(`line: {from: [x, y], to: [x, y], width}`), such as a start line. See
`stadium_obstacles.yaml`.

1. Copy a track: `cp src/doublure_worlds/tracks/stadium.yaml src/doublure_worlds/tracks/my_track.yaml`,
   then edit its segments.
2. Check it and look at it from above, without Gazebo:

   ```bash
   python3 src/doublure_worlds/scripts/generate_track.py src/doublure_worlds/tracks/my_track.yaml --show
   ```

   It stops with the reason if the track breaks a CoVAPSy rule (width, turn
   radius), does not close, if the start is outside the track or too near a
   wall, or if an obstacle is off the track or on the start: fix the file until
   it passes. With `walls:`, the width is measured all around the track. Otherwise it opens a window with the
   track in metres: zoom and pan with the toolbar; the coordinates under the
   mouse, at the bottom, help to choose the start (in yellow).
3. Build, then launch it: the build turns every track into a world of the same name.
   A change of `start` alone needs no build: the launch reads it from the file.

   ```bash
   scripts/build.sh
   ros2 launch doublure_bringup sim.launch.py world:=my_track
   ```

Other options: `--picture <file>.png` saves the same view as an image (no screen
needed, e.g. to share it), `--world <file>.sdf` writes the world by hand, and
`--help` lists them all. `--show` and `--picture` need matplotlib: it is in the
container; on another system, install `python3-matplotlib`.

### Check the car model

After editing a car file, check its shape and where its sensors are. In RViz,
without simulation, so the sensors measure nothing; sliders turn and steer the
wheels. It takes the same `car:=` argument:

```bash
ros2 launch doublure_description view.launch.py
```

## Status

Draft. Every topic of the contract works: the two commands (steering, and
throttle through a model of the ESC and the motor) and the five sensors (LiDAR,
camera, speed encoder, rear ultrasonic, battery voltage), plus `/tf_static`.
The sensors are ideal, without noise. Most values of the car are provisional,
not measured (see the comments in its YAML file and its profile).

## Context

Started by the ENSTA Paris team (PIE 21, 2026-27).

## License

Apache License 2.0, see [`LICENSE`](LICENSE).

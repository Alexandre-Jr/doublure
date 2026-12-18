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
  - [`doublure_worlds`](src/doublure_worlds/): the Gazebo worlds, without any car.
  - [`doublure_actuators`](src/doublure_actuators/): turns the commands of the
    robot into commands of the simulated car.
  - [`doublure_sensors`](src/doublure_sensors/): the sensors Gazebo does not
    simulate, computed from the state of the simulated car.
  - [`doublure_bringup`](src/doublure_bringup/): the launch files that put a car
    in a world.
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
| `car:=` | a file of [`doublure_description/config/`](src/doublure_description/config/), without `.yaml` | `ensta_yellow_covapsy2627` |
| `world:=` | a file of [`doublure_worlds/worlds/`](src/doublure_worlds/worlds/), without `.sdf` | `simple` |

To add a car or a world, add its file and build once. After editing an existing
file, launch again: no rebuild is needed.

### See the car model

In RViz, without simulation, with sliders to turn and steer the wheels. It takes
the same `car:=` argument:

```bash
ros2 launch doublure_description view.launch.py
```

## Status

Draft. The car stands in the world, with gravity and contact with the ground,
but it does not drive yet. Of the contract, `/scan` (an ideal LiDAR, without
noise), `/tf_static` (the sensor positions) and `/cmd/steering_angle` work. Most values
of the car are provisional, not measured (see the comments in its YAML file).

## Context

Started by the ENSTA Paris team (PIE 21, 2026-27).

## License

Apache License 2.0, see [`LICENSE`](LICENSE).

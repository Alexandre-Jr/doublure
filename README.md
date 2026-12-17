# Doublure

ROS 2 simulator for the 1/10 autonomous cars of the CoVAPSy race.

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
- [`src/`](src/): the ROS 2 packages (the repository root is the workspace).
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

`scripts/clean.sh` removes the build output (`build/`, `install/`, `log/`).

### See the car model

In RViz, with sliders to turn and steer the wheels:

```bash
ros2 launch doublure_description view.launch.py
```

Each car is one file in
[`src/doublure_description/config/`](src/doublure_description/config/); choose
it with `car:=<file name without .yaml>`. After editing a value, launch again:
no rebuild is needed.

## Status

Draft. The contract and the first vehicle profile are being written; the
development environment, the workspace and the car model exist, the simulation
does not yet.

## Context

Started by the ENSTA Paris team (PIE 21, 2026-27).

## License

Apache License 2.0, see [`LICENSE`](LICENSE).

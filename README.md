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

## Status

Draft. The contract and the first vehicle profile are being written; the
simulator itself does not exist yet.

## Context

Started by the ENSTA Paris team (PIE 21, 2026-27).

## License

Apache License 2.0, see [`LICENSE`](LICENSE).

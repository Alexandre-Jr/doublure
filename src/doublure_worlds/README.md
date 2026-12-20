# Race tracks

Each file of [`tracks/`](tracks/) describes a track; the build checks it against the
CoVAPSy rules and turns it into a Gazebo world of the same name. Commands run from
the root of the repository.

## Add a track

1. Copy a track: `cp src/doublure_worlds/tracks/stadium.yaml src/doublure_worlds/tracks/my_track.yaml`,
   then edit its segments.
2. Check it and look at it from above, without Gazebo:

   ```bash
   python3 src/doublure_worlds/scripts/generate_track.py src/doublure_worlds/tracks/my_track.yaml --show
   ```

   If something is wrong, it stops and says why: a CoVAPSy rule (width, turn
   radius), a track that does not close, a start outside it or too near a wall,
   an obstacle off the track or on the start.

   If all is well, a window shows the track in metres, with the start in yellow.
   The coordinates under the mouse, at the bottom, help to choose it.
3. Build, then launch it. A change of `start` alone needs no build.

   ```bash
   scripts/build.sh
   ros2 launch doublure_bringup sim.launch.py world:=my_track
   ```

`--picture <file>.png` saves the same view as an image, and `--help` lists the other
options. `--show` and `--picture` need matplotlib: it is in the
container; on another system, install `python3-matplotlib`.

## Describe the track

There are three ways. The first two give the centre line and one `width` (m,
between the walls), with red walls on the left and green on the right:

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

## Start, obstacles and markings

At absolute positions, in metres and degrees. See
`stadium_obstacles.yaml`.

| Key | Adds |
| --- | --- |
| `start: {x, y, yaw}` | where the car is created (its rear axle); without it, at the origin. Required with `walls:` |
| `obstacles:` | fixed boxes, `box: {x, y, yaw, size: [length, width, height]}`, and cylinders, `cylinder: {x, y, radius, height}`, each with an optional `colour: [r, g, b]` |
| `markings:` | white lines on the floor, `line: {from: [x, y], to: [x, y], width}`; the first one is the start line, which the referee uses to time the laps |

# Race tracks

Each file of [`tracks/`](tracks/) describes a track; the build checks it against the
CoVAPSy rules and turns it into a Gazebo world of the same name. Commands run from
the root of the repository.

## Add a track

1. Copy a track: `cp src/doublure_worlds/tracks/stadium.yaml src/doublure_worlds/tracks/my_track.yaml`,
   then edit its segments, and its finish line and start positions if they move
   (see [Start positions](#start-positions)).
2. Check it and look at it from above, without Gazebo:

   ```bash
   python3 src/doublure_worlds/scripts/generate_track.py src/doublure_worlds/tracks/my_track.yaml --show
   ```

   If something is wrong, it stops and says why: a CoVAPSy rule (width, turn
   radius), a track that does not close, a start position outside it or where a
   car would touch a wall or another car, an obstacle off the track or on a start
   position.

   If all is well, a window shows the track in metres, with the start positions in
   yellow, numbered. The coordinates under the mouse, at the bottom, help to
   place them.
3. Build, then launch it. A change of `start_positions` needs a build too: their
   marks are painted on the floor.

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
  start_positions:
    - {x: 2.0, y: 0.0, yaw: 0}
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
  photo or a plan; it needs `start_positions`. See `covapsy_2025.yaml`.

## Start positions, obstacles and markings

At absolute positions, in metres and degrees. See
`stadium_obstacles.yaml`.

| Key | Adds |
| --- | --- |
| `start_positions:` | the starting grid, from the front: a list of `{x, y, yaw}`, where the rear axle of each car is; a short white line is painted 0.40 m ahead of each. Without it, one position at the origin. Required with `walls:`. See [Start positions](#start-positions) |
| `obstacles:` | fixed boxes, `box: {x, y, yaw, size: [length, width, height]}`, and cylinders, `cylinder: {x, y, radius, height}`, each with an optional `colour: [r, g, b]` |
| `markings:` | white lines on the floor, `line: {from: [x, y], to: [x, y], width}`; the first one is the finish line (also the start line), which the referee uses to time the laps |

## Start positions

`start_position:=N` of the launch puts the car on position `N`, 0 being the front;
the yaw of position 0 also gives the race way, which the referee follows. The
CoVAPSy tracks have their grid just behind the finish line, in steps, as on a race
photo:

- position 0 on one lane, its mark 0.30 m behind the finish line: its rear axle
  0.70 m behind it (the mark is 0.40 m ahead of the axle);
- each next one half a row, 0.325 m, further back, on the other lane; the lanes
  0.25 m on each side of the middle of the track (less on a narrow track: keep
  the middle of each car 0.2 m from the walls);
- as many as fit before the next turn: the check refuses a car that would touch a
  wall. The spacing is a [guess]: measure it on a real grid.

Going down the left straight of `covapsy_2026.yaml`, finish line at y = 7.30:

```yaml
start_positions:
  - {x: 0.925, y: 8, yaw: -90}      # 0: left lane, 0.70 m behind the line
  - {x: 0.425, y: 8.325, yaw: -90}  # 1: right lane, half a row back
  - {x: 0.925, y: 8.65, yaw: -90}
  - {x: 0.425, y: 8.975, yaw: -90}
```

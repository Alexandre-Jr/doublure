"""Generate a Gazebo world from a track file, see doublure_worlds/tracks/."""

import argparse
import json
import os

from track_checks import (check, check_markings, check_obstacles, check_radii, check_start,
                          check_widths)
from track_geometry import from_corners, wall_faces, wall_pieces, walls
from track_output import floor_box, floor_picture, picture, world
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track', help='track file (tracks/<name>.yaml)')
    parser.add_argument('--world', help='write the Gazebo world to this .sdf file '
                        '(and next to it its floor picture, <name>_floor.png, '
                        'and its walls for the referee, <name>_walls.json)')
    parser.add_argument('--picture', help='save the track seen from above to this .png file')
    parser.add_argument('--show', action='store_true',
                        help='open a window with the track seen from above')
    arguments = parser.parse_args()

    with open(arguments.track) as file:
        track = yaml.safe_load(file)
    if 'walls' in track:
        pieces, problems = wall_pieces(track)
        problems += check_radii(track)
        if not problems:
            problems = check_widths(track, pieces)
    else:
        if 'corners' in track:
            problems = from_corners(track)
            if problems:
                parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
        pieces, end = walls(track)
        problems = check(track, end)
    if not pieces:
        parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
    problems += (check_start(track, pieces) + check_obstacles(track, pieces)
                 + check_markings(track))
    if problems:
        parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
    print(f'{arguments.track}: {len(pieces)} wall pieces')
    if arguments.world:
        # The floor picture goes next to the world, which names it without a path.
        name = os.path.splitext(os.path.basename(arguments.track))[0]
        picture_path = os.path.splitext(arguments.world)[0] + '_floor.png'
        floor_picture(floor_box(track, pieces)[1], picture_path)
        with open(arguments.world, 'w') as file:
            file.write(world(name, track, pieces, os.path.basename(picture_path)))
        with open(os.path.splitext(arguments.world)[0] + '_walls.json', 'w') as file:
            json.dump(wall_faces(pieces, track['wall']['thickness']), file)
    if arguments.picture or arguments.show:
        import matplotlib
        if not arguments.show:
            matplotlib.use('Agg')  # no window: works without a screen
        import matplotlib.pyplot as plt
        title = os.path.basename(arguments.track)
        figure = picture(pieces, track, title)
        if arguments.picture:
            figure.savefig(arguments.picture, dpi=150)
        if arguments.show:  # zoom, pan, mouse coordinates
            figure.canvas.manager.set_window_title(title)
            plt.show()


if __name__ == '__main__':
    main()

"""
Generate the look of a car from its car file: its body and its rims, as meshes.

Only what is seen (by people and the camera): masses and collisions stay in the
URDF, and the LiDAR of the car looks through its body. The car file chooses its
drawing, look: {body: <name>}: a file of bodies/, with COLOURS, body(car) and
rim(car). The sizes come from the car file; the rest is style, chosen by eye.
Frame: that of the car, x forward, z up, origin under the rear axle.
"""

import argparse
from importlib import import_module
import os

from mesh import write
import yaml


def main():
    parser = argparse.ArgumentParser(description='Generate the meshes of a car.')
    parser.add_argument('car', help='car file (config/<name>.yaml)')
    parser.add_argument('folder', help='where to write body.dae and rim.dae')
    parser.add_argument('--paint', nargs=3, type=float, metavar=('R', 'G', 'B'),
                        help='another colour for the paint of the body, 0 to 1 '
                        '(the opponents: one car, several colours)')
    arguments = parser.parse_args()

    with open(arguments.car) as file:
        car = yaml.safe_load(file)
    name = car['look']['body']
    if not os.path.isfile(os.path.join(os.path.dirname(__file__), 'bodies', f'{name}.py')):
        parser.exit(1, f'{arguments.car}: look: body: {name}: no bodies/{name}.py\n')
    look = import_module(f'bodies.{name}')
    colours = dict(look.COLOURS)
    if arguments.paint:
        colours['paint'] = tuple(arguments.paint)
    os.makedirs(arguments.folder, exist_ok=True)
    write(look.body(car), colours, os.path.join(arguments.folder, 'body.dae'))
    write(look.rim(car), colours, os.path.join(arguments.folder, 'rim.dae'))


if __name__ == '__main__':
    main()

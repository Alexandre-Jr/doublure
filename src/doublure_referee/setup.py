from setuptools import find_packages, setup

package_name = 'doublure_referee'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alexandre Minoru Ishi Junior',
    maintainer_email='158350079+Alexandre-Jr@users.noreply.github.com',
    description='The referee of the race: times the laps, tells the collisions and the faults.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lap_timer = doublure_referee.lap_timer:main',
            'referee = doublure_referee.referee:main',
        ],
    },
)

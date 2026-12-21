from setuptools import find_packages, setup

package_name = 'doublure_sensors'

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
    description='Simulated sensors that Gazebo does not provide, from the simulated car.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'encoder = doublure_sensors.encoder:main',
            'lidar = doublure_sensors.lidar:main',
            'ultrasonic = doublure_sensors.ultrasonic:main',
            'battery = doublure_sensors.battery:main',
            'camera = doublure_sensors.camera:main',
        ],
    },
)

from setuptools import find_packages, setup

package_name = 'doublure_replay'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/replay.launch.py']),
        ('share/' + package_name + '/icons', ['icons/replay.png']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alexandre Minoru Ishi Junior',
    maintainer_email='158350079+Alexandre-Jr@users.noreply.github.com',
    description='A window to replay a recording like a video, with the commands of each instant.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'window = doublure_replay.window:main'
        ],
    },
)

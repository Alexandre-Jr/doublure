from setuptools import find_packages, setup

package_name = 'doublure_ui'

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
    description='What the windows of the simulator share: colours, symbols, meters, sizes.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)

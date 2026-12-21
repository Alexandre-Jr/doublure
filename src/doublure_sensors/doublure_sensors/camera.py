"""Camera: the picture of Gazebo, with the colours and the noise of the real camera."""

import os

import numpy
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
import yaml


def white_balance(image, spec):
    """
    Systematic error, of the camera: each colour channel is a little too strong or too weak.

    The camera guesses the white of the light, and the light of a gym is not
    white: the walls do not have the colours of the simulator. All the gains up
    is also a brighter exposure.
    """
    return image * numpy.array(spec['white_balance'], dtype=numpy.float32)


def saturation(image, spec):
    """Systematic error, of the camera: the colours are paler (below 1) or stronger."""
    grey = image.mean(axis=2, keepdims=True)
    return grey + spec['saturation'] * (image - grey)


def noise(image, spec, random):
    """
    Random error, Gaussian: each value of each pixel trembles on its own.

    The sensor counts the light it gets, and that count is never exact. The
    noise of the camera of Gazebo (SDF) was tried: it hardly changes the pictures.
    """
    deviation = spec['noise'] * 255  # spec: 0 to 1
    return image + deviation * random.standard_normal(image.shape, dtype=numpy.float32)


def measure(pixels, spec, random):
    """
    Return the pixels as the real camera would see them.

    pixels: height x width x 3 of uint8, red, green, blue.
    random: a generator of numpy.
    """
    image = saturation(white_balance(pixels.astype(numpy.float32), spec), spec)
    image = noise(image, spec, random)  # last: in the sensor, after the light
    return numpy.clip(numpy.rint(image), 0, 255).astype(numpy.uint8)


class Camera(Node):
    """Receives the picture of Gazebo, publishes /camera/image_raw."""

    def __init__(self):
        super().__init__('camera')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        spec_file = os.path.join(os.path.dirname(car_file), 'components', 'camera',
                                 car['camera']['model'] + '.yaml')
        with open(spec_file) as file:
            self.spec = yaml.safe_load(file)
        # ideal: the picture of Gazebo as it is. seed: the same one gives the same errors.
        self.ideal = self.declare_parameter('ideal', False).value
        seed = self.declare_parameter('seed', -1).value
        if seed < 0:
            seed = int(numpy.random.default_rng().integers(10000))
        self.random = numpy.random.default_rng(seed)
        self.get_logger().info('Ideal camera' if self.ideal else f'Realistic camera, seed {seed}')

        self.publisher = self.create_publisher(Image, 'camera/image_raw', 1)
        self.create_subscription(Image, 'sim/camera/image_raw', self.on_image, 1)

    def on_image(self, image):
        """Change its colours, unless ideal, and pass it on."""
        if not self.ideal:
            if image.encoding != 'rgb8':
                self.get_logger().error(f'images in {image.encoding}, not rgb8: left as they are')
                self.ideal = True
            else:
                rows = numpy.frombuffer(image.data, numpy.uint8).reshape(image.height, image.step)
                pixels = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
                image.data = measure(pixels, self.spec, self.random).tobytes()
                image.step = image.width * 3
        self.publisher.publish(image)


def main():
    rclpy.init()
    # Light: the default executor would cost more for each picture.
    executor = EventsExecutor()
    executor.add_node(Camera())
    executor.spin()


if __name__ == '__main__':
    main()

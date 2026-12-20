"""Drive the car with the arrow keys or WASD, and put it back at the start with R."""

import os
import signal

from ament_index_python.packages import get_package_share_directory
from doublure_teleop.keypad import Keypad
from doublure_teleop.slider import Slider
from doublure_ui.drawing import (BACKGROUND, box, circle, FAINT, GREEN, RED, ring, SURFACE, TEXT,
                                 YELLOW)
from doublure_ui.panel import MARGIN, Meter, Panel
import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

# Sliders: start and largest value. The simulator limits both to the car.
FORCE, MAX_FORCE = 0.2, 1.0  # throttle with a key held: 1 = full throttle
ANGLE, MAX_ANGLE = 0.2, 0.35  # rad, steering with a key held
# In lower case: with Shift or Caps Lock, w comes as W.
KEYS = {'up': 'Up', 'down': 'Down', 'left': 'Left', 'right': 'Right',
        'w': 'Up', 's': 'Down', 'a': 'Left', 'd': 'Right', 'r': 'Reset'}
WIDTH, HEIGHT = 640, 352  # pixels, normal size of the window
MAX_THROTTLE = 1.0  # full meter
PERIOD = 50  # ms, between two updates
# A key held down repeats: release, press, release, press... A release only
# counts if no press follows within this time.
RELEASE_DELAY = 50  # ms


def commands(pressed, force, angle):
    """Return the throttle and the steering angle for the keys held down."""
    throttle = 0.0
    steering = 0.0
    if 'Up' in pressed:
        throttle += force
    if 'Down' in pressed:
        throttle -= force
    if 'Left' in pressed:
        steering += angle
    if 'Right' in pressed:
        steering -= angle
    return throttle, steering


class Keyboard(Panel):
    """A window that turns the keys held down into commands of the car."""

    def __init__(self, node):
        share = get_package_share_directory('doublure_teleop')
        super().__init__(
            'Doublure Teleop', os.path.join(share, 'icons', 'teleop.png'), WIDTH, HEIGHT)
        self.node = node
        self.reset_client = node.create_client(Trigger, 'sim/reset')
        self.reset_answer = None  # the reset in progress, a future
        self.pressed = set()
        self.releases = {}  # key: its release, waiting for RELEASE_DELAY
        self.throttle = node.create_publisher(Float32, 'cmd/throttle', 1)
        self.steering = node.create_publisher(Float32, 'cmd/steering_angle', 1)

        # Off at first: nothing is published, so the robot can drive alone.
        self.driving = False
        self.status = ''  # of the last reset
        self.force = Slider(self, 'force', 'Force of the keys', FORCE, MAX_FORCE)
        self.angle = Slider(self, 'angle', 'Angle of the keys (rad)', ANGLE, MAX_ANGLE)
        self.keypad = Keypad(self, self.press, self.release)
        self.redraw(WIDTH, HEIGHT)
        self.on_click('drive', lambda event: self.on_drive())
        self.window.bind('<KeyPress>', self.on_press)
        self.window.bind('<KeyRelease>', self.on_release)
        self.window.bind('<FocusOut>', self.on_focus_out)
        self.update()

    def draw(self):
        """Draw everything, for the size of now."""
        right = self.width - MARGIN
        extra = self.height - HEIGHT  # room of a taller window: around the keys
        self.message = self.header('Doublure Teleop', right)
        top = 104 + extra / 2
        self.keypad.draw(MARGIN, right, top)
        self.text(MARGIN + 3 * 58 + 25, top + 68, 'reset', FAINT, 12)

        # The button that gives the car to the keys: the symbol of a power switch
        self.switch_on, self.switch_off = (
            self.picture(64, 64, (disc, circle(32, 32, 31)), (symbol, ring(32, 33, 12, 4)),
                         (disc, box(26, 17, 38, 30)), (symbol, box(30, 17, 34, 32, 2)))
            for disc, symbol in ((YELLOW, BACKGROUND), (SURFACE, TEXT)))
        self.disc = self.image(self.width / 2, top + 40, self.switch_off, 'drive')
        self.switch = self.text(self.width / 2, top + 86, '', TEXT, style='bold', tags='drive')

        width = (self.width - 2 * MARGIN - 32) / 2
        self.force.draw(MARGIN, self.height - 80, width)
        self.angle.draw(right - width, self.height - 80, width)
        self.throttle_meter = Meter(self, MARGIN, self.height - 28, width, 'Throttle')
        self.steering_meter = Meter(self, right - width, self.height - 28, width, 'Steering')

    def on_press(self, event):
        """Press a key of the keyboard, if the window uses it."""
        key = event.keysym.lower()
        if key in KEYS:
            self.press(key)

    def press(self, key):
        """Add a key that goes down, or only repeats."""
        if key == 'r' and key not in self.pressed:  # once, even if it is held down
            self.reset()
        if key in self.releases:  # only a repeat: forget that release
            self.window.after_cancel(self.releases.pop(key))
        self.pressed.add(key)

    def on_release(self, event):
        """Wait a little: the key goes up, or only repeats."""
        key = event.keysym.lower()
        if key in KEYS:
            self.releases[key] = self.window.after(RELEASE_DELAY, self.release, key)

    def release(self, key):
        """No press came after the release: the key is really up."""
        self.releases.pop(key, None)
        self.pressed.discard(key)

    def on_focus_out(self, event):
        """Another window has the keyboard: the releases will not come here."""
        self.pressed.clear()

    def on_drive(self):
        """Turn Drive on, or off; then stop the car: it would keep the last command."""
        self.driving = not self.driving
        if not self.driving:
            self.send(0.0, 0.0)

    def reset(self):
        """Ask for the car back at the start, unless a reset is in progress."""
        if self.reset_answer is not None:
            return
        if not self.reset_client.service_is_ready():
            self.status = 'No simulation to reset'
            return
        self.status = 'Reset...'
        self.reset_answer = self.reset_client.call_async(Trigger.Request())

    def update(self):
        """Send and show the commands of the keys held down, again and again."""
        throttle, steering = 0.0, 0.0
        if self.driving:
            directions = {KEYS[key] for key in self.pressed}
            throttle, steering = commands(directions, self.force.value, self.angle.value)
            self.send(throttle, steering)
        self.canvas.itemconfig(
            self.switch, text='Drive: ON' if self.driving else 'Drive: OFF',
            fill=YELLOW if self.driving else FAINT)
        self.canvas.itemconfig(
            self.disc, image=self.switch_on if self.driving else self.switch_off)
        self.throttle_meter.show(
            throttle / MAX_THROTTLE, GREEN if throttle >= 0 else RED, f'{throttle:+.2f}')
        # Positive = left in the contract, but right on the screen.
        self.steering_meter.show(-steering / MAX_ANGLE, YELLOW, f'{steering:+.2f} rad')
        help_text = ('WASD or arrows: drive' if self.driving
                     else 'Click on the round button to drive') + '      R: back to the start'
        self.canvas.itemconfig(self.message, text=f'{help_text}\n{self.status}')
        self.keypad.show(self.pressed, KEYS if self.driving else ['r'])  # R always works
        rclpy.spin_once(self.node, timeout_sec=0)  # receives the answer of the reset
        if self.reset_answer is not None and self.reset_answer.done():
            self.status = f'Reset: {self.reset_answer.result().message}'
            self.reset_answer = None
        self.window.after(PERIOD, self.update)

    def send(self, throttle, steering):
        """Publish both commands."""
        self.throttle.publish(Float32(data=throttle))
        self.steering.publish(Float32(data=steering))

    def run(self):
        """Run until the window closes, or Ctrl+C; then stop the car."""
        # The simulator keeps the last command: without this, closing with a
        # key held would leave the car driving alone.
        signal.signal(signal.SIGINT, lambda *_: self.window.quit())
        self.window.mainloop()
        if self.driving:
            self.send(0.0, 0.0)
            self.throttle.wait_for_all_acked(Duration(seconds=1))


def main():
    # Without the signal handler of rclpy: on Ctrl+C it would close the
    # publishers before the last command, the one that stops the car.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    Keyboard(rclpy.create_node('keyboard')).run()


if __name__ == '__main__':
    main()

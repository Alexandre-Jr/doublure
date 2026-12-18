"""Drive the car with the arrow keys or WASD, through the topics of the contract."""

import os
import signal
import tkinter

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32

# Sliders: start and largest value. The simulator limits both to the car.
FORCE, MAX_FORCE = 0.2, 1.0  # throttle with a key held: 1 = full throttle
ANGLE, MAX_ANGLE = 0.2, 0.35  # rad, steering with a key held
# In lower case: with Shift or Caps Lock, w comes as W.
KEYS = {'up': 'Up', 'down': 'Down', 'left': 'Left', 'right': 'Right',
        'w': 'Up', 's': 'Down', 'a': 'Left', 'd': 'Right'}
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


class Keyboard:
    """A window that turns the keys held down into commands of the car."""

    def __init__(self, node):
        self.pressed = set()
        self.releases = {}  # key: its release, waiting for RELEASE_DELAY
        self.throttle = node.create_publisher(Float32, 'cmd/throttle', 1)
        self.steering = node.create_publisher(Float32, 'cmd/steering_angle', 1)

        self.window = tkinter.Tk(className='Doublure Teleop')  # name in the task bar
        self.window.title('Doublure Teleop')
        share = get_package_share_directory('doublure_teleop')
        self.icon = tkinter.PhotoImage(file=os.path.join(share, 'icons', 'teleop.png'))
        self.window.iconphoto(True, self.icon)
        self.label = tkinter.Label(self.window, font=('monospace', 16), padx=40, pady=20)
        self.label.pack()
        self.force = self.slider('Force', FORCE, MAX_FORCE)
        self.angle = self.slider('Steering (rad)', ANGLE, MAX_ANGLE)
        self.window.bind('<KeyPress>', self.on_press)
        self.window.bind('<KeyRelease>', self.on_release)
        self.window.bind('<FocusOut>', self.on_focus_out)
        self.update()

    def slider(self, text, value, largest):
        """Add a slider to the window, from 0 to its largest value."""
        slider = tkinter.Scale(self.window, label=text, to=largest, resolution=0.01,
                               orient='horizontal', length=260, takefocus=False)
        slider.set(value)
        slider.pack(padx=20, pady=(0, 15))
        return slider

    def on_press(self, event):
        """Add a key that goes down, or only repeats."""
        key = event.keysym.lower()
        if key not in KEYS:
            return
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

    def update(self):
        """Send and show the commands of the keys held down, again and again."""
        directions = {KEYS[key] for key in self.pressed}
        throttle, steering = commands(directions, self.force.get(), self.angle.get())
        self.send(throttle, steering)
        self.label.config(text=f'throttle {throttle:+.2f}\nsteering {steering:+.2f}')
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
        self.send(0.0, 0.0)
        self.throttle.wait_for_all_acked(Duration(seconds=1))


def main():
    # Without the signal handler of rclpy: on Ctrl+C it would close the
    # publishers before the last command, the one that stops the car.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    Keyboard(rclpy.create_node('keyboard')).run()


if __name__ == '__main__':
    main()

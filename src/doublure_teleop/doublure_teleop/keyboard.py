"""Drive the car with the arrow keys or WASD, and put it back at the start with R."""

import os
import signal
import tkinter

from ament_index_python.packages import get_package_share_directory
from doublure_teleop.keypad import BACKGROUND, Keypad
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
# Colours and fonts of the window; those of the keys are in keypad.py
TEXT, FAINT = '#ffffff', '#9da2ae'
ON, OFF = '#4f9a2c', '#4a4e59'  # the Drive button
FONT, BOLD = ('DejaVu Sans', 10), ('DejaVu Sans', 12, 'bold')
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
        self.node = node
        self.reset_client = node.create_client(Trigger, 'sim/reset')
        self.reset_answer = None  # the reset in progress, a future
        self.pressed = set()
        self.releases = {}  # key: its release, waiting for RELEASE_DELAY
        self.throttle = node.create_publisher(Float32, 'cmd/throttle', 1)
        self.steering = node.create_publisher(Float32, 'cmd/steering_angle', 1)

        self.window = tkinter.Tk(className='Doublure Teleop')  # name in the task bar
        self.window.title('Doublure Teleop')
        share = get_package_share_directory('doublure_teleop')
        self.icon = tkinter.PhotoImage(file=os.path.join(share, 'icons', 'teleop.png'))
        self.window.iconphoto(True, self.icon)
        self.window.configure(background=BACKGROUND, padx=24, pady=20)
        self.window.resizable(False, False)

        # Off at first: nothing is published, so the robot can drive alone.
        self.drive = tkinter.BooleanVar(value=False)
        self.switch = tkinter.Checkbutton(
            self.window, variable=self.drive, command=self.on_drive, indicatoron=False,
            font=BOLD, foreground=TEXT, activeforeground=TEXT, relief='flat', offrelief='flat',
            borderwidth=0, highlightthickness=0, pady=10, takefocus=False)
        self.switch.pack(fill='x')
        self.label = self.text('', FAINT, ('DejaVu Sans Mono', 12))
        self.label.pack(pady=16)
        self.keypad = Keypad(self.window, self.press, self.release)
        self.keypad.pack()
        self.text('WASD or arrows: drive      R: back to the start', FAINT).pack(pady=(12, 16))
        self.force = self.slider('Force', FORCE, MAX_FORCE)
        self.angle = self.slider('Steering (rad)', ANGLE, MAX_ANGLE)
        self.status = self.text('', FAINT)
        self.status.pack()
        self.window.bind('<KeyPress>', self.on_press)
        self.window.bind('<KeyRelease>', self.on_release)
        self.window.bind('<FocusOut>', self.on_focus_out)
        self.update()

    def text(self, text, colour, font=FONT):
        """Return a line of text for the window."""
        return tkinter.Label(self.window, text=text, font=font, foreground=colour,
                             background=BACKGROUND)

    def slider(self, text, value, largest):
        """Add a slider to the window, from 0 to its largest value."""
        row = tkinter.Frame(self.window, background=BACKGROUND)
        row.pack(fill='x', pady=(0, 12))
        tkinter.Label(row, text=text, font=FONT, foreground=FAINT, background=BACKGROUND,
                      width=14, anchor='w').pack(side='left')
        number = tkinter.Label(row, font=FONT, foreground=TEXT, background=BACKGROUND, width=5)
        number.pack(side='right')
        slider = tkinter.Scale(row, to=largest, resolution=0.01, orient='horizontal',
                               command=lambda value: number.config(text=value), showvalue=False,
                               background=FAINT, activebackground=TEXT, troughcolor=OFF,
                               highlightthickness=0, borderwidth=0, sliderrelief='flat',
                               sliderlength=18, width=12, takefocus=False)
        slider.set(value)
        slider.pack(side='left', fill='x', expand=True)
        return slider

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
        """Stop the car when Drive is turned off: it would keep the last command."""
        if not self.drive.get():
            self.send(0.0, 0.0)

    def reset(self):
        """Ask for the car back at the start, unless a reset is in progress."""
        if self.reset_answer is not None:
            return
        if not self.reset_client.service_is_ready():
            self.status.config(text='No simulation to reset')
            return
        self.status.config(text='Reset...')
        self.reset_answer = self.reset_client.call_async(Trigger.Request())

    def update(self):
        """Send and show the commands of the keys held down, again and again."""
        driving = self.drive.get()
        throttle, steering = 0.0, 0.0
        if driving:
            directions = {KEYS[key] for key in self.pressed}
            throttle, steering = commands(directions, self.force.get(), self.angle.get())
            self.send(throttle, steering)
        colour = ON if driving else OFF
        self.switch.config(text='Drive: ON' if driving else 'Drive: OFF  (click to drive)',
                           background=colour, selectcolor=colour, activebackground=colour)
        self.label.config(text=f'throttle {throttle:+.2f}   steering {steering:+.2f}',
                          foreground=TEXT if driving else FAINT)
        self.keypad.show(self.pressed, KEYS if driving else ['r'])  # R always works
        rclpy.spin_once(self.node, timeout_sec=0)  # receives the answer of the reset
        if self.reset_answer is not None and self.reset_answer.done():
            self.status.config(text=f'Reset: {self.reset_answer.result().message}')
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
        if self.drive.get():
            self.send(0.0, 0.0)
            self.throttle.wait_for_all_acked(Duration(seconds=1))


def main():
    # Without the signal handler of rclpy: on Ctrl+C it would close the
    # publishers before the last command, the one that stops the car.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    Keyboard(rclpy.create_node('keyboard')).run()


if __name__ == '__main__':
    main()

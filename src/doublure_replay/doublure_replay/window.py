"""Replay a recording like music, with the commands of each instant; RViz has the picture."""

import os
import signal

from ament_index_python.packages import get_package_share_directory
from doublure_replay.player import Player
from doublure_replay.recording import LAP, Recording, RESET, SPEED, STEERING, TEXTS, THROTTLE
from doublure_ui.drawing import (BACKGROUND, box, circle, FAINT, GREEN, polygon, RED, SURFACE,
                                 TEXT, YELLOW)
from doublure_ui.panel import MARGIN, Meter, Panel
import rclpy
from rclpy.signals import SignalHandlerOptions

# Places in the window, in pixels at its normal size
WIDTH, HEIGHT = 640, 352
WAVE, WAVE_HEIGHT = 134, 60  # top of the wave, and its height: more in a taller window
STEP, STROKE = 5, 3  # from one stroke of the wave to the next, and its width
# Below the wave, from the bottom of the window
TIMES, CONTROLS, METERS = 144, 100, 28

PERIOD = 50  # ms, between two updates
JUMP = 5.0  # s, of the buttons and the arrow keys
RATES = (0.25, 0.5, 1.0, 2.0)
# The player closes at the end of the recording: pause a little before.
END = 0.2  # s, at normal speed
MAX_THROTTLE, MAX_STEERING = 1.0, 0.35  # full meter: full throttle, rad


def clock(seconds):
    """Write a duration as minutes:seconds."""
    return f'{int(seconds // 60):02d}:{seconds % 60:04.1f}'


class Window(Panel):
    """Shows where the recording is, and the commands the car received there."""

    def __init__(self, node, recording, title):
        share = get_package_share_directory('doublure_replay')
        super().__init__(
            'Doublure Replay', os.path.join(share, 'icons', 'replay.png'), WIDTH, HEIGHT)
        self.node = node
        self.recording = recording
        self.title = title
        self.player = Player(node, recording)
        self.dragged = None  # s, where the mouse holds the wave
        self.redraw(WIDTH, HEIGHT)

        self.on_click('wave', self.on_drag)
        self.canvas.tag_bind('wave', '<B1-Motion>', self.on_drag)
        self.canvas.tag_bind('wave', '<ButtonRelease-1>', self.on_drop)
        self.on_click('toggle', lambda event: self.toggle())
        self.on_click('backward', lambda event: self.jump(-JUMP))
        self.on_click('forward', lambda event: self.jump(JUMP))
        for rate in RATES:
            self.on_click(f'rate-{rate}', lambda event, rate=rate: self.set_rate(rate))
        self.window.bind('<space>', lambda event: self.toggle())
        self.window.bind('<Left>', lambda event: self.jump(-JUMP))
        self.window.bind('<Right>', lambda event: self.jump(JUMP))
        self.update()

    def draw(self):
        """Draw everything, for the size of now."""
        self.right = self.width - MARGIN
        self.bottom = self.height - HEIGHT + WAVE + WAVE_HEIGHT  # of the wave
        self.message = self.header(self.title)
        self.draw_wave()
        self.draw_marks()
        y = self.height - TIMES
        self.elapsed = self.number(MARGIN, y, '', TEXT, 'w')
        self.number(self.right, y, clock(self.recording.end - self.recording.start), FAINT, 'e')
        self.draw_controls()
        y, width = self.height - METERS, (self.width - 2 * MARGIN - 32) / 2
        self.throttle = Meter(self, MARGIN, y, width, 'Throttle')
        self.steering = Meter(self, self.right - width, y, width, 'Steering')

    def draw_wave(self):
        """Draw the speed of the car along the recording, like the wave of a sound."""
        # Under the strokes: a click between two of them counts too.
        self.rectangle(MARGIN, WAVE, self.right, self.bottom, BACKGROUND, 'wave')
        speeds = [0.0] * (int((self.right - MARGIN) / STEP) + 1)  # the highest in each stroke
        for time, message in self.recording.messages[SPEED]:
            index = int((self.to_pixel(time) - MARGIN) / STEP)
            speeds[index] = max(speeds[index], abs(message.data))
        highest = max(speeds) or 1.0
        middle = (WAVE + self.bottom) / 2
        self.strokes = []
        for index, speed in enumerate(speeds[:-1]):
            x, half = MARGIN + index * STEP, max(1.5, speed / highest * (self.bottom - WAVE) / 2)
            self.strokes.append(
                self.rectangle(x, middle - half, x + STROKE, middle + half, SURFACE, 'wave'))
        self.played = 0  # strokes in yellow
        self.head = self.rectangle(0, 0, 0, 0, TEXT, 'wave')

    def draw_marks(self):
        """Mark the resets and the end of each lap above the wave, named if there is room."""
        marks = [(time, 'reset', RED) for time, _ in self.recording.messages[RESET]]
        for number, (time, lap) in enumerate(self.recording.messages[LAP], 1):
            marks.append((time, f'lap {number}: {lap.data:.1f} s', GREEN))
        end = 0  # of the last name, in pixels of the screen
        for time, name, colour in sorted(marks):
            x, y = self.to_pixel(time), WAVE - 12
            self.image(x, y, self.picture(12, 8, (colour, polygon((1, 0), (11, 0), (6, 7)))))
            text = self.text(x, y - 12, name, colour, 12)
            left, _, right, _ = self.canvas.bbox(text)  # keep it inside the window
            self.canvas.move(text, max(0, MARGIN * self.scale - left)
                             + min(0, self.right * self.scale - right), 0)
            left, _, right, _ = self.canvas.bbox(text)
            if left < end:
                self.canvas.delete(text)  # the colour of the mark still tells what it is
            else:
                end = right

    def draw_controls(self):
        """Draw the buttons: backward, play or pause, forward; and the speeds."""
        disc = (YELLOW, circle(32, 32, 31))
        self.play = self.picture(64, 64, disc, (BACKGROUND, polygon((25, 19), (47, 32), (25, 45))))
        self.pause = self.picture(64, 64, disc, (BACKGROUND, box(22, 20, 29, 44)),
                                  (BACKGROUND, box(35, 20, 42, 44)))
        backward = self.picture(40, 40, (TEXT, polygon((35, 31), (20, 20), (35, 9))),
                                (TEXT, polygon((20, 31), (5, 20), (20, 9))))
        forward = self.picture(40, 40, (TEXT, polygon((5, 9), (20, 20), (5, 31))),
                               (TEXT, polygon((20, 9), (35, 20), (20, 31))))
        x, y = self.width / 2, self.height - CONTROLS
        self.image(x, y, self.pause, 'toggle')
        self.image(x - 76, y, backward, 'backward')
        self.image(x + 76, y, forward, 'forward')
        for side in (-76, 76):
            self.text(x + side, y + 26, f'{JUMP:.0f} s', FAINT, 12)
        for index, rate in enumerate(reversed(RATES)):
            self.text(self.right - 16 - index * 46, y, f'{rate:g}x', FAINT, tags=f'rate-{rate}')

    def to_pixel(self, time):
        """Return where a time is on the wave."""
        duration = max(self.recording.end - self.recording.start, 1e-9)
        return MARGIN + (time - self.recording.start) / duration * (self.right - MARGIN)

    def to_time(self, pixel):
        """Return the time under a pixel of the screen, inside the recording."""
        part = (pixel / self.scale - MARGIN) / (self.right - MARGIN)
        part = max(0.0, min(part, 1.0))
        return self.recording.start + part * (self.recording.end - self.recording.start)

    def toggle(self):
        """Pause or play; at the end, play from the beginning."""
        if not self.player.ready():
            return
        if not self.player.paused:
            self.player.pause()
            return
        over = self.at_end()
        self.player.resume()
        if over:
            self.player.go_to(self.recording.start)

    def jump(self, seconds):
        """Jump forwards, or backwards if negative, without leaving the recording."""
        time = self.player.time + seconds
        self.go_to(max(self.recording.start, min(time, self.recording.end)))

    def set_rate(self, rate):
        """Change the speed of the replay."""
        if self.player.ready():
            self.player.set_rate(rate)

    def go_to(self, time):
        """Jump to a time of the recording (s)."""
        if self.player.ready():
            self.player.go_to(time)

    def on_drag(self, event):
        """Show the commands under the mouse; RViz only follows when it lets go."""
        self.dragged = self.to_time(event.x)

    def on_drop(self, event):
        """Jump to where the mouse let go."""
        self.dragged = None
        self.go_to(self.to_time(event.x))

    def at_end(self):
        """Return whether the recording is over, or almost."""
        return self.player.time >= self.recording.end - END * self.player.rate

    def update(self):
        """Follow the player and show this instant, again and again."""
        for _ in range(5):  # /clock, and the answers of the services
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.at_end() and not self.player.paused and self.player.ready():
            self.player.pause()
        self.show(self.player.time if self.dragged is None else self.dragged)
        self.window.after(PERIOD, self.update)

    def show(self, now):
        """Show an instant of the recording: read from the file, so right in pause too."""
        x = self.to_pixel(now)
        self.place(self.head, x - 1, WAVE - 4, x + 1, self.bottom + 4)
        played = max(0, min(round((x - MARGIN) / STEP), len(self.strokes)))
        for stroke in self.strokes[self.played:played]:
            self.canvas.itemconfig(stroke, fill=YELLOW)
        for stroke in self.strokes[played:self.played]:
            self.canvas.itemconfig(stroke, fill=SURFACE)
        self.played = played
        self.canvas.itemconfig(self.elapsed, text=clock(now - self.recording.start))
        self.canvas.itemconfig('toggle', image=self.play if self.player.paused else self.pause)
        for rate in RATES:
            self.canvas.itemconfig(
                f'rate-{rate}', fill=YELLOW if rate == self.player.rate else FAINT)

        throttle = self.recording.at(THROTTLE, now)
        steering = self.recording.at(STEERING, now)
        if throttle is None:
            self.throttle.show(0.0, GREEN, 'no command')
        else:
            self.throttle.show(throttle.data / MAX_THROTTLE,
                               GREEN if throttle.data >= 0 else RED, f'{throttle.data:+.2f}')
        if steering is None:
            self.steering.show(0.0, YELLOW, 'no command')
        else:
            # Positive = left in the contract, but right on the screen.
            self.steering.show(-steering.data / MAX_STEERING, YELLOW,
                               f'{steering.data:+.2f} rad')
        text = self.recording.at(TEXTS, now)
        text = '' if text is None else f'{text.name}: {text.msg}'
        self.canvas.itemconfig(
            self.message, text=text if len(text) <= 120 else text[:117] + '...')

    def run(self):
        """Run until the window closes, or Ctrl+C."""
        signal.signal(signal.SIGINT, lambda *_: self.window.quit())
        self.window.mainloop()


def main():
    # Ctrl+C closes the window, not rclpy under it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('replay')
    bag = node.declare_parameter('bag', '').value
    Window(node, Recording(bag), os.path.basename(os.path.normpath(bag))).run()


if __name__ == '__main__':
    main()

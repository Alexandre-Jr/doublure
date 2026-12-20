"""Replay a recording like music, with the commands of each instant; RViz has the picture."""

import os
import signal

from ament_index_python.packages import get_package_share_directory
from doublure_replay.player import Player
from doublure_replay.recording import (EVENT, LAP, Recording, RESET, SPEED, STEERING, TEXTS,
                                       THROTTLE)
from doublure_ui.drawing import (BACKGROUND, box, circle, FAINT, GREEN, polygon, RED, SURFACE,
                                 TEXT, YELLOW)
from doublure_ui.panel import MARGIN, Meter, Panel
import rclpy
from rclpy.signals import SignalHandlerOptions

# Places in the window, in pixels at its normal size
WIDTH, HEIGHT = 640, 352
WAVE, WAVE_HEIGHT = 134, 60  # top of the wave, and its height
# In a larger window, letters and buttons stop growing: the room goes to more rows
# for the names of the marks, then to the wave, then around everything.
LARGEST = 1.3  # times the normal size
ROWS, ROW = 8, 16  # most rows of names, and the height of one
TALLEST = 260  # height of the wave
# Of the events of the referee, by their kind
EVENT_COLOURS = {'collision': '#f08c2e', 'scrape': '#d9b48f', 'wrong way': '#c77dff',
                 'stopped': '#5bc0eb', 'flipped': '#ff5fa2', 'off track': '#ff5fa2'}
STEP, STROKE = 5, 3  # from one stroke of the wave to the next, and its width
# Below the wave, from the bottom of the content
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
            'Doublure Replay', os.path.join(share, 'icons', 'replay.png'), WIDTH, HEIGHT,
            LARGEST)
        self.node = node
        self.recording = recording
        self.title = title
        self.player = Player(node, recording)
        self.dragged = None  # s, where the mouse holds the wave
        self.redraw(WIDTH, HEIGHT)

        self.on_click('wave', self.on_drag)
        self.canvas.tag_bind('wave', '<B1-Motion>', self.on_drag)
        self.canvas.tag_bind('wave', '<ButtonRelease-1>', self.on_drop)
        for tag in ('mark', 'name'):
            self.on_click(tag, lambda event: self.go_to(self.under_mouse()[0]))
        self.canvas.tag_bind('mark', '<Enter>', self.show_detail)
        self.canvas.tag_bind('mark', '<Leave>', self.hide_detail)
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
        extra = self.height - HEIGHT
        self.rows = 1 + min(int(extra / (2 * ROW)), ROWS - 1)
        extra -= (self.rows - 1) * ROW
        height = min(WAVE_HEIGHT + extra, TALLEST)
        top = (extra - (height - WAVE_HEIGHT)) / 2  # what is left: half above, half below
        self.wave = top + WAVE + (self.rows - 1) * ROW  # its top
        self.bottom = self.wave + height
        self.end = self.bottom + HEIGHT - WAVE - WAVE_HEIGHT  # of the content
        self.message = self.header(self.title, top)
        self.draw_wave()
        self.draw_marks()
        y = self.end - TIMES
        self.elapsed = self.number(MARGIN, y, '', TEXT, 'w')
        self.number(self.right, y, clock(self.recording.end - self.recording.start), FAINT, 'e')
        self.draw_controls()
        y, width = self.end - METERS, (self.width - 2 * MARGIN - 32) / 2
        self.throttle = Meter(self, MARGIN, y, width, 'Throttle')
        self.steering = Meter(self, self.right - width, y, width, 'Steering')

    def draw_wave(self):
        """Draw the speed of the car along the recording, like the wave of a sound."""
        # Under the strokes: a click between two of them counts too.
        self.rectangle(MARGIN, self.wave, self.right, self.bottom, BACKGROUND, 'wave')
        speeds = [0.0] * (int((self.right - MARGIN) / STEP) + 1)  # the highest in each stroke
        for time, message in self.recording.messages[SPEED]:
            index = int((self.to_pixel(time) - MARGIN) / STEP)
            speeds[index] = max(speeds[index], abs(message.data))
        highest = max(speeds) or 1.0
        middle = (self.wave + self.bottom) / 2
        self.strokes = []
        for index, speed in enumerate(speeds[:-1]):
            x = MARGIN + index * STEP
            half = max(1.5, speed / highest * (self.bottom - self.wave) / 2)
            self.strokes.append(
                self.rectangle(x, middle - half, x + STROKE, middle + half, SURFACE, 'wave'))
        self.played = 0  # strokes in yellow
        self.head = self.rectangle(0, 0, 0, 0, TEXT, 'wave')

    def draw_marks(self):
        """
        Mark the laps, the events of the referee and the resets above the wave.

        Each one has a name if there is room, a short one if not. Under the
        mouse, a mark tells all it knows.
        """
        # Each mark: its time, its names from the best to the shortest, its colour
        marks = []
        for number, (time, lap) in enumerate(self.recording.messages[LAP], 1):
            marks.append((time, (f'lap {number}: {lap.data:.1f} s', f'lap {number}'), GREEN))
        for time, event in self.recording.messages[EVENT]:
            kind = event.data.partition(':')[0]
            # The other kinds say enough by themselves.
            full = self.rows > 1 and kind in ('collision', 'scrape')
            marks.append((time, (event.data, kind) if full else (kind,),
                          EVENT_COLOURS.get(kind, TEXT)))
        resets = [(time, ('reset',), RED) for time, _ in self.recording.messages[RESET]]
        if self.rows > 1:  # each name goes to the right of its mark: the last ones first
            marks.sort(reverse=True)
        details = {time: event.data for time, event in self.recording.messages[EVENT]}
        self.marks = {}  # number of a mark, or of its name: its time, and all about it
        taken = []  # the place of each name: see find_room
        for time, names, colour in marks + resets:
            x = self.to_pixel(time)
            mark = self.image(x, self.wave - 12, self.picture(
                12, 8, (colour, polygon((1, 0), (11, 0), (6, 7)))), 'mark')
            if names == ('reset',):
                self.canvas.tag_lower(mark)  # under its neighbours: they matter more
            detail = details.get(time, names[0])
            self.marks[mark] = time, (x, detail, colour)
            for name in names:
                number = self.find_room(x, name, colour, taken)
                if number is not None:
                    self.marks[number] = self.marks[mark]
                    break

    def find_room(self, x, name, colour, taken):
        """
        Write the name of a mark in the lowest row with room; return its number, or None.

        taken: the places of the other names, as row, stem, left, right, in pixels of the screen.
        The stem is the line from a name down to its mark: no name may cross it.
        """
        text = self.draw_name(x, name, colour, 'name', 'center' if self.rows == 1 else 'w')
        left, _, right, _ = self.canvas.bbox(text)
        stem = x * self.scale
        for row in range(self.rows):
            if any((row == other and left <= end and right >= start)
                   or (other < row and start <= stem <= end)
                   or (row < other and left <= line <= right)
                   for other, line, start, end in taken):
                continue
            taken.append((row, stem, left, right))
            self.canvas.move(text, 0, -row * ROW * self.scale)
            if row > 0:
                self.rectangle(x - 0.5, self.wave - 17 - row * ROW, x + 0.5, self.wave - 16,
                               colour, 'name-line')
            return text
        self.canvas.delete(text)
        return None

    def draw_name(self, x, name, colour, tag, anchor='center'):
        """Write the name of a mark above it, inside the window; return its number."""
        place = x if anchor == 'center' else x - 5  # from the left side of its mark
        text = self.text(place, self.wave - 24, name, colour, 12, anchor=anchor, tags=tag)
        left, _, right, _ = self.canvas.bbox(text)
        self.canvas.move(text, max(0, MARGIN * self.scale - left)
                         + min(0, self.right * self.scale - right), 0)
        return text

    def under_mouse(self):
        """Return the time of the mark, or of the name, under the mouse, and all about it."""
        return self.marks[self.canvas.find_withtag('current')[0]]

    def show_detail(self, event):
        """Show all about the mark under the mouse, instead of the names."""
        _, detail = self.under_mouse()
        for tag in ('name', 'name-line'):
            self.canvas.itemconfig(tag, state='hidden')
        text = self.draw_name(*detail, 'detail')
        # Not seen by the mouse: over the mark, it would hide it, and so on without end.
        self.canvas.itemconfig(text, state='disabled')
        self.canvas.config(cursor='hand2')

    def hide_detail(self, event):
        """Show the names again."""
        self.canvas.delete('detail')
        for tag in ('name', 'name-line'):
            self.canvas.itemconfig(tag, state='normal')
        self.canvas.config(cursor='')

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
        x, y = self.width / 2, self.end - CONTROLS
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
        self.place(self.head, x - 1, self.wave - 4, x + 1, self.bottom + 4)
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

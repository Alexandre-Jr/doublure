"""Replay a recording like music, with the commands of each instant; RViz has the picture."""

from math import copysign
import os
import signal

from ament_index_python.packages import get_package_share_directory
from doublure_replay.event_list import EventList, WIDTH as LIST_WIDTH
from doublure_replay.player import Player
from doublure_replay.recording import (BATTERY, CAR_STATE, EVENT, LAP, last_before, REAR,
                                       REAR_PERFECT, Recording, RESET, SPEED, STEERING, TEXTS,
                                       THROTTLE, true_speed)
from doublure_ui.drawing import (BACKGROUND, BLUE, box, circle, FAINT, GREEN, polygon, RED,
                                 SURFACE, TEXT, YELLOW)
from doublure_ui.panel import MARGIN, Meter, Panel
import rclpy
from rclpy.signals import SignalHandlerOptions

# The events of the referee and the resets, and their colours
KINDS = {'collision': '#f08c2e', 'scrape': '#e6cfa8', 'wrong way': '#c77dff',
         'stopped': '#5bc0eb', 'flipped': '#ff5fa2', 'off track': RED, 'reset': FAINT}
# Places in the window, in pixels at its normal size
WIDTH, HEIGHT = 640, 440
WAVE, WAVE_HEIGHT = 134, 60  # top of the wave, and its height
STEP, STROKE = 5, 3  # from one stroke of the wave to the next, and its width
# In a larger window, letters and buttons stop growing: the room goes to the wave,
# then around everything.
LARGEST = 1.3  # times the normal size
TALLEST = 260  # height of the wave
# Below the wave, from the bottom of the content: three rows of meters, the
# commands, what the car did, what is behind it.
TIMES, CONTROLS, COMMANDS, MEASURES, BEHIND = 232, 188, 116, 72, 28

PERIOD = 50  # ms, between two updates
JUMP = 5.0  # s, of the buttons and the arrow keys
RATES = (0.25, 0.5, 1.0, 2.0)
# The player closes at the end of the recording: pause a little before.
END = 0.2  # s, at normal speed
MAX_THROTTLE, MAX_STEERING = 1.0, 0.35  # full meter: full throttle, rad
EMPTY, FULL = 7.3, 8.2  # V, of the battery meter, for a car without its car file
FARTHEST = 2.0  # m, full rear meter: what is farther does not matter to back up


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
        self.player = Player(node, recording)
        car = recording.car
        # encoder to m/s, or None; the battery meter, from empty to full
        self.metres_per_radian = (car['wheels']['radius'] / car['encoder']['gear_ratio']
                                  if car else None)
        curve = car['battery']['curve'] if car else [(0, EMPTY), (1, FULL)]
        self.empty, self.full = curve[0][1], curve[-1][1]
        self.title = title
        self.errors = recording.errors()  # with which errors it was recorded
        self.dragged = None  # s, where the mouse holds the wave
        self.list = EventList(self, recording.start, self.events(), self.go_to)
        self.list_open = False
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
        self.on_click('list', lambda event: self.toggle_list())
        self.window.bind('e', lambda event: self.toggle_list())
        self.window.bind('<space>', lambda event: self.toggle())
        self.window.bind('<Left>', lambda event: self.jump(-JUMP))
        self.window.bind('<Right>', lambda event: self.jump(JUMP))
        self.update()

    def draw(self):
        """Draw everything, for the size of now."""
        self.right = self.width - MARGIN - (LIST_WIDTH if self.list_open else 0)
        extra = self.height - HEIGHT
        height = min(WAVE_HEIGHT + extra, TALLEST)
        top = (extra - (height - WAVE_HEIGHT)) / 2  # what is left: half above, half below
        self.wave = top + WAVE  # its top
        self.bottom = self.wave + height
        self.end = self.bottom + HEIGHT - WAVE - WAVE_HEIGHT  # of the content
        self.message = self.header(self.title, self.right - 48, top)
        # The button of the list: three lines, each after a dot
        lines = [(YELLOW if self.list_open else TEXT, shape) for y in (7, 15, 23)
                 for shape in (circle(5, y, 2), box(10, y - 1.5, 27, y + 1.5, 1))]
        self.image(self.right - 15, top + 34, self.picture(30, 30, *lines), 'list')
        self.draw_wave()
        self.draw_marks()
        if self.list_open:
            self.list.draw()
        y = self.end - TIMES
        self.elapsed = self.number(MARGIN, y, '', TEXT, 'w')
        self.text((MARGIN + self.right) / 2, y, self.errors, FAINT, 12)
        self.number(self.right, y, clock(self.recording.end - self.recording.start), FAINT, 'e')
        self.draw_controls()
        y, width = self.end - COMMANDS, (self.right - MARGIN - 32) / 2
        self.throttle = Meter(self, MARGIN, y, width, 'Throttle')
        self.steering = Meter(self, self.right - width, y, width, 'Steering')
        y = self.end - MEASURES
        self.speed = Meter(self, MARGIN, y, width, 'Speed')
        self.battery = Meter(self, self.right - width, y, width, 'Battery', centred=False)
        self.rear = Meter(self, MARGIN, self.end - BEHIND, width, 'Rear', centred=False)

    def draw_wave(self):
        """
        Draw the speed of the car along the recording, like the wave of a sound.

        Its true speed, not what the encoder read; from the encoder only in a
        recording without the true one.
        """
        # Under the strokes: a click between two of them counts too.
        self.rectangle(MARGIN, self.wave, self.right, self.bottom, BACKGROUND, 'wave')
        speeds = [0.0] * (int((self.right - MARGIN) / STEP) + 1)  # the highest in each stroke
        states = self.recording.messages[CAR_STATE]
        samples = ([(time, true_speed(state)) for time, state in states] if states else
                   [(time, message.data) for time, message in self.recording.messages[SPEED]])
        for time, speed in samples:
            index = int((self.to_pixel(time) - MARGIN) / STEP)
            speeds[index] = max(speeds[index], abs(speed))
        highest = max(speeds) or 1.0
        # Full speed meter: the fastest of the recording
        self.top_speed = highest if states else 1.0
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
        Mark the laps and the events of the referee above the wave, and the resets across it.

        Only the laps have a name; under the mouse, a mark tells what it is.
        """
        for time, _ in self.recording.messages[RESET]:
            self.dotted_line(self.to_pixel(time), self.wave - 16, self.bottom, KINDS['reset'],
                             'wave')
        self.marks = {}  # number of a mark, or of its name: its time, and all about it
        for time, event in self.recording.messages[EVENT]:
            kind = event.data.partition(':')[0]
            self.draw_mark(time, event.data, KINDS.get(kind, TEXT))
        end = 0  # of the last name, in pixels of the screen
        for number, (time, lap) in enumerate(self.recording.messages[LAP], 1):
            detail = f'lap {number}: {lap.data:.1f} s'
            mark = self.draw_mark(time, detail, GREEN)
            for name in (detail, f'lap {number}'):
                text = self.draw_name(self.to_pixel(time), name, GREEN, 'name')
                left, _, right, _ = self.canvas.bbox(text)
                if left > end:
                    self.marks[text], end = self.marks[mark], right
                    break
                self.canvas.delete(text)

    def draw_mark(self, time, detail, colour):
        """Draw a small triangle at a time of the recording; return its number."""
        x = self.to_pixel(time)
        mark = self.image(x, self.wave - 12, self.picture(
            12, 8, (colour, polygon((1, 0), (11, 0), (6, 7)))), 'mark')
        self.marks[mark] = time, (x, detail, colour)
        return mark

    def draw_name(self, x, name, colour, tag):
        """Write the name of a mark above it, inside the window; return its number."""
        text = self.text(x, self.wave - 24, name, colour, 12, tags=tag)
        left, _, right, _ = self.canvas.bbox(text)
        self.canvas.move(text, max(0, MARGIN * self.scale - left)
                         + min(0, self.right * self.scale - right), 0)
        return text

    def events(self):
        """Return the laps, the events of the referee and the resets, for the list."""
        events = [(time, 'reset', KINDS['reset']) for time, _ in self.recording.messages[RESET]]
        for number, (time, lap) in enumerate(self.recording.messages[LAP], 1):
            events.append((time, f'lap {number}: {lap.data:.1f} s', GREEN))
        for time, event in self.recording.messages[EVENT]:
            kind = event.data.partition(':')[0]
            # The other kinds say enough by themselves.
            text = event.data if kind in ('collision', 'scrape') else kind
            events.append((time, text, KINDS.get(kind, TEXT)))
        return sorted(events)

    def toggle_list(self):
        """Open the list of events at the right, or close it."""
        self.list_open = not self.list_open
        self.widen(LIST_WIDTH if self.list_open else -LIST_WIDTH)

    def under_mouse(self):
        """Return the time of the mark, or of the name, under the mouse, and all about it."""
        return self.marks[self.canvas.find_withtag('current')[0]]

    def show_detail(self, event):
        """Show all about the mark under the mouse, instead of the names."""
        _, detail = self.under_mouse()
        self.canvas.itemconfig('name', state='hidden')
        text = self.draw_name(*detail, 'detail')
        # Not seen by the mouse: over the mark, it would hide it, and so on without end.
        self.canvas.itemconfig(text, state='disabled')
        self.canvas.config(cursor='hand2')

    def hide_detail(self, event):
        """Show the names again."""
        self.canvas.delete('detail')
        self.canvas.itemconfig('name', state='normal')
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
        x, y = (MARGIN + self.right) / 2, self.end - CONTROLS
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
        if self.list_open and self.size is not None:
            self.list.show(now)
        self.canvas.itemconfig(self.elapsed, text=clock(now - self.recording.start))
        self.canvas.itemconfig('toggle', image=self.play if self.player.paused else self.pause)
        for rate in RATES:
            self.canvas.itemconfig(
                f'rate-{rate}', fill=YELLOW if rate == self.player.rate else FAINT)

        throttle = self.recording.at(THROTTLE, now)
        steering = self.recording.at(STEERING, now)
        if throttle is None:
            self.throttle.show(0.0, BLUE, 'no command')
        else:
            self.throttle.show(throttle.data / MAX_THROTTLE,
                               BLUE if throttle.data >= 0 else RED, f'{throttle.data:+.2f}')
        # Positive = left in the contract, but right on the screen.
        wheels = last_before(self.recording.wheels, now)
        self.steering.mark(None if wheels is None else -wheels / MAX_STEERING)
        real = '' if wheels is None else f', wheels {wheels:+.2f}'
        if steering is None:
            self.steering.show(0.0, YELLOW, 'no command' + real)
        else:
            self.steering.show(-steering.data / MAX_STEERING, YELLOW,
                               f'{steering.data:+.2f} rad{real}')
        self.show_speed(now)
        self.show_battery(now)
        self.show_rear(now)
        text = self.recording.at(TEXTS, now)
        text = '' if text is None else f'{text.name}: {text.msg}'
        self.canvas.itemconfig(
            self.message, text=text if len(text) <= 120 else text[:117] + '...')

    def show_speed(self, now):
        """Fill the speed meter with the true speed; mark what the encoder read."""
        state = self.recording.at(CAR_STATE, now)
        encoder = self.recording.at(SPEED, now)
        speed = 0.0 if state is None else true_speed(state)
        if encoder is None:
            read, mark = '', None
        elif self.metres_per_radian is None:
            read, mark = f', encoder {encoder.data:.0f} rad/s', None
        else:
            # The encoder has no direction: on the side the car goes.
            metres = encoder.data * self.metres_per_radian
            read, mark = f', encoder {metres:.2f}', copysign(metres, speed) / self.top_speed
        text = 'no speed' + read if state is None else f'{speed:+.2f} m/s{read}'
        self.speed.show(speed / self.top_speed, BLUE if speed >= 0 else RED, text)
        self.speed.mark(mark)

    def show_battery(self, now):
        """Fill the battery meter from empty to full."""
        battery = self.recording.at(BATTERY, now)
        if battery is None:
            self.battery.show(0.0, YELLOW, 'no voltage')
            return
        share = (battery.voltage - self.empty) / (self.full - self.empty)
        self.battery.show(share, YELLOW, f'{battery.voltage:.2f} V')

    def show_rear(self, now):
        """Fill the rear meter with what the ultrasonic sensor read; mark the perfect echo."""
        read, perfect = self.recording.at(REAR, now), self.recording.at(REAR_PERFECT, now)

        def describe(echo):
            if echo.range == float('inf'):
                return 'no echo'
            return 'too close' if echo.range == float('-inf') else f'{echo.range:.2f} m'

        def length(echo):
            return 1.0 if echo.range == float('inf') else max(0.0, echo.range) / FARTHEST

        if read is None:
            self.rear.show(0.0, BLUE, 'no echo yet')
        else:
            text = describe(read) + ('' if perfect is None else f', perfect {describe(perfect)}')
            self.rear.show(length(read), BLUE, text)
        self.rear.mark(None if perfect is None else length(perfect))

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

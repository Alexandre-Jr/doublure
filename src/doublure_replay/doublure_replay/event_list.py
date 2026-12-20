"""The list of what happened in a recording, at the right of the window."""

from bisect import bisect_right

from doublure_ui.drawing import circle, FAINT, SURFACE, TEXT, YELLOW

WIDTH = 320
TITLE, TOP, ROW = 34, 58, 24  # heights: of the title, of the first row, of each row
SPACE = 12  # at the left, at the right and at the bottom


class EventList:
    """Rows with a time, a colour and a text; a click calls on_choose with the time."""

    def __init__(self, panel, start, events, on_choose):
        self.panel = panel
        self.start = start  # s, of the recording: the times are written from there
        self.events = events  # (time, text, colour), in order of time
        self.first = 0  # the event in the first row: more if the list is scrolled
        self.current = -1  # the last event before this instant
        self.times = {}  # number of what is drawn in a row: its time
        panel.on_click('row', lambda event: on_choose(
            self.times[panel.canvas.find_withtag('current')[0]]))
        panel.canvas.bind('<Button-4>', lambda event: self.scroll(-2))  # the wheel
        panel.canvas.bind('<Button-5>', lambda event: self.scroll(2))

    def draw(self):
        """Draw the list, over the whole height of the panel."""
        self.left = self.panel.width - WIDTH
        self.rows = max(1, int((self.panel.height - TOP - SPACE) / ROW))
        self.panel.rectangle(self.left, 0, self.left + 1, self.panel.height, SURFACE)
        self.panel.text(self.left + SPACE, TITLE, 'Events' if self.events else 'No events', TEXT,
                        15, 'bold', anchor='w')
        self.draw_rows()

    def draw_rows(self):
        """Draw the events that fit, from the first one on."""
        self.first = max(0, min(self.first, len(self.events) - self.rows))
        self.panel.canvas.delete('row')
        self.times = {}
        for row, (time, text, colour) in enumerate(
                self.events[self.first:self.first + self.rows]):
            y = TOP + (row + 0.5) * ROW
            now = self.first + row == self.current
            seconds = time - self.start
            dot = self.panel.picture(8, 8, (colour, circle(4, 4, 3.5)))
            self.times.update(dict.fromkeys((
                # All along the row, under the rest: a click beside the text counts too.
                self.panel.rectangle(self.left + 2, y - ROW / 2, self.panel.width, y + ROW / 2,
                                     self.panel.canvas['background'], 'row'),
                self.panel.rectangle(self.left + 1, y - ROW / 2, self.left + 4, y + ROW / 2,
                                     YELLOW if now else self.panel.canvas['background'], 'row'),
                self.panel.text(self.left + SPACE, y,
                                f'{int(seconds // 60):02d}:{seconds % 60:04.1f}',
                                TEXT if now else FAINT, 12, anchor='w', tags='row'),
                self.panel.image(self.left + 68, y, dot, 'row'),
                self.panel.text(self.left + 78, y, text, TEXT if now else FAINT, 12, anchor='w',
                                tags='row')), time))

    def scroll(self, rows):
        """Move the list, down if positive."""
        first = self.first
        self.first = max(0, min(first + rows, len(self.events) - self.rows))
        if self.first != first:
            self.draw_rows()

    def show(self, now):
        """Light the last event before an instant, and keep it in sight."""
        current = bisect_right(self.events, now + 1e-6, key=lambda event: event[0]) - 1
        if current == self.current:
            return
        self.current = current
        if not self.first <= current < self.first + self.rows:
            self.first = current - self.rows // 2
        self.draw_rows()

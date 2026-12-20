"""A slider drawn like the meters, to choose the strength of the keys."""

from doublure_ui.drawing import circle, FAINT, SURFACE, TEXT, YELLOW

RADIUS = 8  # of the knob
STEP = 0.01


class Slider:
    """A value from 0 to the largest one, changed with the mouse."""

    def __init__(self, panel, tag, name, value, largest):
        self.panel, self.name, self.value, self.largest = panel, name, value, largest
        self.tag = tag
        panel.on_click(self.tag, self.on_drag)
        panel.canvas.tag_bind(self.tag, '<B1-Motion>', self.on_drag)

    def draw(self, x, y, width):
        """Draw it at this place of the panel."""
        self.x, self.y, self.width = x, y, width
        self.panel.text(x, y - 16, self.name, FAINT, anchor='w')
        self.number = self.panel.number(x + width, y - 16, '', TEXT, 'e')
        self.panel.rectangle(x, y, x + width, y + 4, SURFACE, self.tag)
        self.bar = self.panel.rectangle(0, 0, 0, 0, YELLOW, self.tag)
        size = 2 * RADIUS + 2
        self.knob = self.panel.image(0, 0, self.panel.picture(
            size, size, (TEXT, circle(size / 2, size / 2, RADIUS))), self.tag)
        self.show()

    def on_drag(self, event):
        """Follow the mouse, inside the slider."""
        part = max(0.0, min((event.x / self.panel.scale - self.x) / self.width, 1.0))
        self.value = round(part * self.largest / STEP) * STEP
        self.show()

    def show(self):
        """Show the value."""
        end = self.x + self.value / self.largest * self.width
        self.panel.place(self.bar, self.x, self.y, end, self.y + 4)
        self.panel.place(self.knob, end, self.y + 2)
        self.panel.canvas.itemconfig(self.number, text=f'{self.value:.2f}')

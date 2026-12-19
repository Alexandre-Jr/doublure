"""The keys of the teleop, drawn like a keyboard: they light up and can be clicked."""

import tkinter

BACKGROUND = '#26282e'
KEY, KEY_EDGE, KEY_TEXT = '#4a4e59', '#33363e', '#ffffff'
IDLE, IDLE_EDGE, IDLE_TEXT = '#33363e', '#2c2e35', '#7d828f'  # keys that do nothing now
LIT, LIT_EDGE, LIT_TEXT = '#fbdc2a', '#b89d10', '#26282e'  # held down: yellow, like the car

SIZE, GAP, DEPTH = 50, 8, 5  # px: a key, between two keys, how far a key goes down
# key: column, row, what is written on it (an arrow is drawn)
PLACES = {'w': (1, 0, 'W'), 'a': (0, 1, 'A'), 's': (1, 1, 'S'), 'd': (2, 1, 'D'),
          'r': (3.5, 0, 'R'),
          'up': (6, 0, None), 'left': (5, 1, None), 'down': (6, 1, None), 'right': (7, 1, None)}
ARROWS = {'up': (0, -9, 10, 8, -10, 8), 'down': (0, 9, 10, -8, -10, -8),
          'left': (-9, 0, 8, -10, 8, 10), 'right': (9, 0, -8, -10, -8, 10)}


def rounded(x, y, size, radius=9):
    """Return the points of a square with round corners, for a smooth polygon."""
    a, b, c, d = x, y, x + size, y + size
    r = radius
    return (a + r, b, a + r, b, c - r, b, c - r, b, c, b, c, b + r, c, b + r, c, d - r, c, d - r,
            c, d, c - r, d, c - r, d, a + r, d, a + r, d, a, d, a, d - r, a, d - r, a, b + r,
            a, b + r, a, b)


class Keypad(tkinter.Canvas):
    """Draws the keys; on_press and on_release get the name of a clicked key."""

    def __init__(self, parent, on_press, on_release):
        step = SIZE + GAP
        super().__init__(parent, width=8 * step - GAP, height=2 * step - GAP + DEPTH,
                         background=BACKGROUND, highlightthickness=0)
        self.clicked = None  # the key under the mouse button
        self.on_press, self.on_release = on_press, on_release
        for key, (column, row, text) in PLACES.items():
            x, y = column * step, row * step
            self.create_polygon(rounded(x, y + DEPTH, SIZE), smooth=True,
                                tags=(key, f'{key}-edge'))
            self.create_polygon(rounded(x, y, SIZE), smooth=True,
                                tags=(key, f'{key}-top', f'{key}-face'))
            x, y = x + SIZE / 2, y + SIZE / 2
            tags = (key, f'{key}-top', f'{key}-text')
            if text:
                self.create_text(x, y, text=text, font=('DejaVu Sans', 15, 'bold'), tags=tags)
            else:
                points = [p + (y if i % 2 else x) for i, p in enumerate(ARROWS[key])]
                self.create_polygon(points, tags=tags)
            self.tag_bind(key, '<ButtonPress-1>', lambda _, key=key: self.click(key))
        self.bind('<ButtonRelease-1>', self.unclick)
        self.down = dict.fromkeys(PLACES, False)

    def click(self, key):
        """Press the key under the mouse."""
        self.clicked = key
        self.on_press(key)

    def unclick(self, _):
        """Release it, wherever the mouse is now."""
        if self.clicked is not None:
            self.on_release(self.clicked)
            self.clicked = None

    def show(self, pressed, active):
        """Draw the keys in pressed down, and those not in active dark."""
        for key in PLACES:
            down = key in pressed
            if down != self.down[key]:
                self.move(f'{key}-top', 0, DEPTH if down else -DEPTH)
                self.down[key] = down
            if key not in active:
                face, edge, text = IDLE, IDLE_EDGE, IDLE_TEXT
            elif down:
                face, edge, text = LIT, LIT_EDGE, LIT_TEXT
            else:
                face, edge, text = KEY, KEY_EDGE, KEY_TEXT
            self.itemconfig(f'{key}-face', fill=face)
            self.itemconfig(f'{key}-edge', fill=edge)
            self.itemconfig(f'{key}-text', fill=text)

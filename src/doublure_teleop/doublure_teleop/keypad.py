"""The keys of the teleop, drawn like a keyboard: they light up and can be clicked."""

from doublure_ui.drawing import BACKGROUND, box, OCHRE, polygon, SHADOW, SURFACE, TEXT, YELLOW

SIZE, GAP, DEPTH = 50, 8, 5  # a key, between two keys, how far a key goes down
IDLE_EDGE, IDLE_TEXT = '#2c2e35', '#7d828f'
# state: colours of the face, the edge and the symbol
COLOURS = {'idle': (SHADOW, IDLE_EDGE, IDLE_TEXT),  # does nothing now
           'up': (SURFACE, SHADOW, TEXT),
           'down': (YELLOW, OCHRE, BACKGROUND)}
# key: side of the window, column from that side, row, what is written on it
PLACES = {'w': ('left', 1, 0, 'W'), 'a': ('left', 0, 1, 'A'), 's': ('left', 1, 1, 'S'),
          'd': ('left', 2, 1, 'D'), 'r': ('left', 3, 0, 'R'),
          'up': ('right', 1, 0, None), 'left': ('right', 2, 1, None),
          'down': ('right', 1, 1, None), 'right': ('right', 0, 1, None)}
ARROWS = {'up': ((0, -9), (10, 8), (-10, 8)), 'down': ((0, 9), (-10, -8), (10, -8)),
          'left': ((-9, 0), (8, -10), (8, 10)), 'right': ((9, 0), (-8, 10), (-8, -10))}


class Keypad:
    """The keys in a panel; on_press and on_release get the name of a clicked key."""

    def __init__(self, panel, on_press, on_release):
        self.panel = panel
        self.clicked = None  # the key under the mouse button
        self.on_press, self.on_release = on_press, on_release
        for key in PLACES:
            panel.on_click(f'key-{key}', lambda event, key=key: self.click(key))
            panel.canvas.tag_bind(f'key-{key}', '<ButtonRelease-1>', self.unclick)

    def draw(self, left, right, top):
        """Draw the keys: W A S D and R from the left, the arrows from the right."""
        self.looks = {}  # (key, state): its image
        self.middles = {}  # key: the middle of its face, when it is up
        self.letters = {}
        self.items = {}
        self.states = {}  # key: the state it is drawn in
        blanks = {state: self.look(state) for state in COLOURS}
        for key, (side, column, row, letter) in PLACES.items():
            offset = column * (SIZE + GAP)
            x = left + offset if side == 'left' else right - SIZE - offset
            y = top + row * (SIZE + GAP)
            for state in COLOURS:
                self.looks[key, state] = (
                    blanks[state] if letter else self.look(state, ARROWS[key]))
            self.items[key] = self.panel.image(
                x, y, self.looks[key, 'idle'], f'key-{key}', anchor='nw')
            self.middles[key] = x + SIZE / 2, y + SIZE / 2
            if letter:
                self.letters[key] = self.panel.text(
                    *self.middles[key], letter, TEXT, 20, 'bold', tags=f'key-{key}')

    def look(self, state, arrow=None):
        """Return the image of a key in a state, with an arrow or blank."""
        face, edge, symbol = COLOURS[state]
        down = DEPTH if state == 'down' else 0
        layers = [(edge, box(0, DEPTH, SIZE, SIZE + DEPTH, 9)),
                  (face, box(0, down, SIZE, SIZE + down, 9))]
        if arrow:
            layers.append((symbol, polygon(
                *((SIZE / 2 + x, SIZE / 2 + down + y) for x, y in arrow))))
        return self.panel.picture(SIZE, SIZE + DEPTH, *layers)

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
            state = 'idle' if key not in active else 'down' if key in pressed else 'up'
            if self.states.get(key) == state:
                continue
            self.states[key] = state
            self.panel.canvas.itemconfig(self.items[key], image=self.looks[key, state])
            if key in self.letters:
                x, y = self.middles[key]
                self.panel.place(self.letters[key], x, y + (DEPTH if state == 'down' else 0))
                self.panel.canvas.itemconfig(self.letters[key], fill=COLOURS[state][2])

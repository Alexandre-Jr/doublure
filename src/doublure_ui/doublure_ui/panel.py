"""A window that can change size: everything in it is drawn again, larger or smaller."""

from math import inf
import tkinter

from doublure_ui.drawing import BACKGROUND, FAINT, picture, SURFACE, TEXT

SMALLEST = 0.7  # of the normal size
DELAY = 40  # ms, between two drawings while the size changes: not at each pixel of the mouse
ICON, SQUARES = 128, 16  # pixels of an icon file, and squares it was drawn with
MARGIN = 24  # at the left and at the right


class Panel:
    """
    A window with one canvas; its content is drawn by draw(), in the class of each window.

    All the places and sizes given to a panel are those of the normal size: it
    multiplies them by self.scale. self.width and self.height, in the same unit,
    are never below the normal size: one of them is larger if the window has
    another shape, and draw() can use that room. largest: limit of self.scale;
    in a large window, there is then more room instead of larger things.

    A tag names what is drawn, to click on it: one word, tkinter splits it at spaces.
    """

    def __init__(self, title, icon, width, height, largest=inf):
        self.normal = width, height
        self.largest = largest
        self.size = None  # pixels
        self.drawing = False  # whether a redraw waits for DELAY
        self.window = tkinter.Tk(className=title)  # name in the task bar
        self.window.title(title)
        self.window.minsize(round(width * SMALLEST), round(height * SMALLEST))
        self.icon = tkinter.PhotoImage(file=icon)
        self.window.iconphoto(True, self.icon)
        self.canvas = tkinter.Canvas(self.window, width=width, height=height,
                                     background=BACKGROUND, highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', self.on_resize)

    def draw(self):
        """Draw everything: the canvas is empty."""
        raise NotImplementedError

    def on_resize(self, event):
        """Draw again soon, at the size the window has then: it may change until there."""
        if not self.drawing:
            self.drawing = True
            self.window.after(DELAY, self.follow_size)

    def follow_size(self):
        """Draw everything at the size of now."""
        self.drawing = False
        self.redraw(self.canvas.winfo_width(), self.canvas.winfo_height())

    def redraw(self, width, height):
        """Draw everything for a size of the window, in pixels."""
        if self.size == (width, height):
            return
        self.size = width, height
        self.scale = min(width / self.normal[0], height / self.normal[1], self.largest)
        self.width, self.height = width / self.scale, height / self.scale
        self.canvas.delete('all')
        self.images = []  # tkinter forgets an image that nobody keeps
        self.draw()

    def widen(self, width):
        """Make the normal size wider, narrower if negative; the window follows if it can."""
        self.normal = self.normal[0] + width, self.normal[1]
        self.window.minsize(*(round(side * SMALLEST) for side in self.normal))
        self.size = None  # to draw again, even at the same size
        if not self.window.attributes('-zoomed') and not self.window.attributes('-fullscreen'):
            self.window.geometry(f'{self.window.winfo_width() + round(width * self.scale)}'
                                 f'x{self.window.winfo_height()}')
        self.window.after(2 * DELAY, self.follow_size)

    def place(self, item, *places):
        """Move something drawn before to other places."""
        self.canvas.coords(item, *(place * self.scale for place in places))

    def text(self, x, y, text, colour, size=13, style='', family='DejaVu Sans',
             anchor='center', width=0, tags=()):
        """Write something; return its number, to change it later."""
        font = family, -max(1, round(size * self.scale)), style  # negative: in pixels
        return self.canvas.create_text(
            x * self.scale, y * self.scale, text=text, fill=colour, font=font, anchor=anchor,
            width=width * self.scale, tags=tags)

    def number(self, x, y, text, colour, anchor='center'):
        """Write a number: all the digits have the same width, so it does not shake."""
        return self.text(x, y, text, colour, family='DejaVu Sans Mono', anchor=anchor)

    def rectangle(self, left, top, right, bottom, colour, tags=()):
        """Draw a rectangle; return its number."""
        return self.canvas.create_rectangle(
            *(place * self.scale for place in (left, top, right, bottom)),
            fill=colour, width=0, tags=tags)

    def dotted_line(self, x, top, bottom, colour, tags=()):
        """Draw a thin dotted line, from top to bottom; return its number."""
        return self.canvas.create_line(
            *(place * self.scale for place in (x, top, x, bottom)), fill=colour, dash=(2, 4),
            tags=tags)

    def picture(self, width, height, *layers):
        """Return an image of these layers (see drawing.py), for the size of now."""
        self.images.append(picture(width, height, self.scale, *layers))
        return self.images[-1]

    def image(self, x, y, image, tags=(), anchor='center'):
        """Put an image in the window; return its number."""
        return self.canvas.create_image(
            x * self.scale, y * self.scale, image=image, tags=tags, anchor=anchor)

    def header(self, title, right, top=0):
        """Draw the icon, a title and a line of text up to right; return the number of the line."""
        zoom = max(1, round(64 * self.scale / SQUARES))  # whole: all the squares alike
        self.images.append(self.icon.subsample(ICON // SQUARES).zoom(zoom))
        self.image(MARGIN, top + 20, self.images[-1], anchor='nw')
        self.text(MARGIN + 80, top + 22, title, TEXT, 17, 'bold', anchor='nw')
        return self.text(MARGIN + 80, top + 50, '', FAINT, anchor='nw',
                         width=right - MARGIN - 80)

    def on_click(self, tag, command):
        """Call a function when something is clicked; the mouse shows a hand over it."""
        self.canvas.tag_bind(tag, '<Button-1>', command)
        self.canvas.tag_bind(tag, '<Enter>', lambda event: self.canvas.config(cursor='hand2'))
        self.canvas.tag_bind(tag, '<Leave>', lambda event: self.canvas.config(cursor=''))


class Meter:
    """
    The bar of a value, with its number.

    centred: a signed value, filled from the middle, empty for zero; otherwise
    filled from the left.
    """

    def __init__(self, panel, x, y, width, name, centred=True):
        self.panel, self.x, self.y, self.width = panel, x, y, width
        self.centred = centred
        self.middle = x + width / 2
        panel.text(x, y - 16, name, FAINT, anchor='w')
        self.number = panel.number(x + width, y - 16, '', TEXT, 'e')
        panel.rectangle(x, y, x + width, y + 8, SURFACE)
        self.bar = panel.rectangle(0, 0, 0, 0, SURFACE)
        if centred:
            panel.rectangle(self.middle - 0.5, y - 3, self.middle + 0.5, y + 11, TEXT)
        self.tick = panel.rectangle(0, 0, 0, 0, TEXT)  # hidden until mark

    def to_x(self, length):
        """Return where a length is: -1 to 1 from the middle, or 0 to 1 from the left."""
        if self.centred:
            return self.middle + self.width / 2 * max(-1.0, min(length, 1.0))
        return self.x + self.width * max(0.0, min(length, 1.0))

    def show(self, length, colour, text):
        """Fill it up to length, and write text as its number."""
        start, end = self.middle if self.centred else self.x, self.to_x(length)
        self.panel.place(self.bar, min(start, end), self.y, max(start, end), self.y + 8)
        self.panel.canvas.itemconfig(self.bar, fill=colour)
        self.panel.canvas.itemconfig(self.number, text=text)

    def mark(self, length):
        """Draw a thin mark across the bar at a second value; None hides it."""
        if length is None:
            self.panel.place(self.tick, 0, 0, 0, 0)
            return
        x = self.to_x(length)
        self.panel.place(self.tick, x - 1, self.y - 4, x + 1, self.y + 12)

"""Reusable Volgas interface components, built on plain Tk so they look the
same on Windows, macOS and Linux (native tk.Button ignores colours on
macOS). Every interactive component has hover, pressed, keyboard-focus and
disabled states, all taken from volgas_theme.
"""
import math
import tkinter as tk
from tkinter import font as tkfont

import volgas_buttons as vb
import volgas_theme as T


def round_rect_points(x1, y1, x2, y2, r):
    r = max(0, min(r, (x2 - x1) / 2, (y2 - y1) / 2))
    return [x1 + r, y1, x2 - r, y1, x2, y1, x2, y1 + r, x2, y2 - r, x2, y2,
            x2 - r, y2, x1 + r, y2, x1, y2, x1, y2 - r, x1, y1 + r, x1, y1]


def draw_round_rect(canvas, x1, y1, x2, y2, r, **kwargs):
    return canvas.create_polygon(round_rect_points(x1, y1, x2, y2, r), smooth=True, **kwargs)


# ---------- buttons ----------

_BUTTON_STYLES = {
    # variant: (bg, hover_bg, pressed_bg, fg, border)
    "primary": (T.ACCENT, T.ACCENT_HOVER, "#2bb4bf", T.TEXT_ON_ACCENT, T.ACCENT),
    "secondary": (T.SURFACE_RAISED, "#2a303b", "#343b48", T.TEXT_PRIMARY, T.BORDER_STRONG),
    "ghost": (T.SURFACE_CARD, T.SURFACE_RAISED, "#2a303b", T.TEXT_PRIMARY, T.SURFACE_CARD),
}


class FlatButton(tk.Label):
    """A themed push button. command() runs on click, Enter or Space when
    focused. set_enabled(False) greys it out and ignores input. padx/pady
    are for a 100% display and scaled here."""

    def __init__(self, master, text, command=None, variant="secondary", font=None, padx=14, pady=5,
                 selected=False, **kwargs):
        self._variant = variant
        self._command = command
        self._enabled = True
        self._hover = False
        self._pressed = False
        self._selected = selected
        bg, _h, _p, fg, border = _BUTTON_STYLES[variant]
        super().__init__(master, text=text, font=font or T.FONT_BODY, bg=bg, fg=fg, padx=T.px(padx),
                         pady=T.px(pady),
                         cursor="hand2", takefocus=1, highlightthickness=1, highlightbackground=border,
                         highlightcolor=T.TEXT_PRIMARY, **kwargs)
        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)
        self.bind("<ButtonPress-1>", self._on_press)
        self.bind("<ButtonRelease-1>", self._on_release)
        self.bind("<Return>", self._invoke)
        self.bind("<space>", self._invoke)
        self.bind("<FocusIn>", lambda _e: self._paint())
        self.bind("<FocusOut>", lambda _e: self._paint())
        self._paint()

    def _paint(self):
        bg, hover_bg, pressed_bg, fg, border = _BUTTON_STYLES[self._variant]
        if not self._enabled:
            self.config(bg=T.SURFACE_CARD, fg=T.TEXT_DISABLED, highlightbackground=T.BORDER, cursor="")
            return
        if self._selected:
            bg, border = T.SURFACE_RAISED, T.ACCENT
            fg = T.ACCENT
        color = pressed_bg if self._pressed else hover_bg if self._hover else bg
        self.config(bg=color, fg=fg, highlightbackground=border, cursor="hand2")

    def _on_enter(self, _e):
        self._hover = True
        self._paint()

    def _on_leave(self, _e):
        self._hover = self._pressed = False
        self._paint()

    def _on_press(self, _e):
        if self._enabled:
            self._pressed = True
            self._paint()

    def _on_release(self, e):
        was_pressed, self._pressed = self._pressed, False
        self._paint()
        inside = 0 <= e.x < self.winfo_width() and 0 <= e.y < self.winfo_height()
        if was_pressed and inside:
            self._invoke()

    def _invoke(self, _e=None):
        if self._enabled and self._command:
            self._command()
        return "break"

    def set_enabled(self, enabled):
        self._enabled = bool(enabled)
        self.config(takefocus=1 if enabled else 0)
        self._paint()

    def set_selected(self, selected):
        self._selected = bool(selected)
        self._paint()

    def set_text(self, text):
        self.config(text=text)

    def set_command(self, command):
        self._command = command

    def invoke(self):
        self._invoke()


# ---------- wheel button markers ----------

class WheelButtonMarkers:
    """Highlights for the wheel's buttons, drawn over the wheel photo on a
    canvas (create the photo first so they sit on top). Button n sits on one
    part of the wheel (volgas_buttons.PARTS: a round button's cap, or a
    paddle's outline); set_parts() says which. place() says where the square
    wheel image is (centre, side, and how far the wheel is turned clockwise)
    and the highlights follow it. set_lit() lights the buttons held down - a
    round button's cap fills, a paddle's outline brightens; set_assigned()
    marks buttons already calibrated (green outline) and set_focus() rings the
    one being asked for. idle="outline" also draws a faint outline of every
    part, numbers="always" numbers them (for calibrating); the defaults show
    nothing until a button is held."""

    def __init__(self, canvas, count, tag="wheel_buttons", numbers="never", idle="none"):
        self.canvas, self.count, self.numbers, self.idle = canvas, count, numbers, idle
        self.parts = [None] * count
        self._painted = [None] * count   # what each highlight currently looks like, to restyle only on a change
        self._lit = self._assigned = 0
        self._focus = None
        self._geom = None
        hidden = {"state": "hidden", "tags": tag}
        self._ovals = [canvas.create_oval(0, 0, 0, 0, **hidden) for _ in range(count)]
        self._polys = [canvas.create_polygon(0, 0, 0, 0, 0, 0, fill="", joinstyle="round", **hidden)
                       for _ in range(count)]
        font = ("Segoe UI", 8, "bold")
        self._shadows = [canvas.create_text(0, 0, text=str(i + 1), font=font, fill="#000000", **hidden)
                         for i in range(count)]
        self._labels = [canvas.create_text(0, 0, text=str(i + 1), font=font, fill="#ffffff", **hidden)
                        for i in range(count)]

    def set_parts(self, parts):
        self.parts = (list(parts) + [None] * self.count)[:self.count]
        self._painted = [None] * self.count
        self.layout()

    def place(self, cx, cy, size, angle_deg=0.0):
        self._geom = (cx, cy, size, angle_deg)
        self.layout()

    def layout(self):
        """Put every visible highlight where the photo has it. Highlights that
        aren't shown (the idle ones on Home) cost nothing here, and a
        highlight is restyled only when its look changed: this runs on every
        redraw of the turning wheel, so it has to be cheap."""
        if self._geom is None:
            return
        cx, cy, size, angle = self._geom
        turn = vb.rotator(angle)
        numbers = self.numbers == "always"
        for i in range(self.count):
            part = self.parts[i]
            style = self._style(i) if part is not None and size > 0 else None
            if style is None and not (numbers and part is not None and size > 0):
                self._hide(i)
                continue
            shape = vb.PARTS[part]
            circle = shape[0] == "circle"
            if circle:
                dx, dy = turn(shape[1], shape[2])
                x, y, r = cx + dx * size, cy + dy * size, shape[3] * size
                if style is not None:
                    self.canvas.coords(self._ovals[i], x - r, y - r, x + r, y + r)
            else:
                if style is not None:
                    flat = []
                    for fx, fy in shape[1]:
                        dx, dy = turn(fx, fy)
                        flat += [cx + dx * size, cy + dy * size]
                    self.canvas.coords(self._polys[i], *flat)
                mx, my = vb.part_centre(part)
                dx, dy = turn(mx, my)
                x, y = cx + dx * size, cy + dy * size
            if numbers:
                self.canvas.coords(self._shadows[i], x + 1, y + 1)
                self.canvas.coords(self._labels[i], x, y)
            self._paint(i, circle, style, numbers)

    def _style(self, i):
        """How button i's highlight looks right now, or None for not shown."""
        circle = self.parts[i] is not None and vb.PARTS[self.parts[i]][0] == "circle"
        if self._lit >> i & 1:
            return (T.ACCENT, "", 0) if circle else ("", T.ACCENT, 4)
        if self._focus == i:
            return ("", T.ACCENT, 3)
        if self._assigned >> i & 1:
            return ("", T.STATUS_OK, 3)
        if self.idle == "outline":
            return ("", "#9aa3b2", 1)
        return None

    def _hide(self, i):
        if self._painted[i] == "hidden":
            return
        self._painted[i] = "hidden"
        for items in (self._ovals, self._polys, self._shadows, self._labels):
            self.canvas.itemconfig(items[i], state="hidden")

    def _paint(self, i, circle, style, numbers):
        key = (circle, style, numbers)
        if self._painted[i] == key:
            return
        self._painted[i] = key
        shown, other = (self._ovals[i], self._polys[i]) if circle else (self._polys[i], self._ovals[i])
        self.canvas.itemconfig(other, state="hidden")
        if style is None:
            self.canvas.itemconfig(shown, state="hidden")
        else:
            fill, outline, width = style
            options = {"fill": fill, "outline": outline}
            if width:
                options["width"] = width
            self.canvas.itemconfig(shown, state="normal", **options)
        number = "normal" if numbers else "hidden"
        self.canvas.itemconfig(self._shadows[i], state=number)
        self.canvas.itemconfig(self._labels[i], state=number)

    def set_lit(self, mask):
        if mask != self._lit:
            self._lit = mask
            self.layout()

    def set_assigned(self, mask):
        if mask != self._assigned:
            self._assigned = mask
            self.layout()

    def set_focus(self, index):
        if index != self._focus:
            self._focus = index
            self.layout()


# ---------- status pill ----------

STATUS_STYLES = {
    "ok": (T.STATUS_OK_BG, T.STATUS_OK),
    "warn": (T.STATUS_WARN_BG, T.STATUS_WARN),
    "error": (T.STATUS_ERROR_BG, T.STATUS_ERROR),
    "idle": (T.STATUS_IDLE_BG, T.TEXT_SECONDARY),
    "info": (T.STATUS_INFO_BG, T.ACCENT),
}


class StatusPill(tk.Canvas):
    """Rounded status label: a coloured dot plus text, e.g. "Connected".
    The state always shows as words as well as colour."""

    def __init__(self, master, kind="idle", text="", bg=T.SURFACE_CARD, font=None):
        self._font = tkfont.Font(font=font or T.FONT_CAPTION)
        h = self._font.metrics("linespace") + T.px(8)
        super().__init__(master, height=h, width=10, bg=bg, highlightthickness=0, bd=0)
        self._kind, self._text = None, None
        self.set(kind, text)

    def set(self, kind, text):
        if (kind, text) == (self._kind, self._text):
            return
        self._kind, self._text = kind, text
        fill, fg = STATUS_STYLES.get(kind, STATUS_STYLES["idle"])
        h = int(self.cget("height"))
        dot, left, gap, right = T.px(7), T.px(10), T.px(6), T.px(12)
        text_w = self._font.measure(text)
        w = left + dot + gap + text_w + right
        self.config(width=w)
        self.delete("all")
        draw_round_rect(self, 0, 0, w, h, h / 2, fill=fill, outline="")
        cy = h / 2
        self.create_oval(left, cy - dot / 2, left + dot, cy + dot / 2, fill=fg, outline="")
        self.create_text(left + dot + gap, cy, text=text, fill=fg, font=self._font, anchor="w")


# ---------- toasts ----------

class Toaster:
    """Non-blocking messages in the bottom-right corner of the window,
    replacing modal pop-ups for information and warnings. Each message
    disappears on its own after a few seconds, or when clicked; a sticky one stays until it's closed (✕ or a
    click) or close() is called."""

    MAX_VISIBLE = 3

    def __init__(self, root):
        self.root = root
        self._items = []

    def show(self, text, kind="info", ms=T.TOAST_MS, sticky=False, on_close=None):
        """on_close() runs when the user closes a sticky message (not when close() or a newer message does)."""
        fill, fg = STATUS_STYLES.get(kind, STATUS_STYLES["info"])
        frame = tk.Frame(self.root, bg=fill, highlightthickness=1, highlightbackground=fg, cursor="hand2")
        bar = tk.Frame(frame, bg=fg, width=T.px(4))
        bar.pack(side="left", fill="y")
        label = tk.Label(frame, text=text, font=T.FONT_BODY, fg=T.TEXT_PRIMARY, bg=fill, justify="left",
                         wraplength=T.px(360), padx=T.px(12), pady=T.px(10))
        label.pack(side="left")
        frame.label, frame.on_close = label, on_close
        clickable = [frame, label, bar]
        if sticky:
            close = tk.Label(frame, text="✕", font=T.FONT_BODY, fg=T.TEXT_SECONDARY, bg=fill, padx=T.px(10),
                             cursor="hand2")
            close.pack(side="right", fill="y")
            clickable.append(close)
        for w in clickable:
            w.bind("<Button-1>", lambda _e, f=frame: self._dismiss(f, by_user=True))
        self._items.append(frame)
        while len(self._items) > self.MAX_VISIBLE:
            self._dismiss(self._items[0])
        self._relayout()
        if not sticky:
            self.root.after(ms, lambda f=frame: self._dismiss(f))
        return frame

    def is_shown(self, frame):
        return frame in self._items

    def update(self, frame, text):
        if frame in self._items and frame.label.cget("text") != text:
            frame.label.config(text=text)
            self._relayout()

    def close(self, frame):
        self._dismiss(frame)

    def _dismiss(self, frame, by_user=False):
        if frame in self._items:
            self._items.remove(frame)
            frame.destroy()
            self._relayout()
            if by_user and frame.on_close:
                frame.on_close()

    def _relayout(self):
        y = -T.SPACE_4
        for frame in reversed(self._items):
            frame.update_idletasks()
            frame.place(relx=1.0, rely=1.0, x=-T.SPACE_4, y=y, anchor="se")
            frame.lift()
            y -= frame.winfo_reqheight() + T.SPACE_2


# ---------- navigation rail ----------
# Icons are drawn on a 100%-display grid around (cx, cy); k is the display
# scale and lw the scaled line width.

def _icon_home(c, cx, cy, col, k, lw):
    c.create_line(cx - 9 * k, cy - 1 * k, cx, cy - 9 * k, cx + 9 * k, cy - 1 * k, fill=col, width=lw,
                  capstyle="round", joinstyle="round")
    c.create_line(cx - 6 * k, cy - 3 * k, cx - 6 * k, cy + 8 * k, cx + 6 * k, cy + 8 * k, cx + 6 * k, cy - 3 * k,
                  fill=col, width=lw, joinstyle="round")


def _icon_wheel(c, cx, cy, col, k, lw):
    c.create_oval(cx - 9 * k, cy - 9 * k, cx + 9 * k, cy + 9 * k, outline=col, width=lw)
    c.create_oval(cx - 2.5 * k, cy - 2.5 * k, cx + 2.5 * k, cy + 2.5 * k, outline=col, width=lw)
    c.create_line(cx - 9 * k, cy, cx - 2.5 * k, cy, fill=col, width=lw)
    c.create_line(cx + 2.5 * k, cy, cx + 9 * k, cy, fill=col, width=lw)
    c.create_line(cx, cy + 2.5 * k, cx, cy + 9 * k, fill=col, width=lw)


def _icon_pedals(c, cx, cy, col, k, lw):
    draw_round_rect(c, cx - 9 * k, cy - 8 * k, cx - 2 * k, cy + 9 * k, 2 * k, outline=col, width=lw, fill="")
    draw_round_rect(c, cx + 2 * k, cy - 4 * k, cx + 9 * k, cy + 9 * k, 2 * k, outline=col, width=lw, fill="")


def _icon_dash(c, cx, cy, col, k, lw):
    c.create_arc(cx - 10 * k, cy - 8 * k, cx + 10 * k, cy + 12 * k, start=0, extent=180, style="arc", outline=col,
                 width=lw)
    angle = math.radians(40)
    c.create_line(cx, cy + 2 * k, cx + 7 * k * math.cos(angle), cy + 2 * k - 7 * k * math.sin(angle), fill=col,
                  width=lw, capstyle="round")
    c.create_line(cx - 10 * k, cy + 8 * k, cx + 10 * k, cy + 8 * k, fill=col, width=lw)


def _icon_base(c, cx, cy, col, k, lw):
    c.create_oval(cx - 9 * k, cy - 9 * k, cx + 9 * k, cy + 9 * k, outline=col, width=lw)
    c.create_oval(cx - 4 * k, cy - 4 * k, cx + 4 * k, cy + 4 * k, fill=col, outline="")


def _icon_settings(c, cx, cy, col, k, lw):
    for i in range(8):
        a = i * math.pi / 4
        c.create_line(cx + 6 * k * math.cos(a), cy + 6 * k * math.sin(a), cx + 10 * k * math.cos(a),
                      cy + 10 * k * math.sin(a), fill=col, width=T.px(3), capstyle="round")
    c.create_oval(cx - 6.5 * k, cy - 6.5 * k, cx + 6.5 * k, cy + 6.5 * k, outline=col, width=lw)
    c.create_oval(cx - 2.5 * k, cy - 2.5 * k, cx + 2.5 * k, cy + 2.5 * k, outline=col, width=lw)


NAV_ICONS = {"home": _icon_home, "wheel": _icon_wheel, "pedals": _icon_pedals, "dash": _icon_dash,
             "base": _icon_base, "settings": _icon_settings}


class NavRail(tk.Frame):
    """Vertical page navigation down the left edge. add(key, label, icon)
    adds an item; select(key) marks it current. on_select(key) runs on
    click or keyboard activation."""

    ITEM_H = 62  # at 100%; scaled where used

    def __init__(self, master, on_select):
        super().__init__(master, bg=T.SURFACE_RAIL, width=T.NAV_RAIL_W)
        self.pack_propagate(False)
        self.grid_propagate(False)
        self._on_select = on_select
        self._items = {}
        self._current = None
        self._top = tk.Frame(self, bg=T.SURFACE_RAIL)
        self._top.pack(side="top", fill="x", pady=(T.SPACE_2, 0))
        self._bottom = tk.Frame(self, bg=T.SURFACE_RAIL)
        self._bottom.pack(side="bottom", fill="x", pady=(0, T.SPACE_2))

    def add(self, key, label, icon, bottom=False):
        c = tk.Canvas(self._bottom if bottom else self._top, width=T.NAV_RAIL_W, height=T.px(self.ITEM_H),
                      bg=T.SURFACE_RAIL, highlightthickness=0, cursor="hand2", takefocus=1)
        c.pack(side="top")
        item = {"canvas": c, "label": label, "icon": icon, "hover": False, "badge": False}
        self._items[key] = item
        c.bind("<Enter>", lambda _e, k=key: self._set_hover(k, True))
        c.bind("<Leave>", lambda _e, k=key: self._set_hover(k, False))
        c.bind("<Button-1>", lambda _e, k=key: self._on_select(k))
        c.bind("<Return>", lambda _e, k=key: self._on_select(k))
        c.bind("<space>", lambda _e, k=key: self._on_select(k))
        c.bind("<FocusIn>", lambda _e, k=key: self._paint(k))
        c.bind("<FocusOut>", lambda _e, k=key: self._paint(k))
        self._paint(key)

    def set_badge(self, key, on):
        if key in self._items:
            self._items[key]["badge"] = bool(on)
            self._paint(key)

    def _set_hover(self, key, on):
        self._items[key]["hover"] = on
        self._paint(key)

    def select(self, key):
        self._current = key
        for k in self._items:
            self._paint(k)

    def _paint(self, key):
        item = self._items[key]
        c = item["canvas"]
        selected = key == self._current
        focused = c.focus_displayof() is c if c.winfo_exists() else False
        c.delete("all")
        p, k = T.px, T.SCALE
        w, h = T.NAV_RAIL_W, p(self.ITEM_H)
        if selected or item["hover"]:
            draw_round_rect(c, p(6), p(3), w - p(6), h - p(3), T.RADIUS_CONTROL,
                            fill=T.SURFACE_RAISED if selected else "#181c23", outline="")
        if selected:
            c.create_rectangle(0, p(14), p(3), h - p(14), fill=T.ACCENT, outline="")
        if focused:
            draw_round_rect(c, p(5), p(2), w - p(5), h - p(2), T.RADIUS_CONTROL, outline=T.TEXT_SECONDARY, fill="",
                            width=1)
        col = T.TEXT_PRIMARY if selected else T.TEXT_SECONDARY
        NAV_ICONS[item["icon"]](c, w / 2, p(24), T.ACCENT if selected else col, k, p(2))
        c.create_text(w / 2, h - p(13), text=item["label"], fill=col, font=T.FONT_NAV)
        if item["badge"]:
            c.create_oval(w / 2 + p(9), p(11), w / 2 + p(17), p(19), fill=T.STATUS_WARN, outline=T.SURFACE_RAIL,
                          width=p(2))

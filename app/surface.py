"""A table with two axes drawn as a surface under the grid of the table editor (tab 3): drag turns it, the wheel zooms, a
double-click puts it back. The columns run left to right and the rows towards you, as in the grid. Plain Tk, view only."""
import math
import tkinter as tk

AZ, EL = -35.0, 32.0                      # degrees: turned, tilted
WX, WY, WZ = 1.3, 1.0, 0.62               # the box: columns, rows, height


def project(x, y, z, az, el):
    """a point of the box -> (across, down, nearness)"""
    a, e = math.radians(az), math.radians(el)
    x1, y1 = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
    return x1, y1 * math.sin(e) - z * math.cos(e), y1 * math.cos(e) + z * math.sin(e)


def some(n, most):
    """at most `most` of 0..n-1, the first and the last always"""
    if n <= most: return list(range(n))
    step = math.ceil((n - 1) / (most - 1)); out = list(range(0, n - 1, step))
    if n - 1 - out[-1] < step * 0.6 and len(out) > 1: out.pop()
    return out + [n - 1]


class Surface:
    def __init__(self, parent, T, px, color):
        self.T, self.px, self.color = T, px, color             # color: 0..1 -> '#rrggbb', the grid's heat map
        self.d = None; self.az, self.el, self.zoom = AZ, EL, 1.0; self.last = None; self.job = None
        self.cv = tk.Canvas(parent, bg=T.GRID_BG, highlightthickness=1, highlightbackground=T.BORDER, height=px(240), cursor='fleur')
        for ev, fn in (('<Button-1>', self.press), ('<B1-Motion>', self.turn), ('<Double-1>', self.home),
                       ('<MouseWheel>', self.wheel), ('<Configure>', lambda e: self.later())):
            self.cv.bind(ev, fn)

    def show(self, rows, xs, ys, xname, yname, sel=()):
        """rows[r][c]; xs, ys: the axis values as text; sel: the selected cells"""
        nums = [v for row in rows for v in row if v == v]
        self.d = dict(rows=rows, xs=xs, ys=ys, xname=xname, yname=yname, sel=set(sel), lo=min(nums, default=0.0), hi=max(nums, default=1.0))
        self.later()

    def later(self):
        if self.job is None: self.job = self.cv.after_idle(self.draw)

    def press(self, ev): self.last = (ev.x, ev.y)

    def turn(self, ev):
        if not self.last: return
        self.az -= (ev.x - self.last[0]) * 0.5; self.el = max(5.0, min(88.0, self.el + (ev.y - self.last[1]) * 0.4))
        self.last = (ev.x, ev.y); self.later()

    def wheel(self, ev):
        self.zoom = max(0.5, min(4.0, self.zoom * (1.12 if ev.delta > 0 else 1 / 1.12))); self.later()
        return 'break'

    def home(self, _=None):
        self.az, self.el, self.zoom, self.last = AZ, EL, 1.0, None; self.later()

    def draw(self):
        self.job = None
        cv, T, px, d = self.cv, self.T, self.px, self.d
        cv.delete('all')
        if not d: return
        w, h = cv.winfo_width(), cv.winfo_height()
        if w < 40 or h < 40: return
        rows, nr, nc, lo, hi = d['rows'], len(d['rows']), len(d['rows'][0]), d['lo'], d['hi']
        half, e = math.hypot(WX, WY) / 2, math.radians(self.el)
        s = self.zoom * min((w - px(110)) / (2 * half), (h - px(66)) / (2 * half * math.sin(e) + WZ * math.cos(e)))
        X = lambda c: (c / (nc - 1) - 0.5) * WX
        Y = lambda r: (r / (nr - 1) - 0.5) * WY
        n = lambda v: 0.0 if v != v or hi <= lo else (v - lo) / (hi - lo)

        def at(x, y, z):
            a, b, c = project(x, y, z, self.az, self.el)
            return w / 2 + a * s, h / 2 + b * s, c
        floor = -WZ / 2
        cv.create_polygon([k for x, y in ((X(0), Y(0)), (X(nc - 1), Y(0)), (X(nc - 1), Y(nr - 1)), (X(0), Y(nr - 1))) for k in at(x, y, floor)[:2]],
                          fill=T.GRID_ALT, outline=T.BORDER)
        P = [[at(X(c), Y(r), floor + n(rows[r][c]) * WZ) for c in range(nc)] for r in range(nr)]
        quads = []
        for r in range(nr - 1):
            for c in range(nc - 1):
                q = (P[r][c], P[r][c + 1], P[r + 1][c + 1], P[r + 1][c])
                quads.append((sum(p[2] for p in q), q, (n(rows[r][c]) + n(rows[r][c + 1]) + n(rows[r + 1][c]) + n(rows[r + 1][c + 1])) / 4))
        for _, q, v in sorted(quads, key=lambda k: k[0]):                  # the far ones first
            cv.create_polygon([k for p in q for k in p[:2]], fill=self.color(v), outline='#33332F')
        for r, c in d['sel']:
            if r < nr and c < nc:
                x, y, _ = P[r][c]; k = px(3); cv.create_oval(x - k, y - k, x + k, y + k, fill='#FFFFFF', outline='#111111')
        # axis values along the two edges nearest to you, the height scale at the corner on the left
        font, name = ('Consolas', 8), ('Segoe UI Semibold', 9)
        ye = max((WY / 2, -WY / 2), key=lambda y: at(0, y, floor)[2]); xe = max((WX / 2, -WX / 2), key=lambda x: at(x, 0, floor)[2])
        sy, sx = (1 if ye > 0 else -1), (1 if xe > 0 else -1)
        for c in some(nc, 8): cv.create_text(at(X(c), ye + sy * 0.09, floor)[:2], text=d['xs'][c], fill=T.TEXT2, font=font)
        for r in some(nr, 8): cv.create_text(at(xe + sx * 0.10, Y(r), floor)[:2], text=d['ys'][r], fill=T.TEXT2, font=font)
        cv.create_text(at(0, ye + sy * 0.30, floor)[:2], text=d['xname'], fill=T.TEXT, font=name)
        cv.create_text(at(xe + sx * 0.38, 0, floor)[:2], text=d['yname'], fill=T.TEXT, font=name)
        cx, cy = min(((x, y) for x in (-WX / 2, WX / 2) for y in (-WY / 2, WY / 2)), key=lambda k: at(*k, floor)[0])
        cv.create_line(*at(cx, cy, floor)[:2], *at(cx, cy, -floor)[:2], fill=T.MUTED)
        for z, v in ((floor, lo), (0.0, (lo + hi) / 2), (-floor, hi)):
            x, y, _ = at(cx, cy, z); cv.create_text(x - px(5), y - (px(7) if z == floor else 0), text=f'{v:.4g}', anchor='e', fill=T.TEXT2, font=font)
        cv.create_text(px(8), px(8), anchor='nw', text='Drag: turn    Wheel: zoom    Double-click: reset', fill=T.MUTED, font=('Segoe UI', 8))

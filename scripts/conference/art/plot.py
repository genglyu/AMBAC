"""Vector panels with measured text and embedded 3D plates, in a 1440-unit spread."""

import csv
import json
import math
import sys
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path

import numpy as np

from scripts.conference.media import FILM, OUT, WORK, read

# The host's matching Python builds can use the native Cairo and Pango bindings.
try:
    import cairo
    import gi
except ModuleNotFoundError:
    sys.path.append("/usr/lib/python3/dist-packages")
    import cairo
    import gi

gi.require_version("Pango", "1.0")
gi.require_version("PangoCairo", "1.0")
local = WORK / "deps/usr/lib/python3/dist-packages/gi"
if local.is_dir():
    gi.__path__.append(str(local))
gi.require_foreign("cairo")
from gi.repository import Pango, PangoCairo  # noqa: E402

W, COL = 1440, 686
PT = 510.295 / 1.00375 / W
FIG = WORK / "figures"
FOLDER = OUT / "data"
RIGS = ("rx78", "zaku", "ball", "zeong", "oggo")
NAMES = dict(zip(RIGS, ("高达", "扎古", "铁球", "吉翁号", "食人魔机动舱"), strict=True))
IDS = dict(zip(RIGS, ("RX-78-2", "MS-06", "RB-79", "MSN-02", "MP-02A"), strict=True))
INK = "#152a38"
TEXT = "#314857"
MUTED = "#526776"
HAZE = "#e8eff2"
GRID = "#cdd8dd"
MIST = "#f4f7f8"
TEAL = "#00766e"
PETROL = "#134950"
BLUE = "#235d9e"
LIME = "#268073"
RED = "#b23b32"
RUST = "#ba501b"
GOLD = "#a7650a"
VIOLET = "#76509f"
PALE = "#deefec"
PALEGOLD = "#faecda"
WHITE = "#ffffff"
MONO = "Noto Sans Mono"
SANS = "Noto Sans CJK SC"
PALETTE = [TEAL, BLUE, RUST, VIOLET, GOLD]


@lru_cache(maxsize=32)
def data(name):
    return read(FOLDER / (name + ".json"))


@lru_cache(maxsize=20)
def fleet(key):
    return read(OUT / "replay" / f"{key}.json")


@lru_cache(maxsize=20)
def archive(key):
    return read(FILM / "replay" / f"{key}.json")


def table(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


def between(first, second, alpha):
    a, b = np.array(color(first)), np.array(color(second))
    c = a + min(1, max(0, alpha)) * (b - a)
    return "#" + "".join(f"{round(k * 255):02x}" for k in c)


@lru_cache(maxsize=256)
def color(hexcode):
    return tuple(int(hexcode[i : i + 2], 16) / 255 for i in (1, 3, 5))


@lru_cache(maxsize=48)
def image(path):
    return cairo.ImageSurface.create_from_png(str(path))


@lru_cache(maxsize=8)
def plates(group):
    return read(WORK / f"plates/{group}/plates.json")


class Figure:
    def __init__(self, name, h, w=W):
        self.name = name
        self.w = w
        self.h = h
        self.s = cairo.RecordingSurface(cairo.CONTENT_COLOR_ALPHA, (0, 0, w, h))
        self.c = c = cairo.Context(self.s)
        c.set_line_cap(cairo.LINE_CAP_ROUND)
        c.set_line_join(cairo.LINE_JOIN_ROUND)
        options = cairo.FontOptions()
        options.set_hint_metrics(cairo.HINT_METRICS_OFF)
        options.set_hint_style(cairo.HINT_STYLE_NONE)
        c.set_font_options(options)
        self.paint(WHITE)
        self.labels = []
        self.boxes = {}
        self.images = []
        self.ink = []
        self.layout = PangoCairo.create_layout(c)
        self.layout.set_single_paragraph_mode(True)
        self.layout.get_context().set_round_glyph_positions(False)

    def source(self, col, alpha=1):
        self.c.set_source_rgba(*color(col), alpha)

    def paint(self, col, alpha=1):
        self.source(col, alpha)
        self.c.paint()

    @contextmanager
    def clip(self, x, y, w, h):
        c = self.c
        c.save()
        c.rectangle(x, y, w, h)
        c.clip()
        yield
        c.restore()

    def stroke(self, col, lw, dash, opacity):
        c = self.c
        self.source(col, opacity)
        c.set_line_width(lw)
        c.set_dash(dash)
        c.stroke()

    def shape(self, fill, edge, lw, opacity, dash=()):
        if fill:
            self.source(fill, opacity)
            self.c.fill_preserve()
        if edge:
            self.stroke(edge, lw, dash, opacity)
        else:
            self.c.new_path()

    def rect(self, x, y, w, h, fill=None, edge=None, lw=1.5, opacity=1, dash=()):
        self.c.rectangle(x, y, w, h)
        self.shape(fill, edge, lw, opacity, dash)

    def circle(self, x, y, r, fill=None, edge=None, lw=1.5, opacity=1, dash=()):
        self.c.new_path()
        self.c.arc(x, y, r, 0, math.tau)
        self.shape(fill, edge, lw, opacity, dash)

    def path(self, points, col=INK, lw=2, dash=(), opacity=1, fill=None, close=False):
        points = list(points)
        c = self.c
        c.move_to(*points[0])
        for p in points[1:]:
            c.line_to(*p)
        if close:
            c.close_path()
        self.shape(fill, col, lw, opacity, dash)

    def line(self, x0, y0, x1, y1, col=INK, lw=2, dash=(), opacity=1):
        self.path([(x0, y0), (x1, y1)], col, lw, dash, opacity)

    def tip(self, x0, y0, x1, y1, col=INK, size=10):
        d = np.array([x1 - x0, y1 - y0], dtype=float)
        d *= size / max(np.linalg.norm(d), 1e-10)
        n = np.array([-d[1], d[0]]) * 0.46
        p = np.array([x1, y1])
        self.path([p, p - d + n, p - d - n], None, fill=col, close=True)

    def arrow(self, x0, y0, x1, y1, col=INK, lw=2.5, size=11, dash=()):
        self.line(x0, y0, x1, y1, col, lw, dash)
        self.tip(x0, y0, x1, y1, col, size)

    def marker(self, x, y, col=TEAL, r=6, kind=0, fill=None):
        bg = fill or col
        if kind == 0:
            self.circle(x, y, r, bg, col, 2)
        elif kind == 1:
            self.rect(x - r, y - r, r * 2, r * 2, bg, col, 2)
        elif kind == 2:
            self.path(
                [(x, y - r * 1.3), (x + r * 1.2, y + r), (x - r * 1.2, y + r)],
                col,
                2,
                fill=bg,
                close=True,
            )
        elif kind == 3:
            self.line(x - r, y - r, x + r, y + r, col, 3)
            self.line(x - r, y + r, x + r, y - r, col, 3)
        else:
            self.path([(x - r, y), (x, y - r), (x + r, y), (x, y + r)], col, 2, fill=bg, close=True)

    def label(
        self,
        x,
        y,
        value,
        size=21,
        col=INK,
        *,
        bold=False,
        align="left",
        face=SANS,
        limit=None,
        angle=0,
        group="main",
        minsize=17.0,
        halo=None,
    ):
        value = str(value)
        lay = self.layout
        font = Pango.FontDescription()
        font.set_family(face)
        font.set_weight(Pango.Weight.BOLD if bold else Pango.Weight.NORMAL)
        lay.set_text(value, -1)
        while True:
            font.set_absolute_size(size * Pango.SCALE)
            lay.set_font_description(font)
            if lay.get_unknown_glyphs_count():
                raise ValueError(f"Missing glyph in {value!r} ({face})")
            ink, logical = lay.get_extents()
            width = logical.width / Pango.SCALE
            if not limit or width <= limit + 0.1:
                break
            size = size * limit / width - 0.01
            if size < minsize:
                raise ValueError(f"{self.name}: {value!r} needs {size:.1f}")
        dx = -width * {"left": 0, "right": 1, "center": 0.5}[align]
        dy = -(logical.y + logical.height * 0.5) / Pango.SCALE
        bounds = np.array([ink.x, ink.y, ink.width, ink.height], float) / Pango.SCALE
        x0, y0, ww, hh = bounds + (dx, dy, 0, 0)
        c = self.c
        c.save()
        c.translate(x, y)
        if angle:
            c.rotate(math.radians(angle))
        xy = np.array([c.user_to_device(u, v) for u in [x0, x0 + ww] for v in [y0, y0 + hh]])
        left, top = np.min(xy, axis=0)
        right, bottom = np.max(xy, axis=0)
        box = (float(left), float(top), float(right), float(bottom))
        if left < -1 or top < -1 or right > self.w + 1 or bottom > self.h + 1:
            raise ValueError(f"{self.name}: {value!r} clipped at {box}")
        if group:
            for other, (a, b, d, e) in self.boxes.setdefault(group, []):
                ox, oy = min(d, right) - max(a, left), min(e, bottom) - max(b, top)
                if ox > 0.7 and oy > 0.7:
                    raise ValueError(
                        f"{self.name}: overlapping labels {other!r} and {value!r} ({ox:.2f}, {oy:.2f})"
                    )
            self.boxes[group].append((value, box))
        c.move_to(dx, dy)
        if halo:
            self.source(halo)
            PangoCairo.layout_path(c, lay)
            c.set_line_width(4)
            c.stroke()
            c.move_to(dx, dy)
        self.source(col)
        PangoCairo.show_layout(c, lay)
        c.restore()
        c.new_path()
        self.labels.append(dict(label=value, box=box, size=size))
        return width

    def title(self, x, y, tag, line, w=640):
        self.label(x, y, tag, 23, TEAL, bold=True)
        self.label(x + 43, y, line, 23, INK, bold=True, limit=w - 43)

    def key(self, x, y, text, col, kind=0, dash=None, size=20, fill=None, limit=None):
        if dash is not None:
            self.line(x, y, x + 28, y, col, 3, dash)
            offset = 38
        else:
            self.marker(x + 8, y, col, 5.6, kind, fill)
            offset = 23
        return offset + self.label(x + offset, y, text, size, TEXT, limit=limit)

    def plate(self, name, x, y, w, h, *, group="fleet", opacity=1):
        p = WORK / f"plates/{group}/{name}.png"
        img = image(p)
        scale = min(w / img.get_width(), h / img.get_height())
        a = x + (w - img.get_width() * scale) / 2
        b = y + (h - img.get_height() * scale) / 2
        c = self.c
        c.save()
        c.translate(a, b)
        c.scale(scale, scale)
        c.set_source_surface(img)
        c.get_source().set_filter(cairo.FILTER_BEST)
        c.paint_with_alpha(opacity)
        c.restore()
        meta = plates(group)[name]
        self.images.append(name)

        def at(point):
            return np.array([a + point[0] * scale, b + point[1] * scale])

        return meta, at

    def save(self):
        FIG.mkdir(parents=True, exist_ok=True)
        pdf = cairo.PDFSurface(str(FIG / (self.name + ".pdf")), self.w * PT, self.h * PT)
        pdf.restrict_to_version(cairo.PDF_VERSION_1_5)
        pdf.set_metadata(cairo.PDF_METADATA_TITLE, self.name)
        out = cairo.Context(pdf)
        out.scale(PT, PT)
        out.set_source_surface(self.s)
        out.paint()
        pdf.finish()
        png = cairo.ImageSurface(cairo.FORMAT_ARGB32, self.w, self.h)
        out = cairo.Context(png)
        out.set_source_surface(self.s)
        out.paint()
        png.write_to_png(str(FIG / (self.name + ".png")))
        report = dict(name=self.name, w=self.w, h=self.h, plates=self.images, labels=self.labels)
        (FIG / (self.name + ".json")).write_text(json.dumps(report, ensure_ascii=False) + "\n")
        print(self.name, self.w, self.h, len(self.labels), len(self.images), flush=True)


class Axes:
    """Linear or logarithmic data coordinates in a fixed print-space rectangle."""

    def __init__(self, fig, x, y, width, height, xlim, ylim, *, logx=False, logy=False):
        self.fig = fig
        self.x, self.y, self.w, self.h = x, y, width, height
        self.l, self.r = x, x + width
        self.t, self.b = y, y + height
        self.xlim, self.ylim = xlim, ylim
        self.logx, self.logy = logx, logy

    @staticmethod
    def frac(v, limits, log):
        a, b = limits
        if log:
            return np.log(np.asarray(v) / a) / math.log(b / a)
        return (np.asarray(v) - a) / (b - a)

    def X(self, v):
        return self.x + self.w * self.frac(v, self.xlim, self.logx)

    def Y(self, v):
        return self.y + self.h * (1 - self.frac(v, self.ylim, self.logy))

    def point(self, x, y):
        return self.X(x), self.Y(y)

    def area(self, x0, x1, col=HAZE):
        self.fig.rect(self.X(x0), self.y, self.X(x1) - self.X(x0), self.h, col)

    def grid(
        self,
        xticks,
        yticks,
        *,
        fmtx=str,
        fmty=str,
        xtitle=None,
        ytitle=None,
        size=19,
        xlabels=True,
        ylabels=True,
        vertical=True,
        horizontal=True,
        base=True,
    ):
        p = self.fig
        for x in xticks:
            value = self.X(x)
            if vertical:
                p.line(value, self.t, value, self.b, GRID, 1.25)
            if xlabels:
                p.label(value, self.b + 19, fmtx(x), size, MUTED, align="center")
        for y in yticks:
            value = self.Y(y)
            if horizontal:
                p.line(self.l, value, self.r, value, GRID, 1.25)
            if ylabels:
                p.label(self.l - 10, value, fmty(y), size, MUTED, align="right")
        if base:
            p.line(self.l, self.b, self.r, self.b, MUTED, 1.6)
            p.line(self.l, self.t, self.l, self.b, MUTED, 1.6)
        if xtitle:
            p.label((self.l + self.r) / 2, self.b + 48, xtitle, 20, TEXT, align="center")
        if ytitle:
            p.label(self.l - 63, (self.t + self.b) / 2, ytitle, 20, TEXT, align="center", angle=-90)
        return self

    def plot(self, x, y, col=TEAL, lw=3.5, dash=(), opacity=1):
        xs, ys = self.X(x), self.Y(y)
        if not np.isfinite(xs).all() or not np.isfinite(ys).all():
            raise ValueError("Nonfinite data")
        with self.fig.clip(self.l - 0.5, self.t - 0.5, self.w + 1, self.h + 1):
            self.fig.path(zip(xs, ys, strict=True), col, lw, dash, opacity)

    def hline(self, v, col=MUTED, lw=1.7, dash=(6, 5)):
        self.fig.line(self.l, self.Y(v), self.r, self.Y(v), col, lw, dash)

    def vline(self, v, col=MUTED, lw=1.7, dash=(6, 5)):
        self.fig.line(self.X(v), self.t, self.X(v), self.b, col, lw, dash)

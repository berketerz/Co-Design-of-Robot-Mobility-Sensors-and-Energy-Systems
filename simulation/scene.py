"""Realistic top view of the facility and the robot's own sensor map.

Both need Pillow. Without it AVAILABLE is False and the window keeps the
schematic map, so the simulation itself still has no outside dependency.

The backdrop holds everything that does not move (floor, racks, shadows,
floor markings, stations) and is rendered once per scenario and scale. The
sensor map is an occupancy grid built only from the simulated rays: grey is
unknown, white is free space a ray has crossed and black is where a ray
stopped short of its reach.
"""

import random
from functools import lru_cache
from math import hypot

try:
    from PIL import Image, ImageDraw, ImageFilter, ImageFont, ImageTk
except ImportError:  # Pillow is optional.
    Image = None

AVAILABLE = Image is not None

SUPERSAMPLE = 2
FLOOR = (134, 137, 137)
RACK_BASE = (46, 51, 58)
RACK_POST = (62, 70, 80)
RACK_EDGE = (196, 104, 40)
PALLET = (88, 74, 58)
BOXES = ((132, 108, 80), (124, 101, 75), (139, 114, 85), (118, 96, 72), (128, 104, 78))
TAPE = (176, 160, 128)
SAFETY = (236, 190, 40)
PICKUP = (236, 190, 40)
DELIVERY = (70, 200, 120)
SHADOW = (24, 26, 28)
UNKNOWN, FREE, OCCUPIED = (122, 127, 132), (243, 245, 246), (14, 15, 17)
GRID_CELL_M = 0.04


def font(size, bold=True):
    for name in (("segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf") if bold
                 else ("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf")):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def _concrete(width, height, seed):
    """Mottled concrete: coarse and fine noise blended into a flat grey."""
    coarse = Image.effect_noise((max(1, width // 6), max(1, height // 6)), 22).resize((width, height), Image.BICUBIC)
    fine = Image.effect_noise((width, height), 12)
    base = Image.new("RGB", (width, height), FLOOR)
    base = Image.blend(base, Image.merge("RGB", (coarse,) * 3), 0.16)
    base = Image.blend(base, Image.merge("RGB", (fine,) * 3), 0.05)
    # A few faint tyre scuffs keep the floor from looking like a flat fill.
    draw = ImageDraw.Draw(base, "RGBA")
    rng = random.Random(seed)
    for _ in range(width * height // 60000):
        x, y = rng.uniform(0, width), rng.uniform(0, height)
        length, slope = rng.uniform(40, 160), rng.uniform(-0.3, 0.3)
        draw.line([(x, y), (x + length, y + slope * length)], fill=(70, 72, 74, 18), width=rng.randint(3, 8))
    return base


@lru_cache(maxsize=8)
def _backdrop(width_m, height_m, obstacles, centre, pickup, delivery, scale):
    ss = SUPERSAMPLE
    width, height = max(1, round(width_m * scale)), max(1, round(height_m * scale))
    big = (width * ss, height * ss)
    unit = scale * ss

    def px(x, y):
        return x * unit, (height_m - y) * unit

    def box(x1, y1, x2, y2):
        (left, top), (right, bottom) = px(x1, y2), px(x2, y1)
        return [left, top, right, bottom]

    image = _concrete(*big, seed=len(obstacles))
    draw = ImageDraw.Draw(image, "RGBA")
    for metre in range(0, int(width_m) + 1, 2):
        draw.line([px(metre, 0), px(metre, height_m)], fill=(104, 106, 106, 80), width=ss)
    for metre in range(0, int(height_m) + 1, 2):
        draw.line([px(0, metre), px(width_m, metre)], fill=(104, 106, 106, 80), width=ss)

    # Yellow safety lines on the floor along every rack face that borders a corridor.
    # Drawn before the racks, so a line that runs under a neighbouring rack disappears.
    line_width = max(ss, round(0.045 * unit))
    gap = 0.07
    for x1, y1, x2, y2 in obstacles:
        edges = (((x1 - gap, y1 - gap), (x2 + gap, y1 - gap), y1 > 0),
                 ((x1 - gap, y2 + gap), (x2 + gap, y2 + gap), y2 < height_m),
                 ((x1 - gap, y1 - gap), (x1 - gap, y2 + gap), x1 > 0),
                 ((x2 + gap, y1 - gap), (x2 + gap, y2 + gap), x2 < width_m))
        for start, end, inside in edges:
            if inside:
                draw.line([px(*start), px(*end)], fill=SAFETY + (235,), width=line_width)

    # Racks cast a soft shadow down and to the right; blur it at low resolution for speed.
    shadow = Image.new("L", (width, height), 0)
    shade = ImageDraw.Draw(shadow)
    offset = 0.10 * scale
    for x1, y1, x2, y2 in obstacles:
        left, top, right, bottom = (value / ss for value in box(x1, y1, x2, y2))
        shade.rectangle([left + offset, top + offset, right + offset, bottom + offset], fill=150)
    shadow = shadow.filter(ImageFilter.GaussianBlur(max(1.0, 0.08 * scale))).resize(big, Image.BILINEAR)
    image.paste(SHADOW, (0, 0), shadow)
    draw = ImageDraw.Draw(image, "RGBA")

    rng = random.Random(7)
    for x1, y1, x2, y2 in obstacles:
        draw.rectangle(box(x1, y1, x2, y2), fill=RACK_BASE)
        bays_x = max(1, round((x2 - x1) / 1.6))
        bays_y = max(1, round((y2 - y1) / 1.6))
        bay_w, bay_h = (x2 - x1) / bays_x, (y2 - y1) / bays_y
        inset = min(0.06, bay_w / 6, bay_h / 6)
        for i in range(bays_x):
            for j in range(bays_y):
                left, bottom = x1 + i * bay_w + inset, y1 + j * bay_h + inset
                right, top = left + bay_w - 2 * inset, bottom + bay_h - 2 * inset
                if right - left < 0.15 or top - bottom < 0.15:
                    continue
                draw.rectangle(box(left, bottom, right, top), fill=PALLET)
                cell_w, cell_h = (right - left) / 2, (top - bottom) / 2
                gap = min(0.03, cell_w / 6, cell_h / 6)
                for c in range(2):
                    for k in range(2):
                        if rng.random() < 0.12:
                            continue
                        color = rng.choice(BOXES)
                        bx1, by1 = left + c * cell_w + gap, bottom + k * cell_h + gap
                        bx2, by2 = bx1 + cell_w - 2 * gap, by1 + cell_h - 2 * gap
                        draw.rectangle(box(bx1, by1, bx2, by2), fill=color,
                                       outline=tuple(int(v * 0.75) for v in color), width=ss)
                        middle = (bx1 + bx2) / 2
                        draw.line([px(middle, by1), px(middle, by2)], fill=TAPE + (190,),
                                  width=max(1, round(0.025 * unit)))
        beam = max(2 * ss, round(0.06 * unit))
        for i in range(bays_x + 1):
            x = x1 + i * bay_w
            draw.line([px(x, y1), px(x, y2)], fill=RACK_POST, width=beam)
        draw.rectangle(box(x1, y1, x2, y2), outline=RACK_EDGE, width=max(ss, beam // 2))

    if centre is not None:
        for (ax, ay), (bx, by) in zip(centre, centre[1:]):
            length = hypot(bx - ax, by - ay)
            start = 0.0
            while start < length:
                end = min(length, start + 0.35)
                draw.line([px(ax + (bx - ax) * start / length, ay + (by - ay) * start / length),
                           px(ax + (bx - ax) * end / length, ay + (by - ay) * end / length)],
                          fill=(246, 246, 240, 150), width=max(ss, line_width // 2))
                start += 0.7

    label_font = font(max(9, round(0.17 * scale)) * ss)
    for (x, y), color, label in ((pickup, PICKUP, "YÜK"), (delivery, DELIVERY, "TESLİM")):
        size = 0.30
        draw.rectangle(box(x - size, y - size, x + size, y + size), fill=color + (60,), outline=color + (235,),
                       width=max(ss, line_width // 2))
        draw.text(px(x, y), label, fill=(255, 255, 255), font=label_font, anchor="mm",
                  stroke_width=max(1, round(0.025 * unit)), stroke_fill=(28, 30, 32))
    return image.resize((width, height), Image.LANCZOS)


def backdrop(scenario, scale):
    """The scenario's static floor and racks as a Pillow image, scale pixels per metre."""
    return _backdrop(*_key(scenario), round(scale, 1))


def _centre_line(scenario):
    """The route as a painted centre line, run out to the map edges at both ends."""
    if scenario.corridor_width is None:
        return None
    points = [(scenario.start.x, scenario.start.y), *scenario.route]

    def extend(point, toward, margin):
        (x, y), (tx, ty) = point, toward
        length = hypot(x - tx, y - ty) or 1
        ux, uy = (x - tx) / length, (y - ty) / length
        reach = min((x - margin) / -ux if ux < 0 else (scenario.width - margin - x) / ux if ux > 0 else float("inf"),
                    (y - margin) / -uy if uy < 0 else (scenario.height - margin - y) / uy if uy > 0 else float("inf"))
        return x + ux * reach, y + uy * reach

    return (extend(points[0], points[1], 0.3), *points[1:-1], extend(points[-1], points[-2], 0.2))


def _key(scenario):
    return (scenario.width, scenario.height, tuple(scenario.obstacles), _centre_line(scenario),
            tuple(scenario.pickup), tuple(scenario.delivery))


class PhotoCache:
    """Keeps Tk copies of backdrops: converting a full-size image every frame is too slow."""

    def __init__(self, size=6):
        self.size = size
        self.items = {}

    def backdrop(self, scenario, scale):
        key = (*_key(scenario), round(scale, 1))
        photo = self.items.pop(key, None)
        if photo is None:
            photo = ImageTk.PhotoImage(backdrop(scenario, scale))
        self.items[key] = photo
        while len(self.items) > self.size:
            self.items.pop(next(iter(self.items)))
        return photo


class SensorMap:
    """Occupancy grid that a robot builds from its own rays during one run."""

    def __init__(self, scenario):
        self.width_m, self.height_m = scenario.width, scenario.height
        size = (max(1, round(scenario.width / GRID_CELL_M)), max(1, round(scenario.height / GRID_CELL_M)))
        self.free = Image.new("L", size, 0)
        self.occupied = Image.new("L", size, 0)
        self._free = ImageDraw.Draw(self.free)
        self._occupied = ImageDraw.Draw(self.occupied)

    def cell(self, x, y):
        return x / GRID_CELL_M, (self.height_m - y) / GRID_CELL_M

    def observe(self, scans):
        for reading in scans:
            self._free.polygon([self.cell(*reading.origin), *(self.cell(*point) for point in reading.endpoints)],
                               fill=255)
            ox, oy = reading.origin
            for x, y in reading.endpoints:
                if hypot(x - ox, y - oy) < reading.sensor.reach - 1e-3:
                    cx, cy = self.cell(x, y)
                    self._occupied.rectangle([cx - 1, cy - 1, cx + 1, cy + 1], fill=255)

    @property
    def explored(self):
        return self.free.getbbox() is not None

    def image(self, width, height):
        grid = Image.new("RGB", self.free.size, UNKNOWN)
        grid.paste(FREE, (0, 0), self.free)
        grid.paste(OCCUPIED, (0, 0), self.occupied)
        return grid.resize((max(1, round(width)), max(1, round(height))), Image.NEAREST)

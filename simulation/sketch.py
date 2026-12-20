"""Top-view robot sketches and map decoration for the Tk canvas.

Dimensions follow src/robot.py where the model defines them (wheel track,
wheelbase, Mecanum wheel spacing). The collision footprint is still the
0.28 m circle in src/simulator.py; the sketch only shows the drive layout.
"""

from math import cos, radians, sin

from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive

# Each part: (centre forward, centre left, length, width) in metres, body frame.
DIFFERENTIAL_WHEELS = ((0.0, 0.21, 0.18, 0.06), (0.0, -0.21, 0.18, 0.06))
ACKERMANN_BODY = (0.01, 0.0, 0.42, 0.30)
ACKERMANN_REAR = ((-0.12, 0.17, 0.12, 0.05), (-0.12, -0.17, 0.12, 0.05))
ACKERMANN_FRONT = ((0.12, 0.17, 0.12, 0.05), (0.12, -0.17, 0.12, 0.05))
MECANUM_BODY = (0.0, 0.0, 0.38, 0.26)
MECANUM_WHEELS = tuple((u, v, 0.13, 0.06) for u in (0.15, -0.15) for v in (0.17, -0.17))


def blend(color, background, amount):
    channels = (int(color[i:i + 2], 16) for i in (1, 3, 5))
    base = (int(background[i:i + 2], 16) for i in (1, 3, 5))
    return "#" + "".join(f"{round(c * amount + b * (1 - amount)):02x}" for c, b in zip(channels, base))


class RobotSketch:
    def __init__(self, canvas, to_canvas, pose):
        self.canvas = canvas
        self.to_canvas = to_canvas
        self.x, self.y, self.heading = pose.x, pose.y, pose.heading

    def world(self, u, v):
        c, s = cos(self.heading), sin(self.heading)
        return self.to_canvas(self.x + u * c - v * s, self.y + u * s + v * c)

    def part(self, u, v, length, width, angle=0.0):
        a_cos, a_sin = cos(angle), sin(angle)
        points = []
        for du, dv in ((length / 2, width / 2), (length / 2, -width / 2),
                       (-length / 2, -width / 2), (-length / 2, width / 2)):
            points.extend(self.world(u + du * a_cos - dv * a_sin, v + du * a_sin + dv * a_cos))
        return points

    def draw(self, drive, color, edge, background, steering=0.0, arrow="#eef5f8", dome=None):
        canvas = self.canvas
        body = blend(color, background, 0.35)
        if isinstance(drive, DifferentialDrive):
            outline = [coordinate for step in range(0, 360, 12)
                       for coordinate in self.world(0.22 * cos(radians(step)), 0.22 * sin(radians(step)))]
            canvas.create_polygon(*outline, fill=body, outline=edge, width=2, smooth=True)
            for wheel in DIFFERENTIAL_WHEELS:
                canvas.create_polygon(*self.part(*wheel), fill=color, outline="")
        elif isinstance(drive, AckermannDrive):
            canvas.create_polygon(*self.part(*ACKERMANN_BODY), fill=body, outline=edge, width=2)
            for wheel in ACKERMANN_REAR:
                canvas.create_polygon(*self.part(*wheel), fill=color, outline="")
            for wheel in ACKERMANN_FRONT:
                canvas.create_polygon(*self.part(*wheel, angle=steering), fill=color, outline="")
        elif isinstance(drive, MecanumDrive):
            canvas.create_polygon(*self.part(*MECANUM_BODY), fill=body, outline=edge, width=2)
            for u, v, length, width in MECANUM_WHEELS:
                canvas.create_polygon(*self.part(u, v, length, width), fill=color, outline="")
                # Rollers at 45°: the X pattern lets the body slide sideways.
                slope = 1 if (u > 0) == (v > 0) else -1
                for offset in (-0.04, 0.0, 0.04):
                    canvas.create_line(*self.world(u + offset - 0.02, v - slope * 0.02),
                                       *self.world(u + offset + 0.02, v + slope * 0.02),
                                       fill=background, width=2)
        if dome is not None:
            # LiDAR dome on top of the shell, used by the realistic view.
            x, y = self.world(-0.04, 0.0)
            radius = abs(self.world(0.05, 0.0)[0] - self.world(0.0, 0.0)[0]) or 1
            radius = max(radius, abs(self.world(0.05, 0.0)[1] - self.world(0.0, 0.0)[1]))
            canvas.create_oval(x - radius, y - radius, x + radius, y + radius, fill="#2b3036", outline=dome, width=2)
        tip = self.world(0.20, 0.0)
        canvas.create_line(*self.world(-0.06 if dome is None else 0.02, 0.0), *tip, fill=arrow, width=3, arrow="last")


def hatch(canvas, left, top, right, bottom, spacing, color):
    """Diagonal lines clipped to a rectangle given in canvas pixels."""
    total = left + top + spacing
    while total < right + bottom:
        start = max(left, total - bottom)
        end = min(right, total - top)
        if start < end:
            canvas.create_line(start, total - start, end, total - end, fill=color)
        total += spacing


def battery(canvas, right, top, fraction, remaining_text, fonts, palette):
    """Battery icon in the map's top-right corner, sized from the current font scale."""
    line = fonts["label"].metrics("linespace")
    width, height, nub = 5 * line, 2 * line, line * 0.35
    percent = f"%{fraction * 100:.0f}"
    percent_width = fonts["page_head"].measure("%100")
    row_width = percent_width + line * 0.5 + width + nub
    box_width = max(row_width, fonts["info"].measure(remaining_text))
    box_height = height + fonts["info"].metrics("linespace") + 6
    left = right - nub - width
    color = palette["robot"] if fraction > 0.5 else palette["load"] if fraction > 0.2 else palette["obstacle"]
    canvas.create_rectangle(right - box_width - 8, top - 8, right + 8, top + box_height + 8,
                            fill=palette["background"], outline="", tags=("battery",))
    canvas.create_rectangle(left, top, left + width, top + height, outline=palette["text"], width=2,
                            tags=("battery",))
    canvas.create_rectangle(left + width, top + height * 0.3, right, top + height * 0.7,
                            fill=palette["text"], outline="", tags=("battery",))
    inner = max(0.0, min(1.0, fraction)) * (width - 6)
    if inner > 0:
        canvas.create_rectangle(left + 3, top + 3, left + 3 + inner, top + height - 3, fill=color, outline="",
                                tags=("battery",))
    canvas.create_text(left - line * 0.5, top + height / 2, text=percent, fill=color,
                       font=fonts["page_head"], anchor="e", tags=("battery",))
    canvas.create_text(right, top + height + 6, text=remaining_text, fill=palette["muted"],
                       font=fonts["info"], anchor="ne", tags=("battery",))

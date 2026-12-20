"""Opening, matrix and closing screens of the class presentation.

Figures on the summary screen come from results/corner_comparison.csv,
results/sensor_comparison.csv and results/batch_comparison.csv. The matrix
screen reads results/batch_comparison.csv when it is drawn.
"""

import csv
from math import cos, radians, sin
from pathlib import Path

MEMBERS = "Yiğit Sağım · Yağızhan Burak Yakar · Mehmet Berke Terzi · Oğuzhan Malkoç"

PAGES = {
    "intro": (
        "Mobil robotta hareket, sensör ve enerji ortak tasarımı",
        "Grup 4 · Konu 25 · Robot Tasarımı ve Uygulamaları 2026–2027",
        MEMBERS,
    ),
    "pareto": (
        "Pareto analizi · 120 mWh bütçe",
        "",  # Filled in from the CSV when the page is drawn.
        "Her panel sabit koridor genişliği ve yükte süre ile enerjiyi karşılaştırır",
    ),
    "matrix": (
        "Sonuç haritası · 120 mWh bütçe",
        "",
        "Satır: sürüş ve sensör düzeni · Sütun: koridor genişliği ve yük",
    ),
    "summary": (
        "Ne bulduk?",
        "Cevap, görev koşuluna bağlı",
        "540 koşu · 3 sürüş · 5 koridor genişliği · 3 yük · 4 sensör düzeni · 3 batarya bütçesi",
    ),
}

QUESTION = ("Aynı yükü taşıyan üç robottan hangisini seçeriz\n"
            "ve aralarında bir \"en iyi robot\" seçebilir miyiz?")

DRIVES = (
    ("Diferansiyel", "İki tekerlek · yerinde döner"),
    ("Ackermann", "Direksiyon ±15° · en az 0,90 m dönüş yarıçapı"),
    ("Mecanum", "Dört X tekerlek · gövdeyi döndürmeden yana gider"),
)

FINDINGS = (
    ("Dar köşe", "0,75 m",
     "Mecanum 16,15 s, diferansiyel 17,05 s. Ackermann ancak arka sensörle, geri manevrayla 23,90 s."),
    ("Sensör", "2,15 s",
     "Yan sensör engeli o kadar erken görüyor; karşılığı 4 W fazla güç."),
    ("Çok tur", "8 / 6",
     "1 Wh ile arka sensörlü Ackermann 8, diferansiyel ve Mecanum 6 teslimat yapıyor."),
    ("Pareto", "174",
     "tasarım süre, enerji, maliyet ve kör açıda sınırda. 540 koşunun 272'si teslimatla bitti."),
)

# Short "how to read it" notes under the analysis pages, so nobody forgets the point while presenting.
NOTES = {
    "pareto": ("Nasıl okunur? Her nokta teslim eden bir koşu; renk sürüşü, şekil sensör düzenini gösterir. "
               "Sola gittikçe daha hızlı, aşağı indikçe daha az enerji. Dolu işaretler Pareto sınırındadır: "
               "aynı koridor ve yükte onu hem süre hem enerjide geçen başka tasarım yoktur. Sınırda birden çok "
               "tasarım varsa tek bir en iyi robot yoktur; hız ile enerji arasında seçim yapmak gerekir."),
    "matrix": ("Nasıl okunur? Her hücre 120 mWh bataryayla yapılan bir koşu. Satırda sürüş ve sensör düzeni, "
               "sütunda koridor genişliği ve yük var. Sayı teslim süresidir; ✗ köşeye sığmadı, ⚡ batarya bitti. "
               "Çerçeveli hücre sütunun en hızlısıdır: dar koridorda Mecanum, ağır yükte diferansiyel, geniş "
               "koridorda Ackermann kazanıyor. En iyi tasarım koridora ve yüke bağlı."),
}

CONCLUSION = "Tek bir en iyi robot yok: koridor, yük, sensör ve batarya seçimi kazananı değiştiriyor."


BATCH_CSV = Path(__file__).resolve().parent.parent / "results" / "batch_comparison.csv"
MATRIX_BATTERY_WH = "0.12"
MATRIX_DRIVES = (("differential", "Diferansiyel"), ("ackermann", "Ackermann"), ("mecanum", "Mecanum"))
MATRIX_RIGS = (("front", "ön"), ("front-rear", "ön + arka"), ("front-sides", "ön + yan"),
               ("all-round", "dört yön"))
OUTCOMES = (
    # status, legend label, palette key used for the cell, cell text
    ("delivered", "Teslim etti", "robot", None),
    ("collision", "Köşeye sığmadı", "obstacle", "✗"),
    ("battery_depleted", "Batarya bitti", "load", "⚡"),
    ("blocked", "Gövde koridora sığmıyor", "muted", "—"),
)
RIG_SHAPES = {"front": "circle", "front-rear": "square", "front-sides": "diamond", "all-round": "triangle"}


def load_matrix(path=BATCH_CSV, battery_wh=MATRIX_BATTERY_WH):
    """Outcome of every batch run at one battery budget, keyed by condition."""
    with open(path, encoding="utf-8", newline="") as handle:
        rows = [row for row in csv.DictReader(handle) if row["battery_initial_wh"] == battery_wh]
    cells = {(row["drive"], row["sensor_layout"], row["corridor_width_m"], row["payload_kg"]): row
             for row in rows}
    widths = sorted({row["corridor_width_m"] for row in rows}, key=float)
    loads = sorted({row["payload_kg"] for row in rows}, key=float)
    # A width where no body fits says one thing; it becomes a note, not a block of grey cells.
    blocked = [width for width in widths
               if all(row["status"] == "blocked" for row in rows if row["corridor_width_m"] == width)]
    return cells, [width for width in widths if width not in blocked], loads, blocked


def matrix_status(cells):
    delivered = sum(row["status"] == "delivered" for row in cells.values())
    return (f"Teslimatla biten: {delivered} / {len(cells)} koşu · Hücredeki sayı teslim süresi (s) · "
            "Çerçeveli hücre: sütunun en hızlısı")


def load_pareto(path=BATCH_CSV, battery_wh=MATRIX_BATTERY_WH):
    """Deliveries at one battery budget, grouped by corridor width and load."""
    with open(path, encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    total = len(rows)
    delivered_all = sum(row["delivered"] == "1" for row in rows)
    budget = [row for row in rows if row["battery_initial_wh"] == battery_wh and row["delivered"] == "1"]
    widths = sorted({row["corridor_width_m"] for row in budget}, key=float)
    loads = sorted({row["payload_kg"] for row in budget}, key=float)
    groups = {(width, load): [row for row in budget
                              if row["corridor_width_m"] == width and row["payload_kg"] == load]
              for width in widths for load in loads}
    return groups, widths, loads, total, delivered_all


def pareto_status(total, delivered, groups):
    front = sum(row["pareto"] == "1" for group in groups.values() for row in group)
    return (f"Teslimatla biten: {delivered} / {total} koşu · Bu bütçede süre–enerji sınırındaki "
            f"teslimat: {front} (dolu işaret)")


def marker(canvas, shape, x, y, size, color, filled, background):
    fill = color if filled else background
    if shape == "circle":
        canvas.create_oval(x - size, y - size, x + size, y + size, fill=fill, outline=color, width=2)
    elif shape == "square":
        canvas.create_rectangle(x - size, y - size, x + size, y + size, fill=fill, outline=color, width=2)
    elif shape == "diamond":
        canvas.create_polygon(x, y - size * 1.25, x + size * 1.25, y, x, y + size * 1.25, x - size * 1.25, y,
                              fill=fill, outline=color, width=2)
    else:
        canvas.create_polygon(x, y - size * 1.2, x + size * 1.1, y + size * 0.8, x - size * 1.1, y + size * 0.8,
                              fill=fill, outline=color, width=2)


def draw_note(view, key, width, height, margin):
    """Write the page's note along the bottom edge; returns the height it takes."""
    item = view.canvas.create_text(margin, height - margin, text=NOTES[key], anchor="sw",
                                   width=width - 2 * margin, fill=view.palette["load"], font=view.fonts["small"])
    x1, y1, x2, y2 = view.canvas.bbox(item)
    return y2 - y1 + 12


def draw_pareto(view, width, height):
    canvas, fonts, palette = view.canvas, view.fonts, view.palette
    canvas.delete("all")
    height -= draw_note(view, "pareto", width, height, max(14, width * 0.02))
    if view.pareto is None:
        view.pareto = load_pareto()
    groups, widths, loads, total, delivered = view.pareto
    view.status.set(pareto_status(total, delivered, groups))
    background = palette["background"]
    drive_colors = dict(zip((key for key, _ in MATRIX_DRIVES), palette["drives"]))
    times = [float(row["time_s"]) for group in groups.values() for row in group]
    energies = [float(row["total_wh"]) * 1000 for group in groups.values() for row in group]
    if not times:
        return
    t_low, t_high = min(times) - 1, max(times) + 1
    e_low, e_high = min(energies) - 5, max(energies) + 5

    margin = max(14, width * 0.02)
    line = fonts["small"].metrics("linespace")
    head = fonts["label"].metrics("linespace")
    legend_height = line + 18
    axis_label = fonts["small"].measure("120") + 10
    gap = 14
    top = margin + head + 6
    panel_w = (width - 2 * margin - axis_label - gap * (len(widths) - 1) - 24) / len(widths)
    panel_h = (height - top - margin - legend_height - line - gap * (len(loads) - 1)) / len(loads)
    left0 = margin + axis_label + 24
    for w_index, corridor in enumerate(widths):
        x = left0 + w_index * (panel_w + gap)
        canvas.create_text(x + panel_w / 2, margin, text=f"{number(corridor)} m", anchor="n",
                           fill=palette["text"], font=fonts["label"])
    for l_index, load in enumerate(loads):
        y = top + l_index * (panel_h + gap)
        canvas.create_text(margin, y + panel_h / 2, text=f"{number(load)} kg", anchor="w",
                           fill=palette["muted"], font=fonts["small"])
        for w_index, corridor in enumerate(widths):
            x = left0 + w_index * (panel_w + gap)
            canvas.create_rectangle(x, y, x + panel_w, y + panel_h, fill=background, outline=palette["muted"])

            def to_xy(row, x=x, y=y):
                t, e = float(row["time_s"]), float(row["total_wh"]) * 1000
                return (x + 8 + (t - t_low) / (t_high - t_low) * (panel_w - 16),
                        y + panel_h - 8 - (e - e_low) / (e_high - e_low) * (panel_h - 16))

            group = groups[(corridor, load)]
            front = sorted((row for row in group if row["pareto"] == "1"), key=lambda row: float(row["time_s"]))
            if len(front) > 1:
                canvas.create_line(*(c for row in front for c in to_xy(row)), fill=palette["text"], dash=(4, 3))
            size = max(3, min(panel_w, panel_h) * 0.03)
            for row in sorted(group, key=lambda row: row["pareto"]):
                px, py = to_xy(row)
                marker(canvas, RIG_SHAPES[row["sensor_layout"]], px, py, size,
                       drive_colors[row["drive"]], row["pareto"] == "1", background)
            if not group:
                canvas.create_text(x + panel_w / 2, y + panel_h / 2, text="teslimat yok",
                                   fill=palette["muted"], font=fonts["small"])
        if l_index == 0:
            canvas.create_text(left0 - 6, y, text=f"{e_high:.0f}", anchor="ne", fill=palette["muted"],
                               font=fonts["small"])
        if l_index == len(loads) - 1:
            canvas.create_text(left0 - 6, y + panel_h, text=f"{e_low:.0f}", anchor="se", fill=palette["muted"],
                               font=fonts["small"])
    bottom = top + len(loads) * panel_h + (len(loads) - 1) * gap
    canvas.create_text(left0, bottom + 4, text=f"{t_low:.0f} s".replace(".", ","), anchor="nw",
                       fill=palette["muted"], font=fonts["small"])
    canvas.create_text(left0 + len(widths) * panel_w + (len(widths) - 1) * gap, bottom + 4,
                       text=f"{t_high:.0f} s", anchor="ne", fill=palette["muted"], font=fonts["small"])
    canvas.create_text((left0 + left0 + len(widths) * (panel_w + gap)) / 2, bottom + 4,
                       text="Yatay: süre (s)  ·  Dikey: harcanan enerji (mWh)", anchor="n",
                       fill=palette["muted"], font=fonts["small"])

    legend_y = height - margin - line
    labels = [name for _, name in MATRIX_DRIVES] + [label for _, label in MATRIX_RIGS]
    used = sum(line + 4 + fonts["small"].measure(label) for label in labels)
    x = margin
    spacing = max(4, min(18, (width - 2 * margin - used) / (len(labels) - 1)))
    for (key, name), color in zip(MATRIX_DRIVES, palette["drives"]):
        marker(canvas, "circle", x + line / 2, legend_y + line / 2, line / 3, color, True, background)
        canvas.create_text(x + line + 4, legend_y + line / 2, text=name, anchor="w", fill=color,
                           font=fonts["small"])
        x += line + 4 + fonts["small"].measure(name) + spacing
    for key, label in MATRIX_RIGS:
        marker(canvas, RIG_SHAPES[key], x + line / 2, legend_y + line / 2, line / 3, palette["text"], False,
               background)
        canvas.create_text(x + line + 4, legend_y + line / 2, text=label, anchor="w", fill=palette["text"],
                           font=fonts["small"])
        x += line + 4 + fonts["small"].measure(label) + spacing


def mix(color, background, amount):
    """Blend two #rrggbb colours; amount 1 keeps the colour."""
    a = [int(color[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(background[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{round(x * amount + y * (1 - amount)):02x}" for x, y in zip(a, b))


def number(value):
    return f"{float(value):g}".replace(".", ",")


def draw_matrix(view, width, height):
    canvas, fonts, palette = view.canvas, view.fonts, view.palette
    canvas.delete("all")
    height -= draw_note(view, "matrix", width, height, max(16, width * 0.025))
    if view.matrix is None:
        view.matrix = load_matrix()
    cells, widths, loads, blocked = view.matrix
    view.status.set(matrix_status(cells))
    background = palette["background"]
    margin = max(16, width * 0.025)
    label_width = max(fonts["label"].measure(f"{name} · {rig}") for _, name in MATRIX_DRIVES
                      for _, rig in MATRIX_RIGS) + 20
    line = fonts["small"].metrics("linespace")
    head = fonts["label"].metrics("linespace")
    legend_height = 2 * line + 34
    top = margin + head + line + 12
    columns = len(widths) * len(loads)
    rows = len(MATRIX_DRIVES) * len(MATRIX_RIGS)
    group_gap = 8
    cell_w = (width - 2 * margin - label_width - group_gap * (len(widths) - 1)) / columns
    cell_h = min((height - top - margin - legend_height) / rows, cell_w * 1.1)
    grid_left = margin + label_width

    def column_x(width_index, load_index):
        return grid_left + (width_index * len(loads) + load_index) * cell_w + width_index * group_gap

    for w_index, corridor in enumerate(widths):
        left = column_x(w_index, 0)
        right = column_x(w_index, len(loads) - 1) + cell_w
        canvas.create_text((left + right) / 2, margin, text=f"{number(corridor)} m", anchor="n",
                           fill=palette["text"], font=fonts["label"])
        for l_index, load in enumerate(loads):
            x = column_x(w_index, l_index) + cell_w / 2
            canvas.create_text(x, margin + head + 4, text=number(load), anchor="n",
                               fill=palette["muted"], font=fonts["small"])

    best = {}
    for key, row in cells.items():
        if row["status"] == "delivered":
            column = key[2:]
            if column not in best or float(row["time_s"]) < best[column]:
                best[column] = float(row["time_s"])

    canvas.create_text(grid_left - 12, margin + head + 4, text="Yük (kg)", anchor="ne",
                       fill=palette["muted"], font=fonts["small"])
    cell_font = fonts["small"] if fonts["small"].measure("00,00") <= cell_w - 8 else fonts["card_hint"]

    styles = {status: (palette[key], text) for status, _, key, text in OUTCOMES}
    for d_index, (drive, name) in enumerate(MATRIX_DRIVES):
        color = palette["drives"][d_index]
        for r_index, (rig, rig_name) in enumerate(MATRIX_RIGS):
            row_index = d_index * len(MATRIX_RIGS) + r_index
            y = top + row_index * cell_h + (d_index * 6)
            canvas.create_text(grid_left - 12, y + cell_h / 2, text=f"{name} · {rig_name}", anchor="e",
                               fill=color, font=fonts["label"])
            for w_index, corridor in enumerate(widths):
                for l_index, load in enumerate(loads):
                    row = cells.get((drive, rig, corridor, load))
                    if row is None:
                        continue
                    x = column_x(w_index, l_index)
                    fill, text = styles.get(row["status"], (palette["muted"], "?"))
                    fastest = (row["status"] == "delivered"
                               and float(row["time_s"]) == best[(corridor, load)])
                    canvas.create_rectangle(x + 2, y + 2, x + cell_w - 2, y + cell_h - 2,
                                            fill=mix(fill, background, 0.38),
                                            outline=palette["text"] if fastest else background,
                                            width=3 if fastest else 1)
                    if row["status"] == "delivered":
                        text = f"{float(row['time_s']):.2f}".replace(".", ",")
                    canvas.create_text(x + cell_w / 2, y + cell_h / 2, text=text, fill=palette["text"],
                                       font=cell_font)

    legend_y = top + rows * cell_h + 6 * (len(MATRIX_DRIVES) - 1) + 14
    x = grid_left
    for status, label, key, _ in OUTCOMES:
        if status == "blocked" and not any(row["status"] == "blocked" for row in cells.values()
                                           if row["corridor_width_m"] in widths):
            continue
        canvas.create_rectangle(x, legend_y, x + line, legend_y + line,
                                fill=mix(palette[key], background, 0.38), outline="")
        canvas.create_text(x + line + 6, legend_y + line / 2, text=label, anchor="w",
                           fill=palette["text"], font=fonts["small"])
        x += line + 6 + fonts["small"].measure(label) + 22
    if blocked:
        names = ", ".join(f"{number(width)} m" for width in blocked)
        canvas.create_text(margin, legend_y + line + 12, anchor="nw", fill=palette["muted"],
                           font=fonts["small"], width=width - 2 * margin,
                           text=f"{names}: gövde koridora sığmıyor, hiçbir robot başlayamıyor; sütun gösterilmedi.")


def draw_intro(view, width, height):
    canvas, fonts, palette = view.canvas, view.fonts, view.palette
    canvas.delete("all")
    margin = max(24, width * 0.05)
    canvas.create_text(width / 2, height * 0.08, text=QUESTION, fill=palette["load"],
                       font=fonts["card_title"], justify="center", anchor="n", width=width - 2 * margin)

    slot = (width - 2 * margin) / len(DRIVES)
    size = min(slot * 0.32, height * 0.16)
    center_y = height * 0.56
    for index, (name, note) in enumerate(DRIVES):
        center_x = margin + slot * (index + 0.5)
        color = palette["drives"][index]
        draw_drive(canvas, index, center_x, center_y, size, color, palette["background"])
        canvas.create_text(center_x, center_y + size * 1.25, text=name, fill=color,
                           font=fonts["page_head"], anchor="n")
        canvas.create_text(center_x, center_y + size * 1.25 + fonts["page_head"].metrics("linespace") + 4,
                           text=note, fill=palette["text"], font=fonts["card_body"], anchor="n",
                           width=slot - 24, justify="center")

    canvas.create_text(width / 2, height - 16, text="1–7 hazır senaryolar    ·    8 Pareto    ·    9 Sonuç haritası    ·    Ö Özet",
                       fill=palette["muted"], font=fonts["card_hint"], anchor="s")


def draw_drive(canvas, kind, x, y, size, color, background):
    """Top view sketch of each drive: body outline, wheels and heading arrow."""
    wheel_w, wheel_h = size * 0.16, size * 0.42
    if kind == 0:
        canvas.create_oval(x - size, y - size, x + size, y + size, outline=color, width=3)
        wheels = ((x, y - size * 0.82, 0), (x, y + size * 0.82, 0))
    else:
        canvas.create_rectangle(x - size, y - size * 0.7, x + size, y + size * 0.7, outline=color, width=3)
        wheels = tuple((x + dx * size * 0.62, y + dy * size * 0.86, 0) for dx in (-1, 1) for dy in (-1, 1))
        if kind == 1:
            # Front wheels are steered.
            wheels = tuple((wx, wy, 20 if wx > x else 0) for wx, wy, _ in wheels)
    for wx, wy, angle in wheels:
        corners = []
        for cx, cy in ((-wheel_h, -wheel_w), (wheel_h, -wheel_w), (wheel_h, wheel_w), (-wheel_h, wheel_w)):
            a = radians(angle)
            corners.extend((wx + cx * cos(a) - cy * sin(a), wy + cx * sin(a) + cy * cos(a)))
        canvas.create_polygon(*corners, fill=color, outline="")
        if kind == 2:
            # Rollers at 45° give the X layout its sideways motion.
            slope = 1 if (wx > x) == (wy > y) else -1
            for step in (-0.5, 0, 0.5):
                cx = wx + step * wheel_h
                canvas.create_line(cx - wheel_w * 0.8, wy - slope * wheel_w * 0.8,
                                   cx + wheel_w * 0.8, wy + slope * wheel_w * 0.8, fill=background, width=2)
    canvas.create_line(x - size * 0.4, y, x + size * 0.55, y, fill=color, width=3, arrow="last",
                       arrowshape=(size * 0.2, size * 0.24, size * 0.08))


def draw_summary(view, width, height):
    canvas, fonts, palette = view.canvas, view.fonts, view.palette
    canvas.delete("all")
    margin = max(24, width * 0.04)
    gap = margin / 2
    card_width = (width - 2 * margin - (len(FINDINGS) - 1) * gap) / len(FINDINGS)
    # Narrow screens: fall back to smaller fonts so every headline fits its card.
    widest = max(fonts["page_big"].measure(number) for _, number, _ in FINDINGS)
    big = fonts["page_big"] if widest <= card_width - 40 else fonts["card_title"]
    head = fonts["page_head"] if max(fonts["page_head"].measure(title) for title, _, _ in FINDINGS) \
        <= card_width - 40 else fonts["card_title"]
    top, bottom = height * 0.08, height * 0.74
    colors = (palette["obstacle"], palette["load"], palette["drives"][2], palette["robot"])
    for index, (title, number, text) in enumerate(FINDINGS):
        left = margin + index * (card_width + gap)
        color = colors[index]
        canvas.create_rectangle(left, top, left + card_width, bottom, fill=palette["background"],
                                outline=color, width=3)
        y = top + 18
        canvas.create_text(left + 20, y, text=title, fill=palette["text"], font=head, anchor="nw")
        y += head.metrics("linespace") + 8
        canvas.create_text(left + 20, y, text=number, fill=color, font=big, anchor="nw")
        y += big.metrics("linespace") + 8
        canvas.create_text(left + 20, y, text=text, fill=palette["text"], font=fonts["card_body"],
                           anchor="nw", width=card_width - 40)
    canvas.create_text(width / 2, (bottom + height) / 2, text=CONCLUSION, fill=palette["text"],
                       font=fonts["card_title"], width=width - 2 * margin, justify="center")

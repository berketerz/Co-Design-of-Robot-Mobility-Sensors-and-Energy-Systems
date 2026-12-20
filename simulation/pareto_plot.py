from itertools import product
from math import ceil, floor, log10
from pathlib import Path

import reportlab
from reportlab.graphics import renderPDF
from reportlab.graphics.charts.lineplots import LinePlot
from reportlab.graphics.shapes import Drawing
from reportlab.graphics.widgets.markers import makeMarker
from reportlab.lib import colors
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

from .experiments import task_groups


INK = colors.HexColor("#142534")
MUTED = colors.HexColor("#4f6679")
GRID = colors.HexColor("#dce6ed")
PANEL = colors.HexColor("#f5f8fa")
DRIVE_LABELS = {
    "differential": ("Diferansiyel", colors.HexColor("#1766a5")),
    "ackermann": ("Ackermann", colors.HexColor("#995019")),
    "mecanum": ("Mecanum", colors.HexColor("#087b68")),
}
LAYOUT_MARKERS = {"front": "Circle", "front-rear": "Square", "front-sides": "Diamond", "all-round": "Triangle"}


def axis_bounds(values):
    low, high = min(values), max(values)
    span = max(high - low, abs(high) * 0.1, 0.1)
    unit = 10 ** floor(log10(span / 3))
    step = next(unit * factor for factor in (1, 2, 2.5, 5, 10) if unit * factor >= span / 3)
    return floor((low - span * 0.10) / step) * step, ceil((high + span * 0.10) / step) * step, step


def marker(shape, color, filled=True):
    item = makeMarker(shape)
    item.size = 9
    item.strokeColor = color
    item.strokeWidth = 1.6
    item.fillColor = color if filled else colors.white
    return item


def draw_panel(canvas, group, x, y, width, height, bounds):
    canvas.setFillColor(PANEL)
    canvas.roundRect(x, y, width, height, 7, fill=1, stroke=0)
    delivered = [row for row in group if row["delivered"]]
    canvas.setFillColor(MUTED)
    canvas.setFont("Chart", 10)
    canvas.drawRightString(x + width - 12, y + height - 15, f"{len(delivered)}/{len(group)} teslimat")
    if not delivered:
        canvas.drawCentredString(x + width / 2, y + height / 2, "Başarılı teslimat yok")
        return

    chart = LinePlot()
    chart.x, chart.y = 42, 24
    chart.width, chart.height = width - 62, height - 45
    for axis, scale in zip((chart.xValueAxis, chart.yValueAxis), bounds):
        axis.valueMin, axis.valueMax, axis.valueStep = scale
        axis.labelTextFormat = "%g"
        axis.labels.fontName, axis.labels.fontSize = "Chart", 8
        axis.labels.fillColor = MUTED
        axis.strokeColor = MUTED
        axis.visibleGrid = 1
        axis.gridStrokeColor = GRID
    chart.gridFirst = 1

    frontier = sorted({(row["time_s"], row["total_wh"] * 1000) for row in delivered if row["pareto"]})
    series = []
    if len(frontier) > 1:
        chart.lines[0].strokeColor = MUTED
        chart.lines[0].strokeDashArray = [3, 2]
        series.append(frontier)
    for row in sorted(delivered, key=lambda row: row["pareto"]):
        _, color = DRIVE_LABELS[row["drive"]]
        chart.lines[len(series)].symbol = marker(LAYOUT_MARKERS[row["sensor_layout"]], color, row["pareto"])
        series.append([(row["time_s"], row["total_wh"] * 1000)])
    chart.data = series
    drawing = Drawing(width, height)
    drawing.add(chart)
    renderPDF.draw(drawing, canvas, x, y)


def draw_legend(canvas, x, y):
    canvas.setFont("Chart", 11)
    for label, color in DRIVE_LABELS.values():
        canvas.setFillColor(color)
        canvas.circle(x, y + 3, 4, fill=1, stroke=0)
        canvas.setFillColor(INK)
        canvas.drawString(x + 10, y, label)
        x += 107
    drawing = Drawing(420, 20)
    for offset, shape, label, filled in (
        (0, "Circle", "Ön", False),
        (45, "Square", "Ön + arka", False),
        (125, "Diamond", "Ön + yan", False),
        (200, "Triangle", "Dört yön", False),
        (275, "Circle", "Dolu işaret · Pareto", True),
    ):
        symbol = marker(shape, MUTED, filled)
        symbol.x, symbol.y = offset + 5, 7
        drawing.add(symbol)
        canvas.setFillColor(INK)
        canvas.drawString(x + offset + 15, y, label)
    renderPDF.draw(drawing, canvas, x, y - 4)


def write_pareto_pdf(path, rows):
    fonts = Path(reportlab.__file__).parent / "fonts"
    pdfmetrics.registerFont(TTFont("Chart", str(fonts / "Vera.ttf")))
    pdfmetrics.registerFont(TTFont("ChartBold", str(fonts / "VeraBd.ttf")))

    groups = task_groups(rows)
    corridors = sorted({key[0] for key in groups})
    loads = sorted({key[1] for key in groups})
    budgets = sorted({key[2] for key in groups})
    deliveries = [row for row in rows if row["delivered"]]
    bounds = (
        axis_bounds([row["time_s"] for row in deliveries] or [0]),
        axis_bounds([row["total_wh"] * 1000 for row in deliveries] or [0]),
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    page_width, page_height = landscape(A3)
    canvas = Canvas(str(path), pagesize=(page_width, page_height), invariant=1)
    canvas.setTitle("Dar köşede süre ve enerji · Pareto")
    for budget, row_start, column_start in product(budgets, range(0, len(corridors), 5), range(0, len(loads), 3)):
        widths_page = corridors[row_start:row_start + 5]
        loads_page = loads[column_start:column_start + 3]
        canvas.setFillColor(INK)
        canvas.setFont("ChartBold", 25)
        canvas.drawString(46, page_height - 49, "Dar köşede süre ve enerji")
        canvas.setFont("Chart", 13)
        canvas.drawString(46, page_height - 72, f"Kullanılabilir batarya {budget * 1000:g} mWh")
        draw_legend(canvas, 51, page_height - 99)

        left, top, bottom, gap = 125, page_height - 143, 73, 10
        panel_width = (page_width - left - 46 - 2 * gap) / 3
        panel_height = (top - bottom - 4 * gap) / 5
        for column, load in enumerate(loads_page):
            x = left + column * (panel_width + gap)
            canvas.setFont("ChartBold", 12)
            canvas.setFillColor(INK)
            canvas.drawCentredString(x + panel_width / 2, top + 8, f"{load:g} kg yük")
        for row, width in enumerate(widths_page):
            y = top - panel_height - row * (panel_height + gap)
            canvas.setFont("ChartBold", 11)
            canvas.setFillColor(INK)
            canvas.drawRightString(left - 12, y + panel_height / 2, f"{width:g} m")
            for column, load in enumerate(loads_page):
                x = left + column * (panel_width + gap)
                draw_panel(canvas, groups[(width, load, budget)], x, y, panel_width, panel_height, bounds)

        canvas.setFont("Chart", 11)
        canvas.setFillColor(MUTED)
        canvas.saveState()
        canvas.translate(49, (top + bottom) / 2)
        canvas.rotate(90)
        canvas.drawCentredString(0, 0, "Toplam tüketim (mWh)")
        canvas.restoreState()
        canvas.drawCentredString((left + page_width - 46) / 2, 52, "Teslimat süresi (s)")
        canvas.drawString(46, 28, "Pareto hesabı her panelde ayrıdır. Toplam tüketim hareket, sensör ve işlemci enerjisidir.")
        canvas.drawRightString(page_width - 46, 28, str(canvas.getPageNumber()))
        canvas.showPage()
    canvas.save()

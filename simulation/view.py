import tkinter as tk
from itertools import groupby
from math import cos, hypot, radians, sin
from tkinter import font as tkfont
from tkinter import ttk

from src.energy import DRIVE_IDLE_W
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import DEFAULT_OBSTACLES, LAYOUT_LABELS, TimedObstacle
from src.sensors import DEFAULT_SENSOR_W, RIG_LABELS, RIGS, SENSOR_LABELS
from src.simulator import BODY_RADIUS, DT, Simulation

from . import pages, scene, sketch
from .showcase import Conditions


MARGIN = 32
BACKGROUND = "#0d1721"
PANEL = "#152432"
SIDEBAR = "#111e2a"
SELECTED = "#245e61"
CONTROL = "#243b4e"
HOVER = "#2f4d65"
WALL = "#32485d"
WALL_HATCH = "#3b546a"
WALL_EDGE = "#7290a8"
TEXT = "#eef5f8"
MUTED = "#abc1d0"
ROBOT = "#65d8d0"
LOAD = "#ffd077"
VISIBLE = "#26746c"
BLIND = "#a96945"
OBSTACLE = "#e37163"
# Realistic view: robot shell, carton obstacle and the robot's-eye inset.
SHELL = "#f2f4f6"
CARTON = "#c9a06a"
CART = "#e2b23a"
EYE_FRAME = "#15191d"
EYE_PLAN = "#3fae5a"
EYE_TRAIL = "#e8782a"
EYE_SCAN = "#2aa996"
EYE_ROBOT = "#b05a5a"
# Spent energy in comparison battery bars.
SPENT_MOTION = "#4f7f9c"
SPENT_SENSOR = "#c9a24f"
DRIVE_LABELS = {
    DifferentialDrive: "Diferansiyel",
    AckermannDrive: "Ackermann",
    MecanumDrive: "Mecanum",
}
DRIVE_COLORS = {
    DifferentialDrive: "#65d8d0",
    AckermannDrive: "#f1a773",
    MecanumDrive: "#aeb7ff",
}
STATUSES = {
    "to_pickup": "Yük almaya gidiyor",
    "carrying": "Yükü taşıyor",
    "yielding": "Yol veriyor · Aracın geçmesini bekliyor",
    "delivered": "Teslimat tamamlandı",
    "blocked": "Robot başlayamadı · Gövde koridora sığmıyor",
    "collision": "Robot durdu · Engel veya tesis sınırı",
    "timeout": "Robot durdu · Süre sınırı",
    "obstacle_detected": "Robot durdu · Engel algılandı",
    "battery_depleted": "Robot durdu · Bir sonraki adım için enerji yetersiz",
    "needs_rear_sensor": "Robot durdu · Geri gitmek için arka sensör gerekli",
}
RESULT_TITLES = {
    "delivered": ("✓  Teslim edildi", ROBOT),
    "blocked": ("✗  Gövde koridora sığmıyor", OBSTACLE),
    "collision": ("✗  Duvar veya engel sınırında durdu", OBSTACLE),
    "timeout": ("✗  Süre sınırına ulaştı", OBSTACLE),
    "obstacle_detected": ("⚠  Engel algılandı", LOAD),
    "battery_depleted": ("✗  Enerji yetmedi", OBSTACLE),
    "needs_rear_sensor": ("✗  Arka sensör olmadan geri gidemedi", OBSTACLE),
}
# Base sizes are for the 1160 × 740 showcase window. Larger windows scale them up.
BASE_WIDTH, BASE_HEIGHT, MAX_FONT_SCALE = 1160, 740, 1.8
FONT_SPECS = {
    "heading": (20, "bold"), "status": (12, "normal"), "info": (10, "normal"),
    "metrics": (13, "bold"), "body": (10, "normal"), "section": (13, "bold"),
    "label": (10, "bold"), "small": (10, "normal"),
    "card_title": (20, "bold"), "card_body": (13, "normal"), "card_hint": (9, "normal"),
    "page_head": (15, "bold"), "page_big": (30, "bold"),
}
def blend(color, background=PANEL, amount=0.45):
    """Mix a hex colour toward the background so earlier runs stay visible but quiet."""
    channels = (int(color[i:i + 2], 16) for i in (1, 3, 5))
    base = (int(background[i:i + 2], 16) for i in (1, 3, 5))
    return "#" + "".join(f"{round(c * amount + b * (1 - amount)):02x}" for c, b in zip(channels, base))




class DemoView:
    def __init__(self, root, report, make_sim=Simulation, presets=()):
        self.root = root
        self.report = report
        self.make_sim = make_sim
        self.presets = presets
        self.selected = 0
        self.conditions = presets[0].conditions if presets else None
        self.speed = 1
        self.playing = not presets
        self.page = None
        self.blink = 0
        self.palette = {
            "background": BACKGROUND, "text": TEXT, "muted": MUTED, "load": LOAD,
            "robot": ROBOT, "obstacle": OBSTACLE, "drives": tuple(DRIVE_COLORS.values()),
        }
        self.card_hidden = False
        self.previous_run = None
        self.race = None
        self.race_index = None
        self.section_widgets = {}
        self.open_section = None
        self.matrix = None
        self.pareto = None
        # Realistic top view and sensor maps need Pillow; without it the schematic map stays.
        self.realistic = scene.AVAILABLE
        # The sensor map inset is off until someone asks for it (button or E).
        self.show_eye = False
        # H changes the current scene's map. Preset selection restores its presentation map.
        self.map_layout = self.conditions.layout if self.conditions is not None else "corner"
        self.photos = scene.PhotoCache() if scene.AVAILABLE else None
        self.frame_images = []
        self.eyes = {}
        self.font_scale = 1.0
        self.fonts = {
            key: tkfont.Font(root, family="Segoe UI", size=size, weight=weight)
            for key, (size, weight) in FONT_SPECS.items()
        }
        # Pixels per logical (96 dpi) pixel; above 1 when the process is DPI aware on a scaled display.
        self.dpi = max(1.0, root.winfo_fpixels("1i") / 96)
        root.title("Grup 4 | Yük taşıma simülasyonu")
        root.configure(bg=BACKGROUND)
        if presets:
            window_width = min(round(BASE_WIDTH * self.dpi), root.winfo_screenwidth() - 56)
            window_height = min(round(BASE_HEIGHT * self.dpi), root.winfo_screenheight() - 76)
            root.geometry(f"{window_width}x{window_height}")
            root.minsize(780, 500)
            try:
                root.state("zoomed")
            except tk.TclError:
                pass
        root.bind("<Configure>", self.on_resize)
        root.bind("<F11>", lambda _: self.toggle_fullscreen())
        root.bind("<Escape>", lambda _: self.toggle_fullscreen(False))

        header = tk.Frame(root, bg=BACKGROUND, padx=22, pady=11)
        header.pack(fill="x")
        self.heading = tk.StringVar()
        tk.Label(header, textvariable=self.heading, bg=BACKGROUND, fg=TEXT,
                 font=self.fonts["heading"]).pack(anchor="w")
        self.status = tk.StringVar()
        self.status_label = tk.Label(header, textvariable=self.status, bg=BACKGROUND, fg=MUTED,
                                     font=self.fonts["status"])
        self.status_label.pack(anchor="w")
        self.run_info = tk.StringVar()
        if presets:
            self.run_info_label = tk.Label(header, textvariable=self.run_info, bg=BACKGROUND, fg=MUTED,
                                           font=self.fonts["info"])
            self.run_info_label.pack(anchor="w", pady=(3, 0))

        footer = tk.Frame(root, bg=BACKGROUND, padx=22, pady=10)
        footer.pack(side="bottom", fill="x")
        controls = tk.Frame(footer, bg=BACKGROUND)
        controls.pack(fill="x")
        body = self.fonts["body"]
        self.play_button = self.button(controls, "", self.toggle, width=13, font=body)
        self.play_button.pack(side="left")
        self.button(controls, "Yeniden başlat", self.restart, font=body).pack(side="left", padx=8)
        self.speed_button = self.button(controls, "1×", self.change_speed, width=4, font=body)
        self.speed_button.pack(side="left")
        self.view_button = None
        self.eye_button = None
        if scene.AVAILABLE:
            self.view_button = self.button(controls, "", self.toggle_view, font=body)
            self.view_button.pack(side="left", padx=8)
            root.bind("<KeyPress-g>", lambda _: self.toggle_view())
            self.eye_button = self.button(controls, "", self.toggle_eye, font=body)
            self.eye_button.pack(side="left", padx=(0, 8))
            root.bind("<KeyPress-e>", lambda _: self.toggle_eye())
        self.map_button = None
        if presets:
            self.map_button = self.button(controls, "", self.toggle_layout, font=body)
            self.map_button.pack(side="left", padx=(0 if self.view_button is not None else 8, 0))
            root.bind("<KeyPress-h>", lambda _: self.toggle_layout())
        self.metrics = tk.StringVar()
        tk.Label(controls, textvariable=self.metrics, bg=BACKGROUND, fg=TEXT,
                 font=self.fonts["metrics"]).pack(side="right")

        self.energy_metrics = tk.StringVar()
        self.energy_label = tk.Label(footer, textvariable=self.energy_metrics, bg=BACKGROUND,
                                     fg=TEXT, font=body, pady=4)
        self.energy_track = tk.Canvas(footer, width=round(120 * self.dpi), height=round(6 * self.dpi), bg=CONTROL, highlightthickness=0)
        self.energy_note = tk.Label(footer, bg=BACKGROUND, fg=MUTED, font=body, pady=3)

        self.workspace = workspace = tk.Frame(root, bg=PANEL)
        workspace.pack(fill="both", expand=True)
        self.preset_buttons = []
        if presets:
            self.sidebar = sidebar = tk.Frame(workspace, bg=SIDEBAR, padx=14, pady=8)
            sidebar.pack(side="left", fill="y")
            self.edit_button = self.button(sidebar, "Koşulları değiştir", self.edit_conditions, font=body, pady=1)
            self.edit_button.pack(fill="x", pady=(0, 7))
            for section, entries in groupby(enumerate(presets), key=lambda entry: entry[1].section):
                group = tk.Frame(sidebar, bg=SIDEBAR)
                group.pack(fill="x", pady=(0, 4))
                header = self.button(group, "", lambda section=section: self.toggle_section(section),
                                     anchor="w", font=self.fonts["label"], pady=1)
                header.pack(fill="x")
                rows = tk.Frame(group, bg=SIDEBAR, padx=8, pady=4)
                self.section_widgets[section] = (header, rows)
                for index, preset in entries:
                    item = self.button(rows, f"{index + 1}  {preset.label}", lambda index=index: self.select_preset(index),
                                       anchor="w", font=body, pady=1)
                    item.pack(fill="x", pady=(0, 3))
                    self.preset_buttons.append(item)
                    root.bind(f"<KeyPress-{index + 1}>", lambda _, index=index: self.select_preset(index))
            self.show_section(presets[0].section)
            row = tk.Frame(sidebar, bg=SIDEBAR)
            row.pack(fill="x", pady=(8, 0))
            self.page_buttons = {}
            page_keys = [("intro", "0", "Açılış")]
            if pages.BATCH_CSV.exists():
                page_keys.append(("pareto", str(len(presets) + 1), "Pareto"))
                page_keys.append(("matrix", str(len(presets) + 2), "Harita"))
            page_keys.append(("summary", "Ö", "Özet"))
            # Ö has no plain key name on every keyboard layout; match the typed character instead.
            root.bind("<Key>", lambda event: event.char in ("ö", "Ö") and self.show_page("summary"),
                      add="+")
            for column, (page, key, label) in enumerate(page_keys):
                item = self.button(row, f"{key}  {label}", lambda page=page: self.show_page(page),
                                   font=body, pady=1)
                item.grid(row=0, column=column, sticky="ew", padx=(0 if column == 0 else 4, 0))
                row.columnconfigure(column, weight=1)
                self.page_buttons[page] = item
                if key.isdigit():
                    root.bind(f"<KeyPress-{key}>", lambda _, page=page: self.show_page(page))

        stage = tk.Frame(workspace, bg=PANEL)
        stage.pack(side="left", fill="both", expand=True)
        legend = tk.Frame(stage, bg=PANEL, padx=14, pady=5)
        legend.pack(fill="x")
        self.legend_labels = []
        for mark, label, color in (
            ("●", "Yük", LOAD), ("—", "İzlenen yol", ROBOT), ("– –", "Rota referansı", MUTED),
            ("●", "Görüş", ROBOT), ("▧", "Kör bölge", "#e2a682"), ("■", "Engel", OBSTACLE),
        ):
            self.legend_labels.append(tk.Label(legend, text=f"{mark}  {label}", bg=PANEL, fg=color,
                                               font=body))
        self.previous_label = tk.Label(legend, bg=PANEL, font=body)
        self.update_view_labels()
        self.canvas = tk.Canvas(
            stage, width=790 if presets else 800, height=475 if presets else 540,
            bg=PANEL, highlightthickness=0,
        )
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _: self.draw())
        self.canvas.bind("<Button-1>", lambda _: self.canvas_click())
        root.bind("<space>", self.play_shortcut)
        root.bind("<KeyPress-r>", lambda _: self.restart())
        root.bind("<KeyPress-c>", lambda _: self.clear_previous())
        self.reset()
        if presets:
            self.show_page("intro")
        self.root.after(self.delay_ms, self.tick)

    @staticmethod
    def button(parent, label, command, font=("Segoe UI", 10), *, pady=5, **options):
        item = tk.Button(parent, text=label, command=command, bg=CONTROL, fg=TEXT,
                         activebackground=SELECTED, activeforeground=TEXT, disabledforeground=MUTED,
                         font=font, relief="flat", padx=9, pady=pady, cursor="hand2", takefocus=0, **options)
        # Hover only tints idle buttons; selected (teal) buttons keep their colour.
        item.bind("<Enter>", lambda _: item.cget("bg") == CONTROL and item["state"] != "disabled"
                  and item.configure(bg=HOVER))
        item.bind("<Leave>", lambda _: item.cget("bg") == HOVER and item.configure(bg=CONTROL))
        return item

    def on_resize(self, event):
        if event.widget is not self.root:
            return
        ratio = min(event.width / BASE_WIDTH, event.height / BASE_HEIGHT) / self.dpi
        scale = round(max(1.0, min(MAX_FONT_SCALE, ratio)) * 10) / 10
        if scale == self.font_scale:
            return
        self.font_scale = scale
        for key, (size, _) in FONT_SPECS.items():
            self.fonts[key].configure(size=round(size * scale))
        self.energy_track.configure(width=round(120 * scale * self.dpi), height=round(6 * scale * self.dpi))
        self.draw()

    def toggle_section(self, section):
        self.show_section(None if self.open_section == section else section)
        self.root.focus_set()

    def show_section(self, section):
        self.open_section = section
        for name, (header, rows) in self.section_widgets.items():
            expanded = name == section
            header.configure(text=f"{'▾' if expanded else '▸'}  {name}", bg=SELECTED if expanded else CONTROL)
            if expanded:
                rows.pack(fill="x")
            else:
                rows.pack_forget()

    def toggle_fullscreen(self, enabled=None):
        if enabled is None:
            enabled = not self.root.attributes("-fullscreen")
        self.root.attributes("-fullscreen", enabled)

    def canvas_click(self):
        if self.page is None and self.race is None and self.sim.done:
            self.card_hidden = not self.card_hidden
            self.draw()

    def show_page(self, page):
        self.page = page
        self.playing = False
        self.selected = None
        heading, status, info = pages.PAGES[page]
        self.heading.set(heading)
        self.status.set(status)
        self.run_info.set(info)
        self.run_info_label.configure(fg=MUTED)
        self.status_label.configure(fg=MUTED)
        self.metrics.set("")
        self.edit_button.configure(bg=CONTROL)
        for item in self.preset_buttons:
            item.configure(bg=CONTROL)
        for name, item in self.page_buttons.items():
            item.configure(bg=SELECTED if name == page else CONTROL)
        for item in (*self.legend_labels, self.previous_label):
            item.pack_forget()
        for item in (self.energy_label, self.energy_track, self.energy_note):
            item.pack_forget()
        self.update_controls()
        self.draw()
        self.root.focus_set()

    def draw_previous_marker(self, end_x, end_y, radius, ghost):
        """Label the previous run's stop point where it hides neither the obstacle nor the width label."""
        canvas = self.canvas
        line = self.fonts["label"].metrics("linespace")
        text = self.previous_run["marker"]
        width = self.fonts["label"].measure(text)
        candidates = (
            (end_x + radius, end_y - radius - 3 * line, "se"),   # above
            (end_x + radius + 10, end_y, "w"),                    # right
            (end_x - radius - 10, end_y, "e"),                    # left
            (end_x + radius, end_y + radius + 2 * line, "ne"),   # below
        )
        avoid = []
        if self.scenario.timed_obstacle is not None:
            x1, y1, x2, y2 = self.scenario.timed_obstacle.bounds
            left, top = self.point(x1, y2)
            right, bottom = self.point(x2, y1)
            avoid.append((left - 6, top - 6, right + 6, bottom + 6))
        avoid.extend(canvas.bbox(item) for item in canvas.find_withtag("corridor-label"))
        robot_x, robot_y = self.point(self.sim.pose.x, self.sim.pose.y)
        avoid.append((robot_x - radius, robot_y - radius, robot_x + radius, robot_y + radius))

        def box(x, y, anchor):
            left = x - width if anchor.endswith("e") else x
            top = y - line if anchor.startswith("s") else y if anchor.startswith("n") else y - line / 2
            return left - 6, top - 3, left + width + 6, top + line + 3

        def clear(area):
            return all(area[2] < a[0] or area[0] > a[2] or area[3] < a[1] or area[1] > a[3] for a in avoid)

        x, y, anchor = next((c for c in candidates if clear(box(*c))), candidates[0])
        area = box(x, y, anchor)
        canvas.create_rectangle(*area, fill=BACKGROUND, outline=ghost, tags=("previous-run",))
        canvas.create_text(x, y, text=text, fill=blend(self.previous_run["color"], amount=0.85),
                           anchor=anchor, font=self.fonts["label"], tags=("previous-run",))
        # Dotted leader from the stop circle to the label.
        target_x = min(max(end_x, area[0]), area[2])
        target_y = min(max(end_y, area[1]), area[3])
        canvas.create_line(end_x, end_y, target_x, target_y, fill=ghost, dash=(2, 3), tags=("previous-run",))

    def contact_point(self, sim):
        """Closest wall, obstacle or map edge point to the stopped robot."""
        pose = sim.pose
        candidates = [(0, pose.y), (self.scenario.width, pose.y), (pose.x, 0), (pose.x, self.scenario.height)]
        rectangles = list(self.scenario.obstacles)
        if sim.active_obstacle is not None:
            rectangles.append(sim.active_obstacle)
        for x1, y1, x2, y2 in rectangles:
            candidates.append((min(max(pose.x, x1), x2), min(max(pose.y, y1), y2)))
        return min(candidates, key=lambda point: hypot(point[0] - pose.x, point[1] - pose.y))

    def draw_contact(self, sim):
        contact = self.contact_point(sim)
        x, y = self.point(*contact)
        pulse = (self.blink // max(1, round(0.25 / DT))) % 2
        radius = (0.16 + 0.08 * pulse) * self.scale
        self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius, outline=OBSTACLE, width=3,
                                tags=("contact",))
        self.canvas.create_oval(x-4, y-4, x+4, y+4, fill=OBSTACLE, outline="", tags=("contact",))
        # Put the label on the far side of the contact point, away from the robot body.
        dx, dy = contact[0] - sim.pose.x, contact[1] - sim.pose.y
        length = hypot(dx, dy) or 1
        offset = 0.30 * self.scale + 14
        label = self.canvas.create_text(x + dx / length * offset, y - dy / length * offset, text="Temas",
                                        fill=OBSTACLE, font=self.fonts["label"], tags=("contact",))
        if self.realistic:
            left, top, right, bottom = self.canvas.bbox(label)
            plate = self.canvas.create_rectangle(left-4, top-1, right+4, bottom+1, fill=BACKGROUND, outline="",
                                                 tags=("contact",))
            self.canvas.tag_lower(plate, label)

    def draw_result_card(self):
        title, color = RESULT_TITLES.get(self.sim.status, (STATUSES[self.sim.status], MUTED))
        details = [f"{self.sim.time:.2f} s", f"{self.sim.distance:.2f} m"]
        if self.sim.energy is not None:
            readings = self.sim.energy.measurements()
            used = (readings["motion_wh"] + readings["sensor_wh"] + readings["compute_wh"]) * 1000
            details.append(f"{used:.2f} mWh harcandı")
            details.append(f"tepe tork {self.sim.energy.peak_torque_nm:.2f} N·m")
        if self.sim.trips > 1:
            details.insert(0, f"{self.sim.deliveries}/{self.sim.trips} teslimat")
        if self.sim.reversals:
            details.append(f"{self.sim.reversals} yön değişimi")
        if self.sim.first_detection is not None:
            names = ", ".join(SENSOR_LABELS[key] for key in self.sim.detecting_sensors)
            title += f" · {names} sensör"
            obstacle = self.scenario.timed_obstacle
            if obstacle is not None:
                delay = self.sim.first_detection - obstacle.appears_at
                details.append("engel çıktığı anda" if delay < DT / 2 else f"engel çıktıktan {delay:.2f} s sonra")
        body = "    ·    ".join(details).replace(".", ",")
        hint, hint_color = "Kartı gizlemek için haritaya tıklayın    ·    R: yeniden başlat", MUTED
        changes = self.assumption_changes()
        if changes:
            # Same height as the normal card: the wall block below the corridor has no room for more.
            hint = ("Rapor dışı varsayım: " + ", ".join(changes)).replace(".", ",")
            hint_color = LOAD
        fonts = self.fonts
        width = max(fonts["card_title"].measure(title), fonts["card_body"].measure(body),
                    fonts["card_hint"].measure(hint)) + 56
        line = (fonts["card_title"].metrics("linespace"), fonts["card_body"].metrics("linespace"),
                fonts["card_hint"].metrics("linespace"))
        height = sum(line) + 52
        # Corner maps have a solid wall block below the corridor; the demo map is free there.
        center_x, _ = self.point(self.scenario.width / 2, 0)
        floor = next((y2 for x1, y1, x2, y2 in self.scenario.obstacles
                      if y1 == 0 and x1 == 0 and x2 == self.scenario.width), None)
        card_y = 1.0 if self.scenario.name == "corner" else floor / 2 if floor else 0.6
        _, center_y = self.point(0, card_y)
        top = center_y - height / 2
        canvas = self.canvas
        canvas.create_rectangle(center_x - width / 2, top, center_x + width / 2, top + height,
                                fill=BACKGROUND, outline=color, width=3, tags=("result-card",))
        y = top + 18
        canvas.create_text(center_x, y, text=title, fill=color, font=fonts["card_title"], anchor="n",
                           tags=("result-card",))
        y += line[0] + 8
        canvas.create_text(center_x, y, text=body, fill=TEXT, font=fonts["card_body"], anchor="n",
                           tags=("result-card",))
        y += line[1] + 8
        canvas.create_text(center_x, y, text=hint, fill=hint_color, font=fonts["card_hint"], anchor="n",
                           tags=("result-card",))

    @property
    def steps_per_tick(self):
        # Batch simulation steps at higher speeds to keep the draw interval at 25 ms.
        return max(1, int(self.speed / 2))

    @property
    def delay_ms(self):
        return max(1, round(DT * 1000 * self.steps_per_tick / self.speed))

    def change_speed(self):
        self.speed = {1: 2, 2: 4, 4: 8, 8: 0.5, 0.5: 1}[self.speed]
        self.speed_button.configure(text=f"{self.speed:g}×")
        self.root.focus_set()

    def play_shortcut(self, event):
        if not isinstance(event.widget, tk.Button):
            self.toggle()

    def select_preset(self, index):
        preset = self.presets[index]
        self.selected = index
        self.show_section(preset.section)
        self.conditions = preset.conditions
        self.map_layout = self.conditions.layout
        self.update_view_labels()
        if preset.panels:
            self.start_comparison(index)
        else:
            self.reset()
        self.root.focus_set()

    def edit_conditions(self):
        was_playing = self.playing
        self.playing = False
        self.update_controls()
        editor = ConditionsDialog(self.root, self.conditions)
        self.root.wait_window(editor.window)
        if editor.result is None:
            self.playing = was_playing
            self.update_controls()
        else:
            self.conditions, sim = editor.result
            self.map_layout = self.conditions.layout
            self.update_view_labels()
            self.selected = None
            self.reset(sim)
        self.root.focus_set()

    def finished(self):
        return all(sim.done for sim in self.current_sims())

    def current_sims(self):
        return [run["sim"] for run in self.race] if self.race is not None else [self.sim]

    def restart(self):
        if self.race is not None:
            self.start_comparison(self.race_index)
        else:
            self.reset()

    def start_comparison(self, index):
        preset = self.presets[index]
        sims = [panel.conditions.on_layout(self.map_layout).create() for panel in preset.panels]
        self.eyes = {}
        self.race = [{"sim": sim, "samples": [sim.sample()], "title": panel.title}
                     for sim, panel in zip(sims, preset.panels)]
        self.race_index = index
        self.sim, self.samples = sims[0], self.race[0]["samples"]
        self.scenario = self.sim.scenario
        self.page = None
        self.playing = False
        self.card_hidden = False
        heading = preset.heading or preset.label
        self.heading.set(heading if self.map_layout == "corner" else f"{LAYOUT_LABELS[self.map_layout]} · {heading}")
        first = preset.panels[0].conditions
        info = ["Aynı başlangıç, rota ve koridor"]
        if first.rig is not None and all(panel.conditions.rig == first.rig for panel in preset.panels):
            info.append(f"Sensör: {RIG_LABELS[first.rig]}")
        if first.payload_kg is not None:
            info.append(f"Batarya {first.battery_wh * 1000:g} mWh")
            info.append("Mavi: hareket, sarı: sensör ve işlemci")
        self.run_info.set("    ·    ".join(info))
        self.run_info_label.configure(fg=MUTED)
        for item in (self.edit_button, *self.page_buttons.values()):
            item.configure(bg=CONTROL)
        for position, item in enumerate(self.preset_buttons):
            item.configure(bg=SELECTED if position == index else CONTROL)
        for item in (*self.legend_labels, self.previous_label, self.energy_label, self.energy_track,
                     self.energy_note):
            item.pack_forget()
        self.update_controls()
        self.draw()
        self.root.focus_set()

    def toggle(self):
        if self.finished() or self.page is not None:
            return
        self.playing = not self.playing
        self.update_controls()
        self.draw()

    def reset(self, sim=None):
        if sim is None:
            sim = self.conditions.create() if self.presets else self.make_sim()
        # Only finished runs leave a trail; an interrupted run has no outcome to compare.
        if (self.race is None and getattr(self, "sim", None) is not None and self.sim.done
                and len(self.samples) > 1):
            self.previous_run = self.run_summary()
        self.race = None
        self.eyes = {}
        self.sim = sim
        self.scenario = self.sim.scenario
        # Compare like with like: a trail from another drive type would only add noise.
        if self.previous_run is not None and self.previous_run["drive"] is not type(sim.drive):
            self.previous_run = None
        self.page = None
        self.card_hidden = False
        for item in getattr(self, "page_buttons", {}).values():
            item.configure(bg=CONTROL)
        self.samples = [self.sim.sample()]
        self.playing = not self.presets
        title = f"Yük taşıma · {DRIVE_LABELS[type(self.sim.drive)]}"
        if self.scenario.name in LAYOUT_LABELS and self.scenario.name != "corner":
            title = f"{LAYOUT_LABELS[self.scenario.name]} · {title}"
        if self.scenario.corridor_width is not None:
            corridor = f"{self.scenario.corridor_width:.2f}".replace(".", ",")
            title += f" · {corridor} m"
        if self.sim.sensors:
            names = tuple(sensor.name for sensor in self.sim.sensors)
            rig = next((key for key, value in RIGS.items() if tuple(s.name for s in value) == names), None)
            title += f" · {RIG_LABELS.get(rig, 'Sensörler')}"
        self.heading.set(title)
        self.legend_labels[1].configure(fg=DRIVE_COLORS[type(self.sim.drive)])
        if self.presets:
            self.edit_button.configure(bg=SELECTED if self.selected is None else CONTROL)
            description = []
            if self.sim.energy is not None:
                description.append(f"Yük {self.sim.energy.payload_kg:g} kg")
                description.append(f"Batarya {self.sim.energy.battery_wh * 1000:g} mWh")
            obstacle = self.scenario.timed_obstacle
            if obstacle is not None:
                x1, y1, x2, y2 = obstacle.bounds
                description.append(f"Engel {(x1+x2)/2:g} / {(y1+y2)/2:g} m · {obstacle.appears_at:g} s"
                                   + (" · hareketli" if obstacle.moving else ""))
            changes = self.assumption_changes()
            if changes:
                description.append("Rapor dışı varsayım: " + ", ".join(changes))
            self.run_info.set("    ·    ".join(description).replace(".", ",") if description else "Zamanlı engel ve enerji bütçesi kapalı")
            self.run_info_label.configure(fg=LOAD if changes else MUTED)
        for index, item in enumerate(self.preset_buttons):
            item.configure(bg=SELECTED if index == self.selected else CONTROL)
        legend_count = 3 + 2 * bool(self.sim.sensors) + (self.scenario.timed_obstacle is not None)
        for index, item in enumerate(self.legend_labels):
            if index < legend_count:
                item.pack(side="left", padx=(0, 12))
            else:
                item.pack_forget()
        if self.previous_run is not None:
            self.previous_label.configure(text=self.previous_run["label"],
                                          fg=blend(self.previous_run["color"], amount=0.8))
            self.previous_label.pack(side="right")
        else:
            self.previous_label.pack_forget()
        if self.sim.energy is not None:
            note = (
                f"Simülasyon tahmini   ·   Hareket: {self.sim.energy.idle_w:g} W taban, yüke, yola ve manevraya bağlı tüketim"
                f"   ·   Sensör: {self.sim.sensor_power_w:g} W, işlemci: {self.sim.compute_power_w:g} W × süre"
                f"   ·   Kütle {self.sim.energy.mass_kg(self.sim.energy.payload_kg):g} kg yükle"
            )
            self.energy_note.configure(text=note.replace(".", ","))
            self.energy_label.pack(anchor="w")
            self.energy_note.pack(anchor="w")
        else:
            self.energy_label.pack_forget()
            self.energy_track.pack_forget()
            self.energy_note.pack_forget()
        self.update_controls()
        self.draw()

    def assumption_changes(self):
        return self.conditions.assumption_changes() if self.conditions is not None else []

    def clear_previous(self):
        self.previous_run = None
        if self.page is None:
            self.previous_label.pack_forget()
            self.draw()

    def run_title(self):
        title = DRIVE_LABELS[type(self.sim.drive)]
        if self.scenario.corridor_width is not None:
            title += f" · {self.scenario.corridor_width:.2f} m".replace(".", ",")
        if self.sim.energy is not None:
            title += f" · {self.sim.energy.payload_kg:g} kg".replace(".", ",")
        return title

    def run_summary(self):
        outcome = "teslim" if self.sim.status == "delivered" else "durdu"
        time = f"{self.sim.time:.2f}".replace(".", ",")
        return {
            "path": [(row["x_m"], row["y_m"]) for row in self.samples],
            "color": DRIVE_COLORS[type(self.sim.drive)],
            "drive": type(self.sim.drive),
            "label": f"– –  Önceki: {self.run_title()} · {outcome} {time} s",
            "marker": f"Önceki · {outcome} {time} s",
        }

    def update_controls(self):
        label = "Duraklat" if self.playing else ("Başlat" if not self.sim.steps else "Devam et")
        disabled = self.finished() or self.page is not None
        self.play_button.configure(state="disabled" if disabled else "normal", text=label)

    def tick(self):
        self.blink += 1
        if self.playing and self.race is not None:
            for _ in range(self.steps_per_tick):
                for run in self.race:
                    if not run["sim"].done:
                        run["sim"].step()
                        run["samples"].append(run["sim"].sample())
                        self.observe(run["sim"])
            if self.finished():
                self.playing = False
                self.update_controls()
            self.draw()
        elif self.playing:
            if not self.sim.done:
                for _ in range(self.steps_per_tick):
                    if not self.sim.done:
                        self.sim.step()
                        self.samples.append(self.sim.sample())
                        self.observe(self.sim)
                self.draw()
            if self.sim.done:
                self.playing = False
                self.update_controls()
                self.report(self.sim, self.samples)
        elif self.page is None and any(sim.status == "collision" for sim in self.current_sims()):
            # Pulse the contact marker about twice a second.
            if self.blink % max(1, round(0.25 / DT)) == 0:
                self.draw()
        self.root.after(self.delay_ms, self.tick)

    def point(self, x, y):
        return self.map_x + x * self.scale, self.map_y + (self.scenario.height - y) * self.scale

    def station(self, position, label, color):
        if self.realistic:
            return  # Painted on the floor of the backdrop.
        x, y = self.point(*position)
        radius = max(6, 0.23 * self.scale)
        self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius, outline=color, width=2, dash=(3, 4))
        if label:
            self.canvas.create_text(x, y-radius-12, text=label, fill=TEXT, font=self.fonts["label"])

    def layout(self, available_width, available_height):
        width, height = self.scenario.width, self.scenario.height
        self.scale = max(1, min((available_width - 2 * MARGIN) / width, (available_height - 2 * MARGIN) / height))
        self.map_x = (available_width - width * self.scale) / 2
        self.map_y = (available_height - height * self.scale) / 2

    def draw_map(self, axes=True, corridor_label=True, blind=True):
        """Floor, grid, walls and corridor width at the current map origin and scale."""
        canvas = self.canvas
        width, height = self.scenario.width, self.scenario.height
        if self.realistic:
            left, top = self.point(0, height)
            canvas.create_image(left, top, image=self.photos.backdrop(self.scenario, self.scale), anchor="nw")
            canvas.create_rectangle(left, top, *self.point(width, 0), outline="#0a1016", width=2)
        else:
            canvas.create_rectangle(*self.point(0, height), *self.point(width, 0), fill="#111e28", outline=MUTED)
            for x in range(1, int(width)):
                canvas.create_line(*self.point(x, 0), *self.point(x, height), fill="#263844")
            for y in range(1, int(height)):
                canvas.create_line(*self.point(0, y), *self.point(width, y), fill="#263844")
        if axes and self.presets:
            for value in range(0, int(width) + 1, 2):
                x, y = self.point(value, 0)
                canvas.create_text(x, y+12, text=str(value), fill=MUTED, font=self.fonts["small"])
            for value in range(2, int(height) + 1, 2):
                x, y = self.point(0, value)
                canvas.create_text(x-13, y, text=str(value), fill=MUTED, font=self.fonts["small"])
        if blind and self.sim.scans and not self.realistic:
            pose = self.sim.pose
            reach = max(sensor.reach + sensor.offset for sensor in self.sim.sensors)
            # The disk shows nearby free space; walls and sensor fans cover it below.
            bounds = (*self.point(max(0, pose.x-reach), min(height, pose.y+reach)),
                      *self.point(min(width, pose.x+reach), max(0, pose.y-reach)))
            points = []
            for angle in range(0, 360, 5):
                direction = radians(angle)
                x, y = self.point(pose.x + reach * cos(direction), pose.y + reach * sin(direction))
                points.extend((max(bounds[0], min(bounds[2], x)), max(bounds[1], min(bounds[3], y))))
            canvas.create_polygon(*points, fill=BLIND, stipple="gray25", tags=("blind-region",))
        for x1, y1, x2, y2 in () if self.realistic else self.scenario.obstacles:
            left, top = self.point(x1, y2)
            right, bottom = self.point(x2, y1)
            canvas.create_rectangle(left, top, right, bottom, fill=WALL, outline="")
            sketch.hatch(canvas, left, top, right, bottom, max(9, 0.22 * self.scale), WALL_HATCH)
            canvas.create_rectangle(left, top, right, bottom, outline=WALL_EDGE, width=2)
            if self.scenario.name == "demo":
                canvas.create_text(*self.point((x1+x2)/2, (y1+y2)/2), text="Raf", fill=TEXT)
        if corridor_label and self.scenario.corridor_width is not None:
            corner_x, corner_y = self.scenario.route[1]
            half = self.scenario.corridor_width / 2
            x, top = self.point(corner_x - 2.0, corner_y + half)
            _, bottom = self.point(corner_x - 2.0, corner_y - half)
            canvas.create_line(x, top, x, bottom, fill=MUTED, width=1)
            for edge in (top, bottom):
                canvas.create_line(x-5, edge, x+5, edge, fill=MUTED, width=2)
            label = f"{self.scenario.corridor_width:.2f} m".replace(".", ",")
            text = canvas.create_text(x, top-11, text=label, fill=TEXT, font=self.fonts["label"],
                                      tags=("corridor-label",))
            if self.realistic:
                left, upper, right, lower = canvas.bbox(text)
                plate = canvas.create_rectangle(left-5, upper-1, right+5, lower+1, fill=BACKGROUND, outline="")
                canvas.tag_lower(plate, text)

    def draw_scans(self, sim):
        for reading in sim.scans:
            vertices = (reading.origin, *reading.endpoints)
            points = (self.point(*vertex) for vertex in vertices)
            self.canvas.create_polygon(*(coordinate for point in points for coordinate in point),
                                       fill=ROBOT if self.realistic else VISIBLE,
                                       stipple="gray25" if self.realistic else "",
                                       outline=LOAD if reading.sees_obstacle else ROBOT,
                                       tags=("sensor-fov",))
            ox, oy = self.point(*reading.origin)
            self.canvas.create_oval(ox-3, oy-3, ox+3, oy+3, fill=ROBOT, outline="")

    def draw_route(self):
        if self.realistic and self.scenario.corridor_width is not None:
            return  # The painted centre line is the route reference.
        start = self.scenario.start
        route_points = [self.point(start.x, start.y), *(self.point(*point) for point in self.scenario.route)]
        self.canvas.create_line(*(coordinate for point in route_points for coordinate in point),
                                fill="#7895a5", dash=(4, 6), width=2)

    def draw_trail(self, samples, color):
        if len(samples) > 1:
            trail = [coordinate for row in samples for coordinate in self.point(row["x_m"], row["y_m"])]
            if self.realistic:
                # Dark underlay keeps the light drive colours readable on concrete.
                self.canvas.create_line(*trail, fill=BACKGROUND, width=6, capstyle="round", joinstyle="round")
            self.canvas.create_line(*trail, fill=color, width=3, capstyle="round", joinstyle="round")

    def draw_robot(self, sim, samples):
        canvas = self.canvas
        color = DRIVE_COLORS[type(sim.drive)]
        pose = sim.pose
        x, y = self.point(pose.x, pose.y)
        radius = BODY_RADIUS * self.scale
        stopped = sim.status in {"collision", "blocked", "battery_depleted"}
        edge = OBSTACLE if stopped else color
        # Faint circle: the collision footprint the simulator actually checks.
        canvas.create_oval(x-radius, y-radius, x+radius, y+radius, outline=blend(edge, amount=0.7),
                           width=2, dash=(4, 3), tags=("footprint",))
        steering = samples[-1].get("steering_rad", 0.0) if samples else 0.0
        robot = sketch.RobotSketch(canvas, self.point, pose)
        if self.realistic:
            shift = 0.05 * self.scale
            body = 0.24 * self.scale
            canvas.create_oval(x-body+shift, y-body+shift, x+body+shift, y+body+shift, fill="#1b1d20",
                               stipple="gray50", outline="")
            robot.draw(sim.drive, color, edge, SHELL, steering, arrow=BACKGROUND, dome=edge)
        else:
            robot.draw(sim.drive, color, edge, BACKGROUND, steering)
        if isinstance(sim.drive, MecanumDrive) and len(samples) > 1 and not sim.done:
            prev_x, prev_y = self.point(samples[-2]["x_m"], samples[-2]["y_m"])
            dx, dy = x - prev_x, y - prev_y
            length = hypot(dx, dy)
            lateral = abs(dx * sin(pose.heading) + dy * cos(pose.heading))
            if length > 0 and lateral > 0.5 * length:
                ux, uy = dx / length, dy / length
                canvas.create_line(x+(radius+4)*ux, y+(radius+4)*uy,
                                   x+(radius+26)*ux, y+(radius+26)*uy,
                                   fill=color, width=3, arrow=tk.LAST)

    def draw_load(self, sim):
        pose = sim.pose
        if sim.status == "delivered":
            load_x, load_y = self.point(*self.scenario.delivery)
        elif sim.load_waiting:
            load_x, load_y = self.point(*self.scenario.pickup)
        else:
            load_x, load_y = self.point(
                pose.x - 0.10 * cos(pose.heading), pose.y - 0.10 * sin(pose.heading),
            )
        half = min(6 * self.dpi, 0.12 * self.scale)
        self.canvas.create_rectangle(load_x-half, load_y-half, load_x+half, load_y+half, fill=LOAD,
                                     outline=BACKGROUND)

    def top_left_block(self):
        """The wall block in the map's top-left corner, free for notes and the sensor map inset."""
        return next(((x1, y1, x2, y2) for x1, y1, x2, y2 in self.scenario.obstacles
                     if x1 == 0 and y2 == self.scenario.height), None)

    def toggle_view(self):
        self.realistic = not self.realistic
        self.update_view_labels()
        self.draw()

    def toggle_layout(self):
        layouts = list(LAYOUT_LABELS)
        self.map_layout = layouts[(layouts.index(self.map_layout) + 1) % len(layouts)]
        self.update_view_labels()
        if self.page is not None:
            return
        self.conditions = self.conditions.on_layout(self.map_layout)
        if self.race is not None:
            self.start_comparison(self.race_index)
        else:
            self.previous_run = None
            self.reset()

    def toggle_eye(self):
        if not self.realistic:
            return  # The inset belongs to the realistic view.
        self.show_eye = not self.show_eye
        self.update_view_labels()
        self.draw()

    def update_view_labels(self):
        if getattr(self, "eye_button", None) is not None:
            self.eye_button.configure(text="Robotun gözü: Açık" if self.show_eye else "Robotun gözü: Kapalı",
                                      state="normal" if self.realistic else "disabled",
                                      bg=SELECTED if self.show_eye and self.realistic else CONTROL)
        if getattr(self, "map_button", None) is not None:
            self.map_button.configure(text=f"Harita: {LAYOUT_LABELS[self.map_layout]}")
        if self.view_button is not None:
            self.view_button.configure(text="Görünüm: Gerçekçi" if self.realistic else "Görünüm: Şema")
        if self.legend_labels:
            if not self.realistic:
                mark, label, color = "▧", "Kör bölge", "#e2a682"
            elif self.show_eye:
                mark, label, color = "▦", "Robotun gözü (sol üst)", MUTED
            else:
                mark, label, color = "▦", "Robotun gözü kapalı (E)", MUTED
            self.legend_labels[4].configure(text=f"{mark}  {label}", fg=color)

    def observe(self, sim):
        """Add the latest rays to this run's sensor map."""
        if not scene.AVAILABLE or not sim.scans:
            return
        eye = self.eyes.get(id(sim))
        if eye is None:
            eye = self.eyes[id(sim)] = scene.SensorMap(sim.scenario)
        eye.observe(sim.scans)

    def draw_timed_obstacle(self, sim):
        x1, y1, x2, y2 = sim.active_obstacle
        left, top = self.point(x1, y2)
        right, bottom = self.point(x2, y1)
        outline = LOAD if sim.detecting_sensors else TEXT
        obstacle = sim.scenario.timed_obstacle
        moving = obstacle.moving
        if not self.realistic:
            self.canvas.create_rectangle(left, top, right, bottom, fill=OBSTACLE, outline=outline, width=2,
                                         tags=("timed-obstacle",))
        else:
            # A dropped carton, or a yellow cart when it is cross traffic; both cast a shadow.
            shift = 0.05 * self.scale
            self.canvas.create_rectangle(left+shift, top+shift, right+shift, bottom+shift, fill="#1b1d20",
                                         stipple="gray50", outline="", tags=("timed-obstacle",))
            self.canvas.create_rectangle(left, top, right, bottom, fill=CART if moving else CARTON,
                                         outline=outline, width=2, tags=("timed-obstacle",))
            if moving:
                inset = (right - left) * 0.22
                self.canvas.create_rectangle(left+inset, top+inset, right-inset, bottom-inset, fill="#2b3036",
                                             outline="", tags=("timed-obstacle",))
            else:
                self.canvas.create_line(left, top, right, bottom, fill="#e6d2a8", width=2,
                                        tags=("timed-obstacle",))
        still_moving = moving and sim.time < obstacle.appears_at + obstacle.travel_s
        if still_moving:
            # Arrow ahead of the obstacle in its direction of travel.
            vx, vy = obstacle.velocity
            length = hypot(vx, vy)
            ux, uy = vx / length, -vy / length
            cx, cy = (left + right) / 2, (top + bottom) / 2
            reach = (right - left) / 2 + 4
            self.canvas.create_line(cx + ux * reach, cy + uy * reach, cx + ux * (reach + 0.45 * self.scale),
                                    cy + uy * (reach + 0.45 * self.scale), fill=OBSTACLE, width=3,
                                    arrow=tk.LAST, tags=("timed-obstacle",))

    def draw_eye(self, sim, samples):
        """What the robot knows: its sensor map, drawn in the empty top-left wall block."""
        eye = self.eyes.get(id(sim))
        block = self.top_left_block()
        if not (self.realistic and self.show_eye) or eye is None or block is None:
            return
        canvas = self.canvas
        width, height = self.scenario.width, self.scenario.height
        x1, y1, x2, y2 = block
        left, top = self.point(x1, y2)
        right, bottom = self.point(x2, y1)
        pad = max(5, 0.10 * self.scale)
        caption = self.fonts["small"]
        line = caption.metrics("linespace")
        eye_scale = min((right - left - 2 * pad) / width, (bottom - top - 3 * pad - line) / height)
        if eye_scale * width < 110:
            return
        eye_x, eye_y = left + pad, top + 2 * pad + line
        canvas.create_rectangle(left + pad / 2, top + pad / 2, eye_x + width * eye_scale + pad / 2,
                                eye_y + height * eye_scale + pad / 2, fill=EYE_FRAME, outline="#3a4148",
                                tags=("eye",))
        title = "Robotun gözü · yalnız sensör verisi"
        if caption.measure(title) > width * eye_scale:
            title = "Robotun gözü"
        canvas.create_text(eye_x, top + pad, text=title, anchor="nw", fill=TEXT, font=caption, tags=("eye",))
        photo = scene.ImageTk.PhotoImage(eye.image(width * eye_scale, height * eye_scale))
        self.frame_images.append(photo)
        canvas.create_image(eye_x, eye_y, image=photo, anchor="nw", tags=("eye",))
        saved = self.map_x, self.map_y, self.scale
        self.map_x, self.map_y, self.scale = eye_x, eye_y, eye_scale
        try:
            start = self.scenario.start
            plan = [self.point(start.x, start.y), *(self.point(*point) for point in self.scenario.route)]
            canvas.create_line(*(c for point in plan for c in point), fill=EYE_PLAN, width=1, tags=("eye",))
            if len(samples) > 1:
                trail = (self.point(row["x_m"], row["y_m"]) for row in samples)
                canvas.create_line(*(c for point in trail for c in point), fill=EYE_TRAIL, width=2, tags=("eye",))
            for reading in sim.scans:
                for point in reading.endpoints[::3]:
                    x, y = self.point(*point)
                    canvas.create_rectangle(x-1, y-1, x+1, y+1, fill=EYE_SCAN, outline="", tags=("eye",))
            robot = sketch.RobotSketch(canvas, self.point, sim.pose)
            canvas.create_polygon(*robot.part(0.0, 0.0, 0.46, 0.38), fill=EYE_ROBOT, outline="#3a1414",
                                  tags=("eye",))
        finally:
            self.map_x, self.map_y, self.scale = saved
        canvas.tag_raise("contact")

    def lesson(self):
        if self.selected is None or not self.sim.done or self.card_hidden:
            return ""
        return self.preset_lesson(self.presets[self.selected])

    def preset_lesson(self, preset):
        """The takeaway written for the map the preset is shown on."""
        return preset.lesson_for(self.map_layout)

    def draw_lesson(self, text):
        """'Ne görüyoruz?' box in the empty wall block at the top-left of the map."""
        block = self.top_left_block()
        if block is None:
            return
        x1, y1, x2, y2 = block
        left, top = self.point(x1 + 0.25, y2 - 0.25)
        right, bottom = self.point(x2 - 0.25, y1 + 0.25)
        pad = 14
        canvas = self.canvas
        title = canvas.create_text(left + pad, top + pad, text="Ne görüyoruz?", fill=LOAD, anchor="nw",
                                   font=self.fonts["section"], tags=("lesson",))
        title_bottom = canvas.bbox(title)[3]
        body = canvas.create_text(left + pad, title_bottom + 6, text=text, fill=TEXT, anchor="nw",
                                  width=right - left - 2 * pad, font=self.fonts["card_body"], tags=("lesson",))
        box_bottom = min(bottom, canvas.bbox(body)[3] + pad)
        frame = canvas.create_rectangle(left, top, right, box_bottom, fill=BACKGROUND, outline=LOAD, width=2,
                                        tags=("lesson",))
        canvas.tag_lower(frame, title)

    @staticmethod
    def hit_by_obstacle(sim):
        """True when a collision is with the timed obstacle rather than a wall."""
        if sim.status != "collision" or sim.active_obstacle is None:
            return False
        x1, y1, x2, y2 = sim.active_obstacle
        pose = sim.pose
        gap = hypot(pose.x - min(max(pose.x, x1), x2), pose.y - min(max(pose.y, y1), y2))
        return gap <= BODY_RADIUS + 0.05

    def race_result(self, run):
        """Result line under one comparison panel and its colour."""
        sim = run["sim"]
        parts = [f"{sim.time:.2f} s"]
        if sim.waited:
            parts.append(f"{sim.waited:.2f} s bekledi")
        if sim.trips > 1:
            parts.insert(0, f"{sim.deliveries}/{sim.trips}")
        elif sim.energy is not None:
            readings = sim.energy.measurements()
            used = readings["motion_wh"] + readings["sensor_wh"] + readings["compute_wh"]
            parts.append(f"{used * 1000:.2f} mWh")
        figures = "  ·  ".join(parts).replace(".", ",")
        if not sim.done:
            if sim.status == "yielding":
                return "Yol veriyor", figures, LOAD
            if sim.trips > 1:
                if sim.carrying:
                    return f"{sim.deliveries + 1}. yük yolda", figures, MUTED
                if sim.deliveries:
                    reversing = run["samples"][-1].get("speed_m_s", 0) < 0
                    return ("Geri sürüyor" if reversing else "Boş dönüyor"), figures, LOAD
                return "Yüke gidiyor", figures, MUTED
            return "Yolda", figures, MUTED
        if sim.trips > 1:
            # Task density: more deliveries first, then the shorter time.
            better = sum((other["sim"].deliveries, -other["sim"].time) > (sim.deliveries, -sim.time)
                         for other in self.race)
            headline = {"needs_rear_sensor": "✗ Geri gidemedi",
                        "collision": "✗ Engel çarptı" if self.hit_by_obstacle(sim) else "✗ Köşeye sığmadı"}.get(
                sim.status, "Batarya bitti" if sim.status == "battery_depleted" else "✓ Tamam")
            return f"{better + 1}.  {headline}", figures, ROBOT if sim.status == "delivered" else OBSTACLE
        if sim.status == "delivered":
            # All runs step together, so a finished run's place is final.
            rank = 1 + sum(other["sim"].status == "delivered" and other["sim"].time < sim.time
                           for other in self.race)
            return f"{rank}.  ✓ Teslim", figures, ROBOT
        title = {"collision": "✗ Engel çarptı" if self.hit_by_obstacle(sim) else "✗ Köşeye sığmadı",
                 "battery_depleted": "✗ Batarya bitti",
                 "needs_rear_sensor": "✗ Geri gidemedi"}.get(
            sim.status, STATUSES[sim.status])
        return title, figures, OBSTACLE

    @staticmethod
    def race_return_time(run):
        """Time from the first delivery to the next pickup, updated during the return."""
        samples, sim = run["samples"], run["sim"]
        if not sim.deliveries:
            return "Boş dönüş —"
        start = next(row["time_s"] for row in samples if row["deliveries"] == 1 and row["event"] == "delivery")
        end = next((row["time_s"] for row in samples if row["deliveries"] == 1 and row["event"] == "pickup"), None)
        if end is None and sim.done:
            return "Boş dönüş yarım kaldı"
        duration = (sim.time if end is None else end) - start
        return f"Boş dönüş {duration:.2f} s".replace(".", ",")

    def draw_panel_battery(self, sim, center_x, y, width):
        """Battery bar under a comparison panel: motion and sensor energy spent, then what is left."""
        readings = sim.energy.measurements()
        capacity = sim.energy.battery_wh
        fraction = readings["battery_remaining_wh"] / capacity if capacity else 0
        height = max(6, round(0.14 * self.scale))
        left, right = center_x - width / 2, center_x + width / 2
        color = ROBOT if fraction > 0.5 else LOAD if fraction > 0.2 else OBSTACLE
        self.canvas.create_rectangle(left, y, right, y + height, fill=CONTROL, outline="")
        x = left
        sensing = readings["sensor_wh"] + readings["compute_wh"]
        for spent, fill in ((readings["motion_wh"], SPENT_MOTION), (sensing, SPENT_SENSOR)):
            share = min(1.0, spent / capacity) if capacity else 0
            if share > 0:
                self.canvas.create_rectangle(x, y, min(right, x + width * share), y + height,
                                             fill=fill, outline="")
                x += width * share
        percent = "<%1" if 0 < fraction < 0.01 else f"%{fraction * 100:.0f}"
        self.canvas.create_text(right + 8, y + height / 2, text=percent, anchor="w",
                                fill=color, font=self.fonts["small"])

    def draw_race(self, available_width, available_height):
        canvas = self.canvas
        canvas.delete("all")
        fonts = self.fonts
        head = fonts["page_head"].metrics("linespace")
        foot = fonts["card_body"].metrics("linespace") + fonts["status"].metrics("linespace") + 2
        show_return = self.sim.trips > 1
        return_line = fonts["small"].metrics("linespace") + 2 if show_return else 0
        energy = any(run["sim"].energy is not None for run in self.race)
        bar = max(6, round(0.14 * 40)) + 12 if energy else 0
        lesson_lines = 2 * fonts["card_body"].metrics("linespace")
        gap = 22
        count = len(self.race)
        width, height = self.scenario.width, self.scenario.height
        panel_width = (available_width - gap * (count + 1)) / count
        usable_height = available_height - 2 * gap - head - foot - return_line - bar - lesson_lines - 40
        self.scale = max(1, min(panel_width / width, usable_height / height))
        map_width, map_height = width * self.scale, height * self.scale
        block = head + 8 + map_height + 10 + foot + return_line + bar + 18 + lesson_lines
        top = max(gap / 2, (available_height - block) / 2)
        first_x = (available_width - count * map_width - (count - 1) * gap) / 2
        for index, run in enumerate(self.race):
            sim, samples = run["sim"], run["samples"]
            color = DRIVE_COLORS[type(sim.drive)]
            self.map_x = first_x + index * (map_width + gap)
            self.map_y = top + head + 8
            center = self.map_x + map_width / 2
            canvas.create_text(center, top, text=run["title"], fill=color, font=fonts["page_head"], anchor="n")
            self.draw_map(axes=False, corridor_label=False, blind=False)
            self.draw_scans(sim)
            if sim.active_obstacle is not None:
                self.draw_timed_obstacle(sim)
            self.draw_route()
            self.draw_trail(samples, color)
            self.station(self.scenario.pickup, None, LOAD)
            self.station(self.scenario.delivery, None, ROBOT)
            self.draw_robot(sim, samples)
            if sim.status == "collision":
                self.draw_contact(sim)
            self.draw_load(sim)
            self.draw_eye(sim, samples)
            headline, figures, text_color = self.race_result(run)
            result_y = self.map_y + map_height + 10
            canvas.create_text(center, result_y, text=headline, fill=text_color, font=fonts["card_body"],
                               anchor="n", tags=("race-result",))
            canvas.create_text(center, result_y + fonts["card_body"].metrics("linespace") + 2, text=figures,
                               fill=TEXT if sim.done else MUTED, font=fonts["status"], anchor="n",
                               tags=("race-result",))
            if show_return:
                canvas.create_text(center, result_y + foot + 2, text=self.race_return_time(run), fill=LOAD,
                                   font=fonts["small"], anchor="n", tags=("race-return",))
            if sim.energy is not None:
                self.draw_panel_battery(sim, center - 14, result_y + foot + return_line + 8,
                                        min(map_width * 0.6, 220))
        done = self.finished()
        lesson = self.preset_lesson(self.presets[self.race_index])
        if done and lesson:
            canvas.create_text(available_width / 2, top + block - lesson_lines, text=f"Ne görüyoruz?  {lesson}",
                               fill=LOAD, font=fonts["card_body"], anchor="n", justify="center",
                               width=min(available_width - 2 * gap, 1100 * self.font_scale * self.dpi),
                               tags=("lesson",))
        sims = self.current_sims()
        if done and self.sim.trips > 1:
            completed = [run for run in self.race if run["sim"].status == "delivered"]
            if completed:
                best = min(completed, key=lambda run: run["sim"].time)
                lead = "İki teslimatı en hızlı bitiren" if len(completed) > 1 else "İki teslimatı tamamlayan"
                self.status.set(f"{lead}: {best['title']} · {best['sim'].time:.2f} s".replace(".", ","))
            else:
                self.status.set(f"Tamamlanan en yüksek teslimat sayısı: {max(sim.deliveries for sim in sims)}")
            self.status_label.configure(fg=ROBOT if completed else MUTED)
        elif done:
            ranked = sorted((run for run in self.race if run["sim"].status == "delivered"),
                            key=lambda run: run["sim"].time)
            parts = []
            if ranked:
                best = ranked[0]
                lead = "En hızlı" if len(ranked) > 1 else "Yalnız teslim eden"
                parts.append(f"{lead}: {best['title']} {best['sim'].time:.2f} s".replace(".", ","))
            parts.extend(f"{run['title']} teslim edemedi" for run in self.race
                         if run["sim"].status != "delivered")
            self.status.set("    ·    ".join(parts))
            self.status_label.configure(fg=ROBOT if ranked else OBSTACLE)
        else:
            self.status.set("Başlatmaya hazır" if not self.sim.steps and not self.playing
                            else "Robotlar aynı anda yolda")
            self.status_label.configure(fg=MUTED)
        elapsed = max(sim.time for sim in sims)
        self.metrics.set(f"{elapsed:.2f} s".replace(".", ","))

    def draw(self):
        canvas = self.canvas
        available_width = canvas.winfo_width() if canvas.winfo_ismapped() else int(canvas.cget("width"))
        available_height = canvas.winfo_height() if canvas.winfo_ismapped() else int(canvas.cget("height"))
        self.frame_images = []
        if self.page is not None:
            getattr(pages, f"draw_{self.page}")(self, available_width, available_height)
            return
        if self.race is not None:
            self.draw_race(available_width, available_height)
            return
        self.layout(available_width, available_height)
        color = DRIVE_COLORS[type(self.sim.drive)]
        canvas.delete("all")
        self.draw_map()

        self.draw_scans(self.sim)
        if self.sim.active_obstacle is not None:
            self.draw_timed_obstacle(self.sim)

        self.draw_route()
        if self.previous_run is not None:
            ghost = blend(self.previous_run["color"])
            path = [self.point(*point) for point in self.previous_run["path"]]
            canvas.create_line(*(coordinate for point in path for coordinate in point),
                               fill=ghost, width=3, dash=(8, 5), capstyle="round", tags=("previous-run",))
            end_x, end_y = path[-1]
            radius = BODY_RADIUS * self.scale
            canvas.create_oval(end_x-radius, end_y-radius, end_x+radius, end_y+radius,
                               outline=ghost, width=2, dash=(4, 3), tags=("previous-run",))
            self.draw_previous_marker(end_x, end_y, radius, ghost)
        self.draw_trail(self.samples, color)
        self.station(self.scenario.pickup, "Yük alma", LOAD)
        self.station(self.scenario.delivery, "Teslimat", ROBOT)
        self.draw_robot(self.sim, self.samples)

        if self.sim.status == "collision":
            self.draw_contact(self.sim)
        # The timed obstacle is the point of the sensor scenes; keep it above trail labels.
        canvas.tag_raise("timed-obstacle")
        self.draw_load(self.sim)

        status = STATUSES[self.sim.status]
        if self.sim.first_detection is not None:
            names = ", ".join(SENSOR_LABELS[key] for key in self.sim.detecting_sensors)
            detected_at = f"{self.sim.first_detection:.2f}".replace(".", ",")
            status += f" · {detected_at} s ({names})"
            if self.sim.waited and self.sim.status != "yielding":
                status += f" · {self.sim.waited:.2f} s yol verdi".replace(".", ",")
        elif self.sim.active_obstacle is not None and self.sim.sensors:
            status += " · Engel henüz algılanmadı"
        elif self.presets and not self.sim.steps and not self.playing and not self.sim.done:
            status = "Başlatmaya hazır"
        self.status.set(status)
        status_color = {
            "delivered": ROBOT, "obstacle_detected": LOAD, "yielding": LOAD,
            "collision": OBSTACLE, "battery_depleted": OBSTACLE, "blocked": OBSTACLE,
            "needs_rear_sensor": OBSTACLE,
        }.get(self.sim.status, MUTED)
        self.status_label.configure(fg=status_color)
        self.metrics.set(f"{self.sim.time:.2f} s    ·    {self.sim.distance:.2f} m".replace(".", ","))
        if self.sim.energy is not None:
            energy = self.sim.energy
            readings = energy.measurements()
            self.energy_metrics.set(
                f"Taşınan {self.sim.carried_load_kg:g} / {energy.payload_kg:g} kg    ·    "
                f"Hareket {readings['motion_wh'] * 1000:.2f} mWh    ·    "
                f"Sensör {readings['sensor_wh'] * 1000:.2f} mWh    ·    "
                f"İşlemci {readings['compute_wh'] * 1000:.2f} mWh    ·    "
                f"Kalan {readings['battery_remaining_wh'] * 1000:.2f} mWh".replace(".", ",")
            )
            fraction = readings["battery_remaining_wh"] / energy.battery_wh if energy.battery_wh else 0
            right, top = self.point(self.scenario.width, self.scenario.height)
            remaining = f"{readings['battery_remaining_wh'] * 1000:.2f} / {energy.battery_wh * 1000:g} mWh kalan"
            sketch.battery(canvas, right - 14, top + 14, fraction, remaining.replace(".", ","),
                           self.fonts, self.palette)
        lesson = self.lesson()
        if lesson:
            self.draw_lesson(lesson)
        else:
            self.draw_eye(self.sim, self.samples)
        if self.sim.done and not self.card_hidden:
            self.draw_result_card()

def enable_dpi_awareness():
    """Let Tk draw at the display's real resolution instead of being upscaled by Windows."""
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass


def show(report, make_sim=Simulation, presets=()):
    enable_dpi_awareness()
    root = tk.Tk()
    DemoView(root, report, make_sim, presets=presets)
    root.mainloop()


class ConditionsDialog:
    def __init__(self, root, conditions):
        self.window = window = tk.Toplevel(root, name="conditions")
        self.result = None
        self.battery_wh = conditions.battery_wh
        window.title("Koşulları değiştir")
        window.configure(bg=BACKGROUND)
        window.transient(root)
        window.resizable(False, False)
        form = tk.Frame(window, bg=BACKGROUND, padx=20, pady=15)
        form.pack(fill="both", expand=True)
        tk.Label(form, text="Deney koşulları", bg=BACKGROUND, fg=TEXT,
                 font=("Segoe UI", 16, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))

        self.drives = {label: drive for drive, label in DRIVE_LABELS.items()}
        self.layouts = {"Kapalı": None, **{label: key for key, label in RIG_LABELS.items()}}
        self.drive = self.choice(form, 1, "Sürüş modeli", tuple(self.drives), DRIVE_LABELS[conditions.drive])
        self.maps = {label: key for key, label in LAYOUT_LABELS.items()}
        self.map = self.choice(form, 2, "Harita", tuple(self.maps), LAYOUT_LABELS[conditions.layout])
        self.map.bind("<<ComboboxSelected>>", lambda _: self.move_default_obstacle())
        self.layout_key = conditions.layout
        self.width = self.field(form, 3, "Koridor genişliği (m)", conditions.width)
        self.rig = self.choice(form, 4, "Sensör düzeni", tuple(self.layouts), RIG_LABELS.get(conditions.rig, "Kapalı"))

        self.use_energy = self.checkbox(form, 5, "Yük ve batarya modelini kullan", conditions.payload_kg is not None)
        self.payload = self.field(form, 6, "Yük (kg)", conditions.payload_kg or 0)
        self.battery = self.field(form, 7, "Kullanılabilir batarya (mWh)", conditions.battery_wh * 1000)

        # Report assumptions, folded away unless someone already changed them.
        self.advanced_open = bool(conditions.assumption_changes())
        self.advanced_toggle = tk.Label(form, bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 10), cursor="hand2")
        self.advanced_toggle.grid(row=8, column=0, columnspan=2, sticky="w", pady=(6, 0))
        self.advanced_toggle.bind("<Button-1>", lambda _: self.toggle_advanced())
        self.idle_w = self.field(form, 9, "Taban güç (W)", conditions.idle_w)
        self.sensor_w = self.field(form, 10, "Sensör başına güç (W)", conditions.sensor_w)
        self.advanced_hint = tk.Label(
            form, text=(f"Rapor varsayımı: taban {DRIVE_IDLE_W:g} W, "
                        f"sensör başına {DEFAULT_SENSOR_W:g} W".replace(".", ",")
                        + ". Farklı değerle çıkan sonuç raporla doğrudan karşılaştırılamaz."),
            bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 9), justify="left", wraplength=410)
        self.advanced_hint.grid(row=11, column=0, columnspan=2, sticky="w", pady=(3, 0))

        obstacle = conditions.obstacle or DEFAULT_OBSTACLES[conditions.layout]
        x1, y1, x2, y2 = obstacle.bounds
        self.use_obstacle = self.checkbox(form, 12, "Zamanlı engel ekle", conditions.obstacle is not None)
        self.appears_at = self.field(form, 13, "Görünme zamanı (s)", obstacle.appears_at)
        self.obstacle_x = self.field(form, 14, "Engel merkezi X (m)", (x1+x2)/2)
        self.obstacle_y = self.field(form, 15, "Engel merkezi Y (m)", (y1+y2)/2)
        tk.Label(form, text="X soldan, Y alttan ölçülür. Engel 0,30 × 0,30 m. T-kavşakta varsayılan engel\n"
                 "sağ koldan 0,5 m/s ile kavşağın ortasına ilerler; yerini değiştirirseniz sabit durur.",
                 justify="left", bg=BACKGROUND, fg=MUTED,
                 font=("Segoe UI", 9)).grid(row=16, column=0, columnspan=2, sticky="w", pady=(3, 0))

        self.error = tk.StringVar()
        tk.Label(form, textvariable=self.error, bg=BACKGROUND, fg=OBSTACLE, font=("Segoe UI", 10),
                 justify="left", wraplength=410).grid(row=17, column=0, columnspan=2, sticky="w", pady=(8, 0))
        buttons = tk.Frame(form, bg=BACKGROUND)
        buttons.grid(row=18, column=0, columnspan=2, sticky="e", pady=(8, 0))
        DemoView.button(buttons, "Vazgeç", window.destroy).pack(side="left", padx=(0, 8))
        self.apply_button = DemoView.button(buttons, "Uygula", self.apply)
        self.apply_button.configure(bg=SELECTED)
        self.apply_button.pack(side="left")

        self.sync_fields()
        self.show_advanced()
        window.bind("<Escape>", lambda _: window.destroy())
        window.bind("<Return>", lambda _: self.apply())
        window.update_idletasks()
        x = root.winfo_rootx() + max(0, (root.winfo_width() - window.winfo_reqwidth()) // 2)
        y = root.winfo_rooty() + max(0, (root.winfo_height() - window.winfo_reqheight()) // 2)
        window.geometry(f"+{x}+{y}")
        window.wait_visibility()
        window.grab_set()
        self.width.focus_set()
        self.width.select_range(0, "end")

    @staticmethod
    def label(parent, row, text):
        widget = tk.Label(parent, text=text, bg=BACKGROUND, fg=TEXT, font=("Segoe UI", 10), anchor="w")
        widget.grid(row=row, column=0, sticky="w", pady=3, padx=(0, 12))
        return widget

    def toggle_advanced(self):
        self.advanced_open = not self.advanced_open
        self.show_advanced()

    def show_advanced(self):
        arrow = "▾" if self.advanced_open else "▸"
        self.advanced_toggle.configure(text=f"{arrow} Gelişmiş enerji varsayımları")
        for widget in (self.idle_w, self.idle_w.label, self.sensor_w, self.sensor_w.label, self.advanced_hint):
            if self.advanced_open:
                widget.grid()
            else:
                widget.grid_remove()

    def field(self, parent, row, label, value):
        label_widget = self.label(parent, row, label)
        entry = tk.Entry(parent, bg=CONTROL, fg=TEXT, disabledbackground=SIDEBAR, disabledforeground=MUTED,
                         insertbackground=TEXT, relief="flat", font=("Segoe UI", 11), width=20)
        entry.insert(0, f"{value:g}".replace(".", ","))
        entry.grid(row=row, column=1, sticky="ew", pady=3, ipady=3)
        entry.label = label_widget
        return entry

    def choice(self, parent, row, label, options, value):
        self.label(parent, row, label)
        combo = ttk.Combobox(parent, state="readonly", values=options, width=18, font=("Segoe UI", 10))
        combo.set(value)
        combo.grid(row=row, column=1, sticky="ew", pady=3)
        return combo

    def checkbox(self, parent, row, text, checked):
        value = tk.BooleanVar(master=self.window, value=checked)
        tk.Checkbutton(parent, text=text, variable=value, command=self.sync_fields, bg=BACKGROUND, fg=TEXT,
                       activebackground=BACKGROUND, activeforeground=TEXT, selectcolor=CONTROL,
                       font=("Segoe UI", 10, "bold")).grid(row=row, column=0, columnspan=2, sticky="w", pady=(10, 2))
        return value

    def sync_fields(self):
        for entry in (self.payload, self.battery, self.idle_w, self.sensor_w):
            entry.configure(state="normal" if self.use_energy.get() else "disabled")
        for entry in (self.appears_at, self.obstacle_x, self.obstacle_y):
            entry.configure(state="normal" if self.use_obstacle.get() else "disabled")

    def move_default_obstacle(self):
        """Keep an untouched default obstacle on the newly chosen map's corridor."""
        layout = self.maps[self.map.get()]
        old, new = DEFAULT_OBSTACLES[self.layout_key], DEFAULT_OBSTACLES[layout]
        self.layout_key = layout
        fields = ((self.appears_at, old.appears_at, new.appears_at),
                  (self.obstacle_x, (old.bounds[0] + old.bounds[2]) / 2, (new.bounds[0] + new.bounds[2]) / 2),
                  (self.obstacle_y, (old.bounds[1] + old.bounds[3]) / 2, (new.bounds[1] + new.bounds[3]) / 2))
        try:
            untouched = all(abs(self.number(entry, "") - before) < 1e-9 for entry, before, _ in fields)
        except ValueError:
            untouched = False
        if not untouched:
            return
        for entry, _, after in fields:
            state = entry.cget("state")
            entry.configure(state="normal")
            entry.delete(0, "end")
            entry.insert(0, f"{after:g}".replace(".", ","))
            entry.configure(state=state)

    @staticmethod
    def number(field, label):
        try:
            return float(field.get().strip().replace(",", "."))
        except ValueError:
            raise ValueError(f"{label} için bir sayı girin.") from None

    def apply(self):
        try:
            width = self.number(self.width, "Koridor genişliği")
            payload, battery = None, self.battery_wh
            idle_w, sensor_w = DRIVE_IDLE_W, DEFAULT_SENSOR_W
            if self.use_energy.get():
                payload = self.number(self.payload, "Yük")
                battery = self.number(self.battery, "Batarya") / 1000
                idle_w = self.number(self.idle_w, "Taban güç")
                sensor_w = self.number(self.sensor_w, "Sensör gücü")
            obstacle = None
            if self.use_obstacle.get():
                time = self.number(self.appears_at, "Görünme zamanı")
                x = self.number(self.obstacle_x, "Engel merkezi X")
                y = self.number(self.obstacle_y, "Engel merkezi Y")
                obstacle = TimedObstacle((x-0.15, y-0.15, x+0.15, y+0.15), time)
                default = DEFAULT_OBSTACLES[self.maps[self.map.get()]]
                dx, dy = (default.bounds[0] + default.bounds[2]) / 2, (default.bounds[1] + default.bounds[3]) / 2
                if abs(x - dx) < 1e-9 and abs(y - dy) < 1e-9 and abs(time - default.appears_at) < 1e-9:
                    obstacle = default  # Untouched default keeps its motion.
            settings = Conditions(self.drives[self.drive.get()], width, self.layouts[self.rig.get()],
                                  obstacle, payload, battery, idle_w, sensor_w,
                                  layout=self.maps[self.map.get()])
            self.result = settings, settings.create()
        except ValueError as error:
            self.error.set(str(error))
            return
        self.window.destroy()

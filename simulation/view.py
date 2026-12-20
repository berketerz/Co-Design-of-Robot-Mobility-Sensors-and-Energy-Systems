import tkinter as tk
from math import cos, hypot, radians, sin
from tkinter import font as tkfont
from tkinter import ttk

from src.energy import DRIVE_IDLE_W
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import DEFAULT_CORNER_OBSTACLE, TimedObstacle
from src.sensors import DEFAULT_SENSOR_W, RIG_LABELS, RIGS, SENSOR_LABELS
from src.simulator import BODY_RADIUS, DT, Simulation

from . import pages, sketch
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
        self.compact = False
        self.sidebar_items = []
        self.matrix = None
        self.pareto = None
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
            self.sidebar = sidebar = tk.Frame(workspace, bg=SIDEBAR, padx=14, pady=12)
            sidebar.pack(side="left", fill="y")
            self.edit_button = self.button(sidebar, "Koşulları değiştir", self.edit_conditions, font=body)
            self.edit_button.pack(fill="x", pady=(0, 10))
            tk.Label(sidebar, text="Hazır senaryolar", bg=SIDEBAR, fg=TEXT,
                     font=self.fonts["section"]).pack(anchor="w", pady=(0, 8))
            for index, preset in enumerate(presets):
                item = self.button(sidebar, f"{index + 1}  {preset.label}\n{preset.note}",
                                   lambda index=index: self.select_preset(index), anchor="w", justify="left",
                                   font=body)
                item.pack(fill="x", pady=(0, 4))
                self.preset_buttons.append(item)
                self.sidebar_items.append((item, item.cget("text"), f"{index + 1}  {preset.label}"))
                root.bind(f"<KeyPress-{index + 1}>", lambda _, index=index: self.select_preset(index))
            workspace.bind("<Configure>", lambda _: self.root.after_idle(self.fit_sidebar))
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
                item = self.button(row, f"{key}  {label}", lambda page=page: self.show_page(page), font=body)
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
    def button(parent, label, command, font=("Segoe UI", 10), **options):
        item = tk.Button(parent, text=label, command=command, bg=CONTROL, fg=TEXT,
                         activebackground=SELECTED, activeforeground=TEXT, disabledforeground=MUTED,
                         font=font, relief="flat", padx=9, pady=5, cursor="hand2", takefocus=0, **options)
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
        self.root.after_idle(self.fit_sidebar)
        self.draw()

    def fit_sidebar(self):
        """Drop the second line of the scenario buttons when the window is too short for them."""
        if not self.sidebar_items:
            return
        available = self.workspace.winfo_height()
        if available <= 1:
            return
        hidden = len(self.sidebar_items) * self.fonts["body"].metrics("linespace") if self.compact else 0
        compact = self.sidebar.winfo_reqheight() + hidden > available
        if compact != self.compact:
            self.compact = compact
            for item, full, short in self.sidebar_items:
                item.configure(text=short if compact else full)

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
        self.canvas.create_text(x + dx / length * offset, y - dy / length * offset, text="Temas",
                                fill=OBSTACLE, font=self.fonts["label"], tags=("contact",))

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
        _, center_y = self.point(0, 1.0 if self.scenario.name == "corner" else 0.6)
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
        # Fast playback advances several simulation steps per frame so drawing keeps up.
        return 2 if self.speed >= 4 else 1

    @property
    def delay_ms(self):
        return max(1, round(DT * 1000 * self.steps_per_tick / self.speed))

    def change_speed(self):
        self.speed = {1: 2, 2: 4, 4: 0.5, 0.5: 1}[self.speed]
        self.speed_button.configure(text=f"{self.speed:g}×")
        self.root.focus_set()

    def play_shortcut(self, event):
        if not isinstance(event.widget, tk.Button):
            self.toggle()

    def select_preset(self, index):
        self.selected = index
        self.conditions = self.presets[index].conditions
        if self.presets[index].panels:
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
        sims = [panel.conditions.create() for panel in preset.panels]
        self.race = [{"sim": sim, "samples": [sim.sample()], "title": panel.title}
                     for sim, panel in zip(sims, preset.panels)]
        self.race_index = index
        self.sim, self.samples = sims[0], self.race[0]["samples"]
        self.scenario = self.sim.scenario
        self.page = None
        self.playing = False
        self.card_hidden = False
        self.heading.set(preset.heading or preset.label)
        first = preset.panels[0].conditions
        info = ["Aynı başlangıç, rota ve koridor"]
        if first.payload_kg is not None:
            info.append(f"Batarya {first.battery_wh * 1000:g} mWh")
            info.append("Çubukta mavi: hareket, sarı: sensör ve işlemci enerjisi")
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
                description.append(f"Engel {(x1+x2)/2:g} / {(y1+y2)/2:g} m · {obstacle.appears_at:g} s")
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
        if blind and self.sim.scans:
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
        for x1, y1, x2, y2 in self.scenario.obstacles:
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
            canvas.create_text(x, top-11, text=label, fill=TEXT, font=self.fonts["label"],
                               tags=("corridor-label",))

    def draw_scans(self, sim):
        for reading in sim.scans:
            vertices = (reading.origin, *reading.endpoints)
            points = (self.point(*vertex) for vertex in vertices)
            self.canvas.create_polygon(*(coordinate for point in points for coordinate in point),
                                       fill=VISIBLE, outline=LOAD if reading.sees_obstacle else ROBOT,
                                       tags=("sensor-fov",))
            ox, oy = self.point(*reading.origin)
            self.canvas.create_oval(ox-3, oy-3, ox+3, oy+3, fill=ROBOT, outline="")

    def draw_route(self):
        start = self.scenario.start
        route_points = [self.point(start.x, start.y), *(self.point(*point) for point in self.scenario.route)]
        self.canvas.create_line(*(coordinate for point in route_points for coordinate in point),
                                fill="#7895a5", dash=(4, 6), width=2)

    def draw_trail(self, samples, color):
        if len(samples) > 1:
            trail = (self.point(row["x_m"], row["y_m"]) for row in samples)
            self.canvas.create_line(*(coordinate for point in trail for coordinate in point),
                                    fill=color, width=3, capstyle="round", joinstyle="round")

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
        sketch.RobotSketch(canvas, self.point, pose).draw(sim.drive, color, edge, BACKGROUND, steering)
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

    def lesson(self):
        if self.selected is None or not self.sim.done or self.card_hidden:
            return ""
        return self.presets[self.selected].lesson

    def draw_lesson(self, text):
        """'Ne görüyoruz?' box in the empty wall block at the top-left of the map."""
        block = next(((x1, y1, x2, y2) for x1, y1, x2, y2 in self.scenario.obstacles
                      if x1 == 0 and y2 == self.scenario.height), None)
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

    def race_result(self, run):
        """Result line under one comparison panel and its colour."""
        sim = run["sim"]
        parts = [f"{sim.time:.2f} s"]
        if sim.energy is not None:
            readings = sim.energy.measurements()
            used = readings["motion_wh"] + readings["sensor_wh"] + readings["compute_wh"]
            parts.append(f"{used * 1000:.2f} mWh")
        if sim.trips > 1:
            parts.insert(0, f"{sim.deliveries} teslimat")
        figures = "  ·  ".join(parts).replace(".", ",")
        if not sim.done:
            return "Yolda", figures, MUTED
        if sim.trips > 1:
            # Task density: more deliveries first, then the shorter time.
            better = sum((other["sim"].deliveries, -other["sim"].time) > (sim.deliveries, -sim.time)
                         for other in self.race)
            headline = {"needs_rear_sensor": "✗ Geri gidemedi", "collision": "✗ Köşeye sığmadı"}.get(
                sim.status, "Batarya bitti" if sim.status == "battery_depleted" else "✓ Tamam")
            return f"{better + 1}.  {headline}", figures, OBSTACLE if not sim.deliveries else ROBOT
        if sim.status == "delivered":
            # All runs step together, so a finished run's place is final.
            rank = 1 + sum(other["sim"].status == "delivered" and other["sim"].time < sim.time
                           for other in self.race)
            return f"{rank}.  ✓ Teslim", figures, ROBOT
        title = {"collision": "✗ Köşeye sığmadı", "battery_depleted": "✗ Batarya bitti",
                 "needs_rear_sensor": "✗ Geri gidemedi"}.get(
            sim.status, STATUSES[sim.status])
        return title, figures, OBSTACLE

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
        self.canvas.create_text(right + 8, y + height / 2, text=f"%{fraction * 100:.0f}", anchor="w",
                                fill=color, font=self.fonts["small"])

    def draw_race(self, available_width, available_height):
        canvas = self.canvas
        canvas.delete("all")
        fonts = self.fonts
        head = fonts["page_head"].metrics("linespace")
        foot = fonts["card_body"].metrics("linespace") + fonts["status"].metrics("linespace") + 2
        energy = any(run["sim"].energy is not None for run in self.race)
        bar = max(6, round(0.14 * 40)) + 12 if energy else 0
        lesson_lines = 2 * fonts["card_body"].metrics("linespace")
        gap = 22
        count = len(self.race)
        width, height = self.scenario.width, self.scenario.height
        panel_width = (available_width - gap * (count + 1)) / count
        usable_height = available_height - 2 * gap - head - foot - bar - lesson_lines - 40
        self.scale = max(1, min(panel_width / width, usable_height / height))
        map_width, map_height = width * self.scale, height * self.scale
        block = head + 8 + map_height + 10 + foot + bar + 18 + lesson_lines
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
                x1, y1, x2, y2 = sim.active_obstacle
                canvas.create_rectangle(*self.point(x1, y2), *self.point(x2, y1), fill=OBSTACLE,
                                        outline=LOAD if sim.detecting_sensors else TEXT, width=2,
                                        tags=("timed-obstacle",))
            self.draw_route()
            self.draw_trail(samples, color)
            self.station(self.scenario.pickup, None, LOAD)
            self.station(self.scenario.delivery, None, ROBOT)
            self.draw_robot(sim, samples)
            if sim.status == "collision":
                self.draw_contact(sim)
            self.draw_load(sim)
            headline, figures, text_color = self.race_result(run)
            result_y = self.map_y + map_height + 10
            canvas.create_text(center, result_y, text=headline, fill=text_color, font=fonts["card_body"],
                               anchor="n", tags=("race-result",))
            canvas.create_text(center, result_y + fonts["card_body"].metrics("linespace") + 2, text=figures,
                               fill=TEXT if sim.done else MUTED, font=fonts["status"], anchor="n",
                               tags=("race-result",))
            if sim.energy is not None:
                self.draw_panel_battery(sim, center - 14, result_y + foot + 8, min(map_width * 0.6, 220))
        done = self.finished()
        lesson = self.presets[self.race_index].lesson
        if done and lesson:
            canvas.create_text(available_width / 2, top + block - lesson_lines, text=f"Ne görüyoruz?  {lesson}",
                               fill=LOAD, font=fonts["card_body"], anchor="n", justify="center",
                               width=min(available_width - 2 * gap, 1100 * self.font_scale * self.dpi),
                               tags=("lesson",))
        sims = self.current_sims()
        if done and self.sim.trips > 1:
            best = max(self.race, key=lambda run: (run["sim"].deliveries, -run["sim"].time))
            self.status.set(f"Bir şarjla en çok teslimat: {best['title']} · {best['sim'].deliveries} teslimat")
            self.status_label.configure(fg=ROBOT)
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
            x1, y1, x2, y2 = self.sim.active_obstacle
            canvas.create_rectangle(*self.point(x1, y2), *self.point(x2, y1), fill=OBSTACLE,
                                    outline=LOAD if self.sim.detecting_sensors else TEXT, width=2,
                                    tags=("timed-obstacle",))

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
        elif self.sim.active_obstacle is not None and self.sim.sensors:
            status += " · Engel henüz algılanmadı"
        elif self.presets and not self.sim.steps and not self.playing and not self.sim.done:
            status = "Başlatmaya hazır"
        self.status.set(status)
        status_color = {
            "delivered": ROBOT, "obstacle_detected": LOAD,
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
        self.width = self.field(form, 2, "Koridor genişliği (m)", conditions.width)
        self.rig = self.choice(form, 3, "Sensör düzeni", tuple(self.layouts), RIG_LABELS.get(conditions.rig, "Kapalı"))

        self.use_energy = self.checkbox(form, 4, "Yük ve batarya modelini kullan", conditions.payload_kg is not None)
        self.payload = self.field(form, 5, "Yük (kg)", conditions.payload_kg or 0)
        self.battery = self.field(form, 6, "Kullanılabilir batarya (mWh)", conditions.battery_wh * 1000)

        # Report assumptions, folded away unless someone already changed them.
        self.advanced_open = bool(conditions.assumption_changes())
        self.advanced_toggle = tk.Label(form, bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 10), cursor="hand2")
        self.advanced_toggle.grid(row=7, column=0, columnspan=2, sticky="w", pady=(6, 0))
        self.advanced_toggle.bind("<Button-1>", lambda _: self.toggle_advanced())
        self.idle_w = self.field(form, 8, "Taban güç (W)", conditions.idle_w)
        self.sensor_w = self.field(form, 9, "Sensör başına güç (W)", conditions.sensor_w)
        self.advanced_hint = tk.Label(
            form, text=(f"Rapor varsayımı: taban {DRIVE_IDLE_W:g} W, "
                        f"sensör başına {DEFAULT_SENSOR_W:g} W".replace(".", ",")
                        + ". Farklı değerle çıkan sonuç raporla doğrudan karşılaştırılamaz."),
            bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 9), justify="left", wraplength=410)
        self.advanced_hint.grid(row=10, column=0, columnspan=2, sticky="w", pady=(3, 0))

        obstacle = conditions.obstacle or DEFAULT_CORNER_OBSTACLE
        x1, y1, x2, y2 = obstacle.bounds
        self.use_obstacle = self.checkbox(form, 11, "Zamanlı engel ekle", conditions.obstacle is not None)
        self.appears_at = self.field(form, 12, "Görünme zamanı (s)", obstacle.appears_at)
        self.obstacle_x = self.field(form, 13, "Engel merkezi X (m)", (x1+x2)/2)
        self.obstacle_y = self.field(form, 14, "Engel merkezi Y (m)", (y1+y2)/2)
        tk.Label(form, text="X soldan, Y alttan ölçülür. Engel 0,30 × 0,30 m.", bg=BACKGROUND, fg=MUTED,
                 font=("Segoe UI", 9)).grid(row=15, column=0, columnspan=2, sticky="w", pady=(3, 0))

        self.error = tk.StringVar()
        tk.Label(form, textvariable=self.error, bg=BACKGROUND, fg=OBSTACLE, font=("Segoe UI", 10),
                 justify="left", wraplength=410).grid(row=16, column=0, columnspan=2, sticky="w", pady=(8, 0))
        buttons = tk.Frame(form, bg=BACKGROUND)
        buttons.grid(row=17, column=0, columnspan=2, sticky="e", pady=(8, 0))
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
            settings = Conditions(self.drives[self.drive.get()], width, self.layouts[self.rig.get()],
                                  obstacle, payload, battery, idle_w, sensor_w)
            self.result = settings, settings.create()
        except ValueError as error:
            self.error.set(str(error))
            return
        self.window.destroy()

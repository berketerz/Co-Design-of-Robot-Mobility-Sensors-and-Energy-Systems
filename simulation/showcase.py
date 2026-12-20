from dataclasses import dataclass, replace
from math import isfinite

from src.energy import DEFAULT_BATTERY_WH, DRIVE_IDLE_W, EnergyBudget
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import DEFAULT_CORNER_OBSTACLE, TimedObstacle, corner
from src.sensors import DEFAULT_SENSOR_W, RIGS
from src.simulator import SIMULATION_LIMIT_S, Simulation, collides


@dataclass(frozen=True)
class Conditions:
    drive: type[DifferentialDrive | AckermannDrive | MecanumDrive]
    width: float
    rig: str | None = None
    obstacle: TimedObstacle | None = None
    payload_kg: float | None = None
    battery_wh: float = DEFAULT_BATTERY_WH
    # Report assumptions; only used when the energy model is on.
    idle_w: float = DRIVE_IDLE_W
    sensor_w: float = DEFAULT_SENSOR_W
    # Deliveries in a row; the robot shuttles back to the pickup station between them.
    trips: int = 1

    def assumption_changes(self) -> list[str]:
        """Energy assumptions that differ from the report, as short labels."""
        if self.payload_kg is None:
            return []
        changes = []
        if self.idle_w != DRIVE_IDLE_W:
            changes.append(f"taban {self.idle_w:g} W")
        if self.sensor_w != DEFAULT_SENSOR_W:
            changes.append(f"sensör {self.sensor_w:g} W")
        return changes

    def create(self) -> Simulation:
        if not isfinite(self.sensor_w) or self.sensor_w < 0:
            raise ValueError("Sensör gücü sonlu ve sıfır veya daha büyük olmalı (W).")
        scenario = corner(self.width)
        if self.obstacle is not None:
            x1, y1, x2, y2 = self.obstacle.bounds
            time = self.obstacle.appears_at
            if not isfinite(time) or not 0 <= time < SIMULATION_LIMIT_S * self.trips:
                raise ValueError(f"Engel zamanı 0 ile {SIMULATION_LIMIT_S:g} saniye arasında olmalı.")
            if not (0 <= x1 < x2 <= scenario.width and 0 <= y1 < y2 <= scenario.height):
                raise ValueError("Engeli harita sınırları içine yerleştirin.")
            if any(max(x1, left) < min(x2, right) and max(y1, bottom) < min(y2, top)
                   for left, bottom, right, top in scenario.obstacles):
                raise ValueError("Engel duvarla örtüşüyor. Engel merkezini koridorun içine alın.")
            if time == 0 and collides(scenario, scenario.start, scenario.start, extra=self.obstacle.bounds):
                raise ValueError("Engel robotun başlangıç alanıyla çakışıyor.")
            scenario = replace(scenario, timed_obstacle=self.obstacle)
        return Simulation(
            scenario,
            self.drive(),
            sensors=tuple(replace(sensor, power_w=self.sensor_w) for sensor in RIGS.get(self.rig, ())),
            energy=(EnergyBudget(self.payload_kg, self.battery_wh, self.idle_w)
                    if self.payload_kg is not None else None),
            trips=self.trips,
        )


@dataclass(frozen=True)
class Panel:
    title: str
    conditions: Conditions


@dataclass(frozen=True)
class Preset:
    label: str
    note: str
    # Starting point of the conditions dialog; for a comparison, its most telling panel.
    conditions: Conditions
    # One- or two-sentence takeaway shown when the unchanged preset finishes.
    lesson: str = ""
    # Two or more runs shown side by side and started together.
    panels: tuple[Panel, ...] = ()
    heading: str = ""


def drive_panels(width: float, payload_kg: float, battery_wh: float = DEFAULT_BATTERY_WH, *,
                 rig: str | None = None, trips: int = 1) -> tuple[Panel, ...]:
    """The three drives under one set of conditions, energy model on."""
    return tuple(
        Panel(title, Conditions(drive, width, rig, payload_kg=payload_kg, battery_wh=battery_wh, trips=trips))
        for title, drive in (("Diferansiyel", DifferentialDrive), ("Ackermann", AckermannDrive),
                             ("Mecanum", MecanumDrive))
    )


NARROW = drive_panels(0.75, 0.0)
WIDE = drive_panels(1.0, 0.0)
HEAVY = drive_panels(1.0, 25.0)
PLACEMENT = (
    Panel("Yalnız ön sensör", Conditions(DifferentialDrive, 1.0, "front", DEFAULT_CORNER_OBSTACLE)),
    Panel("Ön + yan sensör", Conditions(DifferentialDrive, 1.0, "front-sides", DEFAULT_CORNER_OBSTACLE)),
)
SENSOR_COST = (
    Panel("Yalnız ön sensör", Conditions(MecanumDrive, 1.0, "front", payload_kg=10.0, battery_wh=0.100)),
    Panel("Ön + yan sensör", Conditions(MecanumDrive, 1.0, "front-sides", payload_kg=10.0, battery_wh=0.100)),
)
REVERSING = (
    Panel("Yalnız ön sensör", Conditions(AckermannDrive, 0.75, "front", payload_kg=0.0)),
    Panel("Ön + arka sensör", Conditions(AckermannDrive, 0.75, "front-rear", payload_kg=0.0)),
)
SHUTTLE = drive_panels(1.0, 10.0, 0.300, rig="front-rear", trips=2)

# Every figure in a lesson is checked against the runs by tests/test_showcase.py.
PRESETS = (
    Preset("Dar koridor · 0,75 m", "Üç sürüş birlikte", NARROW[1].conditions,
           "Dar koridorda Mecanum yana kayarak en hızlısı (16,15 s), diferansiyel yerinde dönerek ikinci "
           "(17,05 s). Ackermann'ın dönüş yayı köşeye sığmıyor: 8,90 s'de duruyor.",
           NARROW, "Dar koridor · Üç sürüş · 0,75 m · Yüksüz"),
    Preset("Geniş koridor · 1,00 m", "Üç sürüş birlikte", WIDE[1].conditions,
           "Koridor 1,00 m olunca kazanan değişiyor: köşede durmadan dönen Ackermann hem en hızlısı "
           "(14,80 s) hem de en az enerjiyi harcayan (47,92 mWh).",
           WIDE, "Geniş koridor · Üç sürüş · 1,00 m · Yüksüz"),
    Preset("Ağır yük · 25 kg", "Üç sürüş · 1,00 m · 120 mWh", HEAVY[0].conditions,
           "2. sahneye göre yalnız yük değişti. Üç robot da teslim ediyor. Ackermann en az enerji "
           "harcıyor (79,33 mWh) ve tek tahrik motorunda en yüksek tepe torku istiyor (4,21 N·m).",
           HEAVY, "Ağır yük · Üç sürüş · 1,00 m · 25 kg · 120 mWh"),
    Preset("Sensör yerleşimi", "Diferansiyel · 1,00 m · Engel", PLACEMENT[1].conditions,
           "Engel 6,50 s'de çıkıyor. Yan sensör onu 8,00 s'de, tek ön sensör ancak köşeyi dönünce "
           "10,15 s'de görüyor: 2,15 s daha erken algılama.",
           PLACEMENT, "Sensör yerleşimi · Diferansiyel · 1,00 m · Zamanlı engel"),
    Preset("Sensörün enerji bedeli", "Mecanum · 10 kg · 100 mWh", SENSOR_COST[1].conditions,
           "Aynı Mecanum, aynı 10 kg: yalnız ön sensörle teslim ediyor (18,30 s, 96,27 mWh). "
           "Yan sensörler ve işlemcileri 4 W daha çekiyor; batarya 15,60 s'de bitiyor.",
           SENSOR_COST, "Sensörün enerji bedeli · Mecanum · 1,00 m · 10 kg · 100 mWh"),
    Preset("Arka sensör · Ackermann", "0,75 m · Geri manevra", REVERSING[1].conditions,
           "Arka sensörü olmayan Ackermann geri gidemez ve 8,90 s'de köşede duruyor. Arka sensörle "
           "4 kez yön değiştirerek dönüyor ve 23,90 s'de teslim ediyor.",
           REVERSING, "Arka sensör · Ackermann · 0,75 m · Yüksüz"),
    Preset("Görev yoğunluğu · 2 tur", "Üç sürüş · 1,00 m · Arka sensör", SHUTTLE[1].conditions,
           "İki teslimatta Ackermann dönmeden geri giderek öne geçiyor (42,85 s). Mecanum 47,35 s, "
           "yerinde dönen diferansiyel 54,40 s.",
           SHUTTLE, "Görev yoğunluğu · 2 tur · 1,00 m · 10 kg · Ön + arka sensör"),
)

from dataclasses import dataclass, replace
from math import isfinite

from src.energy import DEFAULT_BATTERY_WH, DRIVE_IDLE_W, EnergyBudget
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import DEFAULT_OBSTACLES, DEFAULT_T_OBSTACLE, LAYOUTS, TimedObstacle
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
    # Facility map: "corner" (one left turn), "s_corridor" (left, then right) or "t_junction".
    layout: str = "corner"

    def on_layout(self, layout: str) -> "Conditions":
        """The same conditions on another map; the default obstacle moves to that map's default spot."""
        obstacle = self.obstacle
        if obstacle is not None and obstacle in DEFAULT_OBSTACLES.values():
            obstacle = DEFAULT_OBSTACLES[layout]
        return replace(self, layout=layout, obstacle=obstacle)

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
        if self.layout not in LAYOUTS:
            raise ValueError(f"Bilinmeyen harita: {self.layout}")
        scenario = LAYOUTS[self.layout](self.width)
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
    section: str
    # Starting point of the conditions dialog; for a comparison, its most telling panel.
    conditions: Conditions
    # One- or two-sentence takeaway shown when the unchanged preset finishes.
    lesson: str = ""
    # Two or more runs shown side by side and started together.
    panels: tuple[Panel, ...] = ()
    heading: str = ""
    # Takeaways for the same panels on the S-corridor and T-junction maps.
    s_lesson: str = ""
    t_lesson: str = ""

    def lesson_for(self, layout: str) -> str:
        return {"corner": self.lesson, "s_corridor": self.s_lesson, "t_junction": self.t_lesson}[layout]


def drive_panels(width: float, payload_kg: float, battery_wh: float = DEFAULT_BATTERY_WH, *,
                 rig: str | None = None, trips: int = 1) -> tuple[Panel, ...]:
    """The three drives under one set of conditions, energy model on."""
    return tuple(
        Panel(title, Conditions(drive, width, rig, payload_kg=payload_kg, battery_wh=battery_wh, trips=trips))
        for title, drive in (("Diferansiyel", DifferentialDrive), ("Ackermann", AckermannDrive),
                             ("Mecanum", MecanumDrive))
    )


NARROW = drive_panels(0.75, 0.0, rig="front-sides")
WIDE = drive_panels(1.0, 0.0, rig="front-sides")
HEAVY = drive_panels(1.0, 25.0, rig="front-sides")
PLACEMENT = (
    Panel("Yalnız ön sensör",
          Conditions(DifferentialDrive, 1.0, "front", DEFAULT_T_OBSTACLE, layout="t_junction")),
    Panel("Ön + yan sensör",
          Conditions(DifferentialDrive, 1.0, "front-sides", DEFAULT_T_OBSTACLE, layout="t_junction")),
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

MOBILITY_SECTION = "Koridor ve yük"
SENSOR_SECTION = "Sensörler ve manevra"
DELIVERY_SECTION = "Art arda teslimat"

# Every figure in a lesson is checked against the runs by tests/test_showcase.py.
PRESETS = (
    Preset("Dar koridor · 0,75 m", MOBILITY_SECTION, NARROW[1].conditions,
           "Dar koridorda Mecanum yana kayarak en hızlısı (16,15 s), diferansiyel yerinde dönerek ikinci "
           "(17,05 s). Ackermann'ın dönüş yayı köşeye sığmıyor: 8,90 s'de duruyor.",
           NARROW, "Dar koridor · Üç sürüş · 0,75 m · Yüksüz",
           s_lesson=("S-koridorda Ackermann ilk köşede 7,70 s'de duruyor. Uzayan rotada diferansiyel ve "
                     "Mecanum batarya sınırına ulaşıyor."),
           t_lesson=("T-kavşakta sonuç tek köşedekiyle aynı: Ackermann 0,75 m'de iç köşeye sürtüp 8,90 s'de "
                     "duruyor; açık sağ kol dönüş yayına yer açmıyor. Mecanum 15,25 s, diferansiyel 16,15 s.")),
    Preset("Geniş koridor · 1,00 m", MOBILITY_SECTION, WIDE[1].conditions,
           "Koridor 1,00 m olunca kazanan değişiyor: köşede durmadan dönen Ackermann hem en hızlısı "
           "(14,80 s) hem de en az enerjiyi harcayan (78,37 mWh).",
           WIDE, "Geniş koridor · Üç sürüş · 1,00 m · Yüksüz",
           s_lesson=("1,00 m'de yalnız Ackermann iki köşeyi bitirip teslim ediyor (18,60 s, 99,52 mWh). "
                     "Diferansiyel ve Mecanum batarya sınırında duruyor."),
           t_lesson=("1,00 m'de Ackermann yine en hızlı (13,90 s) ve en az enerjiyi harcayan robot (73,71 mWh).")),
    Preset("Ağır yük · 25 kg", MOBILITY_SECTION, HEAVY[0].conditions,
           "Yalnız yük arttı. Mecanum ve diferansiyel batarya sınırında durdu. "
           "Ackermann 0,42 mWh kalarak teslim etti, tepe torku 4,34 N·m.",
           HEAVY, "Ağır yük · Üç sürüş · 1,00 m · 25 kg · 120 mWh",
           s_lesson=("25 kg ile uzun S-koridorda üç robot da batarya sınırında duruyor. "
                     "Tek köşede Ackermann'a yeten bütçe ikinci köşede teslimata yetmiyor."),
           t_lesson=("Kısa T-kavşak rotasında yalnız Ackermann teslim ediyor (18,55 s, 111,45 mWh). "
                     "Diferansiyel ve Mecanum batarya sınırında duruyor.")),
    Preset("T-kavşak · Yandan gelen araç", SENSOR_SECTION, PLACEMENT[1].conditions,
           "Engel 6,50 s'de çıkıyor. Yan sensör onu 8,00 s'de, tek ön sensör ancak köşeyi dönünce "
           "10,15 s'de görüyor: 2,15 s daha erken algılama.",
           PLACEMENT, "Sensör yerleşimi · Diferansiyel · 1,00 m",
           s_lesson=("Engel 9,00 s'de ikinci köşenin ardında çıkıyor. Bu kez onu sağ sensör 14,40 s'de görüyor; "
                     "tek ön sensör ancak 16,50 s'de: 2,10 s daha erken algılama."),
           t_lesson=("Sağ koldan bir araba 6,00 s'de çıkıp kavşaktan geçiyor. Sağ sensörlü robot onu 8,05 s'de "
                     "görüp yol veriyor, araba geçince devam ediyor ve 25,00 s'de teslim ediyor (7,75 s "
                     "bekleme). Tek ön sensör yandan geleni görmüyor: araba 9,95 s'de robota çarpıyor.")),
    Preset("Sensörün enerji bedeli", SENSOR_SECTION, SENSOR_COST[1].conditions,
           "Aynı Mecanum, aynı 10 kg: yalnız ön sensörle teslim ediyor (18,30 s, 96,27 mWh). "
           "Yan sensörler ve işlemcileri 4 W daha çekiyor; batarya 15,60 s'de bitiyor.",
           SENSOR_COST, "Sensörün enerji bedeli · Mecanum · 1,00 m · 10 kg · 100 mWh",
           s_lesson=("Uzun rotada 100 mWh iki düzene de yetmiyor. Yalnız ön sensörlü robot 18,90 s, yan sensörlü "
                     "olan 15,45 s gidebiliyor: sensörlerin fazladan gücü menzili 3,45 s kısaltıyor."),
           t_lesson=("Yalnız ön sensörlü Mecanum teslim ediyor (17,20 s, 89,69 mWh). Yan sensörler ve "
                     "işlemcileriyle batarya 15,60 s'de bitiyor.")),
    Preset("Arka sensör · Ackermann", SENSOR_SECTION, REVERSING[1].conditions,
           "Arka sensörü olmayan Ackermann geri gidemez ve 8,90 s'de köşede duruyor. Arka sensörle "
           "4 kez yön değiştirerek dönüyor ve 23,90 s'de teslim ediyor.",
           REVERSING, "Arka sensör · Ackermann · 0,75 m · Yüksüz",
           s_lesson=("Arka sensörsüz Ackermann ilk köşede 7,70 s'de duruyor. Arka sensörle iki köşede de geri "
                     "manevra yapıyor ama 7 yön değişikliğinden sonra batarya 28,65 s'de bitiyor."),
           t_lesson=("Arka sensörsüz Ackermann 8,90 s'de duruyor. Arka sensörlü robot geri giderken açık sağ "
                     "kola sarkıyor; yine 4 kez yön değiştirip 23,75 s'de teslim ediyor (tek köşede 23,90 s).")),
    Preset("Görev yoğunluğu · 2 tur", DELIVERY_SECTION, SHUTTLE[1].conditions,
           "İki teslimatta Ackermann dönmeden geri giderek öne geçiyor (42,85 s). Mecanum 47,35 s, "
           "yerinde dönen diferansiyel 54,40 s.",
           SHUTTLE, "Görev yoğunluğu · 2 tur · 1,00 m · 10 kg · Ön + arka sensör",
           s_lesson=("İki tur S-koridorda 300 mWh'yi zorluyor: iki teslimatı yalnız Ackermann bitiriyor (56,40 s)."
                     " Diferansiyel ve Mecanum birer teslimattan sonra bataryasız kalıyor."),
           t_lesson=("İki turda Ackermann önde (40,65 s); Mecanum 44,25 s, yerinde dönen diferansiyel 51,30 s.")),
)

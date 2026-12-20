"""
Endüstriyel Tesis Yerleşimleri (Geniş Depo, Dar Koridorlar, Sıkışık Yükleme Alanı,
Dinamik Kalabalık Tesis), Görev İstasyonları ve Dinamik/Statik Engel Fizik Ortamı.
"""

from dataclasses import dataclass, field
from typing import List, Tuple
import math
import numpy as np

from src.config import (
    FACILITY_DISPLAY_NAMES_TR,
    FacilityLayoutType,
    GRID_RESOLUTION_M,
    WORLD_HEIGHT_M,
    WORLD_WIDTH_M,
)


@dataclass(frozen=True)
class WallRect:
    """Eksen-hizalı dikdörtgen duvar veya depo rafı (metre cinsinden)."""
    xmin: float
    ymin: float
    xmax: float
    ymax: float
    kind: str = "rack"  # "border" | "rack" | "dock"

    @property
    def width(self) -> float:
        return self.xmax - self.xmin

    @property
    def height(self) -> float:
        return self.ymax - self.ymin


@dataclass
class CircularObstacle:
    """Haritada önceden bilinmeyen (sensörle algılanması gereken) palet, işçi veya el arabası."""
    obs_id: int
    x: float
    y: float
    radius: float
    is_dynamic: bool = False
    vx: float = 0.0
    vy: float = 0.0
    waypoint_a: Tuple[float, float] = (0.0, 0.0)
    waypoint_b: Tuple[float, float] = (0.0, 0.0)
    speed_mps: float = 0.0
    forward_dir: bool = True
    label: str = "pallet"


@dataclass(frozen=True)
class MissionStation:
    """Görev durak noktası (Başlangıç, Yük Alma, Ara Kontrol veya Teslimat İstasyonu)."""
    name_tr: str
    x: float
    y: float
    radius_m: float = 0.48
    is_pickup: bool = False
    is_dropoff: bool = False
    dock_heading_rad: float | None = None  # Yanal park/yanaşma yönelimi (isteğe bağlı)


class IndustrialEnvironment:
    """
    24m x 16m endüstriyel tesis kat planını, statik raf/duvar AABB'lerini,
    dinamik devriye gezen engelleri ve çarpışma kontrollerini yönetir.
    """

    def __init__(
        self,
        layout_type: FacilityLayoutType = FacilityLayoutType.OPEN_WAREHOUSE,
        seed: int = 42,
    ) -> None:
        self.layout_type = layout_type
        self.seed = seed
        self.width_m = WORLD_WIDTH_M
        self.height_m = WORLD_HEIGHT_M

        self.walls: List[WallRect] = []
        self.wall_aabbs: np.ndarray = np.empty((0, 4), dtype=np.float64)
        self.obstacles: List[CircularObstacle] = []
        self.start_pose: Tuple[float, float, float] = (2.0, 2.0, 0.0)
        self.stations: List[MissionStation] = []
        self.max_episode_time_s: float = 110.0

        self.occupancy_grid: np.ndarray = np.zeros((1, 1), dtype=bool)
        self.free_cell_count: int = 1

        self.build_layout(layout_type, seed)

    @property
    def display_name_tr(self) -> str:
        return FACILITY_DISPLAY_NAMES_TR[self.layout_type]

    def build_layout(self, layout_type: FacilityLayoutType, seed: int | None = None) -> None:
        """Seçilen tesis tipine göre duvarları, görev istasyonlarını ve engelleri inşa eder."""
        self.layout_type = layout_type
        if seed is not None:
            self.seed = seed
        rng = np.random.default_rng(self.seed)

        self.walls = self._create_border_walls()
        self.obstacles = []
        self.stations = []

        if layout_type == FacilityLayoutType.OPEN_WAREHOUSE:
            self._setup_open_warehouse(rng)
        elif layout_type == FacilityLayoutType.NARROW_AISLES:
            self._setup_narrow_aisles(rng)
        elif layout_type == FacilityLayoutType.TIGHT_DOCKING:
            self._setup_tight_docking(rng)
        elif layout_type == FacilityLayoutType.CLUTTERED_DYNAMIC:
            self._setup_cluttered_dynamic(rng)
        else:
            raise ValueError(f"Desteklenmeyen yerleşim tipi: {layout_type}")

        self.wall_aabbs = np.array(
            [[w.xmin, w.ymin, w.xmax, w.ymax] for w in self.walls], dtype=np.float64
        )
        self._build_static_occupancy_grid(inflation_m=0.05)

    def _create_border_walls(self) -> List[WallRect]:
        t = 0.30
        W, H = self.width_m, self.height_m
        return [
            WallRect(0.0, 0.0, W, t, "border"),          # Alt duvar
            WallRect(0.0, H - t, W, H, "border"),        # Üst duvar
            WallRect(0.0, 0.0, t, H, "border"),          # Sol duvar
            WallRect(W - t, 0.0, W, H, "border"),        # Sağ duvar
        ]

    def _setup_open_warehouse(self, rng: np.random.Generator) -> None:
        """
        Geniş Depo (Uzun Menzil):
        3.5m+ geniş koridorlar, uzun çok-istasyonlu taşıma rotası (~62 m toplam mesafe).
        Yüksek hız ve aktarma verimi (Ackermann) ile düşük sensör yükünü ödüllendirir.
        """
        self.max_episode_time_s = 105.0
        # Geniş aralıklı depo adaları
        self.walls.extend([
            WallRect(4.8, 3.8, 10.2, 6.2, "rack"),
            WallRect(13.8, 3.8, 19.2, 6.2, "rack"),
            WallRect(4.8, 9.8, 10.2, 12.2, "rack"),
            WallRect(13.8, 9.8, 19.2, 12.2, "rack"),
        ])

        self.start_pose = (2.0, 2.0, 0.0)
        self.stations = [
            MissionStation("Yük Alma A1", 21.6, 2.1, radius_m=0.58, is_pickup=True),
            MissionStation("Transfer B2", 12.0, 8.0, radius_m=0.58),
            MissionStation("Kontrol C3", 2.2, 13.8, radius_m=0.58),
            MissionStation("Teslimat D4", 21.8, 13.8, radius_m=0.58, is_dropoff=True),
        ]

        jitter = float(rng.uniform(-0.25, 0.25))
        self.obstacles = [
            CircularObstacle(1, 12.0 + jitter, 2.0, radius=0.34, is_dynamic=False, label="pallet"),
            CircularObstacle(2, 11.8 - jitter, 13.9, radius=0.34, is_dynamic=False, label="pallet"),
            self._make_patrol_worker(3, (12.0, 4.2), (12.0, 11.8), speed=0.45, phase=float(rng.uniform(0.1, 0.8))),
        ]

    def _setup_narrow_aisles(self, rng: np.random.Generator) -> None:
        """
        Dar Koridorlar (Keskin 90° ve U-Dönüşlü Yüksek Yoğunluklu Raflar):
        Koridor genişliği ~1.70 m. DiffDrive yerinde döner, Mecanum kesintisiz kayar;
        Ackermann (R_min ≈ 0.95 m) 180° U-dönüşlerinde çok noktalı ileri-geri manevraya zorlanır.
        """
        self.max_episode_time_s = 115.0
        # Dikey dar koridorlar oluşturan raf blokları (üst/alt geçiş boşluğu ~1.80 m)
        self.walls.extend([
            WallRect(3.40, 0.30, 4.75, 13.80, "rack"),
            WallRect(6.50, 2.20, 7.85, 15.70, "rack"),
            WallRect(9.60, 0.30, 10.95, 13.80, "rack"),
            # Sağ bölüm: yatay şaşırtmalı dar koridorlar
            WallRect(12.75, 3.45, 21.70, 4.85, "rack"),
            WallRect(14.55, 7.55, 23.70, 8.95, "rack"),
            WallRect(12.75, 11.55, 21.70, 12.95, "rack"),
        ])

        self.start_pose = (1.80, 1.80, math.pi / 2.0)
        self.stations = [
            MissionStation("Raf Yükleme A", 8.72, 2.05, radius_m=0.52, is_pickup=True),
            MissionStation("Dar Geçit B", 11.85, 1.90, radius_m=0.54),
            MissionStation("Teslimat C", 22.40, 14.35, radius_m=0.56, is_dropoff=True),
        ]

        # Sol-üst K-dönüşü cebinde (koridor geçişini tıkamayan, ancak Ackermann geri manevra
        # yaparken arka kör noktasına düşen) zemin paletleri
        j = float(rng.uniform(-0.08, 0.08))
        self.obstacles = [
            CircularObstacle(10, 1.15, 14.85 + j, radius=0.25, is_dynamic=False, label="pallet"),
            CircularObstacle(11, 22.95, 10.25 + j, radius=0.24, is_dynamic=False, label="pallet"),
        ]

    def _setup_tight_docking(self, rng: np.random.Generator) -> None:
        """
        Sıkışık Yükleme Alanı (Yanal Makine Besleme Cepleri):
        1.48 m genişliğindeki dar cep bölmelerine yanal yaklaşım ve hassas park gerektirir.
        Mecanum doğrudan yanal (strafe) girip çıkar; DiffDrive yerinde 90° döner;
        Ackermann geometrik R_min sınırı nedeniyle cep ağzında zorlanır.
        """
        self.max_episode_time_s = 110.0

        # Üst makine hattı: x=7.75..9.25 arasında dar yük alma cebi (genişlik 1.50m)
        self.walls.extend([
            WallRect(3.0, 12.0, 7.75, 15.7, "dock"),
            WallRect(9.25, 12.0, 15.2, 15.7, "dock"),
            # Cep karşısı koridor daraltıcı bariyer (besleme koridoru genişliği = 1.65 m)
            WallRect(3.5, 8.95, 14.8, 10.35, "rack"),

            # Sağ alt teslimat cebi: x=17.55..19.05 arasında dar cep (genişlik 1.50m)
            WallRect(13.0, 0.3, 17.55, 4.0, "dock"),
            WallRect(19.05, 0.3, 23.7, 4.0, "dock"),
            WallRect(13.4, 5.65, 22.2, 7.05, "rack"),

            # Orta yönlendirici blok
            WallRect(4.2, 3.4, 9.8, 6.2, "rack"),
        ])

        self.start_pose = (1.8, 8.0, 0.0)
        self.stations = [
            MissionStation("Dar Cep Yükleme", 8.50, 14.15, radius_m=0.46, is_pickup=True),
            MissionStation("Ara Koridor", 16.5, 9.6, radius_m=0.55),
            MissionStation("Dar Cep Teslimat", 18.30, 1.85, radius_m=0.46, is_dropoff=True),
        ]

        j = float(rng.uniform(-0.12, 0.12))
        self.obstacles = [
            CircularObstacle(20, 16.1, 11.4 + j, radius=0.26, is_dynamic=False, label="pallet"),
            CircularObstacle(21, 11.4 + j, 4.8, radius=0.26, is_dynamic=False, label="pallet"),
        ]

    def _setup_cluttered_dynamic(self, rng: np.random.Generator) -> None:
        """
        Dinamik Kalabalık Tesis:
        Kavşaklarda yandan (±50°..±125°) kesişen dinamik işçiler/malzeme arabaları.
        Sabit kerteriz çarpışma geometrisiyle MINIMAL (90° FoV) sensörün yan kör nokta zafiyetini,
        BALANCED (180°+Arka) ve FULL_360 (360°) paketlerinin erken algılama ve yol verme
        üstünlüğünü fiziksel olarak kanıtlar.
        """
        self.max_episode_time_s = 110.0

        # Geniş kavşaklı fabrika üretim adaları
        self.walls.extend([
            WallRect(4.8, 4.2, 8.2, 6.4, "rack"),
            WallRect(4.8, 9.6, 8.2, 11.8, "rack"),
            WallRect(11.6, 4.2, 15.0, 6.4, "rack"),
            WallRect(11.6, 9.6, 15.0, 11.8, "rack"),
            WallRect(18.2, 4.2, 20.8, 6.4, "rack"),
            WallRect(18.2, 9.6, 20.8, 11.8, "rack"),
        ])

        self.start_pose = (1.8, 8.0, 0.0)
        self.stations = [
            MissionStation("Üretim Hücresi A", 16.6, 2.2, radius_m=0.58, is_pickup=True),
            MissionStation("Montaj Hattı B", 22.3, 8.0, radius_m=0.58),
            MissionStation("Sevkiyat C", 9.9, 13.9, radius_m=0.58, is_dropoff=True),
        ]

        # Kavşakları dik ve diyagonal arka-çeyrek açılarla kesen hızlı AGV el arabaları / işçiler
        jitter = rng.uniform(-0.04, 0.04, size=6)
        self.obstacles = [
            # 1) İlk kavşak dikey kesici (x=3.45): Robot x=1.8->3.45 ilerlerken yandan ~52° açıyla kavşağa girer!
            #    MINIMAL (±45°) bunu kör noktada kaçırır; BALANCED (±90°) ve FULL_360 erkenden görüp yol verir!
            self._make_patrol_worker(30, (3.45, 5.75), (3.45, 10.6), speed=1.14 + float(jitter[0]), phase=0.05),
            # 2) İkinci kavşak dikey kesici (x=9.9)
            self._make_patrol_worker(31, (9.90, 2.0), (9.90, 14.0), speed=1.12 + float(jitter[1]), phase=0.46),
            # 3) Üçüncü kavşak dikey kesici (x=16.6)
            self._make_patrol_worker(32, (16.60, 3.8), (16.60, 13.8), speed=1.08 + float(jitter[2]), phase=0.35),
            # 4) Diyagonal arka-çeyrek (±115°) kesişen malzeme çekicisi (BALANCED yan-arka boşluğunu sınar, FULL_360 yakalar)
            self._make_patrol_worker(33, (12.5, 1.5), (22.4, 8.6), speed=1.18 + float(jitter[3]), phase=0.22),
            # 5) Dördüncü kavşak dikey kesici (x=13.3)
            self._make_patrol_worker(34, (13.30, 6.8), (13.30, 13.8), speed=1.06 + float(jitter[4]), phase=0.58),
            # 6) Sağ kavşak dikey kesici (x=19.5)
            self._make_patrol_worker(35, (19.50, 1.8), (19.50, 9.2), speed=1.04 + float(jitter[5]), phase=0.38),
            # Statik palet
            CircularObstacle(38, 6.5, 2.25, radius=0.28, is_dynamic=False, label="pallet"),
        ]

    def _make_patrol_worker(
        self,
        obs_id: int,
        pt_a: Tuple[float, float],
        pt_b: Tuple[float, float],
        speed: float,
        phase: float = 0.3,
    ) -> CircularObstacle:
        """İki nokta arasında sabit hızla devriye gezen dinamik engel oluşturur."""
        x = pt_a[0] + phase * (pt_b[0] - pt_a[0])
        y = pt_a[1] + phase * (pt_b[1] - pt_a[1])
        dx = pt_b[0] - pt_a[0]
        dy = pt_b[1] - pt_a[1]
        dist = max(1e-6, math.hypot(dx, dy))
        vx = speed * dx / dist
        vy = speed * dy / dist
        return CircularObstacle(
            obs_id=obs_id,
            x=x,
            y=y,
            radius=0.32,
            is_dynamic=True,
            vx=vx,
            vy=vy,
            waypoint_a=pt_a,
            waypoint_b=pt_b,
            speed_mps=speed,
            forward_dir=True,
            label="worker",
        )

    def step_dynamic_obstacles(self, dt: float) -> None:
        """Dinamik işçileri ve malzeme arabalarını devriye güzergahları boyunca ilerletir."""
        for obs in self.obstacles:
            if not obs.is_dynamic or obs.speed_mps <= 1e-6:
                continue
            target = obs.waypoint_b if obs.forward_dir else obs.waypoint_a
            dx = target[0] - obs.x
            dy = target[1] - obs.y
            dist = math.hypot(dx, dy)
            if dist <= obs.speed_mps * dt + 0.04:
                obs.forward_dir = not obs.forward_dir
                target = obs.waypoint_b if obs.forward_dir else obs.waypoint_a
                dx = target[0] - obs.x
                dy = target[1] - obs.y
                dist = max(1e-6, math.hypot(dx, dy))

            obs.vx = obs.speed_mps * (dx / dist)
            obs.vy = obs.speed_mps * (dy / dist)
            obs.x += obs.vx * dt
            obs.y += obs.vy * dt

    def get_obstacle_tuples(self) -> List[Tuple[int, float, float, float, float, float, bool]]:
        """Sensör ışın izleme modülü için hızlı tuple listesi döndürür."""
        return [
            (o.obs_id, o.x, o.y, o.vx, o.vy, o.radius, o.is_dynamic)
            for o in self.obstacles
        ]

    def check_collision(self, x: float, y: float, radius: float) -> Tuple[bool, str]:
        """
        Robot dairesel zarfının duvarlara veya engellere çarpıp çarpmadığını test eder.
        Dönüş: (çarpışma_var_mı, çarpışma_nedeni: "" | "WALL_COLLISION" | "OBSTACLE_COLLISION")
        """
        # 1. Duvar / Raf AABB çarpışma testi
        if self.wall_aabbs.size > 0:
            closest_x = np.clip(x, self.wall_aabbs[:, 0], self.wall_aabbs[:, 2])
            closest_y = np.clip(y, self.wall_aabbs[:, 1], self.wall_aabbs[:, 3])
            dist_sq = (x - closest_x) ** 2 + (y - closest_y) ** 2
            if bool(np.any(dist_sq < (radius * 0.94) ** 2)):
                return True, "WALL_COLLISION"

        # 2. Dinamik/statik engel çarpışma testi
        for obs in self.obstacles:
            dist = math.hypot(x - obs.x, y - obs.y)
            if dist < (radius * 0.92 + obs.radius):
                return True, "OBSTACLE_COLLISION"

        return False, ""

    def build_inflated_grid(self, inflation_radius_m: float) -> np.ndarray:
        """Yol planlayıcı (A*) için robot yarıçapına göre şişirilmiş 2B doluluk ızgarası üretir."""
        cols = int(round(self.width_m / GRID_RESOLUTION_M))
        rows = int(round(self.height_m / GRID_RESOLUTION_M))
        xs = (np.arange(cols) + 0.5) * GRID_RESOLUTION_M
        ys = (np.arange(rows) + 0.5) * GRID_RESOLUTION_M
        gx, gy = np.meshgrid(xs, ys)  # shape (rows, cols)

        occupied = np.zeros((rows, cols), dtype=bool)
        for w in self.walls:
            mask = (
                (gx >= w.xmin - inflation_radius_m)
                & (gx <= w.xmax + inflation_radius_m)
                & (gy >= w.ymin - inflation_radius_m)
                & (gy <= w.ymax + inflation_radius_m)
            )
            occupied |= mask
        return occupied

    def _build_static_occupancy_grid(self, inflation_m: float = 0.05) -> None:
        self.occupancy_grid = self.build_inflated_grid(inflation_m)
        self.free_cell_count = max(1, int(np.count_nonzero(~self.occupancy_grid)))

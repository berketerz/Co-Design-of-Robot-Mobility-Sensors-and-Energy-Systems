"""
2B Işın İzleme (Raycasting) Tabanlı Görüş Alanı (FoV), Kör Nokta Tespiti,
Çevresel Kapsama Hesabı ve Algılanan Engel Belleği Modülü.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Set, Tuple
import math
import numpy as np

from src.config import (
    GRID_RESOLUTION_M,
    SensorConeSpec,
    SensorSuiteSpec,
    WORLD_HEIGHT_M,
    WORLD_WIDTH_M,
)
from src.kinematics import normalize_angle


@dataclass
class PerceivedObstacle:
    """Sensörler tarafından FoV içinde gözlemlenen ve kısa süreli bellekte tutulan engel kaydı."""
    obs_id: int
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    last_seen_time: float
    is_dynamic: bool


@dataclass
class RaycastConeResult:
    """Görselleştirme ve analiz için tek bir sensör konisinin ışın izleme çıktısı."""
    cone_name: str
    origin_xy: Tuple[float, float]
    endpoints_xy: List[Tuple[float, float]]
    hit_distances: np.ndarray
    max_range_m: float


@dataclass
class BlindSpotThreat:
    """Aktif görüş alanı (FoV) dışında tehlikeli yakınlıkta bulunan engel uyarısı."""
    obs_id: int
    x: float
    y: float
    distance_m: float
    relative_angle_deg: float
    is_dynamic: bool


@dataclass
class SensorObservation:
    """Bir simülasyon adımındaki birleşik algılama çıktısı."""
    cone_results: List[RaycastConeResult] = field(default_factory=list)
    perceived_obstacles: List[PerceivedObstacle] = field(default_factory=list)
    blind_spot_threats: List[BlindSpotThreat] = field(default_factory=list)
    min_front_clearance_m: float = 10.0
    min_rear_clearance_m: float = 10.0
    env_coverage_pct: float = 0.0
    blind_spot_incidents_total: int = 0


class SensorSystem:
    """
    2B vektörel ışın izleme (raycasting), görüş konisi (FoV) oklüzyonu,
    kısa süreli engel belleği ve kör nokta olay sayacını yönetir.
    """

    def __init__(self, suite_spec: SensorSuiteSpec) -> None:
        self.spec = suite_spec
        self.grid_cols = int(round(WORLD_WIDTH_M / GRID_RESOLUTION_M))
        self.grid_rows = int(round(WORLD_HEIGHT_M / GRID_RESOLUTION_M))
        self.visited_cells: np.ndarray = np.zeros((self.grid_rows, self.grid_cols), dtype=bool)
        self.total_free_cells: int = self.grid_rows * self.grid_cols

        self.obstacle_memory: Dict[int, PerceivedObstacle] = {}
        self.blind_spot_incidents_total: int = 0
        self._blind_spot_cooldowns: Dict[int, float] = {}
        self.hazard_zone_radius_m: float = 1.65

    def reset(self, free_cell_count: int | None = None) -> None:
        """Bölüm başında kapsama haritasını ve algı belleğini sıfırlar."""
        self.visited_cells.fill(False)
        if free_cell_count is not None and free_cell_count > 0:
            self.total_free_cells = free_cell_count
        self.obstacle_memory.clear()
        self.blind_spot_incidents_total = 0
        self._blind_spot_cooldowns.clear()

    def sense(
        self,
        robot_x: float,
        robot_y: float,
        robot_theta: float,
        wall_aabbs: np.ndarray,
        obstacles: List[Tuple[int, float, float, float, float, float, bool]],
        sim_time: float,
    ) -> SensorObservation:
        """
        Tüm sensör konileri için 2B ışın izleme çalıştırır.
        wall_aabbs: (N, 4) boyutlu [xmin, ymin, xmax, ymax] duvar/raf dizisi
        obstacles: [(id, x, y, vx, vy, radius, is_dynamic), ...]
        """
        cone_results: List[RaycastConeResult] = []
        min_front = 10.0
        min_rear = 10.0

        cos_th = math.cos(robot_theta)
        sin_th = math.sin(robot_theta)

        obs_array = (
            np.array([(o[1], o[2], o[5]) for o in obstacles], dtype=np.float64)
            if obstacles
            else np.empty((0, 3), dtype=np.float64)
        )

        # 1. Her bir sensör konisi için vektörel ışın izleme
        for cone in self.spec.cones:
            ox = robot_x + cone.mount_offset_xy[0] * cos_th - cone.mount_offset_xy[1] * sin_th
            oy = robot_y + cone.mount_offset_xy[0] * sin_th + cone.mount_offset_xy[1] * cos_th

            center_rad = robot_theta + math.radians(cone.center_angle_deg)
            half_fov_rad = 0.5 * math.radians(cone.fov_deg)
            if cone.fov_deg >= 359.9:
                angles = np.linspace(center_rad - math.pi, center_rad + math.pi, cone.num_rays, endpoint=False)
            else:
                angles = np.linspace(center_rad - half_fov_rad, center_rad + half_fov_rad, cone.num_rays)

            ray_dx = np.cos(angles)
            ray_dy = np.sin(angles)

            dists = self._cast_rays_vectorized(
                ox, oy, ray_dx, ray_dy, cone.max_range_m, wall_aabbs, obs_array
            )

            end_x = ox + ray_dx * dists
            end_y = oy + ray_dy * dists
            endpoints = list(zip(end_x.tolist(), end_y.tolist()))

            # Çevresel kapsama (FoV içindeki taranan hücreleri işaretle)
            self._mark_covered_cells(ox, oy, ray_dx, ray_dy, dists)

            # Ön ve arka boşluk (clearance) ölçümü
            rel_angles = np.arctan2(np.sin(angles - robot_theta), np.cos(angles - robot_theta))
            front_mask = np.abs(rel_angles) <= math.radians(32.0)
            if np.any(front_mask):
                min_front = min(min_front, float(np.min(dists[front_mask])))

            rear_mask = np.abs(rel_angles) >= math.radians(148.0)
            if np.any(rear_mask):
                min_rear = min(min_rear, float(np.min(dists[rear_mask])))

            cone_results.append(
                RaycastConeResult(
                    cone_name=cone.name,
                    origin_xy=(ox, oy),
                    endpoints_xy=endpoints,
                    hit_distances=dists,
                    max_range_m=cone.max_range_m,
                )
            )

        # 2. Hangi engellerin gerçekten FoV içinde ve duvar oklüzyonundan arınmış olduğunu bul
        visible_ids: Set[int] = set()
        blind_spot_threats: List[BlindSpotThreat] = []

        for obs_id, ox_pos, oy_pos, ovx, ovy, orad, is_dyn in obstacles:
            dx = ox_pos - robot_x
            dy = oy_pos - robot_y
            center_dist = math.hypot(dx, dy)
            surface_dist = max(0.0, center_dist - orad)
            world_ang = math.atan2(dy, dx)
            rel_ang = normalize_angle(world_ang - robot_theta)

            in_any_cone = False
            for cone in self.spec.cones:
                sx = robot_x + cone.mount_offset_xy[0] * cos_th - cone.mount_offset_xy[1] * sin_th
                sy = robot_y + cone.mount_offset_xy[0] * sin_th + cone.mount_offset_xy[1] * cos_th
                sdx = ox_pos - sx
                sdy = oy_pos - sy
                sdist = math.hypot(sdx, sdy)
                if sdist - orad > cone.max_range_m:
                    continue

                sang = math.atan2(sdy, sdx)
                cone_center = robot_theta + math.radians(cone.center_angle_deg)
                ang_diff = abs(normalize_angle(sang - cone_center))
                if cone.fov_deg >= 359.9 or ang_diff <= 0.5 * math.radians(cone.fov_deg) + 0.04:
                    # Duvar oklüzyon kontrolü (sensörden engelin merkezine duvar kesiyor mu?)
                    if not self._is_occluded_by_walls(sx, sy, ox_pos, oy_pos, wall_aabbs):
                        in_any_cone = True
                        break

            if in_any_cone:
                visible_ids.add(obs_id)
                self.obstacle_memory[obs_id] = PerceivedObstacle(
                    obs_id=obs_id,
                    x=ox_pos,
                    y=oy_pos,
                    vx=ovx,
                    vy=ovy,
                    radius=orad,
                    last_seen_time=sim_time,
                    is_dynamic=is_dyn,
                )
            elif surface_dist <= self.hazard_zone_radius_m:
                # Kör noktada tehlikeli yakınlaşma tespit edildi!
                blind_spot_threats.append(
                    BlindSpotThreat(
                        obs_id=obs_id,
                        x=ox_pos,
                        y=oy_pos,
                        distance_m=surface_dist,
                        relative_angle_deg=math.degrees(rel_ang),
                        is_dynamic=is_dyn,
                    )
                )
                last_incident_t = self._blind_spot_cooldowns.get(obs_id, -999.0)
                if sim_time - last_incident_t >= 2.2:
                    self.blind_spot_incidents_total += 1
                    self._blind_spot_cooldowns[obs_id] = sim_time

        # 3. Kısa süreli engel belleğini güncelle (süresi dolanları temizle)
        expired_ids = [
            oid
            for oid, p_obs in self.obstacle_memory.items()
            if (sim_time - p_obs.last_seen_time) > self.spec.memory_decay_sec
        ]
        for oid in expired_ids:
            del self.obstacle_memory[oid]

        coverage_pct = min(
            100.0, 100.0 * float(np.count_nonzero(self.visited_cells)) / max(1, self.total_free_cells)
        )

        return SensorObservation(
            cone_results=cone_results,
            perceived_obstacles=list(self.obstacle_memory.values()),
            blind_spot_threats=blind_spot_threats,
            min_front_clearance_m=min_front,
            min_rear_clearance_m=min_rear,
            env_coverage_pct=coverage_pct,
            blind_spot_incidents_total=self.blind_spot_incidents_total,
        )

    def _cast_rays_vectorized(
        self,
        ox: float,
        oy: float,
        ray_dx: np.ndarray,
        ray_dy: np.ndarray,
        max_range: float,
        wall_aabbs: np.ndarray,
        obs_circles: np.ndarray,
    ) -> np.ndarray:
        """
        Vektörel Slab (Ray-AABB) ve Analitik Çember (Ray-Circle) kesişimi.
        N ışın x M duvar + K çember kesişimini < 0.2 ms içinde hesaplar.
        """
        num_rays = ray_dx.shape[0]
        min_t = np.full(num_rays, max_range, dtype=np.float64)

        # Saha dış sınırları
        inv_dx = np.where(np.abs(ray_dx) > 1e-9, 1.0 / np.where(np.abs(ray_dx) > 1e-9, ray_dx, 1.0), 1e12)
        inv_dy = np.where(np.abs(ray_dy) > 1e-9, 1.0 / np.where(np.abs(ray_dy) > 1e-9, ray_dy, 1.0), 1e12)

        # AABB Duvarlar / Raflar: shape (M, 4) -> [xmin, ymin, xmax, ymax]
        if wall_aabbs.size > 0:
            # Boyutlar: rays (R, 1), walls (1, M)
            idx = inv_dx[:, None]
            idy = inv_dy[:, None]

            tx1 = (wall_aabbs[None, :, 0] - ox) * idx
            tx2 = (wall_aabbs[None, :, 2] - ox) * idx
            tmin_x = np.minimum(tx1, tx2)
            tmax_x = np.maximum(tx1, tx2)

            ty1 = (wall_aabbs[None, :, 1] - oy) * idy
            ty2 = (wall_aabbs[None, :, 3] - oy) * idy
            tmin_y = np.minimum(ty1, ty2)
            tmax_y = np.maximum(ty1, ty2)

            t_enter = np.maximum(tmin_x, tmin_y)
            t_exit = np.minimum(tmax_x, tmax_y)

            valid = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter < max_range)
            hit_t = np.where(valid, np.maximum(t_enter, 0.0), max_range)
            min_t = np.minimum(min_t, np.min(hit_t, axis=1))

        # Dairesel Engeller (Dinamik işçiler/arabalar + statik paletler): shape (K, 3) -> [cx, cy, r]
        if obs_circles.size > 0:
            fx = obs_circles[None, :, 0] - ox  # (1, K)
            fy = obs_circles[None, :, 1] - oy  # (1, K)
            rad = obs_circles[None, :, 2]      # (1, K)

            proj = ray_dx[:, None] * fx + ray_dy[:, None] * fy  # (R, K)
            f_sq = fx * fx + fy * fy
            disc = rad * rad - (f_sq - proj * proj)

            valid_c = (proj > 0.0) & (disc >= 0.0)
            sqrt_disc = np.sqrt(np.maximum(disc, 0.0))
            t_circle = np.where(valid_c, np.maximum(0.0, proj - sqrt_disc), max_range)
            min_t = np.minimum(min_t, np.min(t_circle, axis=1))

        return np.clip(min_t, 0.0, max_range)

    def _is_occluded_by_walls(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        wall_aabbs: np.ndarray,
    ) -> bool:
        """(x0, y0) -> (x1, y1) doğru parçasının herhangi bir duvar AABB'si tarafından kesilip kesilmediğini kontrol eder."""
        if wall_aabbs.size == 0:
            return False
        dx = x1 - x0
        dy = y1 - y0
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            return False
        rdx = np.array([dx / seg_len], dtype=np.float64)
        rdy = np.array([dy / seg_len], dtype=np.float64)
        hit = self._cast_rays_vectorized(
            x0, y0, rdx, rdy, seg_len, wall_aabbs, np.empty((0, 3), dtype=np.float64)
        )
        return bool(hit[0] < seg_len - 0.08)

    def _mark_covered_cells(
        self,
        ox: float,
        oy: float,
        ray_dx: np.ndarray,
        ray_dy: np.ndarray,
        dists: np.ndarray,
    ) -> None:
        """Işın boyunca örneklenen noktaları çevresel kapsama ızgarasında ziyaret edildi olarak işaretler."""
        sample_steps = np.linspace(0.15, 1.0, 8)
        # (R, S) matrisleri
        r_dists = dists[:, None] * sample_steps[None, :]
        xs = ox + ray_dx[:, None] * r_dists
        ys = oy + ray_dy[:, None] * r_dists

        cols = np.clip((xs / GRID_RESOLUTION_M).astype(np.int32), 0, self.grid_cols - 1)
        rows = np.clip((ys / GRID_RESOLUTION_M).astype(np.int32), 0, self.grid_rows - 1)
        self.visited_cells[rows, cols] = True

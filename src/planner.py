"""
Hareketlilik-Duyarlı Küresel Yol Planlama (A*) ve Algılanan Haritaya Dayalı
Yerel Hareket Denetleyicisi (DiffDrive, Ackermann K-Dönüşlü Bisiklet ve Mecanum Holonomik).
"""

from typing import Dict, List, Optional, Tuple
import heapq
import math
import numpy as np

from src.config import (
    GRID_RESOLUTION_M,
    MobilitySpec,
    MobilityType,
    WORLD_HEIGHT_M,
    WORLD_WIDTH_M,
)
from src.environment import IndustrialEnvironment
from src.kinematics import ControlCommand, KinematicState, normalize_angle
from src.sensors import PerceivedObstacle, SensorObservation


class MobilityAwarePlanner:
    """
    1) Bilinen tesis duvarları + sensörlerin algıladığı statik/yarı-statik engeller üzerinde
       8-komşuluklu A* küresel yol planlaması yapar.
    2) Hareketlilik tipine özgü yerel kontrolcü çalıştırır:
       - DIFF_DRIVE: Büyük yönelim hatasında yerinde dönüş (pivot) + yumuşak yay takibi.
       - ACKERMANN: Saf takip (Pure Pursuit) + R_min kısıtı aşıldığında veya ön duvar/engel
         sıkışmasında çok noktalı ileri-geri (K-turn) manevra durum makinesi.
       - MECANUM: Gövde yönelimini koruyarak veya yumuşak hizalayarak eşzamanlı (vx, vy, omega)
         omnidireksiyonel kayma (strafe) takibi ve yanal engelden kaçınma.
    3) Yalnızca sensör FoV'u içinde algılanan (veya kısa süreli bellekteki) engellere
       karşı yerel potansiyel itme / hız azaltma uygular!
    """

    def __init__(self, mobility_spec: MobilitySpec, env: IndustrialEnvironment) -> None:
        self.spec = mobility_spec
        self.env = env
        self.cols = int(round(WORLD_WIDTH_M / GRID_RESOLUTION_M))
        self.rows = int(round(WORLD_HEIGHT_M / GRID_RESOLUTION_M))

        # Şişirme payı: koridor merkezinde güvenli kalmak için robot yarıçapı + marj
        margin = 0.16
        self.base_grid: np.ndarray = env.build_inflated_grid(
            mobility_spec.collision_radius_m + margin
        )
        # Dar cepler için esnek yedek ızgara
        self.tight_grid: np.ndarray = env.build_inflated_grid(
            mobility_spec.collision_radius_m + 0.08
        )

        self.current_path: List[Tuple[float, float]] = []
        self.waypoint_idx: int = 0
        self.replan_count: int = 0
        self._last_replan_time: float = -99.0
        self._known_static_obs_ids: set[int] = set()

        # Ackermann K-dönüş (ileri-geri manevra) durum değişkenleri
        self._reverse_timer: float = 0.0
        self._reverse_steer_sign: float = 1.0
        self._stuck_timer: float = 0.0
        self._last_progress_pos: Tuple[float, float] = (0.0, 0.0)

    def reset(self, env: IndustrialEnvironment) -> None:
        """Yeni ortam veya bölüm başında planlayıcı durumunu sıfırlar."""
        self.env = env
        self.base_grid = env.build_inflated_grid(self.spec.collision_radius_m + 0.16)
        self.tight_grid = env.build_inflated_grid(self.spec.collision_radius_m + 0.08)
        self.current_path = []
        self.waypoint_idx = 0
        self.replan_count = 0
        self._last_replan_time = -99.0
        self._known_static_obs_ids.clear()
        self._reverse_timer = 0.0
        self._stuck_timer = 0.0
        self._last_progress_pos = (0.0, 0.0)

    def compute_command(
        self,
        state: KinematicState,
        goal_xy: Tuple[float, float],
        obs: SensorObservation,
        sim_time: float,
        dt: float,
    ) -> ControlCommand:
        """Algılanan engelleri hesaba katarak bir sonraki hız/direksiyon komutunu üretir."""
        # 1. Yeni algılanan statik palet varsa veya yol boşsa A* ile yeniden planla
        newly_seen_static = False
        for p_obs in obs.perceived_obstacles:
            if not p_obs.is_dynamic and p_obs.obs_id not in self._known_static_obs_ids:
                if self._path_intersects_circle(p_obs.x, p_obs.y, p_obs.radius + self.spec.collision_radius_m + 0.14):
                    newly_seen_static = True
                self._known_static_obs_ids.add(p_obs.obs_id)

        need_initial_plan = len(self.current_path) == 0
        if need_initial_plan or (newly_seen_static and (sim_time - self._last_replan_time) > 0.6):
            self.plan_global_path((state.x, state.y), goal_xy, obs.perceived_obstacles)
            self._last_replan_time = sim_time
            if not need_initial_plan:
                self.replan_count += 1

        # Sıkışma kontrolü (ilerleme yoksa yeniden planla veya geri çekil)
        moved_dist = math.hypot(state.x - self._last_progress_pos[0], state.y - self._last_progress_pos[1])
        if moved_dist > 0.18:
            self._last_progress_pos = (state.x, state.y)
            self._stuck_timer = 0.0
        else:
            self._stuck_timer += dt

        if self._stuck_timer > 2.4 and (sim_time - self._last_replan_time) > 1.2:
            self.plan_global_path((state.x, state.y), goal_xy, obs.perceived_obstacles, include_dynamic=True)
            self._last_replan_time = sim_time
            self.replan_count += 1
            self._stuck_timer = 0.0
            if self.spec.mobility_type == MobilityType.ACKERMANN and self._reverse_timer <= 0.0:
                self._reverse_timer = 1.25

        # 2. Yol üzerindeki aktif takip noktasını (lookahead) seç
        lookahead_dist = self._get_lookahead_distance()
        target_pt = self._advance_and_get_lookahead(state.x, state.y, goal_xy, lookahead_dist)

        # 3. Algılanan dinamik ve yakın engellerden reaktif kaçınma vektörü (dünya ekseninde)
        avoid_wx, avoid_wy, speed_scale = self._compute_perceived_avoidance(state, obs)

        # 4. Hareketlilik mimarisine özel kontrol yasası
        if self.spec.mobility_type == MobilityType.MECANUM:
            return self._control_mecanum(state, target_pt, goal_xy, avoid_wx, avoid_wy, speed_scale)
        if self.spec.mobility_type == MobilityType.DIFF_DRIVE:
            return self._control_diff_drive(state, target_pt, goal_xy, avoid_wx, avoid_wy, speed_scale, obs)
        return self._control_ackermann(state, target_pt, goal_xy, avoid_wx, avoid_wy, speed_scale, obs, dt)

    def _get_lookahead_distance(self) -> float:
        if self.spec.mobility_type == MobilityType.MECANUM:
            return 0.45
        if self.spec.mobility_type == MobilityType.DIFF_DRIVE:
            return 0.45
        return 0.85  # Ackermann için yay takibi

    def plan_global_path(
        self,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        perceived_obstacles: List[PerceivedObstacle],
        include_dynamic: bool = False,
    ) -> None:
        """Şişirilmiş ızgara üzerinde A* çalıştırır ve yolu düzleştirir."""
        grid = self._augment_grid_with_perceived(self.base_grid, perceived_obstacles, include_dynamic)
        raw_path = self._astar(grid, start_xy, goal_xy)
        if not raw_path:
            grid_tight = self._augment_grid_with_perceived(self.tight_grid, perceived_obstacles, False)
            raw_path = self._astar(grid_tight, start_xy, goal_xy)

        if raw_path:
            self.current_path = self._smooth_path(raw_path, grid)
            self.current_path[-1] = goal_xy
        else:
            self.current_path = [goal_xy]
        self.waypoint_idx = 0

    def _augment_grid_with_perceived(
        self,
        static_grid: np.ndarray,
        perceived_obstacles: List[PerceivedObstacle],
        include_dynamic: bool,
    ) -> np.ndarray:
        grid = static_grid.copy()
        if not perceived_obstacles:
            return grid

        xs = (np.arange(self.cols) + 0.5) * GRID_RESOLUTION_M
        ys = (np.arange(self.rows) + 0.5) * GRID_RESOLUTION_M
        gx, gy = np.meshgrid(xs, ys)

        for p_obs in perceived_obstacles:
            if p_obs.is_dynamic and not include_dynamic:
                continue
            inf_r = p_obs.radius + self.spec.collision_radius_m + 0.10
            mask = ((gx - p_obs.x) ** 2 + (gy - p_obs.y) ** 2) <= (inf_r ** 2)
            grid |= mask
        return grid

    def _world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        col = int(np.clip(x / GRID_RESOLUTION_M, 0, self.cols - 1))
        row = int(np.clip(y / GRID_RESOLUTION_M, 0, self.rows - 1))
        return row, col

    def _cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        return (col + 0.5) * GRID_RESOLUTION_M, (row + 0.5) * GRID_RESOLUTION_M

    def _nearest_free_cell(self, grid: np.ndarray, row: int, col: int) -> Tuple[int, int]:
        if not grid[row, col]:
            return row, col
        for rad in range(1, 7):
            best: Optional[Tuple[int, int]] = None
            best_d = 1e9
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    nr, nc = row + dr, col + dc
                    if 0 <= nr < self.rows and 0 <= nc < self.cols and not grid[nr, nc]:
                        d = dr * dr + dc * dc
                        if d < best_d:
                            best_d = d
                            best = (nr, nc)
            if best is not None:
                return best
        return row, col

    def _astar(
        self,
        grid: np.ndarray,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
    ) -> List[Tuple[float, float]]:
        sr, sc = self._nearest_free_cell(grid, *self._world_to_cell(*start_xy))
        gr, gc = self._nearest_free_cell(grid, *self._world_to_cell(*goal_xy))

        if (sr, sc) == (gr, gc):
            return [goal_xy]

        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
        ]

        # Duvarlardan uzak durmayı hafifçe teşvik eden güvenlik maliyeti (Ackermann virajlarını rahatlatır)
        open_heap: List[Tuple[float, int, int]] = []
        heapq.heappush(open_heap, (0.0, sr, sc))
        g_cost: Dict[Tuple[int, int], float] = {(sr, sc): 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

        while open_heap:
            _, r, c = heapq.heappop(open_heap)
            if (r, c) == (gr, gc):
                cells: List[Tuple[int, int]] = []
                cur = (gr, gc)
                while cur in came_from:
                    cells.append(cur)
                    cur = came_from[cur]
                cells.reverse()
                return [self._cell_to_world(cr, cc) for cr, cc in cells]

            base_g = g_cost[(r, c)]
            for dr, dc, step_cost in neighbors:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < self.rows and 0 <= nc < self.cols):
                    continue
                if grid[nr, nc]:
                    continue
                # Köşe kesmeyi (diagonal corner cutting) önle
                if dr != 0 and dc != 0 and (grid[r + dr, c] or grid[r, c + dc]):
                    continue

                wall_penalty = 0.0
                for wr, wc in ((nr - 1, nc), (nr + 1, nc), (nr, nc - 1), (nr, nc + 1)):
                    if 0 <= wr < self.rows and 0 <= wc < self.cols and grid[wr, wc]:
                        wall_penalty += 0.22

                tentative_g = base_g + step_cost + wall_penalty
                if tentative_g < g_cost.get((nr, nc), 1e12):
                    g_cost[(nr, nc)] = tentative_g
                    came_from[(nr, nc)] = (r, c)
                    h = math.hypot(gr - nr, gc - nc)
                    heapq.heappush(open_heap, (tentative_g + h, nr, nc))

        return []

    def _smooth_path(
        self,
        path: List[Tuple[float, float]],
        grid: np.ndarray,
    ) -> List[Tuple[float, float]]:
        """Görüş hattı (line-of-sight) kontrolüyle gereksiz zikzak düğümlerini sadeleştirir."""
        if len(path) <= 2:
            return path
        smoothed = [path[0]]
        idx = 0
        while idx < len(path) - 1:
            next_idx = idx + 1
            # Çok uzun segmentler yerel takibi bozmasın diye en fazla 5 düğüm ileri atla
            max_jump = min(len(path) - 1, idx + 4)
            for cand in range(max_jump, idx + 1, -1):
                if self._grid_line_free(grid, path[idx], path[cand]):
                    next_idx = cand
                    break
            smoothed.append(path[next_idx])
            idx = next_idx
        return smoothed

    def _grid_line_free(
        self,
        grid: np.ndarray,
        p0: Tuple[float, float],
        p1: Tuple[float, float],
    ) -> bool:
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        steps = max(2, int(dist / (0.45 * GRID_RESOLUTION_M)))
        for i in range(1, steps + 1):
            t = i / steps
            x = p0[0] + t * (p1[0] - p0[0])
            y = p0[1] + t * (p1[1] - p0[1])
            r, c = self._world_to_cell(x, y)
            if grid[r, c]:
                return False
        return True

    def _path_intersects_circle(self, cx: float, cy: float, rad: float) -> bool:
        for px, py in self.current_path[self.waypoint_idx : self.waypoint_idx + 8]:
            if math.hypot(px - cx, py - cy) <= rad:
                return True
        return False

    def _advance_and_get_lookahead(
        self,
        rx: float,
        ry: float,
        goal_xy: Tuple[float, float],
        lookahead_m: float,
    ) -> Tuple[float, float]:
        if not self.current_path:
            return goal_xy

        while self.waypoint_idx < len(self.current_path) - 1:
            wx, wy = self.current_path[self.waypoint_idx]
            if math.hypot(wx - rx, wy - ry) < lookahead_m * 0.72:
                self.waypoint_idx += 1
            else:
                break

        for idx in range(self.waypoint_idx, len(self.current_path)):
            wx, wy = self.current_path[idx]
            if math.hypot(wx - rx, wy - ry) >= lookahead_m:
                return (wx, wy)

        return self.current_path[-1]

    def _compute_perceived_avoidance(
        self,
        state: KinematicState,
        obs: SensorObservation,
    ) -> Tuple[float, float, float]:
        """
        YALNIZCA robotun sensör FoV'u ile algıladığı engellerden (obs.perceived_obstacles)
        kaynaklanan yapay potansiyel itme vektörü ve En Yakın Yaklaşım Noktası (CPA)
        tabanlı öngörülü hız azaltma/yol verme ölçeği üretir.
        Kör noktadaki engeller burada BİLİNMEZ; bu sayede sensör FoV farkı gerçekçi ortaya çıkar!
        """
        rep_wx = 0.0
        rep_wy = 0.0
        speed_scale = 1.0

        # Kısa menzilli koridor duvar tampon koruması (duvara sürtmeyi önler)
        if self.env.wall_aabbs.size > 0:
            cx_arr = np.clip(state.x, self.env.wall_aabbs[:, 0], self.env.wall_aabbs[:, 2])
            cy_arr = np.clip(state.y, self.env.wall_aabbs[:, 1], self.env.wall_aabbs[:, 3])
            dx_arr = state.x - cx_arr
            dy_arr = state.y - cy_arr
            dists = np.hypot(dx_arr, dy_arr)
            wall_buf = self.spec.collision_radius_m + 0.19
            close_mask = (dists < wall_buf) & (dists > 1e-5)
            if np.any(close_mask):
                for wx_d, wy_d, wd in zip(dx_arr[close_mask], dy_arr[close_mask], dists[close_mask]):
                    push = 0.95 * (wall_buf - float(wd)) / max(0.05, float(wd) - self.spec.collision_radius_m + 0.05)
                    push = min(1.3, max(0.0, push))
                    rep_wx += push * (float(wx_d) / float(wd))
                    rep_wy += push * (float(wy_d) / float(wd))

        # Robotun mevcut dünya ekseni hız vektörü
        cos_t = math.cos(state.theta)
        sin_t = math.sin(state.theta)
        rvx = state.vx_body * cos_t - state.vy_body * sin_t
        rvy = state.vx_body * sin_t + state.vy_body * cos_t

        influence_dist = 2.60
        for p_obs in obs.perceived_obstacles:
            # 1) Dinamik engeller için En Yakın Yaklaşım Noktası (CPA / TTC) öngörülü yol verme
            if p_obs.is_dynamic:
                rel_px = p_obs.x - state.x
                rel_py = p_obs.y - state.y
                # Robotun nominal ileri hareket yönü varsayımıyla bağıl hız
                nom_rvx = rvx if math.hypot(rvx, rvy) > 0.25 else 0.9 * cos_t
                nom_rvy = rvy if math.hypot(rvx, rvy) > 0.25 else 0.9 * sin_t
                rel_vx = p_obs.vx - nom_rvx
                rel_vy = p_obs.vy - nom_rvy
                rel_v_sq = rel_vx * rel_vx + rel_vy * rel_vy
                if rel_v_sq > 0.04:
                    t_cpa = -(rel_px * rel_vx + rel_py * rel_vy) / rel_v_sq
                    if 0.0 < t_cpa < 2.8:
                        cpa_x = rel_px + rel_vx * t_cpa
                        cpa_y = rel_py + rel_vy * t_cpa
                        d_cpa = math.hypot(cpa_x, cpa_y)
                        safe_rad = self.spec.collision_radius_m + p_obs.radius + 0.42
                        if d_cpa < safe_rad:
                            # Çarpışma rotasında algılanan dinamik engele öncelik/yol ver (frenle)
                            speed_scale = min(speed_scale, max(0.05, (d_cpa / safe_rad) ** 3 * 0.35))

            pred_horizon = 0.50 if p_obs.is_dynamic else 0.0
            ox = p_obs.x + p_obs.vx * pred_horizon
            oy = p_obs.y + p_obs.vy * pred_horizon

            dx = state.x - ox
            dy = state.y - oy
            center_dist = math.hypot(dx, dy)
            clearance = center_dist - (self.spec.collision_radius_m + p_obs.radius)

            if clearance < influence_dist and center_dist > 1e-5:
                safe_c = max(0.08, clearance)
                gain = 0.65 if p_obs.is_dynamic else 0.48
                strength = gain * ((1.0 / safe_c) - (1.0 / influence_dist)) / (safe_c + 0.30)
                strength = min(1.6, max(0.0, strength))

                ux = dx / center_dist
                uy = dy / center_dist

                if p_obs.is_dynamic:
                    perp_x, perp_y = -uy, ux
                    side = 1.0 if (dx * (-p_obs.vy) + dy * p_obs.vx) >= 0.0 else -1.0
                    rep_wx += strength * (0.65 * ux + 0.50 * side * perp_x)
                    rep_wy += strength * (0.65 * uy + 0.50 * side * perp_y)
                else:
                    rep_wx += strength * ux
                    rep_wy += strength * uy

                if clearance < 0.90:
                    speed_scale = min(speed_scale, max(0.10, clearance / 0.90))

        return rep_wx, rep_wy, speed_scale

    def _control_mecanum(
        self,
        state: KinematicState,
        target_pt: Tuple[float, float],
        goal_xy: Tuple[float, float],
        avoid_wx: float,
        avoid_wy: float,
        speed_scale: float,
    ) -> ControlCommand:
        """
        Mecanum Holonomik Kontrolcü:
        Dünya eksenindeki hedef + kaçınma vektörünü doğrudan gövde (vx, vy) bileşenlerine
        dönüştürür. Dar ceplere dönerken zaman kaybetmeden yanal (strafe) kayabilir.
        """
        dx = target_pt[0] - state.x
        dy = target_pt[1] - state.y
        dist_target = max(1e-5, math.hypot(dx, dy))
        dist_goal = math.hypot(goal_xy[0] - state.x, goal_xy[1] - state.y)

        desired_speed = min(self.spec.v_max_mps, max(0.25, 1.45 * dist_goal)) * speed_scale
        des_wx = (dx / dist_target) * desired_speed + avoid_wx * 0.75
        des_wy = (dy / dist_target) * desired_speed + avoid_wy * 0.75

        # Dünya hızını gövde (vx, vy) eksenine izdüşür
        cos_t = math.cos(state.theta)
        sin_t = math.sin(state.theta)
        vx_body = des_wx * cos_t + des_wy * sin_t
        vy_body = -des_wx * sin_t + des_wy * cos_t

        # Sensör görüşünü hareket yönüne hizalamak için yumuşak yönelim takibi
        # (ancak çok yakın hedefte/dar cepte gereksiz dönmeyi bastırarak saf strafe yapar)
        if dist_goal > 1.15:
            motion_heading = math.atan2(des_wy, des_wx)
            heading_err = normalize_angle(motion_heading - state.theta)
            omega_cmd = 1.65 * heading_err
        else:
            omega_cmd = 0.0

        return ControlCommand(
            vx_cmd=max(-self.spec.v_reverse_max_mps, min(self.spec.v_max_mps, vx_body)),
            vy_cmd=max(-self.spec.vy_max_mps, min(self.spec.vy_max_mps, vy_body)),
            omega_cmd=max(-self.spec.omega_max_radps, min(self.spec.omega_max_radps, omega_cmd)),
        )

    def _control_diff_drive(
        self,
        state: KinematicState,
        target_pt: Tuple[float, float],
        goal_xy: Tuple[float, float],
        avoid_wx: float,
        avoid_wy: float,
        speed_scale: float,
        obs: SensorObservation,
    ) -> ControlCommand:
        """
        Diferansiyel Sürüş Kontrolcüsü:
        Yönelim hatası > 48° olduğunda doğrusal hızı sıfırlayıp yerinde döner (R_min = 0),
        hizalandıktan sonra yumuşak oransal açısal hızla ilerler.
        """
        dx = (target_pt[0] - state.x) + 0.55 * avoid_wx
        dy = (target_pt[1] - state.y) + 0.55 * avoid_wy
        dist_goal = math.hypot(goal_xy[0] - state.x, goal_xy[1] - state.y)

        desired_heading = math.atan2(dy, dx)
        heading_err = normalize_angle(desired_heading - state.theta)
        abs_err = abs(heading_err)

        # Keskin köşede yerinde dönüş (pivot in-place)
        if abs_err > math.radians(48.0):
            vx_cmd = 0.0
            omega_cmd = math.copysign(min(self.spec.omega_max_radps, 2.3 * abs_err), heading_err)
        else:
            turn_slowdown = max(0.20, math.cos(abs_err) ** 1.6)
            base_v = min(self.spec.v_max_mps, max(0.22, 1.40 * dist_goal))
            vx_cmd = base_v * turn_slowdown * speed_scale

            # Ön mesafe çok daraldıysa frenle ve dön
            if obs.min_front_clearance_m < self.spec.collision_radius_m + 0.22:
                vx_cmd = min(vx_cmd, 0.08)

            omega_cmd = 2.55 * heading_err

        return ControlCommand(
            vx_cmd=vx_cmd,
            vy_cmd=0.0,
            omega_cmd=max(-self.spec.omega_max_radps, min(self.spec.omega_max_radps, omega_cmd)),
        )

    def _control_ackermann(
        self,
        state: KinematicState,
        target_pt: Tuple[float, float],
        goal_xy: Tuple[float, float],
        avoid_wx: float,
        avoid_wy: float,
        speed_scale: float,
        obs: SensorObservation,
        dt: float,
    ) -> ControlCommand:
        """
        Ackermann Bisiklet Kontrolcüsü (Pure Pursuit + Çok Noktalı K-Dönüş Durum Makinesi):
        R_min = L / tan(delta_max) kısıtı nedeniyle dar koridorlarda tek seferde dönülemediğinde
        ters direksiyon açısıyla geri manevra (K-turn) uygular. Geri giderken arka sensör
        varsa arka boşluğu denetler; MINIMAL sensörde arka kör nokta çarpışma riski doğar!
        """
        L = self.spec.wheelbase_m
        delta_max = self.spec.max_steer_angle_rad
        r_min = self.spec.min_turning_radius_m

        dx_w = (target_pt[0] - state.x) + 0.50 * avoid_wx
        dy_w = (target_pt[1] - state.y) + 0.50 * avoid_wy
        dist_goal = math.hypot(goal_xy[0] - state.x, goal_xy[1] - state.y)

        # Hedefi gövde koordinat sistemine çevir
        cos_t = math.cos(state.theta)
        sin_t = math.sin(state.theta)
        local_x = dx_w * cos_t + dy_w * sin_t
        local_y = -dx_w * sin_t + dy_w * cos_t

        heading_err = math.atan2(local_y, local_x)
        abs_err = abs(heading_err)
        ld_sq = max(0.20, local_x * local_x + local_y * local_y)

        # Hedef R_min içindeki erişilemez kör daireye düştü mü veya ön duvar tıkadı mı?
        # Bisiklet modelinde yanal dönüş dairesi merkezleri (0, +R_min) ve (0, -R_min) noktalarıdır.
        inside_unreachable_turn_circle = (
            (local_x < 0.35 and abs_err > math.radians(62.0))
            or (
                abs(local_y) > 0.15
                and (local_x ** 2 + (abs(local_y) - r_min) ** 2) < (r_min * 0.86) ** 2
                and abs_err > math.radians(42.0)
            )
        )
        front_blocked = obs.min_front_clearance_m < (self.spec.collision_radius_m + 0.26)

        # K-dönüş (geri manevra) tetikleme
        if self._reverse_timer <= 0.0 and (inside_unreachable_turn_circle or (front_blocked and abs_err > math.radians(25.0))):
            self._reverse_timer = 1.15
            self._reverse_steer_sign = 1.0 if heading_err >= 0.0 else -1.0

        if self._reverse_timer > 0.0:
            self._reverse_timer -= dt
            # Arka sensörü olan paketler (BALANCED / FULL_360) arkada engel görünce geri çarpmayı durdurur!
            # MINIMAL pakette min_rear_clearance_m = 10.0 kalır (arka kör nokta!)
            if obs.min_rear_clearance_m < (self.spec.collision_radius_m + 0.18):
                self._reverse_timer = 0.0
            else:
                # Ters yöne tam direksiyon kırarak geri çekil (3 noktalı K-dönüşü)
                rev_steer = -self._reverse_steer_sign * delta_max
                rev_speed = -min(self.spec.v_reverse_max_mps, 0.58)
                return ControlCommand(vx_cmd=rev_speed, vy_cmd=0.0, omega_cmd=0.0, steer_cmd=rev_steer)

        # İleri Pure Pursuit direksiyon yasası: delta = atan(2 * L * y_local / L_d^2)
        curvature = (2.0 * local_y) / ld_sq
        steer_cmd = math.atan(L * curvature)
        steer_cmd = max(-delta_max, min(delta_max, steer_cmd))

        # Keskin virajda ve dar ön mesafede hızı kontrollü düşür
        steer_ratio = abs(steer_cmd) / max(1e-4, delta_max)
        corner_factor = 1.0 - 0.52 * steer_ratio
        base_v = min(self.spec.v_max_mps, max(0.30, 1.55 * dist_goal))
        vx_cmd = base_v * corner_factor * speed_scale

        if obs.min_front_clearance_m < 1.15:
            vx_cmd *= max(0.25, (obs.min_front_clearance_m - self.spec.collision_radius_m) / 0.85)

        return ControlCommand(
            vx_cmd=max(0.15, vx_cmd),
            vy_cmd=0.0,
            omega_cmd=0.0,
            steer_cmd=steer_cmd,
        )

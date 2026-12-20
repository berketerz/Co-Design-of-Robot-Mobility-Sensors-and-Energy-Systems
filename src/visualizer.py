"""
Pygame Tabanlı Endüstriyel Karanlık Tema (60 FPS) Görselleştirici:
Tesis kat planı, gerçekçi tekerlek/direksiyon/Mecanum makara geometrisi,
canlı 2B ışın izlemeli (raycasted) yarı saydam FoV poligonları, kör nokta uyarıları ve Türkçe HUD.
"""

from typing import Tuple
import math
import pygame

from src.config import MobilityType, SensorSuiteType
from src.environment import IndustrialEnvironment
from src.robot import EpisodeStatus, IntegratedRobot


# Endüstriyel koyu renk paleti
COLOR_BG = (15, 19, 26)
COLOR_FLOOR = (22, 28, 38)
COLOR_GRID = (31, 39, 52)
COLOR_BORDER_WALL = (71, 85, 105)
COLOR_RACK_FILL = (45, 57, 75)
COLOR_RACK_EDGE = (94, 114, 140)
COLOR_DOCK_FILL = (38, 62, 82)
COLOR_DOCK_EDGE = (56, 189, 248)

COLOR_HUD_BG = (19, 24, 34)
COLOR_CARD_BG = (27, 35, 48)
COLOR_CARD_BORDER = (48, 61, 82)
COLOR_TEXT_PRIMARY = (236, 242, 250)
COLOR_TEXT_MUTED = (148, 163, 184)

COLOR_CYAN = (34, 211, 238)
COLOR_GREEN = (52, 211, 153)
COLOR_AMBER = (251, 191, 36)
COLOR_RED = (248, 113, 113)
COLOR_PURPLE = (192, 132, 252)


class SimulationVisualizer:
    """
    24m x 16m endüstriyel tesisi, robot şasisini, FoV konilerini ve canlı telemetri HUD panelini çizer.
    """

    WINDOW_W = 1320
    WINDOW_H = 810

    MAP_OFFSET_X = 20
    MAP_OFFSET_Y = 66
    SCALE_PX_PER_M = 37.5  # 24m -> 900px, 16m -> 600px
    MAP_W_PX = 900
    MAP_H_PX = 600

    HUD_X = 938
    HUD_Y = 16
    HUD_W = 366
    HUD_H = 778

    def __init__(self, headless: bool = False) -> None:
        self.headless = headless
        pygame.init()
        pygame.font.init()

        flags = pygame.HIDDEN if headless else 0
        self.screen = pygame.display.set_mode((self.WINDOW_W, self.WINDOW_H), flags)
        pygame.display.set_caption(
            "Konu 25: Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı (Co-Design)"
        )

        self.fov_surface = pygame.Surface((self.MAP_W_PX, self.MAP_H_PX), pygame.SRCALPHA)

        self.font_title = pygame.font.SysFont("segoeui", 19, bold=True)
        self.font_section = pygame.font.SysFont("segoeui", 14, bold=True)
        self.font_body = pygame.font.SysFont("segoeui", 13, bold=False)
        self.font_mono = pygame.font.SysFont("consolas", 13, bold=True)
        self.font_small = pygame.font.SysFont("segoeui", 12, bold=False)

        self.show_fov_overlay: bool = True

    def world_to_screen(self, wx: float, wy: float) -> Tuple[int, int]:
        """Dünya koordinatlarını (m, sol-alt orijin) Pygame ekran piksellerine çevirir."""
        sx = int(round(self.MAP_OFFSET_X + wx * self.SCALE_PX_PER_M))
        sy = int(round(self.MAP_OFFSET_Y + self.MAP_H_PX - wy * self.SCALE_PX_PER_M))
        return sx, sy

    def world_to_fov_local(self, wx: float, wy: float) -> Tuple[int, int]:
        """FoV saydam yüzeyi üzerindeki yerel piksel koordinatlarını döndürür."""
        lx = int(round(wx * self.SCALE_PX_PER_M))
        ly = int(round(self.MAP_H_PX - wy * self.SCALE_PX_PER_M))
        return lx, ly

    def render(
        self,
        env: IndustrialEnvironment,
        robot: IntegratedRobot,
        paused: bool = False,
    ) -> None:
        """Tüm sahneyi, FoV katmanını, robotu, HUD panelini ve kontrol çubuğunu ekrana çizer."""
        self.screen.fill(COLOR_BG)

        self._draw_top_header(env, robot, paused)
        self._draw_facility_floor(env)
        if self.show_fov_overlay:
            self._draw_fov_cones(robot)
        self._draw_paths_and_stations(env, robot)
        self._draw_obstacles(env, robot)
        self._draw_robot_geometry(robot)
        self._draw_hud_panel(env, robot, paused)
        self._draw_bottom_controls()

        pygame.display.flip()

    def _draw_top_header(
        self,
        env: IndustrialEnvironment,
        robot: IntegratedRobot,
        paused: bool,
    ) -> None:
        header_rect = pygame.Rect(self.MAP_OFFSET_X, 14, self.MAP_W_PX, 42)
        pygame.draw.rect(self.screen, COLOR_CARD_BG, header_rect, border_radius=7)
        pygame.draw.rect(self.screen, COLOR_CARD_BORDER, header_rect, width=1, border_radius=7)

        title_str = f"ENDÜSTRİYEL EŞ-TASARIM SİMÜLASYONU  |  Tesis: {env.display_name_tr}"
        surf = self.font_title.render(title_str, True, COLOR_TEXT_PRIMARY)
        self.screen.blit(surf, (header_rect.x + 14, header_rect.y + 8))

        # Durum rozeti
        badge_color = COLOR_CYAN
        if paused:
            badge_text = "DURAKLATILDI"
            badge_color = COLOR_AMBER
        elif robot.status == EpisodeStatus.SUCCESS:
            badge_text = "GÖREV TAMAMLANDI"
            badge_color = COLOR_GREEN
        elif robot.status != EpisodeStatus.RUNNING:
            badge_text = robot.status_label_tr.upper()
            badge_color = COLOR_RED
        else:
            badge_text = f"AKTİF ({robot.sim_time_s:4.1f} sn)"

        b_surf = self.font_section.render(badge_text, True, badge_color)
        self.screen.blit(
            b_surf,
            (header_rect.right - b_surf.get_width() - 16, header_rect.y + 11),
        )

    def _draw_facility_floor(self, env: IndustrialEnvironment) -> None:
        floor_rect = pygame.Rect(self.MAP_OFFSET_X, self.MAP_OFFSET_Y, self.MAP_W_PX, self.MAP_H_PX)
        pygame.draw.rect(self.screen, COLOR_FLOOR, floor_rect)

        # 1 metrelik endüstriyel zemin ızgara çizgileri
        for xm in range(1, int(env.width_m)):
            px = int(round(self.MAP_OFFSET_X + xm * self.SCALE_PX_PER_M))
            pygame.draw.line(
                self.screen, COLOR_GRID, (px, self.MAP_OFFSET_Y), (px, self.MAP_OFFSET_Y + self.MAP_H_PX), 1
            )
        for ym in range(1, int(env.height_m)):
            py = int(round(self.MAP_OFFSET_Y + self.MAP_H_PX - ym * self.SCALE_PX_PER_M))
            pygame.draw.line(
                self.screen, COLOR_GRID, (self.MAP_OFFSET_X, py), (self.MAP_OFFSET_X + self.MAP_W_PX, py), 1
            )

        # Duvarlar ve depo rafları
        for w in env.walls:
            x1, y2 = self.world_to_screen(w.xmin, w.ymax)
            x2, y1 = self.world_to_screen(w.xmax, w.ymin)
            rect = pygame.Rect(x1, y2, max(2, x2 - x1), max(2, y1 - y2))
            if w.kind == "border":
                pygame.draw.rect(self.screen, COLOR_BORDER_WALL, rect)
            elif w.kind == "dock":
                pygame.draw.rect(self.screen, COLOR_DOCK_FILL, rect, border_radius=3)
                pygame.draw.rect(self.screen, COLOR_DOCK_EDGE, rect, width=2, border_radius=3)
            else:
                pygame.draw.rect(self.screen, COLOR_RACK_FILL, rect, border_radius=3)
                pygame.draw.rect(self.screen, COLOR_RACK_EDGE, rect, width=2, border_radius=3)
                # Raf iç çapraz çizgisi (endüstriyel raf görünümü)
                if rect.width > 24 and rect.height > 24:
                    pygame.draw.line(
                        self.screen, (58, 73, 96), (rect.left + 4, rect.centery), (rect.right - 4, rect.centery), 1
                    )

    def _draw_fov_cones(self, robot: IntegratedRobot) -> None:
        """2B ışın izleme (raycasting) sonuçlarını yarı saydam FoV poligonu olarak çizer."""
        self.fov_surface.fill((0, 0, 0, 0))

        suite = robot.sensor_suite_type
        if suite == SensorSuiteType.MINIMAL:
            fill_rgba = (251, 191, 36, 44)
            edge_rgba = (251, 191, 36, 130)
        elif suite == SensorSuiteType.BALANCED:
            fill_rgba = (34, 211, 238, 42)
            edge_rgba = (34, 211, 238, 125)
        else:
            fill_rgba = (52, 211, 153, 38)
            edge_rgba = (52, 211, 153, 120)

        for cone_res in robot.last_observation.cone_results:
            if len(cone_res.endpoints_xy) < 2:
                continue
            ox_l, oy_l = self.world_to_fov_local(*cone_res.origin_xy)
            pts = [self.world_to_fov_local(px, py) for px, py in cone_res.endpoints_xy]

            if len(pts) >= 100 and cone_res.cone_name == "omni_360_lidar":
                pygame.draw.polygon(self.fov_surface, fill_rgba, pts)
                pygame.draw.polygon(self.fov_surface, edge_rgba, pts, width=1)
            else:
                poly = [(ox_l, oy_l)] + pts
                pygame.draw.polygon(self.fov_surface, fill_rgba, poly)
                pygame.draw.polygon(self.fov_surface, edge_rgba, poly, width=1)

            # Seyrek ışın çizgileri (görsel ışın izleme efekti)
            step = max(2, len(pts) // 18)
            for pt in pts[::step]:
                pygame.draw.line(self.fov_surface, (edge_rgba[0], edge_rgba[1], edge_rgba[2], 55), (ox_l, oy_l), pt, 1)

        self.screen.blit(self.fov_surface, (self.MAP_OFFSET_X, self.MAP_OFFSET_Y))

    def _draw_paths_and_stations(
        self,
        env: IndustrialEnvironment,
        robot: IntegratedRobot,
    ) -> None:
        # Katedilen gerçek yörünge izi
        if len(robot.trajectory_xy) >= 2:
            trail_pts = [self.world_to_screen(px, py) for px, py in robot.trajectory_xy]
            pygame.draw.lines(self.screen, (96, 165, 250), False, trail_pts, 2)

        # Aktif A* planlanan rota
        rem_path = robot.planner.current_path[robot.planner.waypoint_idx :]
        if len(rem_path) >= 1:
            plan_pts = [self.world_to_screen(robot.state.x, robot.state.y)] + [
                self.world_to_screen(px, py) for px, py in rem_path
            ]
            pygame.draw.lines(self.screen, (148, 163, 184), False, plan_pts, 1)

        # Görev istasyonları
        for idx, st in enumerate(env.stations):
            sx, sy = self.world_to_screen(st.x, st.y)
            rad_px = max(12, int(round(st.radius_m * self.SCALE_PX_PER_M)))

            if idx < robot.current_station_idx:
                col = COLOR_GREEN
                fill_col = (20, 83, 45)
            elif idx == robot.current_station_idx:
                col = COLOR_AMBER
                fill_col = (113, 63, 18)
            else:
                col = (100, 116, 139)
                fill_col = (30, 41, 59)

            pygame.draw.circle(self.screen, fill_col, (sx, sy), rad_px)
            pygame.draw.circle(self.screen, col, (sx, sy), rad_px, width=2)

            lbl = self.font_small.render(f"{idx + 1}:{st.name_tr}", True, col)
            self.screen.blit(lbl, (sx - lbl.get_width() // 2, sy - rad_px - 16))

    def _draw_obstacles(
        self,
        env: IndustrialEnvironment,
        robot: IntegratedRobot,
    ) -> None:
        perceived_ids = {p.obs_id for p in robot.last_observation.perceived_obstacles}
        blind_ids = {b.obs_id for b in robot.last_observation.blind_spot_threats}

        for obs in env.obstacles:
            ox, oy = self.world_to_screen(obs.x, obs.y)
            r_px = max(7, int(round(obs.radius * self.SCALE_PX_PER_M)))

            # Kör nokta tehlike halkası!
            if obs.obs_id in blind_ids:
                pygame.draw.circle(self.screen, COLOR_RED, (ox, oy), r_px + 8, width=2)
                warn_txt = self.font_small.render("KÖR NOKTA!", True, COLOR_RED)
                self.screen.blit(warn_txt, (ox - warn_txt.get_width() // 2, oy - r_px - 20))

            if obs.is_dynamic:
                body_col = (239, 68, 68) if obs.obs_id in blind_ids else (249, 115, 22)
                edge_col = COLOR_CYAN if obs.obs_id in perceived_ids else (253, 186, 116)
                pygame.draw.circle(self.screen, body_col, (ox, oy), r_px)
                pygame.draw.circle(self.screen, edge_col, (ox, oy), r_px, width=2)
                # Hız yönü oku
                ex, ey = self.world_to_screen(obs.x + obs.vx * 0.55, obs.y + obs.vy * 0.55)
                pygame.draw.line(self.screen, edge_col, (ox, oy), (ex, ey), 2)
            else:
                # Statik zemin paleti
                pal_col = (161, 98, 7)
                edge_col = COLOR_CYAN if obs.obs_id in perceived_ids else (217, 119, 6)
                rect = pygame.Rect(ox - r_px, oy - r_px, 2 * r_px, 2 * r_px)
                pygame.draw.rect(self.screen, pal_col, rect, border_radius=3)
                pygame.draw.rect(self.screen, edge_col, rect, width=2, border_radius=3)

    def _local_to_screen(
        self,
        rx: float,
        ry: float,
        theta: float,
        lx: float,
        ly: float,
    ) -> Tuple[int, int]:
        wx = rx + lx * math.cos(theta) - ly * math.sin(theta)
        wy = ry + lx * math.sin(theta) + ly * math.cos(theta)
        return self.world_to_screen(wx, wy)

    def _draw_rotated_box(
        self,
        cx_w: float,
        cy_w: float,
        heading_rad: float,
        half_len: float,
        half_wid: float,
        fill_col: Tuple[int, int, int],
        edge_col: Tuple[int, int, int] | None = None,
    ) -> None:
        corners_local = [
            (half_len, half_wid),
            (half_len, -half_wid),
            (-half_len, -half_wid),
            (-half_len, half_wid),
        ]
        pts = [self._local_to_screen(cx_w, cy_w, heading_rad, lx, ly) for lx, ly in corners_local]
        pygame.draw.polygon(self.screen, fill_col, pts)
        if edge_col is not None:
            pygame.draw.polygon(self.screen, edge_col, pts, width=1)

    def _draw_robot_geometry(self, robot: IntegratedRobot) -> None:
        """
        Seçilen hareketlilik mimarisine özgü gerçek mekanik şasi ve tekerlek geometrisini çizer:
        - ACKERMANN: Arka sabit tahrik tekerlekleri + ön yönlendirilebilir (steer_angle) tekerlekler
        - DIFF_DRIVE: İki yan tahrik tekerleği + ön/arka sarhoş teker (caster)
        - MECANUM: 4 köşe tekerlek ve üzerlerinde 45° açılı diyagonal makaralar
        """
        st = robot.state
        spec = robot.mobility_spec
        hl = 0.5 * spec.robot_length_m
        hw = 0.5 * spec.robot_width_m

        if robot.mobility_type == MobilityType.DIFF_DRIVE:
            chassis_col = (37, 99, 235)
            accent_col = (147, 197, 253)
        elif robot.mobility_type == MobilityType.ACKERMANN:
            chassis_col = (16, 185, 129)
            accent_col = (167, 243, 208)
        else:
            chassis_col = (139, 92, 246)
            accent_col = (221, 214, 254)

        # 1. Tekerlekler
        wheel_hl = 0.11
        wheel_hw = 0.045
        wheel_col = (15, 23, 42)
        rim_col = (203, 213, 225)

        if robot.mobility_type == MobilityType.DIFF_DRIVE:
            for ly in (-hw - 0.02, hw + 0.02):
                wx = st.x - ly * math.sin(st.theta)
                wy = st.y + ly * math.cos(st.theta)
                self._draw_rotated_box(wx, wy, st.theta, 0.13, 0.05, wheel_col, rim_col)

        elif robot.mobility_type == MobilityType.ACKERMANN:
            axle_x = 0.34 * spec.robot_length_m
            # Arka sabit tekerlekler
            for ly in (-hw - 0.02, hw + 0.02):
                wx = st.x + (-axle_x) * math.cos(st.theta) - ly * math.sin(st.theta)
                wy = st.y + (-axle_x) * math.sin(st.theta) + ly * math.cos(st.theta)
                self._draw_rotated_box(wx, wy, st.theta, wheel_hl, wheel_hw, wheel_col, rim_col)
            # Ön direksiyon açısal tekerlekler (state.steer_angle ile döner!)
            front_heading = st.theta + st.steer_angle
            for ly in (-hw - 0.02, hw + 0.02):
                wx = st.x + axle_x * math.cos(st.theta) - ly * math.sin(st.theta)
                wy = st.y + axle_x * math.sin(st.theta) + ly * math.cos(st.theta)
                self._draw_rotated_box(wx, wy, front_heading, wheel_hl, wheel_hw, wheel_col, COLOR_AMBER)

        elif robot.mobility_type == MobilityType.MECANUM:
            ax = 0.33 * spec.robot_length_m
            for lx, ly, roller_ang in [
                (ax, hw + 0.025, 0.785),
                (ax, -hw - 0.025, -0.785),
                (-ax, hw + 0.025, -0.785),
                (-ax, -hw - 0.025, 0.785),
            ]:
                wx = st.x + lx * math.cos(st.theta) - ly * math.sin(st.theta)
                wy = st.y + lx * math.sin(st.theta) + ly * math.cos(st.theta)
                self._draw_rotated_box(wx, wy, st.theta, 0.12, 0.055, wheel_col, rim_col)
                # 45° Mecanum makara çizgisi
                p1 = self._local_to_screen(wx, wy, st.theta + roller_ang, 0.06, 0.0)
                p2 = self._local_to_screen(wx, wy, st.theta + roller_ang, -0.06, 0.0)
                pygame.draw.line(self.screen, COLOR_PURPLE, p1, p2, 2)

        # 2. Ana robot şasisi
        self._draw_rotated_box(st.x, st.y, st.theta, hl, hw, chassis_col, accent_col)

        # 3. Taşınan faydalı yük kasası (payload_kg > 0 ise)
        if robot.payload_kg > 0.1:
            crate_scale = 0.13 if robot.payload_kg <= 25.0 else 0.18
            self._draw_rotated_box(
                st.x - 0.05 * math.cos(st.theta),
                st.y - 0.05 * math.sin(st.theta),
                st.theta,
                crate_scale,
                crate_scale,
                (180, 83, 9),
                COLOR_AMBER,
            )

        # 4. Sensör kulesi ve ileri yön oku
        cx, cy = self.world_to_screen(st.x, st.y)
        nose_x, nose_y = self._local_to_screen(st.x, st.y, st.theta, hl + 0.14, 0.0)
        pygame.draw.line(self.screen, COLOR_TEXT_PRIMARY, (cx, cy), (nose_x, nose_y), 2)
        pygame.draw.circle(self.screen, COLOR_CYAN, (cx, cy), 5)

        # Mecanum yanal (strafe) hız vektörü göstergesi
        if abs(st.vy_body) > 0.08:
            lat_x, lat_y = self._local_to_screen(st.x, st.y, st.theta, 0.0, st.vy_body * 0.55)
            pygame.draw.line(self.screen, COLOR_PURPLE, (cx, cy), (lat_x, lat_y), 3)

    def _draw_hud_panel(
        self,
        env: IndustrialEnvironment,
        robot: IntegratedRobot,
        paused: bool,
    ) -> None:
        hud_rect = pygame.Rect(self.HUD_X, self.HUD_Y, self.HUD_W, self.HUD_H)
        pygame.draw.rect(self.screen, COLOR_HUD_BG, hud_rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_CARD_BORDER, hud_rect, width=1, border_radius=8)

        x0 = self.HUD_X + 14
        y = self.HUD_Y + 12
        w_inner = self.HUD_W - 28

        hdr = self.font_title.render("CANLI EŞ-TASARIM TELEMETRİSİ", True, COLOR_CYAN)
        self.screen.blit(hdr, (x0, y))
        y += 30

        # Kart 1: Platform Konfigürasyonu
        y = self._draw_card_header(x0, y, w_inner, "1. PLATFORM MİMARİSİ", 118)
        ms = robot.mobility_spec
        ss = robot.sensor_spec
        r_min_str = f"{ms.min_turning_radius_m:.2f} m" if ms.min_turning_radius_m > 0 else "0.00 m (Yerinde)"
        y = self._draw_kv_row(x0 + 10, y, w_inner - 20, "Hareketlilik:", ms.display_name_tr, COLOR_TEXT_PRIMARY)
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Min. Dönüş / Verim:", f"R_min={r_min_str} | η={ms.drivetrain_efficiency*100:.0f}%", COLOR_TEXT_MUTED
        )
        y = self._draw_kv_row(x0 + 10, y, w_inner - 20, "Sensör Paketi:", ss.display_name_tr, COLOR_CYAN)
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Faydalı Yük / Kütle:", f"{robot.payload_kg:.0f} kg  (Toplam: {robot.energy.total_mass_kg:.1f} kg)", COLOR_AMBER
        )
        y += 14

        # Kart 2: Batarya ve Güç Analizi
        y = self._draw_card_header(x0, y, w_inner, "2. ENERJİ VE EYLEYİCİ GÜCÜ", 168)
        soc = robot.energy.soc_pct
        soc_col = COLOR_GREEN if soc > 45.0 else (COLOR_AMBER if soc > 20.0 else COLOR_RED)
        y = self._draw_kv_row(
            x0 + 10,
            y,
            w_inner - 20,
            "Batarya Durumu:",
            f"%{soc:5.1f}  ({robot.energy.remaining_wh:.2f}/{robot.battery_spec.capacity_wh:.2f} Wh)",
            soc_col,
        )
        y = self._draw_progress_bar(x0 + 10, y + 2, w_inner - 20, 10, soc / 100.0, soc_col)
        y += 6

        pwr = robot.energy.instant_power
        mob_w = pwr.p_traction_w + pwr.p_turning_w
        avio_w = pwr.p_sensors_w + pwr.p_compute_w
        y = self._draw_kv_row(x0 + 10, y, w_inner - 20, "Anlık Toplam Güç:", f"{pwr.p_total_w:6.1f} W", COLOR_TEXT_PRIMARY)
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "  Çekiş / Aviyonik:", f"{mob_w:5.1f} W  /  {avio_w:4.1f} W", COLOR_TEXT_MUTED
        )
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Harcanan Enerji:", f"{robot.energy.total_energy_wh:.3f} Wh", COLOR_CYAN
        )
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Tepe Eyleyici Torku:", f"{robot.energy.peak_torque_nm:.2f} Nm", COLOR_PURPLE
        )
        y += 14

        # Kart 3: Kinematik ve Algı Metrikleri
        y = self._draw_card_header(x0, y, w_inner, "3. HAREKET VE ALGI GÜVENLİĞİ", 148)
        st = robot.state
        y = self._draw_kv_row(
            x0 + 10,
            y,
            w_inner - 20,
            "Hız (İleri / Yanal):",
            f"vx={st.vx_body:+.2f} | vy={st.vy_body:+.2f} m/s",
            COLOR_TEXT_PRIMARY,
        )
        y = self._draw_kv_row(
            x0 + 10,
            y,
            w_inner - 20,
            "Açısal Hız / Mesafe:",
            f"ω={st.omega:+.2f} rad/s | {robot.distance_traveled_m:.1f} m",
            COLOR_TEXT_MUTED,
        )
        obs = robot.last_observation
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "FoV Saha Kapsama:", f"%{obs.env_coverage_pct:.1f}", COLOR_CYAN
        )

        bs_col = COLOR_RED if (len(obs.blind_spot_threats) > 0 or obs.blind_spot_incidents_total > 0) else COLOR_GREEN
        bs_live = f" ({len(obs.blind_spot_threats)} Aktif Tehdit!)" if obs.blind_spot_threats else ""
        y = self._draw_kv_row(
            x0 + 10,
            y,
            w_inner - 20,
            "Kör Nokta İhlali:",
            f"{obs.blind_spot_incidents_total} Olay{bs_live}",
            bs_col,
        )
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Yeniden Planlama:", f"{robot.planner.replan_count} kez", COLOR_TEXT_MUTED
        )
        y += 14

        # Kart 4: Görev İlerlemesi ve Maliyet
        y = self._draw_card_header(x0, y, w_inner, "4. GÖREV VE MALİYET ÖZETİ", 142)
        prog = robot.task_progress_pct
        y = self._draw_kv_row(
            x0 + 10,
            y,
            w_inner - 20,
            "Görev İlerlemesi:",
            f"%{prog:5.1f}  (İstasyon {min(robot.current_station_idx + 1, len(env.stations))}/{len(env.stations)})",
            COLOR_GREEN if prog >= 99.9 else COLOR_AMBER,
        )
        y = self._draw_progress_bar(x0 + 10, y + 2, w_inner - 20, 10, prog / 100.0, COLOR_CYAN)
        y += 6

        st_col = COLOR_GREEN if robot.status == EpisodeStatus.SUCCESS else (
            COLOR_CYAN if robot.status == EpisodeStatus.RUNNING else COLOR_RED
        )
        y = self._draw_kv_row(x0 + 10, y, w_inner - 20, "Durum:", robot.status_label_tr, st_col)
        y = self._draw_kv_row(
            x0 + 10, y, w_inner - 20, "Tahmini Maliyet:", f"${robot.platform_cost_usd:,.0f} USD", COLOR_AMBER
        )
        y += 16

        # Eş-Tasarım Kısa Mühendislik Notu
        tip_rect = pygame.Rect(x0, y, w_inner, self.HUD_Y + self.HUD_H - y - 12)
        pygame.draw.rect(self.screen, (23, 31, 44), tip_rect, border_radius=6)
        pygame.draw.rect(self.screen, (41, 53, 72), tip_rect, width=1, border_radius=6)

        note_lines = self._get_codesign_insight_lines(robot)
        ny = tip_rect.y + 8
        t_hdr = self.font_section.render("EŞ-TASARIM ÖDÜNLEŞİM ANALİZİ:", True, COLOR_AMBER)
        self.screen.blit(t_hdr, (tip_rect.x + 10, ny))
        ny += 20
        for line in note_lines:
            ls = self.font_small.render(line, True, COLOR_TEXT_MUTED)
            self.screen.blit(ls, (tip_rect.x + 10, ny))
            ny += 17

    def _get_codesign_insight_lines(self, robot: IntegratedRobot) -> Tuple[str, ...]:
        if robot.mobility_type == MobilityType.ACKERMANN:
            m_line = "+ En yüksek düz hat verimi (η=%88), hızlı intikal."
            m_con = "- R_min kısıtı dar koridorlarda K-dönüşü zorlar."
        elif robot.mobility_type == MobilityType.MECANUM:
            m_line = "+ Holonomik strafe: Dar cep ve köşede sıfır dönüş."
            m_con = "- Makara kayması (η=%62) bataryayı hızla tüketir."
        else:
            m_line = "+ R_min=0 yerinde dönüş, dengeli kütle ve maliyet."
            m_con = "- Yanal strafe yapamaz; köşelerde durup döner."

        if robot.sensor_suite_type == SensorSuiteType.MINIMAL:
            s_line = "Sensör (12W): Düşük güç, yüksek yan/arka kör nokta!"
        elif robot.sensor_suite_type == SensorSuiteType.BALANCED:
            s_line = "Sensör (28W): Ön 180° + arka koruma ile dengeli."
        else:
            s_line = "Sensör (65W): Sıfır kör nokta, yüksek sürekli güç yükü."

        return (m_line, m_con, s_line)

    def _draw_card_header(self, x: int, y: int, w: int, title: str, box_h: int) -> int:
        rect = pygame.Rect(x, y, w, box_h)
        pygame.draw.rect(self.screen, COLOR_CARD_BG, rect, border_radius=6)
        pygame.draw.rect(self.screen, COLOR_CARD_BORDER, rect, width=1, border_radius=6)
        t_surf = self.font_section.render(title, True, COLOR_TEXT_MUTED)
        self.screen.blit(t_surf, (x + 10, y + 7))
        pygame.draw.line(self.screen, COLOR_CARD_BORDER, (x + 8, y + 27), (x + w - 8, y + 27), 1)
        return y + 33

    def _draw_kv_row(
        self,
        x: int,
        y: int,
        w: int,
        key: str,
        val: str,
        val_color: Tuple[int, int, int],
    ) -> int:
        k_surf = self.font_body.render(key, True, COLOR_TEXT_MUTED)
        v_surf = self.font_body.render(val, True, val_color)
        self.screen.blit(k_surf, (x, y))
        self.screen.blit(v_surf, (x + w - v_surf.get_width(), y))
        return y + 20

    def _draw_progress_bar(
        self,
        x: int,
        y: int,
        w: int,
        h: int,
        ratio: float,
        fill_col: Tuple[int, int, int],
    ) -> int:
        ratio = max(0.0, min(1.0, ratio))
        bg_rect = pygame.Rect(x, y, w, h)
        pygame.draw.rect(self.screen, (15, 20, 30), bg_rect, border_radius=4)
        fill_w = int(round(w * ratio))
        if fill_w > 0:
            pygame.draw.rect(self.screen, fill_col, pygame.Rect(x, y, fill_w, h), border_radius=4)
        pygame.draw.rect(self.screen, COLOR_CARD_BORDER, bg_rect, width=1, border_radius=4)
        return y + h + 4

    def _draw_bottom_controls(self) -> None:
        bar_rect = pygame.Rect(self.MAP_OFFSET_X, 678, self.MAP_W_PX, 116)
        pygame.draw.rect(self.screen, COLOR_CARD_BG, bar_rect, border_radius=7)
        pygame.draw.rect(self.screen, COLOR_CARD_BORDER, bar_rect, width=1, border_radius=7)

        title = self.font_section.render("ETKİLEŞİMLİ KLAVYE KONTROLLERİ (GERÇEK ZAMANLI EŞ-TASARIM DEĞİŞİMİ)", True, COLOR_CYAN)
        self.screen.blit(title, (bar_rect.x + 14, bar_rect.y + 10))

        row1 = (
            "[1] Diferansiyel Sürüş    [2] Ackermann Yönlendirme    [3] Mecanum (Holonomik)    |    "
            "[S] Sensör Paketi Değiştir (Minimal / Dengeli / 360°)"
        )
        row2 = (
            "[P] Faydalı Yük (0 / 20 / 50 kg)    [L] Tesis Yerleşimi Değiştir    "
            "[F] FoV Işın Katmanı Aç/Kapat    [R] Bölümü Sıfırla    [SPACE] Duraklat / Devam"
        )
        row3 = (
            "İpucu: Dar Koridorlar veya Yükleme Ceplerinde [2] Ackermann ile [3] Mecanum'u; "
            "Dinamik Tesiste ise [S] ile Minimal vs 360° sensörü karşılaştırın!"
        )

        self.screen.blit(self.font_body.render(row1, True, COLOR_TEXT_PRIMARY), (bar_rect.x + 14, bar_rect.y + 36))
        self.screen.blit(self.font_body.render(row2, True, COLOR_TEXT_PRIMARY), (bar_rect.x + 14, bar_rect.y + 60))
        self.screen.blit(self.font_small.render(row3, True, COLOR_AMBER), (bar_rect.x + 14, bar_rect.y + 86))

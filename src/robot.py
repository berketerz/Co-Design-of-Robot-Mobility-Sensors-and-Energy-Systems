"""
Entegre Robot Ajanı: Hareketlilik kinematiği, 2B ışın izlemeli sensör sistemi,
elektromekanik enerji modeli, yol planlayıcı ve görev durum makinesini birleştirir.
"""

from enum import Enum
from typing import List, Tuple
import math

from src.config import (
    BatterySpec,
    DEFAULT_BATTERY,
    MOBILITY_SPECS,
    MobilityType,
    SENSOR_SUITE_SPECS,
    SensorSuiteType,
    estimate_total_platform_cost_usd,
)
from src.energy_model import EnergySystem
from src.environment import IndustrialEnvironment
from src.kinematics import ControlCommand, KinematicState, KinematicsEngine
from src.planner import MobilityAwarePlanner
from src.sensors import SensorObservation, SensorSystem


class EpisodeStatus(str, Enum):
    """Görev yürütme ve sonlanma durumları."""
    RUNNING = "RUNNING"
    SUCCESS = "SUCCESS"
    BATTERY_DEPLETED = "BATTERY_DEPLETED"
    WALL_COLLISION = "WALL_COLLISION"
    OBSTACLE_COLLISION = "OBSTACLE_COLLISION"
    TIMEOUT = "TIMEOUT"


STATUS_LABELS_TR = {
    EpisodeStatus.RUNNING: "Görev Devam Ediyor",
    EpisodeStatus.SUCCESS: "Görev Başarılı!",
    EpisodeStatus.BATTERY_DEPLETED: "Başarısız: Batarya Tükendi",
    EpisodeStatus.WALL_COLLISION: "Başarısız: Duvar/Raf Çarpışması",
    EpisodeStatus.OBSTACLE_COLLISION: "Başarısız: Kör Nokta / Engel Çarpışması",
    EpisodeStatus.TIMEOUT: "Başarısız: Süre Aşımı",
}


class IntegratedRobot:
    """
    Eş-tasarım (Co-Design) simülasyonundaki tam entegre mobil robot ajanı.
    """

    def __init__(
        self,
        mobility_type: MobilityType,
        sensor_suite_type: SensorSuiteType,
        payload_kg: float,
        env: IndustrialEnvironment,
        battery_spec: BatterySpec = DEFAULT_BATTERY,
    ) -> None:
        self.mobility_type = mobility_type
        self.sensor_suite_type = sensor_suite_type
        self.payload_kg = payload_kg
        self.battery_spec = battery_spec

        self.mobility_spec = MOBILITY_SPECS[mobility_type]
        self.sensor_spec = SENSOR_SUITE_SPECS[sensor_suite_type]

        self.kinematics = KinematicsEngine(self.mobility_spec)
        self.sensors = SensorSystem(self.sensor_spec)
        self.energy = EnergySystem(
            self.mobility_spec, self.sensor_spec, payload_kg, battery_spec
        )
        self.planner = MobilityAwarePlanner(self.mobility_spec, env)

        self.state = KinematicState()
        self.last_command = ControlCommand()
        self.last_observation = SensorObservation()
        self.status: EpisodeStatus = EpisodeStatus.RUNNING

        self.sim_time_s: float = 0.0
        self.distance_traveled_m: float = 0.0
        self.current_station_idx: int = 0
        self.trajectory_xy: List[Tuple[float, float]] = []

        self.reset(env)

    @property
    def platform_cost_usd(self) -> float:
        return estimate_total_platform_cost_usd(
            self.mobility_type, self.sensor_suite_type, self.battery_spec
        )

    @property
    def status_label_tr(self) -> str:
        return STATUS_LABELS_TR[self.status]

    @property
    def task_progress_pct(self) -> float:
        return self._compute_progress_pct()

    def reset(self, env: IndustrialEnvironment) -> None:
        """Robotu tesisin başlangıç pozisyonuna yerleştirir ve tüm alt sistemleri sıfırlar."""
        self.env = env
        sx, sy, sth = env.start_pose
        n_wheels = 4 if self.mobility_type == MobilityType.MECANUM else 2
        self.state = KinematicState(
            x=sx,
            y=sy,
            theta=sth,
            wheel_speeds_radps=tuple(0.0 for _ in range(n_wheels)),
        )
        self.last_command = ControlCommand()
        self.sensors.reset(free_cell_count=env.free_cell_count)
        self.energy.reset(payload_kg=self.payload_kg)
        self.planner.reset(env)

        self.status = EpisodeStatus.RUNNING
        self.sim_time_s = 0.0
        self.distance_traveled_m = 0.0
        self.current_station_idx = 0
        self.trajectory_xy = [(sx, sy)]

        # İlk sensör taraması
        self.last_observation = self.sensors.sense(
            self.state.x,
            self.state.y,
            self.state.theta,
            env.wall_aabbs,
            env.get_obstacle_tuples(),
            self.sim_time_s,
        )

    def step(self, dt: float) -> EpisodeStatus:
        """
        Tek bir fizik ve karar adımı çalıştırır:
        1. Algılama (2B Raycasting FoV + Kör Nokta Kontrolü)
        2. Planlama ve Kontrol (yalnızca algılanan engellere göre)
        3. Kinematik Durum Entegrasyonu
        4. Güç ve Batarya Tüketimi Hesabı
        5. Çarpışma, Batarya Tükenmesi ve İstasyon Varış Kontrolleri
        """
        if self.status != EpisodeStatus.RUNNING:
            return self.status

        self.sim_time_s += dt

        # 1. Sensör taraması
        self.last_observation = self.sensors.sense(
            self.state.x,
            self.state.y,
            self.state.theta,
            self.env.wall_aabbs,
            self.env.get_obstacle_tuples(),
            self.sim_time_s,
        )

        # 2. Aktif görev istasyonuna doğru kontrol komutu üret
        if self.current_station_idx < len(self.env.stations):
            target_station = self.env.stations[self.current_station_idx]
            goal_xy = (target_station.x, target_station.y)
            self.last_command = self.planner.compute_command(
                self.state, goal_xy, self.last_observation, self.sim_time_s, dt
            )
        else:
            self.last_command = ControlCommand()

        # 3. Kinematik ilerleme
        prev_x, prev_y = self.state.x, self.state.y
        self.state = self.kinematics.step(self.state, self.last_command, dt)
        step_dist = math.hypot(self.state.x - prev_x, self.state.y - prev_y)
        self.distance_traveled_m += step_dist

        if len(self.trajectory_xy) == 0 or math.hypot(
            self.state.x - self.trajectory_xy[-1][0],
            self.state.y - self.trajectory_xy[-1][1],
        ) >= 0.08:
            self.trajectory_xy.append((self.state.x, self.state.y))

        # 4. Elektromekanik güç ve batarya güncellemesi
        self.energy.step(self.state, dt)

        # 5. Durum kontrolleri: Çarpışma -> Batarya -> İstasyon -> Süre Aşımı
        collided, reason = self.env.check_collision(
            self.state.x, self.state.y, self.mobility_spec.collision_radius_m
        )
        if collided:
            if reason == "WALL_COLLISION":
                self.status = EpisodeStatus.WALL_COLLISION
            else:
                self.status = EpisodeStatus.OBSTACLE_COLLISION
            return self.status

        if self.energy.is_depleted:
            self.status = EpisodeStatus.BATTERY_DEPLETED
            return self.status

        # İstasyon varış kontrolü
        if self.current_station_idx < len(self.env.stations):
            st = self.env.stations[self.current_station_idx]
            if math.hypot(self.state.x - st.x, self.state.y - st.y) <= st.radius_m:
                self.current_station_idx += 1
                self.planner.current_path = []  # Yeni istasyon için küresel rota tetikle
                if self.current_station_idx >= len(self.env.stations):
                    self.status = EpisodeStatus.SUCCESS
                    return self.status

        if self.sim_time_s >= self.env.max_episode_time_s:
            self.status = EpisodeStatus.TIMEOUT

        return self.status

    def _compute_progress_pct(self) -> float:
        total_st = len(self.env.stations)
        if total_st == 0:
            return 100.0
        if self.status == EpisodeStatus.SUCCESS or self.current_station_idx >= total_st:
            return 100.0

        base_pct = 100.0 * (self.current_station_idx / total_st)
        prev_xy = (
            (self.env.start_pose[0], self.env.start_pose[1])
            if self.current_station_idx == 0
            else (
                self.env.stations[self.current_station_idx - 1].x,
                self.env.stations[self.current_station_idx - 1].y,
            )
        )
        cur_st = self.env.stations[self.current_station_idx]
        leg_total = max(0.5, math.hypot(cur_st.x - prev_xy[0], cur_st.y - prev_xy[1]))
        rem = math.hypot(cur_st.x - self.state.x, cur_st.y - self.state.y)
        leg_frac = max(0.0, min(0.95, 1.0 - rem / leg_total))
        return min(99.5, base_pct + (100.0 / total_st) * leg_frac)

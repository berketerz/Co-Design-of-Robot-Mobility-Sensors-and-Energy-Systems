"""
Bölüm Performans Metrikleri ve Çok Amaçlı Tasarım Optimizasyonu (Pareto Baskınlık Analizi).
"""

from dataclasses import asdict, dataclass
from typing import Any, Dict, List, Sequence
import numpy as np
import pandas as pd

from src.robot import EpisodeStatus, IntegratedRobot


@dataclass
class EpisodeMetrics:
    """Tek bir eş-tasarım simülasyon koşusunun nicel performans kayıtları."""
    scenario_name: str
    layout_type: str
    mobility: str
    sensor_suite: str
    config_id: str
    payload_kg: float
    seed: int
    success: bool
    termination_reason: str
    completion_time_s: float
    distance_traveled_m: float
    task_progress_pct: float
    total_energy_wh: float
    traction_energy_wh: float
    turning_energy_wh: float
    sensor_energy_wh: float
    compute_energy_wh: float
    avionics_energy_wh: float
    mobility_energy_wh: float
    remaining_battery_pct: float
    avg_power_w: float
    peak_power_w: float
    peak_torque_nm: float
    env_coverage_pct: float
    blind_spot_incidents: int
    replan_count: int
    total_mass_kg: float
    platform_cost_usd: float

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def extract_episode_metrics(
    robot: IntegratedRobot,
    scenario_name: str,
    seed: int,
) -> EpisodeMetrics:
    """Tamamlanan bir bölümün ardından IntegratedRobot durumundan tüm metrikleri çıkarır."""
    sim_t = max(1e-3, robot.sim_time_s)
    mob_wh = robot.energy.traction_energy_wh + robot.energy.turning_energy_wh
    avio_wh = robot.energy.sensor_energy_wh + robot.energy.compute_energy_wh
    avg_power = (robot.energy.total_energy_wh * 3600.0) / sim_t

    config_id = f"{robot.mobility_type.value}+{robot.sensor_suite_type.value}"

    return EpisodeMetrics(
        scenario_name=scenario_name,
        layout_type=robot.env.layout_type.value,
        mobility=robot.mobility_type.value,
        sensor_suite=robot.sensor_suite_type.value,
        config_id=config_id,
        payload_kg=robot.payload_kg,
        seed=seed,
        success=(robot.status == EpisodeStatus.SUCCESS),
        termination_reason=robot.status.value,
        completion_time_s=round(robot.sim_time_s, 3),
        distance_traveled_m=round(robot.distance_traveled_m, 3),
        task_progress_pct=round(robot.task_progress_pct, 2),
        total_energy_wh=round(robot.energy.total_energy_wh, 4),
        traction_energy_wh=round(robot.energy.traction_energy_wh, 4),
        turning_energy_wh=round(robot.energy.turning_energy_wh, 4),
        sensor_energy_wh=round(robot.energy.sensor_energy_wh, 4),
        compute_energy_wh=round(robot.energy.compute_energy_wh, 4),
        avionics_energy_wh=round(avio_wh, 4),
        mobility_energy_wh=round(mob_wh, 4),
        remaining_battery_pct=round(robot.energy.soc_pct, 2),
        avg_power_w=round(avg_power, 2),
        peak_power_w=round(robot.energy.peak_power_w, 2),
        peak_torque_nm=round(robot.energy.peak_torque_nm, 3),
        env_coverage_pct=round(robot.last_observation.env_coverage_pct, 2),
        blind_spot_incidents=robot.last_observation.blind_spot_incidents_total,
        replan_count=robot.planner.replan_count,
        total_mass_kg=round(robot.energy.total_mass_kg, 2),
        platform_cost_usd=round(robot.platform_cost_usd, 2),
    )


def compute_pareto_mask(costs: np.ndarray) -> np.ndarray:
    """
    Çok amaçlı minimizasyon matrisi `costs` (N x M) için Pareto-optimal (baskılanmayan)
    çözümlerin boolean maskesini hesaplar.
    Bir i çözümü için, tüm amaçlarda <= olan ve en az bir amaçta kesin < olan bir j çözümü
    varsa i baskılanmıştır (dominated).
    """
    n_points = costs.shape[0]
    is_efficient = np.ones(n_points, dtype=bool)
    for i in range(n_points):
        if not is_efficient[i]:
            continue
        # i noktasını baskılayan başka bir nokta var mı?
        dominates_i = np.all(costs <= costs[i], axis=1) & np.any(costs < costs[i], axis=1)
        if np.any(dominates_i):
            is_efficient[i] = False
    return is_efficient


def analyze_pareto_configurations(df: pd.DataFrame) -> pd.DataFrame:
    """
    9 eş-tasarım konfigürasyonunu (3 Hareketlilik x 3 Sensör) tüm senaryolar üzerinden
    özetler ve hem 2-Amaçlı (Enerji - Süre) hem de 4-Amaçlı (Enerji, Süre, Maliyet, Başarısızlık)
    Pareto-optimal sınır üyeliğini hesaplar.
    """
    grouped = (
        df.groupby(["config_id", "mobility", "sensor_suite"], as_index=False)
        .agg(
            success_rate_pct=("success", lambda s: round(100.0 * float(np.mean(s)), 2)),
            mean_completion_time_s=("completion_time_s", lambda s: round(float(np.mean(s)), 2)),
            mean_total_energy_wh=("total_energy_wh", lambda s: round(float(np.mean(s)), 4)),
            mean_mobility_energy_wh=("mobility_energy_wh", lambda s: round(float(np.mean(s)), 4)),
            mean_avionics_energy_wh=("avionics_energy_wh", lambda s: round(float(np.mean(s)), 4)),
            mean_remaining_battery_pct=("remaining_battery_pct", lambda s: round(float(np.mean(s)), 2)),
            mean_avg_power_w=("avg_power_w", lambda s: round(float(np.mean(s)), 2)),
            max_peak_torque_nm=("peak_torque_nm", lambda s: round(float(np.max(s)), 3)),
            mean_env_coverage_pct=("env_coverage_pct", lambda s: round(float(np.mean(s)), 2)),
            mean_blind_spot_incidents=("blind_spot_incidents", lambda s: round(float(np.mean(s)), 2)),
            platform_cost_usd=("platform_cost_usd", "first"),
        )
    )

    # Başarısız koşuların süreyi yapay olarak kısa göstermesini önlemek için etkin görev süresi
    # (penalized effective time) ve 2B/4B Pareto analizi
    effective_time = grouped["mean_completion_time_s"] + (
        (100.0 - grouped["success_rate_pct"]) * 0.65
    )
    grouped["effective_time_s"] = effective_time.round(2)

    costs_2d = np.column_stack([
        grouped["mean_total_energy_wh"].to_numpy(dtype=float),
        grouped["effective_time_s"].to_numpy(dtype=float),
    ])
    grouped["is_pareto_2d_energy_time"] = compute_pareto_mask(costs_2d)

    costs_4d = np.column_stack([
        grouped["mean_total_energy_wh"].to_numpy(dtype=float),
        grouped["effective_time_s"].to_numpy(dtype=float),
        grouped["mean_blind_spot_incidents"].to_numpy(dtype=float),
        grouped["platform_cost_usd"].to_numpy(dtype=float),
        100.0 - grouped["success_rate_pct"].to_numpy(dtype=float),
    ])
    grouped["is_pareto_4d_codesign"] = compute_pareto_mask(costs_4d)

    return grouped.sort_values(
        by=["is_pareto_2d_energy_time", "success_rate_pct", "mean_total_energy_wh"],
        ascending=[False, False, True],
    ).reset_index(drop=True)

"""
Otomatik Eş-Tasarım (Co-Design) Deney Paketi, Çok Amaçlı Pareto Optimizasyonu
ve Yayın Kalitesinde (300 DPI) Akademik Grafik Üreticisi.

Değerlendirilen Tasarım Uzayı:
    3 Hareketlilik (DIFF_DRIVE, ACKERMANN, MECANUM)
  x 3 Sensör Paketi (MINIMAL, BALANCED, FULL_360)
  = 9 Platform Konfigürasyonu x 4 Endüstriyel Senaryo x Çoklu Tohum (Seed)
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple
import math
import os
import tempfile

# Matplotlib önbellek dizinini yazılabilir geçici klasöre yönlendir
os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "mpl_codesign_cache"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPolygon, Rectangle, Circle, Wedge
import numpy as np
import pandas as pd

from src.config import (
    FacilityLayoutType,
    MobilityType,
    SIM_DT,
    SensorSuiteType,
)
from src.environment import IndustrialEnvironment, MissionStation
from src.metrics import EpisodeMetrics, analyze_pareto_configurations, extract_episode_metrics
from src.robot import EpisodeStatus, IntegratedRobot


@dataclass(frozen=True)
class BenchmarkScenario:
    """Deney paketinde koşulacak endüstriyel görev senaryosu tanımı."""
    scenario_id: str
    title_tr: str
    layout_type: FacilityLayoutType
    payload_kg: float
    seeds: Tuple[int, ...]
    extended_return_trip: bool = False


SCENARIOS: List[BenchmarkScenario] = [
    BenchmarkScenario(
        scenario_id="Long_Range_Open_Warehouse",
        title_tr="Uzun Menzil\nGeniş Depo",
        layout_type=FacilityLayoutType.OPEN_WAREHOUSE,
        payload_kg=15.0,
        seeds=(101, 102, 103, 104, 105),
        extended_return_trip=False,
    ),
    BenchmarkScenario(
        scenario_id="Narrow_Aisle_Manipulation",
        title_tr="Dar Koridor &\nKeskin Manevra",
        layout_type=FacilityLayoutType.NARROW_AISLES,
        payload_kg=5.0,
        seeds=(201, 202, 203, 204, 205),
        extended_return_trip=False,
    ),
    BenchmarkScenario(
        scenario_id="Heavy_Payload_Transport",
        title_tr="Ağır Yük (50 kg)\nDayanıklılık",
        layout_type=FacilityLayoutType.OPEN_WAREHOUSE,
        payload_kg=50.0,
        seeds=(301, 302, 303, 304, 305),
        extended_return_trip=True,
    ),
    BenchmarkScenario(
        scenario_id="Dynamic_Cluttered_Facility",
        title_tr="Dinamik Kalabalık\nTesis",
        layout_type=FacilityLayoutType.CLUTTERED_DYNAMIC,
        payload_kg=20.0,
        seeds=(401, 402, 403, 404, 405),
        extended_return_trip=False,
    ),
]


MOBILITY_COLORS: Dict[str, str] = {
    "DIFF_DRIVE": "#2563EB",   # Kraliyet Mavisi
    "ACKERMANN": "#059669",    # Zümrüt Yeşili
    "MECANUM": "#7C3AED",      # Derin Mor
}

MOBILITY_NAMES_TR: Dict[str, str] = {
    "DIFF_DRIVE": "Diferansiyel Sürüş",
    "ACKERMANN": "Ackermann Yönlendirme",
    "MECANUM": "Mecanum (Holonomik)",
}

SENSOR_MARKERS: Dict[str, str] = {
    "MINIMAL": "^",
    "BALANCED": "o",
    "FULL_360": "s",
}

SENSOR_NAMES_TR: Dict[str, str] = {
    "MINIMAL": "Minimal (Ön 90°)",
    "BALANCED": "Dengeli (180°+Arka)",
    "FULL_360": "Tam Kapsama (360°)",
}


def run_single_episode(
    scenario: BenchmarkScenario,
    mobility: MobilityType,
    sensor_suite: SensorSuiteType,
    seed: int,
) -> Tuple[EpisodeMetrics, List[Tuple[float, float]], IndustrialEnvironment]:
    """Tek bir konfigürasyon x senaryo x tohum simülasyonunu başlıksız (headless) çalıştırır."""
    env = IndustrialEnvironment(layout_type=scenario.layout_type, seed=seed)
    if scenario.extended_return_trip:
        # Ağır yük dayanıklılık testinde dönüş istasyonu ekleyerek ~72m uzun vardiya döngüsü kur
        env.stations.append(
            MissionStation("Transfer Üssü Dönüş", 7.2, 2.1, radius_m=0.60, is_dropoff=True)
        )
        env.max_episode_time_s = 125.0

    # Dar koridor senaryosunda son tohumlardan ikisinde sıkışık yanal cep yerleşimini de sına
    if scenario.scenario_id == "Narrow_Aisle_Manipulation" and (seed % 2 == 0):
        env = IndustrialEnvironment(layout_type=FacilityLayoutType.TIGHT_DOCKING, seed=seed)

    robot = IntegratedRobot(
        mobility_type=mobility,
        sensor_suite_type=sensor_suite,
        payload_kg=scenario.payload_kg,
        env=env,
    )

    max_steps = int(math.ceil(env.max_episode_time_s / SIM_DT)) + 10
    for _ in range(max_steps):
        if robot.status != EpisodeStatus.RUNNING:
            break
        env.step_dynamic_obstacles(SIM_DT)
        robot.step(SIM_DT)

    metrics = extract_episode_metrics(robot, scenario_name=scenario.scenario_id, seed=seed)
    return metrics, list(robot.trajectory_xy), env


def run_all_benchmarks() -> Tuple[pd.DataFrame, pd.DataFrame]:
    """9 konfigürasyon x 4 senaryo x 5 tohum = 180 tam fizik bölümünü çalıştırır."""
    records: List[Dict] = []

    mobilities = [MobilityType.DIFF_DRIVE, MobilityType.ACKERMANN, MobilityType.MECANUM]
    sensors = [SensorSuiteType.MINIMAL, SensorSuiteType.BALANCED, SensorSuiteType.FULL_360]

    total_runs = len(SCENARIOS) * len(mobilities) * len(sensors) * len(SCENARIOS[0].seeds)
    run_idx = 0

    print("=" * 78)
    print("KONU 25 - EŞ-TASARIM (CO-DESIGN) ÇOK AMAÇLI DENEY PAKETİ BAŞLATILIYOR")
    print(f"Toplam Simülasyon Bölümü: {total_runs} (9 Platform x 4 Senaryo x 5 Tohum)")
    print("=" * 78)

    for scenario in SCENARIOS:
        print(f"\n[Senaryo] {scenario.scenario_id} (Yük: {scenario.payload_kg:.0f} kg)...")
        for mob in mobilities:
            for sens in sensors:
                sub_success = 0
                sub_energies: List[float] = []
                for seed in scenario.seeds:
                    run_idx += 1
                    m, _, _ = run_single_episode(scenario, mob, sens, seed)
                    records.append(m.to_dict())
                    if m.success:
                        sub_success += 1
                    sub_energies.append(m.total_energy_wh)
                sr = 100.0 * sub_success / len(scenario.seeds)
                mean_e = float(np.mean(sub_energies))
                print(
                    f"  - {mob.value:10s} + {sens.value:8s} | "
                    f"Başarı: %{sr:5.1f} | Ort. Enerji: {mean_e:.3f} Wh"
                )

    df_raw = pd.DataFrame(records)
    df_pareto = analyze_pareto_configurations(df_raw)
    return df_raw, df_pareto


def setup_plot_style() -> None:
    """Yayın kalitesinde temiz akademik grafik stili ayarlar."""
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Segoe UI", "DejaVu Sans", "Arial"],
        "axes.edgecolor": "#334155",
        "axes.linewidth": 0.9,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "grid.linestyle": "--",
        "figure.facecolor": "white",
        "axes.facecolor": "#F8FAFC",
    })


def plot_pareto_energy_vs_time(df_pareto: pd.DataFrame, out_path: Path) -> None:
    """
    Grafik 1: Çok Amaçlı Pareto Cephesi (Enerji Tüketimi Wh vs. Etkin Görev Tamamlama Süresi s).
    """
    fig, ax = plt.subplots(figsize=(9.6, 6.4), dpi=300)

    # Pareto cephesi noktalarını enerji sırasına göre çizgiyle birleştir
    pareto_pts = df_pareto[df_pareto["is_pareto_2d_energy_time"]].sort_values("mean_total_energy_wh")
    if len(pareto_pts) >= 2:
        ax.plot(
            pareto_pts["effective_time_s"],
            pareto_pts["mean_total_energy_wh"],
            color="#DC2626",
            linestyle="-.",
            linewidth=2.2,
            zorder=3,
            label="Pareto Cephesi (Baskılanmayan Sınır)",
        )

    placed_labels: List[Tuple[float, float]] = []
    for _, row in df_pareto.iterrows():
        mob = row["mobility"]
        sens = row["sensor_suite"]
        is_p = bool(row["is_pareto_2d_energy_time"])

        x = float(row["effective_time_s"])
        y = float(row["mean_total_energy_wh"])

        ax.scatter(
            x,
            y,
            s=195 if is_p else 135,
            c=MOBILITY_COLORS[mob],
            marker=SENSOR_MARKERS[sens],
            edgecolors="#DC2626" if is_p else "#0F172A",
            linewidths=2.3 if is_p else 1.1,
            alpha=0.94,
            zorder=5 if is_p else 4,
        )

        short_lbl = f"{mob.replace('DIFF_DRIVE', 'Diff').replace('ACKERMANN', 'Ack').replace('MECANUM', 'Mec')}+{sens}"
        # Çakışmayan etiket ofseti seçimi
        candidates = [(0.6, 0.05), (0.6, -0.13), (-5.2, 0.08), (-5.2, -0.13), (0.6, 0.16), (-4.5, 0.18)]
        tx, ty = x + 0.6, y + 0.05
        for dx_off, dy_off in candidates:
            cx_l, cy_l = x + dx_off, y + dy_off
            if all(( abs(cx_l - px) > 3.8 or abs(cy_l - py) > 0.12 ) for px, py in placed_labels):
                tx, ty = cx_l, cy_l
                break
        placed_labels.append((tx, ty))

        ax.annotate(
            f"{short_lbl}\n(Başarı: %{row['success_rate_pct']:.0f})",
            xy=(x, y),
            xytext=(tx, ty),
            fontsize=8.0,
            fontweight="bold" if is_p else "normal",
            color="#0F172A",
            arrowprops=dict(arrowstyle="-", color="#94A3B8", lw=0.8),
            bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#DC2626" if is_p else "#CBD5E1", alpha=0.90),
        )

    # Özel çift katmanlı lejant (Hareketlilik renkleri + Sensör işaretçileri)
    from matplotlib.lines import Line2D
    legend_elements = [
        Line2D([0], [0], color="#DC2626", lw=2.2, ls="-.", label="Pareto Optimal Sınır"),
    ]
    for m_key, m_col in MOBILITY_COLORS.items():
        legend_elements.append(
            Line2D([0], [0], marker="o", color="w", label=f"Hareketlilik: {MOBILITY_NAMES_TR[m_key]}",
                   markerfacecolor=m_col, markeredgecolor="#0F172A", markersize=9)
        )
    for s_key, s_mk in SENSOR_MARKERS.items():
        legend_elements.append(
            Line2D([0], [0], marker=s_mk, color="w", label=f"Sensör: {SENSOR_NAMES_TR[s_key]}",
                   markerfacecolor="#64748B", markeredgecolor="#0F172A", markersize=9)
        )

    ax.set_title(
        "Çok Amaçlı Eş-Tasarım Optimizasyonu: Enerji Tüketimi ve Görev Süresi Pareto Cephesi",
        fontsize=12.5,
        fontweight="bold",
        pad=14,
        color="#0F172A",
    )
    ax.set_xlabel("Ceza-Düzeltmeli Etkin Görev Tamamlama Süresi (s)  [Düşük = Daha İyi →]", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Ortalama Görev Enerji Tüketimi (Wh)  [Düşük = Daha İyi →]", fontsize=10.5, fontweight="bold")

    ax.margins(x=0.22, y=0.18)
    ax.legend(handles=legend_elements, loc="upper left", fontsize=8.5, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_scenario_success_heatmap(df_raw: pd.DataFrame, out_path: Path) -> None:
    """
    Grafik 2: 9 Konfigürasyon x 4 Senaryo Başarı Oranı (%) Isı Haritası.
    Hiçbir tekil robotun tüm görev profillerinde mutlak üstün olmadığını görsel olarak kanıtlar.
    """
    config_order = [
        f"{m}+{s}"
        for m in ("ACKERMANN", "DIFF_DRIVE", "MECANUM")
        for s in ("MINIMAL", "BALANCED", "FULL_360")
    ]
    scenario_order = [sc.scenario_id for sc in SCENARIOS]
    scenario_labels = [sc.title_tr for sc in SCENARIOS]

    pivot = (
        df_raw.groupby(["config_id", "scenario_name"])["success"]
        .mean()
        .unstack(fill_value=0.0)
        * 100.0
    )
    pivot = pivot.reindex(index=config_order, columns=scenario_order, fill_value=0.0)
    mat = pivot.to_numpy(dtype=float)

    fig, ax = plt.subplots(figsize=(9.2, 6.4), dpi=300)
    ax.grid(False)
    im = ax.imshow(mat, cmap="RdYlGn", vmin=0.0, vmax=100.0, aspect="auto")

    ax.set_xticks(np.arange(len(scenario_labels)))
    ax.set_xticklabels(scenario_labels, fontsize=9.8, fontweight="bold", color="#0F172A")

    pretty_configs = [
        c.replace("ACKERMANN", "Ackermann")
        .replace("DIFF_DRIVE", "Diff-Drive")
        .replace("MECANUM", "Mecanum")
        .replace("+", "  +  ")
        for c in config_order
    ]
    ax.set_yticks(np.arange(len(pretty_configs)))
    ax.set_yticklabels(pretty_configs, fontsize=9.5, fontweight="bold", color="#0F172A")

    # Hücre içi yüzde ve baskın başarısızlık nedeni etiketi
    for i, cfg in enumerate(config_order):
        for j, sc_id in enumerate(scenario_order):
            val = mat[i, j]
            sub = df_raw[(df_raw["config_id"] == cfg) & (df_raw["scenario_name"] == sc_id)]
            fails = sub[~sub["success"]]["termination_reason"]
            note = ""
            if len(fails) > 0:
                top_fail = str(fails.mode().iloc[0])
                if top_fail == "BATTERY_DEPLETED":
                    note = "\n(Batarya Tükendi)"
                elif top_fail == "OBSTACLE_COLLISION":
                    note = "\n(Kör Nokta Çarp.)"
                elif top_fail == "WALL_COLLISION":
                    note = "\n(Dar Viraj/Duvar)"
                elif top_fail == "TIMEOUT":
                    note = "\n(Süre Aşımı)"

            txt_color = "#0F172A" if 25.0 <= val <= 82.0 else ("#052E16" if val > 82.0 else "white")
            ax.text(
                j,
                i,
                f"%{val:.0f}{note}",
                ha="center",
                va="center",
                fontsize=8.6,
                fontweight="bold",
                color=txt_color,
            )

    cbar = fig.colorbar(im, ax=ax, fraction=0.035, pad=0.03)
    cbar.set_label("Görev Başarı Oranı (%)", fontsize=10, fontweight="bold")

    ax.set_title(
        "Senaryo Bazlı Görev Başarı Oranı Isı Haritası (9 Eş-Tasarım Konfigürasyonu × 4 Tesis)",
        fontsize=12.0,
        fontweight="bold",
        pad=14,
        color="#0F172A",
    )
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_energy_breakdown_stacked(df_raw: pd.DataFrame, out_path: Path) -> None:
    """
    Grafik 3: Yığılmış Çubuk Grafiği — Toplam Enerji Tüketiminin Çekiş/Dönüş (Hareketlilik)
    ve Sensör/Hesaplama (Aviyonik) Bileşenlerine Ayrıştırılması.
    """
    config_order = [
        f"{m}+{s}"
        for m in ("ACKERMANN", "DIFF_DRIVE", "MECANUM")
        for s in ("MINIMAL", "BALANCED", "FULL_360")
    ]

    agg = (
        df_raw.groupby("config_id", as_index=False)
        .agg(
            traction_wh=("traction_energy_wh", "mean"),
            turning_wh=("turning_energy_wh", "mean"),
            sensor_wh=("sensor_energy_wh", "mean"),
            compute_wh=("compute_energy_wh", "mean"),
        )
        .set_index("config_id")
        .reindex(config_order)
    )

    x = np.arange(len(config_order))
    width = 0.58

    trac = agg["traction_wh"].to_numpy(dtype=float)
    turn = agg["turning_wh"].to_numpy(dtype=float)
    sens = agg["sensor_wh"].to_numpy(dtype=float)
    comp = agg["compute_wh"].to_numpy(dtype=float)
    totals = trac + turn + sens + comp

    fig, ax = plt.subplots(figsize=(10.2, 6.0), dpi=300)
    ax.bar(x, trac, width, label="Doğrusal Çekiş & Makara Sürtünmesi (Wh)", color="#2563EB")
    ax.bar(x, turn, width, bottom=trac, label="Dönüş / Yönlendirme Kayıpları (Wh)", color="#60A5FA")
    ax.bar(x, sens, width, bottom=trac + turn, label="Sensör Donanımı Gücü (Wh)", color="#F59E0B")
    ax.bar(
        x,
        comp,
        width,
        bottom=trac + turn + sens,
        label="Yerleşik Algı İşlemcisi / GPU Gücü (Wh)",
        color="#EF4444",
    )

    # Görev batarya bütçesi referans sınırı (3.20 Wh)
    ax.axhline(
        3.20,
        color="#991B1B",
        linestyle="--",
        linewidth=1.6,
        label="Tek Görev Batarya Kapasite Sınırı (3.20 Wh)",
    )

    for idx, tot in enumerate(totals):
        ax.text(
            idx,
            tot + 0.05,
            f"{tot:.2f} Wh",
            ha="center",
            va="bottom",
            fontsize=8.5,
            fontweight="bold",
            color="#0F172A",
        )

    labels = [
        c.replace("ACKERMANN", "Ackermann")
        .replace("DIFF_DRIVE", "Diff-Drive")
        .replace("MECANUM", "Mecanum")
        .replace("+", "\n+ ")
        for c in config_order
    ]
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.8, fontweight="bold")
    ax.set_ylabel("Ortalama Enerji Tüketimi (Wh)", fontsize=10.5, fontweight="bold")
    ax.set_title(
        "Eş-Tasarım Konfigürasyonlarına Göre Alt Sistem Enerji Tüketimi Ayrışımı",
        fontsize=12.2,
        fontweight="bold",
        pad=14,
        color="#0F172A",
    )
    ax.set_ylim(0, max(3.55, float(np.max(totals)) * 1.16))
    ax.legend(loc="upper left", fontsize=8.8, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_trajectory_and_fov_comparison(out_path: Path) -> None:
    """
    Grafik 4: Dar Koridorlar (Narrow Aisles) Senaryosunda Ackermann, Diff-Drive ve Mecanum
    Yörüngelerinin + Sensör FoV Kapsama Geometrilerinin 2B Üstten Karşılaştırması.
    """
    narrow_sc = BenchmarkScenario(
        scenario_id="Narrow_Aisle_Trajectory_Demo",
        title_tr="Dar Koridorlar",
        layout_type=FacilityLayoutType.NARROW_AISLES,
        payload_kg=5.0,
        seeds=(201,),
    )

    configs_to_compare = [
        (MobilityType.ACKERMANN, SensorSuiteType.MINIMAL, "Ackermann + Minimal (90° FoV)"),
        (MobilityType.DIFF_DRIVE, SensorSuiteType.BALANCED, "Diff-Drive + Dengeli (180°+Arka FoV)"),
        (MobilityType.MECANUM, SensorSuiteType.FULL_360, "Mecanum + Tam Kapsama (360° FoV)"),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 5.2), dpi=300, sharex=True, sharey=True)

    for ax, (mob, sens, sub_title) in zip(axes, configs_to_compare):
        metrics, traj, env = run_single_episode(narrow_sc, mob, sens, seed=201)

        ax.set_facecolor("#0F172A")
        ax.grid(True, color="#1E293B", linestyle=":", linewidth=0.7)

        # Duvarları ve rafları çiz
        for w in env.walls:
            fc = "#475569" if w.kind == "border" else "#334155"
            ec = "#94A3B8" if w.kind != "border" else "#64748B"
            ax.add_patch(
                Rectangle((w.xmin, w.ymin), w.width, w.height, facecolor=fc, edgecolor=ec, linewidth=0.9)
            )

        # Paletleri çiz
        for obs in env.obstacles:
            ax.add_patch(
                Circle((obs.x, obs.y), obs.radius, facecolor="#D97706", edgecolor="#FDE68A", linewidth=1.0, zorder=4)
            )

        # İstasyonları çiz
        for idx, st in enumerate(env.stations):
            ax.add_patch(
                Circle((st.x, st.y), st.radius_m, facecolor="#064E3B", edgecolor="#34D399", linewidth=1.3, alpha=0.85, zorder=3)
            )
            ax.text(st.x, st.y, f"S{idx+1}", color="white", fontsize=7.5, fontweight="bold", ha="center", va="center", zorder=6)

        # Gerçek simülasyon yörüngesini çiz
        if len(traj) >= 2:
            tx = [p[0] for p in traj]
            ty = [p[1] for p in traj]
            col = "#34D399" if mob == MobilityType.ACKERMANN else (
                "#60A5FA" if mob == MobilityType.DIFF_DRIVE else "#C084FC"
            )
            ax.plot(tx, ty, color=col, linewidth=2.2, zorder=5, label="İzlenen Yörünge")
            ax.scatter([tx[0]], [ty[0]], color="#FBBF24", s=55, zorder=7, edgecolors="black", label="Başlangıç")
            ax.scatter([tx[-1]], [ty[-1]], color="#F87171" if not metrics.success else "#22C55E", s=65, marker="X" if not metrics.success else "*", zorder=7)

            # Yörünge ortasında temsili FoV konisi gösterimi
            mid_idx = min(len(traj) - 2, max(1, len(traj) // 2))
            mx, my = traj[mid_idx]
            heading_deg = math.degrees(math.atan2(ty[mid_idx + 1] - my, tx[mid_idx + 1] - mx))
            if sens == SensorSuiteType.MINIMAL:
                ax.add_patch(Wedge((mx, my), 3.0, heading_deg - 45, heading_deg + 45, facecolor="#FBBF24", alpha=0.26, edgecolor="#FBBF24"))
            elif sens == SensorSuiteType.BALANCED:
                ax.add_patch(Wedge((mx, my), 3.6, heading_deg - 90, heading_deg + 90, facecolor="#22D3EE", alpha=0.24, edgecolor="#22D3EE"))
                ax.add_patch(Wedge((mx, my), 1.9, heading_deg + 142, heading_deg + 218, facecolor="#22D3EE", alpha=0.24, edgecolor="#22D3EE"))
            else:
                ax.add_patch(Circle((mx, my), 4.0, facecolor="#34D399", alpha=0.20, edgecolor="#34D399"))

        status_tr = "BAŞARILI" if metrics.success else f"BAŞARISIZ ({metrics.termination_reason})"
        ax.set_title(
            f"{sub_title}\n[{status_tr} | Süre: {metrics.completion_time_s:.1f}s | Enerji: {metrics.total_energy_wh:.2f} Wh]",
            fontsize=9.3,
            fontweight="bold",
            color="#0F172A",
        )
        ax.set_xlim(0, env.width_m)
        ax.set_ylim(0, env.height_m)
        ax.set_aspect("equal")
        ax.set_xlabel("X Konumu (m)", fontsize=9, fontweight="bold")

    axes[0].set_ylabel("Y Konumu (m)", fontsize=9.5, fontweight="bold")
    fig.suptitle(
        "Dar Koridor Senaryosunda Hareketlilik Yörüngeleri ve Görüş Alanı (FoV) Geometrileri Karşılaştırması",
        fontsize=12.4,
        fontweight="bold",
        y=0.99,
        color="#0F172A",
    )
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main() -> None:
    root_dir = Path(__file__).resolve().parent
    data_dir = root_dir / "results" / "data"
    plots_dir = root_dir / "results" / "plots"
    data_dir.mkdir(parents=True, exist_ok=True)
    plots_dir.mkdir(parents=True, exist_ok=True)

    df_raw, df_pareto = run_all_benchmarks()

    raw_csv_path = data_dir / "codesign_results.csv"
    pareto_csv_path = data_dir / "pareto_front.csv"
    df_raw.to_csv(raw_csv_path, index=False, encoding="utf-8")
    df_pareto.to_csv(pareto_csv_path, index=False, encoding="utf-8")

    print("\n" + "=" * 78)
    print("PARETO OPTİMİZASYON ÖZET TABLOSU (9 KONFİGÜRASYON):")
    print("=" * 78)
    print(
        df_pareto[
            [
                "config_id",
                "success_rate_pct",
                "mean_completion_time_s",
                "mean_total_energy_wh",
                "mean_blind_spot_incidents",
                "platform_cost_usd",
                "is_pareto_2d_energy_time",
                "is_pareto_4d_codesign",
            ]
        ].to_string(index=False)
    )

    setup_plot_style()
    print("\n[Grafikler Üretiliyor (300 DPI)]...")
    p1 = plots_dir / "pareto_energy_vs_time.png"
    p2 = plots_dir / "scenario_success_heatmap.png"
    p3 = plots_dir / "energy_breakdown_stacked.png"
    p4 = plots_dir / "trajectory_and_fov_comparison.png"

    plot_pareto_energy_vs_time(df_pareto, p1)
    plot_scenario_success_heatmap(df_raw, p2)
    plot_energy_breakdown_stacked(df_raw, p3)
    plot_trajectory_and_fov_comparison(p4)

    for p in (raw_csv_path, pareto_csv_path, p1, p2, p3, p4):
        print(f"  [OK] Kaydedildi: {p.relative_to(root_dir)}")
    print("\nDeney paketi ve Pareto grafik üretimi sıfır hata ile tamamlandı.")


if __name__ == "__main__":
    main()

"""
Platform spesifikasyonları, eyleyici boyutlandırma parametreleri, sensör paketleri,
batarya kapasiteleri, maliyet tahminleri ve simülasyon sabitleri.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Dict, List, Tuple
import math


class MobilityType(str, Enum):
    """Robot hareketlilik (mobilite) mimarisi türleri."""
    DIFF_DRIVE = "DIFF_DRIVE"
    ACKERMANN = "ACKERMANN"
    MECANUM = "MECANUM"


class SensorSuiteType(str, Enum):
    """Sensör yerleşimi ve algılama paketi seçenekleri."""
    MINIMAL = "MINIMAL"
    BALANCED = "BALANCED"
    FULL_360 = "FULL_360"


class FacilityLayoutType(str, Enum):
    """Endüstriyel tesis yerleşim senaryoları."""
    OPEN_WAREHOUSE = "OPEN_WAREHOUSE"
    NARROW_AISLES = "NARROW_AISLES"
    TIGHT_DOCKING = "TIGHT_DOCKING"
    CLUTTERED_DYNAMIC = "CLUTTERED_DYNAMIC"


@dataclass(frozen=True)
class MobilitySpec:
    """Hareketlilik platformunun fiziksel, kinematik ve elektromekanik parametreleri."""
    mobility_type: MobilityType
    display_name_tr: str
    chassis_mass_kg: float          # Şasi + motorlar + tekerlekler kütlesi (kg)
    wheel_radius_m: float           # Tekerlek yarıçapı (m)
    wheelbase_m: float              # Aks mesafesi L (m)
    track_width_m: float            # İz genişliği W (m)
    robot_length_m: float           # Gövde uzunluğu (m)
    robot_width_m: float            # Gövde genişliği (m)
    collision_radius_m: float       # Etkin çarpışma zarfı yarıçapı (m)
    v_max_mps: float                # Maksimum ileri doğrusal hız (m/s)
    v_reverse_max_mps: float        # Maksimum geri hız (m/s)
    vy_max_mps: float               # Maksimum yanal (holonomik strafe) hız (m/s)
    omega_max_radps: float          # Maksimum açısal hız (rad/s)
    accel_max_mps2: float           # Maksimum doğrusal ivme (m/s^2)
    alpha_max_radps2: float         # Maksimum açısal ivme (rad/s^2)
    max_steer_angle_rad: float      # Maksimum direksiyon açısı delta_max (rad, yalnızca Ackermann)
    rolling_friction_mu: float      # Yuvarlanma direnci katsayısı (mu_r)
    lateral_friction_factor: float  # Yanal kayma/makara sürtünme çarpanı
    drivetrain_efficiency: float    # Aktarma organı verimi (eta in (0, 1])
    turning_scrub_coeff: float      # Dönüş/direksiyon sürtünme güç katsayısı (W / (rad/s))
    actuator_standby_watts: float   # Sürücü ve motor boşta/tutma güç tüketimi (W)
    num_drive_actuators: int        # Tahrik motoru sayısı
    gear_ratio: float               # Redüktör tahvil oranı
    cost_usd: float                 # Tahmini mekanik + eyleyici maliyeti ($)

    @property
    def min_turning_radius_m(self) -> float:
        """Minimum dönüş yarıçapı R_min (m)."""
        if self.mobility_type == MobilityType.ACKERMANN and self.max_steer_angle_rad > 1e-6:
            return self.wheelbase_m / math.tan(self.max_steer_angle_rad)
        return 0.0


@dataclass(frozen=True)
class SensorConeSpec:
    """Tek bir sensör modülünün gövde eksenine göre konumu ve görüş alanı (FoV)."""
    name: str
    mount_offset_xy: Tuple[float, float]  # Gövde merkezine göre (x_ileri, y_sol) ofseti (m)
    center_angle_deg: float               # Gövde ileri eksenine göre merkez açı (derece)
    fov_deg: float                        # Görüş açısı genişliği (derece)
    max_range_m: float                    # Maksimum menzil (m)
    num_rays: int                         # Işın izleme (raycasting) çözünürlüğü


@dataclass(frozen=True)
class SensorSuiteSpec:
    """Sensör paketi donanım, güç, hesaplama yükü ve maliyet parametreleri."""
    suite_type: SensorSuiteType
    display_name_tr: str
    cones: Tuple[SensorConeSpec, ...]
    sensor_power_watts: float       # Sensör donanımı anlık güç çekişi (W)
    compute_power_watts: float      # Algılama işlemcisi (MCU / Edge GPU) güç çekişi (W)
    mass_kg: float                  # Sensör + işlemci + kablo demeti kütlesi (kg)
    memory_decay_sec: float         # Algılanan engellerin kısa süreli harita belleğinde kalma süresi (s)
    cost_usd: float                 # Sensör + algılama bilgisayarı maliyeti ($)

    @property
    def total_avionics_watts(self) -> float:
        """Toplam sensör + yerleşik hesaplama gücü (W)."""
        return self.sensor_power_watts + self.compute_power_watts


@dataclass(frozen=True)
class BatterySpec:
    """Görev döngüsü için tahsis edilen enerji depolama modülü spesifikasyonu."""
    capacity_wh: float              # Görev bütçesi nominal enerji kapasitesi (Wh)
    mass_kg: float                  # Batarya/süperkapasitör modül kütlesi (kg)
    nominal_voltage_v: float        # Nominal bara gerilimi (V)
    cost_usd: float                 # Enerji paketi maliyeti ($)


# --- Simülasyon ve Dünya Sabitleri ---
GRAVITY_MPS2: float = 9.81
SIM_DT: float = 0.05                # 20 Hz deterministik fizik adımı (50 ms)
RENDER_FPS: int = 60                # Etkileşimli Pygame arayüz kare hızı

WORLD_WIDTH_M: float = 24.0         # Tesis genişliği (m)
WORLD_HEIGHT_M: float = 16.0        # Tesis yüksekliği (m)
GRID_RESOLUTION_M: float = 0.25     # A* ayrık ızgara boyutu (m) -> 96 x 64 hassas koridor ızgarası

PAYLOAD_OPTIONS_KG: List[float] = [0.0, 20.0, 50.0]

# Görev başına tahsis edilen hızlı şarjlı endüstriyel görev batarya hücresi (3.20 Wh)
DEFAULT_BATTERY = BatterySpec(
    capacity_wh=3.20,
    mass_kg=3.2,
    nominal_voltage_v=24.0,
    cost_usd=420.0,
)


# --- 3 Hareketlilik Platformu Tanımı ---
MOBILITY_SPECS: Dict[MobilityType, MobilitySpec] = {
    MobilityType.DIFF_DRIVE: MobilitySpec(
        mobility_type=MobilityType.DIFF_DRIVE,
        display_name_tr="Diferansiyel Sürüş (Diff-Drive)",
        chassis_mass_kg=28.0,
        wheel_radius_m=0.09,
        wheelbase_m=0.46,
        track_width_m=0.46,
        robot_length_m=0.66,
        robot_width_m=0.52,
        collision_radius_m=0.35,
        v_max_mps=1.42,
        v_reverse_max_mps=0.75,
        vy_max_mps=0.0,
        omega_max_radps=2.35,
        accel_max_mps2=1.35,
        alpha_max_radps2=3.60,
        max_steer_angle_rad=0.0,
        rolling_friction_mu=0.032,
        lateral_friction_factor=1.0,
        drivetrain_efficiency=0.82,
        turning_scrub_coeff=7.5,
        actuator_standby_watts=8.5,
        num_drive_actuators=2,
        gear_ratio=16.0,
        cost_usd=1850.0,
    ),
    MobilityType.ACKERMANN: MobilitySpec(
        mobility_type=MobilityType.ACKERMANN,
        display_name_tr="Ackermann Yönlendirme (Araba Tipi)",
        chassis_mass_kg=30.0,
        wheel_radius_m=0.10,
        wheelbase_m=0.56,
        track_width_m=0.46,
        robot_length_m=0.74,
        robot_width_m=0.52,
        collision_radius_m=0.38,
        v_max_mps=1.72,
        v_reverse_max_mps=0.85,
        vy_max_mps=0.0,
        omega_max_radps=1.85,
        accel_max_mps2=1.40,
        alpha_max_radps2=2.80,
        max_steer_angle_rad=math.radians(30.5),  # R_min = 0.56 / tan(30.5°) ≈ 0.95 m
        rolling_friction_mu=0.023,
        lateral_friction_factor=1.0,
        drivetrain_efficiency=0.88,
        turning_scrub_coeff=4.0,
        actuator_standby_watts=6.5,
        num_drive_actuators=1,
        gear_ratio=14.0,
        cost_usd=2100.0,
    ),
    MobilityType.MECANUM: MobilitySpec(
        mobility_type=MobilityType.MECANUM,
        display_name_tr="Mecanum Tekerlek (Holonomik)",
        chassis_mass_kg=36.5,
        wheel_radius_m=0.085,
        wheelbase_m=0.50,
        track_width_m=0.48,
        robot_length_m=0.68,
        robot_width_m=0.56,
        collision_radius_m=0.36,
        v_max_mps=1.32,
        v_reverse_max_mps=1.10,
        vy_max_mps=1.08,
        omega_max_radps=2.10,
        accel_max_mps2=1.30,
        alpha_max_radps2=3.40,
        max_steer_angle_rad=0.0,
        rolling_friction_mu=0.052,
        lateral_friction_factor=1.34,
        drivetrain_efficiency=0.62,
        turning_scrub_coeff=10.5,
        actuator_standby_watts=14.0,
        num_drive_actuators=4,
        gear_ratio=18.0,
        cost_usd=3250.0,
    ),
}


# --- 3 Sensör Paketi Tanımı ---
SENSOR_SUITE_SPECS: Dict[SensorSuiteType, SensorSuiteSpec] = {
    SensorSuiteType.MINIMAL: SensorSuiteSpec(
        suite_type=SensorSuiteType.MINIMAL,
        display_name_tr="Minimal (Ön 90° Dar FoV)",
        cones=(
            SensorConeSpec(
                name="front_narrow_cam",
                mount_offset_xy=(0.26, 0.0),
                center_angle_deg=0.0,
                fov_deg=90.0,
                max_range_m=4.2,
                num_rays=37,
            ),
        ),
        sensor_power_watts=4.0,
        compute_power_watts=8.0,    # Toplam = 12 W
        mass_kg=0.8,
        memory_decay_sec=2.5,
        cost_usd=380.0,
    ),
    SensorSuiteType.BALANCED: SensorSuiteSpec(
        suite_type=SensorSuiteType.BALANCED,
        display_name_tr="Dengeli (Ön 180° + Arka Yakınlık)",
        cones=(
            SensorConeSpec(
                name="front_180_lidar",
                mount_offset_xy=(0.22, 0.0),
                center_angle_deg=0.0,
                fov_deg=180.0,
                max_range_m=6.2,
                num_rays=73,
            ),
            SensorConeSpec(
                name="rear_proximity",
                mount_offset_xy=(-0.26, 0.0),
                center_angle_deg=180.0,
                fov_deg=75.0,
                max_range_m=2.8,
                num_rays=19,
            ),
        ),
        sensor_power_watts=11.0,
        compute_power_watts=17.0,   # Toplam = 28 W
        mass_kg=2.2,
        memory_decay_sec=5.5,
        cost_usd=1200.0,
    ),
    SensorSuiteType.FULL_360: SensorSuiteSpec(
        suite_type=SensorSuiteType.FULL_360,
        display_name_tr="Tam Kapsama (360° LiDAR + GPU)",
        cones=(
            SensorConeSpec(
                name="omni_360_lidar",
                mount_offset_xy=(0.0, 0.0),
                center_angle_deg=0.0,
                fov_deg=360.0,
                max_range_m=8.2,
                num_rays=144,
            ),
        ),
        sensor_power_watts=24.0,
        compute_power_watts=41.0,   # Toplam = 65 W
        mass_kg=4.6,
        memory_decay_sec=9.0,
        cost_usd=2950.0,
    ),
}


FACILITY_DISPLAY_NAMES_TR: Dict[FacilityLayoutType, str] = {
    FacilityLayoutType.OPEN_WAREHOUSE: "Geniş Depo (Uzun Menzil)",
    FacilityLayoutType.NARROW_AISLES: "Dar Koridorlar (Keskin Dönüş)",
    FacilityLayoutType.TIGHT_DOCKING: "Sıkışık Yükleme Alanı (Yanal Park)",
    FacilityLayoutType.CLUTTERED_DYNAMIC: "Dinamik Kalabalık Tesis",
}


def estimate_total_platform_cost_usd(
    mobility: MobilityType,
    sensor_suite: SensorSuiteType,
    battery: BatterySpec = DEFAULT_BATTERY,
) -> float:
    """Toplam robot platform maliyetini ($) hesaplar."""
    return (
        MOBILITY_SPECS[mobility].cost_usd
        + SENSOR_SUITE_SPECS[sensor_suite].cost_usd
        + battery.cost_usd
    )


def compute_total_mass_kg(
    mobility: MobilityType,
    sensor_suite: SensorSuiteType,
    payload_kg: float,
    battery: BatterySpec = DEFAULT_BATTERY,
) -> float:
    """Şasi + sensör/hesaplama birimi + batarya + faydalı yük toplam kütlesini (kg) döndürür."""
    return (
        MOBILITY_SPECS[mobility].chassis_mass_kg
        + SENSOR_SUITE_SPECS[sensor_suite].mass_kg
        + battery.mass_kg
        + max(0.0, payload_kg)
    )

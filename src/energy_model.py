"""
Eyleyici Boyutlandırma, Çekiş Dinamiği ve Elektromekanik Enerji Tüketim Modeli.

Fiziksel Güç Denklemi (Watt):
    P_toplam = P_cekis(kütle, yük, v, a, mu, eta) + P_donus(omega, alpha, kütle) + P_sensor + P_hesaplama
"""

from dataclasses import dataclass

from src.config import (
    BatterySpec,
    DEFAULT_BATTERY,
    GRAVITY_MPS2,
    MobilitySpec,
    MobilityType,
    SensorSuiteSpec,
)
from src.kinematics import KinematicState


@dataclass
class PowerSample:
    """Tek bir zaman adımındaki anlık güç bileşenleri ve eyleyici torku."""
    p_traction_w: float
    p_turning_w: float
    p_sensors_w: float
    p_compute_w: float
    p_total_w: float
    actuator_torque_nm: float


class EnergySystem:
    """
    Robotun anlık güç çekişini (W), kümülatif enerji sarfiyatını (Wh),
    batarya şarj durumunu (SoC %) ve tepe eyleyici torkunu (Nm) hesaplar.
    """

    def __init__(
        self,
        mobility_spec: MobilitySpec,
        sensor_spec: SensorSuiteSpec,
        payload_kg: float,
        battery_spec: BatterySpec = DEFAULT_BATTERY,
    ) -> None:
        self.mobility_spec = mobility_spec
        self.sensor_spec = sensor_spec
        self.battery_spec = battery_spec
        self.payload_kg = max(0.0, payload_kg)

        self.traction_energy_wh: float = 0.0
        self.turning_energy_wh: float = 0.0
        self.sensor_energy_wh: float = 0.0
        self.compute_energy_wh: float = 0.0
        self.total_energy_wh: float = 0.0

        self.instant_power: PowerSample = PowerSample(
            p_traction_w=0.0,
            p_turning_w=0.0,
            p_sensors_w=sensor_spec.sensor_power_watts,
            p_compute_w=sensor_spec.compute_power_watts,
            p_total_w=sensor_spec.total_avionics_watts,
            actuator_torque_nm=0.0,
        )
        self.peak_power_w: float = self.instant_power.p_total_w
        self.peak_torque_nm: float = 0.0

    @property
    def total_mass_kg(self) -> float:
        """Toplam sistem kütlesi (şasi + sensör/GPU + batarya + faydalı yük)."""
        return (
            self.mobility_spec.chassis_mass_kg
            + self.sensor_spec.mass_kg
            + self.battery_spec.mass_kg
            + self.payload_kg
        )

    @property
    def remaining_wh(self) -> float:
        """Kalan batarya enerjisi (Wh)."""
        return max(0.0, self.battery_spec.capacity_wh - self.total_energy_wh)

    @property
    def soc_pct(self) -> float:
        """Kalan batarya yüzdesi (%)."""
        if self.battery_spec.capacity_wh <= 0:
            return 0.0
        return max(0.0, 100.0 * self.remaining_wh / self.battery_spec.capacity_wh)

    @property
    def is_depleted(self) -> bool:
        """Bataryanın tamamen tükenip tükenmediğini döndürür."""
        return self.remaining_wh <= 1e-6

    def reset(self, payload_kg: float | None = None) -> None:
        """Enerji sayaçlarını ve batarya doluluğunu (%100) sıfırlar."""
        if payload_kg is not None:
            self.payload_kg = max(0.0, payload_kg)
        self.traction_energy_wh = 0.0
        self.turning_energy_wh = 0.0
        self.sensor_energy_wh = 0.0
        self.compute_energy_wh = 0.0
        self.total_energy_wh = 0.0
        self.peak_power_w = self.sensor_spec.total_avionics_watts
        self.peak_torque_nm = 0.0

    def step(self, state: KinematicState, dt: float) -> PowerSample:
        """
        Fiziksel kuvvet, ivme, aktarma verimi ve aviyonik yüklerden dt süresince
        çekilen gücü ve enerjiyi entegre eder.
        """
        mass = self.total_mass_kg
        ms = self.mobility_spec
        eta = max(0.1, ms.drivetrain_efficiency)

        abs_vx = abs(state.vx_body)
        abs_vy = abs(state.vy_body)
        abs_omega = abs(state.omega)
        is_moving = (abs_vx > 0.01) or (abs_vy > 0.01) or (abs_omega > 0.02)

        # 1. Yuvarlanma direnci ve yanal makara kayma kuvvetleri (Newton)
        f_roll_long = ms.rolling_friction_mu * mass * GRAVITY_MPS2
        f_roll_lat = ms.rolling_friction_mu * ms.lateral_friction_factor * mass * GRAVITY_MPS2

        # İvmelenme kuvveti (rejeneratif frenleme yok; yalnızca pozitif mekanik iş)
        pos_accel_power_long = mass * max(0.0, state.ax_body * state.vx_body)
        pos_accel_power_lat = mass * max(0.0, state.ay_body * state.vy_body)

        p_mech_linear = (
            f_roll_long * abs_vx
            + f_roll_lat * abs_vy
            + pos_accel_power_long
            + pos_accel_power_lat
        )

        standby_w = ms.actuator_standby_watts if is_moving else (0.35 * ms.actuator_standby_watts)
        p_traction = (p_mech_linear / eta) + standby_w

        # 2. Dönüş / Yönlendirme Sürtünmesi ve Açısal İvme Gücü (Watt)
        # Gövde eylemsizlik momenti yaklaşık I_zz = 1/12 * M * (L^2 + W^2)
        i_zz = (1.0 / 12.0) * mass * (ms.robot_length_m ** 2 + ms.robot_width_m ** 2)
        rot_accel_power = i_zz * max(0.0, state.alpha * state.omega)
        mass_ratio = mass / 35.0

        if ms.mobility_type == MobilityType.ACKERMANN:
            # Direksiyon servo gücü + viraj lastik yanal sürüklenmesi
            steer_factor = 1.0 + 1.8 * abs(state.steer_angle)
            p_turning = (ms.turning_scrub_coeff * abs_omega * mass_ratio * steer_factor + rot_accel_power) / eta
        else:
            p_turning = (ms.turning_scrub_coeff * abs_omega * mass_ratio + rot_accel_power) / eta

        # 3. Eyleyici (Tekerlek Mil) Tork Hesabı (Nm) - Eyleyici boyutlandırma metriği
        total_trac_force = (
            (f_roll_long + mass * abs(state.ax_body)) * (1.0 if abs_vx > 0.01 else 0.0)
            + (f_roll_lat + mass * abs(state.ay_body)) * (1.0 if abs_vy > 0.01 else 0.0)
            + (2.0 * i_zz * abs(state.alpha) / max(0.2, ms.track_width_m)) * (1.0 if abs_omega > 0.02 else 0.0)
        )
        wheel_torque_per_actuator = (
            (total_trac_force * ms.wheel_radius_m) / (max(1, ms.num_drive_actuators) * eta)
        )

        # 4. Sürekli Sensör ve Yerleşik Hesaplama (GPU/MCU) Gücü
        p_sensors = self.sensor_spec.sensor_power_watts
        p_compute = self.sensor_spec.compute_power_watts

        p_total = p_traction + p_turning + p_sensors + p_compute

        # Wh entegrasyonu (1 Wh = 3600 Joule)
        dt_hours = dt / 3600.0
        self.traction_energy_wh += p_traction * dt_hours
        self.turning_energy_wh += p_turning * dt_hours
        self.sensor_energy_wh += p_sensors * dt_hours
        self.compute_energy_wh += p_compute * dt_hours
        self.total_energy_wh += p_total * dt_hours

        self.peak_power_w = max(self.peak_power_w, p_total)
        self.peak_torque_nm = max(self.peak_torque_nm, wheel_torque_per_actuator)

        self.instant_power = PowerSample(
            p_traction_w=p_traction,
            p_turning_w=p_turning,
            p_sensors_w=p_sensors,
            p_compute_w=p_compute,
            p_total_w=p_total,
            actuator_torque_nm=wheel_torque_per_actuator,
        )
        return self.instant_power

"""
Diferansiyel Sürüş (Differential Drive), Ackermann Yönlendirme (Bisiklet Modeli + R_min)
ve Mecanum Tekerlek (Holonomik) kinematik modelleri.
"""

from dataclasses import dataclass, field
from typing import Tuple
import math

from src.config import MobilitySpec, MobilityType


def normalize_angle(angle_rad: float) -> float:
    """Açıyı [-pi, +pi] aralığına normalize eder."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass
class KinematicState:
    """Robotun dünya ve gövde eksenlerindeki anlık kinematik durumu."""
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    vx_body: float = 0.0
    vy_body: float = 0.0
    omega: float = 0.0
    ax_body: float = 0.0
    ay_body: float = 0.0
    alpha: float = 0.0
    steer_angle: float = 0.0
    wheel_speeds_radps: Tuple[float, ...] = field(default_factory=lambda: (0.0, 0.0))

    @property
    def linear_speed_mps(self) -> float:
        """Gövde düzlemindeki bileşke doğrusal hız büyüklüğü (m/s)."""
        return math.hypot(self.vx_body, self.vy_body)


@dataclass
class ControlCommand:
    """Planlayıcı tarafından üretilen gövde ekseni hız/direksiyon komutu."""
    vx_cmd: float = 0.0         # İleri (+)/geri (-) hız komutu (m/s)
    vy_cmd: float = 0.0         # Yanal sol (+)/sağ (-) hız komutu (m/s, yalnızca Mecanum)
    omega_cmd: float = 0.0      # Açısal hız komutu (rad/s)
    steer_cmd: float | None = None  # Doğrudan direksiyon açısı komutu (rad, Ackermann için isteğe bağlı)


class KinematicsEngine:
    """Seçilen hareketlilik mimarisine göre hız/ivme kısıtlarını ve durum entegrasyonunu uygular."""

    def __init__(self, spec: MobilitySpec) -> None:
        self.spec = spec
        self.max_steer_rate_radps: float = 1.95

    def step(
        self,
        state: KinematicState,
        cmd: ControlCommand,
        dt: float,
    ) -> KinematicState:
        """Verilen kontrol komutunu kinematik kısıtlar altında dt süresince ilerletir."""
        if self.spec.mobility_type == MobilityType.DIFF_DRIVE:
            return self._step_diff_drive(state, cmd, dt)
        if self.spec.mobility_type == MobilityType.ACKERMANN:
            return self._step_ackermann(state, cmd, dt)
        if self.spec.mobility_type == MobilityType.MECANUM:
            return self._step_mecanum(state, cmd, dt)
        raise ValueError(f"Bilinmeyen hareketlilik tipi: {self.spec.mobility_type}")

    def _clamp_accel(self, current: float, target: float, max_rate: float, dt: float) -> float:
        delta = target - current
        max_delta = max_rate * dt
        if abs(delta) <= max_delta:
            return target
        return current + math.copysign(max_delta, delta)

    def _integrate_pose(
        self,
        x: float,
        y: float,
        theta: float,
        vx_body: float,
        vy_body: float,
        omega: float,
        dt: float,
    ) -> Tuple[float, float, float]:
        """Orta nokta (Runge-Kutta 2) yaklaşımıyla dünya koordinatlarını günceller."""
        theta_mid = theta + 0.5 * omega * dt
        cos_t = math.cos(theta_mid)
        sin_t = math.sin(theta_mid)
        vx_world = vx_body * cos_t - vy_body * sin_t
        vy_world = vx_body * sin_t + vy_body * cos_t
        new_x = x + vx_world * dt
        new_y = y + vy_world * dt
        new_theta = normalize_angle(theta + omega * dt)
        return new_x, new_y, new_theta

    def _step_diff_drive(
        self,
        state: KinematicState,
        cmd: ControlCommand,
        dt: float,
    ) -> KinematicState:
        """
        Diferansiyel Sürüş (Unicycle) Kinematik Modeli:
        vy_body = 0 (yanal hareket yok), R_min = 0 (yerinde dönebilir).
        w_L = (v - omega * W / 2) / r,  w_R = (v + omega * W / 2) / r
        """
        r = self.spec.wheel_radius_m
        half_w = 0.5 * self.spec.track_width_m

        target_vx = max(-self.spec.v_reverse_max_mps, min(self.spec.v_max_mps, cmd.vx_cmd))
        target_omega = max(-self.spec.omega_max_radps, min(self.spec.omega_max_radps, cmd.omega_cmd))

        # Tekerlek doyumu kontrolü: yüksek açısal hızda doğrusal hızı orantılı kıs
        w_max = self.spec.v_max_mps / r
        w_l_raw = (target_vx - target_omega * half_w) / r
        w_r_raw = (target_vx + target_omega * half_w) / r
        peak_w = max(abs(w_l_raw), abs(w_r_raw))
        if peak_w > w_max * 1.15 and peak_w > 1e-6:
            scale = (w_max * 1.15) / peak_w
            target_vx *= scale
            target_omega *= scale

        vx = self._clamp_accel(state.vx_body, target_vx, self.spec.accel_max_mps2, dt)
        omega = self._clamp_accel(state.omega, target_omega, self.spec.alpha_max_radps2, dt)

        ax = (vx - state.vx_body) / dt if dt > 0 else 0.0
        alpha = (omega - state.omega) / dt if dt > 0 else 0.0

        w_l = (vx - omega * half_w) / r
        w_r = (vx + omega * half_w) / r
        new_x, new_y, new_theta = self._integrate_pose(state.x, state.y, state.theta, vx, 0.0, omega, dt)

        return KinematicState(
            x=new_x,
            y=new_y,
            theta=new_theta,
            vx_body=vx,
            vy_body=0.0,
            omega=omega,
            ax_body=ax,
            ay_body=0.0,
            alpha=alpha,
            steer_angle=0.0,
            wheel_speeds_radps=(w_l, w_r),
        )

    def _step_ackermann(
        self,
        state: KinematicState,
        cmd: ControlCommand,
        dt: float,
    ) -> KinematicState:
        """
        Ackermann Bisiklet (Kinematic Bicycle) Modeli:
        theta_dot = (v / L) * tan(delta), |delta| <= delta_max
        Minimum dönüş yarıçapı R_min = L / tan(delta_max). Yerinde dönemez (v=0 iken omega=0).
        """
        r = self.spec.wheel_radius_m
        L = self.spec.wheelbase_m
        delta_max = self.spec.max_steer_angle_rad

        target_vx = max(-self.spec.v_reverse_max_mps, min(self.spec.v_max_mps, cmd.vx_cmd))
        vx = self._clamp_accel(state.vx_body, target_vx, self.spec.accel_max_mps2, dt)

        if cmd.steer_cmd is not None:
            desired_delta = max(-delta_max, min(delta_max, cmd.steer_cmd))
        else:
            # İstenen eğrilikten (omega_cmd / v) direksiyon açısı hesapla
            ref_v = vx if abs(vx) > 0.12 else (target_vx if abs(target_vx) > 0.08 else 0.0)
            if abs(ref_v) > 1e-4:
                desired_delta = math.atan((cmd.omega_cmd * L) / ref_v)
                desired_delta = max(-delta_max, min(delta_max, desired_delta))
            else:
                desired_delta = 0.0

        delta = self._clamp_accel(state.steer_angle, desired_delta, self.max_steer_rate_radps, dt)
        delta = max(-delta_max, min(delta_max, delta))

        # Fiziksel bisiklet kısıtı: hız sıfırsa açısal hız kesinlikle sıfırdır
        omega = (vx / L) * math.tan(delta)
        omega = max(-self.spec.omega_max_radps, min(self.spec.omega_max_radps, omega))

        ax = (vx - state.vx_body) / dt if dt > 0 else 0.0
        alpha = (omega - state.omega) / dt if dt > 0 else 0.0

        w_rear = vx / r
        w_front = math.hypot(vx, omega * L) / r * (1.0 if vx >= 0 else -1.0)
        new_x, new_y, new_theta = self._integrate_pose(state.x, state.y, state.theta, vx, 0.0, omega, dt)

        return KinematicState(
            x=new_x,
            y=new_y,
            theta=new_theta,
            vx_body=vx,
            vy_body=0.0,
            omega=omega,
            ax_body=ax,
            ay_body=0.0,
            alpha=alpha,
            steer_angle=delta,
            wheel_speeds_radps=(w_front, w_rear),
        )

    def _step_mecanum(
        self,
        state: KinematicState,
        cmd: ControlCommand,
        dt: float,
    ) -> KinematicState:
        """
        4 Tekerlekli 45° Makaralı Mecanum Holonomik Kinematik Modeli:
        (vx, vy, omega) -> (w_FL, w_FR, w_RL, w_RR)
        Gövde döndürmeden dar koridorlara ve yükleme ceplerine yanal (strafe) girebilir.
        """
        r = self.spec.wheel_radius_m
        lx = 0.5 * self.spec.wheelbase_m
        ly = 0.5 * self.spec.track_width_m
        geom = lx + ly

        target_vx = max(-self.spec.v_reverse_max_mps, min(self.spec.v_max_mps, cmd.vx_cmd))
        target_vy = max(-self.spec.vy_max_mps, min(self.spec.vy_max_mps, cmd.vy_cmd))
        target_omega = max(-self.spec.omega_max_radps, min(self.spec.omega_max_radps, cmd.omega_cmd))

        # 4 tekerlek açısal hız doyumu (kuple hareket ölçekleme)
        w_max = (self.spec.v_max_mps / r) * 1.18
        w1 = (target_vx - target_vy - geom * target_omega) / r  # Ön-Sol (FL)
        w2 = (target_vx + target_vy + geom * target_omega) / r  # Ön-Sağ (FR)
        w3 = (target_vx + target_vy - geom * target_omega) / r  # Arka-Sol (RL)
        w4 = (target_vx - target_vy + geom * target_omega) / r  # Arka-Sağ (RR)
        peak_w = max(abs(w1), abs(w2), abs(w3), abs(w4))
        if peak_w > w_max and peak_w > 1e-6:
            scale = w_max / peak_w
            target_vx *= scale
            target_vy *= scale
            target_omega *= scale

        vx = self._clamp_accel(state.vx_body, target_vx, self.spec.accel_max_mps2, dt)
        vy = self._clamp_accel(state.vy_body, target_vy, self.spec.accel_max_mps2, dt)
        omega = self._clamp_accel(state.omega, target_omega, self.spec.alpha_max_radps2, dt)

        ax = (vx - state.vx_body) / dt if dt > 0 else 0.0
        ay = (vy - state.vy_body) / dt if dt > 0 else 0.0
        alpha = (omega - state.omega) / dt if dt > 0 else 0.0

        w_fl = (vx - vy - geom * omega) / r
        w_fr = (vx + vy + geom * omega) / r
        w_rl = (vx + vy - geom * omega) / r
        w_rr = (vx - vy + geom * omega) / r

        new_x, new_y, new_theta = self._integrate_pose(state.x, state.y, state.theta, vx, vy, omega, dt)

        return KinematicState(
            x=new_x,
            y=new_y,
            theta=new_theta,
            vx_body=vx,
            vy_body=vy,
            omega=omega,
            ax_body=ax,
            ay_body=ay,
            alpha=alpha,
            steer_angle=0.0,
            wheel_speeds_radps=(w_fl, w_fr, w_rl, w_rr),
        )

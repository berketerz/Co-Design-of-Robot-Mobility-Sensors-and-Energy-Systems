"""
Etkileşimli Gerçek Zamanlı Eş-Tasarım (Co-Design) Simülasyonu Giriş Noktası.

Klavye Kontrolleri:
    1, 2, 3 : Hareketlilik Değiştir (DIFF_DRIVE, ACKERMANN, MECANUM)
    S       : Sensör Paketi Değiştir (MINIMAL, BALANCED, FULL_360)
    P       : Faydalı Yük Değiştir (0 kg, 20 kg, 50 kg)
    L       : Tesis Yerleşimi Değiştir (Geniş Depo, Dar Koridorlar, Sıkışık Yükleme, Dinamik Tesis)
    F       : 2B Raycast FoV Katmanını Aç / Kapat
    R       : Bölümü Sıfırla
    SPACE   : Duraklat / Devam Et
    ESC / Q : Çıkış
"""

import argparse
import os
import sys
from typing import List

from src.config import (
    FacilityLayoutType,
    MobilityType,
    PAYLOAD_OPTIONS_KG,
    RENDER_FPS,
    SIM_DT,
    SensorSuiteType,
)
from src.environment import IndustrialEnvironment
from src.robot import EpisodeStatus, IntegratedRobot


def run_simulation(headless_steps: int = 0) -> int:
    """
    Etkileşimli Pygame simülasyon döngüsünü başlatır.
    `headless_steps > 0` verilirse doğrulama (smoke test) amacıyla belirtilen adım kadar
    gizli pencerede çalışıp temiz şekilde sonlanır.
    """
    is_headless = headless_steps > 0
    if is_headless:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

    import pygame
    from src.visualizer import SimulationVisualizer

    layouts: List[FacilityLayoutType] = [
        FacilityLayoutType.OPEN_WAREHOUSE,
        FacilityLayoutType.NARROW_AISLES,
        FacilityLayoutType.TIGHT_DOCKING,
        FacilityLayoutType.CLUTTERED_DYNAMIC,
    ]
    sensor_suites: List[SensorSuiteType] = [
        SensorSuiteType.MINIMAL,
        SensorSuiteType.BALANCED,
        SensorSuiteType.FULL_360,
    ]

    layout_idx = 1  # Varsayılan açılış: Dar Koridorlar (farkları hemen gözlemlemek için ideal)
    mobility = MobilityType.DIFF_DRIVE
    sensor_idx = 1  # BALANCED
    payload_idx = 1  # 20 kg

    env = IndustrialEnvironment(layout_type=layouts[layout_idx], seed=42)
    robot = IntegratedRobot(
        mobility_type=mobility,
        sensor_suite_type=sensor_suites[sensor_idx],
        payload_kg=PAYLOAD_OPTIONS_KG[payload_idx],
        env=env,
    )
    visualizer = SimulationVisualizer(headless=is_headless)
    clock = pygame.time.Clock()

    paused = False
    running = True
    step_counter = 0
    accumulator = 0.0

    def rebuild_robot() -> IntegratedRobot:
        env.build_layout(layouts[layout_idx], seed=42)
        return IntegratedRobot(
            mobility_type=mobility,
            sensor_suite_type=sensor_suites[sensor_idx],
            payload_kg=PAYLOAD_OPTIONS_KG[payload_idx],
            env=env,
        )

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_ESCAPE, pygame.K_q):
                    running = False
                elif event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_r:
                    robot = rebuild_robot()
                    paused = False
                elif event.key == pygame.K_f:
                    visualizer.show_fov_overlay = not visualizer.show_fov_overlay
                elif event.key == pygame.K_1:
                    mobility = MobilityType.DIFF_DRIVE
                    robot = rebuild_robot()
                elif event.key == pygame.K_2:
                    mobility = MobilityType.ACKERMANN
                    robot = rebuild_robot()
                elif event.key == pygame.K_3:
                    mobility = MobilityType.MECANUM
                    robot = rebuild_robot()
                elif event.key == pygame.K_s:
                    sensor_idx = (sensor_idx + 1) % len(sensor_suites)
                    robot = rebuild_robot()
                elif event.key == pygame.K_p:
                    payload_idx = (payload_idx + 1) % len(PAYLOAD_OPTIONS_KG)
                    robot = rebuild_robot()
                elif event.key == pygame.K_l:
                    layout_idx = (layout_idx + 1) % len(layouts)
                    robot = rebuild_robot()

        if is_headless:
            if not paused and robot.status == EpisodeStatus.RUNNING:
                env.step_dynamic_obstacles(SIM_DT)
                robot.step(SIM_DT)
            visualizer.render(env, robot, paused=paused)
            step_counter += 1
            if step_counter >= headless_steps:
                running = False
        else:
            frame_dt = min(0.10, clock.tick(RENDER_FPS) / 1000.0)
            if not paused and robot.status == EpisodeStatus.RUNNING:
                accumulator += frame_dt
                while accumulator >= SIM_DT:
                    env.step_dynamic_obstacles(SIM_DT)
                    robot.step(SIM_DT)
                    accumulator -= SIM_DT

            visualizer.render(env, robot, paused=paused)

    pygame.quit()
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı (Konu 25)"
    )
    parser.add_argument(
        "--headless-test",
        type=int,
        default=0,
        metavar="ADIM_SAYISI",
        help="Belirtilen adım sayısı kadar başlıksız (headless) duman testi çalıştırır ve çıkar.",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    sys.exit(run_simulation(headless_steps=args.headless_test))

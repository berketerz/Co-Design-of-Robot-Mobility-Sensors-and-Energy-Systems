import unittest

from src.energy import DEFAULT_BATTERY_WH, DEFAULT_LOADS, EnergyBudget, JOULES_PER_WH
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import corner
from src.sensors import RIGS
from src.simulator import Simulation


class EnergyTests(unittest.TestCase):
    def run_delivery(self, drive, load, battery, rig="front-sides"):
        sim = Simulation(
            corner(1.0), drive, sensors=RIGS[rig], energy=EnergyBudget(load, battery),
        )
        while not sim.done:
            sim.step()
        return sim

    def test_batch_status_and_energy_balance(self):
        for load, expected in zip(DEFAULT_LOADS, (
            ("delivered", "delivered", "delivered"),
            ("delivered", "delivered", "delivered"),
            ("battery_depleted", "delivered", "battery_depleted"),
        )):
            for drive, status in zip((DifferentialDrive(), AckermannDrive(), MecanumDrive()), expected):
                with self.subTest(load=load, drive=type(drive).__name__):
                    sim = self.run_delivery(drive, load, DEFAULT_BATTERY_WH)
                    energy = sim.energy
                    self.assertEqual(sim.status, status)
                    self.assertAlmostEqual(energy.sensor_j, 4.5 * sim.time)
                    # Processor: 1 W base and 0.5 W for each of the three sensors.
                    self.assertAlmostEqual(energy.compute_j, 2.5 * sim.time)
                    self.assertAlmostEqual(
                        energy.motion_j + energy.sensor_j + energy.compute_j + energy.remaining_j,
                        energy.battery_wh * JOULES_PER_WH,
                    )

    def test_load_affects_motion_only_after_pickup(self):
        light = Simulation(corner(1.0), energy=EnergyBudget(0, 1))
        heavy = Simulation(corner(1.0), energy=EnergyBudget(25, 1))
        while light.status == "to_pickup":
            light.step()
            heavy.step()
            self.assertEqual(light.pose, heavy.pose)
            self.assertEqual(light.energy.motion_j, heavy.energy.motion_j)
        self.assertEqual(heavy.event, "pickup")
        self.assertEqual(heavy.carried_load_kg, 25)
        while not light.done:
            light.step()
        while not heavy.done:
            heavy.step()
        self.assertEqual(heavy.status, "delivered")
        self.assertAlmostEqual(light.distance, heavy.distance)
        self.assertGreater(heavy.time, light.time)
        self.assertGreater(heavy.energy.motion_j, light.energy.motion_j)

    def test_sensor_load_is_separate_from_motion(self):
        front = self.run_delivery(AckermannDrive(), 10, 1, "front")
        sides = self.run_delivery(AckermannDrive(), 10, 1, "front-sides")
        self.assertEqual(front.time, sides.time)
        self.assertAlmostEqual(front.energy.sensor_j, 1.5 * front.time)
        self.assertAlmostEqual(sides.energy.sensor_j, 3 * front.energy.sensor_j)
        self.assertAlmostEqual(front.energy.compute_j, 1.5 * front.time)
        self.assertAlmostEqual(sides.energy.compute_j, 2.5 * front.time)
        # Two more sensors add 0.6 kg that the motors also have to move.
        self.assertAlmostEqual(sides.energy.rig_mass_kg - front.energy.rig_mass_kg, 0.6)
        self.assertGreater(sides.energy.motion_j, front.energy.motion_j)

    def test_single_traction_motor_needs_the_most_torque(self):
        torque = {type(drive).__name__: self.run_delivery(drive, 25, 1, "front").energy.peak_torque_nm
                  for drive in (DifferentialDrive(), AckermannDrive(), MecanumDrive())}
        self.assertGreater(torque["AckermannDrive"], torque["DifferentialDrive"])
        self.assertGreater(torque["DifferentialDrive"], torque["MecanumDrive"])
        # 0.5 m/s² start with 25 kg on board: F = m(Crr g + a), shared by the drive's motors.
        mass = 18 + 0.7 + 25
        expected = mass * (0.035 * 9.81 + 0.5) * 0.09 / 0.78
        # Each step adds ½m(v2²−v1²) over a finite step, so allow a small discretisation error.
        self.assertAlmostEqual(torque["AckermannDrive"], expected, delta=0.05)

    def test_unfunded_step_preserves_charge_and_pose(self):
        sim = self.run_delivery(MecanumDrive(), 10, 0.00001)
        self.assertEqual(sim.status, "battery_depleted")
        self.assertEqual(sim.time, 0)
        self.assertEqual(sim.pose, sim.scenario.start)
        self.assertEqual(sim.energy.motion_j, 0)
        self.assertEqual(sim.energy.sensor_j, 0)
        self.assertAlmostEqual(sim.energy.remaining_j, 0.036)

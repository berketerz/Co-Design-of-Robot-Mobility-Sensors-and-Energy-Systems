from collections import defaultdict
from itertools import product

from src.energy import DEFAULT_BATTERY_WH, PROFILES, EnergyBudget, JOULES_PER_WH
from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive
from src.scenario import corner
from src.sensors import RIGS, rig_cost_usd
from src.simulator import Simulation


DRIVES = {
    "differential": DifferentialDrive,
    "ackermann": AckermannDrive,
    "mecanum": MecanumDrive,
}
DEFAULT_BUDGETS = (0.100, DEFAULT_BATTERY_WH, 0.150)
TASK_FIELDS = ("corridor_width_m", "payload_kg", "battery_initial_wh")
# Time, energy, platform price and the angle the sensors leave blind, all to be kept low.
CODESIGN_OBJECTIVES = ("time_s", "total_wh", "platform_cost_usd", "blind_deg")
# Task density: as many round trips as one larger charge allows.
TRIP_BATTERY_WH = 1.0
TRIP_LIMIT = 20
TRIP_WIDTHS = (0.75, 1.00)
TRIP_LAYOUTS = ("front", "front-rear")


def blind_angle_deg(sensors):
    """Heading directions no sensor covers; every sensor sees a separate 90 degree sector."""
    return 360 - 90 * len({sensor.bearing for sensor in sensors})


def platform_cost_usd(drive, sensors):
    return PROFILES[drive].cost_usd + rig_cost_usd(sensors)


def run_row(scenario, name, drive, rig, load, battery_wh, trips=1):
    budget = EnergyBudget(load, battery_wh)
    sim = Simulation(scenario, drive(), sensors=RIGS[rig], energy=budget, capture_scans=False, trips=trips)
    while not sim.done:
        sim.step()
    row = {
        "scenario": scenario.name,
        "corridor_width_m": scenario.corridor_width,
        "drive": name,
        "sensor_layout": rig,
        "payload_kg": load,
        "battery_initial_wh": battery_wh,
        "delivered": int(sim.status == "delivered"),
        "status": sim.status,
        "time_s": round(sim.time, 3),
        "distance_m": round(sim.distance, 6),
        **budget.measurements(),
        "mass_kg": round(budget.mass_kg(load), 3),
        "peak_torque_nm": round(budget.peak_torque_nm, 3),
        "platform_cost_usd": round(platform_cost_usd(drive, RIGS[rig]), 2),
        "blind_deg": blind_angle_deg(RIGS[rig]),
        "reversals": sim.reversals,
    }
    if trips > 1:
        row = {**row, "trips_planned": trips, "deliveries": sim.deliveries}
    total = round((budget.motion_j + budget.sensor_j + budget.compute_j) / JOULES_PER_WH, 9)
    return row, total


def energy_runs(scenario, loads, battery_wh, rig):
    for load, (name, drive) in product(loads, DRIVES.items()):
        yield run_row(scenario, name, drive, rig, load, battery_wh)


def trip_runs(widths=TRIP_WIDTHS, layouts=TRIP_LAYOUTS, load=10.0, battery_wh=TRIP_BATTERY_WH,
              trips=TRIP_LIMIT):
    """Deliveries one charge buys when the robot shuttles between the two stations."""
    rows = []
    for width, rig, (name, drive) in product(widths, layouts, DRIVES.items()):
        row, total = run_row(corner(width), name, drive, rig, load, battery_wh, trips)
        rows.append({**row, "total_wh": total})
    return rows


def batch_runs(widths, loads, layouts, budgets):
    scenarios = [corner(width) for width in widths]
    for load, budget in product(loads, budgets):
        EnergyBudget(load, budget)
    rows = []
    for scenario, rig, budget in product(scenarios, layouts, budgets):
        for row, total in energy_runs(scenario, loads, budget, rig):
            rows.append({**row, "total_wh": total, "pareto": 0, "pareto_codesign": 0})

    for group in task_groups(row for row in rows if row["delivered"]).values():
        for row in pareto_front(group):
            row["pareto"] = 1
        for row in pareto_front(group, CODESIGN_OBJECTIVES):
            row["pareto_codesign"] = 1
    return rows


def task_groups(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[field] for field in TASK_FIELDS)].append(row)
    return groups


def pareto_front(rows, objectives=("time_s", "total_wh")):
    """Keep deliveries that no other delivery beats in one objective without losing in another."""
    deliveries = [row for row in rows if row["delivered"]]

    def dominates(a, b):
        return (all(a[key] <= b[key] for key in objectives)
                and any(a[key] < b[key] for key in objectives))

    return [row for row in deliveries if not any(dominates(other, row) for other in deliveries)]


def success_summary(rows):
    summaries = []
    for factor in (
        "all", "corridor_width_m", "payload_kg", "sensor_layout", "battery_initial_wh",
    ):
        groups = defaultdict(list)
        for row in rows:
            groups[(row.get(factor, "all"), row["drive"])].append(row)
        for (level, drive), group in groups.items():
            successes = sum(row["delivered"] for row in group)
            summaries.append({
                "factor": factor,
                "level": level,
                "drive": drive,
                "runs": len(group),
                "delivered": successes,
                "success_pct": round(100 * successes / len(group), 2),
                "blocked": sum(row["status"] == "blocked" for row in group),
                "collision": sum(row["status"] == "collision" for row in group),
                "battery_depleted": sum(row["status"] == "battery_depleted" for row in group),
                "timeout": sum(row["status"] == "timeout" for row in group),
                "pareto": sum(row["pareto"] for row in group),
                "pareto_codesign": sum(row["pareto_codesign"] for row in group),
            })
    return summaries

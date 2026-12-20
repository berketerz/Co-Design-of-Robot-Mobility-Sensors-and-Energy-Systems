import argparse
import csv
from pathlib import Path

from src.energy import DEFAULT_BATTERY_WH, DEFAULT_LOADS, EnergyBudget
from src.scenario import DEFAULT_WIDTHS, DEMO, LAYOUTS
from src.sensors import RIG_LABELS, RIGS, SENSOR_LABELS
from src.simulator import Simulation

from .experiments import (
    DEFAULT_BUDGETS, DRIVES, TRIP_BATTERY_WH, TRIP_LIMIT, batch_runs, energy_runs, success_summary, trip_runs,
)


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(f"Ölçümler: {path}")


def compare(widths, output, layout="corner"):
    rows = []
    for width in widths:
        scenario = LAYOUTS[layout](width)
        for name, drive in DRIVES.items():
            sim = Simulation(scenario, drive())
            while not sim.done:
                sim.step()
            rows.append({
                "scenario": scenario.name,
                "corridor_width_m": width,
                "drive": name,
                "delivered": int(sim.status == "delivered"),
                "status": sim.status,
                "time_s": round(sim.time, 3),
                "distance_m": round(sim.distance, 6),
            })

    print(f"{'Koridor (m)':>11}  {'Sürüş':<12}  {'Teslim':<6}  {'Durum':<10}  {'Süre (s)':>8}  {'Yol (m)':>8}")
    for row in rows:
        delivered = "Evet" if row["delivered"] else "Hayır"
        print(f"{row['corridor_width_m']:>11.3f}  {row['drive']:<12}  {delivered:<6}  "
              f"{row['status']:<10}  {row['time_s']:>8.2f}  {row['distance_m']:>8.2f}")
    if output:
        write_csv(output, rows)


def compare_sensors(scenario, drive_name, output):
    rows = []
    appearance = scenario.timed_obstacle.appears_at
    print(f"Dar köşe {scenario.corridor_width:g} m | {drive_name} | Engel {appearance:.2f} s")
    for name, sensors in RIGS.items():
        sim = Simulation(scenario, DRIVES[drive_name](), sensors=sensors)
        while not sim.done:
            sim.step()
        detected = sim.first_detection
        delay = None if detected is None else round(detected - appearance, 3)
        rows.append({
            "scenario": scenario.name,
            "corridor_width_m": scenario.corridor_width,
            "drive": drive_name,
            "sensor_layout": name,
            "obstacle_appears_s": appearance,
            "first_detection_s": None if detected is None else round(detected, 3),
            "detection_delay_s": delay,
            "detected_by": "+".join(sim.detecting_sensors),
            "status": sim.status,
            "end_time_s": round(sim.time, 3),
        })
        if detected is None:
            print(f"{RIG_LABELS[name]}: algılanmadı | {sim.status}")
        else:
            sensors_text = ", ".join(SENSOR_LABELS[key] for key in sim.detecting_sensors)
            print(f"{RIG_LABELS[name]}: {detected:.2f} s | gecikme {delay:.2f} s | {sensors_text}")
    if output:
        write_csv(output, rows)


def compare_energy(scenario, loads, battery_wh, rig, output):
    rows = [row for row, _ in energy_runs(scenario, loads, battery_wh, rig)]

    print(f"Dar köşe {scenario.corridor_width:g} m | Sensör: {RIG_LABELS[rig]} | Batarya: {battery_wh:g} Wh")
    print(f"{'Yük (kg)':>9}  {'Sürüş':<12}  {'Teslim':<6}  {'Hareket (Wh)':>12}  "
          f"{'Sensör (Wh)':>11}  {'İşlemci (Wh)':>12}  {'Kalan (Wh)':>10}  {'Tork (N·m)':>10}  Durum")
    for row in rows:
        delivered = "Evet" if row["delivered"] else "Hayır"
        print(f"{row['payload_kg']:>9g}  {row['drive']:<12}  {delivered:<6}  {row['motion_wh']:>12.5f}  "
              f"{row['sensor_wh']:>11.5f}  {row['compute_wh']:>12.5f}  {row['battery_remaining_wh']:>10.5f}  "
              f"{row['peak_torque_nm']:>10.2f}  {row['status']}")
    if output:
        write_csv(output, rows)


def compare_trips(output):
    rows = trip_runs()
    print(f"Görev yoğunluğu | 10 kg | Batarya {TRIP_BATTERY_WH:g} Wh | En çok {TRIP_LIMIT} tur")
    print(f"{'Koridor (m)':>11}  {'Sensör':<10}  {'Sürüş':<12}  {'Teslimat':>8}  {'Süre (s)':>8}  "
          f"{'Yön değişimi':>12}  Durum")
    for row in rows:
        print(f"{row['corridor_width_m']:>11g}  {RIG_LABELS[row['sensor_layout']]:<10}  {row['drive']:<12}  "
              f"{row['deliveries']:>8}  {row['time_s']:>8.2f}  {row['reversals']:>12}  {row['status']}")
    if output:
        write_csv(output, rows)


def run_batch(args):
    widths = tuple(dict.fromkeys(args.widths or DEFAULT_WIDTHS))
    loads = tuple(dict.fromkeys(args.loads or DEFAULT_LOADS))
    layouts = tuple(dict.fromkeys(args.sensor_layouts or RIGS))
    budgets = tuple(dict.fromkeys(args.battery_budgets or DEFAULT_BUDGETS))
    output = args.output or Path("results/batch_comparison.csv")
    summary_path = output.with_name(f"{output.stem}_summary.csv")
    if args.pareto:
        paths = {path.resolve() for path in (output, summary_path, args.pareto)}
        if len(paths) != 3:
            raise ValueError("CSV, özet ve grafik farklı dosyalara yazılmalı.")
        if args.pareto.suffix.lower() != ".pdf":
            raise ValueError("--pareto için .pdf uzantılı dosya yolu kullanın.")
        try:
            from .pareto_plot import write_pareto_pdf
        except ModuleNotFoundError as error:
            if error.name != "reportlab":
                raise
            raise ValueError("PDF grafiği için python -m pip install -r requirements-plot.txt çalıştırın.") from error

    rows = batch_runs(widths, loads, layouts, budgets)
    summary = success_summary(rows)
    write_csv(output, rows)
    write_csv(summary_path, summary)
    print(f"Toplam {len(rows)} koşu; {sum(row['delivered'] for row in rows)} teslimat.")
    for row in summary:
        if row["factor"] == "all":
            print(f"{row['drive']}: {row['delivered']}/{row['runs']} (%{row['success_pct']:.2f})")
    if args.pareto:
        write_pareto_pdf(args.pareto, rows)
        print(f"Pareto grafiği: {args.pareto}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Grup 4 | 2B yük taşıma demosu")
    parser.add_argument("--headless", action="store_true", help="Pencere açmadan çalıştır")
    parser.add_argument("--scenario", choices=("demo", *LAYOUTS),
                        help="Haritayı seç: demo, corner (tek köşe) veya s_corridor (S-koridor)")
    parser.add_argument("--drive", choices=DRIVES, help="Tek koşu için sürüş modelini seç")
    parser.add_argument("--width", type=float, help="Tek dar köşe koşusunun koridor genişliği (m)")
    comparison = parser.add_mutually_exclusive_group()
    comparison.add_argument("--compare", action="store_true", help="Dar köşede üç sürüş modelini karşılaştır")
    comparison.add_argument("--compare-sensors", action="store_true", help="Dar köşede iki sensör düzenini karşılaştır")
    comparison.add_argument("--compare-energy", action="store_true", help="Üç sürüş modelini farklı yüklerle karşılaştır")
    comparison.add_argument("--compare-trips", action="store_true",
                            help="Tek şarjla kaç teslimat yapılabildiğini üç sürüşte karşılaştır")
    comparison.add_argument("--batch", action="store_true", help="Sürüş, genişlik, yük, sensör ve batarya matrisini çalıştır")
    comparison.add_argument("--showcase", action="store_true", help="Hazır senaryoları sunum penceresinde aç")
    parser.add_argument("--sensors", choices=RIGS, help="Sensör düzeni")
    parser.add_argument("--widths", type=float, nargs="+", help="Karşılaştırılacak koridor genişlikleri (m)")
    parser.add_argument("--loads", type=float, nargs="+", help="Enerji deneyindeki yükler (kg)")
    parser.add_argument("--load-kg", type=float, help="Tek enerji koşusundaki yük (kg)")
    parser.add_argument("--battery-wh", type=float, help="Enerji deneyindeki kullanılabilir batarya bütçesi (Wh)")
    parser.add_argument("--battery-budgets", type=float, nargs="+", help="Toplu deneydeki batarya bütçeleri (Wh)")
    parser.add_argument("--sensor-layouts", choices=RIGS, nargs="+", help="Toplu deneydeki sensör düzenleri")
    parser.add_argument("--pareto", type=Path, help="Toplu deneyin Pareto grafiğini PDF olarak yaz")
    parser.add_argument("--output", type=Path, help="Adım ölçümlerini veya karşılaştırma özetini CSV'ye yaz")
    args = parser.parse_args()

    if args.showcase:
        if args.headless or any(value is not None for value in (
            args.scenario, args.drive, args.sensors, args.width, args.widths, args.load_kg, args.loads,
            args.battery_wh, args.battery_budgets, args.sensor_layouts, args.pareto, args.output,
        )):
            parser.error("--showcase hazır senaryoları kendi ayarlarıyla açar.")
        from .showcase import PRESETS
        from .view import show

        def report_showcase(sim, _):
            print(f"Durum: {sim.status} | Süre: {sim.time:.2f} s | Yol: {sim.distance:.2f} m")

        show(report_showcase, presets=PRESETS)
        return 0

    if args.compare_trips:
        if any(value is not None for value in (
            args.scenario, args.drive, args.sensors, args.width, args.widths, args.load_kg, args.loads,
            args.battery_wh, args.battery_budgets, args.sensor_layouts, args.pareto,
        )):
            parser.error("--compare-trips kendi ayarlarıyla çalışır; yalnız --output kullanılabilir.")
        compare_trips(args.output)
        return 0

    if args.batch:
        if args.scenario == "demo" or any(value is not None for value in (
            args.drive, args.sensors, args.width, args.load_kg, args.battery_wh,
        )):
            parser.error("--batch ile --widths, --loads, --sensor-layouts ve --battery-budgets kullanın.")
        try:
            run_batch(args)
        except ValueError as error:
            parser.error(str(error))
        return 0
    if args.battery_budgets is not None or args.sensor_layouts is not None or args.pareto is not None:
        parser.error("--battery-budgets, --sensor-layouts ve --pareto, --batch ile kullanılır.")

    energy_run = args.compare_energy or args.load_kg is not None or args.battery_wh is not None
    if args.loads is not None and not args.compare_energy:
        parser.error("--loads, --compare-energy ile kullanılır. Tek koşu için --load-kg kullanın.")
    if energy_run and (args.compare or args.compare_sensors):
        parser.error("Yük ve batarya seçeneklerini --compare-energy veya tek enerji koşusunda kullanın.")
    if args.compare_energy and (args.drive or args.load_kg is not None):
        parser.error("--compare-energy her sürüşü çalıştırır. Yükler için --loads kullanın.")

    if args.compare:
        if args.scenario == "demo" or args.drive is not None or args.width is not None or args.sensors:
            parser.error("--compare dar köşede üç sürüşü çalıştırır. Genişlikler için --widths kullanın.")
        try:
            compare(args.widths or DEFAULT_WIDTHS, args.output, args.scenario or "corner")
        except ValueError as error:
            parser.error(str(error))
        return 0

    if args.widths is not None:
        parser.error("--widths, --compare ile kullanılır. Tek koşu için --width kullanın.")
    if args.compare_sensors and args.sensors:
        parser.error("--compare-sensors her iki düzeni çalıştırır. Tek koşu için --sensors kullanın.")

    drive_name = args.drive or "differential"
    scenario_name = args.scenario
    sensor_experiment = not energy_run and bool(args.sensors or args.compare_sensors)
    if scenario_name is None:
        if args.width is not None or drive_name != "differential" or sensor_experiment or energy_run:
            scenario_name = "corner"
        else:
            scenario_name = "demo"
    if scenario_name == "demo" and (args.width is not None or drive_name == "ackermann" or sensor_experiment or energy_run):
        parser.error("Genişlik seçimi, Ackermann, sensör ve enerji deneyleri corner veya s_corridor haritasını kullanır.")
    try:
        scenario = DEMO if scenario_name == "demo" else LAYOUTS[scenario_name](
            args.width if args.width is not None else 1.0, with_obstacle=sensor_experiment,
        )
    except ValueError as error:
        parser.error(str(error))

    if args.compare_sensors:
        compare_sensors(scenario, drive_name, args.output)
        return 0

    load = args.load_kg if args.load_kg is not None else 0.0
    loads = args.loads or DEFAULT_LOADS
    battery = args.battery_wh if args.battery_wh is not None else DEFAULT_BATTERY_WH
    rig = args.sensors or ("front-sides" if energy_run else None)
    if energy_run:
        try:
            for payload in loads if args.compare_energy else (load,):
                EnergyBudget(payload, battery)
        except ValueError as error:
            parser.error(str(error))
    if args.compare_energy:
        compare_energy(scenario, loads, battery, rig, args.output)
        return 0

    def make_sim():
        return Simulation(
            scenario, DRIVES[drive_name](), sensors=RIGS.get(rig, ()),
            energy=EnergyBudget(load, battery) if energy_run else None,
        )

    def report(sim, samples):
        print(f"Durum: {sim.status} | Süre: {sim.time:.2f} s | Yol: {sim.distance:.2f} m")
        if sim.energy is not None:
            measured = sim.energy.measurements()
            print(f"Hareket: {measured['motion_wh']:.5f} Wh | Sensör: {measured['sensor_wh']:.5f} Wh "
                  f"| İşlemci: {measured['compute_wh']:.5f} Wh | Kalan: {measured['battery_remaining_wh']:.5f} Wh "
                  f"| Tepe tork: {sim.energy.peak_torque_nm:.2f} N·m")
        elif sim.sensors:
            if sim.first_detection is None:
                print("Engel algılanmadı.")
            else:
                names = ", ".join(SENSOR_LABELS[key] for key in sim.detecting_sensors)
                print(f"İlk algılama: {sim.first_detection:.2f} s | {names}")
        if args.output:
            write_csv(args.output, samples)

    if args.headless:
        sim = make_sim()
        samples = [sim.sample()]
        while not sim.done:
            sim.step()
            samples.append(sim.sample())
        report(sim, samples)
        return int(sim.status not in {"delivered", "obstacle_detected"})

    from .view import show

    show(report, make_sim)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

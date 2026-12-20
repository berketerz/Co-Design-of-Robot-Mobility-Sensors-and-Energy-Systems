"""
Çalışan Etkileşimli Simülasyon Başlatıcısı (simulation/run_simulation.py).
Proje kök dizinindeki `main.py` simülasyon motorunu doğrudan başlatır.
"""

from pathlib import Path
import sys

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from main import parse_args, run_simulation  # noqa: E402


if __name__ == "__main__":
    args = parse_args()
    sys.exit(run_simulation(headless_steps=args.headless_test))

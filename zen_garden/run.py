"""Start the zen garden GUI.

    python run.py                    # normal start; pick a port and Connect
    python run.py --sim              # connect to the simulated arm right away
    python run.py --port COM5        # connect to the real arm right away
    python run.py --port socket://192.168.4.1:3333   # serial-over-WiFi bridge
    python run.py --config other.json
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from PySide6.QtWidgets import QApplication

from config import DEFAULT_CONFIG_PATH, Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow


def main() -> int:
    ap = argparse.ArgumentParser(description="Zen garden arm controller")
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--sim", action="store_true", help="connect to the simulated arm on start")
    group.add_argument("--port", help="connect to this serial port (e.g. COM5) or pyserial URL on start")
    ap.add_argument("--baud", type=int, help="baud rate (default: serial_baud in the config)")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG_PATH), help="settings file (JSON)")
    args = ap.parse_args()

    settings = Settings.load(args.config)
    problems = settings.validate()
    if problems:
        print("config problems:\n  " + "\n  ".join(problems), file=sys.stderr)
        return 1
    app = QApplication(sys.argv)
    win = MainWindow(settings, args.config)
    win.show()
    if args.sim:
        win.conn.select_sim()
        win.connect_arm(SIM, settings.serial_baud)
    elif args.port:
        win.connect_arm(args.port, args.baud or settings.serial_baud)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())

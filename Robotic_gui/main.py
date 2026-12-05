"""Entry point for the ESP32 robotic arm control GUI."""

import argparse
import sys

from gui import run

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ESP32 robotic arm control GUI")
    parser.add_argument(
        "--no-sim",
        action="store_true",
        help="Disable PyBullet 3D preview on startup",
    )
    args = parser.parse_args()
    sys.exit(run(enable_sim=not args.no_sim))

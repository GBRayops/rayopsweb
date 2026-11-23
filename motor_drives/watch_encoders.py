#!/usr/bin/env python3
"""Print the current Work Zone Count (both axes) on demand, one read per
keypress -- e.g. to note the turret's position at the exact moment you point
it somewhere by hand, rather than on a fixed timer (see the interval mode
below if you still want that instead).

Unlike read_encoders.py (one-shot, also reports configured limits/dimension),
this is for repeatedly sampling the LIVE position without restarting the
script each time.

Uses turret_send.read_current_counts(), so it benefits from the same
reconnect-on-stale-connection handling as the rest of the app.

Usage:
    python motor_drives/watch_encoders.py            # press Enter to read, Ctrl+C/Ctrl+D to stop
    python motor_drives/watch_encoders.py --interval 3  # old behaviour: read every 3 seconds instead
"""
import os
import sys
import time

sys.path.append(os.path.dirname(__file__))
from turret_send import read_current_counts, counts_to_azimuth_elevation  # noqa: E402


def _read_and_print():
    try:
        pan_count, tilt_count = read_current_counts()
        azimuth_deg, elevation_deg = counts_to_azimuth_elevation(pan_count, tilt_count)
        print(f"PAN={pan_count:>10d}  TILT={tilt_count:>10d}   "
              f"azimuth={azimuth_deg:+7.2f}°  elevation={elevation_deg:+7.2f}°")
    except Exception as e:
        print(f"échec de lecture : {e}")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--interval":
        interval = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
        print(f"Lecture toutes les {interval:.1f}s -- Ctrl+C pour arrêter.")
        while True:
            _read_and_print()
            time.sleep(interval)
    else:
        print("Appuyez sur Entrée pour lire la position actuelle (Ctrl+D pour arrêter).")
        while True:
            try:
                input()
            except EOFError:
                break
            _read_and_print()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

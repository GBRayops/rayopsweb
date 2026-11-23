#!/usr/bin/env python3
"""Mesures de MOUVEMENT de la tourelle : précision d'arrivée et rectitude.

    python motor_drives/motion_test.py --show
    python motor_drives/motion_test.py --set pan dead_zone 400
    python motor_drives/motion_test.py --restore            # valeurs d'origine (sauvegarde du 2026-10-05)
    python motor_drives/motion_test.py --step-test pan      # précision d'arrivée, des DEUX côtés
    python motor_drives/motion_test.py --line-test --from -10 0 --to 10 5 [--mode direct|line]

Prérequis : server.py lancé avec TURRET_MOTOR_ENABLE=1 (la tourelle BOUGE),
laser allumé pour --line-test. Résultats : logs/motion_tests.log, graphes dans logs/.

--step-test AXE : autour de la position actuelle, arrive sur la même cible
  depuis -3 deg puis depuis +3 deg (sur cet axe), lit les encodeurs aussi vite
  que le serveur répond pendant 12 s. Mesure : écart final (counts et deg),
  temps pour entrer à +/-200 counts, oscillation (écart-type et crête-à-crête
  sur les 5 dernières secondes, dérive retirée) et dérive.

--line-test : va au point A, puis commande B ; enregistre en même temps les
  ENCODEURS (trajectoire moteur) et la CAMÉRA (point laser image par image,
  flux RTSP continu). Rectitude = écart perpendiculaire à la droite A->B,
  en mm sur la cible.
"""

import argparse
import asyncio
import datetime as dt
import json
import math
import os
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
from motor_drives import pixel_to_turret_angles as pta  # noqa: E402
from motor_drives.auto_calibration import Server, predict_pixel  # noqa: E402
from motor_drives.find_laser_dot import FFMPEG_BIN, LOG_DIR, MIN_CONTRAST_SIGMA, RTSP_URL, find_dot  # noqa: E402

LOG_PATH = os.path.join(LOG_DIR, "motion_tests.log")
CPD = {"pan": 47024.0, "tilt": 23000.0}       # ordre de grandeur, pour afficher des degrés
# Valeurs D'ORIGINE (motor_drives/drive_backups/20261005_153442_*.json), float32
# exacts : un arrondi décimal change les derniers bits et --verify le signale.
ORIGINAL = {
    "pan": {"dead_zone": 1150, "kp": 1.1066060066223145, "integral_t": 0.43250399827957153,
            "td": 0.014015000313520432, "integral_on": 0},
    "tilt": {"dead_zone": 650, "kp": 1.7000000476837158, "integral_t": 1.0,
             "td": 0.5555559992790222, "integral_on": 0},
}
PARAMS = ("dead_zone", "kp", "integral_t", "td", "integral_on")


def log(line):
    stamp = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with open(LOG_PATH, "a") as f:
        f.write(f"{stamp} {line}\n")
    print(line)


async def tuning(srv, cmd, axis, name, value=None):
    payload = {"cmd": cmd, "axis": axis, "name": name}
    if value is not None:
        payload["value"] = value
    r = await srv.request("drive_tuning", payload)
    if not r.get("ok"):
        raise RuntimeError(f"{axis}/{name} : {r.get('error')}")
    return r["value"]


async def read_full(srv):
    r = await srv.request("encoder_reading", {"cmd": "read_encoders", "quiet": True})
    if not r.get("ok"):
        raise RuntimeError(r.get("error"))
    return r


async def goto(srv, az, el):
    r = await srv.request("turret_angles", {"cmd": "turret_angles", "azimuthDeg": az, "elevationDeg": el})
    if not r.get("ok"):
        raise RuntimeError(f"pointage ({az:.2f}, {el:.2f}) refusé : {r.get('error')}")
    return r


async def record(srv, seconds):
    """Lectures encodeurs aussi rapides que possible : [(t, pan, tilt, cible_pan, cible_tilt)]."""
    out, t0 = [], time.monotonic()
    while time.monotonic() - t0 < seconds:
        r = await read_full(srv)
        out.append((time.monotonic() - t0, r["panCount"], r["tiltCount"],
                    r.get("targetPanCount"), r.get("targetTiltCount")))
    return out


# --- Précision d'arrivée --------------------------------------------------------

def _settle_stats(rows, axis):
    t = np.array([r[0] for r in rows])
    k = 1 if axis == "pan" else 2
    x = np.array([r[k] for r in rows], dtype=float)
    target = float(rows[-1][k + 2])
    gap = x - target
    inside = np.abs(gap) <= 200
    t_in = next((t[i] for i in range(len(t)) if inside[i:].all()), None)
    last = t >= t[-1] - 5.0
    fit = np.polyfit(t[last], x[last], 1)
    res = x[last] - np.polyval(fit, t[last])
    final = float(np.mean(gap[t >= t[-1] - 2.0]))
    return {"final_gap": final, "final_gap_deg": final / CPD[axis], "t_within_200": t_in,
            "osc_std": float(res.std()), "osc_p2p": float(res.max() - res.min()), "drift": float(fit[0]),
            "n": len(t)}


async def step_test(srv, axis, amplitude=3.0, hold_s=12.0):
    r = await read_full(srv)
    from motor_drives.turret_send import counts_to_azimuth_elevation
    az0, el0 = counts_to_azimuth_elevation(r["panCount"], r["tiltCount"])
    az0, el0 = round(az0, 2), round(el0, 2)
    results = []
    for side in (-1, +1):
        start = (az0 + side * amplitude, el0) if axis == "pan" else (az0, el0 + side * amplitude)
        await goto(srv, *start)
        await record(srv, 6.0)                       # pré-positionnement, non analysé
        await goto(srv, az0, el0)
        rows = await record(srv, hold_s)
        st = _settle_stats(rows, axis)
        st["side"] = "depuis -" if side < 0 else "depuis +"
        results.append(st)
        log(f"step {axis} {st['side']}{amplitude:g} deg : écart final {st['final_gap']:+.0f} counts "
            f"({st['final_gap_deg']:+.4f} deg), entrée +/-200 à "
            f"{'%.1f s' % st['t_within_200'] if st['t_within_200'] is not None else 'jamais'}, "
            f"oscillation std {st['osc_std']:.0f} / c-à-c {st['osc_p2p']:.0f} counts, "
            f"dérive {st['drift']:+.1f} counts/s ({st['n']} lectures)")
    return results


# --- Rectitude ------------------------------------------------------------------

class CameraTracker:
    """Flux RTSP continu (un seul ffmpeg), point laser détecté image par image."""

    def __init__(self, fps=10, w=1920, h=1080):
        self.w, self.h, self.fps = w, h, fps
        self.points = []          # (t, u, v, contraste)
        self._stop = threading.Event()
        self._proc = None
        self._thread = None
        self.start_uv = None

    def start(self, u0, v0):
        self.start_uv = (u0, v0)
        self._proc = subprocess.Popen(
            [FFMPEG_BIN, "-hide_banner", "-loglevel", "error", "-rtsp_transport", "tcp", "-i", RTSP_URL,
             "-vf", f"fps={self.fps}", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"],
            stdout=subprocess.PIPE, bufsize=self.w * self.h * 3)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        size = self.w * self.h * 3
        u, v = self.start_uv
        t0 = time.monotonic()
        while not self._stop.is_set():
            buf = self._proc.stdout.read(size)
            if len(buf) < size:
                break
            frame = np.frombuffer(buf, np.uint8).reshape(self.h, self.w, 3)
            du, dv, contrast, _ = find_dot(frame, u, v, 250)
            if contrast >= MIN_CONTRAST_SIGMA:
                self.points.append((time.monotonic() - t0, du, dv, contrast))
                u, v = du, dv

    def stop(self):
        self._stop.set()
        if self._proc:
            self._proc.kill()
        if self._thread:
            self._thread.join(timeout=2)


def _undistort(points):
    K = np.array([[pta.COLOR_CAMERA_MATRIX["fx"], 0, pta.COLOR_CAMERA_MATRIX["cx"]],
                  [0, pta.COLOR_CAMERA_MATRIX["fy"], pta.COLOR_CAMERA_MATRIX["cy"]], [0, 0, 1]])
    d = pta.COLOR_DISTORTION_BROWN_CONRADY
    dist = np.array([d["k1"], d["k2"], d["p1"], d["p2"], d["k3"]])
    pts = np.array(points, dtype=np.float64).reshape(-1, 1, 2)
    return cv2.undistortPoints(pts, K, dist).reshape(-1, 2)   # plan normalisé (x droite, y bas)


def _deviation(xy):
    """Écart perpendiculaire de chaque point à la droite premier->dernier point,
    et l'avancement (0..1) le long de cette droite."""
    a, b = xy[0], xy[-1]
    d = b - a
    L = np.hypot(*d)
    if L == 0:
        return np.zeros(len(xy)), np.zeros(len(xy))
    n = np.array([-d[1], d[0]]) / L
    return (xy - a) @ n, ((xy - a) @ d) / L ** 2


async def line_test(srv, a, b, mode="direct", depth_mm=1500.0, seconds=40.0, settle=25.0, tag=""):
    from motor_drives.turret_send import counts_to_azimuth_elevation
    await goto(srv, *a)
    await record(srv, settle)                            # arrivé et stabilisé en A (~1 deg/s)
    u0, v0 = predict_pixel(*a, depth_mm)
    cam = CameraTracker()
    cam.start(u0, v0)
    await asyncio.sleep(1.5)                             # le flux démarre, point en A
    payload = {"cmd": "turret_angles", "azimuthDeg": b[0], "elevationDeg": b[1]}
    if mode == "line":
        payload["line"] = True
    r = await srv.request("turret_angles", payload)
    if not r.get("ok"):
        cam.stop()
        raise RuntimeError(f"B refusé : {r.get('error')}")
    rows = await record(srv, seconds)
    cam.stop()

    # Encodeurs -> angles tourelle -> mm (petits angles, à la profondeur donnée)
    ang = np.array([counts_to_azimuth_elevation(p, t) for _, p, t, _, _ in rows])
    enc_xy = np.radians(np.column_stack([-ang[:, 0], ang[:, 1]])) * depth_mm      # x droite, y haut
    moving = np.hypot(*(enc_xy - enc_xy[0]).T) > 0.5
    enc_dev, enc_prog = _deviation(enc_xy)
    # Caméra -> plan normalisé -> mm à la profondeur donnée
    cam_pts = cam.points
    cam_dev = cam_prog = np.array([])
    cam_xy = np.zeros((0, 2))
    if len(cam_pts) >= 3:
        nrm = _undistort([(u, v) for _, u, v, _ in cam_pts])
        cam_xy = np.column_stack([nrm[:, 0], -nrm[:, 1]]) * depth_mm
        cam_dev, cam_prog = _deviation(cam_xy)
    sel = (cam_prog > 0.02) & (cam_prog < 0.98) if len(cam_prog) else np.array([], bool)

    def summary(dev, prog):
        mid = (prog > 0.02) & (prog < 0.98)
        return (float(np.max(np.abs(dev[mid]))) if mid.any() else float("nan"),
                float(np.sqrt(np.mean(dev[mid] ** 2))) if mid.any() else float("nan"), int(mid.sum()))
    e_max, e_rms, e_n = summary(enc_dev, enc_prog)
    c_max, c_rms, c_n = summary(cam_dev, cam_prog) if len(cam_prog) else (float("nan"),) * 2 + (0,)
    length = float(np.hypot(*(enc_xy[-1] - enc_xy[0])))
    log(f"ligne {tag}{mode} A{a}->B{b} ({length:.0f} mm à {depth_mm:.0f} mm) : "
        f"encodeurs max {e_max:.1f} mm rms {e_rms:.1f} mm ({e_n} pts en mouvement) | "
        f"caméra max {c_max:.1f} mm rms {c_rms:.1f} mm ({c_n} images)")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))
    for xy, lab, col in ((enc_xy, "encodeurs (moteurs)", "tab:blue"), (cam_xy, "caméra (point laser)", "tab:red")):
        if len(xy):
            p = xy - xy[0]
            ax1.plot(p[:, 0], p[:, 1], ".-", color=col, ms=4, lw=1, label=lab)
    if len(enc_xy):
        q = enc_xy[-1] - enc_xy[0]
        ax1.plot([0, q[0]], [0, q[1]], "k--", lw=1, label="droite A -> B")
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel("mm (droite de l'image ->)")
    ax1.set_ylabel("mm (haut ->)")
    ax1.set_title(f"Trajectoire, mode {mode}")
    ax1.grid(alpha=0.3)
    ax1.legend()
    ax2.plot(enc_prog, enc_dev, ".-", color="tab:blue", ms=3, lw=1, label=f"encodeurs (max {e_max:.1f} mm)")
    if len(cam_prog):
        ax2.plot(cam_prog, cam_dev, "o-", color="tab:red", ms=4, lw=1, label=f"caméra (max {c_max:.1f} mm)")
    ax2.axhline(0, color="k", lw=0.8)
    ax2.set_xlim(-0.05, 1.05)
    ax2.set_xlabel("avancement A -> B")
    ax2.set_ylabel("écart à la droite (mm)")
    ax2.set_title("Écart perpendiculaire à la ligne droite")
    ax2.grid(alpha=0.3)
    ax2.legend()
    fig.tight_layout()
    out = os.path.join(LOG_DIR, f"line_test_{dt.datetime.now().strftime('%H%M%S')}_{mode}.png")
    fig.savefig(out, dpi=100)
    plt.close(fig)
    print(f"graphe : {out}")
    return {"enc_max": e_max, "enc_rms": e_rms, "cam_max": c_max, "cam_rms": c_rms, "plot": out}


async def main_async(args):
    import aiohttp
    async with aiohttp.ClientSession() as session:
        srv = Server(session)
        await srv.open(depth=False)
        try:
            if args.show:
                for axis in ("pan", "tilt"):
                    vals = {n: await tuning(srv, "drive_tuning_read", axis, n) for n in PARAMS}
                    log(f"réglages {axis} : " + ", ".join(f"{k}={v:.5g}" if isinstance(v, float) else f"{k}={v}"
                                                         for k, v in vals.items()))
            if args.set:
                axis, name, value = args.set
                got = await tuning(srv, "drive_tuning_write", axis, name, float(value))
                log(f"réglage {axis} {name} = {value} (relu {got})")
            if args.restore:
                for axis, vals in ORIGINAL.items():
                    for name, value in vals.items():
                        got = await tuning(srv, "drive_tuning_write", axis, name, value)
                        log(f"restauré {axis} {name} = {value} (relu {got})")
            if args.step_test:
                await step_test(srv, args.step_test, args.amplitude)
            if args.line_test:
                await line_test(srv, tuple(args.from_), tuple(args.to), args.mode, args.depth,
                                args.seconds, args.settle)
        finally:
            await srv.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--set", nargs=3, metavar=("AXE", "PARAM", "VALEUR"))
    ap.add_argument("--restore", action="store_true")
    ap.add_argument("--step-test", choices=("pan", "tilt"))
    ap.add_argument("--amplitude", type=float, default=3.0)
    ap.add_argument("--line-test", action="store_true")
    ap.add_argument("--from", dest="from_", nargs=2, type=float, default=(-10.0, 0.0), metavar=("AZ", "EL"))
    ap.add_argument("--to", nargs=2, type=float, default=(10.0, 5.0), metavar=("AZ", "EL"))
    ap.add_argument("--mode", choices=("direct", "line"), default="direct")
    ap.add_argument("--seconds", type=float, default=40.0, help="enregistrement A -> B (s)")
    ap.add_argument("--settle", type=float, default=25.0, help="attente pour arriver en A (s)")
    ap.add_argument("--depth", type=float, default=1500.0, help="profondeur de la cible (mm) pour convertir en mm")
    args = ap.parse_args()
    asyncio.run(main_async(args))


if __name__ == "__main__":
    main()

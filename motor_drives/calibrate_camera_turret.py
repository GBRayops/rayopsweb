#!/usr/bin/env python3
"""Calibrate the camera-to-turret extrinsic offset (PROFILE["camera"]["bodyToMount"]
in pixel_to_turret_angles.py, explicitly flagged there as "STILL PLACEHOLDER
VALUES, NOT A MEASUREMENT") from real (pixel, depth) <-> (measured turret angle)
sample pairs.

Why this is needed (see the long discussion this was born from): the camera
and the turret's pivot sit at different physical points, so a fixed pixel does
NOT correspond to a fixed turret angle independent of depth (parallax) -- and
the mounting can also have a small, easy-to-miss ROTATIONAL misalignment
(azimuth + elevation + ROLL around the camera's own boresight) on top of
that. Both are
folded into bodyToMount (translationMetres + eulerRadiansXYZ), which this
script fits from data instead of guessing.

How to collect samples (using the turret's own visible feedback as the
calibration target -- no external known target needed):
  1. Command the turret to some position, or just let it sit wherever.
  2. Read its ACTUAL current encoder position: `python read_encoders.py`
     (or telemetry) gives you pan_count/tilt_count for that moment.
  3. Look at the live video, find where the turret is visibly pointing
     (laser dot / barrel / whatever is visible), and note that point's pixel
     (u, v) plus the ToF depth there -- the browser console already prints
     exactly this for a "Manuel" mode click (see useGimbalLink.ts's
     `[turret_target]` console group -> "entrée (pixel + profondeur +
     intrinsèques)": u, v, depthMm, fx, cx, cy).
  4. Add one entry to SAMPLES_FILE (see the JSON shape below) per point.
  5. Repeat at a few DIFFERENT depths AND different screen positions (not
     clustered together) -- a translation-only fit needs >= 2 points but
     wants >= 3+ for noise robustness; fitting rotation too (recommended,
     see ROLL discussion) needs the points spread across the frame, not just
     varying in depth, or the fit can't tell rotation and translation apart.

JSON sample file shape (see SAMPLES_FILE below), one entry per calibration
point:
    [
      {"u": 320, "v": 240, "depth_mm": 1500, "fx": 900.0, "cx": 320.0, "cy": 240.0,
       "pan_count": 9600000, "tilt_count": 11300000},
      ...
    ]
(fx/cx/cy are the live blaze intrinsics reported in depth_hello -- same value
for every sample if it's the same physical camera, but included per-sample in
case you recalibrate/replace the camera between sessions.)

Usage:
    python motor_drives/calibrate_camera_turret.py samples.json
"""
import copy
import json
import sys
from pathlib import Path

import numpy as np

sys.path.append(str(Path(__file__).resolve().parent.parent))
from motor_drives import pixel_to_turret_angles as pta  # noqa: E402

sys.path.append(str(Path(__file__).resolve().parent))
from turret_send import counts_to_azimuth_elevation  # noqa: E402

# Translation (bodyToMount.translationMetres) is now a REAL MEASUREMENT (see
# PROFILE in pixel_to_turret_angles.py, 2026-09-10) and is deliberately NOT
# fit here anymore: an earlier free 6-parameter fit against noisy samples
# repeatedly found large, unphysical translations (tens of cm off) that
# merely cancelled against a compensating rotation error over the sampled
# depth range -- translation and rotation are only weakly distinguishable
# from (pixel, depth) <-> (measured angle) pairs alone unless samples span a
# very wide depth range. Only the rotational mounting misalignment (harder
# to measure by hand than a tape-measure translation) is fit now, which is
# both better-conditioned (3 unknowns instead of 6, for the same sample
# count) and no longer able to "hide" translation error in a bogus rotation.
#
# Finite-difference step per parameter -- radians, chosen small relative to
# expected misalignment (a few degrees at most).
_PARAM_EPS = (1e-5, 1e-5, 1e-5)
_PARAM_NAMES = ("drx_rad", "dry_rad", "drz_rad")


def load_samples(path: str) -> list[dict]:
    with open(path) as f:
        raw = json.load(f)
    samples = []
    for entry in raw:
        azimuth_deg, elevation_deg = counts_to_azimuth_elevation(entry["pan_count"], entry["tilt_count"])
        sample = {
            "u": entry["u"], "v": entry["v"], "depth_mm": entry["depth_mm"],
            "fx": entry["fx"], "cx": entry["cx"], "cy": entry["cy"],
            "measured_azimuth_deg": azimuth_deg, "measured_elevation_deg": elevation_deg,
            "frame": "tof",
        }
        # Schéma COULEUR (server.py, record_calibration_sample) : le pixel
        # couleur cliqué et la profondeur en repère couleur. On ne DEVINE pas
        # le repère -- il est lu sur l'échantillon. Un ajustement lancé sur un
        # mélange des deux convergerait vers une géométrie qui n'existe sur
        # aucun des deux, sans rien signaler.
        if entry.get("frame") == "color":
            sample.update({
                "frame": "color",
                "color_u": entry["color_u"], "color_v": entry["color_v"],
                "color_depth_mm": entry["color_depth_mm"],
                "distortion": entry.get("distortion", True),
            })
        samples.append(sample)
    frames = {s["frame"] for s in samples}
    if len(frames) > 1:
        raise SystemExit(
            f"{path} mélange des repères {sorted(frames)} : les échantillons ToF et couleur "
            "ne s'ajustent pas ensemble (voir CALIBRATION_SAMPLES_COLOR_PATH dans server.py).")
    return samples


def _profile_with_correction(correction: np.ndarray) -> dict:
    """Deep copy of pixel_to_turret_angles.PROFILE with `correction` (3
    values: drx, dry, drz in radians) added ON TOP of the existing
    eulerRadiansXYZ -- an additive fit around zero misalignment, so a bad
    initial guess doesn't send the optimizer somewhere physically
    nonsensical. translationMetres is left untouched: it's a real physical
    measurement now, not fit (see _PARAM_NAMES comment above)."""
    profile = copy.deepcopy(pta.PROFILE)
    mount = profile["camera"]["bodyToMount"]
    rx, ry, rz = mount["eulerRadiansXYZ"]
    drx, dry, drz = correction
    mount["eulerRadiansXYZ"] = (rx + drx, ry + dry, rz + drz)
    return profile


def _predict(sample: dict, correction: np.ndarray) -> tuple[float, float] | None:
    profile = _profile_with_correction(correction)
    if sample["frame"] == "color":
        azimuth_deg, elevation_deg, _reachable, _reason, _cam_pt, _turret_pt = (
            pta.color_pixel_and_depth_to_turret_angles(
                sample["color_u"], sample["color_v"], sample["color_depth_mm"],
                distortion=sample["distortion"], profile=profile,
            ))
    else:
        azimuth_deg, elevation_deg, _reachable, _reason, _cam_pt, _turret_pt = (
            pta.blaze_pixel_and_depth_to_turret_angles(
                sample["u"], sample["v"], sample["depth_mm"], sample["fx"], sample["cx"], sample["cy"],
                profile=profile,
            ))
    if azimuth_deg is None:
        return None
    return azimuth_deg, elevation_deg


def _residuals(correction: np.ndarray, samples: list[dict]) -> np.ndarray:
    out = np.empty(2 * len(samples))
    for i, sample in enumerate(samples):
        predicted = _predict(sample, correction)
        if predicted is None:
            # "Not solvable" at this trial correction -- a large fixed penalty
            # steers the optimizer away without a NaN blowing up the fit.
            out[2 * i], out[2 * i + 1] = 1e3, 1e3
            continue
        pred_azimuth, pred_elevation = predicted
        out[2 * i] = pred_azimuth - sample["measured_azimuth_deg"]
        out[2 * i + 1] = pred_elevation - sample["measured_elevation_deg"]
    return out


def _numeric_jacobian(residual_fn, params: np.ndarray):
    base = residual_fn(params)
    jac = np.zeros((len(base), len(params)))
    for j, eps in enumerate(_PARAM_EPS):
        bumped = params.copy()
        bumped[j] += eps
        jac[:, j] = (residual_fn(bumped) - base) / eps
    return jac, base


def levenberg_marquardt(residual_fn, params0, iterations=100, lambda0=1e-3):
    """Hand-rolled LM, no scipy dependency (matches the project's own
    Gauss-Newton solver in pixel_to_turret_angles.py::solve_turret_angles_
    from_turret_point -- same idiom, numeric Jacobian via finite differences,
    just wrapped with Levenberg-Marquardt damping for robustness since this
    fit has more parameters and less certainty about the starting point)."""
    params = np.array(params0, dtype=float)
    lam = lambda0
    prev_cost = None
    for _ in range(iterations):
        jac, r = _numeric_jacobian(residual_fn, params)
        cost = float(r @ r)
        jtj = jac.T @ jac
        jtr = jac.T @ r
        improved = False
        for _ in range(30):  # sous-boucle : monte lambda jusqu'à un pas qui améliore le coût
            damped = jtj + lam * np.diag(np.diag(jtj))
            try:
                delta = np.linalg.solve(damped, -jtr)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            trial = params + delta
            trial_r = residual_fn(trial)
            trial_cost = float(trial_r @ trial_r)
            if trial_cost < cost:
                params = trial
                lam = max(lam / 10, 1e-12)
                improved = True
                break
            lam *= 10
        if not improved:
            break
        if prev_cost is not None and abs(prev_cost - cost) < 1e-10:
            break
        prev_cost = cost
    return params


def main():
    if len(sys.argv) != 2:
        print(f"Usage: python {sys.argv[0]} samples.json")
        sys.exit(1)

    samples = load_samples(sys.argv[1])
    if len(samples) < 2:
        print(f"AVERTISSEMENT : seulement {len(samples)} échantillon(s) -- "
              "sous-déterminé pour un ajustement 3 paramètres (rotation seulement, "
              "translation fixée à la mesure physique). Au moins 2 points, idéalement "
              "5+ répartis en profondeur ET en position à l'écran, sinon le résultat "
              "n'est pas fiable.")

    initial = np.zeros(3)
    residual_fn = lambda p: _residuals(p, samples)  # noqa: E731

    before = residual_fn(initial)
    fitted = levenberg_marquardt(residual_fn, initial)
    after = residual_fn(fitted)

    rmse_before = float(np.sqrt(np.mean(before ** 2)))
    rmse_after = float(np.sqrt(np.mean(after ** 2)))
    print(f"RMSE avant  : {rmse_before:.4f} deg")
    print(f"RMSE après  : {rmse_after:.4f} deg")
    print()
    print("Correction de rotation trouvée (à AJOUTER à eulerRadiansXYZ actuel, "
          "translationMetres reste fixe -- mesure physique) :")
    for name, value in zip(_PARAM_NAMES, fitted):
        print(f"  {name} = {value:+.6f}")

    profile = _profile_with_correction(fitted)
    mount = profile["camera"]["bodyToMount"]
    print()
    print("Nouveau bodyToMount complet (à coller directement dans PROFILE) :")
    print(f'    "bodyToMount": {{')
    print(f'        "translationMetres": ({mount["translationMetres"][0]:.6f}, '
          f'{mount["translationMetres"][1]:.6f}, {mount["translationMetres"][2]:.6f}),')
    print(f'        "eulerRadiansXYZ": ({mount["eulerRadiansXYZ"][0]:.6f}, '
          f'{mount["eulerRadiansXYZ"][1]:.6f}, {mount["eulerRadiansXYZ"][2]:.6f}),')
    print(f'    }},')

    print()
    print("Résidu par échantillon (deg) après ajustement -- repérer les valeurs "
          "anormalement grandes (point mal mesuré ?) :")
    for i, sample in enumerate(samples):
        azimuth_err, elevation_err = after[2 * i], after[2 * i + 1]
        # Montrer le pixel qui a SERVI au calcul, pas l'autre : sur un
        # échantillon couleur, afficher le pixel ToF enverrait chercher un
        # point aberrant au mauvais endroit de l'image.
        if sample["frame"] == "color":
            where = (f"color u={sample['color_u']} v={sample['color_v']} "
                     f"depth={sample['color_depth_mm']}mm")
        else:
            where = f"tof u={sample['u']} v={sample['v']} depth={sample['depth_mm']}mm"
        print(f"  #{i}: {where} "
              f"-> azimuth_err={azimuth_err:+.3f} elevation_err={elevation_err:+.3f}")


if __name__ == "__main__":
    main()

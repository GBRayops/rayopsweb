"""Vérifie un enregistrement de capteurs. AUCUNE caméra requise.

À lancer **sur place, immédiatement après chaque plan, avant de déplacer la
scène** : c'est la seule fenêtre où un défaut est encore réparable. Une fois
les caméras débranchées, un enregistrement corrompu, tronqué ou pris avec un
mauvais numéro de série est définitivement perdu.

Le contrôle le plus important est la re-vérification du `crc32` de CHAQUE
frame : elle transforme « FFV1 est sans perte » d'une affirmation en un fait
mesuré sur ces octets-là. Vient ensuite la concordance des numéros de série
avec l'étalonnage copié — parce qu'un rejeu qui déclenche
`fusion.status: "mismatch"` côté `server.py` ne sert à rien, et que ça se
constate en une seconde ici plutôt qu'une semaine plus tard.

Usage :

    python verify_recording.py recordings/20260915-141207-marche-cible-1m
    python verify_recording.py recordings/*          # ou tous les plans
"""
import glob
import hashlib
import logging
import os
import sys
import zlib

import numpy as np

from record_replay import sensor_recording as sr

logging.basicConfig(level=logging.INFO, format="%(message)s")
logger = logging.getLogger("verify_recording")

# Un écart inter-frame au-delà de ce multiple de la MÉDIANE est signalé. La
# médiane et non la moyenne : un seul long trou tirerait la moyenne et
# masquerait tous les autres.
GAP_FACTOR = 2.0
# Un plan dont presque tous les pixels sont invalides a pu paraître correct sur
# l'aperçu tout en ne valant rien — c'est le mode d'échec le plus coûteux
# parce qu'il est silencieux.
VALID_PCT_FLOOR = 5.0


class Report:
    """Accumule lignes, avertissements et erreurs. Les erreurs décident du code
    de sortie, pour qu'un script de capture puisse s'arrêter net."""

    def __init__(self):
        self.lines = []
        self.warnings = 0
        self.errors = 0

    def info(self, fmt, *args):
        line = fmt % args if args else fmt
        self.lines.append(line)
        logger.info("  %s", line)

    def warn(self, fmt, *args):
        line = "AVERTISSEMENT : " + (fmt % args if args else fmt)
        self.lines.append(line)
        self.warnings += 1
        logger.warning("  %s", line)

    def error(self, fmt, *args):
        line = "ERREUR : " + (fmt % args if args else fmt)
        self.lines.append(line)
        self.errors += 1
        logger.error("  %s", line)


def _jitter(rep, name, index):
    """Monotonie, cadence et histogramme de gigue."""
    if index.frames < 2:
        rep.warn("%s : %d frame(s) — trop peu pour juger la cadence", name, index.frames)
        return
    seq = np.asarray(index.records["seq"], dtype=np.int64)
    if np.any(np.diff(seq) <= 0):
        rep.error("%s : `seq` non strictement croissant (%d reculs)",
                  name, int(np.count_nonzero(np.diff(seq) <= 0)))
    dt = np.diff(index.t_rel_ms)
    if np.any(dt <= 0):
        rep.error("%s : horodatages non strictement croissants (%d reculs)",
                  name, int(np.count_nonzero(dt <= 0)))
    median = float(np.median(dt))
    rep.info("%s : %d frames, %.2f fps mesurés, période médiane %.1f ms "
             "(min %.1f, max %.1f)", name, index.frames, index.measured_fps(),
             median, float(dt.min()), float(dt.max()))
    for lo, hi in ((0, 0.5), (0.5, 0.9), (0.9, 1.1), (1.1, 2.0), (2.0, 1e9)):
        n = int(np.count_nonzero((dt >= lo * median) & (dt < hi * median)))
        if n:
            rep.info("%s :   gigue %4.1f–%4.1f × médiane : %d frames (%.1f %%)",
                     name, lo, hi, n, 100.0 * n / len(dt))
    gaps = np.flatnonzero(dt > GAP_FACTOR * median)
    if gaps.size:
        rep.warn("%s : %d écart(s) > %.0f × la médiane, le plus long %.0f ms",
                 name, gaps.size, GAP_FACTOR, float(dt.max()))
    flagged = int(np.count_nonzero(np.asarray(index.records["flags"]) & sr.FLAG_GAP_BEFORE))
    if flagged:
        rep.warn("%s : %d frame(s) marquées GAP_BEFORE par l'enregistreur "
                 "(perte côté capteur ou file pleine)", name, flagged)


def _crc_range(rep, name, recording, index):
    """CRC de chaque frame de portée, par memmap — quelques centaines de frames
    en bien moins d'une seconde."""
    frames = recording.range_frames(name)
    n = min(len(frames), index.frames)
    expected = np.asarray(index.records["crc32"], dtype=np.uint64)[:n]
    if not np.any(expected):
        rep.warn("%s : aucun CRC enregistré (RECORD_CRC=0) — le sans-perte est "
                 "SUPPOSÉ, pas prouvé", name)
        return
    bad = [i for i in range(n)
           if (zlib.crc32(np.ascontiguousarray(frames[i]).tobytes()) & 0xFFFFFFFF)
           != int(expected[i])]
    if bad:
        rep.error("%s : %d/%d frames en désaccord avec leur CRC (indices %s%s)",
                  name, len(bad), n, bad[:5], "…" if len(bad) > 5 else "")
    else:
        rep.info("%s : %d/%d frames CRC-conformes", name, n, n)


def _crc_raw_video(rep, name, recording, index, expected):
    """CRC d'une piste vidéo `raw`, par memmap. Aucun ffmpeg, aucun décodage :
    le sans-perte y est trivial, mais le contrôle vaut toujours pour l'index et
    la troncature."""
    frames = recording.raw_video_frames(name)
    n = min(len(frames), index.frames)
    bad = [i for i in range(n)
           if (zlib.crc32(np.ascontiguousarray(frames[i]).tobytes()) & 0xFFFFFFFF)
           != int(expected[i])]
    if n != index.frames:
        rep.error("%s : %d frames dans les données pour %d à l'index — "
                  "enregistrement tronqué ou index en avance", name, n, index.frames)
    if bad:
        rep.error("%s : %d/%d frames en désaccord avec leur CRC (indices %s%s)",
                  name, len(bad), n, bad[:5], "…" if len(bad) > 5 else "")
    elif n:
        rep.info("%s : %d/%d frames CRC-conformes (piste `raw`, non compressée)",
                 name, n, n)


def _crc_video(rep, name, recording, index):
    """CRC de chaque frame vidéo, en décodant TOUT le FFV1.

    C'est le contrôle qui prouve l'exactitude bit-à-bit de bout en bout, donc
    celui qui mérite le plus de tourner pendant que les caméras sont encore
    branchées : c'est aussi le seul qui coûte quelques secondes.
    """
    expected = np.asarray(index.records["crc32"], dtype=np.uint64)
    if not np.any(expected):
        rep.warn("%s : aucun CRC enregistré (RECORD_CRC=0) — le sans-perte est "
                 "SUPPOSÉ, pas prouvé", name)
        return
    if (recording.sensor(name) or {}).get("codec") == "raw":
        # Le repli `raw` n'a pas de décodeur : le vérifier par `video_reader`
        # lançait un ffmpeg pour lire des pixels déjà à plat, et échouait tout
        # court là où ce repli sert justement — une machine sans ffmpeg.
        _crc_raw_video(rep, name, recording, index, expected)
        return
    reader = recording.video_reader(name)
    bad, decoded = [], 0
    try:
        while decoded < index.frames:
            frame = reader.read()
            if frame is None:
                break
            crc = zlib.crc32(np.ascontiguousarray(frame).tobytes()) & 0xFFFFFFFF
            if crc != int(expected[decoded]):
                bad.append(decoded)
            decoded += 1
    finally:
        reader.close()
    if decoded != index.frames:
        rep.error("%s : %d frames décodées pour %d à l'index — conteneur tronqué "
                  "ou index en avance", name, decoded, index.frames)
    if bad:
        rep.error("%s : %d/%d frames NON identiques à l'original (indices %s%s) — "
                  "l'encodage n'a PAS été sans perte", name, len(bad), decoded,
                  bad[:5], "…" if len(bad) > 5 else "")
    elif decoded:
        rep.info("%s : %d/%d frames bit-identiques à l'original (sans perte PROUVÉ)",
                 name, decoded, decoded)


def _range_semantics(rep, recording, index):
    info = recording.sensor("depth")
    state = recording.state("depth") or {}
    intr = state.get("intrinsics") or {}
    frames = recording.range_frames("depth")
    if frames.dtype != np.dtype("<u2"):
        rep.error("depth : dtype %s au lieu de uint16", frames.dtype)
    invalid = int(intr.get("invalid_raw", 0) or 0)
    scale = float(intr.get("scale_mm", 0.15259) or 0.15259)
    n = min(len(frames), index.frames)
    if n == 0:
        rep.error("depth : aucune frame")
        return
    # Sur un long plan, un échantillon de 60 frames suffit à trancher « la
    # scène est-elle vide » ; le CRC, lui, passe déjà sur toutes.
    step = max(n // 60, 1)
    sampled = frames[::step][:60]
    valid = [100.0 * (fr.size - np.count_nonzero(fr == invalid)) / fr.size for fr in sampled]
    rep.info("depth : pixels valides %.1f %% en moyenne (min %.1f, max %.1f) "
             "sur %d frames échantillonnées", float(np.mean(valid)),
             float(np.min(valid)), float(np.max(valid)), len(sampled))
    if float(np.mean(valid)) < VALID_PCT_FLOOR:
        rep.error("depth : moins de %.0f %% de pixels valides — ce plan ne vaut "
                  "probablement rien (scène trop loin, trop sombre, ou spéculaire)",
                  VALID_PCT_FLOOR)
    peak_mm = float(sampled.max()) * scale
    near, far = float(intr.get("near_mm", 0.0)), float(intr.get("far_mm", 10000.0))
    rep.info("depth : portée observée jusqu'à %.0f mm (bornes annoncées %.0f..%.0f, "
             "échelle %.5f mm/unité)", peak_mm, near, far, scale)
    if far > 0 and peak_mm > far * 1.01:
        rep.warn("depth : des mesures dépassent `far_mm` — échelle ou bornes suspectes")
    if (int(info["width"]), int(info["height"])) != (frames.shape[2], frames.shape[1]):
        rep.error("depth : manifeste %sx%s mais données %sx%s", info["width"],
                  info["height"], frames.shape[2], frames.shape[1])


def _sizes(rep, recording, name):
    """Concordance manifeste / index / fichier de données.

    L'index n'a pas de compteur de frames par conception (voir
    `sensor_recording`) : c'est ici qu'on croise les trois sources pour dire
    laquelle a été tronquée, et de combien.
    """
    info = recording.sensor(name)
    data_path = recording.path(info["path"])
    index_path = recording.path(info["index"])
    for path in (data_path, index_path):
        if not os.path.exists(path):
            rep.error("%s : fichier absent — %s", name, path)
            return None
    index_frames = (os.path.getsize(index_path) - sr.INDEX_HEADER_SIZE) // sr.INDEX_SIZE
    declared = int(info.get("frames", 0))
    if info["kind"] == "range":
        frame_bytes = int(info["width"]) * int(info["height"]) * 2
        data_frames = os.path.getsize(data_path) // frame_bytes
        if os.path.getsize(data_path) % frame_bytes:
            rep.warn("%s : le fichier de données finit sur une frame partielle "
                     "(interruption) — elle est ignorée", name)
        rep.info("%s : manifeste %d, index %d, données %d frames",
                 name, declared, index_frames, data_frames)
        if data_frames < index_frames:
            rep.warn("%s : %d frame(s) indexées mais absentes des données",
                     name, index_frames - data_frames)
    else:
        rep.info("%s : manifeste %d, index %d frames, %.1f Mo encodés",
                 name, declared, index_frames, os.path.getsize(data_path) / 1e6)
        raw_bytes = declared * int(info["width"]) * int(info["height"]) * 3
        if raw_bytes and os.path.getsize(data_path):
            rep.info("%s : compression %.2f× (%.1f Mo bruts)",
                     name, raw_bytes / os.path.getsize(data_path), raw_bytes / 1e6)
    if declared and declared != index_frames:
        rep.warn("%s : le manifeste annonce %d frames, l'index en porte %d "
                 "(enregistrement interrompu ?)", name, declared, index_frames)
    return index_frames


def _correlation(rep, recording):
    """Écart temporel entre chaque frame de profondeur et la frame RGB la plus
    proche.

    C'est la mesure qui dit si la boucle d'échantillonnage a bien fait son
    travail : une médiane supérieure à une période de frame RGB signalerait que
    l'un des deux flux est systématiquement en retard, ce qui invaliderait tout
    travail de fusion bâti sur ces frames.
    """
    depth, rgb = recording.index("depth"), recording.index("rgb")
    if depth.frames == 0 or rgb.frames == 0:
        return
    nearest = np.searchsorted(rgb.t_rel_ms, depth.t_rel_ms)
    nearest = np.clip(nearest, 1, rgb.frames - 1)
    delta = np.minimum(np.abs(rgb.t_rel_ms[nearest] - depth.t_rel_ms),
                       np.abs(rgb.t_rel_ms[nearest - 1] - depth.t_rel_ms))
    rgb_period = 1000.0 / (rgb.measured_fps() or 30.0)
    rep.info("corrélation : écart profondeur/RGB médian %.1f ms (max %.1f), "
             "pour une période RGB de %.1f ms",
             float(np.median(delta)), float(delta.max()), rgb_period)
    if float(np.median(delta)) > rgb_period:
        rep.warn("corrélation : écart médian supérieur à une période RGB — la "
                 "boucle d'échantillonnage a probablement pris du retard")


def _calibration(rep, recording):
    """L'étalonnage copié est-il intact, et le rejeu évitera-t-il `mismatch` ?"""
    calib = recording.manifest.get("calibration")
    if not calib:
        rep.warn("aucun étalonnage copié — la fusion sera indisponible au rejeu")
        return
    path = recording.path(calib["file"])
    if not os.path.exists(path):
        rep.error("étalonnage annoncé mais absent : %s", calib["file"])
        return
    with open(path, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    if digest != calib.get("sha256"):
        rep.error("étalonnage %s : sha256 différent de celui du manifeste",
                  calib["file"])
    else:
        rep.info("étalonnage %s : sha256 conforme (source %s)",
                 calib["file"], calib.get("source"))
    # `calibration_<serialBlaze>_<serialCouleur>.xml` — la BLAZE en premier.
    # C'est l'ordre que `fusion_calibration.discover_path` suppose (son préfixe
    # de sélection est `"calibration_" + blaze_serial + "_"`) et que confirme
    # `capture_metadata.json` de l'échantillon versionné
    # (`blaze_serial_number: 25579706` pour `calibration_25579706_22474043.xml`).
    # C'est ce numéro que `server.py` compare aux intrinsèques annoncées.
    parts = os.path.basename(calib["file"]).replace(".xml", "").split("_")
    state = recording.state("depth") or {}
    serial = str((state.get("intrinsics") or {}).get("serial", ""))
    if len(parts) >= 2 and serial:
        if parts[1] != serial:
            rep.error("le numéro de série blaze enregistré (%s) ne correspond pas "
                      "à celui de l'étalonnage (%s) — au rejeu, server.py "
                      "annoncera fusion.status=\"mismatch\"", serial, parts[1])
        else:
            rep.info("numéro de série blaze %s concordant avec l'étalonnage — le "
                     "rejeu annoncera fusion.status=\"ok\"", serial)
    elif not serial:
        rep.warn("aucun numéro de série blaze enregistré — impossible de garantir "
                 "que le rejeu évitera fusion.status=\"mismatch\"")


def verify(session_dir):
    logger.info("=== %s ===", session_dir)
    rep = Report()
    recording = sr.Recording.load(session_dir)
    man = recording.manifest
    rep.info("note : %s", man.get("note") or "(aucune)")
    rep.info("machine %s, commit %s, durée %.2f s%s",
             man.get("host"), man.get("git_commit"), recording.duration_ms / 1000.0,
             ", INTERROMPU" if man.get("interrupted") else "")
    if not man.get("crc", True):
        rep.warn("enregistré avec RECORD_CRC=0 — pas de preuve d'exactitude")

    for name in sorted((man.get("sensors") or {})):
        info = recording.sensor(name)
        if _sizes(rep, recording, name) is None:
            continue
        index = recording.index(name)
        _jitter(rep, name, index)
        if info["kind"] == "range":
            _crc_range(rep, name, recording, index)
        else:
            _crc_video(rep, name, recording, index)
        state = recording.state(name)
        if not state or not (state.get("report") or state.get("intrinsics")):
            rep.warn("%s : aucun état de caméra enregistré — les panneaux seront "
                     "muets au rejeu", name)
        else:
            rep.info("%s : état de caméra présent (%s)", name,
                     ", ".join(sorted(state)))
        sensor_frames = int(info.get("sensor_frames", 0) or 0)
        dropped = int(info.get("dropped", 0) or 0)
        if dropped:
            rep.warn("%s : %d frame(s) perdues par l'enregistreur sur %d vues "
                     "par le capteur (%.2f %%)", name, dropped, sensor_frames,
                     100.0 * dropped / max(sensor_frames, 1))
        else:
            rep.info("%s : aucune perte côté enregistreur", name)

    if recording.sensor("depth"):
        _range_semantics(rep, recording, recording.index("depth"))
    if recording.sensor("depth") and recording.sensor("rgb"):
        _correlation(rep, recording)
    _calibration(rep, recording)

    verdict = ("ÉCHEC" if rep.errors else
               "OK avec réserves" if rep.warnings else "OK")
    logger.info("--- %s : %d erreur(s), %d avertissement(s) ---",
                verdict, rep.errors, rep.warnings)
    out = os.path.join(os.path.dirname(os.path.abspath(session_dir)),
                       "verify_%s.txt" % os.path.basename(os.path.normpath(session_dir)))
    with open(out, "w", encoding="utf-8") as f:
        f.write("%s\n%s\n\n" % (session_dir, verdict))
        f.write("\n".join(rep.lines) + "\n")
    logger.info("Rapport écrit : %s", out)
    return rep


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if not argv:
        raise SystemExit("Usage : python verify_recording.py <repertoire de session>...")
    targets = []
    for arg in argv:
        expanded = sorted(glob.glob(arg)) if any(c in arg for c in "*?") else [arg]
        targets += [p for p in expanded
                    if os.path.isfile(os.path.join(p, sr.MANIFEST_NAME))]
    if not targets:
        raise SystemExit("Aucun enregistrement trouvé (pas de %s)" % sr.MANIFEST_NAME)
    errors = 0
    for target in targets:
        errors += verify(target).errors
    # Code de sortie non nul dès la première erreur : un script de capture peut
    # ainsi s'arrêter net plutôt que d'enchaîner sur le plan suivant.
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())

"""Résolution d'étalonnage EN SOUS-PROCESS, et déploiement atomique.

Deux raisons de sortir du process, et elles disent la même chose deux fois :

  * `stereoCalibrate` sur 15 paires est un appel synchrone de plusieurs secondes
    **qui tient le GIL**. Dans la boucle aiohttp il gèlerait le broadcast gimbal
    à 50 Hz, le proxy WHEP et le relais de profondeur — pas « ralentirait » :
    gèlerait.
  * `import cv2` coûte ~100 Mo de RSS et ~1 s dans le process qui doit rester
    debout, et ferait perdre la propriété qui rend le mode rejeu possible :
    `server.py` démarre et se teste sur un poste sans opencv.

Ce module, lui, est en bibliothèque standard pure et peut donc être importé par
`server.py` sans rien lui apporter de tout cela : il ne fait que lancer un
exécutable et lire du JSON.

Le déploiement est séparé de la résolution parce que ce sont deux décisions :
résoudre produit un artefact dans le répertoire de session, l'adopter le met en
service. Un opérateur doit pouvoir voir le RMS avant de remplacer l'étalonnage
qui marche.
"""
import asyncio
import json
import logging
import os
import sys
import time

logger = logging.getLogger("calib_solver")

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # racine du dépôt (ce module est dans calib/)
CALIBRATION_PY = os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion",
                              "calibration.py")
METADATA_FILENAME = "capture_metadata.json"

# Plafond de la résolution. `stereoCalibrate` sur 15 paires prend quelques
# secondes ; trois minutes laissent place à une Orin chargée sans laisser
# l'assistant bloqué pour toujours sur un sous-process parti en vrille.
SOLVE_TIMEOUT_S = float(os.environ.get("CALIB_SOLVE_TIMEOUT_S", "180") or 180)

# Queue de journal remontée quand la résolution échoue. Un solve raté sans son
# log est indiagnosticable à distance, et l'intégralité de stderr n'a pas sa
# place dans un message WebSocket.
LOG_TAIL_CHARS = 4000


def _failure(image_dir, error, log=""):
    """Un résultat d'échec ayant EXACTEMENT les clés d'un résultat normal.

    L'assistant ne doit pas avoir à distinguer « refusé par les seuils » de
    « le sous-process n'a pas démarré » par la forme de l'objet : il lit `ok`,
    puis `failures` ou `error`.
    """
    return {"ok": False, "solved": False, "forced": False, "image_dir": image_dir,
            "xml": None, "pair_count": 0, "rms_color": None, "rms_stereo": None,
            "coverage": None, "failures": [], "error": error, "log": log}


async def solve(image_dir, force=False, check_only=False, timeout=SOLVE_TIMEOUT_S,
                python=None):
    """Lance `calibration.py --json` et rend son dict de résultat.

    `check_only` exécute le contrôle de couverture sans résoudre — c'est ce que
    l'assistant appelle pour son verdict d'avant-résolution, de sorte que le
    chiffre affiché vienne de l'AUTORITÉ hors ligne et non du seul jumeau
    stdlib.

    Ne lève jamais : tout échec devient un `error` dans le dict rendu. Un
    assistant qui perdrait sa session parce qu'un sous-process a renvoyé du
    charabia serait pire que celui qui affiche le charabia.
    """
    args = [python or sys.executable, CALIBRATION_PY, "--json",
            "--image-dir", os.path.abspath(image_dir)]
    if check_only:
        args.append("--check")
    if force:
        args.append("--force")

    try:
        proc = await asyncio.create_subprocess_exec(
            *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    except OSError as exc:
        logger.exception("Impossible de lancer le solveur d'étalonnage")
        return _failure(image_dir, "solve_spawn_failed: %s" % (exc,))

    try:
        stdout, stderr = await asyncio.wait_for(proc.communicate(), timeout)
    except asyncio.TimeoutError:
        # Tuer, PUIS attendre : sans le `wait`, le process resterait zombie et
        # — c'est ce qui compte ici — garderait le répertoire de session ouvert
        # pendant qu'on essaie d'y réécrire.
        proc.kill()
        await proc.wait()
        logger.warning("Solveur d'étalonnage tué après %.0f s", timeout)
        return _failure(image_dir, "solve_timeout")

    log = stderr.decode("utf-8", "replace")
    try:
        result = json.loads(stdout.decode("utf-8", "replace"))
    except ValueError:
        logger.error("Le solveur n'a pas rendu de JSON (code %s)", proc.returncode)
        return _failure(image_dir,
                        "solve_failed: code %s, sortie illisible" % (proc.returncode,),
                        log=log[-LOG_TAIL_CHARS:])
    if not isinstance(result, dict) or "ok" not in result:
        return _failure(image_dir, "solve_failed: JSON inattendu",
                        log=log[-LOG_TAIL_CHARS:])

    # Le journal voyage avec le résultat même en cas de succès : c'est là que
    # se lisent « Using image pair N » et les paires écartées, c'est-à-dire la
    # différence entre « 10 paires capturées » et « 8 paires exploitables ».
    result["log"] = log[-LOG_TAIL_CHARS:]
    return result


def _atomic_write(dest, payload):
    """Écrit `payload` à `dest` sans jamais laisser de fichier tronqué.

    `.tmp` + `fsync` + `os.replace`, l'idiome de `server.py::_save_camera_settings`
    et de `sensor_recording.py`. Le `fsync` n'est pas du zèle : sans lui, une
    coupure entre le `replace` et le vidage du cache peut laisser la destination
    remplacée ET vide, ce qui est le seul état pire que l'ancien fichier.
    """
    tmp = dest + ".tmp"
    with open(tmp, "wb") as fh:
        fh.write(payload)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, dest)


def deploy(xml_path, dest_dir, now=None):
    """Met un artefact résolu en service, en conservant le précédent.

    Rend `{"xml":…, "metadata":…, "backups":[…]}`.

    L'ancien artefact est renversé en `.bak.<horodatage>` et non en `.bak` :
    un `.bak` unique serait détruit par le deuxième ré-étalonnage de la journée,
    c'est-à-dire précisément le jour où l'on en a besoin. Ils s'accumulent,
    petits (~4 ko) et datés, et ne sont jamais relus par le chargeur — qui ne
    reconnaît que `calibration_*.xml` (voir `fusion_calibration.discover_path`).

    `capture_metadata.json` suit l'XML : sans lui, un ré-étalonnage ultérieur ne
    retrouverait ni les intrinsèques blaze ni l'échelle de coordonnées, et
    `verify_fusion.py` n'aurait plus de quoi vérifier la chaîne.
    """
    xml_path = os.path.abspath(xml_path)
    source_dir = os.path.dirname(xml_path)
    dest_dir = os.path.abspath(dest_dir)
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
    os.makedirs(dest_dir, exist_ok=True)

    deployed = {"xml": None, "metadata": None, "backups": []}
    sources = [("xml", xml_path)]
    metadata_src = os.path.join(source_dir, METADATA_FILENAME)
    if os.path.isfile(metadata_src):
        sources.append(("metadata", metadata_src))
    else:
        logger.warning("Aucun %s à côté de %s — déploiement de l'XML seul",
                       METADATA_FILENAME, xml_path)

    for key, src in sources:
        with open(src, "rb") as fh:
            payload = fh.read()
        dest = os.path.join(dest_dir, os.path.basename(src))
        if os.path.abspath(src) == dest:
            # Résoudre directement dans le répertoire d'exécution est légitime ;
            # se sauvegarder par-dessus soi-même ne l'est pas.
            deployed[key] = dest
            continue
        if os.path.exists(dest):
            backup = "%s.bak.%s" % (dest, stamp)
            os.replace(dest, backup)
            deployed["backups"].append(backup)
        _atomic_write(dest, payload)
        deployed[key] = dest

    logger.info("Étalonnage déployé : %s (%d sauvegarde(s))",
                deployed["xml"], len(deployed["backups"]))
    return deployed

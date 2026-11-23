"""Travail LOURD de la bibliothèque d'enregistrements, en sous-process.

Pourquoi un process séparé plutôt qu'un thread dans `server.py` : le serveur
web n'importe ni cv2 ni numpy et ne touche aucune caméra (voir la docstring de
`server.py`). Une capture a besoin des deux. Le même raisonnement a déjà été
tenu pour le solveur d'étalonnage, lancé lui aussi en sous-process.

Trois bénéfices, dans cet ordre :

  1. l'invariant d'import tient — numpy et pypylon n'entrent jamais dans le
     process qui sert la vidéo et la tourelle ;
  2. l'exclusivité caméra est garantie par la fin du process : quoi qu'il
     arrive, la GigE Vision est rendue quand le worker se termine ;
  3. un plantage natif de pypylon tue le worker, pas l'interface.

Protocole, volontairement minimal :

  * stdout = une ligne JSON par événement (`progress`, `done`, `error`).
    Rien d'autre ne va sur stdout ; les journaux partent sur stderr ;
  * stdin  = une ligne `stop` demande une fin PROPRE de la capture (le
    manifeste est finalisé et la session n'est pas marquée interrompue).
"""
import argparse
import json
import logging
import os
import shutil
import sys
import threading
import time

logging.basicConfig(level=logging.INFO, stream=sys.stderr)
logger = logging.getLogger("record_worker")


def _emit(event, **fields):
    """Une ligne JSON sur stdout, vidée tout de suite : le serveur lit au fil
    de l'eau et l'absence de flush ferait apparaître la capture figée."""
    sys.stdout.write(json.dumps({"event": event, **fields}) + "\n")
    sys.stdout.flush()


def _watch_stdin(stop_event):
    for line in sys.stdin:
        if line.strip() == "stop":
            logger.info("Arrêt demandé par le serveur")
            stop_event.set()
            return


def _capture(args):
    import record_session
    from record_replay import sensor_recording as sr

    seconds = float(args.seconds)
    needed = sr.estimate_bytes(seconds, rgb=record_session.NOMINAL_RGB,
                               depth=record_session.NOMINAL_DEPTH)
    record_session._check_disk(args.dir, needed)

    if args.selftest:
        # Sur un partage réseau, le risque n°1 n'est pas le code mais le débit.
        # Le serveur ne demande cet auto-test qu'une fois par montage.
        probe = os.path.join(args.dir, ".recording-selftest")
        try:
            report = sr.selftest(probe, rgb=record_session.NOMINAL_RGB,
                                 depth=record_session.NOMINAL_DEPTH,
                                 seconds=1.0, crc=record_session.RECORD_CRC)
            if not all(item.get("ok") for item in report.values()):
                raise RuntimeError(
                    "débit du stockage insuffisant pour une capture RGB+ToF fiable")
        finally:
            shutil.rmtree(probe, ignore_errors=True)

    stop_event = threading.Event()
    threading.Thread(target=_watch_stdin, args=(stop_event,), daemon=True).start()

    rgb_params = json.loads(args.rgb_params or "{}")
    tof_params = json.loads(args.tof_params or "{}")

    sources = record_session._open_sources(["rgb", "depth"])
    out = record_session.session_dir(args.dir, args.note)
    started = time.monotonic()
    last_emit = 0.0

    def tick(tracks):
        # Borné à ~4 Hz : au-delà, le serveur rediffuserait plus souvent qu'un
        # opérateur ne peut lire, pour un coût réel côté boucle d'événements.
        nonlocal last_emit
        now = time.monotonic()
        if now - last_emit < 0.25:
            return
        last_emit = now
        _emit("progress",
              elapsedSeconds=min(now - started, seconds),
              durationSeconds=seconds,
              frames={name: track.captured for name, track in tracks.items()},
              dropped={name: track.dropped_queue + track.gaps
                       for name, track in tracks.items()},
              bytes=sum(getattr(track.writer, "bytes_written", 0)
                        for track in tracks.values()),
              freeBytes=shutil.disk_usage(args.dir).free)

    try:
        if rgb_params and hasattr(sources.get("rgb"), "apply_params"):
            sources["rgb"].apply_params(rgb_params)
        if tof_params and hasattr(sources.get("depth"), "apply"):
            sources["depth"].apply(tof_params)
        record_session.record(sources, out, seconds=seconds, note=args.note,
                              preview=True, stop_event=stop_event, on_tick=tick)
    finally:
        for source in sources.values():
            try:
                source.release()
            except Exception:
                logger.exception("Échec de la libération d'une caméra")
    _emit("done", sessionId=os.path.basename(out))


def _verify(args):
    import verify_recording

    report = verify_recording.verify(args.session)
    _emit("done", verdict={
        "status": "error" if report.errors else "warning" if report.warnings else "ok",
        "errors": int(report.errors),
        "warnings": int(report.warnings),
        "checkedIso": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    })


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    capture = sub.add_parser("capture")
    capture.add_argument("--dir", required=True)
    capture.add_argument("--seconds", required=True)
    capture.add_argument("--note", default="")
    capture.add_argument("--rgb-params", dest="rgb_params", default="")
    capture.add_argument("--tof-params", dest="tof_params", default="")
    capture.add_argument("--selftest", action="store_true")
    capture.set_defaults(run=_capture)

    verify = sub.add_parser("verify")
    verify.add_argument("--session", required=True)
    verify.set_defaults(run=_verify)

    args = parser.parse_args(argv)
    try:
        args.run(args)
    except (Exception, SystemExit) as exc:
        # `_check_disk` lève SystemExit ; pour le serveur c'est un échec comme
        # un autre et il doit en recevoir le motif, pas un code de sortie nu.
        logger.exception("Échec du worker")
        _emit("error", message=str(exc) or exc.__class__.__name__)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

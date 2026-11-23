"""Pilotage caméra depuis l'onglet : réconciliation des réglages + rapport de
capacités.

La caméra est détenue par CE process (`mediamtx_publisher.py`), pas par le
serveur web — c'est pourquoi les réglages passent par `/ws/gimbal` (le seul
canal qui traverse la frontière de process) et non par une API HTTP de
`server.py`, qui n'a aucun accès au matériel.

Thread DÉDIÉ, ~10 Hz, qui :
  * réconcilie AU NIVEAU sur `seq` (comme le suivi) : à chaque tick il compare
    le `camera_command` diffusé par le serveur à ce qu'il a déjà appliqué, et
    n'écrit que si ça diffère. Redémarrage du serveur, reconnexion, deux
    onglets qui règlent coup sur coup : tout est gratuit ;
  * publie périodiquement un `camera_state` — l'identité de la caméra et, pour
    chaque réglage, ses bornes/unités/inscriptibilité LUES SUR LE MATÉRIEL. Le
    panneau se construit à partir de ce rapport, il ne suppose rien.

Pourquoi un thread à part, et pas la boucle vidéo (règle cardinale : elle ne
doit jamais attendre) : une écriture GVCP part sur le réseau et peut bloquer
jusqu'au timeout de contrôle si un paquet est perdu. Le faire depuis la boucle
capture → ffmpeg y creuserait un trou de plusieurs centaines de millisecondes.
Pas dans `_read_loop` non plus, pour la même raison : il doit rester collé à
`RetrieveResult`.

Le drapeau `reset` est un BOOLÉEN EXPLICITE sur le fil, jamais « params vide » :
au redémarrage de `server.py` la commande repart à `seq:0, params:{}`, et sans
ce drapeau on réappliquerait les défauts en silence, annulant les réglages de
l'opérateur.

Pas de chien de garde « commande orpheline » ici (contrairement à
`TRACK_ORPHAN_S` côté suivi) : ce garde est juste pour une ROI, faux pour une
exposition — un réglage doit PERSISTER et être réappliqué à la reconnexion.
"""
import logging
import threading
import time

logger = logging.getLogger("camera_link")

APPLY_HZ = 10.0        # cadence de réconciliation
REPORT_S = 0.5         # période du rapport de capacités (~2 Hz, ~1 Ko)


class CameraControlLink:
    def __init__(self, slot, cap, hz=APPLY_HZ, report_s=REPORT_S):
        self._slot = slot
        self._cap = cap
        self._period = 1.0 / float(hz)
        self._report_s = float(report_s)

        self._lock = threading.Lock()
        self._cmd = None           # dernier camera_command reçu du serveur
        self._running = False
        self._thread = None

        self._applied_seq = None   # None = rien appliqué depuis le démarrage
        self._error = None

    # --- appelé par le thread réseau de ServerLink -----------------------

    def on_message(self, data):
        cmd = data.get("camera_command")
        if cmd is None:
            return            # server.py plus ancien : pas de pilotage caméra
        with self._lock:
            self._cmd = cmd

    # --- API appelée par mediamtx_publisher ------------------------------

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="camera-ctl", daemon=True)
        self._thread.start()
        logger.info("Pilotage caméra démarré (%.0f Hz, rapport toutes les %.1fs)",
                    1.0 / self._period, self._report_s)

    def stop(self, timeout=2.0):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                logger.warning("Le thread de pilotage caméra ne s'est pas arrêté à temps")
        logger.info("Pilotage caméra arrêté")

    # --- Thread de pilotage ----------------------------------------------

    def _snapshot_cmd(self):
        with self._lock:
            return dict(self._cmd) if self._cmd else None

    def _loop(self):
        next_report = 0.0
        while self._running:
            cmd = self._snapshot_cmd()
            if cmd is not None:
                seq = cmd.get("seq")
                if seq != self._applied_seq:
                    params = cmd.get("params") or {}
                    reset = bool(cmd.get("reset"))
                    if not params and not reset:
                        # Rien à appliquer (serveur fraîchement démarré sans
                        # réglages mémorisés) : on prend le seq pour ne pas
                        # rejouer ce non-événement à chaque tick.
                        self._applied_seq = seq
                        self._error = None
                    else:
                        try:
                            self._cap.apply_params(params, reset=reset)
                            self._error = None
                            logger.info("Réglages caméra appliqués (seq=%s%s) : %s",
                                        seq, ", reset" if reset else "",
                                        "défauts" if reset else params)
                        except Exception as exc:
                            # On NE réessaie PAS en boucle sur le même seq : une
                            # écriture refusée le restera, et marteler la caméra
                            # à 10 Hz volerait de la bande de contrôle au flux.
                            # L'erreur est remontée à l'onglet telle quelle.
                            self._error = f"{type(exc).__name__}: {exc}"
                            logger.exception("Échec de l'application des réglages caméra (seq=%s)", seq)
                        self._applied_seq = seq

            now = time.monotonic()
            if now >= next_report:
                next_report = now + self._report_s
                try:
                    report = self._cap.describe()
                except Exception as exc:
                    logger.exception("Échec de la lecture des capacités caméra")
                    report = {"device": {}, "nodes": {}, "read_error": f"{type(exc).__name__}: {exc}"}
                self._slot.publish({
                    "cmd": "camera_state",
                    "applied_seq": self._applied_seq,
                    "error": self._error,
                    **report,
                })

            time.sleep(self._period)

"""Transport du suivi serveur : hand-off de frames et thread de suivi.

Sépare la TUYAUTERIE de la VISION (`tracker_server.py`) et du pipeline vidéo
(`mediamtx_publisher.py`, qui ne gagne qu'une douzaine de lignes de câblage).
Voir SUIVI_SERVEUR.md.

Le transport WebSocket lui-même vit dans `server_link.py` (un seul socket vers
`/ws/gimbal`, partagé avec le pilotage caméra) : cette classe ne voit qu'un
`Slot` — `publish()` pour émettre, un callback pour recevoir.

Un seul thread ici, `daemon` : le suivi, qui prend la dernière frame soumise,
la réduit et fait tourner le moteur.

RÈGLE CARDINALE : la boucle de capture (`submit`) ne doit JAMAIS attendre. Pas
de file d'attente (« remplace, ne file pas »), verrou tenu uniquement le temps
d'affecter une référence, copie faite HORS verrou, et abandon pur et simple si
le thread de suivi n'a pas encore consommé la frame précédente.
"""
import logging
import threading
import time

import cv2

from tracking.tracker_server import PROC_W, make_tracker, to_gray

logger = logging.getLogger("tracking_link")

INIT_MAX_TRIES = 40        # ~2 s à 20 Hz avant de déclarer « perdu »
SLOW_RETRY_S = 0.5         # cadence d'amorçage réduite après INIT_MAX_TRIES
TRACK_CMD_MAX_AGE_S = 15.0 # ceinture+bretelles : ROI trop vieille = ignorée
WAIT_TIMEOUT_S = 0.25      # réveil périodique du thread de suivi

_IDLE_WIRE = {"cmd": "track", "mode": None, "status": "idle", "point": None,
              "line": None, "box": None, "angle": 0.0, "score": 0.0}


class TrackingLink:
    def __init__(self, slot, width, height, proc_w=PROC_W, hz=20.0):
        self._slot = slot
        self._width = int(width)
        self._height = int(height)
        self._proc_w = int(proc_w)
        self._period = 1.0 / float(hz)

        self._running = False
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending = None      # dernière frame BGR soumise (copie)
        self._cmd = None          # dernier track_command reçu du serveur
        self._next_due = 0.0

        self._track_thread = None

    # --- appelé par le thread réseau de ServerLink -----------------------

    def on_message(self, data):
        cmd = data.get("track_command")
        if cmd is None:
            return            # server.py plus ancien : pas de suivi serveur
        with self._lock:
            self._cmd = cmd

    # --- API appelée par mediamtx_publisher ------------------------------

    def start(self):
        # OpenCV parallélise ses primitives sur TOUS les cœurs par défaut. Mesuré
        # sur cet Orin NX : le suivi n'y gagne rien en temps de mur (les images de
        # travail sont petites) mais réveille une dizaine de threads et QUADRUPLE
        # le CPU consommé — des cœurs volés à l'encodage x264 logiciel, qui tourne
        # à ~1,6x temps réel et n'en a pas à revendre. Le suivi tient largement son
        # budget (50 ms à 20 Hz) sur un seul cœur : on l'y confine.
        cv2.setNumThreads(1)
        self._running = True
        self._track_thread = threading.Thread(target=self._track_loop,
                                              name="suivi", daemon=True)
        self._track_thread.start()
        logger.info("Suivi serveur démarré (%dx%d → %d px, %.0f Hz)",
                    self._width, self._height, self._proc_w, 1.0 / self._period)

    def submit(self, frame):
        """Propose une frame au suivi. NE BLOQUE JAMAIS, et ne coûte
        strictement rien tant qu'aucune ROI n'est désignée.

        ⚠️ À appeler AVANT `draw_timestamp()` : cette dernière écrit une bande
        de blocs noir/blanc en place dans la frame (lignes 90:118, colonnes
        20:784 — soit lignes 34:44 / colonnes 8:294 en espace de traitement à
        1280x1024). C'est à la fois (a) une usine à faux coins Shi-Tomasi et à
        fausses arêtes horizontales, qui CHANGENT à chaque frame, et (b) une
        écriture concurrente sur le tableau que lirait le thread de suivi.
        Masquer la bande ne réglerait que (a) — d'où la copie.
        """
        if not self._running:
            return
        with self._lock:
            if self._cmd is None or not self._cmd.get("active"):
                return          # pas de ROI désignée → zéro copie, zéro travail
            if self._pending is not None:
                return          # le suivi n'a pas suivi : on abandonne cette frame
        now = time.monotonic()
        if now < self._next_due:
            return              # cadence propre, horloge monotone, indépendante
                                #   du rythme (non borné) de la boucle de capture
        buf = frame.copy()      # ~0,45 ms en 1280x1024 — HORS verrou
        with self._cond:
            self._pending = buf
            self._cond.notify()
        self._next_due = now + self._period

    def stop(self, timeout=2.0):
        self._running = False                 # submit() devient un no-op aussitôt
        self._publish(_IDLE_WIRE)             # dernier message : évite qu'un
                                              #   onglet reste figé sur « verrouillé »
        with self._cond:
            self._cond.notify_all()
        if self._track_thread is not None:
            self._track_thread.join(timeout)
            if self._track_thread.is_alive():
                logger.warning("Le thread de suivi ne s'est pas arrêté à temps")
        logger.info("Suivi serveur arrêté")

    # --- Thread de suivi --------------------------------------------------

    def _take_pending(self):
        with self._cond:
            if self._pending is None:
                self._cond.wait(WAIT_TIMEOUT_S)
            frame, self._pending = self._pending, None
            return frame

    def _snapshot_cmd(self):
        with self._lock:
            return dict(self._cmd) if self._cmd else None

    def _publish(self, wire):
        self._slot.publish(wire)

    def _track_loop(self):
        engine = None
        session_seq = None
        session_stale = False
        fails = 0
        # Compteurs de cadence : la cadence EFFECTIVE du suivi (et donc le
        # nombre de copies de frame par seconde) est la grandeur à surveiller
        # quand on soupçonne le suivi de coûter trop cher — voir SUIVI_SERVEUR.md.
        rate_n = 0
        rate_t0 = time.monotonic()
        while self._running:
            frame = self._take_pending()
            if frame is None:
                continue
            cmd = self._snapshot_cmd()

            # RÉCONCILIATION au niveau (pas détection de front) : à chaque
            # itération on se cale sur la commande courante. C'est ce qui rend
            # gratuits la reconnexion, le redémarrage du serveur et deux onglets
            # qui désignent coup sur coup.
            seq = cmd.get("seq") if cmd else None
            if seq != session_seq:
                session_seq = seq
                engine, fails = None, 0
                # Ceinture+bretelles : une ROI désignée bien avant qu'on soit là
                # ne vaut plus rien (le chien de garde de server.py la relâche de
                # son côté). Décidé UNE fois par session, sinon la commande
                # serait ré-acceptée au tour suivant.
                session_stale = bool(cmd and cmd.get("age_s", 0.0) > TRACK_CMD_MAX_AGE_S)
                if session_stale:
                    logger.warning("Commande de suivi trop ancienne (%.1fs) — ignorée",
                                   cmd.get("age_s", 0.0))
            if cmd is None or not cmd.get("active") or session_stale:
                engine = None
                continue

            try:
                gray, pw, ph = to_gray(frame, self._proc_w)
                if engine is None:
                    engine = make_tracker(cmd.get("mode"))
                    if not engine.init(gray, pw, ph, cmd["box"]):
                        reason = getattr(engine, "init_reason", None)
                        engine = None
                        fails += 1
                        if fails == INIT_MAX_TRIES:
                            kind, found, needed = reason or ("texture", 0, 0)
                            logger.warning(
                                "Amorçage du suivi toujours en échec après %d essais "
                                "(%s : %d/%d points) — cadence réduite",
                                INIT_MAX_TRIES, kind, found, needed)
                            # On dit POURQUOI : sans ça l'opérateur voit
                            # « cible perdue », ce qui est faux — la cible n'a
                            # jamais été accrochée.
                            self._publish({"cmd": "track", "mode": cmd.get("mode"),
                                           "status": "lost", "point": None, "line": None,
                                           "box": None, "angle": 0.0, "score": 0.0,
                                           "reason": kind, "found": found, "needed": needed})
                        if fails >= INIT_MAX_TRIES:
                            time.sleep(SLOW_RETRY_S)
                    # init() consomme la frame de référence : premier update à
                    # la frame suivante (même logique que useTracker.ts).
                    continue
                result = engine.update(gray, pw, ph)
                wire = result.to_wire()
                wire["cmd"] = "track"
                wire["mode"] = cmd.get("mode")
                self._publish(wire)

                rate_n += 1
                elapsed = time.monotonic() - rate_t0
                if elapsed >= 10.0:
                    logger.info("Suivi : %.1f Hz effectifs (consigne %.1f Hz)",
                                rate_n / elapsed, 1.0 / self._period)
                    rate_n, rate_t0 = 0, time.monotonic()
            except Exception:
                logger.exception("Échec dans la boucle de suivi — on continue")
                engine = None

"""Sources de capture REJOUÉES depuis un enregistrement réel.

Remplace les caméras dans les pipelines existants sans toucher au reste :
`RecordedVideoCapture` satisfait le contrat `cv2.VideoCapture` que consomme
`mediamtx_publisher.py`, `RecordedRangeCapture` satisfait celui que
`depth_link.DepthLink` consomme d'une `BlazeCameraCapture`. `depth_link.py`,
`server.py` et tout le frontend tournent **inchangés** — seul l'objet de
capture terminal est échangé. C'est tout l'intérêt : ce qu'on teste au rejeu
est le vrai pipeline, pas une imitation.

Aucun import de pypylon ni de cv2 : un poste de développement sans SDK Basler
fait tourner l'ensemble. C'est ce qui permet à plusieurs personnes de
travailler en parallèle, là où les caméras GigE Vision s'ouvrent en accès
exclusif et n'en servent qu'une à la fois.

## Pourquoi un thread de fond plutôt qu'une source auto-cadencée

`_TestPatternCapture` (`mediamtx_publisher.py`) attend dans son `read()` — « la
source EST l'horloge ». C'est le bon choix pour une mire, et le mauvais ici,
parce qu'il ne reproduit aucun des deux comportements temporels de la
production :

  * `BaslerCameraCapture.read()` rend **la même frame** quand la boucle,
    cadencée par le publisher (`_FramePacer`, à la cadence annoncée à ffmpeg),
    dépasse le capteur. Une source auto-cadencée ne produit jamais de doublon :
    la boucle serait alors cadencée par la source — un autre pipeline que celui
    qu'on veut tester.
  * `DepthLink._tx` déduplique sur `seq` et saute les frames non neuves. Une
    source qui incrémente `seq` à chaque appel (ce que `FixtureRangeCapture`
    fait délibérément, sa scène étant fixe) défait cette garde. Un `seq` avancé
    par un thread l'exerce comme le matériel, y compris le chemin « la caméra
    a calé ».

D'où : thread lecteur, dernière frame sous verrou, `read()`/`read_range()` non
bloquants. Structurellement les mêmes classes que les vraies, moins pypylon.

## Position dérivée de l'horloge murale ABSOLUE

`pos = (now_ms - ancre) * vitesse (mod durée)`, avec la durée lue au manifeste
et globale à la session. Conséquence : deux processus indépendants (le rejeu
RGB dans `mediamtx_publisher.py`, le rejeu profondeur dans
`depth_publisher.py`) restent **verrouillés en phase sans aucune coordination**
— ni IPC, ni fichier partagé, ni barrière de démarrage. Le décalage
RGB↔profondeur enregistré est donc reproduit tel quel.

Le corollaire est aussi précieux : le redémarrage est gratuit et idempotent. Le
repli d'encodeur matériel, `_prime_and_check` qui brûle des frames, un
crash-relance du publisher, un rechargement de navigateur — aucun ne décale la
phase, puisque la position est une fonction pure de l'horloge. Démarrer le
publisher de profondeur 30 s après celui de la vidéo tombe au milieu du clip,
en phase, ce qui est le comportement voulu.

`REPLAY_SPEED != 1.0` casse le verrouillage si les deux processus ne portent
pas la même valeur : c'est un bouton de débogage, pas un réglage de production.
"""
import copy
import logging
import os
import threading
import time

import numpy as np

from record_replay import sensor_recording as sr

logger = logging.getLogger("replay_capture")

REPLAY_DIR = os.environ.get("REPLAY_DIR", "")
REPLAY_LOOP = os.environ.get("REPLAY_LOOP", "1") not in ("0", "false", "")
REPLAY_SPEED = float(os.environ.get("REPLAY_SPEED", "1.0"))
REPLAY_START_MS = float(os.environ.get("REPLAY_START_MS", "0"))
REPLAY_ANCHOR_MS = float(os.environ.get("REPLAY_ANCHOR_MS", "0"))
REPLAY_ACCEPT_PARAMS = os.environ.get("REPLAY_ACCEPT_PARAMS", "") not in ("", "0", "false")

# Suffixe de modèle : le HUD et les journaux doivent dire la vérité sur ce
# qu'ils montrent. Un opérateur qui bouge un curseur d'exposition au rejeu ne
# peut pas changer les pixels, et dix minutes de confusion coûtent plus cher
# que six caractères.
REPLAY_SUFFIX = " (rejeu)"


def position_ms(now_ms, duration_ms, start_ms=0.0, anchor_ms=0.0, speed=1.0, loop=True):
    """Position de lecture, fonction PURE de l'horloge — voir la docstring du
    module pour ce que cette pureté achète."""
    if duration_ms <= 0:
        return 0.0
    pos = float(start_ms) + (float(now_ms) - float(anchor_ms)) * float(speed)
    if loop:
        return pos % duration_ms
    return min(max(pos, 0.0), duration_ms)


def _wall_ms():
    return time.time() * 1000.0


def _replay_report(report, accept_params):
    """`describe()` enregistré, réétiqueté pour le rejeu.

    Les nœuds sont forcés NON inscriptibles par défaut : le panneau s'affiche
    alors avec les vraies bornes, les vraies unités, le vrai `hw_max` — mais
    grisé. C'est honnête, et surtout ça ne peut pas avaler silencieusement
    l'écriture d'un opérateur. `REPLAY_ACCEPT_PARAMS=1` bascule en mode écho,
    qui sert précisément à développer l'UI optimiste et les chemins d'erreur du
    panneau sans matériel.
    """
    if not report:
        return None
    out = copy.deepcopy(report)
    device = out.get("device")
    if isinstance(device, dict) and device.get("model"):
        device["model"] = str(device["model"]) + REPLAY_SUFFIX
    if not accept_params:
        for node in (out.get("nodes") or {}).values():
            if isinstance(node, dict):
                node["writable"] = False
    return out


class _ReplayBase:
    """Ce que les deux sources partagent : l'enregistrement, l'horloge, le
    thread lecteur, et le rapport de capacités."""

    def __init__(self, session_dir, sensor, loop=REPLAY_LOOP, speed=REPLAY_SPEED,
                 start_ms=REPLAY_START_MS, anchor_ms=REPLAY_ANCHOR_MS,
                 accept_params=REPLAY_ACCEPT_PARAMS, clock=None):
        if not session_dir:
            raise SystemExit("REPLAY_DIR n'est pas défini — aucun enregistrement à rejouer")
        self.recording = (session_dir if isinstance(session_dir, sr.Recording)
                          else sr.Recording.load(session_dir))
        self._sensor = sensor
        info = self.recording.sensor(sensor)
        if not info:
            raise SystemExit("L'enregistrement %s ne contient pas de capteur %r"
                             % (self.recording.dir, sensor))
        self.info = info
        self.index = self.recording.index(sensor)
        if self.index.frames == 0:
            raise SystemExit("Capteur %r sans aucune frame dans %s"
                             % (sensor, self.recording.dir))
        # La durée est celle de la SESSION, pas de ce capteur : c'est la
        # prémisse du verrouillage de phase entre les deux processus.
        self.duration_ms = self.recording.duration_ms or self.index.last_t_rel_ms
        self._loop = bool(loop)
        self._speed = float(speed)
        self._start_ms = float(start_ms)
        self._anchor_ms = float(anchor_ms)
        self._accept_params = bool(accept_params)
        self._clock = clock or _wall_ms

        state = self.recording.state(sensor) or {}
        self._report = _replay_report(state.get("report"), self._accept_params)
        self.param_rev = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self.frame_count = 0
        # DEUX notions distinctes, à ne pas confondre :
        #   * `_published_index` = la frame que `read()`/`read_range()` rendent
        #     VRAIMENT. Posée sous le verrou, après publication, et jamais
        #     avant : c'est ce que `current_index` expose et ce qu'attend
        #     `_wait_for_published`.
        #   * `_decoded_index` (chemin vidéo seulement) = la position du
        #     décodeur ffmpeg, qui avance pendant qu'on saute des frames et
        #     précède donc la publication.
        # Les avoir fusionnées faisait annoncer une frame que l'appelant ne
        # pouvait pas encore lire.
        self._published_index = -1
        self._decoded_index = -1

    # --- ordonnancement -----------------------------------------------------

    def position_ms(self, now_ms=None):
        return position_ms(now_ms if now_ms is not None else self._clock(),
                           self.duration_ms, self._start_ms, self._anchor_ms,
                           self._speed, self._loop)

    def frame_index(self, now_ms=None):
        """Index de la frame due maintenant — pur, donc directement testable et
        identique dans deux processus qui partagent la même horloge."""
        return self.index.frame_at(self.position_ms(now_ms))

    @property
    def current_index(self):
        """Index de la frame actuellement publiée, ou -1 avant la première.

        Sert à observer l'ordonnanceur de l'extérieur — c'est ce dont les tests
        se servent pour piloter une horloge injectée sans dormir à l'aveugle.
        """
        return self._published_index

    def _rebased_ts_ms(self, i, now_ms, pos_ms):
        """Horodatage à ANNONCER pour la frame `i` : une vraie heure murale
        courante.

        `DepthLink` le met dans l'en-tête de chaque frame, `depthFrame.ts` le
        décode et `useLatencyTelemetry` en calcule une latence contre `/time`.
        Émettre l'époque d'ORIGINE afficherait au navigateur une latence de
        plusieurs mois — le calcul resterait « correct » et l'affichage
        absurde, donc le rebasage n'est pas cosmétique.
        """
        return now_ms - pos_ms + float(self.index.t_rel_ms[i])

    def _wait_for_published(self, timeout=5.0):
        """Attend que le thread ait publié sa première frame.

        `BlazeCameraCapture.__init__` fait de même et LÈVE si rien n'arrive :
        un appelant qui lit juste après la construction doit obtenir une mesure,
        pas `None`. `DepthLink` tolère `None` (il saute le tour), mais s'en
        remettre à cette tolérance ferait du rejeu une source subtilement
        différente de la vraie — et le premier consommateur qui lit
        immédiatement s'en apercevrait de la pire façon.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._published_index >= 0:
                return True
            time.sleep(0.005)
        logger.warning("Aucune frame rejouée après %.1f s (%s)", timeout, self._sensor)
        return False

    def _poll_period(self):
        # ~4× la cadence enregistrée : assez fin pour ne pas ajouter de gigue
        # visible, assez grossier pour ne pas tourner à vide. Bornes larges
        # pour rester sain sur un enregistrement d'une frame par seconde comme
        # sur un de 200 Hz.
        fps = self.index.measured_fps() or 20.0
        return min(max(1.0 / (4.0 * fps), 0.001), 0.05)

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._read_loop,
                                        name="rejeu-" + self._sensor, daemon=True)
        self._thread.start()

    def _read_loop(self):
        raise NotImplementedError

    # --- capacités ----------------------------------------------------------

    def describe(self):
        return self._report

    def _echo_params(self, params):
        """Mode écho : ne mute que les VALEURS RAPPORTÉES, jamais les pixels.

        Réservé à `REPLAY_ACCEPT_PARAMS=1`. Sans ce mode, accepter une écriture
        serait un mensonge ; avec, c'est un banc d'essai explicite pour le
        panneau.
        """
        if not self._accept_params or not self._report:
            logger.info("Réglages ignorés (rejeu, lecture seule) : %s", params)
            return
        nodes = self._report.get("nodes") or {}
        for key, value in (params or {}).items():
            if key in nodes and isinstance(nodes[key], dict):
                nodes[key]["value"] = value
        self.param_rev += 1
        logger.info("Réglages ÉCHOÉS (rejeu, aucun effet sur les pixels, rev=%d) : %s",
                    self.param_rev, params)

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            if self._thread.is_alive():
                logger.warning("Le thread de rejeu %s ne s'est pas arrêté à temps",
                               self._sensor)
            self._thread = None

    release = stop


class RecordedRangeCapture(_ReplayBase):
    """Contrat de `BlazeCameraCapture` : `read_range()` + `.intrinsics`.

    Les frames viennent d'un `memmap` — zéro copie, zéro décodage — donc
    boucler et se positionner ne coûtent rien.

    `intrinsics["serial"]` est conservé TEL QU'ENREGISTRÉ, et c'est porteur :
    `server.py` le compare au numéro de série de la blaze dans l'étalonnage
    pour décider `fusion.status`, et un rejeu qui déclencherait `mismatch`
    n'aurait aucun intérêt (`depth_replay.py` le documente déjà pour son propre
    cas). Ici c'est gratuit, le numéro est au manifeste.
    """

    def __init__(self, session_dir=None, **kwargs):
        super().__init__(session_dir or REPLAY_DIR, "depth", **kwargs)
        self._frames = self.recording.range_frames("depth")
        state = self.recording.state("depth") or {}
        intr = dict(state.get("intrinsics") or {})
        if not intr:
            # Repli sur le manifeste : un enregistrement sans état reste
            # rejouable, `pack_frame` a juste besoin de dimensions et d'échelle.
            intr = {"width": self.info["width"], "height": self.info["height"],
                    "scale_mm": 0.15259, "invalid_raw": 0,
                    "fx": 0.0, "near_mm": 0.0, "far_mm": 10000.0}
            logger.warning("Aucun state_depth.json — intrinsèques de repli")
        if intr.get("model"):
            intr["model"] = str(intr["model"]) + REPLAY_SUFFIX
        self.intrinsics = intr
        self._latest_range = None
        self._latest_range_seq = 0
        self._latest_range_ts_ms = 0.0
        self._decoded_index = -1
        logger.info("Rejeu profondeur : %s — %d frames, %.1f s, %.1f fps, "
                    "%dx%d, serial=%s",
                    os.path.basename(self.recording.dir), self.index.frames,
                    self.duration_ms / 1000.0, self.index.measured_fps(),
                    self.intrinsics.get("width"), self.intrinsics.get("height"),
                    self.intrinsics.get("serial"))
        self.start()
        self._wait_for_published()

    def _read_loop(self):
        period = self._poll_period()
        while self._running:
            now_ms = self._clock()
            pos = self.position_ms(now_ms)
            i = self.index.frame_at(pos)
            if i >= 0 and i != self._published_index:
                # Une LIGNE fraîche du memmap à chaque frame : le tableau
                # publié n'est jamais muté ensuite, ce qui est exactement le
                # contrat sans-copie de `BlazeCameraCapture.read_range`.
                frame = self._frames[i]
                with self._lock:
                    self._latest_range = frame
                    self._latest_range_seq += 1
                    self._latest_range_ts_ms = self._rebased_ts_ms(i, now_ms, pos)
                    # APRÈS la publication, et sous le verrou : `current_index`
                    # doit signifier « cette frame est visible ». Posé avant, il
                    # annonçait une frame que `read_range()` ne rendait pas
                    # encore — un observateur pouvait alors lire la précédente.
                    self._published_index = i
                self.frame_count += 1
            time.sleep(period)

    def read_range(self):
        """`(seq, raw_uint16 | None, ts_ms)` — contrat de
        `BlazeCameraCapture.read_range`, unités `intrinsics["scale_mm"]`."""
        with self._lock:
            return self._latest_range_seq, self._latest_range, self._latest_range_ts_ms

    def apply(self, params):
        """Contrat de `BlazeCameraCapture.apply` — voir `_echo_params`."""
        self._echo_params(params)


class RecordedVideoCapture(_ReplayBase):
    """Contrat de `cv2.VideoCapture`/`BaslerCameraCapture` : `read()` +
    `release()`, plus `apply_params()`/`describe()` pour que le panneau caméra
    reste vivant.

    Le décodage FFV1 est SÉQUENTIEL (voir `sensor_recording.VideoReader`) :
    avancer d'une frame coûte une frame décodée, revenir en arrière ou boucler
    relance le sous-processus ffmpeg avec `-ss`. En mode `raw` (repli
    d'enregistrement quand FFV1 ne suit pas) l'accès est direct par memmap.
    """

    def __init__(self, session_dir=None, ffmpeg_bin=None, **kwargs):
        super().__init__(session_dir or REPLAY_DIR, "rgb", **kwargs)
        self._width = int(self.info["width"])
        self._height = int(self.info["height"])
        self._fps = float(self.info.get("fps_nominal")
                          or self.info.get("fps_measured") or 30.0)
        self._random_access = self.info.get("codec") == "raw"
        if self._random_access:
            self._frames = self.recording.raw_video_frames("rgb")
            self._reader = None
        else:
            self._frames = None
            self._reader = self.recording.video_reader("rgb", ffmpeg_bin=ffmpeg_bin)
        # Lecteur de SECOURS, déjà lancé au début du fichier, préparé pendant la
        # dernière seconde du flux quand le rejeu boucle (voir `_decode_up_to`).
        self._ffmpeg_bin = ffmpeg_bin
        self._spare = None
        self._latest_frame = None
        self._decoded_index = -1
        self._fps_measured = 0.0
        self._fps_n = 0
        self._fps_t0 = time.monotonic()
        logger.info("Rejeu vidéo : %s — %d frames, %.1f s, %dx%d @ %.1f fps (%s)",
                    os.path.basename(self.recording.dir), self.index.frames,
                    self.duration_ms / 1000.0, self._width, self._height, self._fps,
                    self.info.get("codec"))
        self.start()
        self._wait_for_published()

    # --- accesseurs attendus par mediamtx_publisher -------------------------

    @property
    def width(self):
        return self._width

    @property
    def height(self):
        return self._height

    @property
    def fps(self):
        """Cadence ENREGISTRÉE. `mediamtx_publisher` doit l'annoncer à ffmpeg
        plutôt que `WEBRTC_CAMERA_FPS` : un écart ferait jouer le flux à la
        mauvaise vitesse, sans qu'aucune erreur ne le signale."""
        return self._fps

    @property
    def fps_measured(self):
        return self._fps_measured

    def _read_loop(self):
        period = self._poll_period()
        while self._running:
            now_ms = self._clock()
            pos = self.position_ms(now_ms)
            target = self.index.frame_at(pos)
            if target < 0 or target == self._published_index:
                time.sleep(period)
                continue
            frame = (self._frames[target] if self._random_access
                     else self._decode_up_to(target))
            if frame is not None:
                with self._lock:
                    self._latest_frame = frame
                    # Sous le verrou et APRÈS la publication — voir
                    # `_published_index` dans `_ReplayBase.__init__` : le
                    # décodeur, lui, a déjà avancé.
                    self._published_index = target
                self.frame_count += 1
                self._count_frame()
            time.sleep(period)

    def _decode_up_to(self, target):
        """Décode jusqu'à `target` inclus. Un `target` inférieur à la position
        courante signifie un bouclage (ou un `REPLAY_START_MS` en arrière) : on
        relance ffmpeg avec `-ss`, exact grâce au tout-intra.

        Sauf au BOUCLAGE, où l'on bascule sur le lecteur de secours : relancer
        ffmpeg coûte ~300 ms mesurées sous Windows (processus + ouverture du
        conteneur), soit un gel visible de la vidéo à CHAQUE tour — toutes les
        6 s sur les sessions synthétiques. Le secours est lancé une seconde
        avant la fin, pendant que le flux se lit encore : au bouclage, sa
        première image est déjà prête."""
        if target < self._decoded_index:
            if self._spare is not None and target < self._fps:
                self._swap_to_spare()
            else:
                self._reader.restart(target)
                self._decoded_index = target - 1
        elif self._decoded_index < 0 and target > 0:
            # Position de départ arbitraire (ancre murale, `REPLAY_START_MS`) :
            # sauter directement plutôt que décoder tout ce qui précède.
            self._reader.restart(target)
            self._decoded_index = target - 1
        frame = None
        while self._decoded_index < target:
            frame = self._reader.read()
            if frame is None:
                # Fin de flux atteinte avant l'index attendu (fichier tronqué,
                # ou l'index compte plus de frames que le conteneur) : on
                # repart du début plutôt que de figer l'image.
                if self._spare is not None:
                    self._swap_to_spare()
                else:
                    self._reader.restart(0)
                    self._decoded_index = -1
                return None
            self._decoded_index += 1
        if (self._loop and self._spare is None
                and target >= self.index.frames - self._fps):
            self._spare = self.recording.video_reader("rgb", ffmpeg_bin=self._ffmpeg_bin)
        return frame

    def _swap_to_spare(self):
        """Remplace le lecteur courant par le secours, positionné au début."""
        self._reader.close()
        self._reader, self._spare = self._spare, None
        self._decoded_index = -1

    def _count_frame(self):
        self._fps_n += 1
        elapsed = time.monotonic() - self._fps_t0
        if elapsed >= 2.0:
            self._fps_measured = self._fps_n / elapsed
            self._fps_n, self._fps_t0 = 0, time.monotonic()

    def read(self):
        """Même contrat que `cv2.VideoCapture.read()` : `(ok, frame_bgr)`.

        NE BLOQUE JAMAIS et rend une COPIE de la dernière frame, même identique
        à celle du tour précédent — voir la docstring du module : la boucle
        appelante est cadencée par le publisher (`_FramePacer`), pas par la
        source, comme avec une vraie caméra.
        """
        with self._lock:
            if self._latest_frame is None:
                return False, None
            return True, np.array(self._latest_frame, copy=True)

    def apply_params(self, params, reset=False):
        """Contrat de `BaslerCameraCapture.apply_params` — voir `_echo_params`."""
        if reset:
            logger.info("Réinitialisation ignorée (rejeu)")
            return
        self._echo_params(params)

    def stop(self):
        super().stop()
        if self._reader is not None:
            self._reader.close()
            self._reader = None
        if self._spare is not None:
            self._spare.close()
            self._spare = None

    release = stop

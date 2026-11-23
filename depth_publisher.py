"""Publie le nuage de points de la caméra ToF Basler blaze vers `/ws/depth`.

Troisième process de la pile, à côté de `mediamtx` et `mediamtx_publisher.py`
(voir START.md). Il DÉTIENT la caméra blaze et pousse ses mesures brutes en
binaire vers `server.py`, qui les relaie aux onglets.

⚠️ **Mutuellement exclusif avec `WEBRTC_CAMERA_BACKEND=blaze` sur
`mediamtx_publisher.py`.** Les caméras GigE Vision s'ouvrent en accès
exclusif : deux process ne peuvent pas détenir la blaze en même temps, le
second échoue à l'ouverture. Les deux usages sont d'ailleurs distincts —
`mediamtx_publisher.py` en fait une IMAGE (carte de profondeur colorisée,
encodée H.264), ce script en fait des NOMBRES (millimètres, nuage 3D). La
caméra RGB acA1300-75gc, elle, est un device séparé : le publisher vidéo
normal continue de tourner en parallèle sans conflit.

Pourquoi pas un mode de `mediamtx_publisher.py` : son `main()` est structuré
« une caméra → un pipe ffmpeg → un chemin RTSP », et un mode profondeur y
rendrait `_start_publisher_ffmpeg`/`_actual_dimensions`/`draw_timestamp`
conditionnels sans rien gagner. Deux scripts distincts rendent en prime le
conflit d'exclusivité ci-dessus visible dans un `pgrep`, là où un drapeau
caché en ferait un mystère à l'exécution.

Pourquoi PAS MediaMTX pour ce flux : MediaMTX ne transporte que des codecs
audio/vidéo. Faire passer la profondeur par H.264 (8 bits, avec perte,
sous-échantillonnage chroma) détruit les millimètres — c'est irrécupérable à
la sortie. MediaMTX reste le transport des images ; le nuage métrique a son
propre canal binaire.
"""
import logging
import os
import time

from links.depth_link import DEFAULT_DENSITY, DENSITIES, DepthLink

# `blaze_camera` est importé dans `_open_capture()` : il tire pypylon, donc les
# backends sans matériel (`recording`, `fixture`) échoueraient à l'import sur un
# poste sans SDK Basler — le poste même sur lequel ils doivent servir.

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("depth_publisher")

# Le port suit WEBRTC_PORT s'il est dans l'environnement — même raison que dans
# `mediamtx_publisher.py` : les process sont lancés depuis le même shell en
# pratique, et START.md documente un déploiement sur 8080.
DEPTH_WS_URL = os.environ.get(
    "DEPTH_WS_URL",
    f"ws://localhost:{os.environ.get('WEBRTC_PORT', '8080')}/ws/depth")
# Socket de CONTRÔLE (capture/rejeu), distinct de celui de la profondeur.
# Déclaré explicitement plutôt que dérivé de DEPTH_WS_URL par substitution de
# chaîne : une URL personnalisée produirait sinon une adresse fausse, sans
# aucun message d'erreur.
GIMBAL_WS_URL = os.environ.get(
    "DEPTH_GIMBAL_WS_URL",
    f"ws://localhost:{os.environ.get('WEBRTC_PORT', '8080')}/ws/gimbal")
# Racine des enregistrements — DOIT correspondre au RECORD_DIR de server.py.
# Le serveur n'envoie qu'un identifiant de session : son chemin absolu ne
# regarde pas les navigateurs, qui reçoivent eux aussi le broadcast gimbal.
RECORD_DIR = os.environ.get(
    "RECORD_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings"))
BLAZE_SERIAL = os.environ.get("WEBRTC_BLAZE_SERIAL") or None
# Densité de DÉPART seulement : l'opérateur la change ensuite depuis le HUD,
# et le serveur en est la source de vérité partagée (voir DepthLink._rx).
DEPTH_DENSITY = os.environ.get("DEPTH_DENSITY", DEFAULT_DENSITY)
# 20 Hz = cadence native de la blaze-101. Monter plus haut ne créerait que des
# tours de boucle sans frame neuve (voir DepthLink._tx, garde sur `seq`).
DEPTH_HZ = float(os.environ.get("DEPTH_HZ", "20"))
STATS_EVERY_S = float(os.environ.get("DEPTH_STATS_EVERY_S", "30"))
# Source des mesures. `blaze` (défaut) = production inchangée. `recording` =
# rejeu d'un enregistrement RÉEL (REPLAY_DIR, voir replay_capture.py).
# `fixture` = plan synthétique reconstruit par solvePnP (voir depth_replay.py).
#
# Les trois passent par le MÊME `DepthLink`, donc le même protocole, le même
# `server.py` et le même frontend : seule la source des nombres change.
#
# Les deux rejeux ne répondent pas à la même question et coexistent donc :
# l'enregistrement dit « le système se comporte-t-il comme sur du réel ? », la
# fixture dit « le recalage est-il mathématiquement juste ? » — et pour cette
# seconde question un plan PROUVABLE est une meilleure preuve que n'importe
# quel enregistrement.
DEPTH_BACKEND = os.environ.get("DEPTH_BACKEND", "blaze")


def _open_capture(backend=None, replay_dir=None, replay_anchor_ms=0.0):
    backend = backend or DEPTH_BACKEND
    if backend == "recording":
        from record_replay.replay_capture import RecordedRangeCapture
        logger.info("Source profondeur : REJEU d'un enregistrement")
        return RecordedRangeCapture(replay_dir, anchor_ms=replay_anchor_ms)
    if backend == "fixture":
        from record_replay.depth_replay import FIXTURE_DIR, FIXTURE_PAIR, BACKDROP_MM, FixtureRangeCapture
        logger.info("Source profondeur : plan synthétique (fixture)")
        return FixtureRangeCapture(FIXTURE_DIR, FIXTURE_PAIR, BACKDROP_MM)
    from cameras.blaze_camera import BlazeCameraCapture
    logger.info("Ouverture de la caméra blaze%s",
                f" — serial={BLAZE_SERIAL}" if BLAZE_SERIAL else "")
    # colorize=False : ce process ne veut que des nombres, inutile de payer un
    # applyColorMap sur 640×480 à 20 fps pour une image que personne ne lira.
    return BlazeCameraCapture(serial_number=BLAZE_SERIAL, colorize=False)


# --- Assistant d'étalonnage ---------------------------------------------------
#
# Le mode étalonnage vit DANS ce process, et non dans un troisième : les caméras
# GigE s'ouvrent en accès EXCLUSIF (CALIBRATION.md §1.3), donc un
# `calib_publisher.py` séparé devrait arracher la blaze à celui-ci. Il vit donc
# ici, où la caméra est déjà ouverte, et se contente de basculer son composant.
#
# Ce que ça coûte, et qu'il faut afficher plutôt que subir : pendant une session
# d'étalonnage la blaze diffuse Intensity à la place de Range, donc LE FLUX DE
# PROFONDEUR EST SUSPENDU. `read_range()` rend alors `None` et `DepthLink._tx`
# n'émet rien — sans une seule branche nouvelle dans `depth_link.py`.
CALIB_ENABLED = os.environ.get("CALIB_ENABLED", "1") not in ("0", "", "false", "False")
CALIB_WS_URL = os.environ.get(
    "CALIB_WS_URL", DEPTH_WS_URL.replace("/ws/depth", "/ws/calib"))


class BlazeCalibSource:
    """Adapte une `BlazeCameraCapture` au protocole de `calib_link`.

    N'OUVRE PAS la caméra : elle enveloppe celle que `main()` détient déjà.
    Ouvrir une seconde fois échouerait de toute façon — c'est l'exclusivité GigE
    qui a dicté toute cette architecture.
    """

    def __init__(self, capture):
        self._capture = capture

    def describe_device(self):
        intrinsics = getattr(self._capture, "intrinsics", None) or {}
        return {"role": "calib_depth", "source": "live",
                "serial": intrinsics.get("serial"),
                "model": intrinsics.get("model"),
                "width": intrinsics.get("width"),
                "height": intrinsics.get("height")}

    def read_gray_stamped(self):
        read = getattr(self._capture, "read_intensity", None)
        if read is None:
            # Le mode étalonnage a été refusé à l'entrée ; on ne devrait pas
            # arriver ici. Rendre None plutôt que lever garde la session
            # affichable, avec son message, au lieu de tuer le lien.
            return 0, None, 0.0
        return read()

    def enter_calibration_mode(self):
        enter = getattr(self._capture, "enter_calibration_mode", None)
        if enter is None:
            # Étape H non disponible sur cette capture : le wizard l'affiche en
            # `intensity_unsupported` plutôt que de laisser l'opérateur attendre
            # des aperçus qui ne viendront jamais. Détecter la mire dans `Range`
            # est impossible — une feuille plane n'a aucun contraste de
            # profondeur —, donc sans Intensity il n'y a rien à faire.
            raise RuntimeError("intensity_unsupported")
        return enter()

    def exit_calibration_mode(self):
        leave = getattr(self._capture, "exit_calibration_mode", None)
        return leave() if leave is not None else None


def _open_calib_source(cap, backend=None):
    """Source d'étalonnage assortie au backend de profondeur.

    Les backends sans matériel rejouent les paires versionnées : c'est ce qui
    rend l'assistant démontrable de bout en bout sur un poste sans Jetson, par
    le MÊME code de capture que sur la carte.
    """
    if (backend or DEPTH_BACKEND) in ("fixture", "recording"):
        from calib.calib_replay import FixtureCalibSource
        logger.info("Source d'étalonnage : paires versionnées (fixture)")
        return FixtureCalibSource("calib_depth")
    return BlazeCalibSource(cap)


def _desired(command):
    """Mode VOULU par le serveur, sous la forme `(backend, session)`.

    `direct` ne veut pas dire « caméra » : il veut dire « reviens à ton backend
    de DÉMARRAGE », lequel est lui-même un rejeu dans la pile sans matériel
    (REJEU_WINDOWS.md, `start_replay.ps1`). Comparer des couples plutôt que de
    tester l'action seule est ce qui évite de prendre ce rejeu de démarrage
    pour un rejeu commandé — la confusion démontait puis remontait le pipeline
    en boucle, sans jamais émettre une frame.
    """
    if command.get("action") == "replay":
        return "recording", str(command.get("session") or "")
    return DEPTH_BACKEND, None


def main():
    # Socket de contrôle indépendant : il reste vivant quand le pipeline et la
    # caméra sont démontés pour laisser l'enregistreur les ouvrir exclusivement.
    from links.server_link import ServerLink
    from record_replay.publisher_recording_control import PublisherRecordingControl

    control_link = ServerLink(GIMBAL_WS_URL)
    slot = control_link.register("recording_depth", hello={
        "bootMode": DEPTH_BACKEND, "state": "direct",
    })
    control = PublisherRecordingControl(slot, "recording_depth", DEPTH_BACKEND)
    slot.bind(control.on_message)
    control_link.start()

    mode, replay_session, replay_anchor = DEPTH_BACKEND, None, 0.0
    try:
        while True:
            command = control.command()
            if command.get("action") == "suspend":
                control.ack("suspended", mode=mode, seq=command.get("seq"))
                while command.get("action") == "suspend":
                    command = control.wait(0.2)
                    control.refresh()

            mode, replay_session = _desired(command)
            replay_anchor = float(command.get("anchorMs") or 0) if replay_session else 0.0
            # Le serveur ne transmet qu'un identifiant ; le chemin est résolu
            # ici, sous le RECORD_DIR de CE process. Sans session commandée, le
            # backend de démarrage garde sa propre source (REPLAY_DIR).
            replay_dir = os.path.join(RECORD_DIR, replay_session) if replay_session else None

            cap = link = calib = None
            try:
                cap = _open_capture(mode, replay_dir, replay_anchor)
                link = DepthLink(DEPTH_WS_URL, cap, density=DEPTH_DENSITY, hz=DEPTH_HZ)
                link.start()
                if CALIB_ENABLED:
                    try:
                        from links.calib_link import CalibLink
                        calib = CalibLink(CALIB_WS_URL, "calib_depth",
                                          _open_calib_source(cap, mode))
                        calib.start()
                    except Exception:
                        logger.exception("Lien d'étalonnage indisponible — profondeur inchangée")
                # « replay » désigne un rejeu COMMANDÉ. Un publisher démarré
                # sur un backend de rejeu est, lui, dans son état normal : il
                # doit donc répondre « direct », sinon le serveur attendrait
                # indéfiniment une transition déjà acquise.
                control.ack("replay" if replay_session else "direct",
                            mode=mode, session=replay_session)
                last_refresh = time.monotonic()
                while True:
                    time.sleep(0.2)
                    now = time.monotonic()
                    if now - last_refresh >= 2.0:
                        # Republie l'accusé : c'est ce qui répare l'état vu par
                        # le serveur après une reconnexion du socket.
                        last_refresh = now
                        control.refresh()
                    next_command = control.command()
                    if (next_command.get("action") == "suspend"
                            or _desired(next_command) != (mode, replay_session)):
                        break
            except Exception as exc:
                logger.exception("Pipeline profondeur indisponible")
                control.ack("error", mode=mode, session=replay_session, error=exc)
                time.sleep(1.0)
            finally:
                if calib is not None:
                    calib.stop()
                if link is not None:
                    link.stop()
                if cap is not None:
                    cap.release()
    except KeyboardInterrupt:
        logger.info("Arrêt demandé")
    finally:
        control_link.stop()


if __name__ == "__main__":
    main()

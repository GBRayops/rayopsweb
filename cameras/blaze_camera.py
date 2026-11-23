"""Capture caméra Basler blaze (ToF/GigE Vision, cible : blaze-101) via
pypylon.

Utilisée par `mediamtx_publisher.py` (flux vidéo de la carte de profondeur
colorée) et par `depth_publisher.py` (nuage de points métrique). Contrairement
à la acA1300-75gc (image classique, un seul « plan » par frame), la blaze
livre ses données en
**GenDC** (Generic Data Container) : une frame contient plusieurs
« composants » indépendants — `Range` (profondeur), `Intensity`
(réflectance IR) et `Confidence` (fiabilité de la mesure) — chacun avec son
propre `PixelType`/dimensions. `GrabResult.GetArray()` (utilisé par
`basler_camera.py`) échoue sur ce type de payload (`ValueError: Pixel format
currently not supported`) : il faut passer par `GrabResult.GetDataContainer()`
puis `PylonDataContainer.GetDataComponentByType(...)` pour extraire un
composant précis — API confirmée par introspection directe sur le matériel
réel (blaze-101, série 25579706), pas depuis la documentation.

Cette classe n'expose que **Range** (voir plus bas pour les deux vues qu'elle
en donne). Le recalage RGB↔profondeur — superposer le nuage aux objets
réellement filmés par la acA1300-75gc — reste un travail distinct (voir
ROADMAP.md, Épic 3) : les deux caméras n'ont pas d'extrinsèque commune.

Vérifié sur le Jetson réel : la caméra énumère (`blaze-101`, GenTL producer
dédié `GenTL_Producer_for_Basler_blaze_101_cameras` — distinct du GigE
générique utilisé par la acA1300-75gc), résolution native 640×480, composant
Range confirmé en `Mono16` (0 = aucune mesure valide).

**Les valeurs Mono16 ne sont PAS des millimètres** — contrairement à ce que
cette docstring affirmait, et à ce que `_colorize_range` supposait. Ce sont des
unités brutes à l'échelle `Scan3dCoordinateScale` (0,15259 = 10000/65535 :
pleine échelle uint16 sur 10 m). Établi par comparaison pixel à pixel d'une
frame `Mono16` et d'une frame `Coord3D_ABC32f` de la même scène : le rapport
brut/Z est CONSTANT sur tout le champ (6,58 / 6,57 / 6,68 aux coins et au
centre ≈ 1/0,15259), alors que le rapport brut/distance-radiale, lui, varie
avec l'angle (5,26 / 6,55 / 5,36). Deux conséquences :

- `Z_mm = brut × Scan3dCoordinateScale` ;
- `Range` est déjà la profondeur sur l'AXE OPTIQUE, pas la distance radiale —
  la déprojection est le pinhole simple, sans correction en 1/‖rayon‖.

Cette classe expose deux vues du même flux : `read()` rend la carte de
profondeur colorée BGR (usage « stream vidéo », voir `mediamtx_publisher.py`)
et `read_range()` rend le tableau BRUT + `intrinsics`, pour un consommateur
métrique (voir `depth_publisher.py`). Intensity/Confidence restent désactivés
à la source (ComponentEnable=False) pour ne pas gaspiller de bande passante
GigE sur des composants inutilisés ici.
"""
import logging
import threading
import time

import cv2
import numpy as np
from pypylon import pylon

logger = logging.getLogger("blaze_camera")

# `ComponentType_Intensity` n'est pas garanti présent sur toutes les versions de
# pypylon. On le résout une fois, sans faire échouer l'import : une blaze sans
# intensité doit rester utilisable pour la profondeur, qui est la mission.
_INTENSITY_TYPE = getattr(pylon, "ComponentType_Intensity", None)

# Réglages ToF exposés à l'opérateur. Liste BLANCHE, même prudence que pour la
# caméra RGB (`basler_camera.py`) : la blaze expose des dizaines de nœuds, dont
# beaucoup cassent l'acquisition si on y touche à l'aveugle.
#
# Mesuré sur la scène réelle (intérieur ensoleillé, 0,1-1,6 m) — ce qui compte
# vraiment pour la couverture en points valides :
#   * `exposure_time` : à 1000 us (le maximum) les surfaces proches et claires
#     saturent. Descendre à 250 us fait passer la couverture de 28 % à 40 %.
#   * `outlier_removal` + `ambiguity_filter` : les couper fait passer de 28 %
#     à 44 %, au prix de points moins fiables.
#   * `operating_mode` et `confidence_threshold`, eux, ne changent quasiment
#     rien (28,1 % contre 28,0 %) — contrairement à ce qu'on pourrait croire.
_TOF_NODES = {
    "operating_mode": ("OperatingMode", "enum", None),
    "exposure_time": ("ExposureTime", "float", "us"),
    "confidence_threshold": ("ConfidenceThreshold", "int", None),
    "depth_min": ("DepthMin", "int", "mm"),
    "depth_max": ("DepthMax", "int", "mm"),
    "outlier_removal": ("OutlierRemoval", "bool", None),
    "spatial_filter": ("SpatialFilter", "bool", None),
    "temporal_filter": ("TemporalFilter", "bool", None),
    "ambiguity_filter": ("AmbiguityFilter", "bool", None),
}

_GRAB_TIMEOUT_MS = 1000
_WARMUP_TIMEOUT_S = 3.0
DEFAULT_MAX_RANGE_MM = 10000  # portée d'affichage (colorisation) ; pas une limite matérielle


def configure_components(camera, components, pixel_format="Mono16"):
    """Active exactement `components` sur la blaze, et RIEN d'autre.

    Extrait de `_configure` sans changement de comportement, pour deux raisons :
    le mode étalonnage doit pouvoir rebasculer les composants à chaud, et cette
    séquence est la seule partie de l'ouverture caméra qui se teste sans
    matériel (un faux nodemap suffit).

    **Le sélecteur revient TOUJOURS sur "Range" en sortie**, sur tous les
    chemins. Ce n'est pas de l'hygiène : les nœuds `Scan3d*` sont INDEXÉS par le
    composant sélectionné, donc un sélecteur laissé sur Intensity ferait lire
    `_read_intrinsics` sur le mauvais composant — et les intrinsèques diffusées
    dans chaque frame de profondeur deviendraient silencieusement fausses. Le
    nuage se déformerait sans qu'aucune erreur n'apparaisse nulle part.

    Le `PixelFormat` est posé APRÈS la sélection, parce qu'il est lui aussi
    indexé par le composant.
    """
    wanted = tuple(components)
    try:
        for comp in camera.ComponentSelector.Symbolics:
            camera.ComponentSelector.SetValue(comp)
            camera.ComponentEnable.SetValue(comp in wanted)
            if comp in wanted and pixel_format in camera.PixelFormat.Symbolics:
                camera.PixelFormat.SetValue(pixel_format)
    finally:
        camera.ComponentSelector.SetValue("Range")


class BlazeCameraCapture:
    """Capture une caméra Basler blaze (ToF GigE Vision) et expose son
    composant Range, soit en image BGR colorée avec la même interface `read()`
    que `cv2.VideoCapture`/`BaslerCameraCapture`, soit en tableau brut via
    `read_range()` (voir la docstring du module pour les unités).

    `colorize=False` désactive complètement la colorisation dans la boucle de
    lecture : un consommateur purement métrique (`depth_publisher.py`) n'a que
    faire d'un `applyColorMap` sur 640×480 à 20 fps.
    """

    def __init__(self, serial_number=None, max_range_mm=DEFAULT_MAX_RANGE_MM,
                 colorize=True, components=("Range",)):
        self._serial_number = serial_number
        self._max_range_mm = max_range_mm
        self._colorize = colorize
        # `Range` seul par défaut = comportement de production inchangé. Les
        # trois composants coûtent 640×480×2×3 = 1,84 Mo/frame ≈ 295 Mbit/s sur
        # le fil, à quoi s'ajoutent les ~314 Mbit/s de la caméra RGB : c'est
        # jouable sur deux NIC séparées et un coup de dé à travers un seul port
        # de switch. À réserver donc à un enregistrement dédié, RGB en pause
        # (voir record_session.py, RECORD_BLAZE_COMPONENTS) — Intensity est ce
        # dont `capture_images.py` a besoin, donc ce sans quoi on ne pourrait
        # pas re-calibrer à partir des enregistrements.
        self._components = tuple(components) or ("Range",)
        self._latest_frame = None
        # Vue BRUTE du même flux, publiée que l'on colorise ou non : c'est elle
        # que `read_range()` sert, et elle ne coûte qu'une référence.
        self._latest_range = None
        self._latest_range_seq = 0
        self._latest_range_ts_ms = 0.0
        # Mode étalonnage : la blaze diffuse Intensity À LA PLACE de Range (voir
        # enter_calibration_mode). L'état vit ici, les bascules sont demandées
        # depuis un autre thread et appliquées dans `_read_loop`.
        self._calibrating = False
        self._latest_intensity = None
        self._latest_intensity_seq = 0
        self._latest_intensity_ts_ms = 0.0
        self._mode_request = None      # None | ("enter"|"exit", Event, [erreur])
        self._saved_nodes = {}
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        # Renseignées par _configure(), avant tout démarrage de capture.
        self.intrinsics = {}
        # Réglages ToF demandés mais pas encore appliqués. Ils le sont dans le
        # THREAD DE LECTURE (voir _apply_pending) et non ici : écrire un nœud
        # GenICam pendant qu'un RetrieveResult est en vol est le genre de course
        # que `basler_camera.py` documente comme un vrai plantage natif.
        self._param_lock = threading.Lock()
        self._pending = {}
        self._param_errors = {}
        # Incrémenté à chaque application : le lien s'en sert pour ne
        # re-publier les capacités que quand elles ont changé.
        self.param_rev = 0

        self._camera = self._open_camera(serial_number)
        try:
            self._configure()

            self._camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
            self._running = True
            self._thread = threading.Thread(target=self._read_loop, daemon=True)
            self._thread.start()

            if not self._wait_for_first_frame():
                raise RuntimeError(
                    f"Caméra blaze ouverte mais aucune frame reçue après {_WARMUP_TIMEOUT_S:.1f}s"
                    + (f" (serial={serial_number})" if serial_number else "")
                )
        except Exception:
            self.stop()
            raise

    @staticmethod
    def _open_camera(serial_number):
        tl_factory = pylon.TlFactory.GetInstance()
        devices = tl_factory.EnumerateDevices()
        matches = [d for d in devices if "blaze" in d.GetModelName().lower()]
        if not matches:
            raise RuntimeError("Aucune caméra Basler blaze détectée sur le réseau (GigE Vision)")

        device = matches[0]
        if serial_number is not None:
            exact = [d for d in matches if d.GetSerialNumber() == str(serial_number)]
            if not exact:
                found = ", ".join(d.GetSerialNumber() for d in matches)
                raise RuntimeError(
                    f"Aucune caméra blaze avec le numéro de série {serial_number} "
                    f"(trouvées : {found})"
                )
            device = exact[0]

        camera = pylon.InstantCamera(tl_factory.CreateDevice(device))
        camera.Open()
        return camera

    def _try_node(self, name, default=None):
        """Lit un nœud GenICam en tolérant son absence — même prudence que le
        garde `Symbolics` sur PixelFormat ci-dessous : le jeu de nœuds varie
        selon le modèle et la version de firmware, et aucune des valeurs lues
        ici n'est indispensable au simple fait de capturer."""
        try:
            return getattr(self._camera, name).GetValue()
        except Exception:
            logger.debug("Nœud GenICam absent ou illisible : %s", name)
            return default

    def _configure(self):
        configure_components(self._camera, self._components)
        self._read_intrinsics()

    def _read_intrinsics(self):
        """Lu UNE fois, après la sélection du composant Range : les nœuds
        Scan3d* sont indexés par le composant sélectionné."""
        info = self._camera.GetDeviceInfo()
        # Un seul nœud focal (pixels carrés) : fy == fx. Si un jour un focal
        # par axe apparaît, l'ajouter ici plutôt que de le supposer ailleurs.
        fx = self._try_node("Scan3dFocalLength")
        width = self._try_node("Width", 640)
        height = self._try_node("Height", 480)
        scale_mm = self._try_node("Scan3dCoordinateScale", 1.0)
        self._scale_mm = float(scale_mm) if scale_mm else 1.0
        self.intrinsics = {
            "width": int(width),
            "height": int(height),
            "fx": float(fx) if fx else 0.0,
            "cx": float(self._try_node("Scan3dPrincipalPointU", width / 2.0)),
            "cy": float(self._try_node("Scan3dPrincipalPointV", height / 2.0)),
            "scale_mm": self._scale_mm,
            "invalid_raw": int(self._try_node("Scan3dInvalidDataValue", 0.0) or 0),
            "near_mm": float(self._try_node("DepthMin", 0.0) or 0.0),
            "far_mm": float(self._try_node("DepthMax", DEFAULT_MAX_RANGE_MM) or DEFAULT_MAX_RANGE_MM),
            "fps": float(self._try_node("AcquisitionFrameRate", 0.0) or 0.0),
            "serial": info.GetSerialNumber(),
            "model": info.GetModelName(),
        }
        logger.info(
            "Intrinsèques blaze : %dx%d fx=%.3f cx=%.3f cy=%.3f scale=%.6f mm/unité "
            "plage=%.0f..%.0f mm @ %.1f fps",
            self.intrinsics["width"], self.intrinsics["height"], self.intrinsics["fx"],
            self.intrinsics["cx"], self.intrinsics["cy"], self.intrinsics["scale_mm"],
            self.intrinsics["near_mm"], self.intrinsics["far_mm"], self.intrinsics["fps"],
        )

    def _wait_for_first_frame(self):
        # Sonder le champ que la boucle alimente RÉELLEMENT : avec
        # colorize=False, `_latest_frame` reste `None` pour toujours et le
        # constructeur lèverait après _WARMUP_TIMEOUT_S sur une caméra pourtant
        # parfaitement fonctionnelle.
        deadline = time.monotonic() + _WARMUP_TIMEOUT_S
        while time.monotonic() < deadline:
            with self._lock:
                published = self._latest_frame if self._colorize else self._latest_range
                if published is not None:
                    return True
            time.sleep(0.05)
        return False

    def _colorize_range(self, range_raw):
        # 0 = aucune mesure valide (hors portée / réflectivité insuffisante)
        # chez Basler — distingué du "très proche" plutôt que colorisé comme
        # tel, sans quoi ces pixels apparaîtraient à tort comme la distance
        # minimale sur la carte de couleur.
        invalid = range_raw == 0
        # `range_raw` est en unités capteur, PAS en mm (voir docstring du
        # module) : sans ce facteur, tout au-delà de ~1,5 m saturait le clip
        # ci-dessous et la carte JET était uniformément « distance maximale ».
        range_mm = range_raw.astype(np.float32) * self._scale_mm
        normalized = np.clip(range_mm / self._max_range_mm, 0.0, 1.0)
        gray = (normalized * 255).astype(np.uint8)
        colored = cv2.applyColorMap(gray, cv2.COLORMAP_JET)
        colored[invalid] = (0, 0, 0)
        return colored

    def _read_loop(self):
        while self._running:
            # Entre deux RetrieveResult : jamais pendant qu'un grab est en vol.
            try:
                self._apply_pending()
            except Exception:
                logger.exception("Echec de l'application des reglages ToF")
            # ENTRE deux RetrieveResult, comme les réglages : reconfigurer les
            # composants pendant qu'un grab est en vol est le plantage natif que
            # `_apply_pending` documente déjà.
            try:
                self._apply_mode_request()
            except Exception:
                logger.exception("Echec de la bascule du mode etalonnage")
            try:
                grab_result = self._camera.RetrieveResult(
                    _GRAB_TIMEOUT_MS, pylon.TimeoutHandling_ThrowException
                )
            except Exception:
                if self._running:
                    logger.exception("Échec RetrieveResult — nouvelle tentative")
                continue
            try:
                # Voir basler_camera.py::_read_loop pour la même race
                # condition à l'arrêt (StopGrabbing() interrompt un
                # RetrieveResult en vol, résultat vide ensuite).
                if self._running and self._calibrating and grab_result.GrabSucceeded():
                    self._publish_intensity(grab_result)
                elif self._running and grab_result.GrabSucceeded():
                    container = grab_result.GetDataContainer()
                    # GetDataComponentByType renvoie une LISTE (potentiellement
                    # plusieurs composants du même type) — un seul Range est
                    # activé ici (voir _configure), donc le premier suffit.
                    range_components = container.GetDataComponentByType(pylon.ComponentType_Range)
                    if range_components and range_components[0].IsValid():
                        # Copie IMPÉRATIVE : le tableau est adossé au buffer du
                        # grab_result, que le `finally` ci-dessous relâche. Tant
                        # qu'il ne quittait pas ce bloc, s'en passer était sûr ;
                        # publié pour un autre thread, ce serait un
                        # use-after-free — silencieux, sous forme de valeurs
                        # aberrantes intermittentes plutôt que d'un plantage.
                        range_raw = np.array(range_components[0].GetArray(), copy=True)
                        frame_bgr = self._colorize_range(range_raw) if self._colorize else None
                        with self._lock:
                            if frame_bgr is not None:
                                self._latest_frame = frame_bgr
                            self._latest_range = range_raw
                            self._latest_range_seq += 1
                            # Horloge MURALE (pas monotonic) : même base que
                            # l'endpoint /time de server.py, pour que le calcul
                            # de latence côté navigateur ait un sens.
                            self._latest_range_ts_ms = time.time() * 1000.0
            except Exception:
                if self._running:
                    logger.exception("Échec lors du traitement d'un résultat de capture")
            finally:
                grab_result.Release()

    @property
    def width(self):
        """Largeur du capteur, lue dans `intrinsics` — là où la vérité vit
        déjà. Existe pour que `mediamtx_publisher._actual_dimensions` puisse
        interroger la source par canard au lieu de coder en dur un 640×480 qui
        serait alors un fait dupliqué."""
        return int(self.intrinsics.get("width", 0))

    @property
    def height(self):
        """Hauteur du capteur — mêmes réserves que `width`."""
        return int(self.intrinsics.get("height", 0))

    def read(self):
        """Même contrat que `cv2.VideoCapture.read()` : `(ok, frame_bgr)`
        (carte de profondeur colorée), ou `(False, None)` si aucune frame
        n'a encore été capturée."""
        with self._lock:
            if self._latest_frame is None:
                return False, None
            return True, self._latest_frame.copy()

    # --- Réglages ToF -------------------------------------------------------

    def _try_node_obj(self, name):
        try:
            return getattr(self._camera, name)
        except Exception:
            return None

    def _describe_node(self, key):
        name, kind, unit = _TOF_NODES[key]
        node = self._try_node_obj(name)
        if node is None:
            return {"available": False, "writable": False}
        info = {"available": True, "type": kind, "name": name}
        if unit:
            info["unit"] = unit
        try:
            info["writable"] = bool(node.IsWritable())
        except Exception:
            info["writable"] = False
        try:
            info["value"] = node.GetValue()
        except Exception:
            try:
                info["value"] = node.ToString()
            except Exception:
                info["available"] = False
                return info
        if kind == "enum":
            try:
                info["options"] = list(node.Symbolics)
            except Exception:
                info["options"] = []
        elif kind in ("int", "float"):
            for attr in ("Min", "Max", "Inc"):
                try:
                    info[attr.lower()] = getattr(node, attr)
                except Exception:
                    pass
        return info

    def describe(self):
        """Rapport de capacités ToF : pour chaque réglage, sa valeur, ses
        bornes/choix REELS et son inscriptibilite. L'UI se construit la-dessus
        — elle ne suppose ni les bornes ni l'existence d'un reglage. Les bornes
        d'exposition, notamment, dependent du mode de fonctionnement courant."""
        with self._param_lock:
            errors = dict(self._param_errors)
            rev = self.param_rev
        nodes = {key: self._describe_node(key) for key in _TOF_NODES}
        return {"nodes": nodes, "errors": errors, "rev": rev}

    def apply(self, params):
        """Met des reglages EN ATTENTE ; ils seront ecrits par le thread de
        lecture. Les cles inconnues sont ignorees (liste blanche _TOF_NODES)."""
        wanted = {k: v for k, v in (params or {}).items() if k in _TOF_NODES}
        if not wanted:
            return
        with self._param_lock:
            self._pending.update(wanted)

    def _coerce(self, node, kind, value):
        if kind == "bool":
            return bool(value)
        if kind == "enum":
            return str(value)
        value = float(value)
        try:
            value = min(max(value, node.Min), node.Max)
        except Exception:
            pass
        if kind == "int":
            value = int(round(value))
            # `ConfidenceThreshold` a un pas de 16 : une valeur intermediaire
            # est refusee net par GenICam (OutOfRangeException), pas arrondie.
            try:
                inc = node.Inc
                if inc and inc > 1:
                    lo = node.Min
                    value = lo + ((value - lo) // inc) * inc
            except Exception:
                pass
        return value

    def _apply_pending(self):
        with self._param_lock:
            if not self._pending:
                return
            pending, self._pending = self._pending, {}

        errors = {}
        for key, raw_value in pending.items():
            name, kind, _unit = _TOF_NODES[key]
            node = self._try_node_obj(name)
            if node is None:
                errors[key] = "reglage absent sur cette camera"
                continue
            try:
                node.SetValue(self._coerce(node, kind, raw_value))
            except Exception as exc:
                # Certains noeuds (le mode de fonctionnement en particulier) ne
                # sont pas inscriptibles pendant l'acquisition. On l'interrompt
                # le temps de l'ecriture plutot que d'abandonner le reglage.
                try:
                    if not self._camera.IsGrabbing():
                        raise exc
                    self._camera.StopGrabbing()
                    node.SetValue(self._coerce(node, kind, raw_value))
                    self._camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
                except Exception as exc2:
                    errors[key] = str(exc2)
                    logger.warning("Reglage ToF refuse (%s) : %s", key, exc2)
                finally:
                    if self._running and not self._camera.IsGrabbing():
                        self._camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)

        # Les bornes de portee dependent des reglages : les intrinseques
        # rapportees doivent suivre, sinon la colormap garde des bornes perimees.
        for key, node_name in (("near_mm", "DepthMin"), ("far_mm", "DepthMax")):
            val = self._try_node(node_name)
            if val is not None:
                self.intrinsics[key] = float(val)

        with self._param_lock:
            self._param_errors = errors
            self.param_rev += 1
            rev = self.param_rev
        logger.info("Reglages ToF appliques (rev=%d) : %s", rev, pending)

    # --- Mode étalonnage (intensité) -----------------------------------------
    #
    # Pourquoi il existe : `calibration.py` a besoin de voir la MIRE dans les
    # deux caméras, et la détecter dans la carte de portée est impossible — une
    # feuille de papier plane n'a aucun contraste de profondeur. L'image
    # d'intensité de la blaze est donc le seul chemin, et c'est aussi celui que
    # `capture_images.py` emprunte déjà hors ligne (voir son `setup_blaze`).
    #
    # Ce qui N'EST PAS validé sans matériel, et qu'il ne faut pas supposer
    # (CALIBRATION.md §1.4) : que `ComponentType_Intensity` existe sur ce
    # firmware, que `ComponentEnable`/`PixelFormat`/`GammaCorrection` soient
    # inscriptibles pendant l'acquisition, la durée réelle de la coupure du flux
    # de profondeur, et la bande passante (Mono16 640×480 à 20 Hz = +98 Mbit/s,
    # sur une carte où un capteur est déjà tombé à 11 fps par fragmentation de
    # paquets). D'où un `enter_calibration_mode` qui VÉRIFIE et RAPPORTE plutôt
    # qu'il ne suppose.

    _CALIB_NODES = (("ExposureTime", 250.0), ("GammaCorrection", False))

    @property
    def calibrating(self):
        return self._calibrating

    def enter_calibration_mode(self, timeout=5.0):
        """Bascule sur Intensity. Bloquant, lève en cas de refus.

        Appelé depuis le thread réseau de `calib_link`, jamais depuis la boucle
        de lecture : la demande est mise en file et exécutée par celle-ci.
        """
        if "Intensity" not in self._camera.ComponentSelector.Symbolics:
            # Erreur TYPÉE : le wizard en fait « intensity_unsupported » et le
            # dit à l'opérateur, au lieu de le laisser attendre des aperçus qui
            # ne viendront jamais.
            raise RuntimeError("intensity_unsupported")
        return self._request_mode("enter", timeout)

    def exit_calibration_mode(self, timeout=5.0):
        """Revient sur Range et restaure exposition et gamma.

        Ne lève PAS : si la sortie échoue, on est déjà dans le mauvais état, et
        l'exception ne ferait que masquer le journal. Rend `False`.
        """
        try:
            return self._request_mode("exit", timeout)
        except Exception:
            logger.exception("Echec de la sortie du mode etalonnage")
            return False

    def _request_mode(self, action, timeout):
        if self._thread is None or not self._running:
            # Hors acquisition, appliquer directement : c'est le cas des tests
            # et d'un arrêt en cours, où personne ne tient la caméra.
            self._switch_mode(action)
            return True
        done = threading.Event()
        failure = []
        with self._param_lock:
            self._mode_request = (action, done, failure)
        if not done.wait(timeout):
            raise RuntimeError("calibration_mode_timeout")
        if failure:
            raise RuntimeError(failure[0])
        return True

    def _apply_mode_request(self):
        with self._param_lock:
            request = self._mode_request
            self._mode_request = None
        if request is None:
            return
        action, done, failure = request
        try:
            self._switch_mode(action)
        except Exception as exc:
            failure.append(str(exc))
            logger.exception("Bascule du mode etalonnage refusee (%s)", action)
        finally:
            done.set()

    def _switch_mode(self, action):
        """La bascule elle-même. Toujours dans le thread de lecture."""
        entering = action == "enter"
        components = ("Intensity",) if entering else self._components
        grabbing = self._camera.IsGrabbing()
        try:
            configure_components(self._camera, components)
        except Exception:
            # Seconde tentative, acquisition arrêtée : `ComponentEnable` et
            # `PixelFormat` ne sont pas garantis inscriptibles en vol, et c'est
            # l'un des points que le matériel seul tranchera. Le repli s'écrit
            # maintenant parce qu'il y a une vraie chance qu'il serve.
            if not grabbing:
                raise
            logger.info("Reconfiguration des composants hors acquisition")
            self._camera.StopGrabbing()
            try:
                configure_components(self._camera, components)
            finally:
                if self._running:
                    self._camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)

        if entering:
            # Exposition courte et gamma neutre, exactement comme
            # `capture_images.setup_blaze` : sans eux, `cornerSubPix` perd le
            # sous-pixel, et c'est lui qui fait toute la précision d'un
            # étalonnage.
            self._saved_nodes = {}
            for name, value in self._CALIB_NODES:
                node = self._try_node_obj(name)
                if node is None:
                    continue
                try:
                    self._saved_nodes[name] = node.GetValue()
                    node.SetValue(value)
                except Exception:
                    logger.warning("Nœud %s non réglable pour l'étalonnage", name)
        else:
            for name, value in self._saved_nodes.items():
                node = self._try_node_obj(name)
                if node is not None:
                    try:
                        node.SetValue(value)
                    except Exception:
                        logger.warning("Nœud %s non restauré", name)
            self._saved_nodes = {}

        with self._lock:
            self._calibrating = entering
            # Jeter la dernière carte de portée : `read_range` doit rendre
            # `None` pendant l'étalonnage, pour que `DepthLink._tx` cesse
            # d'émettre SANS qu'une seule branche soit ajoutée à depth_link.py.
            # La laisser en place ferait diffuser une profondeur figée, ce qui
            # se lit comme une scène immobile plutôt que comme un mode.
            self._latest_range = None
            self._latest_intensity = None

        if not entering:
            self._read_intrinsics()
        with self._param_lock:
            self.param_rev += 1
        logger.info("Mode etalonnage : %s", "ACTIF (Intensity)" if entering else "inactif (Range)")

    def _publish_intensity(self, grab_result):
        container = grab_result.GetDataContainer()
        parts = container.GetDataComponentByType(_INTENSITY_TYPE)
        if not parts or not parts[0].IsValid():
            return
        # Copie IMPÉRATIVE, même raison que pour Range : le tableau est adossé
        # au buffer du grab_result, relâché juste après.
        raw = np.array(parts[0].GetArray(), copy=True)
        with self._lock:
            self._latest_intensity = raw
            self._latest_intensity_seq += 1
            self._latest_intensity_ts_ms = time.time() * 1000.0

    def read_intensity(self):
        """`(seq, mono16 | None, ts_ms)` — miroir exact de `read_range`.

        La conversion en 8 bits n'a PAS lieu ici : `calib_detect.to_u8` la fait
        par un décalage fixe, délibérément pas par une normalisation min/max
        par frame — le gain varierait alors avec le contenu de la scène, donc le
        sous-pixel aussi, et deux poses de la même session cesseraient d'être
        comparables.
        """
        with self._lock:
            return (self._latest_intensity_seq, self._latest_intensity,
                    self._latest_intensity_ts_ms)

    def read_range(self):
        """`(seq, range_raw_uint16 | None, ts_ms)` — tableau BRUT du capteur,
        en unités `intrinsics["scale_mm"]` (PAS en mm), 0 = aucune mesure
        valide. `seq` s'incrémente à chaque frame publiée : un appelant peut
        s'en servir pour ne pas réémettre deux fois la même.

        Le tableau est rendu SANS copie — il n'est jamais muté après
        publication, `_read_loop` en alloue un neuf à chaque frame.
        """
        with self._lock:
            return self._latest_range_seq, self._latest_range, self._latest_range_ts_ms

    def stop(self):
        self._running = False
        if self._camera.IsGrabbing():
            self._camera.StopGrabbing()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            if self._thread.is_alive():
                logger.warning(
                    "Le thread lecteur ne s'est pas arrêté à temps (serial=%s)",
                    self._serial_number,
                )
        if self._camera.IsOpen():
            self._camera.Close()

    release = stop


def list_blaze_cameras():
    """Énumère les caméras Basler blaze visibles sur le réseau, sans les
    ouvrir. (L'équivalent RGB, `basler_camera.list_basler_cameras()`, a été
    supprimé : zéro appelant depuis la disparition du sélecteur de caméra.)"""
    tl_factory = pylon.TlFactory.GetInstance()
    return [
        {"serial": d.GetSerialNumber(), "model": d.GetModelName()}
        for d in tl_factory.EnumerateDevices()
        if "blaze" in d.GetModelName().lower()
    ]

"""Capture caméra Basler (GigE Vision : acA1300-75gc aujourd'hui, ace 2
demain) via pypylon, avec pilotage des vrais réglages (exposition, gain,
balance des blancs).

Branchée au pipeline vidéo : c'est la source de `mediamtx_publisher.py` quand
`WEBRTC_CAMERA_BACKEND=basler`. Même patron que les autres sources : thread
dédié qui vide continuellement la dernière image, `read()` au format
`cv2.VideoCapture` — `(ok, frame_bgr)` — donc remplaçable par n'importe quelle
autre source.

pypylon enveloppe le SDK Pylon de Basler — GigE, USB3 et CameraLink
partagent la même API `pylon.InstantCamera`. `pylon.GrabStrategy_LatestImageOnly`
délègue déjà à Pylon le « toujours la frame la plus fraîche » ; le thread ici
sert seulement à découpler l'appel bloquant `RetrieveResult` du code appelant.

## Deux conventions GenICam, un seul résolveur

Selon le modèle et le firmware, un même réglage porte deux noms : schéma
**SFNC 1.x** (`ExposureTimeAbs`, `GainRaw`, `AcquisitionFrameRateAbs` — GigE
« classique », confirmé sur la acA1300-75gc) ou **SFNC 2.x**
(`ExposureTime`, `Gain`, `AcquisitionFrameRate` — USB3, ace 2). pypylon expose
les DEUX noms sur TOUTE caméra : celui qui n'existe pas côté firmware est un
`PlaceholderParameter` générique, qui lève dès qu'on y touche.

Le discriminant est **`IsAvailable()`** (le nœud existe-t-il vraiment ?), PAS
`IsWritable()` : `ExposureTime` n'est pas inscriptible tant que
`ExposureAuto == Continuous`, et un résolveur qui se fierait à
l'inscriptibilité retomberait alors sur `ExposureTimeAbs` — un placeholder sur
une ace 2, donc une exception, dans un état parfaitement valide.
L'inscriptibilité est vérifiée séparément, au moment de l'écriture.

## Les unités ne sont PAS comparables entre conventions

`Gain` est en dB (SFNC 2.x), `GainRaw` en DN entiers (1.x) ; les bornes
diffèrent de plusieurs ordres de grandeur. L'unité et les bornes sont donc
**lues à l'exécution** et remontées à l'UI (voir `describe()`), jamais codées
en dur côté client.
"""
import logging
import threading
import time

from pypylon import pylon

logger = logging.getLogger("basler_camera")

_GRAB_TIMEOUT_MS = 1000
_WARMUP_TIMEOUT_S = 3.0
_FPS_WINDOW_S = 2.0

# Une exposition plus longue que la période d'image DIVISE en silence la
# cadence réelle de la scène (et ajoute du flou de bougé, ce qui dégrade le
# suivi) pendant que tous les affichages de fps continuent d'indiquer la
# cadence de LIVRAISON, inchangée — la boucle vidéo est cadencée par la
# contre-pression d'ffmpeg, pas par la caméra. D'où ce plafond, appliqué à
# TROIS endroits (voir `_exposure_cap_us`) : sinon il est contournable.
_EXPOSURE_CAP_RATIO = 0.95

# Table des noms GenICam candidats par clé LOGIQUE, dans l'ordre de
# préférence (SFNC 2.x d'abord). Le premier nom `IsAvailable()` gagne, une
# fois pour toutes (voir `_resolve`).
_NODES = {
    "exposure_time":  ("ExposureTime", "ExposureTimeAbs"),
    "exposure_auto":  ("ExposureAuto",),
    "exposure_upper": ("AutoExposureTimeUpperLimit", "AutoExposureTimeAbsUpperLimit"),
    "auto_target":    ("AutoTargetBrightness", "AutoTargetValue"),
    "gain":           ("Gain", "GainRaw"),
    "gain_auto":      ("GainAuto",),
    "wb_auto":        ("BalanceWhiteAuto",),
    "wb_ratio":       ("BalanceRatio", "BalanceRatioAbs"),
    "wb_selector":    ("BalanceRatioSelector",),
    "frame_rate":     ("AcquisitionFrameRate", "AcquisitionFrameRateAbs"),
    "frame_rate_res": ("ResultingFrameRate", "ResultingFrameRateAbs"),
    "temperature":    ("DeviceTemperature", "TemperatureAbs"),
    "packet_size":    ("GevSCPSPacketSize",),
}

# Clés logiques acceptées par `apply_params`, groupées par famille. L'ordre
# compte : dans un groupe, le mode auto est réglé AVANT les valeurs manuelles
# (un nœud manuel n'est pas inscriptible tant que son auto tourne).
_WB_CHANNELS = {"wb_red": "Red", "wb_green": "Green", "wb_blue": "Blue"}
_GROUPS = (
    ("exposure_auto", ("exposure_time", "exposure_upper", "auto_target")),
    ("gain_auto", ("gain",)),
    ("wb_auto", tuple(_WB_CHANNELS)),
)


class BaslerCameraCapture:
    """Capture une caméra Basler GigE Vision et expose ses frames en BGR24,
    avec la même interface `read()` que `cv2.VideoCapture` (booléen de succès
    + frame, `False, None` si rien n'a encore été capturé).

    `width`/`height`/`fps` sont optionnels : laissés à `None`, la caméra
    démarre à sa configuration native (résolution/fps par défaut du modèle).
    """

    def __init__(self, serial_number=None, width=None, height=None, fps=None, packet_size=1440):
        self._serial_number = serial_number
        self._latest_frame = None
        # `_lock` ne garde QUE `_latest_frame` (chemin chaud, tenu quelques
        # microsecondes). `_param_lock` garde le node map — voir sa note.
        self._lock = threading.Lock()
        self._param_lock = threading.RLock()
        self._running = False
        self._thread = None
        self._resolved = {}
        self._exposure_extend = False
        self._defaults = {}
        self._geometry = None
        self._frame_count = 0
        self._latest_ts_ms = 0.0
        self._fps_measured = 0.0
        self._fps_n = 0
        self._fps_t0 = time.monotonic()

        self._camera, matched_serial = self._open_camera(serial_number)
        # Le numéro de série demandé peut être vide (WEBRTC_BASLER_SERIAL non
        # défini -- première caméra trouvée) : sans ceci, `_describe_device()`
        # retombait sur `self._serial_number` (None) si le nœud GenICam
        # `DeviceSerialNumber` n'était pas lisible juste après l'ouverture,
        # affichant "?" dans l'assistant d'étalonnage malgré un appareil bel
        # et bien identifié à l'énumération (`device.GetSerialNumber()`,
        # TOUJOURS disponible, contrairement au nœud runtime).
        self._serial_number = matched_serial
        try:
            self._configure(width, height, fps, packet_size)
            self._geometry = self._read_geometry()
            self._capture_defaults()

            self._converter = pylon.ImageFormatConverter()
            self._converter.OutputPixelFormat = pylon.PixelType_BGR8packed
            self._converter.OutputBitAlignment = pylon.OutputBitAlignment_MsbAligned

            self._camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
            self._running = True
            self._thread = threading.Thread(target=self._read_loop, daemon=True)
            self._thread.start()

            if not self._wait_for_first_frame():
                raise RuntimeError(
                    f"Caméra Basler ouverte mais aucune frame reçue après {_WARMUP_TIMEOUT_S:.1f}s"
                    + (f" (serial={serial_number})" if serial_number else "")
                )
        except Exception:
            self.stop()
            raise

    @staticmethod
    def _open_camera(serial_number):
        tl_factory = pylon.TlFactory.GetInstance()
        # La blaze (ToF) est aussi énumérée, via GenTL : sans ce filtre, une
        # caméra RGB absente fait ouvrir la blaze, déjà prise par depth_publisher.
        devices = [d for d in tl_factory.EnumerateDevices() if d.GetDeviceClass() == "BaslerGigE"]
        if not devices:
            raise RuntimeError("Aucune caméra Basler détectée sur le réseau (GigE Vision)")

        device = devices[0]
        if serial_number is not None:
            matches = [d for d in devices if d.GetSerialNumber() == str(serial_number)]
            if not matches:
                found = ", ".join(d.GetSerialNumber() for d in devices)
                raise RuntimeError(
                    f"Aucune caméra Basler avec le numéro de série {serial_number} "
                    f"(trouvées : {found})"
                )
            device = matches[0]

        camera = pylon.InstantCamera(tl_factory.CreateDevice(device))
        camera.Open()
        return camera, device.GetSerialNumber()

    # --- Résolveur de nœuds -----------------------------------------------

    @staticmethod
    def _is_available(node):
        """Le nœud existe-t-il vraiment sur ce firmware (par opposition à un
        `PlaceholderParameter`) ? Plusieurs versions des bindings exposent la
        question différemment ; un placeholder peut aussi lever plutôt que
        répondre — d'où les replis successifs."""
        try:
            return bool(node.IsAvailable())
        except Exception:
            pass
        try:
            return bool(node.IsReadable() or node.IsWritable())
        except Exception:
            return False

    def _resolve(self, key):
        """Nœud GenICam correspondant à la clé logique, ou `None` s'il
        n'existe pas sur ce modèle. Résolu UNE fois puis mémorisé : la
        résolution interroge le node map, ce qui n'a rien à faire dans une
        boucle."""
        if key in self._resolved:
            return self._resolved[key][0]
        node, resolved_name = None, None
        for name in _NODES.get(key, ()):
            candidate = getattr(self._camera, name, None)
            if candidate is not None and self._is_available(candidate):
                node, resolved_name = candidate, name
                logger.debug("Réglage %s → nœud %s", key, name)
                break
        self._resolved[key] = (node, resolved_name)
        return node

    def _node_name(self, key):
        """Nom GenICam réellement retenu — remonté à l'UI pour que le
        diagnostic d'un comportement inattendu ne demande pas de relire le
        code (`ExposureTimeAbs` ou `ExposureTime` ? on le voit)."""
        self._resolve(key)
        return self._resolved[key][1]

    # --- Configuration initiale -------------------------------------------

    def _configure(self, width, height, fps, packet_size):
        # Pylon exige des valeurs alignées sur l'incrément du capteur (pas
        # forcément 1) — SetValue lève une exception GenICam si la valeur
        # demandée ne correspond pas exactement. Cet incrément dépend du
        # modèle exact, donc on ne touche à la résolution/au fps que si
        # explicitement demandé.
        if width is not None:
            self._write_numeric(self._camera.Width, width)
        if height is not None:
            self._write_numeric(self._camera.Height, height)
        if fps is not None:
            self._camera.AcquisitionFrameRateEnable.SetValue(True)
            rate_node = self._resolve("frame_rate")
            if rate_node is None:
                logger.warning("Aucun nœud de cadence disponible — fps laissé au défaut du modèle")
            else:
                self._write_numeric(rate_node, fps)

        # GevSCPSPacketSize (taille des paquets GVSP) : la valeur par défaut
        # de la caméra (souvent 8000, des jumbo frames) dépasse le MTU
        # standard (1500) de la plupart des interfaces réseau — chaque
        # paquet doit alors être fragmenté/perdu, ce qui force des
        # retransmissions et plafonne le fps réellement livré bien en
        # dessous du fps demandé (observé en conditions réelles sur ce
        # Jetson : ~11 fps livrés pour 30 fps demandés, avec un adaptateur
        # USB-Ethernet ax88179_178a qui ne supporte pas les jumbo frames).
        # 1440 tient dans un MTU 1500 standard (marge pour les en-têtes
        # IP/UDP/GVSP) — confirmé : ~29.6 fps réels mesurés sur 5s avec
        # cette valeur, contre ~11 fps avant. Si le réseau supporte des
        # jumbo frames de bout en bout, une valeur plus grande peut être
        # passée explicitement pour un débit plus efficace.
        #
        # Le nœud n'existe QUE sur un transport GigE : passé par le résolveur,
        # une caméra USB3 ne lève plus ici (elle levait avant, sur le
        # `GetValue()` du log — non gardé).
        ps_node = self._resolve("packet_size")
        if ps_node is None:
            logger.info("GevSCPSPacketSize absent (transport non-GigE) — rien à régler")
            return
        if packet_size is not None:
            try:
                if ps_node.IsWritable():
                    ps_node.SetValue(packet_size)
                else:
                    logger.warning("GevSCPSPacketSize non modifiable — valeur laissée à %s",
                                   ps_node.GetValue())
            except Exception:
                logger.exception("Échec du réglage de GevSCPSPacketSize")
        logger.info("GevSCPSPacketSize effectif : %s", ps_node.GetValue())

    def _read_geometry(self):
        geo = {"Width": self._camera.Width.GetValue(), "Height": self._camera.Height.GetValue()}
        try:
            geo["PayloadSize"] = self._camera.PayloadSize.GetValue()
        except Exception:
            pass          # absent sur certains transports — les deux autres suffisent
        # OffsetX/OffsetY sont LUS mais volontairement HORS du dictionnaire comparé
        # par `_assert_geometry_unchanged` : ils ne changent pas la taille de la
        # charge utile, donc ils ne peuvent pas cisailler le flux ffmpeg. Ils
        # servent au recalage RGB↔profondeur, qui doit savoir si le flux est une
        # pleine trame ou une ROI recadrée : les intrinsèques d'étalonnage sont
        # exprimées dans le repère capteur, et `cx' = cx − OffsetX`. Sans eux, un
        # jour où quelqu'un recadre pour gagner des fps, la fusion se décalerait de
        # plusieurs dizaines de pixels sans qu'aucun message ne l'explique.
        for attr in ("OffsetX", "OffsetY", "WidthMax", "HeightMax"):
            node = getattr(self._camera, attr, None)
            if node is None:
                continue
            try:
                geo[attr] = node.GetValue()
            except Exception:
                pass
        return geo

    def _geometry_compare_keys(self):
        """Sous-ensemble de la géométrie qui FAIT FOI pour la stabilité du flux.

        Séparé de `_read_geometry` pour que l'ajout des offsets (informatifs) ne
        transforme pas un recadrage sans effet sur la charge utile en erreur fatale.
        """
        return ("Width", "Height", "PayloadSize")

    def _assert_geometry_unchanged(self):
        """`Width`/`Height`/`PayloadSize` doivent être IMMUABLES après
        l'ouverture : `mediamtx_publisher` a déjà annoncé ces dimensions à
        ffmpeg, qui réinterprète des octets bruts. Une géométrie qui change
        cisaille le flux DÉFINITIVEMENT, sans qu'aucune exception ne soit
        levée nulle part — mode de défaillance catastrophique et muet. Ce
        garde le transforme en erreur bruyante."""
        if self._geometry is None:
            return
        now = self._read_geometry()
        keys = self._geometry_compare_keys()
        before = {k: self._geometry.get(k) for k in keys}
        after = {k: now.get(k) for k in keys}
        if after != before:
            raise RuntimeError(
                "Géométrie de la caméra modifiée par une écriture de réglage "
                f"({before} → {after}) — le flux vidéo est corrompu, "
                "redémarrer le publisher")

    def _capture_defaults(self):
        """Instantané des réglages pilotables, pris AVANT toute écriture de
        l'opérateur : c'est la cible de `camera_reset`.

        Pourquoi pas `UserSetLoad("Default")`, qui serait le geste naturel :
        il remettrait aussi `Width`/`Height`/`GevSCPSPacketSize`, donc
        changerait la géométrie sous ffmpeg (flux cisaillé) et rétablirait les
        jumbo frames de 8000 octets qui plafonnent le fps. Revenir aux seules
        valeurs qu'on pilote est à la fois plus sûr et plus honnête."""
        with self._param_lock:
            for key in ("exposure_auto", "exposure_time", "exposure_upper",
                        "auto_target", "gain_auto", "gain", "wb_auto"):
                value = self._read_value(key)
                if value is not None:
                    self._defaults[key] = value
            for key in _WB_CHANNELS:
                value = self._read_wb(key)
                if value is not None:
                    self._defaults[key] = value

    # --- Lecture / écriture d'un nœud --------------------------------------

    @staticmethod
    def _node_kind(node):
        try:
            node.GetSymbolics()
            return "enum"
        except Exception:
            pass
        try:
            value = node.GetValue()
        except Exception:
            return "unknown"
        if isinstance(value, bool):
            return "bool"
        return "int" if isinstance(value, int) else "float"

    def _write_numeric(self, node, value):
        """Écrit en clampant aux DEUX bornes puis en arrondissant à `.Inc`,
        puis en re-clampant (l'arrondi peut repasser au-dessus de `.Max`).
        Clamper au seul `.Max`, comme le faisait `_configure`, laissait passer
        les valeurs sous le minimum — que Pylon refuse par une exception."""
        lo, hi = node.GetMin(), node.GetMax()
        v = min(max(float(value), float(lo)), float(hi))
        inc = None
        try:
            if node.HasInc():
                inc = node.GetInc()
        except Exception:
            inc = None
        if inc:
            v = float(lo) + round((v - float(lo)) / float(inc)) * float(inc)
            v = min(max(v, float(lo)), float(hi))
        node.SetValue(int(round(v)) if self._node_kind(node) == "int" else v)

    def _read_value(self, key):
        node = self._resolve(key)
        if node is None:
            return None
        try:
            return node.GetValue()
        except Exception:
            return None

    def _write_value(self, key, value):
        node = self._resolve(key)
        if node is None:
            raise RuntimeError(f"Réglage « {key} » indisponible sur cette caméra")
        if not node.IsWritable():
            raise RuntimeError(
                f"Réglage « {key} » non inscriptible dans l'état courant "
                "(mode auto actif ?)")
        if self._node_kind(node) == "enum":
            node.SetValue(value)
        else:
            self._write_numeric(node, value)

    # --- Balance des blancs (SECTION CRITIQUE) ----------------------------
    # `BalanceRatioSelector` est un état GLOBAL du node map, pas un argument :
    # on choisit un canal, PUIS on lit/écrit `BalanceRatio`. Un
    # `Selector=Red; SetValue` entrelacé depuis un autre thread avec un
    # `Selector=Blue; GetValue` écrit ou lit SILENCIEUSEMENT le mauvais canal.
    # Sélecteur + accès tiennent donc sous UN SEUL verrou, en lecture comme en
    # écriture — c'est la raison d'être de `_param_lock`.

    def _select_wb(self, key):
        selector = self._resolve("wb_selector")
        ratio = self._resolve("wb_ratio")
        if selector is None or ratio is None:
            return None
        selector.SetValue(_WB_CHANNELS[key])
        return ratio

    def _read_wb(self, key):
        with self._param_lock:
            try:
                ratio = self._select_wb(key)
                return None if ratio is None else ratio.GetValue()
            except Exception:
                return None

    def _write_wb(self, key, value):
        with self._param_lock:
            ratio = self._select_wb(key)
            if ratio is None:
                raise RuntimeError("Balance des blancs indisponible sur cette caméra")
            if not ratio.IsWritable():
                raise RuntimeError(
                    "Balance des blancs non inscriptible dans l'état courant "
                    "(BalanceWhiteAuto actif ?)")
            self._write_numeric(ratio, value)

    # --- Plafond d'exposition ---------------------------------------------

    def _requested_fps(self):
        node = self._resolve("frame_rate")
        try:
            return float(node.GetValue()) if node is not None else None
        except Exception:
            return None

    def _resulting_fps(self):
        node = self._resolve("frame_rate_res")
        try:
            return float(node.GetValue()) if node is not None else None
        except Exception:
            return None

    def _exposure_cap_us(self):
        """Exposition maximale autorisée, en µs, ou `None` si non plafonnée.

        Assise sur la cadence DEMANDÉE, pas sur `ResultingFrameRate` :
        celle-ci baisse justement quand l'exposition monte, donc un plafond
        qui s'y adosserait se refermerait sur lui-même à chaque écriture."""
        if self._exposure_extend:
            return None
        fps = self._requested_fps()
        if not fps or fps <= 0:
            return None
        return _EXPOSURE_CAP_RATIO * 1e6 / fps

    def _enforce_exposure_cap(self):
        """Troisième et dernier endroit où le plafond s'applique : la limite
        haute de l'AUTO-exposition. Sans elle il suffit d'activer l'auto et
        d'entrer dans une pièce sombre pour que la caméra dépasse la période
        d'image toute seule — le plafond sur la valeur manuelle et sur le
        `max` rapporté n'y changeraient rien."""
        cap = self._exposure_cap_us()
        if cap is None:
            return
        node = self._resolve("exposure_upper")
        if node is None or not node.IsWritable():
            return
        try:
            if float(node.GetValue()) > cap:
                self._write_numeric(node, cap)
        except Exception:
            logger.exception("Échec du plafonnement de l'auto-exposition")

    # --- API de pilotage (appelée par camera_link.py) ---------------------

    def apply_params(self, params, reset=False):
        """Applique un lot de réglages par clés LOGIQUES. Lève si une écriture
        échoue, après avoir tenté les autres — un réglage refusé ne doit pas
        empêcher les suivants."""
        with self._param_lock:
            if reset:
                params = dict(self._defaults)
                self._exposure_extend = False
                logger.info("Retour aux réglages caméra relevés à l'ouverture")

            if "exposure_extend" in params:
                self._exposure_extend = bool(params["exposure_extend"])

            errors = []
            for auto_key, manual_keys in _GROUPS:
                wanted = {k: v for k, v in params.items()
                          if k == auto_key or k in manual_keys}
                if not wanted:
                    continue
                # Si l'auto est demandé EXPLICITEMENT, il gagne. Sinon, une
                # valeur manuelle implique de couper l'auto d'abord : le nœud
                # manuel n'est pas inscriptible tant qu'il tourne.
                if auto_key in wanted:
                    self._try(errors, auto_key, self._write_value, auto_key, wanted[auto_key])
                elif self._read_value(auto_key) not in (None, "Off"):
                    self._try(errors, auto_key, self._write_value, auto_key, "Off")

                # « L'auto gagne » veut dire IGNORER les valeurs manuelles du
                # même lot, pas les tenter quand même : la caméra les
                # refuserait, et l'opérateur verrait une erreur pour un réglage
                # qu'il vient lui-même de rendre inopérant. Le plafond de
                # l'auto (`exposure_upper`) et sa cible (`auto_target`), eux,
                # restent inscriptibles et ne sont donc pas concernés.
                auto_wins = wanted.get(auto_key, "Off") == "Continuous"

                for key in manual_keys:
                    if key not in wanted:
                        continue
                    if auto_wins and key not in ("exposure_upper", "auto_target"):
                        logger.info("Réglage manuel « %s » ignoré : %s=Continuous demandé "
                                    "dans le même lot", key, auto_key)
                        continue
                    value = wanted[key]
                    if key == "exposure_time":
                        cap = self._exposure_cap_us()
                        if cap is not None and float(value) > cap:
                            logger.info("Exposition demandée %.0f µs plafonnée à %.0f µs "
                                        "(période d'image)", float(value), cap)
                            value = cap
                    if key in _WB_CHANNELS:
                        self._try(errors, key, self._write_wb, key, value)
                    else:
                        self._try(errors, key, self._write_value, key, value)

            self._enforce_exposure_cap()
            self._assert_geometry_unchanged()

        if errors:
            raise RuntimeError(" ; ".join(errors))

    @staticmethod
    def _try(errors, key, fn, *args):
        try:
            fn(*args)
        except Exception as exc:
            errors.append(f"{key}: {exc}")

    def describe(self):
        """Rapport de capacités : identité/santé du capteur + pour chaque
        réglage ses bornes, son unité et son inscriptibilité RÉELLES. L'UI se
        construit là-dessus — elle ne suppose ni les noms, ni les unités, ni
        même l'existence d'un réglage (une ace 2 **mono** n'a pas de balance
        des blancs du tout : `available:false`, et la section disparaît)."""
        with self._param_lock:
            cap = self._exposure_cap_us()
            nodes = {}
            for key in ("exposure_auto", "exposure_time", "exposure_upper",
                        "auto_target", "gain_auto", "gain", "wb_auto"):
                nodes[key] = self._describe_node(key, self._resolve(key), cap)
            for key in _WB_CHANNELS:
                nodes[key] = self._describe_wb(key)
            nodes["exposure_extend"] = {
                "available": True, "writable": True, "type": "bool",
                "value": self._exposure_extend,
            }
            return {"device": self._describe_device(), "nodes": nodes}

    def _describe_node(self, key, node, exposure_cap):
        if node is None:
            return {"available": False, "writable": False, "name": None}
        info = {"available": True, "name": self._node_name(key),
                "type": self._node_kind(node)}
        try:
            info["writable"] = bool(node.IsWritable())
        except Exception:
            info["writable"] = False
        try:
            info["value"] = node.GetValue()
        except Exception:
            info["value"] = None
        if info["type"] == "enum":
            try:
                info["options"] = [s for s in node.GetSymbolics()]
            except Exception:
                info["options"] = []
            return info
        for attr, getter in (("min", "GetMin"), ("max", "GetMax")):
            try:
                info[attr] = getattr(node, getter)()
            except Exception:
                info[attr] = None
        try:
            info["inc"] = node.GetInc() if node.HasInc() else None
        except Exception:
            info["inc"] = None
        try:
            info["unit"] = node.GetUnit()
        except Exception:
            info["unit"] = ""
        # Le plafond d'exposition apparaît DANS le `max` rapporté (premier des
        # trois endroits) — sinon le curseur du panneau offrirait une plage que
        # l'écriture refuserait ensuite en silence. `hw_max` garde la borne
        # matérielle, pour que l'UI puisse proposer « étendre ».
        if exposure_cap is not None and key in ("exposure_time", "exposure_upper"):
            hw_max = info.get("max")
            if hw_max is not None and float(hw_max) > exposure_cap:
                info["hw_max"] = hw_max
                info["max"] = exposure_cap
                info["clamped"] = True
        return info

    def _describe_wb(self, key):
        ratio = self._resolve("wb_ratio")
        selector = self._resolve("wb_selector")
        if ratio is None or selector is None:
            return {"available": False, "writable": False, "name": None}
        try:
            selector.SetValue(_WB_CHANNELS[key])
        except Exception:
            return {"available": False, "writable": False, "name": None}
        info = self._describe_node("wb_ratio", ratio, None)
        info["name"] = f"{self._node_name('wb_ratio')}[{_WB_CHANNELS[key]}]"
        return info

    def _describe_device(self):
        def read(attr):
            node = getattr(self._camera, attr, None)
            if node is None:
                return None
            try:
                return node.GetValue()
            except Exception:
                return None

        ps_node = self._resolve("packet_size")
        try:
            packet_size = ps_node.GetValue() if ps_node is not None else None
        except Exception:
            packet_size = None
        return {
            "model": read("DeviceModelName"),
            "serial": read("DeviceSerialNumber") or self._serial_number,
            "vendor": read("DeviceVendorName"),
            "firmware": read("DeviceFirmwareVersion"),
            "width": self._geometry["Width"] if self._geometry else None,
            "height": self._geometry["Height"] if self._geometry else None,
            # Décalage capteur et pleine trame : sans eux, le recalage RGB↔profondeur
            # ne peut pas distinguer « flux pleine trame » de « ROI recadrée » et doit
            # refuser de projeter plutôt que de deviner (voir CALIBRATION.md).
            "offset_x": self._geometry.get("OffsetX") if self._geometry else None,
            "offset_y": self._geometry.get("OffsetY") if self._geometry else None,
            "sensor_width": self._geometry.get("WidthMax") if self._geometry else None,
            "sensor_height": self._geometry.get("HeightMax") if self._geometry else None,
            "pixel_format": read("PixelFormat"),
            "fps_requested": self._requested_fps(),
            "fps_resulting": self._resulting_fps(),
            # LE chiffre qui rend la leçon du GVSP auto-diagnosticable : le fps
            # côté client compte les doublons (la boucle vidéo rend la dernière
            # frame, ~48 tours/s pour une caméra à 30 fps), donc il ne peut PAS
            # montrer un capteur tombé à 11 fps par fragmentation de paquets.
            "fps_measured": round(self._fps_measured, 2),
            "packet_size": packet_size,
            "temperature_c": self._read_value("temperature"),
            "exposure_cap_us": self._exposure_cap_us(),
        }

    # --- Boucle de capture -------------------------------------------------

    def _wait_for_first_frame(self):
        deadline = time.monotonic() + _WARMUP_TIMEOUT_S
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest_frame is not None:
                    return True
            time.sleep(0.05)
        return False

    def _read_loop(self):
        while self._running:
            try:
                grab_result = self._camera.RetrieveResult(
                    _GRAB_TIMEOUT_MS, pylon.TimeoutHandling_ThrowException
                )
            except Exception:
                if self._running:
                    logger.exception("Échec RetrieveResult — nouvelle tentative")
                continue
            try:
                # `StopGrabbing()` (voir stop()) peut interrompre un
                # `RetrieveResult` en plein vol depuis l'autre thread : le
                # résultat rendu référence alors une capture nulle, et
                # `GrabSucceeded()` lève `_genicam.RuntimeException: No grab
                # result data is referenced` plutôt que de renvoyer False —
                # observé en conditions réelles sur la acA1300-75gc. Vérifier
                # `_running` avant d'y toucher évite ce crash à l'arrêt, sans
                # avaler de vraies erreurs pendant le fonctionnement normal.
                if self._running and grab_result.GrabSucceeded():
                    frame_bgr = self._converter.Convert(grab_result).GetArray()
                    with self._lock:
                        self._latest_frame = frame_bgr
                        # Horloge MURALE, même base que `/time` et que
                        # `BlazeCameraCapture.read_range` : l'appariement de
                        # l'assistant d'étalonnage compare les horodatages de
                        # DEUX PROCESS, ce qu'une horloge monotone (dont
                        # l'origine est propre à chaque process) rendrait
                        # incomparable. `time.monotonic` reste la bonne horloge
                        # pour les durées, et c'est ce que `_count_frame`
                        # utilise juste en dessous.
                        self._latest_ts_ms = time.time() * 1000.0
                        # Le compteur est incrémenté SOUS LE MÊME VERROU que la
                        # publication de la frame : `read_latest()` rend les
                        # deux ensemble, et un compteur mis à jour juste après
                        # la libération du verrou lui ferait apparier une frame
                        # neuve à l'ancien numéro. `_count_frame` ne touche que
                        # des compteurs, donc le verrou n'est pas retenu plus
                        # longtemps de façon mesurable.
                        self._count_frame()
            except Exception:
                if self._running:
                    logger.exception("Échec lors du traitement d'un résultat de capture")
            finally:
                grab_result.Release()

    def _count_frame(self):
        # Cadence RÉELLEMENT reçue du capteur, mesurée ici et nulle part
        # ailleurs : c'est le seul endroit où l'on compte des frames NEUVES.
        self._frame_count += 1
        self._fps_n += 1
        elapsed = time.monotonic() - self._fps_t0
        if elapsed >= _FPS_WINDOW_S:
            self._fps_measured = self._fps_n / elapsed
            self._fps_n, self._fps_t0 = 0, time.monotonic()

    @property
    def width(self):
        """Largeur réellement configurée sur la caméra — peut différer de
        la valeur demandée au constructeur (clampée aux bornes du capteur,
        voir `_configure`)."""
        return self._camera.Width.GetValue()

    @property
    def height(self):
        """Hauteur réellement configurée — mêmes réserves que `width`."""
        return self._camera.Height.GetValue()

    @property
    def frame_count(self):
        """Nombre de frames reçues du capteur depuis l'ouverture."""
        return self._frame_count

    @property
    def fps_measured(self):
        """Cadence réelle du capteur (fenêtre glissante de `_FPS_WINDOW_S`)."""
        return self._fps_measured

    def read(self):
        """Même contrat que `cv2.VideoCapture.read()` : `(ok, frame_bgr)`,
        ou `(False, None)` si aucune frame n'a encore été capturée.

        NE BLOQUE JAMAIS : rend une copie de la dernière frame reçue, même si
        c'est la même qu'au tour précédent. La boucle appelante est donc
        cadencée par la contre-pression d'ffmpeg, pas par la caméra."""
        with self._lock:
            if self._latest_frame is None:
                return False, None
            return True, self._latest_frame.copy()

    def read_latest(self):
        """`(compteur, frame_bgr | None)` — comme `read()`, mais en disant DE
        QUELLE frame il s'agit.

        `read()` ne porte aucun numéro de séquence : un appelant qui sonde ne
        peut pas distinguer une frame neuve d'une frame re-servie. C'est sans
        conséquence pour le pipeline vidéo (qui veut justement toujours la plus
        fraîche, doublons compris), mais un enregistreur qui ne saurait pas
        faire la différence horodaterait des doublons comme s'ils étaient des
        mesures distinctes — voir `record_session.rgb_poller`.

        Le compteur et la frame sont lus sous LE MÊME verrou. Sonder la
        propriété `frame_count` puis appeler `read()` créerait une course entre
        les deux appels, donc précisément l'erreur d'horodatage qu'on cherche à
        éviter. C'est l'équivalent de `BlazeCameraCapture.read_range`, qui rend
        son `seq` pour la même raison.
        """
        with self._lock:
            if self._latest_frame is None:
                return self._frame_count, None
            return self._frame_count, self._latest_frame.copy()

    def read_latest_stamped(self):
        """`(compteur, frame_bgr | None, ts_ms)` — `read_latest()` plus l'instant
        d'ARRIVÉE de la frame, en millisecondes d'horloge murale.

        Ajouté pour l'assistant d'étalonnage : CALIBRATION.md §6.2 rejette une
        paire dont les deux prises s'écartent de plus de ~60 ms, et sans cet
        horodatage cette règle mesurerait l'instant où le lien a SONDÉ la
        caméra, pas celui où la frame est arrivée — c'est-à-dire la latence du
        sondeur, qui n'a rien à voir avec la simultanéité des deux capteurs.

        À dire franchement : ces 60 ms bornent l'arrivée côté hôte, pas
        l'instant d'exposition. Sans trigger matériel commun entre les deux
        caméras (`capture_images.py` en a un, l'assistant n'en a pas), il
        n'existe pas de meilleur observable — mieux vaut le savoir que croire
        mesurer l'exposition.

        `read_latest()` est laissé strictement intact : `record_session.py` en
        dépend, et lui ajouter une troisième valeur de retour casserait son
        dépaquetage.
        """
        with self._lock:
            if self._latest_frame is None:
                return self._frame_count, None, self._latest_ts_ms
            return (self._frame_count, self._latest_frame.copy(),
                    self._latest_ts_ms)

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

    # Alias pour rester interchangeable avec cv2.VideoCapture dans du code
    # qui appellerait `.release()` plutôt que `.stop()`.
    release = stop

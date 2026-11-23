"""Client WebSocket PARTAGÉ vers `/ws/gimbal` de `server.py`.

`/ws/gimbal` est le seul canal qui traverse la frontière de process entre le
serveur web et le publisher (qui, lui, détient la caméra). Deux participants
l'utilisent aujourd'hui depuis `mediamtx_publisher.py` :

  * `tracking_link.TrackingLink` — résultats de suivi (rôle `tracker`) ;
  * `camera_link.CameraControlLink` — réglages caméra (rôle `camera`).

Un SEUL socket les porte tous les deux : le serveur diffuse de toute façon
l'état complet (gimbal + suivi + caméra) dans le même message périodique, donc
ouvrir deux connexions ne ferait que doubler le trafic descendant.

Ce module n'importe NI `cv2` NI `tracker_server` : c'est ce qui permet un
déploiement « caméra pilotable, sans suivi » (`SERVER_TRACKING=0`) sans tirer
OpenCV ni les moteurs de vision — même prudence que l'import différé de
`tracking_link` dans `mediamtx_publisher.py`.

Deux différences avec le client qu'il remplace (celui qui vivait dans
`TrackingLink`) :

  * `_rx` diffuse le dict COMPLET à tous les participants — l'ancien jetait
    tout ce qui n'avait pas de `track_command`, ce qui rendait `camera_command`
    invisible ;
  * `_tx` scrute à cadence FIXE (`TX_HZ`) — l'ancien battait au rythme du
    suivi, qui n'existe plus quand le suivi est coupé alors que la caméra,
    elle, doit continuer de rapporter son état.

Un `hello` est renvoyé POUR CHAQUE rôle à chaque (re)connexion : c'est ce qui
permet au serveur de savoir quels participants sont vivants (`camera_link`,
`track_engine`) après une coupure.
"""
import asyncio
import json
import logging
import threading
import time

import aiohttp

logger = logging.getLogger("server_link")

RETRY_S = 1.0              # même valeur que la reconnexion de useGimbalLink.ts
FAIL_LOG_EVERY_S = 60.0    # limite de débit des logs d'échec (process 24/7)
TX_HZ = 20.0               # cadence de scrutation des emplacements sortants


class Slot:
    """Emplacement d'émission d'un participant + son rôle.

    Le producteur (thread de suivi, thread caméra) appelle `publish()` ; le
    thread réseau scrute et envoie. Un emplacement VERSIONNÉ plutôt qu'une
    file : rien à ordonnancer entre threads sur le chemin chaud, et le débit se
    borne naturellement à `TX_HZ` — le dernier état écrase les précédents, ce
    qui est exactement le comportement voulu pour un état (pas pour des
    événements).
    """

    def __init__(self, role, hello=None, on_message=None):
        self.role = role
        self._hello = dict(hello or {})
        self._on_message = on_message
        self._lock = threading.Lock()
        self._seq = 0
        self._wire = None

    def bind(self, on_message):
        """Branche le callback de réception APRÈS coup. Nécessaire parce que
        le participant se construit AVEC son slot : le callback est une méthode
        liée, elle n'existe donc pas encore au moment du `register()`."""
        self._on_message = on_message

    def hello_message(self):
        return {"cmd": "hello", "role": self.role, **self._hello}

    def publish(self, wire):
        with self._lock:
            self._seq += 1
            self._wire = wire

    # --- appelé par le thread réseau uniquement ---------------------------

    def _take(self, last_seq):
        """Rend `(seq, wire)` s'il y a du neuf depuis `last_seq`, sinon
        `(last_seq, None)`."""
        with self._lock:
            if self._wire is None or self._seq == last_seq:
                return last_seq, None
            return self._seq, self._wire

    def _deliver(self, data):
        if self._on_message is None:
            return
        try:
            self._on_message(data)
        except Exception:
            logger.exception("Participant %r : échec du traitement d'un message", self.role)


class ServerLink:
    def __init__(self, url, hz=TX_HZ):
        self._url = url
        self._period = 1.0 / float(hz)
        self._slots = []
        self._running = False
        self._thread = None
        self._loop = None
        self._stop_evt = None
        self._last_fail_log = 0.0
        self._fail_logged = False
        self._connected = False

    # --- API ---------------------------------------------------------------

    def register(self, role, hello=None, on_message=None):
        """Ajoute un participant. À appeler AVANT `start()` : les `hello` sont
        émis à l'ouverture du socket, et le serveur arbitre les rôles dessus."""
        slot = Slot(role, hello, on_message)
        self._slots.append(slot)
        return slot

    @property
    def connected(self):
        return self._connected

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._main, name="lien-serveur", daemon=True)
        self._thread.start()
        logger.info("Lien serveur démarré vers %s (rôles : %s)",
                    self._url, ", ".join(s.role for s in self._slots) or "aucun")

    def stop(self, timeout=2.0):
        self._running = False
        if self._loop is not None and self._stop_evt is not None:
            try:
                self._loop.call_soon_threadsafe(self._stop_evt.set)
            except RuntimeError:
                pass                          # boucle déjà fermée
        if self._thread is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                logger.warning("Le thread réseau du lien serveur ne s'est pas arrêté à temps")
        logger.info("Lien serveur arrêté")

    # --- Thread réseau ------------------------------------------------------

    def _main(self):
        try:
            asyncio.run(self._run())
        except Exception:
            logger.exception("Le thread réseau du lien serveur s'est arrêté")

    def _log_failure(self, exc):
        now = time.monotonic()
        if not self._fail_logged:
            self._fail_logged = True
            self._last_fail_log = now
            logger.warning("Lien serveur indisponible (%s) — nouvelle tentative chaque %.0fs",
                           exc, RETRY_S)
        elif now - self._last_fail_log > FAIL_LOG_EVERY_S:
            self._last_fail_log = now
            logger.warning("Lien serveur toujours indisponible (%s)", exc)

    async def _run(self):
        self._loop = asyncio.get_running_loop()
        self._stop_evt = asyncio.Event()
        timeout = aiohttp.ClientTimeout(total=None, sock_connect=3, sock_read=None)
        async with aiohttp.ClientSession(timeout=timeout) as session:
            while self._running and not self._stop_evt.is_set():
                try:
                    async with session.ws_connect(self._url, heartbeat=20) as ws:
                        # Un hello PAR RÔLE, à CHAQUE reconnexion : le serveur
                        # oublie les rôles avec le socket.
                        for slot in self._slots:
                            await ws.send_json(slot.hello_message())
                        self._connected = True
                        if self._fail_logged:
                            logger.info("Lien serveur rétabli")
                            self._fail_logged = False
                        else:
                            logger.info("Lien serveur connecté à %s", self._url)
                        await self._pump(ws)
                except Exception as exc:      # connexion refusée, coupure, etc.
                    self._log_failure(exc)
                finally:
                    self._connected = False
                # Une coupure réseau n'ARRÊTE aucun participant : leurs
                # résultats ne sont simplement plus livrés, et la prochaine
                # diffusion du serveur re-fournira les commandes de référence.
                if self._running and not self._stop_evt.is_set():
                    try:
                        await asyncio.wait_for(self._stop_evt.wait(), timeout=RETRY_S)
                    except asyncio.TimeoutError:
                        pass

    async def _pump(self, ws):
        rx = asyncio.create_task(self._rx(ws))
        tx = asyncio.create_task(self._tx(ws))
        stop = asyncio.create_task(self._stop_evt.wait())
        try:
            await asyncio.wait({rx, tx, stop}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in (rx, tx, stop):
                task.cancel()
            await asyncio.gather(rx, tx, stop, return_exceptions=True)

    async def _rx(self, ws):
        async for msg in ws:
            if msg.type != aiohttp.WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
            except ValueError:
                continue
            # Le dict COMPLET va à TOUS les participants : c'est à chacun de
            # prélever la clé qui le concerne (`track_command`,
            # `camera_command`…). Filtrer ici, comme le faisait l'ancien
            # client, rendait tout nouveau canal invisible.
            for slot in self._slots:
                slot._deliver(data)

    async def _tx(self, ws):
        # Cadence FIXE, indépendante de celle des producteurs : le suivi peut
        # être coupé (aucune publication) sans arrêter les rapports caméra, et
        # inversement.
        last = {id(slot): 0 for slot in self._slots}
        while True:
            for slot in self._slots:
                seq, wire = slot._take(last[id(slot)])
                if wire is not None:
                    last[id(slot)] = seq
                    await ws.send_json(wire)
            await asyncio.sleep(self._period)

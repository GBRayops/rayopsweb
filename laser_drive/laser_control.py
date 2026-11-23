"""Contrôleur de tir laser — état partagé, règles de sûreté, chien de garde.

Seule autorité sur l'émission : le navigateur n'envoie que des INTENTIONS
(armer, tirer, exécuter un tracé) et un signal de présence (keepalive). Toute
anomalie coupe l'émission et pose une FAUTE qui bloque le tir jusqu'à
acquittement explicite par l'opérateur :

  - `keepalive`            : plus de signe de l'onglet tireur depuis KEEPALIVE_S
                             (onglet gelé, réseau coupé, navigateur planté) ;
  - `onglet_deconnecte`    : l'onglet tireur a fermé sa connexion ;
  - `driver`               : lien série perdu ou réponse incohérente ;
  - `verrou:<noms>`        : protection matérielle déclenchée (interlock…) ;
  - `emission_inattendue`  : le driver émet alors qu'on ne tire pas ;
  - `emission_interrompue` : le driver a cessé d'émettre pendant un tir ;
  - `inatteignable`        : un point du tracé sort du débattement tourelle.

La PROFONDEUR DE TIR (distance de visée, future focale) ne peut pas changer
pendant une émission : `set_fire_depth` est refusé, et server.py refuse aussi
toute nouvelle désignation (`turret_target`) tant que `busy`.

Les appels au driver sont bloquants : ils passent par un exécuteur à UN seul
fil, ce qui les sérialise sans verrou supplémentaire côté asyncio.
"""
import asyncio
import logging
import time
from concurrent.futures import ThreadPoolExecutor

from laser_drive.focus import set_focus_depth_mm
from laser_drive.sf6100_driver import LaserLinkError

logger = logging.getLogger("laser")

KEEPALIVE_S = 0.3          # silence max de l'onglet tireur avant coupure
GUARD_PERIOD_S = 0.02      # chien de garde + progression du tracé (50 Hz)
POLL_PERIOD_S = 0.2        # relecture de l'état du driver
RECONNECT_PERIOD_S = 2.0

DEFAULT_PARAMS = {"currentA": 1.0, "freqHz": 10.0, "durationMs": 10.0}
TRACE_CHECK_SAMPLES = 21


def lerp_trace(a, b, depth_a, depth_b, t):
    """Point du tracé à `t` ∈ [0, 1] : (x, y, profondeur) interpolés
    linéairement — la MÊME interpolation que l'exécution. Le repère est celui
    de l'appelant : server.py passe des points 3D de la caméra couleur (mm),
    la profondeur étant leur Z — le tracé est alors un segment droit en 3D."""
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, depth_a + (depth_b - depth_a) * t)


def check_trace_path(solve, a, b, depth_a, depth_b, samples=TRACE_CHECK_SAMPLES):
    """Vérifie AVANT exécution que tout le segment reste dans le débattement
    tourelle. `solve(x, y, depth_mm)` -> (azimut, élévation, atteignable,
    raison). Renvoie (ok, t du premier point hors limites ou None, raison)."""
    for i in range(samples):
        t = i / (samples - 1)
        _, _, reachable, reason = solve(*lerp_trace(a, b, depth_a, depth_b, t))
        if not reachable:
            return False, t, reason
    return True, None, None


class LaserController:
    def __init__(self, driver_factory, link_name, aim=None, solve=None, focus=set_focus_depth_mm,
                 clock=time.monotonic):
        """`driver_factory()` renvoie un driver NON ouvert (voir Sf6100Driver).
        `aim(x, y, depth_mm)` -> (atteignable, raison) : vise un point du tracé
        (bloquant, exécuteur par défaut) ; absent = tracé impossible.
        `solve(x, y, depth_mm)` -> (azimut, élévation, atteignable, raison) :
        calcul PUR, sans envoi moteur, pour vérifier un tracé avant de le lancer."""
        self._driver_factory = driver_factory
        self._aim = aim
        self._solve = solve
        self._focus = focus
        self._clock = clock
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="laser")
        self._driver = None
        self._last_connect_try = -RECONNECT_PERIOD_S
        self._aim_busy = False
        self._tasks = []
        # Incrémenté à CHAQUE commande d'émission (on/off) : une relecture
        # d'état commencée avant une transition décrit l'état d'AVANT et ne
        # doit pas être comparée à `firing` (voir poll_step).
        self._emit_gen = 0

        self.link = link_name
        self.connected = False
        self.armed = False
        self.firing = False              # émission COMMANDÉE (tir manuel ou tracé)
        self.owner = None                # connexion qui tient le tir
        self.fault = None
        self.fire_depth_mm = None
        self.params = dict(DEFAULT_PARAMS)
        self.current_limit_a = None
        self.trace = None
        self._last_keepalive = 0.0

    # --- Plomberie ----------------------------------------------------------

    async def _call(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self._executor, fn, *args)

    @property
    def busy(self) -> bool:
        return self.firing or self.trace is not None

    def snapshot(self) -> dict:
        trace = None
        if self.trace is not None:
            tr = self.trace
            trace = {"t": round(tr["t"], 4), "depthMm": round(tr["depthMm"], 1),
                     "depthA": tr["depthA"], "depthB": tr["depthB"]}
        return {
            "link": self.link, "connected": self.connected,
            "armed": self.armed, "firing": self.firing, "fault": self.fault,
            "fireDepthMm": self.fire_depth_mm, "params": self.params,
            "currentLimitA": self.current_limit_a, "trace": trace,
        }

    async def _connect(self) -> bool:
        self._last_connect_try = self._clock()
        try:
            # La fabrique ouvre le port série : elle peut échouer (absent).
            driver = await self._call(self._driver_factory)
            await self._call(driver.open)
            self.current_limit_a = await self._call(driver.current_limit_a)
            p = self.params
            p["currentA"] = min(p["currentA"], self.current_limit_a)
            await self._call(driver.configure, p["currentA"], p["freqHz"], p["durationMs"])
        except (LaserLinkError, OSError, ValueError) as e:
            logger.warning("Driver laser (%s) injoignable : %s", self.link, e)
            return False
        self._driver = driver
        self.connected = True
        logger.info("Driver laser (%s) prêt — plafond %.2f A", self.link, self.current_limit_a)
        return True

    def _link_lost(self, err) -> None:
        logger.error("Lien driver laser perdu : %s", err)
        self.connected = False
        self._driver = None

    async def _emit_on(self, context: str) -> None:
        self._emit_gen += 1
        try:
            await self._call(self._driver.emit_on)
            self.firing = True
            logger.info("Tir laser ON (%s)", context)
        finally:
            self._emit_gen += 1

    async def _emit_off(self, cause: str) -> None:
        # Chaque fin d'émission est journalisée avec sa cause : c'est ce qui
        # permet de distinguer un relâchement d'une coupure de sûreté.
        if self.firing:
            logger.info("Tir laser OFF (%s)", cause)
        self.firing = False
        if self._driver is None:
            return
        self._emit_gen += 1
        try:
            await self._call(self._driver.emit_off)
        except LaserLinkError as e:
            # Coupure NON confirmée : l'état réel du laser est inconnu.
            self._link_lost(e)
            if self.fault is None:
                self.fault = "driver"
        finally:
            self._emit_gen += 1

    async def _trip(self, reason: str) -> None:
        """Coupe, désarme, abandonne le tracé et pose la faute."""
        logger.error("SÉCURITÉ LASER — coupure : %s", reason)
        self.fault = reason
        self.trace = None
        self.armed = False
        self.owner = None
        await self._emit_off(reason)

    def _refuse_fire(self):
        if self.fault:
            return f"faute active ({self.fault})"
        if not self.connected:
            return "driver laser injoignable"
        if not self.armed:
            return "laser désarmé"
        return None

    # --- Commandes (renvoient None, ou la raison du refus) ------------------

    async def arm(self, on: bool):
        if not on:
            self.armed = False
            self.trace = None
            self.owner = None
            await self._emit_off("désarmement")
            return None
        if self.fault:
            return f"faute active ({self.fault})"
        if not self.connected:
            return "driver laser injoignable"
        self.armed = True
        return None

    async def fire(self, on: bool, owner):
        if not on:
            # Tout relâchement coupe, quelle que soit la connexion : en cas de
            # doute, l'arrêt l'emporte toujours.
            if self.firing and self.trace is None:
                self.owner = None
                await self._emit_off("relâchement")
            return None
        if self.firing:
            return None
        reason = self._refuse_fire()
        if reason:
            return reason
        if self.trace is not None:
            return "tracé en cours"
        if self.fire_depth_mm is None:
            return "aucune profondeur de tir désignée"
        try:
            await self._emit_on(f"manuel, profondeur {self.fire_depth_mm:.0f} mm")
        except LaserLinkError as e:
            self._link_lost(e)
            await self._trip("driver")
            return "driver laser injoignable"
        self.owner = owner
        self._last_keepalive = self._clock()
        return None

    def keepalive(self, owner) -> None:
        if owner is self.owner:
            self._last_keepalive = self._clock()

    async def set_params(self, current_a: float, freq_hz: float, duration_ms: float):
        if self.busy:
            return "réglages verrouillés pendant le tir"
        if not self.connected:
            return "driver laser injoignable"
        if self.current_limit_a is not None and current_a > self.current_limit_a:
            return f"courant au-delà du plafond matériel ({self.current_limit_a:.2f} A)"
        try:
            await self._call(self._driver.configure, current_a, freq_hz, duration_ms)
        except ValueError as e:
            return str(e)
        except LaserLinkError as e:
            self._link_lost(e)
            await self._trip("driver")
            return "driver laser injoignable"
        self.params = {"currentA": current_a, "freqHz": freq_hz, "durationMs": duration_ms}
        logger.info("Réglages laser appliqués : %.2f A, %.1f Hz, %.1f ms", current_a, freq_hz, duration_ms)
        return None

    def set_fire_depth(self, depth_mm: float):
        if self.busy:
            return "profondeur verrouillée pendant le tir"
        if not depth_mm > 0:
            return "profondeur invalide"
        self.fire_depth_mm = float(depth_mm)
        self._focus(self.fire_depth_mm)
        return None

    async def run_trace(self, owner, a, b, depth_a: float, depth_b: float, duration_s: float):
        """`a`/`b` : (x, y) des extrémités dans le repère de `aim`/`solve` (voir
        lerp_trace) ; profondeurs en mm, interpolées linéairement avec eux."""
        if self._aim is None:
            return "tracé indisponible (visée tourelle absente)"
        reason = self._refuse_fire()
        if reason:
            return reason
        if self.busy:
            return "tir déjà en cours"
        if not (depth_a > 0 and depth_b > 0 and duration_s > 0):
            return "paramètres de tracé invalides"
        if self._solve is not None:
            # Refus AVANT tout mouvement : découvrir la limite au premier point
            # visé poserait une faute pour une simple erreur de désignation.
            ok, t, why = check_trace_path(self._solve, (float(a[0]), float(a[1])),
                                          (float(b[0]), float(b[1])), depth_a, depth_b)
            if not ok:
                return f"tracé hors débattement à {t * 100:.0f} % : {why}"
        self.trace = {
            "a": (float(a[0]), float(a[1])), "b": (float(b[0]), float(b[1])),
            "depthA": float(depth_a), "depthB": float(depth_b), "durationS": float(duration_s),
            "start": None, "t": 0.0, "depthMm": float(depth_a),
        }
        self.owner = owner
        self._last_keepalive = self._clock()
        # La profondeur de tir SUIT le profil pendant le tracé ; figée au point
        # B à la fin (c'est là que la tourelle reste pointée).
        return None

    async def abort_trace(self) -> None:
        if self.trace is not None:
            self.trace = None
            self.owner = None
            await self._emit_off("tracé interrompu par l'opérateur")

    async def clear_fault(self):
        if self.fault is None:
            return None
        if not self.connected and not await self._connect():
            return "driver laser injoignable"
        try:
            status = await self._call(self._driver.read_status)
        except LaserLinkError as e:
            self._link_lost(e)
            return "driver laser injoignable"
        if status.lock.active():
            return f"protection toujours active ({', '.join(status.lock.active())})"
        logger.info("Faute laser acquittée (%s)", self.fault)
        self.fault = None
        return None

    async def owner_gone(self, owner) -> None:
        if owner is not None and owner is self.owner:
            await self._trip("onglet_deconnecte")

    async def shutdown(self) -> None:
        for t in self._tasks:
            t.cancel()
        self.trace = None
        if self._driver is not None:
            driver = self._driver
            self._driver = None
            self.firing = False
            await self._call(driver.close)
        self._executor.shutdown(wait=False)

    # --- Chien de garde -----------------------------------------------------

    def start(self) -> None:
        loop = asyncio.get_running_loop()
        self._tasks = [loop.create_task(self._loop(self.guard_step, GUARD_PERIOD_S)),
                       loop.create_task(self._loop(self.poll_step, POLL_PERIOD_S))]

    async def _loop(self, step, period):
        # Deux boucles séparées : une relecture série lente (~100 ms sur le
        # matériel) ne doit jamais retarder la détection d'un keepalive perdu.
        while True:
            try:
                await step()
            except asyncio.CancelledError:
                raise
            except Exception:
                logger.exception("Échec du chien de garde laser — nouvelle tentative")
            await asyncio.sleep(period)

    async def guard_step(self) -> None:
        now = self._clock()
        if self.busy and now - self._last_keepalive > KEEPALIVE_S:
            await self._trip("keepalive")
            return
        if self.trace is not None:
            await self._step_trace(now)

    async def _step_trace(self, now) -> None:
        tr = self.trace
        if tr["start"] is not None:
            tr["t"] = min(1.0, (now - tr["start"]) / tr["durationS"])
        if tr["t"] >= 1.0:
            self.fire_depth_mm = tr["depthB"]
            self.trace = None
            self.owner = None
            await self._emit_off("tracé terminé")
            return
        if self._aim_busy:
            return  # un envoi tourelle à la fois ; le suivant prendra le t courant
        x, y, depth = lerp_trace(tr["a"], tr["b"], tr["depthA"], tr["depthB"], tr["t"])
        tr["depthMm"] = depth
        self._aim_busy = True
        try:
            reachable, reason = await asyncio.get_running_loop().run_in_executor(
                None, self._aim, x, y, depth)
        finally:
            self._aim_busy = False
        if self.trace is not tr:
            return  # interrompu pendant l'envoi
        if not reachable:
            await self._trip(f"inatteignable ({reason})")
            return
        if tr["start"] is None:
            # Émission seulement une fois le PREMIER point visé : pas de tir
            # pendant le déplacement initial vers A.
            try:
                await self._emit_on(
                    f"tracé {tr['depthA']:.0f} → {tr['depthB']:.0f} mm en {tr['durationS']:.1f} s")
            except LaserLinkError as e:
                self._link_lost(e)
                await self._trip("driver")
                return
            tr["start"] = self._clock()

    async def poll_step(self) -> None:
        if not self.connected:
            if self._clock() - self._last_connect_try >= RECONNECT_PERIOD_S:
                await self._connect()
            return
        gen = self._emit_gen
        try:
            status = await self._call(self._driver.read_status)
        except LaserLinkError as e:
            self._link_lost(e)
            await self._trip("driver")
            return
        locks = status.lock.active()
        if locks:
            if self.fault is None or self.busy:
                await self._trip("verrou:" + ",".join(locks))
            return
        if gen != self._emit_gen or gen % 2:
            return  # transition d'émission en cours ou survenue pendant la lecture
        if status.state.started and not self.firing:
            await self._trip("emission_inattendue")
        elif self.firing and not status.state.started:
            await self._trip("emission_interrompue")

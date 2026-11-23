"""Driver laser SF6100 — interface utilisée par le contrôleur de tir.

Le transport est injecté : un `serial.Serial` ouvert sur le vrai port, ou
`FakeSf6100Port` (émulateur, voir fake_sf6100.py). Le driver ne fait AUCUNE
différence entre les deux : c'est ce qui rend le chemin protocolaire testable
sans matériel, et le passage au réel limité à une variable d'environnement.

Tout est BLOQUANT (lectures série avec délais) : depuis asyncio, l'appeler
exclusivement via l'exécuteur du contrôleur, jamais dans une coroutine.
"""
import logging
import threading
import time
from dataclasses import dataclass

import serial

from laser_drive import sf6100_protocol as p

logger = logging.getLogger("laser.sf6100")


class LaserLinkError(Exception):
    """Lien série perdu ou driver muet/incohérent. Le laser doit être tenu pour
    dans un état INCONNU : l'appelant coupe et passe en faute."""


@dataclass(frozen=True)
class LaserStatus:
    state: p.DriverState
    lock: p.LockStatus


class Sf6100Driver:
    def __init__(self, transport, settle_s: float = 0.05):
        # `settle_s` : délai laissé au pont USB-série pour tamponner la
        # réponse d'un J. Le matériel en a besoin ; l'émulateur passe 0.
        self._port = transport
        self._settle_s = settle_s
        self._lock = threading.Lock()

    # --- E/S bas niveau -----------------------------------------------------

    def _write(self, frame: bytes) -> None:
        try:
            self._port.write(frame)
        except (serial.SerialException, OSError) as e:
            raise LaserLinkError(f"écriture série impossible : {e}") from e

    def _read(self, param: str) -> int:
        frame = p.encode_get(param)
        try:
            # Purge d'éventuels octets résiduels (écho P réactivé, réponse
            # tardive d'une commande précédente) avant d'attendre la nôtre.
            self._port.reset_input_buffer()
            self._port.write(frame)
            if self._settle_s:
                time.sleep(self._settle_s)
            line = ""
            # Jusqu'à deux retransmissions : délai de sauvegarde flash du
            # driver (~300 ms, réponse vide) ou écho P périmé intercalé.
            for attempt in range(3):
                line = self._port.read_until(b"\r").decode("ascii", "replace").strip()
                if line and p.is_reply_for(line, param):
                    break
                if attempt < 2:
                    self._port.reset_input_buffer()
                    self._port.write(frame)
                    if self._settle_s:
                        time.sleep(self._settle_s * 2)
        except (serial.SerialException, OSError) as e:
            raise LaserLinkError(f"lecture série impossible : {e}") from e
        try:
            return p.parse_reply(line, param)
        except p.ProtocolError as e:
            raise LaserLinkError(str(e)) from e

    def _set_state(self, value_hex: str) -> None:
        self._write(p.encode_set_raw(p.CMD_STATE, value_hex))

    def _write_verified(self, param: str, reg: int, label: str) -> None:
        self._write(p.encode_set(param, reg))
        if self._settle_s:
            time.sleep(self._settle_s / 2)
        back = self._read(param)
        if back != reg:
            raise LaserLinkError(f"{label} refusé par le driver (écrit {reg}, relu {back})")

    # --- Interface du contrôleur -------------------------------------------

    def open(self) -> int:
        """Vérifie que le driver répond, force l'écho P muet, passe en commande
        interne (activation ET courant) et coupe l'émission. Renvoie l'ID
        appareil."""
        with self._lock:
            try:
                self._port.reset_input_buffer()
            except (serial.SerialException, OSError) as e:
                raise LaserLinkError(f"port inutilisable : {e}") from e
            device_id = self._read(p.CMD_DEVICE_ID)
            self._write(p.encode_set_raw(p.CMD_PROTOCOL_EXT, p.PROTOCOL_EXT_SILENT))
            if self._settle_s:
                # L'écho éventuel de CETTE commande est jeté avec la purge.
                time.sleep(self._settle_s * 3)
            self._port.reset_input_buffer()
            self._set_state(p.STATE_STOP)
            self._set_state(p.STATE_ENABLE_INTERNAL)
            self._set_state(p.STATE_CURRENT_INTERNAL)
            logger.info("Driver laser ouvert (ID appareil 0x%04X)", device_id)
            return device_id

    def close(self) -> None:
        """Coupe TOUJOURS l'émission avant de fermer, même en cas d'erreur."""
        with self._lock:
            try:
                self._set_state(p.STATE_STOP)
            except LaserLinkError:
                logger.warning("Coupure avant fermeture impossible : lien déjà perdu")
            try:
                self._port.close()
            except (serial.SerialException, OSError):
                pass

    def configure(self, current_a: float, freq_hz: float, duration_ms: float) -> None:
        for value, (lo, hi), label in (
            (current_a, p.CURRENT_RANGE_A, "courant"),
            (freq_hz, p.FREQUENCY_RANGE_HZ, "fréquence"),
            (duration_ms, p.DURATION_RANGE_MS, "durée"),
        ):
            if not lo <= value <= hi:
                raise ValueError(f"{label} hors bornes : {value} (attendu {lo}..{hi})")
        with self._lock:
            self._write_verified(p.CMD_CURRENT, p.amps_to_reg(current_a), "courant")
            self._write_verified(p.CMD_FREQUENCY, p.hz_to_reg(freq_hz), "fréquence")
            self._write_verified(p.CMD_DURATION, p.ms_to_reg(duration_ms), "durée")

    def emit_on(self) -> None:
        with self._lock:
            self._set_state(p.STATE_START)

    def emit_off(self) -> None:
        with self._lock:
            self._set_state(p.STATE_STOP)

    def read_status(self) -> LaserStatus:
        with self._lock:
            state = p.decode_state(self._read(p.CMD_STATE))
            lock = p.decode_lock(self._read(p.CMD_LOCK_STATUS))
        return LaserStatus(state=state, lock=lock)

    def current_limit_a(self) -> float:
        """Plafond de courant fixé par le potentiomètre matériel du driver."""
        with self._lock:
            return p.reg_to_amps(self._read(p.CMD_CURRENT_MAX))

"""Émulateur du driver SF6100 au niveau OCTETS — remplace le port série.

Il répond aux trames P/J comme le matériel (voir sf6100_protocol.py), garde
ses registres en mémoire et journalise chaque changement d'émission. Branché
sous `Sf6100Driver`, il fait passer par le VRAI code du driver : c'est ce que
signifie `LASER_BACKEND=mock`.

`inject_fault` / `force_started` servent aux tests et aux essais de sécurité
(faire déclencher le chien de garde sans matériel).
"""
import logging
import threading
from collections import deque

import serial

from laser_drive import sf6100_protocol as p

logger = logging.getLogger("laser.fake")

DEVICE_ID = 0x6100
DEFAULT_CURRENT_MAX_A = 15.0

_LOCK_BITS = {
    "interlock": p.LOCK_INTERLOCK,
    "crowbar": p.LOCK_CROWBAR,
    "overcurrent": p.LOCK_OVERCURRENT,
    "overheat": p.LOCK_OVERHEAT,
    "ntc": p.LOCK_NTC,
}


class FakeSf6100Port:
    def __init__(self, current_max_a: float = DEFAULT_CURRENT_MAX_A):
        self._mutex = threading.Lock()
        self._rx = deque()          # lignes en attente de lecture (réponses J)
        self._link_down = False
        self.is_open = True
        self.lock_bits = 0
        self.started = False
        self.enable_internal = False
        self.current_internal = False
        self.regs = {
            p.CMD_CURRENT: 0,
            p.CMD_CURRENT_MIN: 0,
            p.CMD_CURRENT_MAX: p.amps_to_reg(current_max_a),
            p.CMD_FREQUENCY: p.hz_to_reg(10.0),
            p.CMD_DURATION: p.ms_to_reg(10.0),
            p.CMD_DEVICE_ID: DEVICE_ID,
            p.CMD_SERIAL_NUMBER: 1,
            p.CMD_PROTOCOL_EXT: 0,
            p.CMD_NTC_TEMP: 250,
            p.CMD_PCB_TEMP: 300,
        }

    # --- Injection de défauts ----------------------------------------------

    def inject_fault(self, kind: str) -> None:
        """`link` : le port lève SerialException ; sinon un bit de verrou
        (interlock, crowbar, overcurrent, overheat, ntc). Un verrou coupe
        l'émission, comme la protection matérielle."""
        with self._mutex:
            if kind == "link":
                self._link_down = True
            else:
                self.lock_bits |= _LOCK_BITS[kind]
                self.started = False
        logger.warning("Défaut simulé injecté : %s", kind)

    def clear_faults(self) -> None:
        with self._mutex:
            self._link_down = False
            self.lock_bits = 0

    def force_started(self) -> None:
        """Émission sans commande (défaillance hypothétique du driver)."""
        with self._mutex:
            self.started = True

    # --- Interface « serial.Serial » utilisée par Sf6100Driver --------------

    def _check(self) -> None:
        if self._link_down or not self.is_open:
            raise serial.SerialException("port simulé déconnecté")

    def write(self, data: bytes) -> int:
        with self._mutex:
            self._check()
            for frame in data.decode("ascii").split("\r"):
                if frame:
                    self._handle(frame.strip())
            return len(data)

    def read_until(self, expected: bytes = b"\r") -> bytes:
        with self._mutex:
            self._check()
            return self._rx.popleft() if self._rx else b""

    def reset_input_buffer(self) -> None:
        with self._mutex:
            self._check()
            self._rx.clear()

    def close(self) -> None:
        self.is_open = False

    # --- Automate --------------------------------------------------------

    def _state_reg(self) -> int:
        v = p.BIT_POWERED
        if self.started:
            v |= p.BIT_STARTED
        if self.current_internal:
            v |= p.BIT_CURRENT_INT
        if self.enable_internal:
            v |= p.BIT_ENABLE_INT
        return v

    def _handle(self, frame: str) -> None:
        kind, body = frame[0], frame[1:]
        if kind == "J":
            param = body[:4]
            if param == p.CMD_STATE:
                value = self._state_reg()
            elif param == p.CMD_LOCK_STATUS:
                value = self.lock_bits
            elif param in self.regs:
                value = self.regs[param]
            else:
                self._rx.append(b"K0000 0000\r")
                return
            self._rx.append(f"K{param} {value:04X}\r".encode("ascii"))
        elif kind == "P":
            param, _, value_hex = body.partition(" ")
            value = int(value_hex, 16)
            if param == p.CMD_STATE:
                self._apply_state(value_hex)
            elif param in (p.CMD_CURRENT_MIN, p.CMD_CURRENT_MAX, p.CMD_DEVICE_ID):
                return  # lecture seule : ignoré, comme le matériel
            elif param == p.CMD_CURRENT and value > self.regs[p.CMD_CURRENT_MAX]:
                return  # au-delà du potentiomètre : refusé (la relecture le révèle)
            else:
                self.regs[param] = value
        else:
            self._rx.append(b"E0001\r")

    def _apply_state(self, value_hex: str) -> None:
        if value_hex == p.STATE_START:
            if self.lock_bits or not self.enable_internal:
                return
            if not self.started:
                logger.info("[SIMULÉ] Émission laser ON (%.2f A, %.1f Hz, %.1f ms)",
                            p.reg_to_amps(self.regs[p.CMD_CURRENT]),
                            p.reg_to_hz(self.regs[p.CMD_FREQUENCY]),
                            p.reg_to_ms(self.regs[p.CMD_DURATION]))
            self.started = True
        elif value_hex == p.STATE_STOP:
            if self.started:
                logger.info("[SIMULÉ] Émission laser OFF")
            self.started = False
        elif value_hex == p.STATE_ENABLE_INTERNAL:
            self.enable_internal = True
        elif value_hex == p.STATE_ENABLE_EXTERNAL:
            self.enable_internal = False
        elif value_hex == p.STATE_CURRENT_INTERNAL:
            self.current_internal = True
        elif value_hex == p.STATE_CURRENT_EXTERNAL:
            self.current_internal = False

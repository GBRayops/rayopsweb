"""Protocole texte du driver laser SF6100 — fonctions pures, aucune E/S.

UART 115200 8N1. Deux types de trames, terminées par `\\r` (pas `\\n`) :
  - `P<param> <valeur>\\r` écrit un registre (silencieux, écho désactivé) ;
  - `J<param>\\r` lit un registre, réponse `K<param> <valeur>\\r`.
Paramètres et valeurs : 4 chiffres hexadécimaux. `E000x` = erreur appareil,
`K0000 0000` = paramètre inexistant sur ce modèle.

Référence : le script de test fourni avec le driver (`sf6100_serial.py` à la
racine) — les constantes ci-dessous en sont reprises telles quelles. Tenues à
part du transport pour que le driver réel ET l'émulateur (`fake_sf6100.py`)
parlent exactement la même langue.
"""
from dataclasses import dataclass

# Registres (unités entre parenthèses)
CMD_FREQUENCY = "0100"          # fréquence QCW (0,1 Hz)
CMD_FREQUENCY_MIN = "0101"
CMD_FREQUENCY_MAX = "0102"
CMD_DURATION = "0200"           # durée de pulse (0,1 ms)
CMD_DURATION_MIN = "0201"
CMD_DURATION_MAX = "0202"
CMD_CURRENT = "0300"            # consigne de courant (0,01 A)
CMD_CURRENT_MIN = "0301"        # lecture seule
CMD_CURRENT_MAX = "0302"        # lecture seule — potentiomètre matériel
CMD_CURRENT_MEASURED = "0307"   # courant mesuré (0,1 A)
CMD_VOLTAGE_MEASURED = "0407"   # tension mesurée (0,1 V)
CMD_STATE = "0700"              # état (masque de bits) / commandes d'état
CMD_SERIAL_NUMBER = "0701"
CMD_DEVICE_ID = "0702"
CMD_PROTOCOL_EXT = "0704"       # protocole étendu (bit 2 = écho des P)
CMD_LOCK_STATUS = "0800"        # verrous / protections (masque de bits)
CMD_NTC_TEMP = "0AE4"           # température NTC (0,1 °C)
CMD_PCB_TEMP = "0AF4"           # température carte (0,1 °C)

# Valeurs écrites dans CMD_STATE
STATE_START = "0008"
STATE_STOP = "0010"
STATE_CURRENT_INTERNAL = "0020"
STATE_CURRENT_EXTERNAL = "0040"
STATE_ENABLE_EXTERNAL = "0200"
STATE_ENABLE_INTERNAL = "0400"

# Écho des commandes P désactivé. Le réglage est mémorisé en flash par le
# driver : un logiciel tiers qui l'a activé le laisse actif après un cycle
# d'alimentation, d'où son envoi systématique à l'ouverture.
PROTOCOL_EXT_SILENT = "0010"

# Bits lus dans CMD_STATE
BIT_POWERED = 0x0001
BIT_STARTED = 0x0002
BIT_CURRENT_INT = 0x0004
BIT_ENABLE_INT = 0x0010
BIT_NTC_DENIED = 0x0040
BIT_INTERLOCK_DENIED = 0x0080

# Bits lus dans CMD_LOCK_STATUS
LOCK_INTERLOCK = 0x0002
LOCK_CROWBAR = 0x0004
LOCK_OVERCURRENT = 0x0008
LOCK_OVERHEAT = 0x0010
LOCK_NTC = 0x0020

# Bornes acceptées par le driver
CURRENT_RANGE_A = (0.0, 25.0)
FREQUENCY_RANGE_HZ = (0.0, 500.0)     # 0 = continu (CW)
DURATION_RANGE_MS = (2.0, 5000.0)


class ProtocolError(Exception):
    """Réponse absente, malformée, d'erreur, ou pour un autre registre."""


def encode_set(param: str, value: int) -> bytes:
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f"valeur hors 16 bits : {value}")
    return f"P{param} {value:04X}\r".encode("ascii")


def encode_set_raw(param: str, value_hex: str) -> bytes:
    """Pour les valeurs d'état déjà exprimées en hexadécimal (STATE_*)."""
    return f"P{param} {value_hex}\r".encode("ascii")


def encode_get(param: str) -> bytes:
    return f"J{param}\r".encode("ascii")


def is_reply_for(line: str, param: str) -> bool:
    """Vrai si `line` clôt une lecture de `param` (valeur, erreur ou absence).
    Faux pour un écho P périmé — l'appelant doit alors relire."""
    return line.startswith(f"K{param}") or line.startswith("E") or line.startswith("K0000")


def parse_reply(line: str, param: str) -> int:
    line = line.strip()
    if not line:
        raise ProtocolError(f"aucune réponse pour {param}")
    if line.startswith("E"):
        raise ProtocolError(f"erreur appareil {line} pour {param}")
    if line.startswith("K0000"):
        raise ProtocolError(f"paramètre {param} inexistant sur ce driver")
    parts = line.split()
    if len(parts) != 2 or not parts[0].startswith("K") or parts[0][1:] != param:
        raise ProtocolError(f"réponse inattendue {line!r} pour {param}")
    try:
        return int(parts[1], 16)
    except ValueError as e:
        raise ProtocolError(f"valeur illisible {line!r}") from e


# Conversions unités physiques <-> registres
def amps_to_reg(a: float) -> int:
    return round(a * 100)


def reg_to_amps(v: int) -> float:
    return v / 100.0


def hz_to_reg(hz: float) -> int:
    return round(hz * 10)


def reg_to_hz(v: int) -> float:
    return v / 10.0


def ms_to_reg(ms: float) -> int:
    return round(ms * 10)


def reg_to_ms(v: int) -> float:
    return v / 10.0


def reg_to_tenths(v: int) -> float:
    """Courant mesuré (0,1 A), tension (0,1 V), températures (0,1 °C)."""
    return v / 10.0


@dataclass(frozen=True)
class DriverState:
    powered: bool
    started: bool
    current_internal: bool
    enable_internal: bool
    ntc_denied: bool
    interlock_denied: bool
    raw: int


@dataclass(frozen=True)
class LockStatus:
    interlock: bool
    crowbar: bool
    overcurrent: bool
    overheat: bool
    ntc: bool
    raw: int

    def active(self) -> list[str]:
        """Noms des protections déclenchées, dans un ordre stable."""
        names = ("interlock", "crowbar", "overcurrent", "overheat", "ntc")
        return [n for n in names if getattr(self, n)]


def decode_state(v: int) -> DriverState:
    return DriverState(
        powered=bool(v & BIT_POWERED),
        started=bool(v & BIT_STARTED),
        current_internal=bool(v & BIT_CURRENT_INT),
        enable_internal=bool(v & BIT_ENABLE_INT),
        ntc_denied=bool(v & BIT_NTC_DENIED),
        interlock_denied=bool(v & BIT_INTERLOCK_DENIED),
        raw=v,
    )


def decode_lock(v: int) -> LockStatus:
    return LockStatus(
        interlock=bool(v & LOCK_INTERLOCK),
        crowbar=bool(v & LOCK_CROWBAR),
        overcurrent=bool(v & LOCK_OVERCURRENT),
        overheat=bool(v & LOCK_OVERHEAT),
        ntc=bool(v & LOCK_NTC),
        raw=v,
    )

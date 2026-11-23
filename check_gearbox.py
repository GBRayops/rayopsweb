#!/usr/bin/env python3
"""Vidage de la configuration des deux axes -- LECTURE SEULE, rien ne bouge.

Répond à ce que turret_send.py suppose sans le vérifier : ses
16_777_216/360 counts/degré et ses PAN/TILT_CENTER_COUNT codés en dur ne
valent que si (a) l'encodeur compte côté CHARGE, (b) aucun réducteur ne
s'interpose, (c) la dimension du Work Zone n'est pas personnalisée, et
(d) le zéro mécanique est bien au MILIEU des butées -- (d) n'est documenté
nulle part et reste une supposition du fichier.

Arrêter server.py d'abord : il tient /dev/ttyACM0.
"""
import os
import struct
import sys

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_drives"))
from main import read_sdo_int32                                     # noqa: E402
from turret_send import (PAN_NODE_ID, TILT_NODE_ID, _get_device,    # noqa: E402
                         PAN_COUNTS_PER_DEGREE, PAN_CENTER_COUNT, TILT_CENTER_COUNT)

SERVO_ENCODER = {0: "AUCUN — le Work Zone compte le MOTEUR", 1: "Quadrature",
                 2: "BISS-C/SSI", 3: "SPI", 4: "PWM", 5: "RS485", 6: "Dual"}

# (libellé, index, sous-index, type)
PARAMS = [
    ("Servo Encoder (côté charge)",      0x2000, 0x0B, "u"),
    ("Réducteur (Gearbox Ratio)",        0x2000, 0x0C, "f"),
    ("Work Zone: zero offset",           0x2034, 0xB0, "i"),
    ("Feature: Enforce Work Zone Limits", 0x2034, 0xB1, "u"),
    ("Work Zone: limite NÉGATIVE",       0x2034, 0xB2, "i"),
    ("Work Zone: limite POSITIVE",       0x2034, 0xB3, "i"),
    ("Feature: Customized Dimension",    0x2034, 0xC1, "u"),
    ("Work Zone: Dimension (config)",    0x2034, 0xC2, "i"),
    ("Work Zone: Dimension (télémétrie)", 0x4000, 0x1C, "i"),
    ("Work Zone: Count (position live)", 0x4000, 0x19, "i"),
]


def read(device, node, index, sub, kind):
    raw = read_sdo_int32(device, node, index, sub)
    if kind == "f":
        return struct.unpack("<f", struct.pack("<i", raw))[0]
    return raw & 0xFFFFFFFF if kind == "u" else raw


device = _get_device()
for label, node, centre in (("PAN", PAN_NODE_ID, PAN_CENTER_COUNT),
                            ("TILT", TILT_NODE_ID, TILT_CENTER_COUNT)):
    print(f"\n===== {label} (node {node}) =====")
    got = {}
    for name, index, sub, kind in PARAMS:
        try:
            value = read(device, node, index, sub, kind)
            got[name] = value
            extra = ""
            if name.startswith("Servo Encoder"):
                extra = "  — " + SERVO_ENCODER.get(value, "?")
            elif name.startswith("Réducteur"):
                extra = "  (aucun)" if value == 1.0 else "  <<< RÉDUCTEUR PRÉSENT"
            elif name.startswith("Feature: Customized"):
                extra = "  <<< dimension PERSONNALISÉE" if value else "  (défaut)"
            print(f"  {name:36s} 0x{index:04X}/0x{sub:02X} = {value!r}{extra}")
        except Exception as exc:
            print(f"  {name:36s} 0x{index:04X}/0x{sub:02X} = ÉCHEC ({type(exc).__name__}: {exc})")

    lo = got.get("Work Zone: limite NÉGATIVE")
    hi = got.get("Work Zone: limite POSITIVE")
    dim = got.get("Work Zone: Dimension (télémétrie)")
    if None not in (lo, hi, dim):
        per_deg = dim / 360.0
        print(f"\n  débattement {hi - lo} counts -> {(hi - lo) / per_deg:.1f}° "
              f"si {per_deg:.0f} counts/degré")
        print(f"  milieu des butées {(lo + hi) // 2}  vs  {centre} codé dans turret_send.py"
              f"   (écart {((lo + hi) // 2 - centre) / PAN_COUNTS_PER_DEGREE:+.2f}°)")

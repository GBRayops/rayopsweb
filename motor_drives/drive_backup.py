#!/usr/bin/env python3
"""Sauvegarde COMPLÈTE de la configuration des deux variateurs Servosila
(pan = node 74, tilt = node 72), pour pouvoir les restaurer à l'identique.

    python motor_drives/drive_backup.py --backup              # server.py lancé
    python motor_drives/drive_backup.py --verify FICHIER.json  # server.py lancé
    python motor_drives/drive_backup.py --restore FICHIER.json --yes   # server.py ARRÊTÉ

Ce qui est sauvé : tous les paramètres de configuration documentés dans
Servosila-Device-Reference.pdf (sections Configuration : datasheet, lois de
commande, fonctions, zone de travail, codeurs, freins, défauts, réseau,
télémétrie...), PLUS tout autre sous-index 0x00-0xFF de ces mêmes index qui
répond -- un paramètre non documenté est sauvé aussi. Valeur BRUTE (32 bits)
et valeur décodée selon le type documenté.

Lecture : passe par server.py (commande `drive_param_read`, lecture seule),
qui détient le port série -- sinon les réponses seraient volées par ses
propres lectures (panneau DEBUG). La tourelle ne bouge pas.

Restauration : port série EXCLUSIF (server.py arrêté, moteurs coupés), `--yes`
obligatoire. Réécrit chaque paramètre documenté `rw` puis relit pour vérifier.
Le réseau (0x3000 : node ID, débit CAN) et l'activation produit (0x20FF) sont
EXCLUS par défaut (--include-network / --include-activation) : une erreur là
rendrait le variateur injoignable. Une écriture CAN n'est pas forcément gardée
après coupure : sauvegarder ensuite en Flash dans Servoscope.
"""

import argparse
import asyncio
import datetime as dt
import json
import os
import re
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)

BACKUP_DIR = os.path.join(HERE, "drive_backups")
PARAM_LIST_PATH = os.path.join(BACKUP_DIR, "param_list.json")
REFERENCE_PDF = os.path.join(HERE, "Servosila-Device-Reference.pdf")
SERVER = os.environ.get("RAYOPS_SERVER", "ws://localhost:8080")
NODES = {"pan": 74, "tilt": 72}
PROBE_SUBS = range(0x00, 0x100)
BATCH = 64
EXCLUDED_BY_DEFAULT = {0x3000: "--include-network", 0x20FF: "--include-activation"}

_TYPES = r"(UINT32|INT32|FLOAT32|FLOAT24|UINT16|INT16|UINT8|INT8|BOOL)"


# --- Liste des paramètres (extraite de la référence Servosila) ---------------------

def build_param_list():
    """Extrait du PDF de référence chaque paramètre de CONFIGURATION : index,
    sous-index, type, accès, nom (approché), section. Mis en cache dans
    param_list.json (versionné) : pdftotext n'est requis qu'une fois."""
    text = subprocess.run(["pdftotext", "-layout", REFERENCE_PDF, "-"], capture_output=True,
                          text=True, check=True).stdout
    lines = text.split("\n")
    params, section = [], None
    for i, line in enumerate(lines):
        m = re.match(r"^(Configuration|Telemetry|Command) - (.+?)\s*$", line)
        if m and "..." not in line:
            section = (m.group(1), m.group(2))
        mt = re.search(_TYPES + r",\s*$", line)
        if not mt or not section or section[0] != "Configuration":
            continue
        idx = sub = acc = None
        for b in lines[i:i + 6]:
            tok = re.findall(r"(0x[0-9A-Fa-f]{2,4}),?\s*$", b)
            acc_m = re.search(r"\b(rw|ro|r)\s*$", b)
            if tok:
                t = tok[0]
                if idx is None and len(t) == 6:
                    idx = int(t, 16)
                elif idx is not None and sub is None and len(t) <= 4:
                    sub = int(t, 16)
            if acc_m and idx is not None and sub is not None:
                acc = acc_m.group(1)
                break
        if idx is not None and sub is not None:
            params.append({"section": section[1], "index": idx, "sub": sub, "type": mt.group(1),
                           "access": acc or "rw", "name": " ".join(line[:32].split())})
    os.makedirs(BACKUP_DIR, exist_ok=True)
    with open(PARAM_LIST_PATH, "w") as f:
        json.dump(params, f, indent=1)
    return params


def load_param_list():
    if os.path.exists(PARAM_LIST_PATH):
        with open(PARAM_LIST_PATH) as f:
            return json.load(f)
    return build_param_list()


def decode(raw, ptype):
    if ptype == "FLOAT32":
        return struct.unpack("<f", struct.pack("<i", raw))[0]
    if ptype in ("UINT32", "BOOL", "UINT16", "UINT8"):
        return raw & 0xFFFFFFFF
    return raw


# --- Lecture via le serveur ---------------------------------------------------------

async def _read_all(node, indices):
    import aiohttp
    found = {}
    async with aiohttp.ClientSession() as session:
        async with session.ws_connect(SERVER + "/ws/gimbal") as ws:
            async def ask(index, subs):
                await ws.send_json({"cmd": "drive_param_read", "node": node, "index": index, "subs": subs})
                while True:
                    msg = await ws.receive(timeout=60)
                    if msg.type != aiohttp.WSMsgType.TEXT:
                        continue
                    data = json.loads(msg.data)
                    if "drive_param" in data:
                        r = data["drive_param"]
                        if not r.get("ok"):
                            raise RuntimeError(f"node {node} index 0x{index:04X} : {r.get('error')}")
                        return {int(k): v for k, v in r["values"].items()}
            for index in indices:
                subs = list(PROBE_SUBS)
                for k in range(0, len(subs), BATCH):
                    for sub, raw in (await ask(index, subs[k:k + BATCH])).items():
                        found[(index, sub)] = raw
    return found


def backup():
    params = load_param_list()
    doc = {(p["index"], p["sub"]): p for p in params}
    indices = sorted({p["index"] for p in params})
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(BACKUP_DIR, exist_ok=True)
    from turret_send import SERIAL_PORT
    paths = []
    for axis, node in NODES.items():
        t0 = time.monotonic()
        found = asyncio.run(_read_all(node, indices))
        entries = []
        for (index, sub), raw in sorted(found.items()):
            p = doc.get((index, sub))
            ptype = p["type"] if p else None
            entries.append({
                "index": f"0x{index:04X}", "sub": f"0x{sub:02X}", "raw": raw,
                "value": decode(raw, ptype) if ptype else raw, "type": ptype,
                "access": p["access"] if p else None, "documented": p is not None,
                "name": p["name"] if p else None, "section": p["section"] if p else None,
            })
        out = {
            "axis": axis, "node": node, "controller_usb": os.path.basename(SERIAL_PORT),
            "date": dt.datetime.now().isoformat(timespec="seconds"),
            "reference": os.path.basename(REFERENCE_PDF), "documented_found": sum(e["documented"] for e in entries),
            "undocumented_found": sum(not e["documented"] for e in entries),
            "documented_missing": [f"0x{i:04X}/0x{s:02X}" for (i, s) in sorted(doc) if (i, s) not in found],
            "entries": entries,
        }
        path = os.path.join(BACKUP_DIR, f"{stamp}_{axis}{node}.json")
        with open(path, "w") as f:
            json.dump(out, f, indent=1)
        paths.append(path)
        print(f"{axis} (node {node}) : {len(entries)} paramètres sauvés "
              f"({out['documented_found']} documentés, {out['undocumented_found']} non documentés, "
              f"{len(out['documented_missing'])} documentés absents) en {time.monotonic() - t0:.0f} s -> {path}")
    return paths


def verify(path):
    with open(path) as f:
        saved = json.load(f)
    node = saved["node"]
    indices = sorted({int(e["index"], 16) for e in saved["entries"]})
    found = asyncio.run(_read_all(node, indices))
    diffs = 0
    for e in saved["entries"]:
        key = (int(e["index"], 16), int(e["sub"], 16))
        now = found.get(key)
        if now != e["raw"]:
            diffs += 1
            print(f"  {e['index']}/{e['sub']} {e['name'] or '(non documenté)'} : sauvé {e['raw']} -> maintenant {now}")
    print(f"{saved['axis']} (node {node}) : {len(saved['entries'])} paramètres comparés, {diffs} différence(s)")
    return diffs


def restore(path, include_network=False, include_activation=False):
    """Port série EXCLUSIF : server.py doit être arrêté."""
    import serial
    from main import read_sdo_int32
    from servosila_slcan import slcan_encode_11bit
    from turret_send import SERIAL_PORT
    with open(path) as f:
        saved = json.load(f)
    if os.path.basename(SERIAL_PORT) != saved.get("controller_usb"):
        print(f"ATTENTION : contrôleur {os.path.basename(SERIAL_PORT)} != {saved.get('controller_usb')} dans la sauvegarde")
    excluded = {i for i, flag in EXCLUDED_BY_DEFAULT.items()
                if not (include_network if i == 0x3000 else include_activation)}
    node = saved["node"]
    try:
        device = serial.Serial(SERIAL_PORT, timeout=0, exclusive=True)
    except (serial.SerialException, OSError) as e:
        raise SystemExit(f"port série occupé ({e}) -- arrêter server.py avant de restaurer")
    written = failed = 0
    with device:
        for e in saved["entries"]:
            index, sub = int(e["index"], 16), int(e["sub"], 16)
            if not e["documented"] or e["access"] != "rw" or index in excluded:
                continue
            payload = bytearray(8)
            payload[0] = 0x20
            struct.pack_into("<HB", payload, 1, index, sub)
            struct.pack_into("<i", payload, 4, e["raw"])
            device.write(slcan_encode_11bit(0x600 + node, payload).encode("ascii"))
            device.flush()
            time.sleep(0.02)
            device.reset_input_buffer()
            try:
                ok = read_sdo_int32(device, node, index, sub) == e["raw"]
            except (TimeoutError, ValueError):
                ok = False
            written += ok
            failed += not ok
            if not ok:
                print(f"  ÉCHEC {e['index']}/{e['sub']} {e['name']}")
    print(f"{saved['axis']} (node {node}) : {written} paramètre(s) restauré(s) et vérifié(s), {failed} échec(s). "
          f"Exclus : {', '.join(f'0x{i:04X}' for i in sorted(excluded)) or 'aucun'}. "
          "Sauvegarder ensuite en Flash dans Servoscope.")
    return failed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--backup", action="store_true")
    g.add_argument("--verify", metavar="FICHIER")
    g.add_argument("--restore", metavar="FICHIER")
    g.add_argument("--build-param-list", action="store_true", help="ré-extrait la liste depuis le PDF")
    ap.add_argument("--yes", action="store_true", help="requis pour --restore")
    ap.add_argument("--include-network", action="store_true")
    ap.add_argument("--include-activation", action="store_true")
    args = ap.parse_args()
    if args.build_param_list:
        print(f"{len(build_param_list())} paramètres -> {PARAM_LIST_PATH}")
    elif args.backup:
        backup()
    elif args.verify:
        sys.exit(1 if verify(args.verify) else 0)
    elif args.restore:
        if not args.yes:
            raise SystemExit("--restore réécrit la configuration du variateur : relancer avec --yes")
        sys.exit(1 if restore(args.restore, args.include_network, args.include_activation) else 0)


if __name__ == "__main__":
    main()

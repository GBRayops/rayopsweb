"""Choix de l'adaptateur Ethernet de chaque caméra GigE, depuis la console.

Même travail que camera_utils/setup_camera_network.sh, et même fichier :
camera_utils/camera_network.conf. Seule l'INTERFACE change ; l'adresse et le
MTU de chaque caméra sont fixes (voir le fichier), parce que la caméra garde
son IP persistante quel que soit l'adaptateur où on la branche.

Pas de sudo ici : le serveur tourne sans terminal. Sans droit polkit
« settings.modify.system » pour ce compte, NetworkManager refuse nos `nmcli` :
`apply()` se contente alors d'enregistrer le choix dans le fichier.
"""

import asyncio
import logging
import os

logger = logging.getLogger(__name__)

CONF_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         "camera_utils", "camera_network.conf")
SYS_NET = "/sys/class/net"

# Rôle console -> profil NetworkManager (et publisher à relancer).
CAMERAS = {"rgb": "camera-rgb", "tof": "camera-tof"}
PUBLISHERS = {"rgb": "rgb", "tof": "depth"}


class NetworkError(Exception):
    def __init__(self, code, detail=""):
        super().__init__(detail or code)
        self.code = code
        self.detail = detail


def read_conf(path=CONF_PATH):
    """{rôle: {profile, iface, address, mtu}} — dans l'ordre du fichier."""
    by_profile = {v: k for k, v in CAMERAS.items()}
    entries = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            profile, iface, address, mtu = line.split(":")
            role = by_profile.get(profile)
            if role is not None:
                entries[role] = {"profile": profile, "iface": iface,
                                 "address": address, "mtu": int(mtu)}
    missing = set(CAMERAS) - set(entries)
    if missing:
        raise NetworkError("conf_invalid", "profil absent : %s" % ", ".join(sorted(missing)))
    return entries


def write_conf(ifaces, path=CONF_PATH):
    """Réécrit l'interface des rôles donnés, en gardant commentaires, adresses et MTU."""
    by_profile = {v: k for k, v in CAMERAS.items()}
    with open(path, encoding="utf-8") as f:
        lines = f.readlines()
    out = []
    for line in lines:
        stripped = line.strip()
        if stripped and not stripped.startswith("#"):
            profile, _iface, address, mtu = stripped.split(":")
            role = by_profile.get(profile)
            if role in ifaces:
                line = "%s:%s:%s:%s\n" % (profile, ifaces[role], address, mtu)
        out.append(line)
    # Écriture atomique : un fichier à moitié écrit casserait le prochain lancement.
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.writelines(out)
    os.replace(tmp, path)


def assign(entries, role, iface):
    """Nouvelles interfaces {rôle: iface} après avoir mis `role` sur `iface`.

    Si l'autre caméra occupait déjà `iface`, les deux s'échangent : c'est le cas
    courant (adaptateurs rebranchés à l'envers), et deux profils sur une même
    interface ne peuvent pas être actifs ensemble.
    """
    if role not in CAMERAS:
        raise NetworkError("unknown_camera", role)
    new = {r: e["iface"] for r, e in entries.items()}
    for other, other_iface in list(new.items()):
        if other != role and other_iface == iface:
            new[other] = new[role]
    new[role] = iface
    return new


def _read_sys(iface, name):
    try:
        with open(os.path.join(SYS_NET, iface, name), encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return None


def _product(iface):
    # Adaptateur USB : le nom du produit est sur le périphérique USB parent.
    return _read_sys(iface, "device/../product")


async def _nmcli(*args):
    proc = await asyncio.create_subprocess_exec(
        "nmcli", *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    out, err = await proc.communicate()
    if proc.returncode != 0:
        message = err.decode(errors="replace").strip() or "nmcli %s : code %d" % (args[0], proc.returncode)
        if "Insufficient privileges" in message or "not authorized" in message.lower():
            raise NetworkError("nm_permission", message)
        raise NetworkError("nmcli_failed", message)
    return out.decode(errors="replace").strip()


def _split_terse(line):
    # `nmcli -t` échappe les « : » des valeurs en « \: ».
    fields, cur, escaped = [], "", False
    for ch in line:
        if escaped:
            cur += ch
            escaped = False
        elif ch == "\\":
            escaped = True
        elif ch == ":":
            fields.append(cur)
            cur = ""
        else:
            cur += ch
    fields.append(cur)
    return fields


async def _devices():
    """Interfaces Ethernet gérées par NetworkManager : {nom: connexion active}."""
    out = await _nmcli("-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device")
    devices = {}
    for line in out.splitlines():
        device, kind, state, connection = _split_terse(line)
        # `unmanaged` écarte usb0/usb1 (gadget USB de la Jetson) et les ponts.
        if kind == "ethernet" and state != "unmanaged":
            devices[device] = connection or None
    return devices


async def _can_modify():
    out = await _nmcli("-t", "-f", "PERMISSION,VALUE", "general", "permissions")
    perms = dict(_split_terse(line)[:2] for line in out.splitlines())
    return perms.get("org.freedesktop.NetworkManager.settings.modify.system") == "yes"


async def _ipv4(iface):
    out = await _nmcli("-g", "IP4.ADDRESS", "device", "show", iface)
    return [a for a in out.split(" | ") if a]


async def status():
    """État pour la console : caméras (adresse fixe + interface) et adaptateurs."""
    entries = read_conf()
    devices = await _devices()
    camera_profiles = set(CAMERAS.values())
    interfaces = []
    for name in sorted(devices):
        connection = devices[name]
        speed = _read_sys(name, "speed")
        interfaces.append({
            "name": name,
            "mac": _read_sys(name, "address"),
            "product": _product(name),
            "carrier": _read_sys(name, "carrier") == "1",
            "speed": int(speed) if speed and speed.lstrip("-").isdigit() and int(speed) > 0 else None,
            "connection": connection,
            "ipv4": await _ipv4(name),
            # Le port de la console (profil « lan ») ou tout autre profil hors
            # caméras : le prendre couperait l'accès à la console elle-même.
            "selectable": connection is None or connection in camera_profiles,
        })
    cameras = []
    for role, entry in entries.items():
        cameras.append({
            "id": role,
            "profile": entry["profile"],
            "iface": entry["iface"],
            "address": entry["address"],
            "mtu": entry["mtu"],
            "present": entry["iface"] in devices,
            "active": devices.get(entry["iface"]) == entry["profile"],
        })
    try:
        can_modify = await _can_modify()
    except NetworkError:
        can_modify = False
    return {"cameras": cameras, "interfaces": interfaces, "can_modify": can_modify}


async def apply(role, iface):
    """Met la caméra `role` sur `iface`, l'enregistre, et rebascule les profils.

    Renvoie (rôles dont l'interface a changé, appliqué ?). Sans le droit
    NetworkManager, le choix est seulement ENREGISTRÉ : setup_camera_network.sh
    l'appliquera (avec sudo) au prochain launch_process.sh.
    """
    entries = read_conf()
    devices = await _devices()
    if iface not in devices:
        raise NetworkError("unknown_interface", iface)
    if devices[iface] is not None and devices[iface] not in CAMERAS.values():
        raise NetworkError("interface_in_use", "%s porte %s" % (iface, devices[iface]))
    new = assign(entries, role, iface)
    changed = [r for r in new if new[r] != entries[r]["iface"]]
    if not changed:
        return changed, True
    if not await _can_modify():
        write_conf(new)
        logger.info("Réseau caméras enregistré, appliqué au prochain lancement : %s",
                    ", ".join("%s=%s" % (r, new[r]) for r in new))
        return changed, False

    # Détacher d'abord tous les profils caméra : s'ils s'échangent leurs
    # interfaces, un profil encore actif bloquerait l'autre.
    for entry in entries.values():
        try:
            await _nmcli("connection", "down", entry["profile"])
        except NetworkError as exc:
            if exc.code == "nm_permission":
                raise
    existing = set((await _nmcli("-t", "-f", "NAME", "connection", "show")).splitlines())
    for r, entry in entries.items():
        settings = ["ipv4.addresses", entry["address"], "ipv4.method", "manual",
                    "ipv4.never-default", "yes", "802-3-ethernet.mtu", str(entry["mtu"]),
                    "connection.autoconnect", "yes"]
        if entry["profile"] in existing:
            await _nmcli("connection", "modify", entry["profile"], "connection.interface-name", new[r],
                         "ipv4.gateway", "", *settings)
        else:
            await _nmcli("connection", "add", "type", "ethernet", "con-name", entry["profile"],
                         "ifname", new[r], *settings)
    # Enregistré AVANT la remontée des liens : le profil est déjà modifié, et
    # un câble absent n'est pas une raison de perdre le choix de l'opérateur.
    write_conf(new)
    for r, entry in entries.items():
        if new[r] not in devices or _read_sys(new[r], "carrier") != "1":
            logger.info("Réseau caméra %s : pas de câble sur %s, le profil montera au branchement", r, new[r])
            continue
        await _nmcli("connection", "up", entry["profile"])
    logger.info("Réseau caméras : %s", ", ".join("%s=%s" % (r, new[r]) for r in new))
    return changed, True

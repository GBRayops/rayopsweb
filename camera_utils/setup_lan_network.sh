#!/bin/bash
# Configure the LAN port so the console is always at http://rayops.local:<port>
# (mDNS via avahi), whether the board is on a network or cabled to a laptop.
# One NetworkManager profile "lan" does both at once, so nothing switches on replug:
#   - DHCP, kept trying forever (office network, router);
#   - plus a fixed 10.42.0.1/24, always there (cable straight to a laptop).
# The board never hands out addresses: for a direct cable, give the laptop a
# fixed 10.42.0.2/24 (Windows: IPv4 properties -> "Alternate Configuration").
# Called by launch_process.sh; safe to re-run (no sudo, no reconnection once set up).
#
# Rollback: sudo nmcli con delete lan
#           sudo nmcli con modify "Wired connection 1" connection.autoconnect yes

set -euo pipefail

IFACE=enP8p1s0
PROFILE=lan
OLD_PROFILES=("Wired connection 1" lan-dhcp lan-direct)
FIXED_ADDR=10.42.0.1/24
MDNS_IFACES=enP8p1s0,wlP1p1s0   # not the camera links
PORT="${WEBRTC_PORT:-8080}"   # server.py port, passed by launch_process.sh

command -v nmcli >/dev/null || { echo "nmcli not found — this script requires NetworkManager." >&2; exit 1; }
ip link show "$IFACE" >/dev/null 2>&1 || { echo "Interface $IFACE not found." >&2; exit 1; }

# sudo looks up the hostname on every call; without a matching /etc/hosts entry
# that goes to DNS and, with no DNS server (direct cable), waits ~10 s per call.
HOST="$(hostname)"
if ! grep -qE "^127\.0\.1\.1\s+$HOST(\s|$)" /etc/hosts; then
    echo "Fixing /etc/hosts for hostname $HOST"
    if grep -q "^127\.0\.1\.1" /etc/hosts; then
        sudo sed -i "s/^127\.0\.1\.1\s.*/127.0.1.1\t$HOST/" /etc/hosts
    else
        echo -e "127.0.1.1\t$HOST" | sudo tee -a /etc/hosts >/dev/null
    fi
fi

has_profile() { nmcli -t -f NAME con show | grep -qx "$1"; }

# name value pairs; ipv4.may-fail=yes + IPv6 link-local let the profile come
# up on the fixed address alone, while DHCP keeps running in the background.
SETTINGS=(
    connection.interface-name "$IFACE"
    ipv4.method auto
    ipv4.addresses "$FIXED_ADDR"
    ipv4.dhcp-timeout 2147483647
    ipv4.may-fail yes
    ipv6.method link-local
    connection.autoconnect yes
    connection.autoconnect-priority 10
    connection.autoconnect-retries 0
)

if ! has_profile "$PROFILE"; then
    echo "Creating connection $PROFILE"
    sudo nmcli con add type ethernet con-name "$PROFILE" ifname "$IFACE" "${SETTINGS[@]}"
else
    for ((i = 0; i < ${#SETTINGS[@]}; i += 2)); do
        actual="$(nmcli -g "${SETTINGS[i]}" con show "$PROFILE")"
        if [[ "${actual%% *}" != "${SETTINGS[i+1]}" ]]; then
            echo "Updating connection $PROFILE"
            sudo nmcli con modify "$PROFILE" "${SETTINGS[@]}"
            break
        fi
    done
fi

# Old profiles: the two-profile setup is removed, the original one kept for rollback.
for old in "${OLD_PROFILES[@]}"; do
    has_profile "$old" || continue
    if [[ "$old" == lan-* ]]; then
        echo "Removing old connection $old"
        sudo nmcli con delete "$old" >/dev/null
    elif [[ "$(nmcli -g connection.autoconnect con show "$old")" != no ]]; then
        sudo nmcli con modify "$old" connection.autoconnect no
    fi
done

# mDNS: announce only on the LAN/Wi-Fi ports, plus the console as a web service.
# avahi is restarted only when something actually changed.
CONF=/etc/avahi/avahi-daemon.conf
SERVICE=/etc/avahi/services/rayops.service
SERVICE_XML="<?xml version=\"1.0\" standalone='no'?>
<!DOCTYPE service-group SYSTEM \"avahi-service.dtd\">
<service-group>
  <name>RayOps console</name>
  <service>
    <type>_http._tcp</type>
    <port>$PORT</port>
  </service>
</service-group>"
changed=0
if ! grep -qx "allow-interfaces=$MDNS_IFACES" "$CONF"; then
    if grep -q "^allow-interfaces=" "$CONF"; then
        sudo sed -i "s/^allow-interfaces=.*/allow-interfaces=$MDNS_IFACES/" "$CONF"
    else
        sudo sed -i "/^\[server\]/a allow-interfaces=$MDNS_IFACES" "$CONF"
    fi
    changed=1
fi
if [[ "$(cat "$SERVICE" 2>/dev/null)" != "$SERVICE_XML" ]]; then
    echo "$SERVICE_XML" | sudo tee "$SERVICE" >/dev/null
    changed=1
fi
if (( changed )); then
    echo "Restarting avahi-daemon"
    sudo systemctl restart avahi-daemon
fi

# Bring the profile up if it isn't already (short blip; DHCP gives the same IP back).
ACTIVE="$(nmcli -g GENERAL.CONNECTION dev show "$IFACE" 2>/dev/null || true)"
if [[ "$ACTIVE" != "$PROFILE" ]]; then
    if [[ "$(cat "/sys/class/net/$IFACE/carrier" 2>/dev/null)" == 1 ]]; then
        echo "Switching $IFACE to $PROFILE"
        sudo nmcli con up "$PROFILE"
    else
        echo "No cable on $IFACE: $PROFILE will come up when one is plugged in."
    fi
fi

echo "Console: http://$HOST.local:$PORT (direct cable: http://${FIXED_ADDR%/*}:$PORT)"

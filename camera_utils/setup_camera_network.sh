#!/bin/bash
# Configure static IPs for the GigE cameras via NetworkManager so the
# addresses are (re)applied automatically on boot and on cable plug-in.
# Safe to re-run: existing profiles are updated in place.

set -euo pipefail

if ! command -v nmcli >/dev/null; then
    echo "nmcli not found — this script requires NetworkManager." >&2
    exit 1
fi

# name:interface:ip/prefix:mtu, one per line, in camera_network.conf (same
# directory), shared with the console's RÉSEAU tab, which rewrites only the
# interface. Each camera's adapter MUST be on that camera's subnet, or pylon
# reports it "unreachable": the addresses and MTUs are fixed (see the file).
CONF="$(dirname "$0")/camera_network.conf"
mapfile -t CAMERAS < <(grep -vE '^[[:space:]]*(#|$)' "$CONF")

# Nothing to do (no sudo, no link renegotiation) if every plugged-in camera
# already has its profile active with the right address and MTU.
all_ok=1
for entry in "${CAMERAS[@]}"; do
    IFS=":" read -r CON_NAME IFACE ADDR MTU <<< "$entry"
    ip link show "$IFACE" >/dev/null 2>&1 || continue
    if [[ "$(nmcli -g GENERAL.CONNECTION dev show "$IFACE" 2>/dev/null)" != "$CON_NAME" \
       || "$(nmcli -g ipv4.addresses con show "$CON_NAME" 2>/dev/null)" != "$ADDR" \
       || "$(nmcli -g 802-3-ethernet.mtu con show "$CON_NAME" 2>/dev/null)" != "$MTU" ]]; then
        all_ok=0
    fi
done
if (( all_ok )); then
    echo "Camera links already configured"
    exit 0
fi

# Detach both profiles first: they swap interfaces, and a profile still
# active on an interface would block the other one from taking it.
for entry in "${CAMERAS[@]}"; do
    IFS=":" read -r CON_NAME _ <<< "$entry"
    sudo nmcli con down "$CON_NAME" >/dev/null 2>&1 || true
done

for entry in "${CAMERAS[@]}"; do
    IFS=":" read -r CON_NAME IFACE ADDR MTU <<< "$entry"

    if ! ip link show "$IFACE" >/dev/null 2>&1; then
        echo "Warning: interface $IFACE not found, skipping $CON_NAME (is the camera plugged in?)" >&2
        continue
    fi

    if nmcli -t -f NAME con show | grep -qx "$CON_NAME"; then
        echo "Updating existing connection $CON_NAME"
        sudo nmcli con modify "$CON_NAME" \
            ifname "$IFACE" \
            ipv4.addresses "$ADDR" \
            ipv4.method manual \
            ipv4.never-default yes \
            ipv4.gateway "" \
            802-3-ethernet.mtu "$MTU" \
            connection.autoconnect yes
    else
        echo "Creating connection $CON_NAME"
        sudo nmcli con add type ethernet con-name "$CON_NAME" ifname "$IFACE" \
            ipv4.addresses "$ADDR" \
            ipv4.method manual \
            ipv4.never-default yes \
            802-3-ethernet.mtu "$MTU" \
            connection.autoconnect yes
    fi

    sudo nmcli con up "$CON_NAME"
done

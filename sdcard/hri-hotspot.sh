#!/usr/bin/env bash
# The robot's own Wi-Fi hotspot, so the web UI works without the Ethernet cable.
#   bash hri-hotspot.sh on [password]   create/enable it (a random password if none is given)
#   bash hri-hotspot.sh off             remove it (wlan0 goes back to the saved networks)
#   bash hri-hotspot.sh status
# Laptops and phones join the network "<vehicle>-hri" and open http://10.42.0.1:8888
# (the teleop server must listen on every network: TELEOP_BIND=0.0.0.0 in hri.env).
# NetworkManager keeps it across reboots; Ethernet (192.168.77.2) keeps working as before.
set -eu
CON=hri-hotspot
SSID="${HOTSPOT_SSID:-$(hostname)-hri}"
ADDR=10.42.0.1/24

case "${1:-status}" in
  on)
    PASS="${2:-$(tr -dc 'abcdefghjkmnpqrstuvwxyz23456789' </dev/urandom | head -c 12)}"
    if [ "${#PASS}" -lt 8 ]; then echo "The password needs at least 8 characters." >&2; exit 1; fi
    sudo -n nmcli connection delete "$CON" >/dev/null 2>&1 || true
    sudo -n nmcli connection add type wifi ifname wlan0 con-name "$CON" ssid "$SSID" \
      802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
      ipv4.method shared ipv4.addresses "$ADDR" ipv6.method ignore \
      wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
      wifi-sec.psk "$PASS" \
      connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null
    sudo -n nmcli radio wifi on
    sudo -n nmcli connection up "$CON" >/dev/null
    echo "Hotspot on: network '$SSID', password '$PASS'"
    echo "Join it, then open http://${ADDR%/*}:8888"
    ;;
  off)
    sudo -n nmcli connection delete "$CON" && echo "Hotspot removed."
    ;;
  status)
    nmcli -t -f NAME,DEVICE,STATE connection show --active | grep "^$CON:" || echo "Hotspot is off."
    ip -4 -br addr show wlan0 || true
    ;;
  *)
    echo "usage: $0 on [password] | off | status" >&2; exit 2
    ;;
esac

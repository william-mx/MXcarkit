#!/bin/bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this script with sudo."
    exit 1
fi
device_id=$(hostname)
if [[ ! $device_id =~ ^mxck[0-9]{4}$ ]]; then
    echo "Set the car ID with setup_id.sh before installing Wi-Fi fallback."
    exit 1
fi
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
hotspot="$device_id-hotspot"

# Keep saved client networks; only create/update this car's hotspot profile.
if ! nmcli connection show "$hotspot" >/dev/null 2>&1; then
    nmcli connection add type wifi ifname '*' con-name "$hotspot" ssid "$device_id"
fi
nmcli connection modify "$hotspot" connection.interface-name '' connection.autoconnect no \
    802-11-wireless.ssid "$device_id" 802-11-wireless.mode ap 802-11-wireless.band bg \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$device_id"
install -m 0755 "$script_dir/startup_mxck.sh" /usr/local/sbin/mxck-wifi-fallback
install -m 0644 "$script_dir/mxck-wifi-fallback.service" /etc/systemd/system/mxck-wifi-fallback.service
systemctl daemon-reload
systemctl enable mxck-wifi-fallback.service

echo "Wi-Fi fallback installed for next boot: hotspot name and password are $device_id."
echo "Apply now over USB SSH: sudo systemctl restart mxck-wifi-fallback.service"

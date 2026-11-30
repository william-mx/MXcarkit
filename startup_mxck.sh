#!/bin/bash
set -euo pipefail

# Optional manual hotspot. Basic setup never changes your Wi-Fi connection.
# Usage: bash startup_mxck.sh WIFI_INTERFACE
if [[ $# -ne 1 ]]; then
    echo "Usage: bash startup_mxck.sh WIFI_INTERFACE"
    echo "Find the Wi-Fi interface with: nmcli device status"
    exit 1
fi
if [[ -z ${DEVICE_ID:-} ]]; then
    echo "Log in again after running setup_id.sh to load DEVICE_ID."
    exit 1
fi

# Ask locally instead of keeping a Wi-Fi password in Git.
read -rsp "Hotspot password (8–63 characters): " hotspot_password
printf '\n'
if [[ ${#hotspot_password} -lt 8 || ${#hotspot_password} -gt 63 ]]; then
    echo "The hotspot password must contain 8–63 characters."
    exit 1
fi
nmcli device wifi hotspot ifname "$1" con-name "$DEVICE_ID-hotspot" ssid "$DEVICE_ID" password "$hotspot_password"
echo "Hotspot $DEVICE_ID is active. To stop: nmcli connection down $DEVICE_ID-hotspot"

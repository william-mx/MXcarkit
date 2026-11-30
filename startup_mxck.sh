#!/bin/bash
set -euo pipefail

# Run by mxck-wifi-fallback.service; an interface can also be supplied manually.
device_id=$(hostname)
if [[ ! $device_id =~ ^mxck[0-9]{4}$ ]]; then
    echo "Set the car ID with setup_id.sh before starting Wi-Fi fallback."
    exit 1
fi
# NetworkManager may become ready before the Wi-Fi device appears.
iface=${1:-}
for attempt in {1..15}; do
    if [[ -z $iface ]]; then
        iface=$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2 == "wifi" {print $1; exit}')
    fi
    [[ -n $iface ]] && break
    sleep 2
done
if [[ -z $iface ]]; then
    echo "No Wi-Fi interface found."
    exit 1
fi

internet_available() {
    local code
    code=$(curl --interface "$iface" --noproxy '*' -s -o /dev/null -w '%{http_code}' --max-time 8 http://connectivitycheck.gstatic.com/generate_204) || code=000
    [[ $code == 204 ]] && return 0
    [[ $(curl --interface "$iface" --noproxy '*' -fsS --max-time 8 http://www.msftconnecttest.com/connecttest.txt) == 'Microsoft Connect Test' ]]
}

# Give normal Wi-Fi autoconnect a chance before trying saved client profiles.
nmcli radio wifi on
sleep 5
if internet_available; then
    echo 'Existing Wi-Fi provides internet access.'
    exit 0
fi
while IFS=: read -r uuid type; do
    [[ $type == 802-11-wireless ]] || continue
    [[ $(nmcli -g 802-11-wireless.mode connection show uuid "$uuid") == infrastructure ]] || continue
    echo "Trying saved Wi-Fi profile $uuid"
    if nmcli --wait 20 connection up uuid "$uuid" ifname "$iface" && internet_available; then
        echo 'Wi-Fi internet access is available.'
        exit 0
    fi
done < <(nmcli -t -f UUID,TYPE connection show)

echo "No saved Wi-Fi provides internet; starting $device_id hotspot."
nmcli --wait 20 connection up "$device_id-hotspot" ifname "$iface"

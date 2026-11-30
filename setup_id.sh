#!/bin/bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this script with sudo."
    exit 1
fi
# Students can enter the number interactively or pass it on the command line.
if [[ $# -eq 0 ]]; then
    read -rp "Enter the car ID (for example, 30): " serial_number
    set -- "$serial_number"
fi
if [[ $# -gt 2 || ! $1 =~ ^[0-9]{1,4}$ ]]; then
    echo "Usage: sudo bash setup_id.sh ID [/path/to/notebook_key.pub]"
    echo "Example: sudo bash setup_id.sh 30"
    exit 1
fi

# Decimal conversion also handles IDs such as 0030.
printf -v device_id 'mxck%04d' "$((10#$1))"
user_home=$(getent passwd mxck | cut -d: -f6)

# A notebook's public key is optional. Never copy or generate a private key here.
if [[ $# -eq 2 ]]; then
    ssh-keygen -lf "$2" > /dev/null
    public_key=$(cat "$2")
    if [[ $public_key == *$'\n'* || $public_key != ssh-* ]]; then
        echo "Provide one SSH public key, not a private key or a key list."
        exit 1
    fi
fi

hostnamectl set-hostname "$device_id"

# Replace only our entries, preserving other host names and environment variables.
python3 - "$device_id" <<'PY'
from pathlib import Path
import re
import sys

device_id = sys.argv[1]
for filename, pattern, entry in [
    ('/etc/hosts', r'^\s*127\.0\.1\.1\s+', f'127.0.1.1\t{device_id}'),
    ('/etc/environment', r'^\s*(?:export\s+)?DEVICE_ID=', f'DEVICE_ID={device_id}'),
]:
    path = Path(filename)
    lines = path.read_text().splitlines()
    if filename == '/etc/hosts':
        # Keep aliases on the existing hostname line.
        entries = [line.split() for line in lines if re.match(pattern, line)]
        aliases = entries[0][2:] if entries else []
        entry += ('\t' + ' '.join(aliases)) if aliases else ''
    lines = [line for line in lines if not re.match(pattern, line)]
    path.write_text('\n'.join(lines + [entry]) + '\n')
PY

# Update the shell value from older MXcarkit setups, without adding duplicate lines.
if grep -q '^export DEVICE_ID=' "$user_home/.bashrc"; then
    sed -i "s/^export DEVICE_ID=.*/export DEVICE_ID=$device_id/" "$user_home/.bashrc"
fi

if [[ $# -eq 2 ]]; then
    install -d -m 0700 -o mxck -g mxck "$user_home/.ssh"
    authorized_keys="$user_home/.ssh/authorized_keys"
    touch "$authorized_keys"
    if ! grep -qxF "$public_key" "$authorized_keys"; then
        printf '\n%s\n' "$public_key" >> "$authorized_keys"
    fi
    chown mxck:mxck "$authorized_keys"
    chmod 0600 "$authorized_keys"
fi

echo "Hostname and DEVICE_ID set to $device_id. Start a new login session to load DEVICE_ID."

# Install the standard boot networking after the car identity is known.
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
bash "$script_dir/setup_wifi.sh"

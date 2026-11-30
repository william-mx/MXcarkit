#!/bin/bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this script with sudo."
    exit 1
fi

# install_docker.sh already installs Compose. This script can update it separately.
# Use the package manager instead of downloading a binary into one user's home.
apt-get update
apt-get install -y docker-compose-plugin
docker compose version

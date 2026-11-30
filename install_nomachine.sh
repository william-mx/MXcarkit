#!/bin/bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this script with sudo."
    exit 1
fi
if [[ $# -ne 1 ]]; then
    echo "Usage: sudo bash install_nomachine.sh /path/to/nomachine_arm64.deb"
    echo "Download the ARM64 DEB from https://download.nomachine.com/ first."
    exit 1
fi

# Check the downloaded package before installing it on the Jetson.
package=$(realpath "$1")
if [[ $(dpkg-deb -f "$package" Architecture) != arm64 || $(dpkg --print-architecture) != arm64 ]]; then
    echo "Choose a NoMachine ARM64 DEB for this Jetson."
    exit 1
fi
case $(dpkg-deb -f "$package" Package) in
    nomachine|nomachine-personal-edition) ;;
    *) echo "Expected a NoMachine desktop server package."; exit 1 ;;
esac

# apt also installs any missing Ubuntu dependencies.
apt-get update
apt-get install -y "$package"
echo "NoMachine installed. Connect with the Jetson's mxck account."

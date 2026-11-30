#!/bin/bash
set -euo pipefail

# Run this on the Jetson with: sudo bash initial_setup.sh
if [[ $EUID -ne 0 ]]; then
    echo "Run this script with sudo."
    exit 1
fi

source /etc/os-release
if [[ $VERSION_ID != 24.04 || $(dpkg --print-architecture) != arm64 ]]; then
    echo "This setup is for JetPack 7 on Ubuntu 24.04 ARM64."
    exit 1
fi

# Pass the official ARM64 DEB to include the MCU reset tool in the host setup.
if [[ $# -gt 1 ]]; then
    echo "Usage: sudo bash initial_setup.sh [/path/to/JLink_Linux_VERSION_arm64.deb]"
    exit 1
fi
if [[ $# -eq 1 ]]; then
    jlink_package=$(realpath "$1")
    if [[ $(dpkg-deb -f "$jlink_package" Package) != jlink || $(dpkg-deb -f "$jlink_package" Architecture) != arm64 ]]; then
        echo "Provide the official SEGGER J-Link ARM64 DEB."
        exit 1
    fi
fi

# Keep ROS, RealSense libraries and Python tools inside the containers.
apt-get update
apt-get install -y ca-certificates curl git openssh-server usbutils dos2unix network-manager dnsmasq-base
if [[ $# -eq 1 ]]; then
    apt-get install -y "$jlink_package"
fi
systemctl enable --now ssh
usermod -aG dialout,plugdev mxck

# Stable serial names for one Nucleo board and one VESC controller.
# Group permissions let students use the devices without running ROS as root.
cat > /etc/udev/rules.d/99-mxcarkit.rules <<'RULES'
SUBSYSTEM=="tty", ATTRS{idVendor}=="1366", ATTRS{idProduct}=="0105", GROUP="dialout", MODE="0660", SYMLINK+="stm32_nucleo"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="374b", GROUP="dialout", MODE="0660", SYMLINK+="stm32_nucleo"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", GROUP="dialout", MODE="0660", SYMLINK+="vesc"
# D435i USB access for the RealSense RSUSB backend, including its IMU.
SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="8086", ATTR{idProduct}=="0b3a", GROUP="plugdev", MODE="0660", TAG+="uaccess"
RULES
udevadm control --reload-rules

echo "Basic setup complete. Reconnect USB sensors and log out and back in for group permissions."
echo "Next: install_docker.sh and setup_id.sh. NoMachine is optional."
if [[ ! -x /opt/SEGGER/JLink/JLinkExe ]]; then
    echo "Automatic MCU reset needs SEGGER J-Link; rerun with its ARM64 DEB."
fi

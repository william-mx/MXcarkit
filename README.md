# MXcarkit

MXcarkit is a platform for learning and developing autonomous driving with ROS.
See the [product website](https://mdynamix.de/en/mx-carkit-model-car/mxcarkit-speceifications/) for the hardware.

<img src="images/mxcarkit_setup.jpeg" title="MXcarkit" width="1000">

## Jetson Orin Nano setup

For agent-assisted provisioning, open this clone in Codex and invoke
`$mxcarkit-setup`, or `/mxcarkit-setup` in Claude Code. Both use the same
[setup skill](.agents/skills/mxcarkit-setup/SKILL.md), shared through a relative
symlink for Claude. It checks the current installation and car capabilities
(6-axis/9-axis IMU, optional lights) before using the scripts below.

This branch targets **JetPack 7.2.1 / Ubuntu 24.04 ARM64**, with the Linux account **mxck**.
Flash the Jetson with NVIDIA SDK Manager and finish the first-boot account setup before following these steps.
The host scripts have been run on mxck0030. The connected camera, LiDAR, MCU IMU, PDC, RC drive/stop and lights workflow was exercised on 30 November 2026; BR/BL ultrasonic ranging remains intermittent.

Keep the host small: Docker, Compose, NVIDIA Container Toolkit, SSH, USB permissions and NoMachine.
Install ROS 2 Jazzy, RealSense libraries and application Python packages **inside your containers**.
The setup scripts do not install a CUDA toolkit, ROS, RealSense libraries or Portainer on the host.
The JetPack GPU drivers must remain installed on the host.

### 1. Clone the repository

```bash
cd ~
git clone -b jetpack7-orin-nano https://github.com/william-mx/MXcarkit.git
cd MXcarkit
```

Use this branch explicitly; the older `main` branch targets the previous host setup.

### 2. Install the basic host tools and USB rules

Download the official **J-Link ARM64 DEB** from [SEGGER](https://www.segger.com/downloads/jlink/)
and copy it to the Jetson. Version V9.96a was tested with the installed J-Link
probe; the Linux package is named `jlink`. Pass the actual downloaded filename
to the basic setup script. This installs `/opt/SEGGER/JLink` and SEGGER's USB
rules, which the ROS containers need for automatic MCU reset. A PC x86-64 DEB
is not suitable for the Jetson.

Read the scripts before running them. Run these commands **on the Jetson**:

```bash
sudo bash initial_setup.sh ~/Downloads/JLink_Linux_V996a_arm64.deb
sudo bash install_docker.sh
```

The Docker installer uses Docker's signed Ubuntu repository and installs the Compose plugin too.
`install_docker_compose.sh` is only needed if you want to update Compose separately, after the Docker repository has been configured.
Use a fresh JetPack installation; remove conflicting Docker packages according to [Docker's instructions](https://docs.docker.com/engine/install/ubuntu/) before switching an existing Docker installation to these packages.

The NVIDIA Container Toolkit connects containers to the host GPU drivers; it does not install CUDA on the host.
GPU containers should select `runtime: nvidia` in Compose. Choose an ARM64 image compatible with this JetPack release; an old JetPack 5 image is not a validated replacement.
Follow the [NVIDIA Container Toolkit instructions](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) for background.

Log out and back in after setup so that the `docker`, `dialout` and `plugdev` groups take effect.
Membership in `docker` allows administrative access through Docker, so only add trusted users.
Then check:

```bash
docker version
docker compose version
```

### 3. Set the car ID

```bash
sudo bash setup_id.sh
```

Enter the car number when prompted. For example, **30** produces hostname and `DEVICE_ID` **mxck0030**.
You can also pass the number directly:

```bash
sudo bash setup_id.sh 30
```

The script changes the hostname and its `/etc/hosts` entry, and updates only `DEVICE_ID` in `/etc/environment`.
It preserves other settings and existing SSH keys. It installs the standard boot Wi-Fi fallback described below. It does not enable automatic login or create Docker networks.
Start a new login session to load `DEVICE_ID`.

To add SSH access from your notebook, copy **only its public key** to the Jetson, then pass the file:

```bash
sudo bash setup_id.sh 30 /tmp/notebook_key.pub
```

Existing authorized keys are kept, and adding the same key again does not duplicate it.
The script never creates or copies private keys. SSH agent forwarding for GitHub access is separate from authorizing notebook login.
Connect using `ssh mxck@<jetson-ip>`; hostname lookup depends on your network's DNS setup.

### 4. Install NoMachine (optional)

Download the **ARM64 DEB desktop server package** from the [official NoMachine website](https://download.nomachine.com/).
Choose the edition permitted by your institution's license; current Personal Edition downloads require a subscription or evaluation license.
Copy the downloaded file to the Jetson, then supply its actual filename:

```bash
sudo bash install_nomachine.sh ~/Downloads/nomachine-personal-edition_VERSION_arm64.deb
```

The script checks the package name and architecture, and installs it with its Ubuntu dependencies.
Connect from the NoMachine client using the Jetson's IP address and its `mxck` login.
Automatic desktop login is not enabled by these scripts. If required for your lab, configure it separately in Ubuntu's user settings.

## USB devices and containers

`initial_setup.sh` writes `/etc/udev/rules.d/99-mxcarkit.rules`:

| Device | Stable name or access | Group |
|---|---|---|
| STM32 Nucleo with SEGGER J-Link or ST-Link | `/dev/stm32_nucleo` | `dialout` |
| VESC with the documented USB ID | `/dev/vesc` | `dialout` |
| RealSense D435i in normal operating mode | `/dev/bus/usb/...` | `plugdev` |

Reconnect the sensors after installing the rules. The serial aliases assume one device of each type.
The rules do not flash hardware or change firmware. A RPLIDAR USB adapter may have a different USB ID;
identify it with `lsusb` and use `/dev/serial/by-id/` where available rather than guessing `/dev/ttyUSB0`.

For RealSense, start with the **RSUSB backend** inside the container. It uses USB directly without installing a host RealSense SDK or patching the Jetson kernel.
See the [RealSense Jetson guide](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md) for backend limitations.
Our local D435i rule grants normal-mode USB access; it does not cover firmware recovery or the native backend's extra IMU permissions.

In the application's Compose file, serial devices need `devices` mappings and the host's numeric `dialout` group ID.
An RSUSB camera container also needs the host's numeric `plugdev` group ID, a `/dev/bus/usb` bind mount, and USB device-cgroup access (`c 189:* rwm`).
Find the numeric IDs using `getent group dialout plugdev`. Container users must be granted these groups; host membership alone does not grant a non-root container process access.
The ROS workspace's Compose configuration must implement these settings and be tested with the actual sensors.

## Automatic Wi-Fi and fallback hotspot

`setup_id.sh` installs and enables `mxck-wifi-fallback.service` through
`setup_wifi.sh`. At each boot it lets NetworkManager autoconnect, then tries saved
Wi-Fi client profiles. It checks internet access on the Wi-Fi interface; captive
portals such as BayernWLAN do not count as usable internet until accepted.
If no saved network provides internet, it starts a WPA hotspot:

- Name and password: the car ID, for example **mxck0030** / **mxck0030**.
- Jetson address on the hotspot: **10.42.0.1** (`ssh mxck@10.42.0.1`).
- USB SSH remains available separately at **192.168.55.1**.

The Wi-Fi interface is detected on each boot. The hotspot provides local access;
it does not supply internet without another working uplink. Once started, it stays
available until reboot or a manual network switch. This is a boot fallback, not a
continuous internet monitor. Each saved client profile gets up to 20 seconds to
connect, followed by bounded internet checks.

The car-ID password is the standard classroom default and is publicly predictable.
To apply the setup to an existing car without rerunning host installation, use USB
SSH and run:

```bash
sudo bash setup_wifi.sh
sudo systemctl restart mxck-wifi-fallback.service
journalctl -u mxck-wifi-fallback.service --no-pager
```

Setup preserves saved Wi-Fi client profiles and updates only this car's hotspot.
Installation enables the next boot without interrupting the current Wi-Fi session.
To join a new network manually, use `sudo nmcli --ask device wifi connect SSID`.
Portainer startup is supplied by the ROS workspace's customer-demo installer;
its container uses Docker's `unless-stopped` restart policy.

## Hardware and ROS workspace

- [STM32 Nucleo programming](stm_nucleo/README.md)
- [VESC configuration](vesc/readme.md)
- [Ultrasonic sensor programming](uss_programming/README.md)
- [ROS Jazzy Orin workspace](https://github.com/william-mx/mxck2_ws/tree/orin_ws)

The tested STM32L432KC firmware with lights support is
`stm_nucleo/mxcarkit_sensorhub_ROS2_lights.hex`, SHA256
`2908d303322383474bf830e197b86c5161fc764a5ec9286b6933e6716edf735b`.
It uses ROS domain **0**, which is the Orin workspace default. Firmware programming
is a separate hardware step; the setup scripts do not erase or flash the MCU.
The automatic reset command requires a J-Link probe; a native ST-Link probe must
use the documented alternate programming procedure or disable automatic reset.
The other bundled controller firmware and VESC configuration files remain
historical assets.

Continue with the workspace README: recursive clone of `orin_ws`, pull its
published Docker image (or build it from source), build the ROS packages with colcon, then run
`scripts/setup_customer_demo.sh` after setting the car's ROS domain and stable
LiDAR serial path. These steps supply the Portainer instance and demo containers;
there is no separate host Portainer installer. Standard generated workspace
build/install files and the Portainer data/password are recreated locally. No
private test folder or manually patched container is part of the installation.

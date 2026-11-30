---
name: mxcarkit-setup
description: Provision or verify an MXcarkit Jetson Orin using this repository's host scripts and the orin_ws ROS workspace. Identify the car's IMU and lighting capabilities, configure Docker and customer demos, and report what was actually verified.
---

# Set up an MXcarkit

Use the existing scripts in this clone. Start with [README.md](../../../README.md)
and the relevant scripts; their current source is authoritative. Run host commands
on the Jetson, not the notebook connected to it. Resume a healthy installation
rather than reinstalling everything. Do not overwrite a dirty checkout.

## Identify the car

Inspect `/etc/os-release`, architecture, JetPack release, hostname, `DEVICE_ID`,
`lsusb`, `/dev/serial/by-id/`, `/dev/stm32_nucleo`, `/dev/vesc`, Docker/Compose,
NVIDIA runtime and existing containers. Confirm the intended car ID from the
user or existing identity; a ROS domain is a separate firmware setting, not the
car number. Check the available disk space before pulling/building the image.

Record these capabilities in the setup result, with unknowns left explicit:

- MCU IMU: **6-axis** accel/gyro, or **9-axis** accel/gyro/magnetometer. Both use
  the same micro-ROS startup; no host axis-count switch exists. A 6-axis car must
  work without magnetometer data. On a 9-axis car verify actual MagneticField
  samples; an advertised `/magneto` topic alone does not establish support.
- Lights: present with compatible MCU firmware, absent, or unverified. Skip the
  lights demo when absent; installing `light_control` is harmless. Do not flash
  lights firmware onto every car to make provisioning appear complete.
- MCU probe: J-Link or native ST-Link; camera, LiDAR model/serial, body/USS and
  VESC connection. Distinguish disconnected hardware from an installation fault.

Read [STM32 programming](../../../stm_nucleo/README.md) only when firmware or
probe configuration is relevant. Flashing is separate from ordinary setup and
requires the user to request it for the identified board/firmware variant.

## Provision the host

The supported branch is `jetpack7-orin-nano`, account `mxck`, Ubuntu 24.04 ARM64
with JetPack GPU drivers. A different OS/JetPack needs its own validated setup.
For an authorized fresh installation, run the existing steps that are missing:

```bash
sudo bash initial_setup.sh /actual/path/to/JLink_Linux_VERSION_arm64.deb
sudo bash install_docker.sh
sudo bash setup_id.sh CAR_NUMBER /actual/path/to/notebook_key.pub
```

The public-key argument is optional. Download the official SEGGER ARM64 DEB
through the operator's licensed download access; never use an x86-64 package or
copy a notebook's private key. Basic setup without the DEB is possible, but the
default customer MCU service requires `/opt/SEGGER/JLink/JLinkExe`. Native ST-Link
cannot run `reset_micro`; use `reset_micro:=false` in an explicitly launched MCU
session and the board's reset procedure. The default customer installer does not
configure that alternative automatically; report that limitation rather than
claiming it passed. NoMachine is optional and takes its own official ARM64 DEB.

Reconnect USB devices after udev installation. Start a new login session to apply
`docker`, `dialout`, `plugdev` and `DEVICE_ID`; verify Docker/Compose and the NVIDIA
runtime. `setup_id.sh` installs the standard boot Wi-Fi fallback: try saved client
networks with usable internet, otherwise start a hotspot whose SSID and password
are the car ID. Captive portals do not count as internet. Installation preserves
the current connection; use USB SSH when applying it immediately with
`sudo systemctl restart mxck-wifi-fallback.service`. For existing cars, run
`sudo bash setup_wifi.sh` without repeating host provisioning. Verify the service
and hotspot profile; do not claim a reboot was tested unless it was.

## Set up the ROS workspace

Use `https://github.com/william-mx/mxck2_ws.git`, branch `orin_ws`, recursive
submodules. The parent and its three submodules (PDC, YOLO and lights) are public;
anonymous HTTPS cloning needs no GitHub SSH key. Car login keys are independent.
Read that clone's README and its `mxck-development` skill for current commands.

Pull `mxwilliam/mxck:mxck-jazzy-ubuntu-24.04` if available for this release, or build the tracked
Dockerfile on ARM64. Build with colcon inside the development container. Never
copy `build/`, `install/` or `log/` from another car. Keep host ROS/CUDA/RealSense
installations out of this procedure.

Set `.devcontainer/customer-demo.env` from its example: firmware ROS domain
(supplied lights firmware: **0**), actual stable LiDAR serial path and image tag.
With driving stopped, stop competing serial owners and run
`scripts/setup_customer_demo.sh`. It creates the demo containers and starts only
Portainer and micro. It currently requires J-Link even on a car without lights;
the probe requirement is for MCU reset, not for the light hardware.

## Verify and hand over

Use `CUSTOMER_INTRODUCTION.md` in the workspace. Start Foxglove, camera then stop
camera, LiDAR then stop LiDAR, RC/IMU then stop RC, PDC, and lights only if fitted.
Keep the shared MCU service alive. Before any requested motor check the operator
must have wheels free, RC neutral/Deadman and the vehicle prepared; never publish
motor commands just to prove provisioning. An IMU signal check needs no sweeps.

Verify actual samples and clean stops, not merely topic names/container creation.
Separate IMU accel/gyro from magnetometer and orientation validity. Record each
USS channel's positive/invalid counts; a single positive value does not prove
continuous ranging. The 2026-11-30 mxck0030 run had intermittent BR/BL ranging;
that observation is not a universal property of every car.

Keep generated Portainer passwords, per-car environment, private keys and
customer bundles out of Git. Report branches/commits, image tag/digest, configured
capabilities, checks passed/skipped/failed, and any remaining manual step. Leave
driving stopped, demo outputs off and only intended persistent services running.

# MXcarkit agent instructions

For provisioning a Jetson or checking a car installation, use
[mxcarkit-setup](.agents/skills/mxcarkit-setup/SKILL.md). The canonical skill is
under `.agents/skills/`; `.claude/skills/` contains a relative symlink to it.

Read the current README and scripts before running setup. This branch targets
JetPack 7 / Ubuntu 24.04 ARM64. Keep ROS, CUDA tooling and sensor SDKs inside the
workspace image. Preserve existing car identity, SSH access and network settings.
Magnetometers and lights are optional; identify this car's hardware and firmware
before choosing checks. Provisioning does not imply MCU flashing or driving.

# STM Nucleo Programming

# Table of contents
1. [Introduction](#introduction)
1. [Using STM32CubeProgrammer](#p1)
1. [Using J-Link Flash (recommended)](#p2)


## Introduction <a name="introduction"></a>
The Mictocontroller can be programmed in two ways. For the first option we use the **STMCubeProgrammer**. To do so, we have to unplug the microcontroller from the Jetson and connect it to our notebook. For the second option we use the **J-Link Flash Tool** from Segger and can program the microcontroller directly from the Jetson **(recommended)**.

### **Preparation**
The microcontroller must be set to STLink in order to use the STMCubeProgrammer. For the J-Link Flash Tool we need J-Link.
Newer versions of MXCarkit are shipped with J-Link by default. Older versions must first be converted to use the J-Link Flash Tool. To do so, we have to download and unpack  [SEGGER STLinkReflash](https://www.segger.com/products/debug-probes/j-link/models/other-j-links/st-link-on-board/). Next connect the microcontroller to the computer, launch STLinkReflash tool, select ```[1] Upgrade to J-Link``` and wait for operation to complete. In order to use the STMCubeProgrammer you can set the microcontroller back to ST-Link using ```[3] Restore ST-Link```. 

<img src="../images/STLinkReflash.png" title="MXCarkit" width="1000">

Continue with [Using STM32CubeProgrammer](#p1) or [Using J-Link Flash (recommended)](#p2).



## Using STM32CubeProgrammer <a name="p1"></a>
### **Initial Setup**

Install the [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) on your host PC and connect the microcontroller with a [USB extension cable](http://www.amazon.de/dp/B07WLNG1XJ/).


### **Programming**

<img src="../images/stm_nucleo_programming.jpg" title="MXCarkit" width="1000">

1. Connect the microcontroller.
2. Switch to programming tab.
3. Browse for the binary software file you previously downloaded from this repository.
4. Check the setup.
5. Start programming.
6. Unplug the extension cable from the microcontroller and connect it back to the Jetson.

## Using J-Link Flash (recommended) <a name="p2"></a>

### **Initial Setup**

On Jetson Orin Nano (Ubuntu 24.04 ARM64), use the **ARM64 DEB**, not the x86-64
installer. The [host setup](../README.md) installs it when passed to
`initial_setup.sh`. The ROS 2 lights firmware validated on mxck0030 is
`mxcarkit_sensorhub_ROS2_lights.hex` for STM32L432KC, using ROS domain 0.

For older hardware, download and install the [64-bit DEB Installer](https://www.segger.com/downloads/jlink/) on Jetson NX or the [32-bit DEB Installer](https://www.segger.com/downloads/jlink/) on Jetson Nano. Open a terminal and run ```JFlashLite``` to start the flash tool.


### **Programming**

<img src="../images/JFlashLite.png" title="MXCarkit" width="500">

1. Set the device.
2. Search for *STM32L432KC*.
3. Confirm with *OK*.
4. Confirm with *OK*.
5. First download the latest software from our repository and then select it.
6. Set the correct programming address *0x08000000*!
7. Erase the chip
8. Program the device.
9. A statusbar indicates that everything is working correctly.


## Using Commandline Interface (JLinkExe)

Run the following command to connect to the device:

`JLinkExe -device STM32L432KC -if SWD -speed 4000`

Enter the following commands in the J-Link Commander prompt:

1. **Connect to the Target**
   `connect`

2. **Erase the Flash Memory**
   `erase`

3. **Load the HEX File**
   `loadfile <filename.hex> (e.g. /home/mxck/MXcarkit/stm_nucleo/mxcarkit-microros-ros2.hex`)

4. **Reset the MCU**
   `reset`

5. **Start Execution**
   `go`

6. **Exit the J-Link Commander**
   `exit`















































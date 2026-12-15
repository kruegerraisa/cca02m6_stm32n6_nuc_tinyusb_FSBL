
# STM32N6 Nucleo 2-Channel USB Microphone (MDF + TinyUSB)

This repository contains an **STM32CubeIDE** project for the **NUCLEO-N657X0-Q** development board paired with the **X-NUCLEO-CCA02M2** digital MEMS microphone expansion board. It adapts the STM32N6570-DK Multi-Function Digital Filter (MDF) audio acquisition example for the Nucleo-144 form factor and streams 2-channel PCM audio to a host PC via **TinyUSB** (USB Audio Class).

## Hardware Requirements

* **MCU Board:** STMicroelectronics **NUCLEO-N657X0-Q** (MB1940)
* **Microphone Shield:** STMicroelectronics **X-NUCLEO-CCA02M2** (based on MP34DT06J digital MEMS microphones)
* **Cables:**
  * 1x USB Type-C cable for ST-LINK debugging and power
  * 1x USB Type-C cable for USB Device audio streaming 

## Key Features & Adaptations

* **MDF Ported from Discovery Kit:** Reconfigures the MDF peripheral clock tree, GPIO pinout, and DMA channels from the `STM32N6570-DK` reference example to match the ST morpho / Arduino headers on the `NUCLEO-N657X0-Q`.
* **2-Channel PDM-to-PCM Decimation:** Uses the on-chip MDF digital filters to decimate raw 1-bit PDM streams from the two onboard MP34DT06J microphones into 16-bit/24-bit PCM audio.
* **TinyUSB UAC2 / UAC1 Device:** Enumerates on Windows, macOS, and Linux as a standard 2-channel (stereo) USB microphone without requiring custom host drivers.
* **Flashless STM32N6 Boot Flow:** Configured for external Octo-SPI flash execution using a First Stage Boot Loader (FSBL) and signed application binary.

## Hardware Setup & Pinout

1. Mount the **X-NUCLEO-CCA02M2** onto the **NUCLEO-N657X0-Q** via the Arduino Uno V3 / ST morpho connectors.
2. Verify solder bridges on the X-NUCLEO-CCA02M2 so that `M1` (Left) and `M2` (Right) PDM data lines and the shared PDM clock route to the MDF pins configured in `.ioc`.
3. Set the boot mode switches/jumpers on the Nucleo board according to your workflow (Development mode for RAM debug via IDE, or Boot from External Flash for standalone operation).


## Software Prerequisites

* **STM32CubeIDE** (v2.0.0 or newer)
* **STM32CubeN6** MCU Firmware Package
* **STM32CubeProgrammer** (includes `STM32_SigningTool_CLI` and external flash loaders)

## Build & Flash Instructions

### 1. Import Project

1. Open **STM32CubeIDE**.
2. Go to **File > Open Projects from File System...** and select the root directory of this repository.
3. Please check here for the IDE set up https://community.st.com/stm32-mcus-60/how-to-debug-stm32n6-using-stm32cubeide-151187

### 2. Build & Sign

1. Build the **FSBL** project
2. The post-build script automatically invokes `STM32_SigningTool_CLI` to generate the signed binary (`*_sign.bin`) required by the STM32N6 Boot ROM.

### 3. Debug / Run

* **From STM32CubeIDE (Dev Mode):** Set the Nucleo boot pins to Dev mode, connect ST-LINK (`CN9`), and launch the debug configuration.
* **Standalone Flash:** Program the FSBL and signed application binary to the external Octo-SPI flash using `STM32CubeProgrammer` with the `MX25UM51245G_STM32N6570-NUCLEO.stldr` external loader.

## Testing Audio Streaming

1. Connect the Nucleo User USB port (`CN8`) to your PC.
2. Open your OS sound settings or an audio tool (e.g., Audacity) and select **TinyUSB Audio Device** (2-channel input).
3. Record or monitor the stream to verify stereo capture from the X-NUCLEO-CCA02M2

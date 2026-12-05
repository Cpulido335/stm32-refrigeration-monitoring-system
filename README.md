# RMS STM32 FreeRtos+CAN project

![STM32](https://img.shields.io/badge/STM32-NUCLEO--F446RE-03234B?style=flat-square)
![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS-008C45?style=flat-square)
![CAN](https://img.shields.io/badge/CAN-500%20kbit%2Fs-2563EB?style=flat-square)
![I2C](https://img.shields.io/badge/I2C-400%20kHz-7C3AED?style=flat-square)
![Language](https://img.shields.io/badge/Language-C-A8B9CC?style=flat-square)

## Project Overview

RMS is a Refrigeration Monitoring System that utilizes two *NUCLEO-F446RE* Boards running RTOS’s with CMSISV2 + HAL and communicating with each other through a CAN Bus. NodeA acts as the “Acquisition Node” and Collects readings from four temperature sensors and an ADXL345 accelerometer board. NodeB acts as the “Supervisor Node” and receives CAN messages from NodeA which it then displays over UART via its USART2 peripheral.

<p align="center">
  <img src="docs/photo2.jpeg" alt="Photograph of project" width="800">
</p>

---

## Temperature Acquisition

A handmade perfboard module facilitates much of the wiring and voltage division between each of the four 0.1% 10k Ohm *YAGEO 10KADCT-ND* resistors and a corresponding 10k@25C NTC thermistor. The midpoint between each voltage divider is then routed to one of four ADC input pins on NodeA. NodeA’s ADC1 Peripheral multiplexes between the four ADC pins to measure voltages. NodeA then uses this measured voltage to calculate resistance and temperature using the beta equation for negative temperature coefficient (NTC) thermistors in a dedicated task. There is one `readSensorX` task dedicated to each of the four thermistors.

Thermistors 1 and 2 are *TT0P-10KC8-T105-1500* pipe-temperature thermistors attached to the compressor's suction and discharge lines, respectively. Sensor 1 is connected to PA0 (ADC1 Channel 0), while Sensor 2 is connected to PA1 (ADC1 Channel 1). Sensors 3 and 4 are *103AT-4-70261* bead thermistors positioned inside the refrigerator and freezer compartments. Sensor 3 is connected to PA4 (ADC1 Channel 4), while Sensor 4 is connected to PA6 (ADC1 Channel 6). During testing, Sensors 1 through 4 recorded temperatures of approximately **79°F, 111°F, 39°F, and −1°F**, respectively.

## Perfboard Module

Also on the perfboard there is routing to a 5-pin header for ADXL345 accelerometer board (*VCC, GND, SDA, SCL, and INT1*). NodeA communicates with the ADXL345 accelerometer through its I2C1 peripheral. the perfboard design is shown in [RMS Electrical Schematic](docs/RMS_kicad.svg).

<p align="center">
  <img src="docs/photo3.jpeg" alt="Photograph of perfboard" width="650">
</p>

---

## Vibration Acquisition and Signal Processing

The ADXL345 is mounted to the Minifridge’s compressor and tracks vibration. The ADXL345 is configured to sample vibration at a sampling rate of 400hz, fire interrupts on INT1 when a new sample is ready and communicate at 400kHz (*I2C Fast-Mode*) through the driver I wrote for it. The ADXL345 has its CS ties to VCC to enable I2C mode as explained in its datasheet.

First the ADXL345 is initialized and configured in my driver code (*adxl345_driver.c & adxl345_driver.h*), then a dedicated task `findStrongestVibrationAxis` finds the strongest axis of vibration detected on the accelerometer. After `findStrongestVibrationAxis` finds the strongest axis of vibration it signals the task `sampleVibrationADXL345` which takes 1024 samples from the strongest axis and stores them in the vibration frame/buffer. `sampleVibrationADXL345` then signals tasks: `FFT_VibrationBuffer`, and `calculateRMSVibrationFrame` that the vibration frame is ready.

The compressor state is determined by calculating the root-mean-square of the vibration frame and comparing that value against defined thresholds. The task `FFT_VibrationBuffer` performs a Fast-Fourier-Transform (FFT) on the vibration frame to find the strongest vibration frequency. Both `findStrongestVibrationAxis` and `sampleVibrationADXL345` are heavily interrupt-driven allowing the tasks to delay in a non-blocking manner between ADXL345 reads to give time for other tasks to run. NodeA uses the ARM CMSIS-DSP library to perform the FFT and calculate the RMS after removing the DC offset from the sampled data.

---

## CAN Communication and Fault Monitoring

Every Temperature, Voltage, and Resistance value along with the RMS and Strongest Vibration Frequency are sent by NodeA through its CAN1 peripheral via the `SendMessagesCAN` task to NodeB’s CAN1 peripheral. `SendMessagesCAN` runs periodically and sends all relevant readings and values along with a heartbeat message containing NodeA’s uptime in milliseconds. If NodeB goes two seconds without receiving a heartbeat from Node A, it marks Node A as disconnected and resets its stored uptime to zero. Sixteen or more possible error codes can be sent from NodeA to NodeB through the CAN bus with UART terminal error-code handling on NodeB.

## Node B — Supervisor Node

NodeB is the Supervisor Node whose job it is to receive messages from NodeA and display the relevant data over its USART2 interface. The onboard ST-Link allows USART2 to communicate via a COM port with a PC through its Mini USB-B cable. NodeB only has two essential tasks: `HandleCANMessages` and `DisplayStatsUART`. `HandleCANMessages` receives all CAN messages over the CAN Bus and updates variables and `DisplayStatsUART` prints the information in a human readable format over the USART2 interface. I powered both my boards through their MiniUSB-B connectors on their ST-Links.

<!-- PHOTOGRAPH OF TERMINAL(gonna_have_Soon) -->

## System Configuration

Both boards are configured to run at **100MHz** with a tick rate of **1000Hz**.

Both boards are connected to SN65HVD230 CAN Board Transceiver Modules which terminate the CAN bus at both ends internally with 120 Ohm resistors. Both nodes communicate over a CAN bus configured for a bitrate of **500 kbit/s**

---

## Components List — STM32 Refrigerator Monitoring System

| Qty. | Component | Model / Specification | Purpose |
|:---:|---|---|---|
| 2 | STM32 microcontroller development boards | STMicroelectronics NUCLEO-F446RE | Node A performs sensor acquisition and signal processing; Node B receives and displays measurements. |
| 1 | Three-axis digital accelerometer | Analog Devices ADXL345 | Measures compressor vibrations at a configured 400 Hz output data rate over I²C. |
| 2 | Pipe-temperature thermistors | TT0P-10KC8-T105-1500 | Measure the compressor suction-line and discharge-line temperatures, respectively. |
| 2 | Bead thermistors | SEMITEC 103AT-4-70261 | Measure the refrigerator compartment and freezer compartment temperatures, respectively. |
| 4 | Precision fixed resistors | YAGEO 10KADCT-ND, 10 kΩ, 0.1% tolerance | Form voltage dividers with the four thermistors for temperature measurement through the STM32 ADC. |
| 1 | Custom Perfboard Module | unbranded | Provides mounting, interconnections, and voltage-divider circuitry for the four thermistor channels. |
| 1 | Mini-refrigerator | Arctic King | Refrigeration |

---

## Electrical Schematic

<p align="center">
  <a href="docs/RMS_kicad.svg">
    <img src="docs/RMS_kicad.svg" alt="RMS Electrical Schematic" width="1000">
  </a>
</p>


## Console Output

<p align="center">
  <a href="docs/RMS-console-screenshot.png">
    <img src="docs/RMS-console-screenshot.png" alt="RMS Console Screenshot" width="1000">
  </a>
</p>

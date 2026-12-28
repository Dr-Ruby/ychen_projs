# 12 V BLDC motor drive

A personal motor-controls project by Yizuo Chen. A six-switch inverter was simulated in LTspice and tested on a single-motor prototype with a DFRobot FIT1034 BLDC motor. Two KiCad carriers were designed for the same drive circuit, one for a single motor and one with four independent channels.

![Single-motor BLDC bench setup](bldc-bench-test.jpg)

[Engineering report](BLDC-Inverter-Simulation-Report.pdf) · [Bench video](bldc-bench-test.mp4) · [Single-motor PCB](single-motor-pcb.png) · [Four-motor PCB](four-motor-pcb.png)

[XIAO firmware guide](firmware/BLDC_Controller/README.md) · [Arduino sketch](firmware/BLDC_Controller/BLDC_Controller.ino) · [Windows monitor source and build guide](windows-monitor/README.md)

## Hardware

| Block | Implementation |
| --- | --- |
| 12 V inverter | Three half-bridges using six STP55NF06L MOSFETs and three IR2109PBF gate drivers |
| Controller | XIAO ESP32-S3 with a solder-down footprint and edge-accessible USB-C on the carrier |
| Rotor feedback | AS5600 magnetic encoder read over I²C |
| Bench current measurement | Two SparkFun ACS723 sensors on phases U and V, sampled by an Analog Discovery 2 (AD2) |
| Four-motor carrier | Four independent drive channels, each with its own XIAO, encoder interface, and 12 V input |

The report includes the LTspice results, complete wiring schematic, KiCad schematics, and color PCB layouts. The powered results below apply to the unloaded single-motor prototype. Fabricated-carrier and simultaneous four-motor validation are pending.

## Control and monitoring

```mermaid
flowchart LR
  UI["Windows UI<br/>Speed, duration, and live RPM"] -->|Target and heartbeat| MCU["XIAO ESP32-S3<br/>Alignment and speed control"]
  MCU -->|Three-phase PWM| Drive["Six-switch inverter"]
  Drive --> Motor["FIT1034 BLDC"]
  Motor --> Encoder["AS5600 angle feedback"]
  Encoder -->|I²C| MCU
  MCU -->|Measured speed| UI
  Drive -->|U and V phase current| AD2["ACS723 sensors and AD2"]
  AD2 -->|Calibrated readings| UI
```

- The rotor is aligned at startup to establish encoder direction and electrical zero. Targets from **1 to 29 RPM** use a position servo that follows the integrated speed reference.
- From **30 RPM** upward, a PI controller adjusts PWM amplitude from the speed error. Higher-speed profiles use a **4 kHz** commutation update and a **20 kHz** PWM carrier.
- The desktop app accepts whole-number targets from **1 to 2,000 RPM**. It displays encoder-measured shaft speed about four times per second with an eight-second history. The total run time includes alignment and acceleration.
- For monitored runs, the host stops the drive if either measured phase exceeds **0.320 A peak** or **0.200 A RMS**. The XIAO also disables its outputs if the host heartbeat is lost.

## Unloaded bench results

| Target | Encoder reading and outcome |
| --- | --- |
| 1 RPM | 0.86 RPM observed during a timed run |
| 29 RPM | 28.5 RPM observed during a timed run |
| 100 RPM | 102.7 RPM observed during a timed run |
| 1,000 RPM | 978.5–1,003.6 RPM after ramp-up in two fixed-rate runs |
| 1,750 RPM | 1,716.8 RPM observed during a timed desktop-app run |
| 1,900 RPM | 1,883.1–1,901.8 RPM in a 48-second run with smoothed commutation. |
| 2,000 RPM | 1,979.7–2,001.6 RPM in a 52-second run with smoothed commutation and a 43% PWM ceiling. |

Command generation was verified for every integer target at both allowed duration bounds. Powered validation covered selected unloaded setpoints. Earlier high-speed trials encountered peak-current trips. The tuned 1,900 and 2,000 RPM runs completed with the same phase-current limits.


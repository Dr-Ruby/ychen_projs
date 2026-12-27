# XIAO ESP32-S3 motor controller

[Arduino sketch](BLDC_Controller.ino) · [Project overview and schematics](../../README.md)

The XIAO controls one three-phase FIT1034 drive channel. The sketch reads the AS5600 rotor angle over I²C, generates PWM for the three IR2109 gate drivers, and reports shaft speed and controller status over USB serial. The four-motor carrier replicates this channel with one XIAO per motor.

## Build and upload

1. Open `BLDC_Controller.ino` from the `BLDC_Controller` folder in Arduino IDE.
2. Install the Espressif `esp32` board package. The bench build used version **4.0.0** and the **XIAO_ESP32S3** board.
3. Use **Hardware CDC and JTAG** for USB Mode and enable USB CDC on Boot. The sketch uses the board core and `Wire`.
4. With inverter 12 V off, plug in the XIAO over USB-C, select its port, and upload. Open a USB serial terminal at **115200 baud** with a newline line ending. The controller starts idle with all three driver enables low.

## Pin map

| XIAO pin | ESP32-S3 GPIO | Signal |
| --- | --- | --- |
| D0, D1, D3 | 1, 2, 4 | PWM for phases U, V, W |
| D8, D9, D10 | 7, 8, 9 | Driver enables for phases U, V, W |
| D4, D5 | 5, 6 | AS5600 SDA and SCL |
| D7 | 44 | Motor-running LED |
| 3V3, GND | — | Encoder supply and common return |

## Control strategy

- A 1.7-second alignment sequence establishes electrical zero and encoder direction. The speed reference is ramped after alignment.
- From 1 to 29 RPM, a position servo follows the integrated speed reference. At 30 RPM and above, a PI speed controller sets PWM amplitude.
- The PWM carrier runs at 20 kHz. High-speed profiles use a separate 4 kHz timer to update commutation. The `smooth` option adjusts the predicted angular velocity to correct encoder phase error without stepping the commutation angle. The Windows app selects this mode for commands from 1,900 to 2,000 RPM.
- The XIAO is responsible for timing, encoder and commutation checks, and disabling the inverter. Phase currents are measured independently by two ACS723 sensors and the AD2. The Windows monitor permits operation while valid measurements stay within **0.320 A peak** and **0.200 A RMS** on both measured phases.

## Serial interface

| Command | Purpose |
| --- | --- |
| `status` | Show operating mode, enabled legs, PWM duties, encoder status, and last stop reason |
| `telemetry` | Return one `LIVE` line with measured speed, reference speed, validity, controller state, PWM amplitude, and maximum encoder sample interval |
| `encoder` | Read rotor-angle and magnet diagnostics |
| `selftest` and `selftest fixed` | Check the PWM and fixed-rate timers with all inverter legs disabled |
| `guard closed <rpm> <seconds>` | Start a timed closed-loop run through the current-monitoring host |
| `guard closed <rpm> until-stop` | Run while the host remains active, using the same fault checks |
| `stop` | Disable all three legs |
| `help` | List commands and tuning options |

Guarded commands require a current-monitoring host that sends `alive` only while current captures and encoder telemetry are valid. The desktop monitor handles this automatically. The firmware disables the inverter if the heartbeat is missing for 550 ms. For the high-speed commands below, the first number after the duration is the PWM amplitude ceiling in percent, and the second is the added timing lead in microseconds.

```text
guard closed 1900 35 41 0 fixed smooth
guard closed 2000 35 43 0 fixed headroom smooth
```

## Bench verification

| Commanded speed | Measured speed near the end | Highest sampled phase current |
| --- | --- | --- |
| 1,900 RPM | 1,883.1–1,901.8 RPM, mean 1,892.0 RPM | 0.212 A peak, 0.167 A RMS |
| 2,000 RPM | 1,979.7–2,001.6 RPM, mean 1,989.6 RPM | 0.193 A peak, 0.166 A RMS |

These were unloaded tests on the single-motor prototype with the original wiring and phase-current thresholds. The AS5600 continued to report a weak magnetic field. The installed app also completed a 35-second run and a roughly 55-second run at the 2,000 RPM setting. The longer run was ended manually and showed 1,991.9 RPM at a steady 2,000 RPM reference.

# Windows BLDC Serial Monitor

[BLDC project overview](../README.md) · [XIAO firmware and upload guide](../firmware/BLDC_Controller/README.md)

The WinForms app sets the motor speed and run duration over USB serial, displays AS5600 shaft speed, and supervises the two phase-current measurements through a Digilent Analog Discovery 2 (AD2). It includes timed and continuous run modes and saves a waveform when the current monitor trips.

## Build on Windows

Use 64-bit Windows with the .NET Framework C# compiler. Install [Digilent WaveForms](https://digilent.com/shop/waveforms/) before connecting the AD2 to the app. The monitor was developed with WaveForms 3.21.3 and loads the 64-bit `dwf.dll` from the default `C:\Program Files (x86)\Digilent\WaveForms3` installation.

Download all four `.cs` files into one folder. In PowerShell, change to that folder and run:

```powershell
$csc = Join-Path $env:WINDIR "Microsoft.NET\Framework64\v4.0.30319\csc.exe"
& $csc /nologo /target:winexe /platform:x64 /reference:System.Windows.Forms.dll /reference:System.Drawing.dll "/out:BLDC Serial Monitor.exe" "BLDC Serial Monitor.cs" "Ad2Calibration.cs" "PhaseCurrentMonitor.cs" "SpeedProfile.cs"
```

## Connect the XIAO and AD2

1. With inverter 12 V off, connect the XIAO and AD2 to the PC by USB. Flash the matching [XIAO firmware](../firmware/BLDC_Controller/README.md). The monitor uses **115200 baud** and opens **COM3** by default. Close other serial monitors using that port.
2. Wire the two calibrated ACS723 current-sensor outputs to the AD2 as shown below. Close WaveForms before pressing **Run** so the app can acquire the AD2.

| AD2 connection | BLDC bench connection |
| --- | --- |
| `1+` | Phase U sensor output, `VO_U` |
| `2+` | Phase V sensor output, `VO_V` |
| `1−`, `2−`, and `GND` | Sensor ground and inverter `DC−` reference |
| `V+` when the AD2 powers the sensors | Sensor `VCC` on the separate 5 V sensor rail |

Select **Power sensors from AD2 +5 V** when AD2 V+ is the sensor supply. For an independent regulated sensor supply, clear the checkbox and use the common ground reference. The [engineering report](../BLDC-Inverter-Simulation-Report.pdf) shows the complete wiring.

## Set the calibration

Create `%LOCALAPPDATA%\BLDC Serial Monitor\calibration.ini`. Enter the serial shown for the AD2 in WaveForms and the measured signed gain for each sensor channel. A period is used as the decimal separator.

```ini
ad2_serial=YOUR_AD2_SERIAL
gain_u_v_per_a=YOUR_MEASURED_U_GAIN
gain_v_v_per_a=YOUR_MEASURED_V_GAIN
```

Measure each gain with the motor and inverter disconnected from the calibration loop. Record sensor output at zero current and at a known current through the sensor, then divide the voltage change by the current in amperes. Keep the result’s sign and remeasure after changing a sensor gain setting. The app measures the zero-current offsets each time **Run** is pressed and requires a valid calibration for the connected AD2.

## Run and stop

1. Launch `BLDC Serial Monitor.exe`. With 12 V off, confirm the serial log reports idle with `en=000`. Use `encoder`, `selftest`, or `selftest fixed` in the diagnostic box to check the controller before enabling inverter power.
2. For an unloaded bench run, secure the motor and turn on the current-limited 12 V supply. Enter a target RPM and set the total duration, which includes alignment and acceleration. Choose **Run until Stop** for continuous operation, then click **Run**.
3. Watch the measured speed and current readouts. Click **Stop** to end the run and wait for idle before unplugging either USB cable.

The app stops on a sampled peak above **0.320 A** or RMS above **0.200 A** on either measured phase. The XIAO disables the outputs when it loses the monitoring heartbeat. Trip waveforms are saved in `%LOCALAPPDATA%\BLDC Serial Monitor\Trips` and the serial log shows the file path.

## Reconnect the XIAO

The sketch stays in flash across USB disconnects. Plug the XIAO back in with a data-capable USB cable. If it returns on the same port, click **Connect** or reopen the monitor. If its port changed, check **Device Manager → Ports (COM & LPT)**, then launch the app with that port:

```powershell
& ".\BLDC Serial Monitor.exe" COM4
```

Replace `COM4` with the actual port. If `COM3` opens but a command produces *The semaphore timeout period has expired*, switch off inverter 12 V and press the XIAO’s **RESET** button once with USB connected. Reconnect the app and send `status`. A healthy connection returns an idle status and updates live telemetry. [Seeed XIAO USB and serial setup](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/).

## Operation without the AD2

The XIAO uses the AS5600 for closed-loop speed feedback, so the speed loop itself can operate independently of the AD2. This app’s **Run** uses the AD2 for phase-current supervision. To retain phase-current protection with an AD2-free setup, an external current-monitor module can connect to the existing `VO_U`, `VO_V`, and ground header and supply calibrated readings to a compatible host or controller. The four-motor carrier already brings these signals out at J108, J208, J308, and J408. The sensor rail needs a regulated 5 V source when AD2 V+ is absent.

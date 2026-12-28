using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

internal sealed class PhaseCurrentMonitor
{
    internal const double PeakLimit = 0.320;
    internal const double RmsLimit = 0.200;
    private const double SampleRate = 160000;
    private const int Samples = 8192;

    private volatile bool cancel;
    private volatile bool finished;
    private volatile string failure;
    private volatile string tripCapture;
    private volatile Reading latest;

    internal bool Finished { get { return finished; } }
    internal string Failure { get { return failure; } }
    internal string TripCapture { get { return tripCapture; } }
    internal Reading Latest { get { return latest; } }

    internal PhaseCurrentMonitor(bool powerSensors)
    {
        var thread = new Thread(delegate() { Acquire(powerSensors); });
        thread.IsBackground = true;
        thread.Start();
    }

    internal void Cancel() { cancel = true; }

    internal sealed class Reading
    {
        internal readonly double Peak;
        internal readonly double Rms;
        internal readonly bool NearRail;
        internal readonly int PeakSample;
        internal readonly int PeakPhase;
        private readonly long recordedAt = Stopwatch.GetTimestamp();

        internal Reading(double peak, double rms, bool nearRail, int peakSample, int peakPhase)
        {
            Peak = peak;
            Rms = rms;
            NearRail = nearRail;
            PeakSample = peakSample;
            PeakPhase = peakPhase;
        }

        internal bool IsFresh
        {
            get { return Stopwatch.GetTimestamp() - recordedAt < Stopwatch.Frequency / 4; }
        }
    }

    private void Acquire(bool powerSensors)
    {
        int device = 0;
        try
        {
            Dwf.Load();
            Ad2Calibration calibration = Ad2Calibration.Load();
            device = OpenCalibratedDevice(calibration.SerialNumber);
            Verify(Dwf.FDwfDeviceAutoConfigureSet(device, 0), "Configure the AD2");
            if (powerSensors)
            {
                Verify(Dwf.FDwfAnalogIOChannelNodeSet(device, 0, 1, 5.0), "Set sensor supply voltage");
                Verify(Dwf.FDwfAnalogIOChannelNodeSet(device, 0, 0, 1.0), "Enable the positive sensor supply");
                Verify(Dwf.FDwfAnalogIOChannelNodeSet(device, 1, 0, 0.0), "Disable the negative supply");
                Verify(Dwf.FDwfAnalogIOEnableSet(device, 1), "Enable the AD2 supplies");
                Verify(Dwf.FDwfAnalogIOConfigure(device), "Apply the sensor supply settings");
            }

            Verify(Dwf.FDwfAnalogInFrequencySet(device, SampleRate), "Set current sample rate");
            Verify(Dwf.FDwfAnalogInBufferSizeSet(device, Samples), "Set current capture length");
            Verify(Dwf.FDwfAnalogInAcquisitionModeSet(device, 0), "Choose single captures");
            Verify(Dwf.FDwfAnalogInTriggerSourceSet(device, 0), "Disable external triggering");
            for (int channel = 0; channel < 2; channel++)
            {
                Verify(Dwf.FDwfAnalogInChannelEnableSet(device, channel, 1), "Enable phase-current channel");
                Verify(Dwf.FDwfAnalogInChannelRangeSet(device, channel, 5.0), "Set current input voltage range");
                Verify(Dwf.FDwfAnalogInChannelOffsetSet(device, channel, 2.5), "Center the current input range");
            }
            Verify(Dwf.FDwfAnalogInConfigure(device, 1, 0), "Apply current capture settings");
            for (int tick = 0; tick < 40 && !cancel; tick++) Thread.Sleep(50);

            var phaseU = new double[Samples];
            var phaseV = new double[Samples];
            var filteredU = new double[Samples];
            var filteredV = new double[Samples];
            double zeroU = 0, zeroV = 0;
            for (int frame = 0; frame < 2 && Capture(device, phaseU, phaseV); frame++)
            {
                zeroU += IdleVoltage(phaseU) / 2;
                zeroV += IdleVoltage(phaseV) / 2;
            }
            while (Capture(device, phaseU, phaseV))
            {
                Reading reading = Measure(phaseU, phaseV, zeroU, zeroV,
                                          calibration.GainU, calibration.GainV, filteredU, filteredV);
                if (reading.NearRail || reading.Peak > PeakLimit || reading.Rms > RmsLimit)
                {
                    failure = reading.NearRail ? "Current sensor output approached a rail." :
                        string.Format("Current trip at {0:F3} A peak ({1}) and {2:F3} A RMS.",
                                      reading.Peak, reading.PeakPhase == 0 ? "U" : "V", reading.Rms);
                    SaveTripCapture(phaseU, phaseV, filteredU, filteredV, zeroU, zeroV, reading);
                    return;
                }
                if (latest == null && (reading.Rms > 0.040 || reading.Peak > 0.100))
                    throw new InvalidOperationException("Current channels are active or noisy at idle. Check VO_U and VO_V.");
                latest = reading;
            }
        }
        catch (Exception error)
        {
            if (!cancel && failure == null) failure = error.Message;
        }
        finally
        {
            if (device != 0)
            {
                if (powerSensors)
                {
                    Dwf.FDwfAnalogIOEnableSet(device, 0);
                    Dwf.FDwfAnalogIOConfigure(device);
                }
                Dwf.FDwfDeviceClose(device);
            }
            finished = true;
        }
    }

    private void SaveTripCapture(double[] phaseU, double[] phaseV, double[] filteredU, double[] filteredV,
                                 double zeroU, double zeroV, Reading reading)
    {
        try
        {
            string directory = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                                            "BLDC Serial Monitor", "Trips");
            Directory.CreateDirectory(directory);
            string path = Path.Combine(directory, DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-ffff'Z'",
                                        CultureInfo.InvariantCulture) + ".csv");
            using (var writer = new StreamWriter(path))
            {
                writer.WriteLine("# sample_rate_hz={0}; zero_u_v={1:F6}; zero_v_v={2:F6}; peak_sample={3}; peak_phase={4}",
                                 SampleRate, zeroU, zeroV, reading.PeakSample, reading.PeakPhase == 0 ? "U" : "V");
                writer.WriteLine("time_ms,raw_u_v,raw_v_v,filtered_u_a,filtered_v_a");
                for (int i = 0; i < phaseU.Length; i++)
                {
                    writer.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0:F6},{1:F6},{2:F6},{3:F6},{4:F6}",
                        1000 * i / SampleRate, phaseU[i], phaseV[i], filteredU[i], filteredV[i]));
                }
            }
            tripCapture = path;
        }
        catch (Exception error)
        {
            if (!(error is IOException || error is UnauthorizedAccessException)) throw;
            tripCapture = "Could not save the trip waveform. " + error.Message;
        }
    }

    private static int OpenCalibratedDevice(string calibratedSerial)
    {
        int count;
        Verify(Dwf.FDwfEnum(3, out count), "Find the Analog Discovery 2");
        for (int index = 0; index < count; index++)
        {
            var serial = new StringBuilder(32);
            Verify(Dwf.FDwfEnumSN(index, serial), "Read the AD2 serial number");
            string serialNumber = serial.ToString().Trim();
            if (serialNumber.StartsWith("SN:", StringComparison.OrdinalIgnoreCase)) serialNumber = serialNumber.Substring(3).Trim();
            if (!string.Equals(serialNumber, calibratedSerial, StringComparison.OrdinalIgnoreCase)) continue;
            int device;
            Verify(Dwf.FDwfDeviceOpen(index, out device), "Open the calibrated AD2. Release it in WaveForms if it is busy");
            if (device != 0) return device;
        }
        throw new InvalidOperationException("The calibrated AD2 is unavailable. Connect it and release it in WaveForms.");
    }

    private bool Capture(int device, double[] phaseU, double[] phaseV)
    {
        if (cancel) return false;
        Verify(Dwf.FDwfAnalogInConfigure(device, 0, 1), "Start a current capture");
        var clock = Stopwatch.StartNew();
        while (!cancel && clock.ElapsedMilliseconds < 300)
        {
            byte state;
            Verify(Dwf.FDwfAnalogInStatus(device, 1, out state), "Read AD2 capture status");
            if (state == 2)
            {
                int samples;
                Verify(Dwf.FDwfAnalogInStatusSamplesValid(device, out samples), "Count captured samples");
                if (samples < Samples) throw new InvalidOperationException("The AD2 returned an incomplete current capture.");
                Verify(Dwf.FDwfAnalogInStatusData(device, 0, phaseU, Samples), "Read phase U current");
                Verify(Dwf.FDwfAnalogInStatusData(device, 1, phaseV, Samples), "Read phase V current");
                return true;
            }
            Thread.Sleep(4);
        }
        if (cancel) return false;
        throw new TimeoutException("Current capture timed out. The drive was stopped.");
    }

    private static double IdleVoltage(double[] samples)
    {
        double sum = 0;
        foreach (double voltage in samples)
        {
            if (double.IsNaN(voltage) || double.IsInfinity(voltage))
                throw new InvalidOperationException("Invalid voltage in the idle current capture.");
            sum += voltage;
        }
        double average = sum / samples.Length;
        if (average < 1 || average > 4)
            throw new InvalidOperationException("Sensor outputs are outside the idle range. Check sensor power and both leads.");
        return average;
    }

    internal static Reading Measure(double[] phaseU, double[] phaseV, double zeroU, double zeroV,
                                    double gainU, double gainV,
                                    double[] traceU = null, double[] traceV = null)
    {
        double alpha = 1 - Math.Exp(-2 * Math.PI * 2000 / SampleRate);
        double filteredU = phaseU[0], filteredV = phaseV[0];
        double peak = 0, squaresU = 0, squaresV = 0;
        int peakSample = -1, peakPhase = 0;
        bool nearRail = false;
        int discard = (int)(SampleRate / 1000);
        for (int i = 0; i < phaseU.Length; i++)
        {
            double u = phaseU[i], v = phaseV[i];
            if (!(u >= 0.15 && u <= 4.85 && v >= 0.15 && v <= 4.85)) nearRail = true;
            filteredU += alpha * (u - filteredU);
            filteredV += alpha * (v - filteredV);
            double ampsU = (filteredU - zeroU) / gainU;
            double ampsV = (filteredV - zeroV) / gainV;
            if (traceU != null) traceU[i] = ampsU;
            if (traceV != null) traceV[i] = ampsV;
            if (i < discard) continue;
            double magnitudeU = Math.Abs(ampsU), magnitudeV = Math.Abs(ampsV);
            double magnitude = Math.Max(magnitudeU, magnitudeV);
            if (magnitude > peak)
            {
                peak = magnitude;
                peakSample = i;
                peakPhase = magnitudeU >= magnitudeV ? 0 : 1;
            }
            squaresU += ampsU * ampsU;
            squaresV += ampsV * ampsV;
        }
        return new Reading(peak, Math.Sqrt(Math.Max(squaresU, squaresV) / (phaseU.Length - discard)),
                           nearRail, peakSample, peakPhase);
    }

    private static void Verify(int succeeded, string action)
    {
        if (succeeded != 0) return;
        var message = new StringBuilder(512);
        Dwf.FDwfGetLastErrorMsg(message);
        throw new IOException(action + ". " + message.ToString());
    }

    private static class Dwf
    {
        private const string Library = "dwf.dll";
        private const CallingConvention Convention = CallingConvention.Cdecl;
        private static IntPtr runtime;

        internal static void Load()
        {
            if (runtime != IntPtr.Zero) return;
            string folder = Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86);
            string path = Path.Combine(folder, @"Digilent\WaveForms3\dwf.dll");
            runtime = LoadLibraryEx(path, IntPtr.Zero, 8);
            if (runtime == IntPtr.Zero)
                throw new IOException("The Digilent WaveForms runtime could not be loaded.");
        }

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr LoadLibraryEx(string file, IntPtr handle, uint flags);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfGetLastErrorMsg(StringBuilder message);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfEnum(int filter, out int count);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfEnumSN(int index, StringBuilder serial);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfDeviceOpen(int index, out int device);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfDeviceClose(int device);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfDeviceAutoConfigureSet(int device, int enabled);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogIOChannelNodeSet(int device, int channel, int node, double value);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogIOEnableSet(int device, int enabled);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogIOConfigure(int device);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInFrequencySet(int device, double rate);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInBufferSizeSet(int device, int samples);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInAcquisitionModeSet(int device, int mode);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInTriggerSourceSet(int device, byte source);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInChannelEnableSet(int device, int channel, int enabled);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInChannelRangeSet(int device, int channel, double range);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInChannelOffsetSet(int device, int channel, double offset);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInConfigure(int device, int reconfigure, int start);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInStatus(int device, int read, out byte state);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInStatusSamplesValid(int device, out int samples);
        [DllImport(Library, CallingConvention = Convention)] internal static extern int FDwfAnalogInStatusData(int device, int channel, [Out] double[] values, int samples);
    }
}

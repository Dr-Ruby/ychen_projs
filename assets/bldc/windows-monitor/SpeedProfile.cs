using System;
using System.Globalization;

internal static class SpeedProfile
{
    internal const int MinRpm = 1;
    internal const int MaxRpm = 2000;

    private static readonly int[] Speeds = { 731, 900, 1000, 1100, 1250, 1300, 1400, 1550, 1700, 1750, 1850, 1925, 2000 };
    private static readonly int[] Amplitudes = { 19, 21, 23, 25, 28, 29, 31, 34, 37, 37, 40, 41, 42 };
    private static readonly int[] Leads = { 350, 350, 350, 350, 250, 150, 150, 150, 150, 0, 0, 0, 0 };

    internal static int MaximumSeconds(int rpm) { return rpm > 1000 ? 35 : 15; }

    internal static int MinimumSeconds(int rpm)
    {
        if (rpm < 30) return 6;
        if (rpm <= 730) return Math.Max(4, (int)Math.Ceiling(1.7 + rpm / 170.0 + 2));
        double ramp = 620 / 170.0 + (rpm - 620) / 55.0;
        return Math.Min(MaximumSeconds(rpm), (int)Math.Ceiling(1.7 + ramp + 4));
    }

    internal static string Command(int rpm, int seconds, bool untilStopped = false)
    {
        if (rpm < MinRpm || rpm > MaxRpm) throw new ArgumentOutOfRangeException("rpm");
        if (!untilStopped && (seconds < MinimumSeconds(rpm) || seconds > MaximumSeconds(rpm)))
            throw new ArgumentOutOfRangeException("seconds");
        string duration = untilStopped ? "until-stop" : seconds.ToString(CultureInfo.InvariantCulture);
        string command = string.Format(CultureInfo.InvariantCulture, "guard closed {0} {1}", rpm, duration);
        if (rpm <= 500) return command;
        if (rpm <= 730) return command + " " + ((int)Math.Ceiling(0.026 * rpm)).ToString(CultureInfo.InvariantCulture);

        int upper = Array.BinarySearch(Speeds, rpm);
        int amplitude, lead;
        if (upper >= 0)
        {
            amplitude = Amplitudes[upper];
            lead = Leads[upper];
        }
        else
        {
            upper = ~upper;
            int lower = upper - 1;
            double share = (rpm - Speeds[lower]) / (double)(Speeds[upper] - Speeds[lower]);
            amplitude = (int)Math.Ceiling(Amplitudes[lower] + share * (Amplitudes[upper] - Amplitudes[lower]));
            lead = (int)Math.Round(Leads[lower] + share * (Leads[upper] - Leads[lower]));
        }
        if (rpm == MaxRpm) amplitude = 43;
        string fixedCommand = string.Format(CultureInfo.InvariantCulture, "{0} {1} {2} fixed", command, amplitude, lead);
        if (rpm >= 1950) fixedCommand += " headroom";
        if (rpm >= 1900) fixedCommand += " smooth";
        return fixedCommand;
    }
}

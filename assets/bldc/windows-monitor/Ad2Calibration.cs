using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;

internal sealed class Ad2Calibration
{
    internal readonly string SerialNumber;
    internal readonly double GainU;
    internal readonly double GainV;

    private Ad2Calibration(string serialNumber, double gainU, double gainV)
    {
        SerialNumber = serialNumber;
        GainU = gainU;
        GainV = gainV;
    }

    internal static Ad2Calibration Load()
    {
        string path = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                                   "BLDC Serial Monitor", "calibration.ini");
        try
        {
            return Parse(File.ReadAllLines(path));
        }
        catch (FileNotFoundException)
        {
            throw new IOException("Create the AD2 calibration file at " + path + ". See the monitor README.");
        }
        catch (DirectoryNotFoundException)
        {
            throw new IOException("Create the AD2 calibration file at " + path + ". See the monitor README.");
        }
        catch (FormatException error)
        {
            throw new IOException("Invalid AD2 calibration in " + path + ". " + error.Message, error);
        }
    }

    internal static Ad2Calibration Parse(string[] lines)
    {
        var settings = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        foreach (string line in lines)
        {
            string text = line.Trim();
            if (text.Length == 0 || text.StartsWith("#", StringComparison.Ordinal)) continue;
            int separator = text.IndexOf('=');
            if (separator < 1) throw new FormatException("Each calibration entry must have a key and value.");
            string key = text.Substring(0, separator).Trim();
            if (settings.ContainsKey(key)) throw new FormatException("Duplicate calibration key: " + key);
            settings.Add(key, text.Substring(separator + 1).Trim());
        }

        string serial;
        if (!settings.TryGetValue("ad2_serial", out serial) || serial.Length == 0)
            throw new FormatException("Enter the serial number under ad2_serial.");
        if (serial.StartsWith("SN:", StringComparison.OrdinalIgnoreCase)) serial = serial.Substring(3).Trim();
        if (serial.Length == 0) throw new FormatException("Enter the serial number after SN:.");

        return new Ad2Calibration(serial, ReadGain(settings, "gain_u_v_per_a"), ReadGain(settings, "gain_v_v_per_a"));
    }

    private static double ReadGain(Dictionary<string, string> settings, string key)
    {
        string text;
        double gain;
        if (!settings.TryGetValue(key, out text) ||
            !double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out gain) ||
            double.IsNaN(gain) || double.IsInfinity(gain) || gain == 0)
            throw new FormatException("Enter the measured signed voltage gain in V/A under " + key + ".");
        return gain;
    }
}


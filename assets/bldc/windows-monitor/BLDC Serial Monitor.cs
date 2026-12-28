using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Text.RegularExpressions;
using System.Windows.Forms;

internal sealed class BldcMonitor : Form
{
    private const int Baud = 115200;
    private const int DefaultRpm = 100;
    private const int DefaultSeconds = 6;
    private const int HistoryMilliseconds = 8000;
    private static readonly Color Ink = Color.FromArgb(20, 34, 59);
    private static readonly Color Muted = Color.FromArgb(73, 91, 116);
    private static readonly Color Blue = Color.FromArgb(21, 84, 181);
    private static readonly Color Red = Color.FromArgb(165, 38, 59);
    private static readonly Color Green = Color.FromArgb(17, 102, 72);
    private static readonly Regex Telemetry = new Regex(
        @"^LIVE rpm=(-?\d+(?:\.\d+)?) valid=([01]) mode=([a-z_]+) ready=([01])(?: ref=(-?\d+(?:\.\d+)?) amp=(-?\d+(?:\.\d+)?) sample_us=(\d+))?$");

    private enum RunPhase { Idle, Arming, Starting, Running, Stopping }

    private struct SpeedPoint
    {
        internal long Time;
        internal double Rpm;
    }

    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly Queue<SpeedPoint> speedHistory = new Queue<SpeedPoint>();
    private readonly StringBuilder incomingLine = new StringBuilder();
    private readonly string portName;
    private readonly Label connection;
    private readonly Label measuredSpeed;
    private readonly Label measuredState;
    private readonly Label currentStatus;
    private readonly Label durationValue;
    private readonly Label durationMin;
    private readonly Label durationMax;
    private readonly Label durationNote;
    private readonly Panel chart;
    private readonly Button connect;
    private readonly Button run;
    private readonly Button stop;
    private readonly TrackBar speed;
    private readonly NumericUpDown speedInput;
    private readonly TrackBar duration;
    private readonly CheckBox continuous;
    private readonly CheckBox sensorPower;
    private readonly RichTextBox log;
    private readonly TextBox command;
    private readonly Button send;
    private readonly Timer poll;

    private SerialPort serial;
    private PhaseCurrentMonitor current;
    private RunPhase phase;
    private string pendingCommand;
    private string lastTracking;
    private string driveMode = "";
    private bool controllerReady;
    private bool speedValid;
    private long lastTelemetry = -10000;
    private long nextTelemetry;
    private long nextHeartbeat;
    private long phaseDeadline;

    [STAThread]
    private static void Main(string[] args)
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new BldcMonitor(args.Length > 0 ? args[0] : "COM3"));
    }

    private BldcMonitor(string portName)
    {
        this.portName = portName;
        Text = "BLDC Serial Monitor";
        ClientSize = new Size(780, 728);
        MinimumSize = new Size(650, 704);
        StartPosition = FormStartPosition.CenterScreen;
        BackColor = Color.FromArgb(242, 245, 250);
        ForeColor = Ink;
        Font = new Font("Segoe UI", 10);
        var serialFont = new Font("Consolas", 10);

        Label title = AddLabel("BLDC motor control", 28, 14, 310, 42, Ink);
        title.Font = new Font("Segoe UI", 22, FontStyle.Bold);
        connection = AddRightLabel("", 417, 20, 225, 32, Muted);
        connect = AddButton("Connect", 654, 20, 98, 32, Blue);
        connect.Anchor = AnchorStyles.Top | AnchorStyles.Right;
        connect.Click += delegate { OpenPort(); };

        AddLabel("Measured shaft speed", 28, 67, 210, 23, Muted);
        measuredSpeed = AddLabel("— RPM", 28, 90, 220, 50, Ink);
        measuredSpeed.Font = new Font("Segoe UI", 27, FontStyle.Bold);
        measuredSpeed.AccessibleName = "Measured shaft speed";
        measuredState = AddLabel("Waiting for controller", 28, 141, 232, 24, Muted);
        chart = new Panel
        {
            AccessibleName = "Measured shaft speed over the past eight seconds",
            BackColor = Color.White,
            Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right
        };
        chart.SetBounds(263, 69, 489, 96);
        chart.Paint += PaintSpeedChart;
        Controls.Add(chart);

        AddLabel("Target speed", 28, 180, 170, 25, Ink);
        AddRightLabel("RPM", 700, 177, 52, 29, Muted);
        speedInput = new NumericUpDown
        {
            AccessibleName = "Exact target speed in RPM",
            Anchor = AnchorStyles.Top | AnchorStyles.Right,
            Minimum = SpeedProfile.MinRpm,
            Maximum = SpeedProfile.MaxRpm,
            Value = DefaultRpm,
            TextAlign = HorizontalAlignment.Right,
            ThousandsSeparator = true,
            Font = new Font("Segoe UI", 13)
        };
        speedInput.SetBounds(606, 176, 94, 29);
        Controls.Add(speedInput);
        speed = AddSlider("Target speed in RPM", 211, SpeedProfile.MinRpm, SpeedProfile.MaxRpm, DefaultRpm, 50);
        AddLabel("1 RPM", 28, 240, 94, 22, Muted);
        AddRightLabel("2,000 RPM", 640, 240, 112, 22, Muted);

        AddLabel("Total run time", 28, 272, 190, 25, Ink);
        continuous = new CheckBox { Text = "Run until Stop", AccessibleName = "Run until stopped" };
        continuous.SetBounds(215, 272, 175, 25);
        continuous.CheckedChanged += delegate { UpdateDuration(); UpdateControls(); };
        Controls.Add(continuous);
        durationValue = AddRightLabel("", 610, 267, 142, 34, Blue);
        durationValue.Font = new Font("Segoe UI", 16, FontStyle.Bold);
        duration = AddSlider("Total run time in seconds, including alignment and ramp", 302, 4, 15, DefaultSeconds, 2);
        durationMin = AddLabel("", 28, 332, 80, 22, Muted);
        durationMax = AddRightLabel("", 672, 332, 80, 22, Muted);
        durationNote = AddLabel("", 115, 332, 412, 22, Muted);
        speedInput.ValueChanged += delegate { speed.Value = (int)speedInput.Value; UpdateDuration(); };
        speed.ValueChanged += delegate { speedInput.Value = speed.Value; UpdateDuration(); };
        duration.ValueChanged += delegate { durationValue.Text = duration.Value + " s"; };
        UpdateDuration();

        run = AddButton("Run", 28, 371, 120, 42, Blue);
        run.Click += delegate { BeginRun(); };
        stop = AddButton("Stop", 159, 371, 120, 42, Red);
        stop.Click += delegate { StopRun("Stop requested."); };
        sensorPower = new CheckBox
        {
            Text = "Power sensors from AD2 +5 V",
            AccessibleName = "Power phase-current sensors from the AD2 positive supply",
            Checked = true,
            AutoSize = false
        };
        sensorPower.SetBounds(304, 371, 335, 23);
        Controls.Add(sensorPower);
        currentStatus = AddLabel("AD2 current monitor required for Run", 304, 395, 448, 21, Muted);
        currentStatus.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;

        AddLabel("Serial monitor", 28, 430, 215, 25, Ink);
        AddRightLabel(Baud + " baud", 605, 430, 147, 25, Muted);
        log = new RichTextBox
        {
            AccessibleName = "Serial log",
            Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right,
            BackColor = Color.White,
            Font = serialFont,
            ReadOnly = true,
            DetectUrls = false,
            WordWrap = true,
            ScrollBars = RichTextBoxScrollBars.Vertical,
            TabStop = false
        };
        log.SetBounds(28, 460, 724, 195);
        Controls.Add(log);
        Label commandLabel = AddLabel("Diagnostic command", 28, 659, 200, 21, Muted);
        commandLabel.Anchor = AnchorStyles.Bottom | AnchorStyles.Left;
        command = new TextBox
        {
            AccessibleName = "Serial diagnostic command",
            Font = serialFont,
            Anchor = AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right
        };
        command.SetBounds(28, 685, 622, 28);
        Controls.Add(command);
        command.KeyDown += delegate(object sender, KeyEventArgs eventArgs)
        {
            if (eventArgs.KeyCode != Keys.Enter) return;
            eventArgs.SuppressKeyPress = true;
            SendTypedCommand();
        };
        send = AddButton("Send", 661, 681, 91, 35, Blue);
        send.Anchor = AnchorStyles.Bottom | AnchorStyles.Right;
        send.Click += delegate { SendTypedCommand(); };

        SetConnected(false);
        poll = new Timer { Interval = 50 };
        poll.Tick += delegate { PollSerial(); };
        Shown += delegate { poll.Start(); OpenPort(); };
        FormClosing += delegate
        {
            poll.Stop();
            if (phase != RunPhase.Idle) SendCommand("stop", false);
            ClosePort();
            poll.Dispose();
        };
    }

    private Label AddLabel(string value, int x, int y, int width, int height, Color color)
    {
        var label = new Label { Text = value, ForeColor = color, TextAlign = ContentAlignment.MiddleLeft };
        label.SetBounds(x, y, width, height);
        Controls.Add(label);
        return label;
    }

    private Label AddRightLabel(string value, int x, int y, int width, int height, Color color)
    {
        Label label = AddLabel(value, x, y, width, height, color);
        label.TextAlign = ContentAlignment.MiddleRight;
        label.Anchor = AnchorStyles.Top | AnchorStyles.Right;
        return label;
    }

    private Button AddButton(string value, int x, int y, int width, int height, Color color)
    {
        var button = new Button { Text = value, BackColor = color, ForeColor = Color.White, FlatStyle = FlatStyle.Flat };
        button.FlatAppearance.BorderSize = 0;
        button.SetBounds(x, y, width, height);
        Controls.Add(button);
        return button;
    }

    private TrackBar AddSlider(string name, int y, int minimum, int maximum, int value, int largeChange)
    {
        var slider = new TrackBar
        {
            AccessibleName = name, AutoSize = false,
            Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right,
            Minimum = minimum, Maximum = maximum, Value = value,
            SmallChange = 1, LargeChange = largeChange, TickStyle = TickStyle.None
        };
        slider.SetBounds(24, y, 732, 28);
        Controls.Add(slider);
        return slider;
    }

    private void UpdateDuration()
    {
        int rpm = (int)speedInput.Value;
        int previous = duration.Value;
        int lower = SpeedProfile.MinimumSeconds(rpm);
        int upper = SpeedProfile.MaximumSeconds(rpm);
        duration.SetRange(lower, upper);
        duration.Value = Math.Min(upper, Math.Max(lower, previous));
        durationValue.Text = continuous.Checked ? "Until Stop" : duration.Value + " s";
        durationMin.Visible = durationMax.Visible = !continuous.Checked;
        durationMin.Text = lower + " s";
        durationMax.Text = upper + " s";
        durationNote.Text = continuous.Checked ? "Stops on a fault or loss of monitoring" : "Includes alignment and ramp-up";
    }

    private void UpdateControls()
    {
        bool idle = phase == RunPhase.Idle;
        bool connected = serial != null;
        speed.Enabled = speedInput.Enabled = continuous.Enabled = sensorPower.Enabled = idle;
        duration.Enabled = idle && !continuous.Checked;
        run.Enabled = connected && idle && current == null && FreshTelemetry(clock.ElapsedMilliseconds) &&
                      controllerReady && speedValid && driveMode == "idle";
        stop.Enabled = connected;
        command.Enabled = send.Enabled = connected;
    }

    private void SetConnected(bool connected)
    {
        connection.Text = portName + (connected ? " connected" : " disconnected");
        connection.ForeColor = connected ? Green : Muted;
        connect.Enabled = !connected;
        connect.BackColor = connected ? Color.FromArgb(216, 224, 235) : Blue;
        UpdateControls();
    }

    private bool FreshTelemetry(long now) { return now - lastTelemetry < 750; }

    private void PaintSpeedChart(object sender, PaintEventArgs e)
    {
        Graphics graphics = e.Graphics;
        graphics.SmoothingMode = SmoothingMode.AntiAlias;
        long now = clock.ElapsedMilliseconds;
        long start = now - HistoryMilliseconds;
        while (speedHistory.Count != 0 && speedHistory.Peek().Time < start) speedHistory.Dequeue();
        double upper = 2;
        foreach (SpeedPoint point in speedHistory) upper = Math.Max(upper, point.Rpm * 1.08);
        var area = new RectangleF(46, 10, chart.Width - 62, chart.Height - 31);
        using (var grid = new Pen(Color.FromArgb(225, 232, 242)))
        using (var line = new Pen(Blue, 1.7f))
        using (var label = new SolidBrush(Muted))
        using (var font = new Font("Segoe UI", 8))
        {
            for (int i = 0; i <= 4; i++)
            {
                float x = area.Left + area.Width * i / 4;
                graphics.DrawLine(grid, x, area.Top, x, area.Bottom);
            }
            graphics.DrawLine(grid, area.Left, area.Top, area.Right, area.Top);
            graphics.DrawLine(grid, area.Left, area.Bottom, area.Right, area.Bottom);
            graphics.DrawString(upper.ToString("N0"), font, label, 5, area.Top - 3);
            graphics.DrawString("0", font, label, 25, area.Bottom - 8);
            graphics.DrawString("8 s ago", font, label, area.Left, area.Bottom + 4);
            graphics.DrawString("Now", font, label, area.Right - 25, area.Bottom + 4);
            PointF previous = PointF.Empty;
            long previousTime = -10000;
            foreach (SpeedPoint point in speedHistory)
            {
                var next = new PointF(area.Left + area.Width * (point.Time - start) / HistoryMilliseconds,
                    area.Bottom - area.Height * (float)(point.Rpm / upper));
                if (point.Time - previousTime < 750) graphics.DrawLine(line, previous, next);
                previous = next;
                previousTime = point.Time;
            }
        }
    }

    private void AppendLog(string text)
    {
        if (log.TextLength > 50000)
        {
            log.Select(0, 10000);
            log.SelectedText = "";
        }
        log.AppendText(text);
        log.SelectionStart = log.TextLength;
        log.ScrollToCaret();
    }

    private void OpenPort()
    {
        if (serial != null) return;
        try
        {
            serial = new SerialPort(portName, Baud) { DtrEnable = true, RtsEnable = false, WriteTimeout = 150 };
            serial.Open();
        }
        catch (Exception error)
        {
            ReportSerialError("Could not open " + portName, error);
            return;
        }
        SetConnected(true);
        AppendLog("Connected to " + portName + " at " + Baud + " baud.\n");
        SendCommand("status");
        nextTelemetry = 0;
    }

    private void ClosePort()
    {
        SerialPort previous = serial;
        serial = null;
        if (current != null) current.Cancel();
        phase = RunPhase.Idle;
        lastTelemetry = -10000;
        incomingLine.Clear();
        measuredSpeed.Text = "— RPM";
        measuredState.Text = "Controller disconnected";
        speedHistory.Clear();
        chart.Invalidate();
        SetConnected(false);
        if (previous == null) return;
        try { previous.Dispose(); }
        catch (IOException error) { AppendLog(error.Message + "\n"); }
    }

    private void ReportSerialError(string action, Exception error)
    {
        if (!(error is IOException || error is InvalidOperationException ||
              error is UnauthorizedAccessException || error is ArgumentException || error is TimeoutException))
            throw error;
        ClosePort();
        AppendLog(action + ". " + error.Message + "\n");
    }

    private bool SendCommand(string value, bool echo = true)
    {
        if (serial == null) return false;
        try { serial.WriteLine(value); }
        catch (Exception error)
        {
            ReportSerialError("Could not send command", error);
            return false;
        }
        if (echo) AppendLog("> " + value + "\n");
        return true;
    }

    private void BeginRun()
    {
        if (!run.Enabled) return;
        pendingCommand = SpeedProfile.Command(speed.Value, duration.Value, continuous.Checked);
        current = new PhaseCurrentMonitor(sensorPower.Checked);
        lastTracking = null;
        phase = RunPhase.Arming;
        phaseDeadline = clock.ElapsedMilliseconds + 6000;
        SetCurrentStatus("Checking both current sensors", Muted);
        UpdateControls();
    }

    private void SetCurrentStatus(string value, Color color)
    {
        currentStatus.Text = value;
        currentStatus.ForeColor = color;
    }

    private void StopRun(string reason)
    {
        if (phase == RunPhase.Stopping) return;
        AppendLog(reason + "\n");
        if (phase == RunPhase.Arming && current != null) current.Cancel();
        phase = RunPhase.Stopping;
        phaseDeadline = clock.ElapsedMilliseconds + 1200;
        SetCurrentStatus(reason, Red);
        SendCommand("stop");
        UpdateControls();
    }

    private void FinishRun()
    {
        if (current != null) current.Cancel();
        bool normal = phase == RunPhase.Running;
        phase = RunPhase.Idle;
        if (normal) SetCurrentStatus("Run finished. AD2 released.", Muted);
        SendCommand("status", false);
        UpdateControls();
    }

    private void SendTypedCommand()
    {
        string value = command.Text.Trim();
        if (value == "stop")
        {
            StopRun("Stop requested.");
        }
        else if (value == "status" || value == "encoder" || value == "help" ||
                 value == "selftest" || value == "selftest fixed")
        {
            SendCommand(value);
        }
        else if (value.Length != 0)
        {
            AppendLog("Use Run for motor commands. Diagnostics: status, encoder, help, selftest, selftest fixed, stop.\n");
        }
        command.Clear();
    }

    private void ReadSerial(string incoming, long now)
    {
        foreach (char character in incoming)
        {
            if (character == '\r') continue;
            if (character != '\n')
            {
                if (incomingLine.Length < 1024) incomingLine.Append(character);
                continue;
            }
            string line = incomingLine.ToString();
            incomingLine.Clear();
            Match packet = Telemetry.Match(line);
            if (!packet.Success)
            {
                if (line.Length > 0) AppendLog(line + "\n");
                if (phase == RunPhase.Starting && line.StartsWith("ERR ", StringComparison.Ordinal))
                    StopRun("Controller rejected the run.");
                continue;
            }
            lastTelemetry = now;
            speedValid = packet.Groups[2].Value == "1";
            driveMode = packet.Groups[3].Value;
            controllerReady = packet.Groups[4].Value == "1";
            double rpm = Math.Abs(double.Parse(packet.Groups[1].Value, CultureInfo.InvariantCulture));
            measuredSpeed.Text = speedValid ? rpm.ToString(rpm < 10 ? "F2" : "N1") + " RPM" : "— RPM";
            measuredState.Text = driveMode == "aligning" ? "Aligning rotor" :
                                 driveMode == "closed" ? "Running closed loop" :
                                 driveMode == "idle" ? "Idle" : "Drive active";
            if (!speedValid) measuredState.Text += " · encoder unavailable";
            if (speedValid) speedHistory.Enqueue(new SpeedPoint { Time = now, Rpm = rpm });
            if (driveMode == "closed" && speedValid && packet.Groups[5].Success)
            {
                lastTracking = string.Format(CultureInfo.InvariantCulture,
                    "At last speed sample: {0:F1} RPM measured, {1} RPM reference, {2}% amplitude, {3} µs max encoder interval.",
                    rpm, packet.Groups[5].Value, packet.Groups[6].Value, packet.Groups[7].Value);
            }
            if (phase == RunPhase.Starting && driveMode != "idle") phase = RunPhase.Running;
            else if ((phase == RunPhase.Running || phase == RunPhase.Stopping) && driveMode == "idle") FinishRun();
        }
    }

    private void PollSerial()
    {
        chart.Invalidate();
        if (current != null && phase == RunPhase.Idle && current.Finished)
        {
            if (current.TripCapture != null) AppendLog("Trip waveform: " + current.TripCapture + "\n");
            current = null;
        }
        if (serial == null) return;

        long now = clock.ElapsedMilliseconds;
        string incoming;
        try { incoming = serial.ReadExisting(); }
        catch (Exception error)
        {
            ReportSerialError("Serial connection lost", error);
            return;
        }
        ReadSerial(incoming, now);
        if (now >= nextTelemetry)
        {
            nextTelemetry = now + 250;
            if (!SendCommand("telemetry", false)) return;
        }
        if (!FreshTelemetry(now))
        {
            measuredSpeed.Text = "— RPM";
            measuredState.Text = "Waiting for encoder telemetry";
        }

        if (phase == RunPhase.Arming || phase == RunPhase.Starting || phase == RunPhase.Running)
        {
            PhaseCurrentMonitor.Reading reading = current.Latest;
            if (current.Failure != null)
            {
                if (lastTracking != null) AppendLog(lastTracking + "\n");
                StopRun(current.Failure);
            }
            else if (phase == RunPhase.Arming)
            {
                if (now >= phaseDeadline) StopRun("AD2 did not finish its idle check.");
                else if (reading != null && reading.IsFresh && FreshTelemetry(now) &&
                         controllerReady && speedValid && driveMode == "idle" && SendCommand(pendingCommand))
                {
                    phase = RunPhase.Starting;
                    phaseDeadline = now + 1500;
                    nextHeartbeat = 0;
                }
            }
            else if (reading == null || !reading.IsFresh || !FreshTelemetry(now) || !speedValid)
            {
                StopRun("Current or encoder telemetry was lost.");
            }
            else if (phase == RunPhase.Starting && now >= phaseDeadline)
            {
                StopRun("The controller did not start the run.");
            }
            else
            {
                SetCurrentStatus(string.Format("Phase current  {0:F3} A peak  ·  {1:F3} A RMS",
                    reading.Peak, reading.Rms), Green);
                if (now >= nextHeartbeat)
                {
                    nextHeartbeat = now + 120;
                    SendCommand("alive", false);
                }
            }
        }
        else if (phase == RunPhase.Stopping && now >= phaseDeadline)
        {
            if (current != null) current.Cancel();
            phase = RunPhase.Idle;
            SetCurrentStatus("Stop sent. Waiting for fresh idle status.", Red);
        }
        UpdateControls();
    }
}

using System.Drawing.Drawing2D;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>状態監視センサーの表示(ESC テレメトリ・振動・温度)。振動は ArduPilot の目安線(30 / 60 m/s²)付き。</summary>
public sealed class SensorPanel : Control
{
    public Simulation? Sim { get; set; }
    private static readonly Font F = new("Yu Gothic UI", 8.5f);
    private static readonly Font FB = new("Yu Gothic UI", 9.5f, FontStyle.Bold);
    private static readonly Font FM = new("Consolas", 9f);

    public SensorPanel()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Color.White;
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics; g.Clear(BackColor); g.SmoothingMode = SmoothingMode.AntiAlias;
        var sim = Sim; if (sim is null) return;
        var h = sim.DroneHealth; var d = sim.Drone;
        int y = 6;
        g.DrawString("ドローン: ESC テレメトリ(MAVLink ESC_TELEMETRY_1_TO_4 と同じ項目)", FB, Brushes.Black, 8, y); y += 22;
        string[] hdr = ["", "M1 右前", "M2 左後", "M3 左前", "M4 右後"];
        float cw = Math.Min(110, (Width - 100) / 4f);
        for (int c = 0; c < 5; c++) g.DrawString(hdr[c], F, Brushes.DimGray, 8 + (c == 0 ? 0 : 70 + (c - 1) * cw), y);
        y += 16;
        void Row(string name, Func<int, string> val, Func<int, bool>? warn = null)
        {
            g.DrawString(name, F, Brushes.DimGray, 8, y);
            for (int i = 0; i < 4; i++)
                g.DrawString(val(i), FM, warn?.Invoke(i) == true ? Brushes.OrangeRed : Brushes.Black, 78 + i * cw, y);
            y += 16;
        }
        Row("回転数 rpm", i => $"{h.Rpm[i],6:F0}");
        Row("電流 A", i => $"{h.Current[i],6:F1}");
        Row("温度 ℃", i => $"{h.TempC[i],6:F0}", i => h.TempC[i] > 60);
        Row("電圧 V", i => $"{h.EscVoltage[i],6:F2}");
        Row("推力効率", i => $"{h.ThrustFactor(i),6:P0}", i => h.ThrustFactor(i) < 0.97);
        g.DrawString($"回転数のばらつき {h.RpmSpread:P0}   電池温度 {h.BatteryTempC:F1}℃   内部抵抗 ×{1 + h.BatteryAging:F2}", F, Brushes.Black, 8, y); y += 22;

        g.DrawString("ドローン: 振動(加速度の標準偏差 m/s²・ArduPilot VIBE と同じ定義)", FB, Brushes.Black, 8, y); y += 22;
        y = VibeBars(g, y, [("X", h.Vibe.X), ("Y", h.Vibe.Y), ("Z", h.Vibe.Z)]);
        g.DrawString($"クリッピング(16G 張り付き)回数  X {h.Clip[0]}  Y {h.Clip[1]}  Z {h.Clip[2]}", F, h.Clip.Any(c => c > 100) ? Brushes.OrangeRed : Brushes.Black, 8, y); y += 26;

        var rh = sim.RoverHealth; var r = sim.Rover;
        g.DrawString("ローバー: 駆動系(ESC・車輪エンコーダー)と振動", FB, Brushes.Black, 8, y); y += 22;
        g.DrawString($"車輪回転数 {rh.WheelRpm,6:F0} rpm(タイヤ径 {rh.WheelDiameter * 1000:F0}mm)  速度 {r.Body.Speed:F2} m/s", FM, Brushes.Black, 8, y); y += 17;
        g.DrawString($"モーター温度 {rh.MotorTempC,4:F0} ℃   ESC 電流 {rh.MotorCurrent,5:F1} A", FM, rh.MotorTempC > 70 ? Brushes.OrangeRed : Brushes.Black, 8, y); y += 20;
        y = VibeBars(g, y, [("X", rh.Vibe.X), ("Y", rh.Vibe.Y), ("Z", rh.Vibe.Z)]);
        y += 6;
        g.DrawString("※ 振動の目安線は ArduPilot(マルチコプター)の基準。ローバーには公式の数値基準がないため参考表示。", F, Brushes.Gray, 8, y);
    }

    private int VibeBars(Graphics g, int y, (string axis, double v)[] vals)
    {
        float x0 = 40, w = Math.Max(200, Width - 120);
        double max = 80;
        foreach (var (axis, v) in vals)
        {
            g.DrawString(axis, F, Brushes.Black, 12, y);
            g.FillRectangle(Brushes.Gainsboro, x0, y + 2, w, 13);
            var col = v >= 60 ? Color.Red : v >= 30 ? Color.Orange : Color.SeaGreen;
            using (var b = new SolidBrush(col)) g.FillRectangle(b, x0, y + 2, (float)(Math.Min(v, max) / max * w), 13);
            g.DrawString($"{v:F1}", F, Brushes.Black, x0 + w + 4, y);
            y += 18;
        }
        foreach (var (lim, label) in new[] { (30.0, "30"), (60.0, "60") })
        {
            float lx = x0 + (float)(lim / max * w);
            using var p = new Pen(lim == 30 ? Color.Orange : Color.Red, 1.5f) { DashStyle = DashStyle.Dash };
            g.DrawLine(p, lx, y - 18 * vals.Length, lx, y);
            g.DrawString(label, F, Brushes.Gray, lx - 6, y);
        }
        return y + 18;
    }
}

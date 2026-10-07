using System.Drawing.Drawing2D;
using AutoSim.Core;

namespace AutoSim.App;

public sealed record PlotLine(string Key, string Label, Color Color, bool Dashed = false);
public sealed record PlotDef(string Title, string Unit, PlotLine[] Lines);

/// <summary>直近 WindowS 秒の時系列を縦に並べて描く軽量グラフ(外部ライブラリ不使用)。</summary>
public sealed class PlotView : Control
{
    public Simulation? Sim { get; set; }
    public PlotDef[] Plots { get; set; } = [];
    public double WindowS { get; set; } = 60;
    private static readonly Font F = new("Yu Gothic UI", 8.5f);
    private static readonly Font FB = new("Yu Gothic UI", 9f, FontStyle.Bold);

    public static readonly Dictionary<string, PlotDef[]> Groups = new()
    {
        ["ドローン: カスケード制御の追従"] =
        [
            new("高度(位置ループ Z)", "m", [new("drone.alt_sp", "目標", Color.Orange, true), new("drone.alt", "実際", Color.DodgerBlue), new("drone.alt_est", "推定", Color.MediumPurple)]),
            new("水平速度(速度ループ)", "m/s", [new("drone.vel_sp", "目標", Color.Orange, true), new("drone.speed", "実際", Color.DodgerBlue)]),
            new("ロール角(姿勢ループ)", "°", [new("drone.roll_sp", "目標", Color.Orange, true), new("drone.roll", "実際", Color.DodgerBlue)]),
            new("ピッチ角(姿勢ループ)", "°", [new("drone.pitch_sp", "目標", Color.Orange, true), new("drone.pitch", "実際", Color.DodgerBlue)]),
        ],
        ["ローバー: Pure Pursuit と速度制御"] =
        [
            new("速度", "m/s", [new("rover.speed_sp", "目標", Color.Orange, true), new("rover.speed", "実際", Color.SeaGreen)]),
            new("横方向誤差 XTE(経路からのずれ)", "m", [new("rover.xte", "XTE", Color.Crimson)]),
            new("舵角 δ", "°", [new("rover.steer", "舵角", Color.SeaGreen)]),
            new("曲率 κ = 2x/l²", "1/m", [new("rover.curv", "κ", Color.Teal)]),
        ],
        ["推定精度・電池・推力"] =
        [
            new("ドローン 水平位置: 推定誤差(真値との差)と推定σ", "m", [new("drone.est_std", "推定σ", Color.Orange, true), new("drone.est_err", "誤差", Color.Crimson)]),
            new("ドローン 合計推力(ホバー ≒ 43%)", "%", [new("drone.thr", "推力", Color.DodgerBlue)]),
            new("電池残量", "%", [new("drone.batt", "ドローン", Color.DodgerBlue), new("rover.batt", "ローバー", Color.SeaGreen)]),
        ],
    };

    public PlotView()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Color.White;
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics; g.Clear(BackColor); g.SmoothingMode = SmoothingMode.AntiAlias;
        if (Sim is null || Plots.Length == 0) return;
        int n = Plots.Length, gap = 8;
        float h = (Height - gap * (n + 1)) / (float)n;
        double t1 = Math.Max(WindowS, Sim.Time), t0 = t1 - WindowS;
        for (int i = 0; i < n; i++)
            DrawPlot(g, Plots[i], new RectangleF(52, gap + i * (h + gap), Width - 62, h), t0, t1);
    }

    private void DrawPlot(Graphics g, PlotDef p, RectangleF r, double t0, double t1)
    {
        double lo = double.MaxValue, hi = double.MinValue;
        foreach (var l in p.Lines)
        {
            var s = Sim!.Hist[l.Key];
            for (int i = 0; i < s.Count; i++) { var (t, v) = s[i]; if (t < t0) continue; lo = Math.Min(lo, v); hi = Math.Max(hi, v); }
        }
        if (lo > hi) { lo = 0; hi = 1; }
        var pad = Math.Max(0.1, (hi - lo) * 0.12); lo -= pad; hi += pad;
        using (var bg = new SolidBrush(Color.FromArgb(248, 250, 252))) g.FillRectangle(bg, r);
        g.DrawRectangle(Pens.Silver, r.X, r.Y, r.Width, r.Height);
        // 目盛り
        using var gp = new Pen(Color.FromArgb(225, 228, 232));
        for (int k = 0; k <= 4; k++)
        {
            var v = lo + (hi - lo) * k / 4; var y = (float)(r.Bottom - (v - lo) / (hi - lo) * r.Height);
            g.DrawLine(gp, r.Left, y, r.Right, y);
            g.DrawString(v.ToString(Math.Abs(hi - lo) < 2 ? "F2" : "F1"), F, Brushes.Gray, 2, Math.Clamp(y - 7, r.Top, r.Bottom - 15));
        }
        for (double t = Math.Ceiling(t0 / 10) * 10; t <= t1; t += 10)
        {
            var x = (float)(r.Left + (t - t0) / (t1 - t0) * r.Width);
            g.DrawLine(gp, x, r.Top, x, r.Bottom);
            g.DrawString($"{t:F0}s", F, Brushes.Gray, x - 10, r.Bottom - 15);
        }
        g.DrawString(p.Unit == "" ? p.Title : $"{p.Title} [{p.Unit}]", FB, Brushes.Black, r.Left + 4, r.Top + 2);
        float lx = r.Right - 6;
        foreach (var l in p.Lines.Reverse())
        {
            var s = Sim!.Hist[l.Key];
            var last = s.Count > 0 ? s[s.Count - 1].v : 0;
            var label = $"{l.Label} {last:F2}";
            var w = g.MeasureString(label, F).Width;
            lx -= w + 22;
            using var lp = new Pen(l.Color, 2) { DashStyle = l.Dashed ? DashStyle.Dash : DashStyle.Solid };
            g.DrawLine(lp, lx, r.Top + 10, lx + 16, r.Top + 10);
            g.DrawString(label, F, Brushes.Black, lx + 18, r.Top + 3);
        }
        var clip = g.Clip; g.SetClip(r);
        foreach (var l in p.Lines)
        {
            var s = Sim!.Hist[l.Key];
            var pts = new List<PointF>(s.Count);
            for (int i = 0; i < s.Count; i++)
            {
                var (t, v) = s[i]; if (t < t0) continue;
                pts.Add(new PointF((float)(r.Left + (t - t0) / (t1 - t0) * r.Width), (float)(r.Bottom - (v - lo) / (hi - lo) * r.Height)));
            }
            if (pts.Count < 2) continue;
            using var pen = new Pen(l.Color, l.Dashed ? 1.6f : 1.4f) { DashStyle = l.Dashed ? DashStyle.Dash : DashStyle.Solid };
            g.DrawLines(pen, pts.ToArray());
        }
        g.Clip = clip;
    }
}

using System.Drawing.Drawing2D;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>
/// 計器盤: ドローンの姿勢指示器(人工水平儀)・モーター出力・ESC PWM、ローバーの舵角・スロットル PWM・LiDAR 極座標図、
/// 両機の電池・GPS・推定精度。地上局ソフト(QGroundControl / Mission Planner)の HUD を簡略化したもの。
/// </summary>
public sealed class InstrumentPanel : Control
{
    public Simulation? Sim { get; set; }
    private static readonly Font F = new("Yu Gothic UI", 8.5f);
    private static readonly Font FB = new("Yu Gothic UI", 9f, FontStyle.Bold);
    private static readonly Font FS = new("Consolas", 8.5f);

    public InstrumentPanel()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Color.FromArgb(28, 32, 40);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics; g.SmoothingMode = SmoothingMode.AntiAlias;
        g.Clear(BackColor);
        if (Sim is null) return;
        var d = Sim.Drone; var r = Sim.Rover;
        int y = 8;
        Title(g, "ドローン(PX4 流儀)", 10, y, Color.FromArgb(120, 180, 255));
        DrawHorizon(g, new Rectangle(12, y + 22, 170, 170), d.Body.Roll, d.Body.Pitch, d.Ctrl.RollSp, d.Ctrl.PitchSp, d.Armed);
        DrawCompass(g, new Rectangle(192, y + 22, 110, 110), d.Body.Yaw, "機首");
        var b = d.Body;
        Txt(g, $"モード  {d.Mode.ToString().ToUpperInvariant()}", 312, y + 22, ModeColor(d.Armed, d.FailsafeReason));
        Txt(g, $"段階    {d.Phase}", 312, y + 38);
        Txt(g, $"高度    {b.AltitudeUp,6:F1} m  (推定 {-d.Est.Pos.Z:F1})", 312, y + 54);
        Txt(g, $"対地速度 {b.Vel.LengthXY,5:F1} m/s  上昇 {-b.Vel.Z:+0.0;-0.0} m/s", 312, y + 70);
        Txt(g, $"対気速度 {(b.Vel - Sim.World.Wind.Current).Length,5:F1} m/s", 312, y + 86);
        Txt(g, $"ロール  {MathUtil.Deg(b.Roll),6:F1}°  ピッチ {MathUtil.Deg(b.Pitch),6:F1}°", 312, y + 102);
        Txt(g, $"推力    {d.Ctrl.Collective,6:P0}  ホバー {b.P.HoverThrottle:P0}", 312, y + 118);
        if (d.FailsafeReason != "") Txt(g, $"フェイルセーフ: {d.FailsafeReason}", 312, y + 134, Color.OrangeRed);
        // モーター
        int mx = 192, my = y + 152;
        for (int i = 0; i < 4; i++)
        {
            var u = b.MotorOut[i];
            var x = mx + i * 28;
            g.FillRectangle(Brushes.DimGray, x, my, 18, 52);
            var h = (int)(52 * Math.Clamp(u, 0, 1));
            using var mb = new SolidBrush(b.MotorFailed[i] ? Color.Red : u > 0.95 ? Color.OrangeRed : Color.LimeGreen);
            g.FillRectangle(mb, x, my + 52 - h, 18, h);
            Txt(g, $"M{i + 1}", x, my + 54, Color.Silver);
            Txt(g, QuadXLayout.Spin[i] > 0 ? "CCW" : "CW", x - 2, my + 68, Color.Gray);
        }
        Txt(g, "ESC PWM(µs)", 312, y + 156, Color.Silver);
        Txt(g, string.Join("  ", Enumerable.Range(0, 4).Select(i => $"{(d.Armed ? 1000 + (int)Math.Round(1000 * b.MotorOut[i]) : 900)}")), 312, y + 172);

        y += 222;
        Batt(g, d.Battery, 12, y, "4S 5000mAh");
        Gps(g, d.Gps, d.Est, 260, y);

        y += 70;
        g.DrawLine(Pens.DimGray, 8, y, Width - 8, y);
        y += 8;
        Title(g, "ローバー(ArduPilot Rover 流儀)", 10, y, Color.FromArgb(120, 230, 150));
        DrawLidarPolar(g, new Rectangle(12, y + 22, 170, 170), r);
        var rb = r.Body;
        DrawSteer(g, new Rectangle(192, y + 22, 110, 110), rb.Steer, rb.P.MaxSteerDeg);
        Txt(g, $"モード  {r.Mode.ToString().ToUpperInvariant()}", 312, y + 22, ModeColor(r.Armed, r.FailsafeReason));
        Txt(g, $"段階    {r.Phase}", 312, y + 38);
        Txt(g, $"速度    {rb.Speed,5:F2} m/s  目標 {r.SpeedSp:F2}", 312, y + 54);
        Txt(g, $"舵角    {MathUtil.Deg(rb.Steer),5:F1}°  曲率 κ {r.Curvature:+0.000;-0.000} 1/m", 312, y + 70);
        Txt(g, $"注視距離 Ld {r.Ld:F1} m  横ずれ x {r.LateralOffset:+0.00;-0.00} m", 312, y + 86);
        Txt(g, $"横加速度 {rb.LatAccel,5:F2} m/s²{(rb.Sliding ? "  ※横滑り" : "")}", 312, y + 102, rb.Sliding ? Color.Orange : (Color?)null);
        Txt(g, $"前方の空き {(double.IsInfinity(r.FrontClearance) ? "―" : r.FrontClearance.ToString("F1") + " m")}  再計画 {r.Replans} 回", 312, y + 118);
        if (r.FailsafeReason != "") Txt(g, $"フェイルセーフ: {r.FailsafeReason}", 312, y + 134, Color.OrangeRed);
        Txt(g, "サーボ/ESC PWM(µs)", 312, y + 156, Color.Silver);
        Txt(g, $"操舵 CH1 {rb.SteerPwm}   スロットル CH3 {rb.ThrottlePwm}", 312, y + 172);
        // スロットルバー
        int tx = 192, ty = y + 146;
        g.FillRectangle(Brushes.DimGray, tx, ty + 20, 100, 14);
        var th = Math.Clamp(rb.ThrottleCmd, -1, 1);
        using (var tb = new SolidBrush(th >= 0 ? Color.LimeGreen : Color.OrangeRed))
            g.FillRectangle(tb, (float)(tx + 50 + Math.Min(0, th) * 50), ty + 20, (float)Math.Abs(th) * 50, 14);
        g.DrawLine(Pens.White, tx + 50, ty + 18, tx + 50, ty + 36);
        Txt(g, "ブレーキ ← → 前進", tx + 4, ty + 38, Color.Gray);

        y += 222;
        Batt(g, r.Battery, 12, y, "2S 3000mAh");
        Gps(g, r.Gps, r.Est, 260, y);
    }

    private static Color ModeColor(bool armed, string fs) => fs != "" ? Color.OrangeRed : armed ? Color.LimeGreen : Color.Silver;

    private static void Title(Graphics g, string s, int x, int y, Color c) { using var b = new SolidBrush(c); g.DrawString(s, FB, b, x, y); }
    private static void Txt(Graphics g, string s, int x, int y, Color? c = null) { using var b = new SolidBrush(c ?? Color.Gainsboro); g.DrawString(s, F, b, x, y); }

    private static void Batt(Graphics g, Battery bat, int x, int y, string spec)
    {
        Txt(g, $"バッテリー {spec}", x, y, Color.Silver);
        g.DrawRectangle(Pens.Gray, x, y + 18, 200, 16);
        var rem = bat.Remaining;
        using var b = new SolidBrush(rem < 0.1 ? Color.Red : rem < 0.2 ? Color.Orange : Color.LimeGreen);
        g.FillRectangle(b, x + 1, y + 19, (float)(198 * rem), 14);
        Txt(g, $"{rem:P0}  {bat.Voltage:F2}V ({bat.CellVoltage:F2}V/セル)  {bat.Current:F1}A  消費 {bat.ConsumedMah:F0}mAh", x, y + 38);
    }

    private static void Gps(Graphics g, GpsSensor gps, NavEstimator est, int x, int y)
    {
        var f = gps.Latest;
        var fix = f is null ? "―" : f.Value.FixType switch { 0 => "No Fix", 3 => "3D Fix", 6 => "RTK Fixed", _ => f.Value.FixType.ToString() };
        var col = gps.Condition switch { GpsCondition.Lost => Color.Red, GpsCondition.Degraded => Color.Orange, _ => Color.LimeGreen };
        Txt(g, $"GPS {fix}  衛星 {f?.Satellites ?? 0}  EPH {f?.Eph ?? 0:F2}m", x, y, col);
        var hc = est.Health switch { EstimatorHealth.Failed => Color.Red, EstimatorHealth.Degraded => Color.Orange, _ => Color.LimeGreen };
        Txt(g, $"推定器 {est.Health}  水平σ {est.HorizPosStd:F2}m", x, y + 18, hc);
        Txt(g, $"GPS 検定比 {est.LastGpsRatio:F2}  棄却 {est.GpsRejected} 回", x, y + 36, est.LastGpsRatio > 1 ? Color.Orange : Color.Silver);
    }

    /// <summary>人工水平儀。黄色の線 = 姿勢目標(制御器が狙っている傾き)。</summary>
    private static void DrawHorizon(Graphics g, Rectangle r, double roll, double pitch, double rollSp, double pitchSp, bool armed)
    {
        var st = g.Save();
        using var clip = new GraphicsPath(); clip.AddEllipse(r);
        g.SetClip(clip);
        float cx = r.X + r.Width / 2f, cy = r.Y + r.Height / 2f;
        float pxPerDeg = r.Height / 60f;
        g.TranslateTransform(cx, cy);
        g.RotateTransform((float)-MathUtil.Deg(roll));
        float off = (float)(MathUtil.Deg(pitch) * pxPerDeg);
        using (var sky = new SolidBrush(Color.FromArgb(60, 130, 210))) g.FillRectangle(sky, -r.Width, -r.Height * 2 + off, r.Width * 2, r.Height * 2);
        using (var gnd = new SolidBrush(Color.FromArgb(140, 95, 50))) g.FillRectangle(gnd, -r.Width, off, r.Width * 2, r.Height * 2);
        g.DrawLine(Pens.White, -r.Width, off, r.Width, off);
        for (int k = -30; k <= 30; k += 10)
        {
            if (k == 0) continue;
            float yy = off - k * pxPerDeg;
            g.DrawLine(Pens.White, -18, yy, 18, yy);
            g.DrawString(k.ToString(), F, Brushes.White, 20, yy - 7);
        }
        g.Restore(st);
        st = g.Save();
        g.SetClip(clip);
        if (armed)
        {
            // 目標姿勢(黄)
            g.TranslateTransform(cx, cy);
            g.RotateTransform((float)-MathUtil.Deg(rollSp));
            float o2 = (float)((MathUtil.Deg(pitch) - MathUtil.Deg(pitchSp)) * pxPerDeg);
            using var yp = new Pen(Color.Yellow, 2) { DashStyle = DashStyle.Dash };
            g.DrawLine(yp, -50, o2, 50, o2);
        }
        g.Restore(st);
        // 機体シンボル
        using var ap = new Pen(Color.Orange, 3);
        g.DrawLine(ap, cx - 40, cy, cx - 12, cy); g.DrawLine(ap, cx + 12, cy, cx + 40, cy);
        g.DrawLine(ap, cx - 12, cy, cx, cy + 8); g.DrawLine(ap, cx, cy + 8, cx + 12, cy);
        g.DrawEllipse(Pens.Gray, r);
        g.DrawString("姿勢(黄=目標)", F, Brushes.Silver, r.X, r.Bottom - 2);
    }

    private static void DrawCompass(Graphics g, Rectangle r, double yaw, string label)
    {
        float cx = r.X + r.Width / 2f, cy = r.Y + r.Height / 2f, rad = r.Width / 2f;
        using (var bg = new SolidBrush(Color.FromArgb(45, 50, 60))) g.FillEllipse(bg, r);
        g.DrawEllipse(Pens.Gray, r);
        string[] lb = ["N", "E", "S", "W"];
        for (int i = 0; i < 4; i++)
        {
            var a = i * Math.PI / 2;
            g.DrawString(lb[i], F, Brushes.Silver, (float)(cx + Math.Sin(a) * (rad - 10)) - 5, (float)(cy - Math.Cos(a) * (rad - 10)) - 8);
        }
        var hx = (float)(cx + Math.Sin(yaw) * (rad - 18)); var hy = (float)(cy - Math.Cos(yaw) * (rad - 18));
        using var p = new Pen(Color.Orange, 3) { CustomEndCap = new AdjustableArrowCap(4, 4) };
        g.DrawLine(p, cx, cy, hx, hy);
        g.DrawString($"{label} {MathUtil.Deg(MathUtil.Wrap2Pi(yaw)):000}°", F, Brushes.Silver, r.X, r.Bottom + 2);
    }

    private static void DrawSteer(Graphics g, Rectangle r, double steer, double maxDeg)
    {
        float cx = r.X + r.Width / 2f, cy = r.Y + r.Height / 2f, rad = r.Width / 2f;
        using (var bg = new SolidBrush(Color.FromArgb(45, 50, 60))) g.FillEllipse(bg, r);
        using (var lim = new Pen(Color.FromArgb(120, 255, 140, 0), 4))
            g.DrawArc(lim, r.X + 6, r.Y + 6, r.Width - 12, r.Height - 12, (float)(-90 - maxDeg), (float)(2 * maxDeg));
        var a = steer;
        using var p = new Pen(Color.LimeGreen, 4);
        g.DrawLine(p, cx, cy, (float)(cx + Math.Sin(a) * (rad - 10)), (float)(cy - Math.Cos(a) * (rad - 10)));
        g.DrawString($"舵角 {MathUtil.Deg(steer):+0.0;-0.0}°(最大±{maxDeg:F0}°)", F, Brushes.Silver, r.X - 4, r.Bottom + 2);
    }

    /// <summary>LiDAR の極座標表示(機首が上)。</summary>
    private static void DrawLidarPolar(Graphics g, Rectangle r, RoverAutopilot rv)
    {
        float cx = r.X + r.Width / 2f, cy = r.Y + r.Height / 2f, rad = r.Width / 2f;
        using (var bg = new SolidBrush(Color.FromArgb(20, 30, 25))) g.FillEllipse(bg, r);
        using (var rp = new Pen(Color.FromArgb(60, 120, 255, 120)))
            for (int k = 1; k <= 3; k++) { var rr = rad * k / 3; g.DrawEllipse(rp, cx - rr, cy - rr, 2 * rr, 2 * rr); }
        var scan = rv.Lidar.Scan;
        if (rv.Lidar.Failed) g.DrawString("LiDAR 異常", FB, Brushes.Red, cx - 34, cy - 8);
        var max = rv.Lidar.MaxRange;
        var pts = new List<PointF>();
        foreach (var h in scan)
        {
            var rr = (float)(h.Range / max * rad);
            pts.Add(new PointF((float)(cx + Math.Sin(h.Bearing) * rr), (float)(cy - Math.Cos(h.Bearing) * rr)));
        }
        if (pts.Count > 2)
        {
            using var fb = new SolidBrush(Color.FromArgb(50, 80, 255, 120));
            g.FillPolygon(fb, pts.ToArray());
            for (int i = 0; i < scan.Length; i++)
                if (scan[i].Hit) g.FillEllipse(Brushes.Orange, pts[i].X - 2, pts[i].Y - 2, 4, 4);
        }
        g.FillPolygon(Brushes.LimeGreen, [new PointF(cx, cy - 7), new PointF(cx - 5, cy + 5), new PointF(cx + 5, cy + 5)]);
        g.DrawString($"LiDAR 360°/72本 {max:F0}m", F, Brushes.Silver, r.X, r.Bottom - 2);
    }
}

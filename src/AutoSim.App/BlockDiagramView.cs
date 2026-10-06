using System.Drawing.Drawing2D;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>制御ブロック図。各ブロックに「いま流れている値」を表示して、信号の流れを目で追えるようにする。</summary>
public sealed class BlockDiagramView : Control
{
    public Simulation? Sim { get; set; }
    private static readonly Font F = new("Yu Gothic UI", 8.5f);
    private static readonly Font FB = new("Yu Gothic UI", 9f, FontStyle.Bold);
    private static readonly Font FT = new("Yu Gothic UI", 10f, FontStyle.Bold);
    private static readonly Font FM = new("Consolas", 8.5f);

    public BlockDiagramView()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Color.White;
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics; g.Clear(BackColor); g.SmoothingMode = SmoothingMode.AntiAlias;
        if (Sim is null) return;
        var d = Sim.Drone; var c = d.Ctrl; var b = d.Body;
        float W = Width - 20;
        g.DrawString("ドローン: カスケード制御(外側ほど遅く・内側ほど速く回す)", FT, Brushes.Black, 10, 6);
        float bw = Math.Min(150, (W - 56) / 4f), bh = 92, y = 32;
        float x0 = 24;
        var cols = new[] { x0, x0 + (bw + 14), x0 + 2 * (bw + 14), x0 + 3 * (bw + 14) };
        Color outer = Color.FromArgb(230, 240, 255), inner = Color.FromArgb(255, 240, 225);
        var ep = d.Armed && c.PositionMode ? c.PosSp - d.Est.Pos : Vec3.Zero;
        Box(g, cols[0], y, bw, bh, "① 位置 P  50Hz", outer,
            $"目標 N{c.PosSp.X:F1} E{c.PosSp.Y:F1}", $"高 {-c.PosSp.Z:F1}m", $"誤差 {ep.LengthXY:F2}m / Z {ep.Z:+0.00;-0.00}", $"Kp={c.PosP:F2} → 速度目標");
        Box(g, cols[1], y, bw, bh, "② 速度 PID  50Hz", outer,
            $"目標 {c.VelSp.LengthXY:F2} m/s", $"実 {d.Est.Vel.LengthXY:F2} m/s", $"上昇目標 {-c.VelSp.Z:+0.00;-0.00}", $"P={c.VelN.Kp:F1} I={c.VelN.Ki:F1} D={c.VelN.Kd:F1}");
        Box(g, cols[2], y, bw, bh, "③ 加速度→傾き・推力", outer,
            $"加速度 N{c.AccSp.X:+0.0;-0.0} E{c.AccSp.Y:+0.0;-0.0}", $"ロール目標 {MathUtil.Deg(c.RollSp):+0.0;-0.0}°", $"ピッチ目標 {MathUtil.Deg(c.PitchSp):+0.0;-0.0}°", $"推力 {c.ThrustSp:F1}N (最大傾斜{c.MaxTiltDeg:F0}°)");
        Box(g, cols[3], y, bw, bh, "④ 姿勢 P  400Hz", inner,
            $"誤差 R{MathUtil.Deg(c.RollSp - b.Roll):+0.0;-0.0}° P{MathUtil.Deg(c.PitchSp - b.Pitch):+0.0;-0.0}°", $"→角速度目標", $"p {MathUtil.Deg(c.RateSp.X):+0;-0} q {MathUtil.Deg(c.RateSp.Y):+0;-0} r {MathUtil.Deg(c.RateSp.Z):+0;-0} °/s", $"Kp={c.AttP:F1}");
        for (int i = 0; i < 3; i++) Arrow(g, cols[i] + bw, y + bh / 2, cols[i + 1], y + bh / 2);

        float y2 = y + bh + 26;
        Box(g, cols[3], y2, bw, bh, "⑤ 角速度 PID  400Hz", inner,
            $"実 p {MathUtil.Deg(b.RollRate):+0;-0} q {MathUtil.Deg(b.PitchRate):+0;-0}", $"トルク x {c.TorqueCmd.X:+0.000;-0.000}", $"     y {c.TorqueCmd.Y:+0.000;-0.000} z {c.TorqueCmd.Z:+0.000;-0.000}", $"P={c.RateRoll.Kp:F0} I={c.RateRoll.Ki:F0} D={c.RateRoll.Kd:F2}");
        Arrow(g, cols[3] + bw / 2, y + bh, cols[3] + bw / 2, y2);
        Box(g, cols[2], y2, bw, bh, "⑥ ミキサー(制御割当)", inner,
            $"M1 {b.MotorCmd[0]:P0}  M2 {b.MotorCmd[1]:P0}", $"M3 {b.MotorCmd[2]:P0}  M4 {b.MotorCmd[3]:P0}", c.Saturated ? "飽和: ヨーを削減" : "飽和なし", "Quad X");
        Arrow(g, cols[3], y2 + bh / 2, cols[2] + bw, y2 + bh / 2);
        Box(g, cols[1], y2, bw, bh, "⑦ ESC・モーター", Color.FromArgb(235, 250, 235),
            $"PWM {Pwm(b, d.Armed, 0)} / {Pwm(b, d.Armed, 1)}", $"    {Pwm(b, d.Armed, 2)} / {Pwm(b, d.Armed, 3)} µs", $"推力 {b.MotorOut.Sum() * b.P.MaxThrust:F1}N 電流 {b.TotalCurrent:F1}A", $"応答 τ={b.P.MotorTau * 1000:F0}ms");
        Arrow(g, cols[2], y2 + bh / 2, cols[1] + bw, y2 + bh / 2);
        Box(g, cols[0], y2, bw, bh, "⑧ 機体と風(物理)", Color.FromArgb(245, 245, 245),
            $"姿勢 R{MathUtil.Deg(b.Roll):+0.0;-0.0}° P{MathUtil.Deg(b.Pitch):+0.0;-0.0}°", $"速度 {b.Vel.LengthXY:F2} m/s", $"風 {Sim.World.Wind.Current.LengthXY:F1} m/s", $"質量 {b.P.Mass}kg");
        Arrow(g, cols[1], y2 + bh / 2, cols[0] + bw, y2 + bh / 2);
        // 推定器(フィードバック)
        float y3 = y2 + bh + 22;
        Box(g, cols[0], y3, bw * 2 + 14, 62, "⑨ センサー → 推定器(カルマンフィルタ)", Color.FromArgb(250, 245, 255),
            $"IMU 400Hz で予測 / GPS 10Hz・気圧 20Hz で補正", $"水平σ {d.Est.HorizPosStd:F2}m  GPS 検定比 {d.Est.LastGpsRatio:F2}(>1 で棄却)", "", "");
        Arrow(g, cols[0] + bw / 2, y2 + bh, cols[0] + bw / 2, y3);
        using (var fp = new Pen(Color.MediumPurple, 1.5f) { DashStyle = DashStyle.Dash, CustomEndCap = new AdjustableArrowCap(4, 5) })
        {
            // 推定器の左端 → 左の余白を上へ → ① の左端(フィードバック)
            g.DrawLines(fp, [new PointF(cols[0], y3 + 40), new PointF(8, y3 + 40), new PointF(8, y + bh / 2), new PointF(cols[0], y + bh / 2)]);
        }
        g.DrawString("推定した位置・速度を ①② へフィードバック(紫の破線)", F, Brushes.MediumPurple, cols[2] + 6, y3 + 22);

        // ---------------- ローバー ----------------
        var r = Sim.Rover; var rb = r.Body;
        float yr = y3 + 90;
        g.DrawLine(Pens.Silver, 10, yr - 12, Width - 10, yr - 12);
        g.DrawString("ローバー: 計画 → 追従 → 操舵/駆動", FT, Brushes.Black, 10, yr - 6);
        yr += 20;
        Color rc = Color.FromArgb(232, 248, 236);
        Box(g, cols[0], yr, bw, bh, "① A* 経路計画", rc,
            $"経路 {r.Path.Count} 点", $"展開 {r.LastExpanded} セル", $"再計画 {r.Replans} 回", $"膨張 {r.Inflate:F1}m(車体+余裕)");
        Box(g, cols[1], yr, bw, bh, "② Pure Pursuit", rc,
            $"注視距離 Ld {r.Ld:F2}m", $"横ずれ x {r.LateralOffset:+0.00;-0.00}m", $"κ=2x/Ld² {r.Curvature:+0.000;-0.000}", $"δ=atan(L·κ) {MathUtil.Deg(Math.Atan(rb.P.Wheelbase * r.Curvature)):+0.0;-0.0}°");
        Box(g, cols[2], yr, bw, bh, "③ 速度計画+PID", rc,
            $"目標 {r.SpeedSp:F2} m/s", $"実 {rb.Speed:F2} m/s", $"横G制限 √(a/κ)  a={r.MaxLatAccel:F0}", $"前方空き {(double.IsInfinity(r.FrontClearance) ? "―" : r.FrontClearance.ToString("F1") + "m")}");
        Box(g, cols[3], yr, bw, bh, "④ サーボ・ESC(PWM)", Color.FromArgb(235, 250, 235),
            $"操舵 {rb.SteerPwm}µs", $"スロットル {rb.ThrottlePwm}µs", "1100〜1500〜1900µs", "50Hz 更新");
        for (int i = 0; i < 3; i++) Arrow(g, cols[i] + bw, yr + bh / 2, cols[i + 1], yr + bh / 2);
        float yr2 = yr + bh + 22;
        Box(g, cols[0], yr2, bw * 2 + 14, 62, "⑤ LiDAR 10Hz → 占有格子地図", Color.FromArgb(255, 244, 230),
            $"検出点を {r.Inflate:F1}m 膨張して登録 → 経路が塞がれたら①へ", r.EmergencyStop ? "緊急停止中" : "前方の空きに応じて減速", "", "");
        Arrow(g, cols[0] + bw / 2, yr2, cols[0] + bw / 2, yr + bh);
        if (Sim.CoopEnabled)
        {
            Box(g, cols[2], yr2, bw * 2 + 14, 62, "⑥ 協調: ドローン空撮 → 共有地図", Color.FromArgb(245, 235, 255),
                $"共有済み障害物 {Sim.Shared.Count(s => s.Delivered)} 件 / 遅延 {Sim.CoopLatency:F1}s", $"撮影半径 = 高度 × tan({Sim.CameraFovDeg / 2:F0}°) = {Math.Max(0, d.Body.AltitudeUp) * Math.Tan(MathUtil.Rad(Sim.CameraFovDeg / 2)):F1}m", "", "");
        }
    }

    private static string Pwm(Quadcopter b, bool armed, int i) => (armed ? 1000 + (int)(b.MotorOut[i] * 1000) : 900).ToString();

    private static void Box(Graphics g, float x, float y, float w, float h, string title, Color bg, params string[] lines)
    {
        using var b = new SolidBrush(bg);
        using var path = Round(new RectangleF(x, y, w, h), 6);
        g.FillPath(b, path); g.DrawPath(Pens.SlateGray, path);
        g.DrawString(title, FB, Brushes.Black, x + 5, y + 3);
        float yy = y + 22;
        foreach (var l in lines) { if (l != "") g.DrawString(l, F, Brushes.DimGray, new RectangleF(x + 5, yy, w - 8, 16)); yy += 16; }
    }

    private static GraphicsPath Round(RectangleF r, float rad)
    {
        var p = new GraphicsPath();
        p.AddArc(r.X, r.Y, rad * 2, rad * 2, 180, 90); p.AddArc(r.Right - rad * 2, r.Y, rad * 2, rad * 2, 270, 90);
        p.AddArc(r.Right - rad * 2, r.Bottom - rad * 2, rad * 2, rad * 2, 0, 90); p.AddArc(r.X, r.Bottom - rad * 2, rad * 2, rad * 2, 90, 90);
        p.CloseFigure(); return p;
    }

    private static void Arrow(Graphics g, float x0, float y0, float x1, float y1)
    {
        using var p = new Pen(Color.SlateGray, 2) { CustomEndCap = new AdjustableArrowCap(4, 5) };
        g.DrawLine(p, x0, y0, x1, y1);
    }
}

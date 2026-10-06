using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>
/// 演習場の俯瞰図(北が上・東が右)。GDI+ の単純な図形だけで描くので PC への負荷は小さい。
/// ホイール = 拡大縮小、右ドラッグ/中ドラッグ = 移動、左クリック = ウェイポイント追加。
/// </summary>
public sealed class MapView : Control
{
    public Simulation? Sim { get; set; }
    public bool ShowTrails { get; set; } = true;
    public bool ShowLidar { get; set; } = true;
    public bool ShowGrid { get; set; } = true;
    public bool ShowEstimate { get; set; } = true;
    public bool ShowCamera { get; set; } = true;
    public bool ShowUnknown { get; set; } = true;
    public string Follow { get; set; } = "";
    public event Action<double, double, MouseButtons>? MapClicked;

    private double _cn, _ce, _scale = 3.5; // 画面中心の N/E と px/m
    private Point _dragStart; private bool _dragging; private double _dragN, _dragE; private bool _moved;
    private Bitmap? _gridBmp; private int _gridVer = -1; private OccupancyGrid? _gridRef;

    private static readonly Color Ground = Color.FromArgb(222, 230, 210);
    private static readonly Color DroneColor = Color.FromArgb(25, 110, 210);
    private static readonly Color RoverColor = Color.FromArgb(20, 140, 70);

    public MapView()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Ground;
    }

    public void FitAll()
    {
        if (Sim is null) return;
        _cn = 0; _ce = 0;
        _scale = Math.Max(0.5, Math.Min(Width, Height) / (2 * Sim.World.HalfSize + 10));
        Invalidate();
    }

    private PointF S(double n, double e) => new((float)(Width / 2 + (e - _ce) * _scale), (float)(Height / 2 - (n - _cn) * _scale));
    private (double n, double e) W(Point p) => (_cn - (p.Y - Height / 2.0) / _scale, _ce + (p.X - Width / 2.0) / _scale);

    protected override void OnMouseWheel(MouseEventArgs e)
    {
        var (n, ee) = W(e.Location);
        var f = e.Delta > 0 ? 1.25 : 0.8;
        _scale = Math.Clamp(_scale * f, 0.5, 60);
        // マウス位置を固定して拡大
        _cn = n + (e.Y - Height / 2.0) / _scale; _ce = ee - (e.X - Width / 2.0) / _scale;
        Invalidate();
    }
    protected override void OnMouseDown(MouseEventArgs e)
    {
        Focus();
        _dragStart = e.Location; _dragging = true; _dragN = _cn; _dragE = _ce; _moved = false;
    }
    protected override void OnMouseMove(MouseEventArgs e)
    {
        if (!_dragging || e.Button == MouseButtons.None) return;
        if (Math.Abs(e.X - _dragStart.X) + Math.Abs(e.Y - _dragStart.Y) > 4) _moved = true;
        if (!_moved || e.Button == MouseButtons.Left) return;
        _cn = _dragN + (e.Y - _dragStart.Y) / _scale; _ce = _dragE - (e.X - _dragStart.X) / _scale;
        Follow = ""; Invalidate();
    }
    protected override void OnMouseUp(MouseEventArgs e)
    {
        _dragging = false;
        if (_moved && e.Button != MouseButtons.Left) return;
        var (n, ee) = W(e.Location);
        MapClicked?.Invoke(n, ee, e.Button);
    }

    protected override void OnPaint(PaintEventArgs pe)
    {
        var g = pe.Graphics;
        g.Clear(Ground);
        var sim = Sim;
        if (sim is null) return;
        if (Follow == "drone") { _cn = sim.Drone.Body.Pos.X; _ce = sim.Drone.Body.Pos.Y; }
        else if (Follow == "rover") { _cn = sim.Rover.Body.N; _ce = sim.Rover.Body.E; }
        g.SmoothingMode = SmoothingMode.AntiAlias;
        var w = sim.World;

        // 演習場の範囲とグリッド(10m)
        var tl = S(w.HalfSize, -w.HalfSize); var br = S(-w.HalfSize, w.HalfSize);
        using (var fb = new SolidBrush(Color.FromArgb(236, 241, 228))) g.FillRectangle(fb, tl.X, tl.Y, br.X - tl.X, br.Y - tl.Y);
        if (ShowGrid)
        {
            using var gp = new Pen(Color.FromArgb(40, 60, 80, 40));
            for (int k = (int)-w.HalfSize; k <= w.HalfSize; k += 10)
            {
                var a = S(k, -w.HalfSize); var b = S(k, w.HalfSize); g.DrawLine(gp, a, b);
                a = S(-w.HalfSize, k); b = S(w.HalfSize, k); g.DrawLine(gp, a, b);
            }
        }
        using (var bp = new Pen(Color.FromArgb(120, 70, 90, 60), 2)) g.DrawRectangle(bp, tl.X, tl.Y, br.X - tl.X, br.Y - tl.Y);

        DrawOccupancy(g, sim.Rover.Map);

        // ジオフェンス
        if (w.Fence.Enabled)
        {
            var c = S(sim.Drone.Home.X, sim.Drone.Home.Y); var r = (float)(w.Fence.MaxHorizontal * _scale);
            using var fp = new Pen(Color.FromArgb(200, 220, 40, 40), 2) { DashStyle = DashStyle.Dash };
            g.DrawEllipse(fp, c.X - r, c.Y - r, 2 * r, 2 * r);
            DrawLabel(g, $"ジオフェンス 半径{w.Fence.MaxHorizontal:F0}m", c.X - 40, c.Y - r - 16, Color.FromArgb(200, 30, 30));
        }

        DrawObstacles(g, sim);
        if (ShowTrails) { DrawTrail(g, sim.DroneTrail, DroneColor); DrawTrail(g, sim.RoverTrail, RoverColor); }
        DrawDroneMission(g, sim);
        DrawRoverPlan(g, sim);
        if (ShowLidar) DrawLidar(g, sim.Rover);
        DrawHome(g, sim.Drone.Home, DroneColor, "H(ド)");
        DrawHome(g, sim.Rover.Home, RoverColor, "H(ロ)");
        DrawRover(g, sim.Rover);
        DrawDrone(g, sim);
        DrawWind(g, w);
        DrawScale(g);
    }

    private void DrawOccupancy(Graphics g, OccupancyGrid grid)
    {
        if (_gridBmp is null || _gridVer != grid.Version || !ReferenceEquals(_gridRef, grid))
        {
            _gridBmp?.Dispose();
            _gridBmp = new Bitmap(grid.Size, grid.Size, PixelFormat.Format32bppArgb);
            var data = _gridBmp.LockBits(new Rectangle(0, 0, grid.Size, grid.Size), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
            var px = new int[grid.Size * grid.Size];
            for (int r = 0; r < grid.Size; r++)
                for (int c = 0; c < grid.Size; c++)
                {
                    var src = grid.At(r, c);
                    if (src == MapSource.Free) continue;
                    bool raw = grid.Raw[r * grid.Size + c] != MapSource.Free;
                    int a = raw ? 200 : 70;
                    var col = src switch
                    {
                        MapSource.Lidar => Color.FromArgb(a, 240, 130, 20),
                        MapSource.Drone => Color.FromArgb(a, 150, 60, 200),
                        _ => Color.FromArgb(a / 2, 90, 90, 90),
                    };
                    // ビットマップの上 = 北
                    px[(grid.Size - 1 - r) * grid.Size + c] = col.ToArgb();
                }
            System.Runtime.InteropServices.Marshal.Copy(px, 0, data.Scan0, px.Length);
            _gridBmp.UnlockBits(data);
            _gridVer = grid.Version; _gridRef = grid;
        }
        var tl = S(grid.Half, -grid.Half);
        float size = (float)(2 * grid.Half * _scale);
        var oldI = g.InterpolationMode; var oldP = g.PixelOffsetMode;
        g.InterpolationMode = InterpolationMode.NearestNeighbor; g.PixelOffsetMode = PixelOffsetMode.Half;
        g.DrawImage(_gridBmp, tl.X, tl.Y, size, size);
        g.InterpolationMode = oldI; g.PixelOffsetMode = oldP;
    }

    private void DrawObstacles(Graphics g, Simulation sim)
    {
        foreach (var o in sim.World.Obstacles)
        {
            bool tall = o.Height >= 5;
            bool knownToRover = o.PreKnown;
            using var fill = new SolidBrush(tall ? Color.FromArgb(150, 110, 110, 120) : Color.FromArgb(knownToRover ? 150 : 60, 130, 100, 70));
            using var pen = new Pen(tall ? Color.FromArgb(80, 80, 90) : Color.FromArgb(110, 80, 50), 1.2f);
            if (!knownToRover && !tall) pen.DashStyle = DashStyle.Dash;
            if (!ShowUnknown && !knownToRover && !tall) continue;
            RectangleF rect;
            if (o.Shape == ObstacleShape.Circle)
            {
                var c = S(o.N, o.E); var r = (float)Math.Max(2, o.R * _scale);
                rect = new RectangleF(c.X - r, c.Y - r, 2 * r, 2 * r);
                g.FillEllipse(fill, rect); g.DrawEllipse(pen, rect);
            }
            else
            {
                var a = S(o.N + o.R, o.E - o.HalfE); var b = S(o.N - o.R, o.E + o.HalfE);
                rect = new RectangleF(a.X, a.Y, Math.Max(2, b.X - a.X), Math.Max(2, b.Y - a.Y));
                g.FillRectangle(fill, rect); g.DrawRectangle(pen, rect.X, rect.Y, rect.Width, rect.Height);
            }
            if (_scale > 2.2 && (o.R > 1 || o.HalfE > 1 || _scale > 8))
                DrawLabel(g, $"{o.Name} {o.Height:0.#}m", rect.Left, rect.Bottom + 1, Color.FromArgb(70, 60, 50), 7.5f);
        }
    }

    private void DrawTrail(Graphics g, List<Vec3> pts, Color c)
    {
        if (pts.Count < 2) return;
        using var p = new Pen(Color.FromArgb(110, c), 1.5f);
        var arr = pts.Select(v => S(v.X, v.Y)).ToArray();
        g.DrawLines(p, arr);
    }

    private void DrawDroneMission(Graphics g, Simulation sim)
    {
        var d = sim.Drone;
        var pts = new List<(PointF p, MissionItem it, int idx)>();
        for (int i = 0; i < d.Mission.Count; i++)
        {
            var it = d.Mission[i];
            if (it.Cmd == MavCmd.NavWaypoint) pts.Add((S(it.N, it.E), it, i));
        }
        if (pts.Count == 0) return;
        using var lp = new Pen(Color.FromArgb(150, DroneColor), 1.5f) { DashStyle = DashStyle.Dot };
        var home = S(d.Home.X, d.Home.Y);
        g.DrawLine(lp, home, pts[0].p);
        for (int i = 1; i < pts.Count; i++) g.DrawLine(lp, pts[i - 1].p, pts[i].p);
        if (d.Mission.Any(m => m.Cmd == MavCmd.NavReturnToLaunch)) g.DrawLine(lp, pts[^1].p, home);
        using var f = new Font("Yu Gothic UI", 7.5f, FontStyle.Bold);
        foreach (var (p, it, idx) in pts)
        {
            bool active = d.Mode == DroneMode.Mission && d.MissionIndex == idx;
            using var b = new SolidBrush(active ? Color.Orange : DroneColor);
            g.FillEllipse(b, p.X - 7, p.Y - 7, 14, 14);
            g.DrawString((idx).ToString(), f, Brushes.White, p.X - 4, p.Y - 6);
            DrawLabel(g, $"{it.Alt:F0}m", p.X + 8, p.Y - 6, DroneColor, 7.5f);
        }
    }

    private void DrawRoverPlan(Graphics g, Simulation sim)
    {
        var r = sim.Rover;
        using var f = new Font("Yu Gothic UI", 7.5f, FontStyle.Bold);
        for (int i = 0; i < r.Waypoints.Count; i++)
        {
            var p = S(r.Waypoints[i].X, r.Waypoints[i].Y);
            bool active = r.Mode == RoverMode.Auto && r.WpIndex == i;
            using var b = new SolidBrush(active ? Color.Orange : RoverColor);
            g.FillRectangle(b, p.X - 6, p.Y - 6, 12, 12);
            g.DrawString((i + 1).ToString(), f, Brushes.White, p.X - 4, p.Y - 6);
        }
        if (r.Path.Count >= 2 && r.Mode is RoverMode.Auto or RoverMode.Rtl or RoverMode.Hold)
        {
            using var pp = new Pen(Color.FromArgb(200, 30, 170, 60), 2.2f);
            g.DrawLines(pp, r.Path.Select(v => S(v.X, v.Y)).ToArray());
            using var vb = new SolidBrush(Color.FromArgb(200, 30, 170, 60));
            foreach (var v in r.Path) { var p = S(v.X, v.Y); g.FillEllipse(vb, p.X - 2.5f, p.Y - 2.5f, 5, 5); }
        }
        if (r.LookaheadPoint is { } la && r.Mode is RoverMode.Auto or RoverMode.Rtl)
        {
            var p = S(la.X, la.Y); var me = S(r.Est.Pos.X, r.Est.Pos.Y);
            using var lp = new Pen(Color.FromArgb(220, 200, 160, 0), 1.2f) { DashStyle = DashStyle.Dash };
            g.DrawLine(lp, me, p);
            g.FillEllipse(Brushes.Gold, p.X - 4, p.Y - 4, 8, 8);
            g.DrawEllipse(Pens.DarkGoldenrod, p.X - 4, p.Y - 4, 8, 8);
            // 注視距離の円
            var rr = (float)(r.Ld * _scale);
            using var cp = new Pen(Color.FromArgb(70, 200, 160, 0));
            g.DrawEllipse(cp, me.X - rr, me.Y - rr, 2 * rr, 2 * rr);
        }
    }

    private void DrawLidar(Graphics g, RoverAutopilot r)
    {
        var scan = r.Lidar.Scan;
        if (scan.Length == 0) return;
        var b = r.Body;
        var o = S(b.N, b.E);
        using var ray = new Pen(Color.FromArgb(28, 240, 120, 0));
        using var hit = new SolidBrush(Color.FromArgb(230, 240, 110, 0));
        foreach (var h in scan)
        {
            var ang = b.Heading + h.Bearing;
            var p = S(b.N + Math.Cos(ang) * h.Range, b.E + Math.Sin(ang) * h.Range);
            g.DrawLine(ray, o, p);
            if (h.Hit) g.FillEllipse(hit, p.X - 2, p.Y - 2, 4, 4);
        }
    }

    private void DrawHome(Graphics g, Vec3 h, Color c, string label)
    {
        var p = S(h.X, h.Y);
        using var pen = new Pen(c, 1.5f);
        g.DrawEllipse(pen, p.X - 9, p.Y - 9, 18, 18);
        DrawLabel(g, label, p.X + 9, p.Y + 4, c, 7.5f);
    }

    private void DrawRover(Graphics g, RoverAutopilot r)
    {
        var b = r.Body;
        float k = (float)Math.Max(_scale, 14 / b.P.Length); // 小さすぎると見えないので最低サイズを確保
        var c = S(b.N + Math.Cos(b.Heading) * b.P.Wheelbase / 2, b.E + Math.Sin(b.Heading) * b.P.Wheelbase / 2);
        var st = g.Save();
        g.TranslateTransform(c.X, c.Y);
        g.RotateTransform((float)MathUtil.Deg(b.Heading) - 90); // 北=0 → 画面上 = -90°
        float L = (float)b.P.Length * k, Wd = (float)b.P.Width * k, wb = (float)b.P.Wheelbase * k;
        // タイヤ
        using (var tb = new SolidBrush(Color.FromArgb(40, 40, 40)))
        {
            float tw = Wd * 0.22f, tl = L * 0.2f;
            foreach (var sx in new[] { -1, 1 })
            {
                g.FillRectangle(tb, -wb / 2 - tl / 2, sx * Wd / 2 - tw / 2, tl, tw); // 後輪
                var s2 = g.Save();
                g.TranslateTransform(wb / 2, sx * Wd / 2);
                g.RotateTransform((float)MathUtil.Deg(b.Steer));
                g.FillRectangle(tb, -tl / 2, -tw / 2, tl, tw);                       // 前輪(舵角)
                g.Restore(s2);
            }
        }
        using (var body = new SolidBrush(b.Crashed ? Color.Firebrick : RoverColor))
            g.FillRectangle(body, -L / 2, -Wd * 0.38f, L, Wd * 0.76f);
        g.FillPolygon(Brushes.White, [new PointF(L / 2 - 2, 0), new PointF(L / 2 - Wd * 0.35f, -Wd * 0.2f), new PointF(L / 2 - Wd * 0.35f, Wd * 0.2f)]);
        g.Restore(st);
        if (ShowEstimate) DrawEstimate(g, r.Est, RoverColor);
        DrawLabel(g, $"ローバー {r.Mode.ToString().ToUpperInvariant()} {b.Speed:F1}m/s", c.X + 12, c.Y + 8, RoverColor);
    }

    private void DrawDrone(Graphics g, Simulation sim)
    {
        var d = sim.Drone; var b = d.Body;
        var c = S(b.Pos.X, b.Pos.Y);
        if (ShowCamera && !b.OnGround && b.AltitudeUp > 5 && sim.CoopEnabled)
        {
            var r = (float)(b.AltitudeUp * Math.Tan(MathUtil.Rad(sim.CameraFovDeg / 2)) * _scale);
            using var cb = new SolidBrush(Color.FromArgb(35, 0, 170, 220));
            using var cp = new Pen(Color.FromArgb(120, 0, 150, 210));
            g.FillEllipse(cb, c.X - r, c.Y - r, 2 * r, 2 * r); g.DrawEllipse(cp, c.X - r, c.Y - r, 2 * r, 2 * r);
        }
        if (d.ActiveTarget is { } tgt && d.Armed)
        {
            using var tp = new Pen(Color.FromArgb(120, DroneColor)) { DashStyle = DashStyle.Dash };
            g.DrawLine(tp, c, S(tgt.X, tgt.Y));
        }
        // 影(高度が上がるほど右下にずらす)
        float off = (float)Math.Min(25, b.AltitudeUp * 0.6);
        float arm = (float)Math.Max(b.P.ArmLength * _scale, 11);
        using (var sh = new SolidBrush(Color.FromArgb(50, 0, 0, 0)))
            if (!b.OnGround) g.FillEllipse(sh, c.X + off - arm * 0.8f, c.Y + off - arm * 0.8f, arm * 1.6f, arm * 1.6f);

        var st = g.Save();
        g.TranslateTransform(c.X, c.Y);
        g.RotateTransform((float)MathUtil.Deg(b.Yaw));
        using (var ap = new Pen(Color.FromArgb(60, 60, 70), Math.Max(2, arm * 0.16f)))
        {
            g.DrawLine(ap, -arm * 0.707f, -arm * 0.707f, arm * 0.707f, arm * 0.707f);
            g.DrawLine(ap, -arm * 0.707f, arm * 0.707f, arm * 0.707f, -arm * 0.707f);
        }
        float rr = arm * 0.48f;
        for (int i = 0; i < 4; i++)
        {
            // 機体座標: x 前 = 画面上(-y)、y 右 = 画面右(+x)
            var ang = MathUtil.Rad(QuadXLayout.AngleDeg[i]);
            float px = (float)(Math.Sin(ang) * arm), py = (float)(-Math.Cos(ang) * arm);
            var u = b.MotorOut[i];
            var col = b.MotorFailed[i] ? Color.Red : QuadXLayout.Spin[i] > 0 ? Color.FromArgb(150, 40, 120, 230) : Color.FromArgb(150, 230, 120, 40);
            using var rb = new SolidBrush(Color.FromArgb((int)(60 + 150 * Math.Clamp(u, 0, 1)), col));
            g.FillEllipse(rb, px - rr, py - rr, 2 * rr, 2 * rr);
            g.DrawEllipse(Pens.DimGray, px - rr, py - rr, 2 * rr, 2 * rr);
        }
        using (var body = new SolidBrush(b.Crashed ? Color.Firebrick : DroneColor)) g.FillEllipse(body, -arm * 0.28f, -arm * 0.28f, arm * 0.56f, arm * 0.56f);
        g.FillPolygon(Brushes.White, [new PointF(0, -arm * 0.26f), new PointF(-arm * 0.14f, arm * 0.05f), new PointF(arm * 0.14f, arm * 0.05f)]);
        g.Restore(st);
        if (ShowEstimate) DrawEstimate(g, d.Est, DroneColor);
        DrawLabel(g, $"ドローン {d.Mode.ToString().ToUpperInvariant()} 高度{b.AltitudeUp:F1}m", c.X + arm + 4, c.Y - arm - 4, DroneColor);
    }

    private void DrawEstimate(Graphics g, NavEstimator est, Color c)
    {
        var p = S(est.Pos.X, est.Pos.Y);
        var r = (float)Math.Max(3, 2 * est.HorizPosStd / Math.Sqrt(2) * _scale); // 約 2σ
        using var pen = new Pen(Color.FromArgb(130, c)) { DashStyle = DashStyle.Dot };
        g.DrawEllipse(pen, p.X - r, p.Y - r, 2 * r, 2 * r);
        g.DrawLine(pen, p.X - 4, p.Y, p.X + 4, p.Y); g.DrawLine(pen, p.X, p.Y - 4, p.X, p.Y + 4);
    }

    private void DrawWind(Graphics g, World w)
    {
        int x = Width - 70, y = 60;
        g.FillEllipse(Brushes.White, x - 38, y - 38, 76, 76);
        g.DrawEllipse(Pens.Gray, x - 38, y - 38, 76, 76);
        using var f = new Font("Yu Gothic UI", 8f, FontStyle.Bold);
        g.DrawString("N", f, Brushes.Black, x - 5, y - 37);
        var wv = w.Wind.Current;
        var sp = wv.LengthXY;
        if (sp > 0.05)
        {
            float k = (float)Math.Min(30, 4 + sp * 3);
            var dx = (float)(wv.Y / sp * k); var dy = (float)(-wv.X / sp * k);
            using var ap = new Pen(Color.SteelBlue, 3) { CustomEndCap = new AdjustableArrowCap(4, 4) };
            g.DrawLine(ap, x - dx, y - dy, x + dx, y + dy);
        }
        DrawLabel(g, $"風 {w.Wind.FromDeg:F0}° から {sp:F1}m/s", x - 60, y + 42, Color.SteelBlue);
    }

    private void DrawScale(Graphics g)
    {
        double m = 10; foreach (var c in new[] { 5.0, 10, 20, 50, 100 }) if (c * _scale > 60) { m = c; break; }
        float px = (float)(m * _scale);
        int x = 14, y = Height - 22;
        g.FillRectangle(Brushes.White, x - 4, y - 16, px + 50, 26);
        g.DrawLine(Pens.Black, x, y, x + px, y); g.DrawLine(Pens.Black, x, y - 4, x, y + 4); g.DrawLine(Pens.Black, x + px, y - 4, x + px, y + 4);
        DrawLabel(g, $"{m:F0} m", x + px + 4, y - 9, Color.Black);
    }

    private static readonly Font LabelFont = new("Yu Gothic UI", 8.5f);
    private static void DrawLabel(Graphics g, string s, float x, float y, Color c, float size = 8.5f)
    {
        var f = size == 8.5f ? LabelFont : new Font("Yu Gothic UI", size);
        var sz = g.MeasureString(s, f);
        using var bg = new SolidBrush(Color.FromArgb(170, 255, 255, 255));
        g.FillRectangle(bg, x, y, sz.Width, sz.Height);
        using var b = new SolidBrush(c);
        g.DrawString(s, f, b, x, y);
        if (!ReferenceEquals(f, LabelFont)) f.Dispose();
    }
}

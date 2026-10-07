namespace AutoSim.Core;

/// <summary>ArduPilot Rover のモード名に合わせる。</summary>
public enum RoverMode { Disarmed, Hold, Auto, Rtl, Crashed }

/// <summary>
/// ローバーの自律走行スタック(ArduPilot Rover 流儀):
///   GPS+IMU 推定 → A* 経路計画(占有格子) → Pure Pursuit 操舵 → 速度 PID → ESC/サーボ PWM
///   LiDAR は 10Hz で占有格子を更新し、経路が塞がれたら再計画。至近距離なら緊急停止。
/// </summary>
public sealed class RoverAutopilot
{
    public const string Name = "ローバー";
    public Rover Body { get; } = new();
    public NavEstimator Est { get; } = new() { UseBaro = false, FailPosStd = 4 };
    public GpsSensor Gps { get; }
    public ImuSensor Imu { get; }
    public Lidar2D Lidar { get; }
    public Battery Battery { get; } = new(2, 3000, 0.04);
    public OccupancyGrid Map { get; }
    private readonly Action<Severity, string> _log;

    public RoverMode Mode { get; private set; } = RoverMode.Disarmed;
    public bool Armed => Mode is RoverMode.Hold or RoverMode.Auto or RoverMode.Rtl;
    public Vec3 Home { get; set; }
    public List<Vec3> Waypoints { get; } = [];
    public int WpIndex { get; private set; }
    public List<Vec3> Path { get; private set; } = [];
    public int PathIndex { get; private set; }

    // --- 調整値 ---
    public double CruiseSpeed { get; set; } = 3.0;
    /// <summary>最後の WP の後に WP1 へ戻って巡回を続ける。</summary>
    public bool LoopWaypoints { get; set; }

    /// <summary>クラウド(または機体上の推論)からの指令。「HOLD」で停止する。</summary>
    public void RemoteCommand(string action, string source)
    {
        if (action != "HOLD") { _log(Severity.Warning, $"{source}からの警告を受信(自動対応なし)"); return; }
        if (Mode is not (RoverMode.Auto or RoverMode.Rtl)) return;
        FailsafeReason = $"{source}の異常検知";
        Mode = RoverMode.Hold;
        _log(Severity.Critical, $"{source}の指令(異常検知)→ HOLD(点検のため停止)");
    }
    public double WpRadius { get; set; } = 1.5;
    /// <summary>Pure Pursuit の前方注視距離 Ld = Gain·v + Min(Coulter 1992 の lookahead)。</summary>
    public double LookaheadGain { get; set; } = 0.6;
    public double LookaheadMin { get; set; } = 1.5;
    public double LookaheadMax { get; set; } = 6;
    public double MaxLatAccel { get; set; } = 3.0;
    /// <summary>障害物の膨張半径 = 車体半径 + 安全余裕(ArduPilot の OA_MARGIN_MAX に相当する考え方)。</summary>
    public double Inflate { get; set; } = 0.9;
    public Pid SpeedPid { get; } = new(0.35, 0.5, 0.0, 0.3, 1);
    public double FsTimeout { get; set; } = 1.5;
    public bool RcLinkLost { get; set; }
    /// <summary>BATT_LOW_VOLT(2S なので 7.0V = 3.5V/セル)・BATT_LOW_TIMER 10 秒。</summary>
    public double BattLowVolt { get; set; } = 7.0;
    public double BattLowTimer { get; set; } = 10;

    // --- 内部値(表示用) ---
    public Vec3? LookaheadPoint { get; private set; }
    public double Ld { get; private set; }
    public double Curvature { get; private set; }
    public double LateralOffset { get; private set; }   // 注視点の横ずれ x(Coulter の式 κ=2x/l²)
    public double CrossTrack { get; private set; }
    public double SpeedSp { get; private set; }
    public double FrontClearance { get; private set; } = double.PositiveInfinity;
    public double NearestObstacle { get; private set; } = double.PositiveInfinity;
    public bool EmergencyStop { get; private set; }
    public int Replans { get; private set; }
    public int LastExpanded { get; private set; }
    public string Phase { get; private set; } = "";
    public string FailsafeReason { get; private set; } = "";
    private double _rcLost, _lowVolt, _replanCooldown, _stuck, _reverse;
    private int _mapVersionAtPlan;
    private bool _lidarWarned;
    private string _lastReplanWhy = ""; private double _replanLogAge;

    public RoverAutopilot(int seed, double worldHalf, Action<Severity, string> log)
    {
        Gps = new GpsSensor(seed + 11) { Rtk = true }; Imu = new ImuSensor(seed + 12) { NoiseSigma = 0.2 }; Lidar = new Lidar2D(seed + 13);
        Map = new OccupancyGrid(worldHalf);
        _log = log;
    }

    public void Reset(Vec3 home, double heading, World world)
    {
        Home = home; Body.Reset(home.X, home.Y, heading); Est.Reset(home);
        Mode = RoverMode.Disarmed; WpIndex = 0; Path = []; PathIndex = 0; SpeedPid.Reset();
        RcLinkLost = false; FailsafeReason = ""; Replans = 0; EmergencyStop = false; _lidarWarned = false;
        Map.Clear();
        foreach (var o in world.Obstacles.Where(o => o.PreKnown)) Map.MarkObstacle(o, Inflate, MapSource.Prior);
    }

    public bool Arm()
    {
        if (Armed) return true;
        if (Body.Crashed) { _log(Severity.Critical, "PreArm: 車体が破損しています"); return false; }
        var f = Gps.Latest;
        if (f is null || f.Value.FixType < 3 || f.Value.Eph > 3) { _log(Severity.Critical, "PreArm: GPS 精度不足"); return false; }
        if (RcLinkLost) { _log(Severity.Critical, "PreArm: RC 信号なし"); return false; }
        Mode = RoverMode.Hold; FailsafeReason = "";
        _log(Severity.Info, "Armed");
        return true;
    }
    public void Disarm(string why = "Disarmed") { if (Mode != RoverMode.Crashed) { Mode = RoverMode.Disarmed; Body.ThrottleCmd = 0; Body.SteerCmd = 0; _log(Severity.Info, why); } }

    public void CmdAuto()
    {
        if (Waypoints.Count == 0) { _log(Severity.Warning, "ウェイポイントがありません"); return; }
        if (!Armed && !Arm()) return;
        if (WpIndex >= Waypoints.Count) WpIndex = 0;
        Mode = RoverMode.Auto; _log(Severity.Info, $"モード AUTO: WP{WpIndex + 1}/{Waypoints.Count} へ");
        Replan("AUTO 開始");
    }
    public void CmdHold() { if (Armed) { Mode = RoverMode.Hold; _log(Severity.Info, "モード HOLD"); } }
    public void CmdRtl()
    {
        if (!Armed && !Arm()) return;
        Mode = RoverMode.Rtl; _log(Severity.Info, "モード RTL: ホームへ");
        Replan("RTL");
    }

    private Vec3 Goal => Mode == RoverMode.Rtl ? Home : WpIndex < Waypoints.Count ? Waypoints[WpIndex] : Home;

    public void Replan(string why)
    {
        var p = Est.Pos;
        var path = Map.Plan(p.X, p.Y, Goal.X, Goal.Y, out var exp);
        LastExpanded = exp; _mapVersionAtPlan = Map.Version; _replanCooldown = 0.4;
        if (path is null)
        {
            Path = []; PathIndex = 0;
            _log(Severity.Error, $"経路計画失敗({why}): 目標へ到達できる経路がありません → HOLD");
            Mode = RoverMode.Hold;
            return;
        }
        Path = path; PathIndex = 1; Replans++;
        // 同じ理由の再計画が続くときはログを 2 秒に 1 回へ間引く(回数は計器に表示)
        if (why != _lastReplanWhy || _replanLogAge > 2)
        {
            _log(Severity.Notice, $"A* 経路計画({why}): {path.Count} 点・展開 {exp} セル(累計 {Replans} 回)");
            _lastReplanWhy = why; _replanLogAge = 0;
        }
    }

    /// <summary>ドローン等の外部から障害物情報を受け取る(協調)。経路に掛かれば再計画。</summary>
    public bool ReceiveObstacle(Obstacle o, double offN, double offE) => Map.MarkObstacle(o, Inflate, MapSource.Drone, offN, offE);

    public void Step(double t, double dt, World world)
    {
        // ---- センサーと推定 ----
        Est.Predict(Imu.Measure(AccNed(dt), dt), dt);
        if (Gps.Update(t, dt, Body.Pos, Body.Vel) is { } fix) Est.FuseGps(fix);
        if (Math.Abs(Body.Speed) < 0.01) { Est.N.Fuse(0, 0.0004, true, 100, out _, out _); Est.E.Fuse(0, 0.0004, true, 100, out _, out _); }
        Est.D.Reset(0, 0, 0.01, 0.01);
        Battery.Update(Armed ? Body.Current : 0.3, dt);

        if (Lidar.Update(dt, world, Body.N, Body.E, Body.Heading)) ProcessLidar();

        if (Body.Crashed && Mode != RoverMode.Crashed)
        {
            Mode = RoverMode.Crashed; Phase = "停止(衝突)"; _log(Severity.Emergency, $"衝突検知: {Body.CrashReason}");
        }
        if (Armed) { CheckFailsafes(dt); Navigate(dt); }
        else { Body.ThrottleCmd = 0; Body.SteerCmd = 0; }
        Body.Step(dt, world);
    }

    private Vec3 _prevVel;
    private Vec3 AccNed(double dt)
    {
        var v = Body.Vel; var a = (v - _prevVel) / dt; _prevVel = v; return a;
    }

    private void ProcessLidar()
    {
        var scan = Lidar.Scan;
        double front = double.PositiveInfinity, near = double.PositiveInfinity;
        // LiDAR の点は推定位置基準で地図に載せる(実機と同じ: 自己位置がずれると地図もずれる)
        var p = Est.Pos; var hd = Body.Heading;
        foreach (var h in scan)
        {
            if (!h.Hit) continue;
            var b = hd + h.Bearing;
            Map.MarkPoint(p.X + Math.Cos(b) * h.Range, p.Y + Math.Sin(b) * h.Range, Inflate, MapSource.Lidar);
            // 今の舵角で進む円弧(横ずれ ≒ κx²/2)の車幅の帯に入る点だけで前方の空きを測る
            // (並走する壁では止まらず、曲がりながら角に寄っていく場合は止まる)
            double fx = h.Range * Math.Cos(h.Bearing), fy = h.Range * Math.Sin(h.Bearing);
            double kappa = Math.Tan(Body.Steer) / Body.P.Wheelbase;
            if (fx > 0 && Math.Abs(fy - kappa * fx * fx / 2) < Body.P.Width / 2 + 0.2) front = Math.Min(front, fx - (Body.P.Wheelbase / 2 + Body.P.Length / 2));
            near = Math.Min(near, h.Range);
        }
        FrontClearance = front; NearestObstacle = near;
        if (Mode is RoverMode.Auto or RoverMode.Rtl && Map.Version != _mapVersionAtPlan && _replanCooldown <= 0
            && Map.PathBlocked(Path, PathIndex, Est.Pos))
            Replan("LiDAR が経路上の障害物を検出");
        _mapVersionAtPlan = Map.Version;
    }

    private void Navigate(double dt)
    {
        _replanCooldown -= dt; _replanLogAge += dt;
        if (Mode == RoverMode.Hold)
        {
            Phase = "停止保持"; SpeedSp = 0; LookaheadPoint = null;
            Body.ThrottleCmd = Body.Speed > 0.05 ? -0.6 : 0; Body.SteerCmd = 0; SpeedPid.Reset();
            return;
        }
        var pos = Est.Pos;
        var goal = Goal;
        if ((goal - pos).LengthXY < WpRadius)
        {
            if (Mode == RoverMode.Rtl) { Mode = RoverMode.Hold; _log(Severity.Info, "RTL 完了: ホームに到着 → HOLD"); return; }
            _log(Severity.Info, $"WP{WpIndex + 1} 到達");
            WpIndex++;
            if (WpIndex >= Waypoints.Count && LoopWaypoints) { WpIndex = 0; _log(Severity.Info, "巡回: WP1 へ戻る"); }
            if (WpIndex >= Waypoints.Count) { Mode = RoverMode.Hold; _log(Severity.Info, "ミッション完了 → HOLD"); return; }
            Replan($"WP{WpIndex + 1} へ");
            if (Mode != RoverMode.Auto) return;
        }
        if (Path.Count < 2) { Replan("経路なし"); if (Path.Count < 2) return; }

        // ---- Pure Pursuit ----
        var v = Math.Max(0, Body.Speed);
        Ld = MathUtil.Clamp(LookaheadGain * v + LookaheadMin, LookaheadMin, LookaheadMax);
        var (look, idx, xte) = FindLookahead(pos, Ld);
        PathIndex = idx; CrossTrack = xte; LookaheadPoint = look;
        var hd = Body.Heading;
        var d = look - pos;
        double xFwd = d.X * Math.Cos(hd) + d.Y * Math.Sin(hd);
        double yRight = -d.X * Math.Sin(hd) + d.Y * Math.Cos(hd);
        double l2 = Math.Max(0.25, xFwd * xFwd + yRight * yRight);
        LateralOffset = yRight;
        Curvature = 2 * yRight / l2;                         // κ = 2x / l²
        var steer = Math.Atan(Body.P.Wheelbase * Curvature);  // δ = atan(L·κ)
        Body.SteerCmd = MathUtil.Clamp(steer / MathUtil.Rad(Body.P.MaxSteerDeg), -1, 1);

        // ---- 速度計画: 巡航 / 曲率(横加速度上限) / ゴール手前減速 / 前方障害物 ----
        var dGoal = (goal - pos).LengthXY;
        double vs = CruiseSpeed;
        if (Math.Abs(Curvature) > 1e-3) vs = Math.Min(vs, Math.Sqrt(MaxLatAccel / Math.Abs(Curvature)));
        bool last = Mode == RoverMode.Rtl || WpIndex == Waypoints.Count - 1;
        if (last) vs = Math.Min(vs, Math.Sqrt(2 * 1.5 * dGoal) + 0.2);
        if (xFwd < 0) vs = Math.Min(vs, 0.8); // 目標が後ろ → ゆっくり回り込む
        EmergencyStop = false;
        if (!double.IsInfinity(FrontClearance))
        {
            vs = Math.Min(vs, Math.Sqrt(Math.Max(0, 2 * 3.0 * (FrontClearance - 0.5))));
            if (FrontClearance < 0.4) EmergencyStop = true;
        }
        if (NearestObstacle < 1.6) vs = Math.Min(vs, 1.2); // 障害物のそばは徐行
        SpeedSp = vs = Math.Max(0, vs);

        if (_reverse > 0)
        {
            // リカバリー: 少し後退してから再計画した経路へ
            _reverse -= dt; Body.ThrottleCmd = -0.5; Body.SteerCmd = -Body.SteerCmd; SpeedPid.Reset(); Phase = "後退リカバリー";
            return;
        }
        if (vs < 0.1 && Math.Abs(Body.Speed) < 0.05 && !last) _stuck += dt;
        if (_stuck > 2.0 && _replanCooldown <= 0)
        {
            _stuck = 0; _reverse = 1.2;
            Replan("立ち往生からの再計画");
            return;
        }
        if (EmergencyStop)
        {
            Body.ThrottleCmd = -1; SpeedPid.Reset(); Phase = "緊急停止(前方至近に障害物)";
            return;
        }
        if (vs >= 0.1) _stuck = 0;
        var ff = (Body.P.Drag * vs + (vs > 0.05 ? Body.P.Rolling : 0)) / Body.P.MaxAccel;
        Body.ThrottleCmd = SpeedPid.Update(vs, Body.Speed, dt, ff);
        if (vs < 0.05 && Body.Speed < 0.1) Body.ThrottleCmd = 0;
        Phase = Mode == RoverMode.Rtl ? $"RTL: ホームまで {dGoal:F0}m" : $"WP{WpIndex + 1} まで {dGoal:F0}m";
    }

    /// <summary>経路上で現在地に最も近い点を探し、そこから経路に沿って Ld 進んだ点を注視点とする。</summary>
    private (Vec3 pt, int idx, double xte) FindLookahead(Vec3 pos, double ld)
    {
        int bestSeg = Math.Max(1, PathIndex); double bestD = double.MaxValue, bestS = 0;
        for (int i = Math.Max(1, PathIndex - 1); i < Path.Count; i++)
        {
            var a = Path[i - 1]; var b = Path[i]; var ab = b - a; var len = ab.LengthXY;
            double s = len < 1e-6 ? 0 : MathUtil.Clamp((pos - a).Dot(ab) / (len * len), 0, 1);
            var q = a + ab * s; var d = (pos - q).LengthXY;
            if (d < bestD) { bestD = d; bestSeg = i; bestS = s * len; }
            if (i > PathIndex + 3) break;
        }
        // 経路に沿って ld 進める
        double remain = ld; int seg = bestSeg; double sOn = bestS;
        while (seg < Path.Count)
        {
            var a = Path[seg - 1]; var b = Path[seg]; var len = (b - a).LengthXY;
            if (sOn + remain <= len) { var dir = (b - a) / Math.Max(len, 1e-6); return (a + dir * (sOn + remain), bestSeg, bestD); }
            remain -= len - sOn; sOn = 0; seg++;
        }
        return (Path[^1], bestSeg, bestD);
    }

    private void CheckFailsafes(double dt)
    {
        _rcLost = RcLinkLost ? _rcLost + dt : 0;
        if (_rcLost > FsTimeout && _rcLost - dt <= FsTimeout && Mode != RoverMode.Hold)
        {
            FailsafeReason = "RC 信号喪失"; Mode = RoverMode.Hold;
            _log(Severity.Critical, "Failsafe: RC 信号喪失 → HOLD(本シミュレーターの FS_ACTION 設定)");
        }
        _lowVolt = Battery.Voltage < BattLowVolt ? _lowVolt + dt : 0;
        if (_lowVolt > BattLowTimer && _lowVolt - dt <= BattLowTimer && Mode != RoverMode.Rtl)
        {
            FailsafeReason = "バッテリー低電圧";
            _log(Severity.Critical, $"Failsafe: バッテリー {Battery.Voltage:F2}V < BATT_LOW_VOLT {BattLowVolt:F1}V が {BattLowTimer:F0} 秒継続 → RTL");
            CmdRtl();
        }
        if (Lidar.Failed && !_lidarWarned)
        {
            _lidarWarned = true;
            if (Mode is RoverMode.Auto or RoverMode.Rtl) { Mode = RoverMode.Hold; FailsafeReason = "LiDAR 異常"; }
            _log(Severity.Critical, "近接センサー(LiDAR)異常: 障害物回避不能 → HOLD");
        }
        if (!Lidar.Failed) _lidarWarned = false;
        if (Est.Health == EstimatorHealth.Failed && Mode is RoverMode.Auto or RoverMode.Rtl)
        {
            Mode = RoverMode.Hold; FailsafeReason = "位置推定破綻";
            _log(Severity.Critical, $"Failsafe: 位置推定破綻(σ {Est.HorizPosStd:F1}m)→ HOLD");
        }
    }

    /// <summary>ArduPilot Rover の custom_mode 番号(MANUAL=0, HOLD=4, AUTO=10, RTL=11)。</summary>
    public uint ArduCustomMode => Mode switch { RoverMode.Auto => 10u, RoverMode.Rtl => 11u, RoverMode.Hold => 4u, _ => 4u };
}

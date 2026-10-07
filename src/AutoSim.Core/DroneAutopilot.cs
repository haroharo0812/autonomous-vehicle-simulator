namespace AutoSim.Core;

/// <summary>PX4 のナビゲーション状態に合わせたモード名。</summary>
public enum DroneMode { Disarmed, Takeoff, Hold, Mission, Return, Land, Crashed }

/// <summary>
/// ドローンのフライトスタック(PX4 流儀): センサー → 推定器 → 誘導(モード・ミッション) → 制御 → 機体。
/// フェイルセーフの判定値は PX4 公式ドキュメント「Safety Configuration」の既定値に合わせている
/// (BAT_LOW_THR 20% / BAT_CRIT_THR 10% / BAT_EMERGEN_THR 5% / COM_RC_LOSS_T 0.5s)。
/// </summary>
public sealed class DroneAutopilot
{
    public const string Name = "ドローン";
    public Quadcopter Body { get; } = new();
    public QuadController Ctrl { get; }
    public NavEstimator Est { get; } = new();
    public GpsSensor Gps { get; }
    public BaroSensor Baro { get; }
    public ImuSensor Imu { get; }
    public Battery Battery { get; } = new(4, 5000, 0.035);
    private readonly Noise _attNoise;
    private readonly Action<Severity, string> _log;

    public DroneMode Mode { get; private set; } = DroneMode.Disarmed;
    public bool Armed => Mode is not (DroneMode.Disarmed or DroneMode.Crashed);
    public Vec3 Home { get; set; }
    public List<MissionItem> Mission { get; } = [];
    public int MissionIndex { get; private set; }
    public double CruiseSpeed { get; set; } = 5;
    public double AcceptRadius { get; set; } = 2.0;
    public double TakeoffAlt { get; set; } = 10;
    /// <summary>RTL_RETURN_ALT(公式既定 60m)。本シナリオは 30m に設定。</summary>
    public double RtlAlt { get; set; } = 30;
    /// <summary>RTL_DESCEND_ALT(公式既定 10m)。</summary>
    public double RtlDescendAlt { get; set; } = 10;
    public double LandSpeedHigh { get; set; } = 1.5;
    public double LandSpeedLow { get; set; } = 0.7;

    // --- フェイルセーフ設定(PX4 既定値) ---
    public double BatLow { get; set; } = 0.20;
    public double BatCrit { get; set; } = 0.10;
    public double BatEmergency { get; set; } = 0.05;
    public double RcLossTimeout { get; set; } = 0.5;
    public bool RcLinkLost { get; set; }
    public string FailsafeReason { get; private set; } = "";
    private int _fsLevel; // 0=なし 1=警告 2=Return 3=Land
    private double _rcLostTime, _landedTime, _wpHoldTime;
    private bool _batWarned, _gpsWarned, _gpsLostWarned, _fenceWarned;
    private Vec3 _holdPoint, _landPoint, _legStart;
    private int _rtlPhase;
    private double _yawSp;
    public string Phase { get; private set; } = "";
    /// <summary>直近の目標ウェイポイント(地図表示用)。</summary>
    public Vec3? ActiveTarget { get; private set; }

    public DroneAutopilot(int seed, Action<Severity, string> log)
    {
        Ctrl = new QuadController(Body);
        Gps = new GpsSensor(seed + 1); Baro = new BaroSensor(seed + 2); Imu = new ImuSensor(seed + 3);
        _attNoise = new Noise(seed + 4);
        _log = log;
    }

    public void Reset(Vec3 home, double yaw)
    {
        Home = home; Body.Reset(home, yaw); Ctrl.Idle(); Est.Reset(home);
        Mode = DroneMode.Disarmed; MissionIndex = 0; _fsLevel = 0; FailsafeReason = ""; _jumps.Clear();
        _rcLostTime = 0; _batWarned = _gpsWarned = _gpsLostWarned = _fenceWarned = false; RcLinkLost = false;
        _yawSp = yaw; Phase = ""; ActiveTarget = null;
    }

    // ================= 操作コマンド(MAV_CMD_COMPONENT_ARM_DISARM / DO_SET_MODE 相当) =================

    /// <summary>アーム前チェック(PX4 EKF2 の GPS 品質判定: EPH&lt;3m・衛星 6 以上など)。</summary>
    public string? PreflightCheck()
    {
        var f = Gps.Latest;
        if (Body.Crashed) return "機体が破損しています";
        if (f is null || f.Value.FixType < 3) return "GPS 3D Fix がありません";
        if (f.Value.Eph > 3) return $"GPS 水平精度不足(EPH {f.Value.Eph:F1}m > 3m)";
        if (f.Value.Satellites < 6) return $"衛星数不足({f.Value.Satellites} < 6)";
        if (Est.Health != EstimatorHealth.Good) return "位置推定が収束していません";
        if (Battery.Remaining < BatLow) return $"バッテリー残量不足({Battery.Remaining:P0})";
        if (RcLinkLost) return "RC 信号がありません";
        return null;
    }

    public bool Arm()
    {
        if (Armed) return true;
        if (PreflightCheck() is { } why) { _log(Severity.Critical, $"Preflight Fail: {why}"); return false; }
        Mode = DroneMode.Hold; _holdPoint = Body.Pos; _fsLevel = 0; FailsafeReason = "";
        Ctrl.ResetAll();
        _log(Severity.Info, "Armed(モーター起動)");
        return true;
    }

    public void Disarm(string why = "Disarmed")
    {
        if (Mode == DroneMode.Crashed) return;
        Mode = DroneMode.Disarmed; Ctrl.Idle(); ActiveTarget = null;
        _log(Severity.Info, why);
    }

    public void CmdTakeoff()
    {
        if (!Armed && !Arm()) return;
        _holdPoint = new Vec3(Body.Pos.X, Body.Pos.Y, -TakeoffAlt);
        SetMode(DroneMode.Takeoff, $"離陸開始 → {TakeoffAlt:F0}m");
    }

    public void CmdMission()
    {
        if (Mission.Count == 0) { _log(Severity.Warning, "ミッションが空です"); return; }
        if (!Armed && !Arm()) return;
        if (MissionIndex >= Mission.Count) MissionIndex = 0;
        _legStart = Body.Pos;
        SetMode(DroneMode.Mission, $"ミッション開始(項目 {MissionIndex + 1}/{Mission.Count})");
        BeginItem();
    }

    public void CmdHold() { if (Armed && Mode != DroneMode.Crashed) { _holdPoint = Est.Pos; SetMode(DroneMode.Hold, "HOLD(その場でホバリング)"); } }
    public void CmdReturn() { if (Armed) StartReturn("手動 RETURN"); }
    public void CmdLand() { if (Armed) StartLand("手動 LAND"); }

    private void SetMode(DroneMode m, string msg)
    {
        Mode = m; _wpHoldTime = 0;
        _log(Severity.Info, $"モード {m.ToString().ToUpperInvariant()}: {msg}");
    }

    private void StartReturn(string why)
    {
        _rtlPhase = 0; SetMode(DroneMode.Return, why);
    }

    private void StartLand(string why)
    {
        _landPoint = Est.Pos; _landedTime = 0; SetMode(DroneMode.Land, why);
    }

    // ================= 1 ステップ =================

    public void Step(double t, double dt, World world)
    {
        // ---- センサー ----
        var accMeas = Imu.Measure(Body.OnGround ? Vec3.Zero : Body.AccNed, dt);
        Est.Predict(Body.OnGround && !Armed ? Vec3.Zero : accMeas, dt);
        if (Gps.Update(t, dt, Body.Pos, Body.Vel) is { } fix) Est.FuseGps(fix);
        if (Baro.Update(dt, Body.AltitudeUp) is { } alt) Est.FuseBaro(alt);
        if (Body.OnGround && !Armed)
        {
            // 地上で静止中は「ゼロ速度更新」で速度を拘束(実機の EKF も静止検出で同様のことをする)
            Est.N.Fuse(0, 0.0004, true, 100, out _, out _); Est.E.Fuse(0, 0.0004, true, 100, out _, out _); Est.D.Fuse(0, 0.0004, true, 100, out _, out _);
        }

        Battery.Update(Armed ? Body.TotalCurrent : 0.6, dt);

        if (Body.Crashed && Mode != DroneMode.Crashed)
        {
            Mode = DroneMode.Crashed; ActiveTarget = null; Ctrl.Idle();
            _log(Severity.Emergency, $"墜落検知: {Body.CrashReason} → モーター停止");
        }

        if (Armed) { CheckFailsafes(dt, world); Guidance(dt); }

        // ---- 制御 ----
        if (Armed && Mode != DroneMode.Crashed)
        {
            double n = MathUtil.Rad(0.2);
            if (Body.OnGround && Mode == DroneMode.Hold && _holdPoint.Z >= -0.2) Ctrl.SpinArmed();
            else Ctrl.Update(dt, Est.Pos, Est.Vel, Body.Roll + _attNoise.Gauss(n), Body.Pitch + _attNoise.Gauss(n), Body.Yaw + _attNoise.Gauss(n),
                new Vec3(Body.RollRate, Body.PitchRate, Body.YawRate));
        }
        Body.Step(dt, world.Wind.Current, world);
    }

    private void Guidance(double dt)
    {
        var pos = Est.Pos;
        switch (Mode)
        {
            case DroneMode.Hold:
                ActiveTarget = null; Phase = "位置保持";
                Ctrl.SetPosition(_holdPoint, CruiseSpeed, _yawSp);
                break;

            case DroneMode.Takeoff:
                Phase = "上昇中"; ActiveTarget = _holdPoint;
                Ctrl.SetPosition(_holdPoint, CruiseSpeed, _yawSp);
                if (-pos.Z >= -_holdPoint.Z - 0.5)
                {
                    _log(Severity.Info, $"離陸完了(高度 {-pos.Z:F1}m)");
                    Mode = DroneMode.Hold;
                }
                break;

            case DroneMode.Mission:
                MissionGuidance(dt, pos);
                break;

            case DroneMode.Return:
                ReturnGuidance(pos);
                break;

            case DroneMode.Land:
                LandGuidance(dt, pos);
                break;
        }
    }

    private void BeginItem()
    {
        _wpHoldTime = 0; _legStart = Est.Pos;
        if (MissionIndex < Mission.Count)
            _log(Severity.Info, $"ミッション項目 {MissionIndex + 1}: {Mission[MissionIndex].Label}");
    }

    private void MissionGuidance(double dt, Vec3 pos)
    {
        if (MissionIndex >= Mission.Count) { _holdPoint = pos; SetMode(DroneMode.Hold, "ミッション完了"); return; }
        var it = Mission[MissionIndex];
        switch (it.Cmd)
        {
            case MavCmd.NavTakeoff:
                {
                    var tgt = new Vec3(Home.X, Home.Y, -it.Alt);
                    if (Body.OnGround || -pos.Z < it.Alt - 0.5) tgt = new Vec3(_legStart.X, _legStart.Y, -it.Alt);
                    Phase = "離陸"; ActiveTarget = tgt;
                    Ctrl.SetPosition(tgt, CruiseSpeed, _yawSp);
                    if (-pos.Z >= it.Alt - 0.5) Next();
                    break;
                }
            case MavCmd.NavWaypoint:
                {
                    var wp = new Vec3(it.N, it.E, -it.Alt);
                    ActiveTarget = wp;
                    FlyLeg(_legStart, wp, pos, CruiseSpeed);
                    if ((wp - pos).Length < AcceptRadius)
                    {
                        Phase = it.HoldS > 0 ? $"待機 {_wpHoldTime:F0}/{it.HoldS:F0}s" : "到達";
                        _wpHoldTime += dt;
                        if (_wpHoldTime >= it.HoldS) Next();
                    }
                    break;
                }
            case MavCmd.NavReturnToLaunch:
                Mode = DroneMode.Return; _rtlPhase = 0;
                _log(Severity.Info, "ミッション: RETURN_TO_LAUNCH");
                break;
            case MavCmd.NavLand:
                StartLand("ミッション: LAND");
                break;
            case MavCmd.DoJump:
                {
                    var done = _jumps.GetValueOrDefault(MissionIndex);
                    if (it.E < 0 || done < it.E)
                    {
                        _jumps[MissionIndex] = done + 1;
                        MissionIndex = Math.Clamp((int)it.N, 0, Mission.Count - 1);
                        BeginItem();
                    }
                    else Next();
                    break;
                }
        }
    }

    private void Next() { MissionIndex++; BeginItem(); }
    private readonly Dictionary<int, int> _jumps = [];

    /// <summary>クラウド(または機体上の推論)からの指令。「RTL」で帰還する。</summary>
    public void RemoteCommand(string action, string source)
    {
        if (action != "RTL") { _log(Severity.Warning, $"{source}からの警告を受信(自動対応なし)"); return; }
        if (!Armed || Mode is DroneMode.Return or DroneMode.Land) return;
        if (Body.OnGround) { Disarm($"{source}の指令: 地上のためディスアーム"); return; }
        FailsafeReason = $"{source}の異常検知";
        StartReturn($"{source}の指令(異常検知)→ RETURN");
    }

    /// <summary>
    /// 区間 a→b を直線追従。目標点は「区間上の最近点から前方 4m」に置き、横風で流されても線に戻る(L1/キャロット追従)。
    /// 速度は WP 手前で sqrt(2·a·距離) に落とし、行き過ぎを防ぐ。
    /// </summary>
    private void FlyLeg(Vec3 a, Vec3 b, Vec3 pos, double speed)
    {
        var ab = b - a; var len = ab.Length;
        Vec3 target = b;
        if (len > 1)
        {
            var dir = ab / len;
            var s = MathUtil.Clamp((pos - a).Dot(dir), 0, len);
            target = a + dir * Math.Min(len, s + Math.Max(4, speed / Ctrl.PosP + 1));
        }
        var dist = (b - pos).Length;
        var v = Math.Min(speed, Math.Sqrt(2 * 1.2 * dist) + 0.3);
        var to = b - pos;
        if (to.LengthXY > 3) _yawSp = Math.Atan2(to.Y, to.X);
        Phase = $"WP まで {dist:F0}m";
        Ctrl.SetPosition(target, v, _yawSp);
    }

    private void ReturnGuidance(Vec3 pos)
    {
        var homeXY = new Vec3(Home.X, Home.Y, 0);
        double rtlAlt = Math.Max(RtlAlt, -pos.Z);
        switch (_rtlPhase)
        {
            case 0: // 上昇(RTL_RETURN_ALT まで。既に高ければその高度のまま)
                Phase = $"RTL: 帰還高度 {rtlAlt:F0}m へ上昇";
                _holdPoint = new Vec3(pos.X, pos.Y, -rtlAlt);
                if ((pos - homeXY).LengthXY < 3) { _rtlPhase = 2; break; }
                Ctrl.SetPosition(_holdPoint, CruiseSpeed, _yawSp);
                ActiveTarget = new Vec3(Home.X, Home.Y, -rtlAlt);
                if (-pos.Z >= RtlAlt - 1 || -pos.Z >= rtlAlt - 1) { _rtlPhase = 1; _legStart = pos; }
                break;
            case 1: // ホーム上空へ
                {
                    var tgt = new Vec3(Home.X, Home.Y, _holdPoint.Z);
                    ActiveTarget = tgt;
                    FlyLeg(_legStart, tgt, pos, CruiseSpeed);
                    Phase = $"RTL: ホームへ {(tgt - pos).LengthXY:F0}m";
                    if ((tgt - pos).LengthXY < AcceptRadius) _rtlPhase = 2;
                    break;
                }
            case 2: // RTL_DESCEND_ALT まで降下
                {
                    var tgt = new Vec3(Home.X, Home.Y, -Math.Min(RtlDescendAlt, -pos.Z));
                    Phase = $"RTL: {RtlDescendAlt:F0}m まで降下"; ActiveTarget = tgt;
                    Ctrl.SetPosition(tgt, CruiseSpeed, _yawSp);
                    if (-pos.Z <= RtlDescendAlt + 0.5) { _landPoint = tgt; _landedTime = 0; Mode = DroneMode.Land; _log(Severity.Info, "RTL: 着陸開始"); }
                    break;
                }
        }
    }

    private void LandGuidance(double dt, Vec3 pos)
    {
        ActiveTarget = new Vec3(_landPoint.X, _landPoint.Y, 0);
        double alt = -pos.Z;
        var vz = alt > 8 ? LandSpeedHigh : LandSpeedLow;
        var exy = (_landPoint - pos).XY * Ctrl.PosP;
        // 推定が破綻していたら水平の位置保持はできない(風に流される)→ 水平速度 0 指令のみ
        if (Est.Health == EstimatorHealth.Failed) exy = Vec3.Zero;
        Ctrl.SetVelocity(new Vec3(exy.X, exy.Y, vz), _yawSp);
        Phase = $"着陸中 降下 {vz:F1}m/s";
        if (Body.OnGround)
        {
            _landedTime += dt;
            if (_landedTime > 1.0) Disarm("着陸検知 → Disarmed");
        }
    }

    private void CheckFailsafes(double dt, World world)
    {
        if (Mode == DroneMode.Crashed) return;
        bool airborne = !Body.OnGround;

        // --- RC 信号喪失(COM_RC_LOSS_T 経過で NAV_RCL_ACT: Return) ---
        _rcLostTime = RcLinkLost ? _rcLostTime + dt : 0;
        if (_rcLostTime > RcLossTimeout && _rcLostTime - dt <= RcLossTimeout)
        {
            if (!airborne) { Disarm("Failsafe: RC 信号喪失(地上)→ Disarm"); return; }
            Trigger(2, "RC 信号喪失");
        }

        // --- バッテリー(残量 %) ---
        var rem = Battery.Remaining;
        if (rem < BatEmergency) Trigger(3, $"バッテリー緊急 {rem:P0}");
        else if (rem < BatCrit) Trigger(2, $"バッテリー危険 {rem:P0}");
        else if (rem < BatLow && !_batWarned) { _batWarned = true; _log(Severity.Warning, $"バッテリー低下 {rem:P0}(BAT_LOW_THR)"); }

        // --- GPS / 推定器 ---
        var gpsOk = Gps.Condition != GpsCondition.Lost;
        if (!gpsOk && !_gpsLostWarned) { _gpsLostWarned = true; _log(Severity.Critical, "GPS 信号喪失: IMU のみで推測航法(位置の不確かさが増大)"); }
        if (gpsOk) _gpsLostWarned = false;
        if (Gps.Condition == GpsCondition.Degraded && !_gpsWarned) { _gpsWarned = true; _log(Severity.Warning, "GPS 精度低下(EPH 増大・マルチパス)"); }
        if (Gps.Condition == GpsCondition.Normal) _gpsWarned = false;
        if (Est.Health == EstimatorHealth.Failed && airborne) Trigger(3, $"位置推定破綻(水平σ {Est.HorizPosStd:F1}m)");

        // --- ジオフェンス ---
        if (world.Fence.Breached(Body.Pos, Home))
        {
            if (!_fenceWarned) { _fenceWarned = true; Trigger(2, "ジオフェンス逸脱"); }
        }
        else _fenceWarned = false;
    }

    /// <summary>フェイルセーフ発動。複数同時なら最も重い動作を採用し、軽い動作へは戻さない(PX4 と同じ方針)。</summary>
    private void Trigger(int level, string why)
    {
        if (level <= _fsLevel) return;
        _fsLevel = level; FailsafeReason = why;
        if (level == 2)
        {
            _log(Severity.Critical, $"Failsafe: {why} → RETURN");
            StartReturn($"Failsafe({why})");
        }
        else if (level == 3)
        {
            _log(Severity.Emergency, $"Failsafe: {why} → LAND");
            if (Mode != DroneMode.Land) StartLand($"Failsafe({why})");
        }
    }

    /// <summary>MAVLink HEARTBEAT の custom_mode(PX4 の main_mode&lt;&lt;16 | sub_mode&lt;&lt;24)。</summary>
    public uint Px4CustomMode => Mode switch
    {
        DroneMode.Takeoff => (4u << 16) | (2u << 24),
        DroneMode.Hold => (4u << 16) | (3u << 24),
        DroneMode.Mission => (4u << 16) | (4u << 24),
        DroneMode.Return => (4u << 16) | (5u << 24),
        DroneMode.Land => (4u << 16) | (6u << 24),
        _ => (4u << 16) | (1u << 24),
    };
}

namespace AutoSim.Core;

/// <summary>グラフ用の時系列(20Hz で記録・直近 N 点を保持)。</summary>
public sealed class Series(string name, int capacity = 1600)
{
    public string Name { get; } = name;
    private readonly double[] _t = new double[capacity], _v = new double[capacity];
    private int _head, _count;
    public int Count => _count;
    public void Add(double t, double v) { _t[_head] = t; _v[_head] = v; _head = (_head + 1) % _t.Length; if (_count < _t.Length) _count++; }
    public (double t, double v) this[int i] { get { var k = (_head - _count + i + _t.Length) % _t.Length; return (_t[k], _v[k]); } }
    public void Clear() { _head = _count = 0; }
}

/// <summary>ドローンの空撮で見つけ、ローバーへ送った障害物の記録。</summary>
public sealed record SharedDetection(double Time, Obstacle Obstacle, double OffN, double OffE, bool Delivered);

/// <summary>
/// シミュレーション全体(固定刻み 400Hz)。
/// 世界・2 機体・協調(ドローン→ローバーの障害物共有)・MAVLink テレメトリ生成・記録を受け持つ。
/// </summary>
public sealed class Simulation
{
    public const double Dt = 0.0025;
    public World World { get; private set; }
    public DroneAutopilot Drone { get; private set; }
    public RoverAutopilot Rover { get; private set; }
    public GeoRef Geo { get; } = new(35.9000, 139.9000, 20); // 架空の演習場(関東平野の内陸を想定)
    public double Time { get; private set; }
    public List<SimEvent> Events { get; } = [];
    public List<MavFrame> Frames { get; } = [];
    public int FrameTotal { get; private set; }
    public long FrameBytes { get; private set; }
    public Scenario Scenario { get; private set; }
    public bool CoopEnabled { get; set; }
    /// <summary>ドローン下向きカメラの画角(対角ではなく円錐の全角)。</summary>
    public double CameraFovDeg { get; set; } = 70;
    public List<SharedDetection> Shared { get; } = [];
    public double CoopLatency { get; set; } = 0.3;
    public List<Vec3> DroneTrail { get; } = [];
    public List<Vec3> RoverTrail { get; } = [];
    public Dictionary<string, Series> Hist { get; } = [];
    public event Action<SimEvent>? EventLogged;
    public DroneHealth DroneHealth { get; private set; } = null!;
    public RoverHealth RoverHealth { get; private set; } = null!;
    public AwsCloud Aws { get; private set; } = null!;
    /// <summary>シナリオ⑥の自動進行(学習 → 配備 → 故障注入)を行うか。false なら AWS タブのボタンで手動操作。</summary>
    public bool AwsAutoProgress { get; set; } = true;
    /// <summary>開始要求(GPS 収束前なら収束を待ってからシナリオの自動操作を実行する)。</summary>
    public bool StartPending { get; private set; }
    public bool Started { get; private set; }
    public void RequestStart() { if (!Started) StartPending = true; }

    private readonly MavlinkTx _txDrone = new(1, 1), _txRover = new(2, 1);
    private readonly Dictionary<string, double> _timers = [];
    private double _acc, _histTimer, _trailTimer, _coopTimer;
    private readonly HashSet<Obstacle> _seenByDrone = [];
    private readonly Noise _coopNoise = new(77);
    public int Seed { get; }

    public static readonly string[] HistNames =
    [
        "drone.alt", "drone.alt_est", "drone.alt_sp", "drone.roll", "drone.roll_sp", "drone.pitch", "drone.pitch_sp",
        "drone.speed", "drone.vel_sp", "drone.est_err", "drone.est_std", "drone.batt", "drone.thr",
        "rover.speed", "rover.speed_sp", "rover.xte", "rover.steer", "rover.batt", "rover.curv",
        "drone.vibe_x", "drone.vibe_y", "drone.vibe_z", "drone.mtemp_max", "drone.rpm_spread",
        "rover.vibe_z", "rover.mtemp", "aws.drone.score", "aws.drone.thr", "aws.rover.score", "aws.rover.thr",
    ];

    public Simulation(Scenario scenario, int seed = 1)
    {
        Seed = seed;
        foreach (var n in HistNames) Hist[n] = new Series(n);
        Scenario = scenario;
        World = new World(seed);
        Drone = new DroneAutopilot(seed, (s, m) => Log(DroneAutopilot.Name, s, m));
        Rover = new RoverAutopilot(seed, World.HalfSize, (s, m) => Log(RoverAutopilot.Name, s, m));
        Load(scenario);
    }

    public void Load(Scenario sc)
    {
        Scenario = sc;
        World = new World(Seed);
        Drone = new DroneAutopilot(Seed, (s, m) => Log(DroneAutopilot.Name, s, m));
        Rover = new RoverAutopilot(Seed, World.HalfSize, (s, m) => Log(RoverAutopilot.Name, s, m));
        DroneHealth = new DroneHealth(Seed + 300);
        RoverHealth = new RoverHealth(Seed + 301);
        Aws = new AwsCloud(Seed, (who, s, m) => Log(who, s, m))
        {
            FaultTruth = t => t.Vehicle == "drone"
                ? DroneHealth.PropDamage.Any(x => x > 0.15) || DroneHealth.BearingWear.Any(x => x > 0.3)
                : RoverHealth.WheelBearingDamage > 0.3 || RoverHealth.CoolingBlocked > 0.5,
            CommandHandler = (t, action) =>
            {
                var src = Aws!.Location == InferenceLocation.Edge ? "機体上の推論(Greengrass)" : "クラウド(SageMaker)";
                if (t.Vehicle == "drone") Drone.RemoteCommand(action, src); else Rover.RemoteCommand(action, src);
            },
        };
        Time = 0; _acc = 0; Events.Clear(); Frames.Clear(); FrameTotal = 0; FrameBytes = 0;
        Shared.Clear(); _seenByDrone.Clear(); DroneTrail.Clear(); RoverTrail.Clear(); _timers.Clear();
        foreach (var s in Hist.Values) s.Clear();
        CoopEnabled = false; StartPending = Started = false;
        sc.Setup(this);
        Log("システム", Severity.Notice, $"シナリオ「{sc.Title}」を読み込みました");
    }

    public void Log(string who, Severity s, string text)
    {
        var e = new SimEvent(Time, who, s, text);
        Events.Add(e);
        if (Events.Count > 2000) Events.RemoveRange(0, 500);
        EventLogged?.Invoke(e);
        if (who is DroneAutopilot.Name or RoverAutopilot.Name)
        {
            var tx = who == DroneAutopilot.Name ? _txDrone : _txRover;
            Emit(tx.Send(Time, Mavlink.StatusText, new() { ["severity"] = (byte)s, ["text"] = Truncate(text, 50) }));
        }
    }

    private static string Truncate(string s, int bytes)
    {
        // STATUSTEXT の text は 50 バイト(UTF-8)。日本語は 1 文字 3 バイトなので途中で切る
        var b = System.Text.Encoding.UTF8.GetBytes(s);
        if (b.Length <= bytes) return s;
        int n = s.Length;
        while (n > 0 && System.Text.Encoding.UTF8.GetByteCount(s.AsSpan(0, n)) > bytes) n--;
        return s[..n];
    }

    /// <summary>実時間 seconds 分だけ進める(固定刻みで積分)。</summary>
    public void Advance(double seconds)
    {
        _acc += Math.Min(seconds, 0.5);
        while (_acc >= Dt) { Step(); _acc -= Dt; }
    }

    public void Step()
    {
        Time += Dt;
        World.Wind.Update(Dt);
        Drone.Step(Time, Dt, World);
        Rover.Step(Time, Dt, World);
        for (int i = 0; i < 4; i++) Drone.Body.ThrustFactor[i] = DroneHealth.ThrustFactor(i);
        Drone.Battery.ResistanceFactor = 1 + DroneHealth.BatteryAging;
        DroneHealth.Update(Dt, Drone.Body, Drone.Battery, World.Wind.Gust, Drone.Armed);
        // 振動が大きいと IMU の加速度に雑音が乗り、位置推定が悪化する(実機でも振動対策が重要な理由)
        Drone.Imu.NoiseSigma = 0.25 + 0.02 * Math.Max(DroneHealth.Vibe.X, DroneHealth.Vibe.Y);
        RoverHealth.Update(Dt, Rover.Body);
        Aws.Step(Time, Dt, this);
        if (StartPending && Time > 1.5)
        {
            StartPending = false; Started = true;
            Scenario.AutoStart?.Invoke(this);
        }
        if (Started) Scenario.Tick?.Invoke(this);
        if (CoopEnabled) Cooperate(Dt);
        Telemetry();
        Record();
    }

    // ================= 協調: ドローンの空撮で障害物を見つけてローバーへ共有 =================
    private void Cooperate(double dt)
    {
        _coopTimer += dt;
        if (_coopTimer < 0.2) return;
        _coopTimer = 0;
        var b = Drone.Body;
        if (!b.OnGround && b.AltitudeUp > 5)
        {
            var radius = b.AltitudeUp * Math.Tan(MathUtil.Rad(CameraFovDeg / 2));
            foreach (var o in World.Obstacles)
            {
                if (_seenByDrone.Contains(o) || o.Distance(b.Pos.X, b.Pos.Y) > radius) continue;
                _seenByDrone.Add(o);
                // 空撮画像の位置はドローン自身の推定位置誤差と画像処理誤差を含む
                var est = Drone.Est.Pos - b.Pos;
                double offN = est.X + _coopNoise.Gauss(0.3), offE = est.Y + _coopNoise.Gauss(0.3);
                Shared.Add(new SharedDetection(Time, o, offN, offE, false));
                Log(DroneAutopilot.Name, Severity.Notice, $"上空カメラで「{o.Name}」を検出 → ローバーへ送信");
            }
        }
        for (int i = 0; i < Shared.Count; i++)
        {
            var s = Shared[i];
            if (s.Delivered || Time - s.Time < CoopLatency) continue;
            Shared[i] = s with { Delivered = true };
            var changed = Rover.ReceiveObstacle(s.Obstacle, s.OffN, s.OffE);
            if (changed && Rover.Mode is RoverMode.Auto or RoverMode.Rtl && Rover.Map.PathBlocked(Rover.Path, Rover.PathIndex, Rover.Est.Pos))
                Rover.Replan($"ドローンから「{s.Obstacle.Name}」の情報を受信");
        }
    }

    // ================= MAVLink テレメトリ(実機の既定ストリームに近い周期) =================
    private bool Due(string key, double hz)
    {
        _timers.TryGetValue(key, out var last);
        if (Time - last < 1.0 / hz - 1e-9) return false;
        _timers[key] = Time;
        return true;
    }

    private void Emit(MavFrame f)
    {
        Frames.Add(f); FrameTotal++; FrameBytes += f.Bytes.Length;
        if (Frames.Count > 800) Frames.RemoveRange(0, 200);
    }

    private void Telemetry()
    {
        var d = Drone; var b = d.Body; var r = Rover; var rb = r.Body;
        uint ms = (uint)(Time * 1000);
        if (Due("d.hb", 1))
        {
            byte bm = (byte)(1 | (d.Armed ? 128 : 0) | (d.Mode is DroneMode.Mission or DroneMode.Return or DroneMode.Land or DroneMode.Takeoff ? 4 : 0) | 16 | 8);
            byte st = (byte)(d.Mode == DroneMode.Crashed ? 6 : d.FailsafeReason != "" ? 5 : d.Armed ? 4 : 3);
            Emit(_txDrone.Send(Time, Mavlink.Heartbeat, new() { ["custom_mode"] = d.Px4CustomMode, ["type"] = (byte)2, ["autopilot"] = (byte)12, ["base_mode"] = bm, ["system_status"] = st, ["mavlink_version"] = (byte)3 }));
        }
        if (Due("r.hb", 1))
        {
            byte bm = (byte)(1 | (r.Armed ? 128 : 0) | (r.Mode is RoverMode.Auto or RoverMode.Rtl ? 4 : 0));
            byte st = (byte)(r.Mode == RoverMode.Crashed ? 6 : r.FailsafeReason != "" ? 5 : r.Armed ? 4 : 3);
            Emit(_txRover.Send(Time, Mavlink.Heartbeat, new() { ["custom_mode"] = r.ArduCustomMode, ["type"] = (byte)10, ["autopilot"] = (byte)3, ["base_mode"] = bm, ["system_status"] = st, ["mavlink_version"] = (byte)3 }));
        }
        if (Due("d.att", 10))
            Emit(_txDrone.Send(Time, Mavlink.Attitude, new() { ["time_boot_ms"] = ms, ["roll"] = b.Roll, ["pitch"] = b.Pitch, ["yaw"] = b.Yaw, ["rollspeed"] = b.RollRate, ["pitchspeed"] = b.PitchRate, ["yawspeed"] = b.YawRate }));
        if (Due("d.pos", 5)) Emit(GlobalPos(_txDrone, ms, d.Est.Pos, d.Est.Vel, b.Yaw));
        if (Due("r.pos", 5)) Emit(GlobalPos(_txRover, ms, r.Est.Pos, rb.Vel, rb.Heading));
        if (Due("d.sys", 1)) Emit(SysStat(_txDrone, d.Battery, d.Est.Health));
        if (Due("r.sys", 1)) Emit(SysStat(_txRover, r.Battery, r.Est.Health));
        if (Due("d.gps", 2) && d.Gps.Latest is { } gf) Emit(GpsRaw(_txDrone, gf));
        if (Due("r.gps", 2) && r.Gps.Latest is { } rf) Emit(GpsRaw(_txRover, rf));
        if (Due("d.hud", 4))
            Emit(_txDrone.Send(Time, Mavlink.VfrHud, new() { ["airspeed"] = (b.Vel - World.Wind.Current).Length, ["groundspeed"] = b.Vel.LengthXY, ["alt"] = Geo.Alt0 + b.AltitudeUp, ["climb"] = -b.Vel.Z, ["heading"] = (short)MathUtil.Deg(MathUtil.Wrap2Pi(b.Yaw)), ["throttle"] = (ushort)Math.Round(d.Ctrl.Collective * 100) }));
        if (Due("r.servo", 4))
            Emit(_txRover.Send(Time, Mavlink.ServoOutputRaw, new() { ["time_usec"] = (uint)(Time * 1e6), ["servo1_raw"] = (ushort)rb.SteerPwm, ["servo3_raw"] = (ushort)rb.ThrottlePwm, ["port"] = (byte)0 }));
        if (Due("d.servo", 2))
            Emit(_txDrone.Send(Time, Mavlink.ServoOutputRaw, new() { ["time_usec"] = (uint)(Time * 1e6), ["servo1_raw"] = Pwm(b.MotorOut[0], d.Armed), ["servo2_raw"] = Pwm(b.MotorOut[1], d.Armed), ["servo3_raw"] = Pwm(b.MotorOut[2], d.Armed), ["servo4_raw"] = Pwm(b.MotorOut[3], d.Armed), ["port"] = (byte)0 }));
        if (Due("d.mis", 1) && d.Mode == DroneMode.Mission)
            Emit(_txDrone.Send(Time, Mavlink.MissionCurrent, new() { ["seq"] = (ushort)d.MissionIndex }));
        if (Due("d.vib", 2))
        {
            var vh = DroneHealth;
            Emit(_txDrone.Send(Time, Mavlink.Vibration, new() { ["time_usec"] = (ulong)(Time * 1e6), ["vibration_x"] = vh.Vibe.X, ["vibration_y"] = vh.Vibe.Y, ["vibration_z"] = vh.Vibe.Z, ["clipping_0"] = vh.Clip[0], ["clipping_1"] = vh.Clip[1], ["clipping_2"] = vh.Clip[2] }));
            var rv = RoverHealth.Vibe;
            Emit(_txRover.Send(Time, Mavlink.Vibration, new() { ["time_usec"] = (ulong)(Time * 1e6), ["vibration_x"] = rv.X, ["vibration_y"] = rv.Y, ["vibration_z"] = rv.Z }));
        }
        if (Due("d.esc", 2))
        {
            var eh = DroneHealth;
            Emit(_txDrone.Send(Time, Mavlink.EscTelemetry1To4, new()
            {
                ["voltage"] = eh.EscVoltage.Select(v => (ushort)Math.Round(v * 100)).ToArray(),
                ["current"] = eh.Current.Select(v => (ushort)Math.Round(v * 100)).ToArray(),
                ["totalcurrent"] = Enumerable.Repeat((ushort)Math.Round(d.Battery.ConsumedMah / 4), 4).ToArray(),
                ["rpm"] = eh.Rpm.Select(v => (ushort)Math.Min(65535, Math.Round(v))).ToArray(),
                ["count"] = Enumerable.Repeat((ushort)(FrameTotal & 0xFFFF), 4).ToArray(),
                ["temperature"] = eh.TempC.Select(v => (byte)Math.Clamp(Math.Round(v), 0, 255)).ToArray(),
            }));
        }
        if (Due("r.obs", 2) && r.Lidar.Scan.Length == 72)
        {
            // OBSTACLE_DISTANCE は機首基準・時計回りで 72 本(5°刻み)。未検出は max_distance+1(cm)
            var dist = new ushort[72];
            for (int i = 0; i < 72; i++)
            {
                var h = r.Lidar.Scan[(i + 36) % 72];
                dist[i] = h.Hit ? (ushort)Math.Round(h.Range * 100) : (ushort)1201;
            }
            Emit(_txRover.Send(Time, Mavlink.ObstacleDistance, new() { ["time_usec"] = (ulong)(Time * 1e6), ["distances"] = dist, ["min_distance"] = (ushort)5, ["max_distance"] = (ushort)1200, ["sensor_type"] = (byte)0, ["increment"] = (byte)5 }));
        }
    }

    private static ushort Pwm(double u, bool armed) => (ushort)(armed ? 1000 + Math.Round(1000 * MathUtil.Clamp(u, 0, 1)) : 900);

    private MavFrame GlobalPos(MavlinkTx tx, uint ms, Vec3 p, Vec3 v, double hdg)
    {
        var (lat, lon) = Geo.ToLatLon(p.X, p.Y);
        return tx.Send(Time, Mavlink.GlobalPositionInt, new()
        {
            ["time_boot_ms"] = ms, ["lat"] = (int)Math.Round(lat * 1e7), ["lon"] = (int)Math.Round(lon * 1e7),
            ["alt"] = (int)Math.Round((Geo.Alt0 - p.Z) * 1000), ["relative_alt"] = (int)Math.Round(-p.Z * 1000),
            ["vx"] = (short)Math.Round(v.X * 100), ["vy"] = (short)Math.Round(v.Y * 100), ["vz"] = (short)Math.Round(v.Z * 100),
            ["hdg"] = (ushort)Math.Round(MathUtil.Deg(MathUtil.Wrap2Pi(hdg)) * 100) % 36000,
        });
    }

    private MavFrame SysStat(MavlinkTx tx, Battery bat, EstimatorHealth h)
    {
        // センサービット: 3D_GYRO(1) 3D_ACCEL(2) 3D_MAG(4) ABS_PRESSURE(8) GPS(32) …
        uint present = 1 | 2 | 4 | 8 | 32, health = present;
        if (h == EstimatorHealth.Failed) health &= ~32u;
        return tx.Send(Time, Mavlink.SysStatus, new()
        {
            ["onboard_control_sensors_present"] = present, ["onboard_control_sensors_enabled"] = present, ["onboard_control_sensors_health"] = health,
            ["load"] = (ushort)420, ["voltage_battery"] = (ushort)Math.Round(bat.Voltage * 1000), ["current_battery"] = (short)Math.Round(bat.Current * 100),
            ["battery_remaining"] = (sbyte)Math.Round(bat.Remaining * 100),
        });
    }

    private MavFrame GpsRaw(MavlinkTx tx, GpsFix f)
    {
        var (lat, lon) = Geo.ToLatLon(f.Pos.X, f.Pos.Y);
        var cog = MathUtil.Deg(MathUtil.Wrap2Pi(Math.Atan2(f.Vel.Y, f.Vel.X)));
        return tx.Send(Time, Mavlink.GpsRawInt, new()
        {
            ["time_usec"] = (ulong)(f.TimeS * 1e6), ["lat"] = f.FixType >= 3 ? (int)Math.Round(lat * 1e7) : 0, ["lon"] = f.FixType >= 3 ? (int)Math.Round(lon * 1e7) : 0,
            ["alt"] = (int)Math.Round((Geo.Alt0 - f.Pos.Z) * 1000), ["eph"] = (ushort)Math.Min(65535, Math.Round(f.Eph * 100)), ["epv"] = (ushort)Math.Min(65535, Math.Round(f.Epv * 100)),
            ["vel"] = (ushort)Math.Round(f.Vel.LengthXY * 100), ["cog"] = (ushort)(Math.Round(cog * 100) % 36000),
            ["fix_type"] = (byte)f.FixType, ["satellites_visible"] = (byte)f.Satellites,
        });
    }

    // ================= 記録 =================
    private void Record()
    {
        _histTimer += Dt;
        if (_histTimer >= 0.05 - 1e-9)
        {
            _histTimer = 0;
            var d = Drone; var b = d.Body; var c = d.Ctrl; var r = Rover;
            H("drone.alt", b.AltitudeUp); H("drone.alt_est", -d.Est.Pos.Z);
            H("drone.alt_sp", d.Armed ? (c.PositionMode ? -c.PosSp.Z : -d.Est.Pos.Z) : 0);
            H("drone.roll", MathUtil.Deg(b.Roll)); H("drone.roll_sp", d.Armed ? MathUtil.Deg(c.RollSp) : 0);
            H("drone.pitch", MathUtil.Deg(b.Pitch)); H("drone.pitch_sp", d.Armed ? MathUtil.Deg(c.PitchSp) : 0);
            H("drone.speed", b.Vel.LengthXY); H("drone.vel_sp", d.Armed ? c.VelSp.LengthXY : 0);
            H("drone.est_err", (d.Est.Pos - b.Pos).LengthXY); H("drone.est_std", d.Est.HorizPosStd);
            H("drone.batt", d.Battery.Remaining * 100); H("drone.thr", d.Armed ? c.Collective * 100 : 0);
            H("rover.speed", r.Body.Speed); H("rover.speed_sp", r.SpeedSp); H("rover.xte", r.CrossTrack);
            H("rover.steer", MathUtil.Deg(r.Body.Steer)); H("rover.batt", r.Battery.Remaining * 100); H("rover.curv", r.Curvature);
            var dh = DroneHealth; var rh = RoverHealth;
            H("drone.vibe_x", dh.Vibe.X); H("drone.vibe_y", dh.Vibe.Y); H("drone.vibe_z", dh.Vibe.Z);
            H("drone.mtemp_max", dh.TempC.Max()); H("drone.rpm_spread", dh.RpmSpread * 100);
            H("rover.vibe_z", rh.Vibe.Z); H("rover.mtemp", rh.MotorTempC);
            HScore("aws.drone", Aws.Drone); HScore("aws.rover", Aws.Rover);
        }
        _trailTimer += Dt;
        if (_trailTimer >= 0.25)
        {
            _trailTimer = 0;
            if (!Drone.Body.OnGround) AddTrail(DroneTrail, Drone.Body.Pos);
            if (Math.Abs(Rover.Body.Speed) > 0.05) AddTrail(RoverTrail, Rover.Body.Pos);
        }
    }
    private void H(string k, double v) => Hist[k].Add(Time, v);
    private void HScore(string k, ThingState t)
    {
        var m = Aws.Location == InferenceLocation.Edge ? t.Edge?.Model : t.Endpoint?.Model;
        if (m is null || double.IsNaN(t.LastScore) || Time - t.LastScoreTime > 2.5) return;
        H(k + ".score", t.LastScore); H(k + ".thr", m.Forest.Threshold);
    }
    private static void AddTrail(List<Vec3> l, Vec3 p) { l.Add(p); if (l.Count > 3000) l.RemoveRange(0, 500); }
}

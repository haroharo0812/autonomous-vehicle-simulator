namespace AutoSim.Core;

public enum GpsCondition { Normal, Degraded, Lost }

public readonly record struct GpsFix(double TimeS, Vec3 Pos, Vec3 Vel, int Satellites, double Eph, double Epv, int FixType);

/// <summary>
/// GNSS 受信機モデル(10Hz)。誤差 = ゆっくり変化するバイアス(1 次 Gauss-Markov) + 白色雑音。
/// 「精度低下」はビル谷間・樹木下を想定し、衛星数減少・EPH 増大・マルチパスによる突発ジャンプを起こす。
/// </summary>
public sealed class GpsSensor
{
    private readonly Noise _n;
    private Vec3 _bias;
    private double _timer;
    public GpsCondition Condition { get; set; } = GpsCondition.Normal;
    public double RateHz { get; set; } = 10;
    public GpsFix? Latest { get; private set; }
    public int Jumps { get; private set; }
    /// <summary>RTK 測位(固定解)。地上ロボットで一般的な cm 級測位。MAVLink の fix_type は 6(RTK_FIXED)。</summary>
    public bool Rtk { get; set; }
    public GpsSensor(int seed) => _n = new Noise(seed);

    /// <summary>新しい測位が出たら返す。</summary>
    public GpsFix? Update(double t, double dt, Vec3 truePos, Vec3 trueVel)
    {
        _timer += dt;
        if (_timer < 1.0 / RateHz) return null;
        _timer -= 1.0 / RateHz;
        if (Condition == GpsCondition.Lost)
        {
            Latest = new GpsFix(t, truePos, Vec3.Zero, 0, 99, 99, 0);
            return Latest;
        }
        bool deg = Condition == GpsCondition.Degraded;
        double eph = deg ? 4.5 : Rtk ? 0.05 : 0.8, epv = deg ? 7 : Rtk ? 0.08 : 1.4;
        int sats = deg ? 5 : 14 + (int)Math.Round(_n.Gauss(1));
        double tau = 30, step = 1.0 / RateHz;
        var k = Math.Sqrt(2 * step / tau);
        _bias = _bias * (1 - step / tau) + new Vec3(_n.Gauss(k * eph * 0.6), _n.Gauss(k * eph * 0.6), _n.Gauss(k * epv * 0.6));
        var white = new Vec3(_n.Gauss(eph * 0.3), _n.Gauss(eph * 0.3), _n.Gauss(epv * 0.3));
        var pos = truePos + _bias + white;
        if (deg && _n.Uniform(0, 1) < 0.02)
        {
            // マルチパスによる突発的な位置ジャンプ(EKF のイノベーションゲートで棄却されるべき値)
            Jumps++;
            var a = _n.Uniform(0, 2 * Math.PI);
            pos += new Vec3(Math.Cos(a) * 15, Math.Sin(a) * 15, 0);
        }
        var vel = trueVel + new Vec3(_n.Gauss(deg ? 0.5 : 0.1), _n.Gauss(deg ? 0.5 : 0.1), _n.Gauss(deg ? 0.6 : 0.15));
        Latest = new GpsFix(t, pos, vel, sats, eph, epv, deg ? 3 : Rtk ? 6 : 3);
        return Latest;
    }
}

/// <summary>気圧高度計(20Hz)。雑音 σ0.25m + 緩やかなドリフト。</summary>
public sealed class BaroSensor
{
    private readonly Noise _n;
    private double _timer, _drift;
    public double? Latest { get; private set; }
    public BaroSensor(int seed) => _n = new Noise(seed);
    public double? Update(double dt, double trueAltUp)
    {
        _timer += dt;
        if (_timer < 0.05) return null;
        _timer -= 0.05;
        _drift += _n.Gauss(0.003);
        Latest = trueAltUp + _drift + _n.Gauss(0.25);
        return Latest;
    }
}

/// <summary>IMU の加速度(NED に回した値)。白色雑音 + ランダムウォークするバイアス。</summary>
public sealed class ImuSensor
{
    private readonly Noise _n;
    private Vec3 _bias;
    public double NoiseSigma { get; set; } = 0.25;
    public Vec3 Bias => _bias;
    public ImuSensor(int seed)
    {
        _n = new Noise(seed);
        _bias = new Vec3(_n.Gauss(0.06), _n.Gauss(0.06), _n.Gauss(0.04));
    }
    public Vec3 Measure(Vec3 trueAccNed, double dt)
    {
        _bias += new Vec3(_n.Gauss(0.002 * Math.Sqrt(dt)), _n.Gauss(0.002 * Math.Sqrt(dt)), _n.Gauss(0.002 * Math.Sqrt(dt)));
        return trueAccNed + _bias + new Vec3(_n.Gauss(NoiseSigma), _n.Gauss(NoiseSigma), _n.Gauss(NoiseSigma));
    }
}

public readonly record struct LidarHit(double Bearing, double Range, bool Hit);

/// <summary>
/// 2D LiDAR(水平 360°・5° 刻み 72 本・最大 12m・10Hz)。距離に ±2cm の雑音。
/// 小型ローバーで一般的な 2D スキャナ(RPLIDAR 等)を想定した仕様。
/// </summary>
public sealed class Lidar2D
{
    private readonly Noise _n;
    private double _timer;
    public int Beams { get; set; } = 72;
    public double MaxRange { get; set; } = 12;
    public double RateHz { get; set; } = 10;
    public bool Failed { get; set; }
    public LidarHit[] Scan { get; private set; } = [];
    public Lidar2D(int seed) => _n = new Noise(seed);

    public bool Update(double dt, World world, double n, double e, double heading)
    {
        _timer += dt;
        if (_timer < 1.0 / RateHz) return false;
        _timer -= 1.0 / RateHz;
        if (Failed) { Scan = []; return true; }
        var s = new LidarHit[Beams];
        for (int i = 0; i < Beams; i++)
        {
            var rel = -Math.PI + 2 * Math.PI * i / Beams;
            var (d, hit) = world.Raycast(n, e, heading + rel, MaxRange);
            s[i] = hit is null ? new(rel, MaxRange, false) : new(rel, Math.Max(0.05, d + _n.Gauss(0.02)), true);
        }
        Scan = s;
        return true;
    }
}

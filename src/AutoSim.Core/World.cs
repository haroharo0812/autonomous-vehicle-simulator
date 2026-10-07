namespace AutoSim.Core;

public enum ObstacleShape { Circle, Box }

/// <summary>地上の障害物(円柱 or 直方体)。座標は NED の北(N)・東(E)。</summary>
public sealed class Obstacle
{
    public required string Name { get; init; }
    public ObstacleShape Shape { get; init; }
    public double N { get; init; }
    public double E { get; init; }
    /// <summary>Circle は半径、Box は北方向の半幅。</summary>
    public double R { get; init; }
    /// <summary>Box の東方向の半幅。</summary>
    public double HalfE { get; init; }
    public double Height { get; init; } = 3;
    /// <summary>ローバーが走行前から地図として知っているか(既知障害物)。</summary>
    public bool PreKnown { get; init; }

    /// <summary>点(n,e)から障害物表面までの水平距離(内部なら負)。</summary>
    public double Distance(double n, double e)
    {
        if (Shape == ObstacleShape.Circle) return Math.Sqrt((n - N) * (n - N) + (e - E) * (e - E)) - R;
        double dn = Math.Abs(n - N) - R, de = Math.Abs(e - E) - HalfE;
        double outside = Math.Sqrt(Math.Max(dn, 0) * Math.Max(dn, 0) + Math.Max(de, 0) * Math.Max(de, 0));
        return outside + Math.Min(Math.Max(dn, de), 0);
    }

    /// <summary>2D レイキャスト。原点(n,e)・方位 bearing(北=0, 時計回り)で当たる距離。当たらなければ NaN。</summary>
    public double Ray(double n, double e, double bearing, double maxRange)
    {
        double dn = Math.Cos(bearing), de = Math.Sin(bearing);
        if (Shape == ObstacleShape.Circle)
        {
            double fn = n - N, fe = e - E;
            double b = fn * dn + fe * de, c = fn * fn + fe * fe - R * R;
            double disc = b * b - c;
            if (disc < 0) return double.NaN;
            double t = -b - Math.Sqrt(disc);
            if (t < 0) t = -b + Math.Sqrt(disc);
            return t >= 0 && t <= maxRange ? t : double.NaN;
        }
        // スラブ法
        double tmin = 0, tmax = maxRange;
        if (!Slab(n, dn, N - R, N + R, ref tmin, ref tmax)) return double.NaN;
        if (!Slab(e, de, E - HalfE, E + HalfE, ref tmin, ref tmax)) return double.NaN;
        return tmin;
    }

    private static bool Slab(double o, double d, double lo, double hi, ref double tmin, ref double tmax)
    {
        if (Math.Abs(d) < 1e-12) return o >= lo && o <= hi;
        double t1 = (lo - o) / d, t2 = (hi - o) / d;
        if (t1 > t2) (t1, t2) = (t2, t1);
        tmin = Math.Max(tmin, t1); tmax = Math.Min(tmax, t2);
        return tmin <= tmax;
    }
}

/// <summary>
/// 風モデル: 平均風 + 突風(一次遅れでフィルタした白色雑音。Dryden 乱流モデルを簡略化した形)。
/// 風向は気象と同じ「吹いてくる方向」(西風 = 270°)。
/// </summary>
public sealed class WindModel
{
    private readonly Noise _noise;
    private Vec3 _gust;
    public double SpeedMs { get; set; }
    public double FromDeg { get; set; } = 270;
    public bool Gusty { get; set; }
    public Vec3 Current { get; private set; }
    /// <summary>突風成分(平均風からのずれ)。</summary>
    public Vec3 Gust => _gust;
    public WindModel(int seed) => _noise = new Noise(seed);

    public void Update(double dt)
    {
        // 吹いてくる方向の逆向きに流れる
        var to = MathUtil.Rad(FromDeg + 180);
        var mean = new Vec3(Math.Cos(to) * SpeedMs, Math.Sin(to) * SpeedMs, 0);
        if (Gusty && SpeedMs > 0)
        {
            double sigma = 0.35 * SpeedMs, tau = 2.0;
            var k = Math.Sqrt(2 * dt / tau) * sigma;
            _gust = _gust * (1 - dt / tau) + new Vec3(_noise.Gauss(k), _noise.Gauss(k), _noise.Gauss(k * 0.3));
        }
        else _gust = _gust * (1 - dt);
        Current = mean + _gust;
    }
}

/// <summary>円形ジオフェンス(ホーム中心の半径と最大高度)。</summary>
public sealed class Geofence
{
    public bool Enabled { get; set; }
    public double MaxHorizontal { get; set; } = 100;
    public double MaxAltitude { get; set; } = 120;
    public bool Breached(Vec3 pos, Vec3 home) =>
        Enabled && ((pos - home).LengthXY > MaxHorizontal || -pos.Z > MaxAltitude);
}

public sealed class World
{
    public List<Obstacle> Obstacles { get; } = [];
    public WindModel Wind { get; }
    public Geofence Fence { get; } = new();
    /// <summary>地図の表示範囲(中心からの半幅 m)。</summary>
    public double HalfSize { get; set; } = 100;
    public World(int seed) => Wind = new WindModel(seed);

    /// <summary>点の周囲 radius に障害物があるか(高さ z(上向き正)が障害物の高さ未満のときのみ)。</summary>
    public Obstacle? Collide(double n, double e, double radius, double heightAboveGround)
    {
        foreach (var o in Obstacles)
            if (heightAboveGround < o.Height && o.Distance(n, e) < radius) return o;
        return null;
    }

    public (double dist, Obstacle? hit) Raycast(double n, double e, double bearing, double maxRange)
    {
        double best = double.NaN; Obstacle? hit = null;
        foreach (var o in Obstacles)
        {
            var t = o.Ray(n, e, bearing, maxRange);
            if (!double.IsNaN(t) && (double.IsNaN(best) || t < best)) { best = t; hit = o; }
        }
        return (best, hit);
    }
}

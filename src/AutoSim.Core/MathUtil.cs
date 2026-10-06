namespace AutoSim.Core;

/// <summary>3 次元ベクトル。座標系は NED(x=北, y=東, z=下) を基本とする(PX4/ArduPilot と同じ)。</summary>
public readonly record struct Vec3(double X, double Y, double Z)
{
    public static readonly Vec3 Zero = new(0, 0, 0);
    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    public static Vec3 operator *(Vec3 a, double k) => new(a.X * k, a.Y * k, a.Z * k);
    public static Vec3 operator *(double k, Vec3 a) => a * k;
    public static Vec3 operator /(Vec3 a, double k) => new(a.X / k, a.Y / k, a.Z / k);
    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
    public double LengthXY => Math.Sqrt(X * X + Y * Y);
    public Vec3 XY => new(X, Y, 0);
    public double Dot(Vec3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public Vec3 Cross(Vec3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public Vec3 Normalized() { var l = Length; return l < 1e-12 ? Zero : this / l; }
    /// <summary>水平成分の長さを max 以下に制限する。</summary>
    public Vec3 LimitXY(double max)
    {
        var l = LengthXY;
        return l > max && l > 1e-12 ? new(X * max / l, Y * max / l, Z) : this;
    }
    public override string ToString() => $"({X:F2}, {Y:F2}, {Z:F2})";
}

public static class MathUtil
{
    public const double G = 9.80665;
    public static double Deg(double rad) => rad * 180.0 / Math.PI;
    public static double Rad(double deg) => deg * Math.PI / 180.0;
    public static double Clamp(double v, double lo, double hi) => v < lo ? lo : v > hi ? hi : v;
    /// <summary>角度を -π..π に正規化。</summary>
    public static double WrapPi(double a)
    {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
    public static double Wrap2Pi(double a)
    {
        a %= 2 * Math.PI;
        return a < 0 ? a + 2 * Math.PI : a;
    }
    /// <summary>一次遅れ(時定数 tau)の離散更新。</summary>
    public static double Lag(double y, double target, double tau, double dt) =>
        tau <= 0 ? target : y + (target - y) * (1 - Math.Exp(-dt / tau));
    public static double RateLimit(double y, double target, double maxRate, double dt) =>
        y + Clamp(target - y, -maxRate * dt, maxRate * dt);

    /// <summary>機体座標(FRD)→NED の回転(ZYX オイラー: yaw→pitch→roll)。</summary>
    public static Vec3 BodyToNed(Vec3 b, double roll, double pitch, double yaw)
    {
        double cr = Math.Cos(roll), sr = Math.Sin(roll), cp = Math.Cos(pitch), sp = Math.Sin(pitch), cy = Math.Cos(yaw), sy = Math.Sin(yaw);
        return new(
            cy * cp * b.X + (cy * sp * sr - sy * cr) * b.Y + (cy * sp * cr + sy * sr) * b.Z,
            sy * cp * b.X + (sy * sp * sr + cy * cr) * b.Y + (sy * sp * cr - cy * sr) * b.Z,
            -sp * b.X + cp * sr * b.Y + cp * cr * b.Z);
    }
    public static Vec3 NedToBody(Vec3 n, double roll, double pitch, double yaw)
    {
        double cr = Math.Cos(roll), sr = Math.Sin(roll), cp = Math.Cos(pitch), sp = Math.Sin(pitch), cy = Math.Cos(yaw), sy = Math.Sin(yaw);
        return new(
            cy * cp * n.X + sy * cp * n.Y - sp * n.Z,
            (cy * sp * sr - sy * cr) * n.X + (sy * sp * sr + cy * cr) * n.Y + cp * sr * n.Z,
            (cy * sp * cr + sy * sr) * n.X + (sy * sp * cr - cy * sr) * n.Y + cp * cr * n.Z);
    }
}

/// <summary>再現性のある正規乱数(Box-Muller)。シード固定でテストも決定的になる。</summary>
public sealed class Noise
{
    private readonly Random _r;
    private double? _spare;
    public Noise(int seed) => _r = new Random(seed);
    public double Gauss(double sigma = 1)
    {
        if (_spare is double s) { _spare = null; return s * sigma; }
        double u, v, q;
        do { u = _r.NextDouble() * 2 - 1; v = _r.NextDouble() * 2 - 1; q = u * u + v * v; } while (q >= 1 || q == 0);
        var f = Math.Sqrt(-2 * Math.Log(q) / q);
        _spare = v * f;
        return u * f * sigma;
    }
    public double Uniform(double lo, double hi) => lo + _r.NextDouble() * (hi - lo);
}

/// <summary>ローカル NED 座標 ↔ 緯度経度(平面近似。半径数 km 以内の学習用途なら十分)。</summary>
public sealed class GeoRef(double lat0Deg, double lon0Deg, double alt0M)
{
    private const double R = 6378137.0; // WGS84 長半径
    public double Lat0 { get; } = lat0Deg;
    public double Lon0 { get; } = lon0Deg;
    public double Alt0 { get; } = alt0M;
    public (double lat, double lon) ToLatLon(double north, double east) =>
        (Lat0 + MathUtil.Deg(north / R), Lon0 + MathUtil.Deg(east / (R * Math.Cos(MathUtil.Rad(Lat0)))));
    public (double north, double east) ToLocal(double lat, double lon) =>
        (MathUtil.Rad(lat - Lat0) * R, MathUtil.Rad(lon - Lon0) * R * Math.Cos(MathUtil.Rad(Lat0)));
}

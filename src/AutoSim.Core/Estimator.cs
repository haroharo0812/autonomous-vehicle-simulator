namespace AutoSim.Core;

/// <summary>
/// 1 軸ぶんの線形カルマンフィルタ(状態 = 位置・速度、入力 = 加速度)。
/// PX4 EKF2 / ArduPilot EKF3 は 24 状態程度の拡張カルマンフィルタだが、
/// 「IMU で予測 → GPS/気圧で補正 → イノベーション検定で外れ値を棄却」という骨格は同じ。
/// </summary>
public sealed class AxisKalman
{
    public double P { get; private set; }
    public double V { get; private set; }
    // 共分散 [[a b][b c]]
    private double _a = 25, _b, _c = 4;
    public double AccelNoise { get; set; } = 0.35;
    public double PosStd => Math.Sqrt(_a);
    public double VelStd => Math.Sqrt(_c);

    public void Reset(double p, double v, double posVar = 1, double velVar = 0.25) { P = p; V = v; _a = posVar; _b = 0; _c = velVar; }

    public void Predict(double acc, double dt)
    {
        P += V * dt + 0.5 * acc * dt * dt;
        V += acc * dt;
        double q = AccelNoise * AccelNoise;
        // F P F^T + Q(連続白色加速度雑音の離散化)
        double a = _a + 2 * dt * _b + dt * dt * _c, b = _b + dt * _c, c = _c;
        _a = a + q * dt * dt * dt / 3; _b = b + q * dt * dt / 2; _c = c + q * dt;
    }

    /// <summary>
    /// 観測更新。gate は σ 単位のゲート幅。戻り値は検定比(innov² / (gate²·S))。1 を超えたら棄却。
    /// </summary>
    public double Fuse(double z, double r, bool isVelocity, double gate, out double innovation, out bool rejected)
    {
        double hpp = isVelocity ? _c : _a;
        innovation = z - (isVelocity ? V : P);
        var s = hpp + r;
        var ratio = innovation * innovation / (gate * gate * s);
        rejected = ratio > 1;
        if (rejected) return ratio;
        if (isVelocity)
        {
            double kp = _b / s, kv = _c / s;
            P += kp * innovation; V += kv * innovation;
            double a = _a - kp * _b, b = _b - kp * _c, c = _c - kv * _c;
            _a = a; _b = b; _c = c;
        }
        else
        {
            double kp = _a / s, kv = _b / s;
            P += kp * innovation; V += kv * innovation;
            double a = _a - kp * _a, b = _b - kp * _b, c = _c - kv * _b;
            _a = a; _b = b; _c = c;
        }
        return ratio;
    }
}

public enum EstimatorHealth { Good, Degraded, Failed }

/// <summary>3 軸の位置・速度推定器。GPS(水平・速度)と気圧高度(鉛直)を融合する。</summary>
public sealed class NavEstimator
{
    public AxisKalman N { get; } = new();
    public AxisKalman E { get; } = new();
    public AxisKalman D { get; } = new();
    /// <summary>イノベーションゲート(σ)。PX4 EKF2 の EKF2_GPS_P_GATE 等と同じ考え方。</summary>
    public double Gate { get; set; } = 5;
    /// <summary>水平位置の標準偏差がこれを超えたら推定破綻(EKF フェイルセーフ)とみなす。</summary>
    public double FailPosStd { get; set; } = 5;
    public double LastGpsRatio { get; private set; }
    public double LastBaroRatio { get; private set; }
    public double LastGpsInnov { get; private set; }
    public int GpsRejected { get; private set; }
    public int GpsFused { get; private set; }
    public double TimeSinceGps { get; private set; } = 99;
    public bool UseBaro { get; set; } = true;

    public Vec3 Pos => new(N.P, E.P, D.P);
    public Vec3 Vel => new(N.V, E.V, D.V);
    public double HorizPosStd => Math.Sqrt(N.PosStd * N.PosStd + E.PosStd * E.PosStd);
    public EstimatorHealth Health =>
        HorizPosStd > FailPosStd ? EstimatorHealth.Failed : (HorizPosStd > 2.0 || TimeSinceGps > 1) ? EstimatorHealth.Degraded : EstimatorHealth.Good;

    public void Reset(Vec3 pos)
    {
        N.Reset(pos.X, 0); E.Reset(pos.Y, 0); D.Reset(pos.Z, 0, 0.25);
        GpsRejected = GpsFused = 0; TimeSinceGps = 0;
    }

    public void Predict(Vec3 accNed, double dt)
    {
        N.Predict(accNed.X, dt); E.Predict(accNed.Y, dt); D.Predict(accNed.Z, dt);
        TimeSinceGps += dt;
    }

    public void FuseGps(GpsFix f)
    {
        if (f.FixType < 3) return;
        double r = f.Eph * f.Eph * 0.25, rv = f.Eph > 2 ? 0.25 : 0.01;
        var rn = N.Fuse(f.Pos.X, r, false, Gate, out var inN, out var rejN);
        var re = E.Fuse(f.Pos.Y, r, false, Gate, out var inE, out var rejE);
        LastGpsRatio = Math.Max(rn, re);
        LastGpsInnov = Math.Sqrt(inN * inN + inE * inE);
        if (rejN || rejE) { GpsRejected++; return; }
        N.Fuse(f.Vel.X, rv, true, Gate, out _, out _);
        E.Fuse(f.Vel.Y, rv, true, Gate, out _, out _);
        D.Fuse(f.Vel.Z, rv * 2, true, Gate, out _, out _);
        if (!UseBaro) D.Fuse(f.Pos.Z, f.Epv * f.Epv * 0.25, false, Gate, out _, out _);
        GpsFused++;
        TimeSinceGps = 0;
    }

    public void FuseBaro(double altUp)
    {
        if (!UseBaro) return;
        LastBaroRatio = D.Fuse(-altUp, 0.25 * 0.25 * 4, false, Gate, out _, out _);
    }
}

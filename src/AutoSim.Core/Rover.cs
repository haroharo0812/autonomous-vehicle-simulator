namespace AutoSim.Core;

/// <summary>
/// 1/10 スケールの電動 RC カー(アッカーマン操舵・2S LiPo)。
/// 運動は「自転車モデル(キネマティック)」: 前後 2 輪に縮約し、後輪軸中心を基準点とする。
///   dN/dt = v·cosψ,  dE/dt = v·sinψ,  dψ/dt = v/L·tanδ
/// 横加速度が摩擦限界(μg)を超える旋回はできず、ヨーレートが頭打ちになる(アンダーステア)。
/// </summary>
public sealed class RoverParams
{
    public double Wheelbase { get; set; } = 0.33;      // m
    public double Length { get; set; } = 0.50;
    public double Width { get; set; } = 0.28;
    public double MaxSteerDeg { get; set; } = 28;
    /// <summary>サーボ速度。一般的なデジタルサーボ 0.10s/60° 前後 → 約 600°/s。</summary>
    public double SteerRateDeg { get; set; } = 500;
    public double MaxAccel { get; set; } = 4.5;        // m/s²(スロットル 100%)
    public double MaxBrake { get; set; } = 6.0;
    public double Drag { get; set; } = 0.5;            // 1/s
    public double Rolling { get; set; } = 0.25;        // m/s²
    public double Mu { get; set; } = 0.8;              // タイヤと路面の摩擦係数
    public double MaxCurrent { get; set; } = 35;       // A
}

public sealed class Rover
{
    public RoverParams P { get; } = new();
    public double N { get; set; }
    public double E { get; set; }
    public double Heading { get; set; }
    public double Speed { get; set; }
    public double Steer { get; private set; }        // 実舵角 rad
    public double SteerCmd { get; set; }             // -1..1
    public double ThrottleCmd { get; set; }          // -1..1(負はブレーキ/後退)
    public double YawRate { get; private set; }
    public bool Sliding { get; private set; }
    public bool Crashed { get; private set; }
    public string CrashReason { get; private set; } = "";
    public double Current { get; private set; }
    public double LatAccel { get; private set; }

    /// <summary>ESC / ステアリングサーボへの PWM(µs)。ArduPilot 既定の SERVOx_MIN/TRIM/MAX = 1100/1500/1900。</summary>
    public int ThrottlePwm => (int)Math.Round(1500 + 400 * MathUtil.Clamp(ThrottleCmd, -1, 1));
    public int SteerPwm => (int)Math.Round(1500 + 400 * MathUtil.Clamp(SteerCmd, -1, 1));
    public Vec3 Pos => new(N, E, 0);
    public Vec3 Vel => new(Speed * Math.Cos(Heading), Speed * Math.Sin(Heading), 0);
    public double Radius => 0.5 * Math.Sqrt(P.Length * P.Length + P.Width * P.Width) * 0.8;

    public void Reset(double n, double e, double heading)
    {
        N = n; E = e; Heading = heading; Speed = 0; Steer = 0; SteerCmd = 0; ThrottleCmd = 0;
        Crashed = false; CrashReason = ""; YawRate = 0;
    }

    public void Step(double dt, World world)
    {
        if (Crashed) { Speed = 0; Current = 0.3; return; }
        var maxSteer = MathUtil.Rad(P.MaxSteerDeg);
        Steer = MathUtil.RateLimit(Steer, MathUtil.Clamp(SteerCmd, -1, 1) * maxSteer, MathUtil.Rad(P.SteerRateDeg), dt);

        var u = MathUtil.Clamp(ThrottleCmd, -1, 1);
        double acc = u >= 0 ? P.MaxAccel * u : (Speed > 0.05 ? P.MaxBrake * u : P.MaxAccel * 0.5 * u);
        acc -= P.Drag * Speed + Math.Sign(Speed) * P.Rolling;
        var newSpeed = Speed + acc * dt;
        if (u >= 0 && Speed >= 0 && newSpeed < 0) newSpeed = 0;   // 転がり抵抗で逆走しない
        if (u < 0 && Speed > 0 && newSpeed < 0) newSpeed = 0;     // ブレーキで止まる
        Speed = newSpeed;

        // 自転車モデル + 摩擦円によるヨーレート制限
        var yawRate = Speed / P.Wheelbase * Math.Tan(Steer);
        var maxYaw = Math.Abs(Speed) > 0.1 ? P.Mu * MathUtil.G / Math.Abs(Speed) : double.MaxValue;
        Sliding = Math.Abs(yawRate) > maxYaw;
        if (Sliding) yawRate = Math.Sign(yawRate) * maxYaw;
        YawRate = yawRate;
        LatAccel = Speed * yawRate;
        Heading = MathUtil.WrapPi(Heading + yawRate * dt);
        N += Speed * Math.Cos(Heading) * dt;
        E += Speed * Math.Sin(Heading) * dt;
        Current = 0.3 + P.MaxCurrent * Math.Abs(u) * (0.3 + 0.7 * Math.Min(1, Math.Abs(Speed) / 8));

        // 車体中心(後輪軸から前へ wheelbase/2)で衝突判定
        double cn = N + Math.Cos(Heading) * P.Wheelbase / 2, ce = E + Math.Sin(Heading) * P.Wheelbase / 2;
        if (world.Collide(cn, ce, Radius, 0) is { } ob)
        {
            Crashed = true; CrashReason = $"障害物「{ob.Name}」に {Speed:F1} m/s で衝突"; Speed = 0;
        }
        if (Math.Abs(N) > world.HalfSize || Math.Abs(E) > world.HalfSize)
        {
            Crashed = true; CrashReason = "演習場の外に出た"; Speed = 0;
        }
    }
}

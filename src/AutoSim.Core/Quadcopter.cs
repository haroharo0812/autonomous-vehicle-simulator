namespace AutoSim.Core;

/// <summary>
/// 450mm 級クアッドコプター(4S LiPo)の物理パラメーター。
/// 推力重量比 ≒ 2.3、ホバリングスロットル ≒ 0.43 になるよう設定。
/// </summary>
public sealed class QuadParams
{
    public double Mass { get; set; } = 1.5;            // kg
    public double ArmLength { get; set; } = 0.225;     // m(中心〜モーター)
    public double MaxThrust { get; set; } = 8.5;       // N / モーター
    public double MotorTau { get; set; } = 0.03;       // s(モーター+プロペラの応答時定数)
    public double YawTorquePerThrust { get; set; } = 0.016; // m(反トルク係数 kM)
    public double Ixx { get; set; } = 0.015;           // kg·m²
    public double Iyy { get; set; } = 0.015;
    public double Izz { get; set; } = 0.028;
    public double DragXY { get; set; } = 0.25;         // N/(m/s)
    public double DragZ { get; set; } = 0.4;
    public double MaxMotorCurrent { get; set; } = 15; // A(スロットル 100% 時)
    public double HoverThrottle => Mass * MathUtil.G / 4 / MaxThrust;
}

/// <summary>
/// モーター配置(ArduPilot / PX4 共通の Quad X 番号)。
/// M1 右前(CCW), M2 左後(CCW), M3 左前(CW), M4 右後(CW)。機体座標 FRD: x=前, y=右。
/// </summary>
public static class QuadXLayout
{
    public static readonly double[] AngleDeg = [45, 225, 315, 135];
    /// <summary>+1 = CCW(上から見て反時計回り)。反トルクで機体は時計回り(= NED の +ヨー)に回される。</summary>
    public static readonly int[] Spin = [+1, +1, -1, -1];
    public static double X(int i, double arm) => arm * Math.Cos(MathUtil.Rad(AngleDeg[i]));
    public static double Y(int i, double arm) => arm * Math.Sin(MathUtil.Rad(AngleDeg[i]));
}

public sealed class Quadcopter
{
    public QuadParams P { get; } = new();
    public Vec3 Pos { get; set; }
    public Vec3 Vel { get; set; }
    public double Roll { get; set; }
    public double Pitch { get; set; }
    public double Yaw { get; set; }
    public double RollRate { get; set; }   // p(機体 x 軸まわり)
    public double PitchRate { get; set; }  // q
    public double YawRate { get; set; }    // r
    /// <summary>モーター指令(0..1)と実際の出力(一次遅れ後)。</summary>
    public double[] MotorCmd { get; } = new double[4];
    public double[] MotorOut { get; } = new double[4];
    public bool[] MotorFailed { get; } = new bool[4];
    /// <summary>推力効率(プロペラ損傷などで 1 未満になる)。</summary>
    public double[] ThrustFactor { get; } = [1, 1, 1, 1];
    public Vec3 AccNed { get; private set; }
    public bool OnGround { get; private set; } = true;
    public bool Crashed { get; private set; }
    public string CrashReason { get; private set; } = "";
    public double AltitudeUp => -Pos.Z;
    public double Tilt => Math.Acos(Math.Clamp(Math.Cos(Roll) * Math.Cos(Pitch), -1, 1));
    public double TotalCurrent { get; private set; }

    public void Reset(Vec3 pos, double yaw)
    {
        Pos = pos; Vel = Vec3.Zero; Roll = Pitch = 0; Yaw = yaw; RollRate = PitchRate = YawRate = 0;
        Array.Clear(MotorCmd); Array.Clear(MotorOut); Array.Clear(MotorFailed);
        OnGround = true; Crashed = false; CrashReason = "";
    }

    public void Step(double dt, Vec3 wind, World world)
    {
        if (Crashed) { Array.Clear(MotorOut); Vel = Vec3.Zero; RollRate = PitchRate = YawRate = 0; return; }
        double tx = 0, ty = 0, tz = 0, thrust = 0, current = 0;
        for (int i = 0; i < 4; i++)
        {
            var target = MotorFailed[i] ? 0 : MathUtil.Clamp(MotorCmd[i], 0, 1);
            MotorOut[i] = MathUtil.Lag(MotorOut[i], target, P.MotorTau, dt);
            // 推力は回転数²に比例し、ESC のスロットル指令は概ね回転数に比例 → 推力 ∝ u² が実機に近いが、
            // ここでは PX4 の THR_MDL_FAC=0 相当(推力 ∝ 指令)として線形で扱う。
            var t = MotorOut[i] * P.MaxThrust * ThrustFactor[i];
            thrust += t;
            tx += -QuadXLayout.Y(i, P.ArmLength) * t;
            ty += QuadXLayout.X(i, P.ArmLength) * t;
            tz += QuadXLayout.Spin[i] * P.YawTorquePerThrust * t;
            current += P.MaxMotorCurrent * Math.Pow(MotorOut[i], 1.5);
        }
        TotalCurrent = current + 0.6; // FC・受信機・テレメトリ等

        // 並進
        var rel = Vel - wind;
        var drag = new Vec3(-P.DragXY * rel.X, -P.DragXY * rel.Y, -P.DragZ * rel.Z) - rel * (0.04 * rel.Length);
        var fThrust = MathUtil.BodyToNed(new Vec3(0, 0, -thrust), Roll, Pitch, Yaw);
        var acc = (fThrust + drag) / P.Mass + new Vec3(0, 0, MathUtil.G);

        // 回転(オイラーの運動方程式、ジャイロ項込み)
        double p = RollRate, q = PitchRate, r = YawRate;
        double pd = (tx - (P.Izz - P.Iyy) * q * r - 0.003 * p) / P.Ixx;
        double qd = (ty - (P.Ixx - P.Izz) * p * r - 0.003 * q) / P.Iyy;
        double rd = (tz - (P.Iyy - P.Ixx) * p * q - 0.01 * r) / P.Izz;

        if (OnGround)
        {
            if (-acc.Z <= 0.05) // 推力が重量に届かない → 接地したまま
            {
                Vel = Vec3.Zero; AccNed = Vec3.Zero; Roll = Pitch = 0; RollRate = PitchRate = YawRate = 0;
                Pos = new Vec3(Pos.X, Pos.Y, 0);
                return;
            }
            OnGround = false;
        }

        RollRate += pd * dt; PitchRate += qd * dt; YawRate += rd * dt;
        p = RollRate; q = PitchRate; r = YawRate;
        double sr = Math.Sin(Roll), cr = Math.Cos(Roll), tp = Math.Tan(Pitch), cp = Math.Cos(Pitch);
        Roll += (p + (q * sr + r * cr) * tp) * dt;
        Pitch += (q * cr - r * sr) * dt;
        Yaw = MathUtil.WrapPi(Yaw + (q * sr + r * cr) / cp * dt);

        AccNed = acc;
        Vel += acc * dt;
        Pos += Vel * dt;

        // 地面との接触
        if (Pos.Z >= 0)
        {
            if (Vel.Z > 3.0) Crash($"地面に {Vel.Z:F1} m/s で衝突");
            else if (Tilt > MathUtil.Rad(60)) Crash("横転した姿勢で接地");
            else
            {
                Pos = new Vec3(Pos.X, Pos.Y, 0); Vel = Vec3.Zero; Roll = Pitch = 0;
                RollRate = PitchRate = YawRate = 0; OnGround = true;
            }
        }
        else if (Tilt > MathUtil.Rad(100))
            Crash("姿勢制御不能(反転)");
        if (!Crashed && world.Collide(Pos.X, Pos.Y, P.ArmLength + 0.12, AltitudeUp) is { } ob)
            Crash($"障害物「{ob.Name}」に接触");
    }

    private void Crash(string why)
    {
        Crashed = true; CrashReason = why; OnGround = true;
        Pos = new Vec3(Pos.X, Pos.Y, 0); Vel = Vec3.Zero;
        Array.Clear(MotorCmd); Array.Clear(MotorOut);
    }
}

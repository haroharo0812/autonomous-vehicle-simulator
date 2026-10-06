namespace AutoSim.Core;

/// <summary>
/// PX4 マルチコプターと同じ 4 段カスケード制御。
///   位置(P) → 速度(PID) → [加速度→傾き・推力変換] → 姿勢(P) → 角速度(PID) → ミキサー → モーター
/// 外側 2 ループは 50Hz、内側 2 ループとミキサーは 400Hz で回す(実機も内側ほど高速)。
/// ゲインは本シミュレーターの機体(物理単位)向けに調整した値で、PX4 実機パラメーターの数値とは単位系が異なる。
/// </summary>
public sealed class QuadController
{
    private readonly Quadcopter _q;
    public QuadController(Quadcopter q) { _q = q; ResetAll(); }

    // --- ゲイン(UI から変更可) ---
    public double PosP { get; set; } = 0.95;
    public double PosZP { get; set; } = 1.0;
    public Pid VelN { get; } = new(1.8, 0.4, 0.2, 2.5, 6);
    public Pid VelE { get; } = new(1.8, 0.4, 0.2, 2.5, 6);
    public Pid VelD { get; } = new(4.0, 2.0, 0.0, 4, 8);
    public double AttP { get; set; } = 6.5;
    public double YawP { get; set; } = 2.8;
    public Pid RateRoll { get; } = new(16, 8, 0.12, 30, 200, 30);
    public Pid RatePitch { get; } = new(16, 8, 0.12, 30, 200, 30);
    public Pid RateYaw { get; } = new(4, 1, 0, 3, 30, 30);

    // --- 制限 ---
    public double MaxTiltDeg { get; set; } = 35;
    public double MaxSpeedXY { get; set; } = 6;
    public double MaxClimb { get; set; } = 3.0;
    public double MaxDescent { get; set; } = 1.5;
    public double MaxRateRollPitch { get; set; } = MathUtil.Rad(220);
    public double MaxRateYaw { get; set; } = MathUtil.Rad(90);

    // --- 目標(誘導側から設定) ---
    public bool PositionMode { get; private set; } = true;
    public Vec3 PosSp { get; private set; }
    public Vec3 VelSpCmd { get; private set; }
    public Vec3 VelFF { get; private set; }
    public double SpeedLimit { get; private set; } = 5;
    public double YawSp { get; private set; }

    // --- 内部値(ブロック図・グラフ表示用) ---
    public Vec3 VelSp { get; private set; }
    public Vec3 AccSp { get; private set; }
    public double RollSp { get; private set; }
    public double PitchSp { get; private set; }
    public double ThrustSp { get; private set; }  // N(合計)
    public Vec3 RateSp { get; private set; }
    public Vec3 TorqueCmd { get; private set; }
    public bool Saturated { get; private set; }
    public double Collective => ThrustSp / (4 * _q.P.MaxThrust);

    private double _outerTimer;

    public void ResetAll()
    {
        foreach (var p in new[] { VelN, VelE, VelD, RateRoll, RatePitch, RateYaw }) p.Reset();
        _outerTimer = 0; Saturated = false;
        ThrustSp = 0; RateSp = Vec3.Zero; TorqueCmd = Vec3.Zero; AccSp = Vec3.Zero; VelSp = Vec3.Zero;
    }

    public void SetPosition(Vec3 pos, double speedLimit, double yaw, Vec3? velFF = null)
    {
        PositionMode = true; PosSp = pos; SpeedLimit = speedLimit; YawSp = yaw; VelFF = velFF ?? Vec3.Zero;
    }
    public void SetVelocity(Vec3 vel, double yaw)
    {
        PositionMode = false; VelSpCmd = vel; YawSp = yaw;
    }

    /// <summary>1 ステップ(400Hz)。estPos/estVel は推定器の値、姿勢は AHRS(ここでは真値+微小雑音)。</summary>
    public void Update(double dt, Vec3 estPos, Vec3 estVel, double roll, double pitch, double yaw, Vec3 rates)
    {
        _outerTimer += dt;
        if (_outerTimer >= 0.02 - 1e-9)
        {
            OuterLoop(_outerTimer, estPos, estVel, yaw);
            _outerTimer = 0;
        }

        // ---- 姿勢ループ(P): 角度誤差 → 角速度目標 ----
        var rollRateSp = MathUtil.Clamp(AttP * (RollSp - roll), -MaxRateRollPitch, MaxRateRollPitch);
        var pitchRateSp = MathUtil.Clamp(AttP * (PitchSp - pitch), -MaxRateRollPitch, MaxRateRollPitch);
        var yawRateSp = MathUtil.Clamp(YawP * MathUtil.WrapPi(YawSp - yaw), -MaxRateYaw, MaxRateYaw);
        // オイラー角速度 → 機体角速度(小角度で近似的に同じだが、ヨーは傾きの影響を補正)
        RateSp = new Vec3(rollRateSp - Math.Sin(pitch) * yawRateSp,
                          Math.Cos(roll) * pitchRateSp + Math.Sin(roll) * Math.Cos(pitch) * yawRateSp,
                          -Math.Sin(roll) * pitchRateSp + Math.Cos(roll) * Math.Cos(pitch) * yawRateSp);

        // ---- 角速度ループ(PID): 角加速度目標 × 慣性モーメント = トルク ----
        var ax = RateRoll.Update(RateSp.X, rates.X, dt, 0, Saturated);
        var ay = RatePitch.Update(RateSp.Y, rates.Y, dt, 0, Saturated);
        var az = RateYaw.Update(RateSp.Z, rates.Z, dt, 0, Saturated);
        TorqueCmd = new Vec3(ax * _q.P.Ixx, ay * _q.P.Iyy, az * _q.P.Izz);

        Mix(ThrustSp, TorqueCmd);
    }

    private void OuterLoop(double dt, Vec3 pos, Vec3 vel, double yaw)
    {
        // ---- 位置ループ(P): 位置誤差 → 速度目標 ----
        Vec3 vsp;
        if (PositionMode)
        {
            var e = PosSp - pos;
            vsp = new Vec3(e.X * PosP, e.Y * PosP, e.Z * PosZP) + VelFF;
            vsp = vsp.LimitXY(Math.Min(SpeedLimit, MaxSpeedXY));
        }
        else vsp = VelSpCmd.LimitXY(MaxSpeedXY);
        vsp = new Vec3(vsp.X, vsp.Y, MathUtil.Clamp(vsp.Z, -MaxClimb, MaxDescent));
        VelSp = vsp;

        // ---- 速度ループ(PID): 速度誤差 → 加速度目標 ----
        var accN = VelN.Update(vsp.X, vel.X, dt);
        var accE = VelE.Update(vsp.Y, vel.Y, dt);
        var accD = VelD.Update(vsp.Z, vel.Z, dt);
        AccSp = new Vec3(accN, accE, accD);

        // ---- 加速度 → 傾き目標と合計推力(推力ベクトルの向きで水平加速度を作る) ----
        double g = MathUtil.G, cy = Math.Cos(yaw), sy = Math.Sin(yaw);
        double aFwd = accN * cy + accE * sy, aRight = -accN * sy + accE * cy;
        double vert = Math.Max(g - accD, 0.3 * g);
        double maxTilt = MathUtil.Rad(MaxTiltDeg);
        PitchSp = MathUtil.Clamp(-Math.Atan2(aFwd, vert), -maxTilt, maxTilt);
        RollSp = MathUtil.Clamp(Math.Atan2(aRight * Math.Cos(PitchSp), vert), -maxTilt, maxTilt);
        var thrust = _q.P.Mass * vert / Math.Max(0.5, Math.Cos(RollSp) * Math.Cos(PitchSp));
        ThrustSp = MathUtil.Clamp(thrust, 0.08 * 4 * _q.P.MaxThrust, 0.95 * 4 * _q.P.MaxThrust);
    }

    /// <summary>
    /// ミキサー(制御割当): 合計推力とロール/ピッチ/ヨーのトルクを 4 モーターの推力へ。
    /// 飽和時はヨーを先に削り(PX4 の Airmode 無し時と同じ優先順)、ロール・ピッチを守る。
    /// </summary>
    public void Mix(double thrust, Vec3 torque)
    {
        var p = _q.P;
        double a = p.ArmLength / Math.Sqrt(2);
        double tMax = p.MaxThrust;
        double[] u = new double[4];
        bool sat = false;
        for (int pass = 0; pass < 2; pass++)
        {
            double yawScale = pass == 0 ? 1 : 0.2;
            double lo = double.MaxValue, hi = double.MinValue;
            for (int i = 0; i < 4; i++)
            {
                double sx = Math.Sign(QuadXLayout.X(i, 1)), syy = Math.Sign(QuadXLayout.Y(i, 1));
                double t = thrust / 4 - torque.X / (4 * a) * syy + torque.Y / (4 * a) * sx
                         + yawScale * torque.Z / (4 * p.YawTorquePerThrust) * QuadXLayout.Spin[i];
                u[i] = t / tMax;
                lo = Math.Min(lo, u[i]); hi = Math.Max(hi, u[i]);
            }
            if (lo >= 0 && hi <= 1) break;
            sat = true;
            if (pass == 1)
            {
                // それでも飽和する場合は全体をシフト(推力より姿勢を優先)
                double shift = hi > 1 ? 1 - hi : lo < 0 ? -lo : 0;
                for (int i = 0; i < 4; i++) u[i] += shift;
            }
        }
        Saturated = sat;
        for (int i = 0; i < 4; i++) _q.MotorCmd[i] = MathUtil.Clamp(u[i], 0, 1);
    }

    /// <summary>モーター停止(ディスアーム)。</summary>
    public void Idle() { for (int i = 0; i < 4; i++) _q.MotorCmd[i] = 0; ResetAll(); }

    /// <summary>アーム直後のアイドル回転(PX4 の MPC_THR_MIN / ArduPilot の MOT_SPIN_ARM に相当)。</summary>
    public void SpinArmed() { for (int i = 0; i < 4; i++) _q.MotorCmd[i] = 0.08; }
}

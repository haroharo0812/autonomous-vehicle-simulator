namespace AutoSim.Core;

/// <summary>
/// 機体の「状態監視センサー」(予知保全用)。制御用センサー(IMU・GPS 等)とは別に、
/// ESC テレメトリ(回転数・電流・温度・電圧)と振動を 10Hz で計測し、1 秒ごとに特徴量へまとめる。
///
/// 振動の定義は ArduPilot の VIBE ログと同じ「加速度計出力の標準偏差(m/s²)」。
/// ArduPilot 公式: 30m/s² 未満は概ね許容、30 超は問題の可能性、60 超はほぼ確実に位置・高度保持に支障。
/// クリッピングは加速度計が上限(16G)に張り付いた回数。
/// </summary>
public sealed class DroneHealth
{
    public const int Motors = 4;
    public const double ClipLimit = 16 * MathUtil.G; // 16G
    private readonly Noise _n;

    // ---- 故障注入(0..1) ----
    /// <summary>プロペラ損傷(欠け・曲がり)。推力が落ち、回転数の 2 乗に比例するアンバランス振動が出る。</summary>
    public double[] PropDamage { get; } = new double[Motors];
    /// <summary>モーター軸受(ベアリング)の劣化。摩擦損失で電流と温度が上がり、高周波の振動が少し増える。</summary>
    public double[] BearingWear { get; } = new double[Motors];
    /// <summary>電池の劣化(内部抵抗の増加率。1 = 2 倍)。</summary>
    public double BatteryAging { get; set; }

    // ---- 計測値 ----
    public double[] Rpm { get; } = new double[Motors];
    public double[] Current { get; } = new double[Motors];
    /// <summary>ESC が報告するモーター温度(℃、整数。ESC テレメトリの温度は 1℃ 単位)。</summary>
    public double[] TempC { get; } = new double[Motors];
    /// <summary>実際の温度(シミュレーター内部の真値)。</summary>
    public double[] TempTrue { get; } = new double[Motors];
    public double[] EscVoltage { get; } = new double[Motors];
    public Vec3 Vibe { get; private set; }
    public uint[] Clip { get; } = new uint[3];
    public double AmbientC { get; set; } = 25;
    public double BatteryTempC { get; private set; } = 25;

    /// <summary>モーター KV(回転数/V)。450 クラスで一般的な 920KV 級を想定。</summary>
    public double Kv { get; set; } = 920;

    public DroneHealth(int seed)
    {
        _n = new Noise(seed);
        for (int i = 0; i < Motors; i++) TempC[i] = TempTrue[i] = AmbientC;
    }

    public void Reset()
    {
        Array.Clear(PropDamage); Array.Clear(BearingWear); BatteryAging = 0;
        Array.Clear(Rpm); Array.Clear(Current); Array.Clear(Clip);
        for (int i = 0; i < Motors; i++) TempC[i] = TempTrue[i] = AmbientC;
        Vibe = Vec3.Zero; BatteryTempC = AmbientC;
    }

    /// <summary>推力効率(プロペラ損傷で最大 30% 低下)。物理モデルに反映する。</summary>
    public double ThrustFactor(int i) => 1 - 0.30 * PropDamage[i];

    private double _timer;

    /// <summary>アームしてからの経過秒(温度が落ち着くまでのウォームアップを学習から除くために送る)。</summary>
    public double Uptime { get; private set; }

    public void Update(double dt, Quadcopter q, Battery bat, Vec3 gustAccel, bool armed)
    {
        Uptime = armed && !q.OnGround ? Uptime + dt : 0;
        // 熱はステップごとに積分(時定数が長いので 400Hz でも 10Hz でも同じ)
        for (int i = 0; i < Motors; i++)
        {
            var u = armed ? q.MotorOut[i] : 0;
            // 軸受劣化は機械損失 → 同じ推力でも電流増
            Current[i] = q.P.MaxMotorCurrent * Math.Pow(u, 1.5) * (1 + 0.35 * BearingWear[i]);
            // 損失 = 銅損 I²R + 機械損失(回転数に比例)。熱抵抗 8K/W・熱容量 8J/K → 時定数 約 64 秒
            double rpm = Kv * bat.Voltage * u * 0.82;
            double loss = Current[i] * Current[i] * 0.06 + (0.4 + 6 * BearingWear[i]) * rpm / 10000;
            TempTrue[i] += ((loss - (TempTrue[i] - AmbientC) / 8.0) / 8) * dt;
        }
        BatteryTempC += ((bat.Current * bat.Current * bat.InternalOhm * (1 + BatteryAging) - (BatteryTempC - AmbientC) / 1.5) / 250) * dt;

        _timer += dt;
        if (_timer < 0.1) return;
        _timer = 0;
        double vx = 0, vy = 0, vz = 0;
        double thr = 0;
        for (int i = 0; i < Motors; i++)
        {
            var u = armed ? q.MotorOut[i] : 0;
            thr += u / Motors;
            // ESC が報告する回転数(電気角から換算した機械回転数)。無負荷 KV×V に負荷係数を掛ける
            Rpm[i] = Math.Max(0, Kv * bat.Voltage * u * 0.82 * (1 + _n.Gauss(0.004)));
            EscVoltage[i] = bat.Voltage;
            TempC[i] = Math.Round(TempTrue[i] + _n.Gauss(0.3));
            // プロペラのアンバランス: 遠心力 ∝ 回転数² → 機体に回転 1 次(1×rev)の振動
            double w = Rpm[i] / 10000;
            double imb = PropDamage[i] * 120 * w * w;
            double brg = BearingWear[i] * 6 * w;
            // 正弦振動の標準偏差は 振幅/√2。水平 2 軸に強く、鉛直にも出る
            vx += Sq(imb * 0.9) + Sq(brg); vy += Sq(imb * 0.9) + Sq(brg); vz += Sq(imb * 0.5) + Sq(brg * 1.4);
        }
        // 正常機でもモーター・プロペラ・フレームの共振で数 m/s² の振動はある(スロットルに比例)+ 乱流
        double baseXY = armed && !q.OnGround ? 2.5 + 7 * thr : armed ? 1.0 + 3 * thr : 0.15;
        double baseZ = armed && !q.OnGround ? 3.5 + 9 * thr : armed ? 1.5 + 4 * thr : 0.2;
        var g = gustAccel;
        Vibe = new Vec3(
            Math.Sqrt(Sq(baseXY) + vx + Sq(0.6 * g.X)) * (1 + _n.Gauss(0.06)),
            Math.Sqrt(Sq(baseXY) + vy + Sq(0.6 * g.Y)) * (1 + _n.Gauss(0.06)),
            Math.Sqrt(Sq(baseZ) + vz + Sq(0.6 * g.Z)) * (1 + _n.Gauss(0.06)));
        _wVibe += Vibe; _wSpread += RpmSpread; _wThr += thr; _wN++;
        // ピーク ≒ 3σ が 16G を超えたらクリップとして数える(0.1 秒窓あたり)
        if (3 * Vibe.X > ClipLimit) Clip[0]++;
        if (3 * Vibe.Y > ClipLimit) Clip[1]++;
        if (3 * Vibe.Z > ClipLimit) Clip[2]++;
    }

    private static double Sq(double v) => v * v;
    private Vec3 _wVibe; private double _wSpread, _wThr; private int _wN;

    /// <summary>
    /// 機械学習へ渡す特徴量(前回呼び出しからの窓の平均。1Hz 送信なら 1 秒窓)。飛行状態の違い(スロットル)で変わる量は比や差にして、
    /// 「正常な飛び方の範囲」だけを学習すれば故障が外れ値になるようにしている。
    /// </summary>
    public static readonly string[] FeatureNames = ["vibe_x", "vibe_y", "vibe_z", "rpm_spread", "temp_spread", "throttle"];

    public double[] Features()
    {
        int n = Math.Max(1, _wN);
        var v = _wN > 0 ? _wVibe / n : Vibe;
        double spread = _wN > 0 ? _wSpread / n : RpmSpread, thr = _wN > 0 ? _wThr / n : 0;
        _wVibe = Vec3.Zero; _wSpread = _wThr = 0; _wN = 0;
        return [v.X, v.Y, v.Z, spread, TempC.Max() - TempC.Average(), thr * 100];
    }

    /// <summary>回転数のばらつき(最大−最小)/平均。ヨーやロールの操作でも 10% 程度は普通に出る。</summary>
    public double RpmSpread { get { var m = Rpm.Average(); return m < 100 ? 0 : (Rpm.Max() - Rpm.Min()) / m; } }
}

/// <summary>ローバーの状態監視センサー(駆動モーター ESC・車輪エンコーダー・振動)。</summary>
public sealed class RoverHealth
{
    private readonly Noise _n;
    /// <summary>車輪(ハブ)軸受の損傷。速度の 2 乗に比例する振動。</summary>
    public double WheelBearingDamage { get; set; }
    /// <summary>モーター冷却不良(ヒートシンクの泥詰まり等)。放熱が悪くなり温度が上がる。</summary>
    public double CoolingBlocked { get; set; }

    /// <summary>報告値(1℃ 単位)。</summary>
    public double MotorTempC { get; private set; } = 25;
    public double MotorTempTrue { get; private set; } = 25;
    public double MotorCurrent { get; private set; }
    public double WheelRpm { get; private set; }
    public Vec3 Vibe { get; private set; }
    public double AmbientC { get; set; } = 25;
    /// <summary>タイヤ外径(m)。1/10 ツーリングカーで一般的な 65mm 級。</summary>
    public double WheelDiameter { get; set; } = 0.065;

    public RoverHealth(int seed) => _n = new Noise(seed);
    public void Reset() { WheelBearingDamage = 0; CoolingBlocked = 0; MotorTempC = MotorTempTrue = AmbientC; MotorCurrent = 0; Vibe = Vec3.Zero; }

    private double _timer;
    public double Uptime { get; private set; }
    public void Update(double dt, Rover r)
    {
        Uptime = Math.Abs(r.Speed) > 0.3 || Uptime > 0 && r.ThrottleCmd != 0 ? Uptime + dt : 0;
        MotorCurrent = r.Current;
        double loss = MotorCurrent * MotorCurrent * 0.03 + 0.5 * Math.Abs(r.Speed);
        double rth = 3.0 * (1 + 2.5 * CoolingBlocked); // K/W
        MotorTempTrue += ((loss - (MotorTempTrue - AmbientC) / rth) / 10) * dt; // 小型ブラシレス: 熱容量 10J/K → 時定数 約 30 秒
        _timer += dt;
        if (_timer < 0.1) return;
        _timer = 0;
        WheelRpm = Math.Abs(r.Speed) / (Math.PI * WheelDiameter) * 60;
        MotorTempC = Math.Round(MotorTempTrue + _n.Gauss(0.3));
        double v = Math.Abs(r.Speed);
        double road = 1.2 + 1.6 * v;                       // 路面の凹凸による上下振動
        double brg = WheelBearingDamage * 2.2 * v * v;     // 軸受損傷
        Vibe = new Vec3(
            (0.6 + 0.5 * v + 0.6 * brg) * (1 + _n.Gauss(0.08)),
            (0.6 + 0.5 * v + 0.6 * brg + 0.3 * Math.Abs(r.LatAccel)) * (1 + _n.Gauss(0.08)),
            Math.Sqrt(road * road + brg * brg) * (1 + _n.Gauss(0.08)));
        _wVz += Vibe.Z; _wV += v; _wI += MotorCurrent; _wN++;
    }
    private double _wVz, _wV, _wI; private int _wN;

    public static readonly string[] FeatureNames = ["vibe_z", "speed", "motor_temp_rise", "esc_current"];
    /// <summary>前回呼び出しからの窓の平均(温度は瞬時値)。</summary>
    public double[] Features()
    {
        if (_wN == 0) return [Vibe.Z, 0, MotorTempC - AmbientC, MotorCurrent];
        var f = new[] { _wVz / _wN, _wV / _wN, MotorTempC - AmbientC, _wI / _wN };
        _wVz = _wV = _wI = 0; _wN = 0;
        return f;
    }
}

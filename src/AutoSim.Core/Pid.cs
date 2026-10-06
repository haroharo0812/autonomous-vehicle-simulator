namespace AutoSim.Core;

/// <summary>
/// 実機フライトコントローラーと同じ考え方の PID。
/// ・積分アンチワインドアップ(クランプ方式) … PX4 のレート制御も同方式
/// ・D 項は「測定値の微分」に一次ローパスを掛ける(目標値ステップでの D キックを防ぐ)
/// </summary>
public sealed class Pid(double kp, double ki, double kd, double iLimit, double outLimit, double dCutoffHz = 20)
{
    public double Kp { get; set; } = kp;
    public double Ki { get; set; } = ki;
    public double Kd { get; set; } = kd;
    public double ILimit { get; set; } = iLimit;
    public double OutLimit { get; set; } = outLimit;
    public double DCutoffHz { get; set; } = dCutoffHz;

    public double Integrator { get; private set; }
    public double LastP { get; private set; }
    public double LastI => Integrator;
    public double LastD { get; private set; }
    public double LastOut { get; private set; }
    private double _prevMeas = double.NaN, _dFilt;

    public void Reset() { Integrator = 0; _prevMeas = double.NaN; _dFilt = 0; LastP = LastD = LastOut = 0; }

    /// <param name="saturated">下流(ミキサー等)が飽和中なら積分を止める。</param>
    public double Update(double setpoint, double measurement, double dt, double feedForward = 0, bool saturated = false)
    {
        var err = setpoint - measurement;
        LastP = Kp * err;
        if (!saturated || (Integrator != 0 && Math.Sign(err) != Math.Sign(Integrator)))
            Integrator = MathUtil.Clamp(Integrator + Ki * err * dt, -ILimit, ILimit);
        double dMeas = double.IsNaN(_prevMeas) ? 0 : (measurement - _prevMeas) / dt;
        _prevMeas = measurement;
        var alpha = dt / (dt + 1.0 / (2 * Math.PI * DCutoffHz));
        _dFilt += alpha * (dMeas - _dFilt);
        LastD = -Kd * _dFilt;
        LastOut = MathUtil.Clamp(LastP + Integrator + LastD + feedForward, -OutLimit, OutLimit);
        return LastOut;
    }
}

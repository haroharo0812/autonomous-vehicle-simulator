namespace AutoSim.Core;

/// <summary>
/// LiPo バッテリーモデル。セル開放電圧(OCV)は残量に対する代表的な放電曲線を区分線形で近似し、
/// 端子電圧 = OCV × セル数 − 電流 × 内部抵抗(電圧降下 = サグ)とする。
/// 1 セル: 満充電 4.20V / 公称 3.7V / 放電下限の目安 3.3〜3.5V。
/// </summary>
public sealed class Battery(int cells, double capacityMah, double internalOhm)
{
    private static readonly (double soc, double v)[] Ocv =
    [
        (0.00, 3.27), (0.05, 3.50), (0.10, 3.61), (0.20, 3.69), (0.30, 3.73), (0.40, 3.77),
        (0.50, 3.80), (0.60, 3.84), (0.70, 3.89), (0.80, 3.96), (0.90, 4.06), (1.00, 4.20),
    ];
    public int Cells { get; } = cells;
    public double CapacityMah { get; } = capacityMah;
    private readonly double _r0 = internalOhm;
    /// <summary>内部抵抗(劣化で増える)。</summary>
    public double InternalOhm => _r0 * ResistanceFactor;
    public double ResistanceFactor { get; set; } = 1;
    public double ConsumedMah { get; private set; }
    public double Current { get; private set; }
    public double Voltage { get; private set; } = cells * 4.2;
    /// <summary>故障注入: 消費を何倍速にするか(セル劣化・急減の模擬)。</summary>
    public double DrainMultiplier { get; set; } = 1;
    public double Remaining => MathUtil.Clamp(1 - ConsumedMah / CapacityMah, 0, 1);
    public double CellVoltage => Voltage / Cells;

    public static double CellOcv(double soc)
    {
        soc = MathUtil.Clamp(soc, 0, 1);
        for (int i = 1; i < Ocv.Length; i++)
            if (soc <= Ocv[i].soc)
            {
                var (s0, v0) = Ocv[i - 1]; var (s1, v1) = Ocv[i];
                return v0 + (v1 - v0) * (soc - s0) / (s1 - s0);
            }
        return Ocv[^1].v;
    }

    public void Update(double currentA, double dt)
    {
        Current = currentA;
        ConsumedMah += currentA * dt / 3.6 * DrainMultiplier;
        Voltage = Math.Max(0, CellOcv(Remaining) * Cells - currentA * InternalOhm);
    }

    /// <summary>一気に消費させる(故障注入「バッテリー急減」)。</summary>
    public void ForceRemaining(double soc) => ConsumedMah = CapacityMah * (1 - MathUtil.Clamp(soc, 0, 1));
}

namespace AutoSim.Core;

/// <summary>
/// Random Cut Forest(Guha ほか ICML 2016「Robust Random Cut Forest Based Anomaly Detection on Streams」)。
/// Amazon SageMaker AI の組み込みアルゴリズム RCF と同じ手順で作る:
///  1. 学習データからリザーバサンプリングで num_trees × num_samples_per_tree 点を抽出(重複なし)
///  2. 木の数に等分し、各木は「バウンディングボックス → 範囲(幅)に比例した確率で次元を選ぶ → その範囲内の一様な位置で切る」を
///     1 点ずつに分かれるまで繰り返す
///  3. 推論点は各木に(一時的に)挿入したときの「変位(displacement)」= その点が切り離されることで木から押し出される点の数の期待値。
///     孤立しやすい点ほど根に近いところで切られ、変位が大きい = 異常度が高い。
///  4. 全木の平均をスコアとする。しきい値は「平均 + 3σ」(SageMaker 公式ドキュメントの一般的な目安)。
/// スコアの絶対値のスケールは実装依存で、SageMaker の出力値とは一致しない(比較はしきい値に対する相対で行う)。
/// </summary>
public sealed class RandomCutForest
{
    private sealed class Node
    {
        public double[] Min = [], Max = [];
        public int Size;
        public int CutDim = -1;
        public double CutVal;
        public Node? Left, Right;
        public double[]? Point;
        public bool IsLeaf => Point is not null;
    }

    public int FeatureDim { get; }
    public int NumTrees { get; }
    public int SamplesPerTree { get; }
    public int TrainedPoints { get; private set; }
    public int CalibrationPoints { get; private set; }
    public double ScoreMean { get; private set; }
    public double ScoreStd { get; private set; }
    /// <summary>しきい値 = 平均 + Sigma × 標準偏差(学習データのスコアから算出)。</summary>
    public double Threshold => ScoreMean + Sigma * ScoreStd;
    public double Sigma { get; set; } = 3;
    private readonly List<Node> _trees = [];
    private readonly Random _r;

    /// <summary>ハイパーパラメーターの検証は SageMaker の有効範囲と同じ(feature_dim 1〜10000 / num_trees 50〜1000 / num_samples_per_tree 1〜2048)。</summary>
    public RandomCutForest(int featureDim, int numTrees = 100, int samplesPerTree = 256, int seed = 1)
    {
        if (featureDim is < 1 or > 10000) throw new ArgumentOutOfRangeException(nameof(featureDim), "feature_dim は 1〜10000");
        if (numTrees is < 50 or > 1000) throw new ArgumentOutOfRangeException(nameof(numTrees), "num_trees は 50〜1000");
        if (samplesPerTree is < 1 or > 2048) throw new ArgumentOutOfRangeException(nameof(samplesPerTree), "num_samples_per_tree は 1〜2048");
        FeatureDim = featureDim; NumTrees = numTrees; SamplesPerTree = samplesPerTree;
        _r = new Random(seed);
    }

    /// <summary>リザーバサンプリング(Algorithm R、重複なし)で k 点を選ぶ。</summary>
    public static List<double[]> ReservoirSample(IEnumerable<double[]> stream, int k, Random r)
    {
        var res = new List<double[]>(k);
        long n = 0;
        foreach (var x in stream)
        {
            n++;
            if (res.Count < k) res.Add(x);
            else { var j = (long)(r.NextDouble() * n); if (j < k) res[(int)j] = x; }
        }
        return res;
    }

    public void Train(IReadOnlyList<double[]> data)
    {
        if (data.Count == 0) throw new InvalidOperationException("学習データがありません");
        foreach (var d in data) if (d.Length != FeatureDim) throw new ArgumentException($"特徴量の次元が {FeatureDim} ではありません");
        _trees.Clear();
        TrainedPoints = data.Count;
        // しきい値の較正用に 2 割を木の構築から外す(木に入った点自身は必ず深く沈みスコアが過小になるため)
        var shuffled = data.OrderBy(_ => _r.Next()).ToList();
        int nCal = data.Count >= 50 ? Math.Max(10, data.Count / 5) : 0;
        var calib = shuffled.Take(nCal).ToList();
        var build = shuffled.Skip(nCal).ToList();
        int want = NumTrees * SamplesPerTree;
        var sample = ReservoirSample(build, Math.Min(want, build.Count), _r);
        // 学習データが num_trees × num_samples_per_tree より少ない場合は、各木が全体から重複なしで抜き出す(小規模データ向けの扱い)
        for (int t = 0; t < NumTrees; t++)
        {
            List<double[]> part;
            if (sample.Count >= want) part = sample.GetRange(t * SamplesPerTree, SamplesPerTree);
            else part = ReservoirSample(sample, Math.Min(SamplesPerTree, sample.Count), _r);
            _trees.Add(Build(part));
        }
        // しきい値の基準: 学習データのスコア分布(大きい場合は最大 2000 点で近似)
        IReadOnlyList<double[]> eval = calib.Count > 0 ? (calib.Count <= 2000 ? calib : ReservoirSample(calib, 2000, _r)) : data;
        CalibrationPoints = eval.Count;
        var scores = eval.Select(Score).ToArray();
        ScoreMean = scores.Average();
        ScoreStd = Math.Sqrt(scores.Select(s => (s - ScoreMean) * (s - ScoreMean)).Average());
    }

    public bool IsTrained => _trees.Count > 0;

    private Node Build(List<double[]> pts)
    {
        var n = new Node { Size = pts.Count, Min = new double[FeatureDim], Max = new double[FeatureDim] };
        for (int d = 0; d < FeatureDim; d++) { n.Min[d] = double.MaxValue; n.Max[d] = double.MinValue; }
        foreach (var p in pts) for (int d = 0; d < FeatureDim; d++) { n.Min[d] = Math.Min(n.Min[d], p[d]); n.Max[d] = Math.Max(n.Max[d], p[d]); }
        double span = 0;
        for (int d = 0; d < FeatureDim; d++) span += n.Max[d] - n.Min[d];
        if (pts.Count == 1 || span <= 0) { n.Point = pts[0]; n.Size = pts.Count; return n; }
        // 範囲に比例して次元を選び、その範囲内で一様にカット
        double r = _r.NextDouble() * span; int dim = 0;
        for (; dim < FeatureDim - 1; dim++) { var w = n.Max[dim] - n.Min[dim]; if (r < w) break; r -= w; }
        var cut = n.Min[dim] + r;
        if (cut >= n.Max[dim]) cut = n.Min[dim] + (n.Max[dim] - n.Min[dim]) * 0.5;
        var left = pts.Where(p => p[dim] <= cut).ToList();
        var right = pts.Where(p => p[dim] > cut).ToList();
        if (left.Count == 0 || right.Count == 0) { n.Point = pts[0]; return n; }
        n.CutDim = dim; n.CutVal = cut;
        n.Left = Build(left); n.Right = Build(right);
        return n;
    }

    /// <summary>
    /// 1 本の木での期待変位。根から順に「点を加えた箱のうち、元の箱の外側にはみ出した幅の割合」がその段で切り離される確率になる。
    /// 切り離されたら、その節以下の点の数だけ点が押しのけられる(変位)。
    /// </summary>
    private double TreeScore(Node root, double[] p)
    {
        double reach = 1, expected = 0;
        var n = root;
        while (true)
        {
            double span = 0, merged = 0;
            for (int d = 0; d < FeatureDim; d++)
            {
                span += n.Max[d] - n.Min[d];
                merged += Math.Max(n.Max[d], p[d]) - Math.Min(n.Min[d], p[d]);
            }
            double sep = merged <= 0 ? 0 : (merged - span) / merged;
            expected += reach * sep * n.Size;
            reach *= 1 - sep;
            if (reach < 1e-9 || n.IsLeaf) break;
            n = p[n.CutDim] <= n.CutVal ? n.Left! : n.Right!;
        }
        return expected;
    }

    /// <summary>異常スコア(全木の平均。log2(1+期待変位) に変換して扱いやすくしている)。</summary>
    public double Score(double[] p)
    {
        if (_trees.Count == 0) throw new InvalidOperationException("未学習のモデルです");
        double s = 0;
        foreach (var t in _trees) s += TreeScore(t, p);
        return Math.Log2(1 + s / _trees.Count);
    }
}

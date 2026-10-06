namespace AutoSim.Core;

/// <summary>どの情報源で障害物を知ったか。</summary>
public enum MapSource : byte { Free = 0, Prior = 1, Lidar = 2, Drone = 3 }

/// <summary>
/// 占有格子地図(0.5m セル)と A* 経路計画。
/// 障害物は「車体半径 + 安全余裕」だけ膨張(インフレーション)させて登録するので、
/// 計画上は車体を点として扱える(ロボティクスの標準的な手法。ArduPilot の Dijkstra 回避も同じ考え方)。
/// </summary>
public sealed class OccupancyGrid
{
    public double Cell { get; } = 0.5;
    public double Half { get; }
    public int Size { get; }
    private readonly MapSource[] _cells;
    /// <summary>膨張前の「実際に検出された点」。描画用。</summary>
    public MapSource[] Raw { get; }
    public int Version { get; private set; }

    public OccupancyGrid(double halfSize)
    {
        Half = halfSize; Size = (int)(2 * halfSize / Cell);
        _cells = new MapSource[Size * Size]; Raw = new MapSource[Size * Size];
    }

    public void Clear() { Array.Clear(_cells); Array.Clear(Raw); Version++; }
    public (int r, int c) ToCell(double n, double e) => ((int)Math.Floor((n + Half) / Cell), (int)Math.Floor((e + Half) / Cell));
    public (double n, double e) ToWorld(int r, int c) => (r * Cell - Half + Cell / 2, c * Cell - Half + Cell / 2);
    public bool In(int r, int c) => r >= 0 && c >= 0 && r < Size && c < Size;
    public bool Blocked(int r, int c) => !In(r, c) || _cells[r * Size + c] != MapSource.Free;
    public MapSource At(int r, int c) => In(r, c) ? _cells[r * Size + c] : MapSource.Prior;

    /// <summary>点(n,e)を半径 inflate で膨張して登録。新たに塞がったセルがあれば true。</summary>
    public bool MarkPoint(double n, double e, double inflate, MapSource src)
    {
        var (r0, c0) = ToCell(n, e);
        if (In(r0, c0) && Raw[r0 * Size + c0] == MapSource.Free) Raw[r0 * Size + c0] = src;
        int k = (int)Math.Ceiling(inflate / Cell);
        bool changed = false;
        for (int dr = -k; dr <= k; dr++)
            for (int dc = -k; dc <= k; dc++)
            {
                int r = r0 + dr, c = c0 + dc;
                if (!In(r, c) || (dr * dr + dc * dc) * Cell * Cell > inflate * inflate + 1e-9) continue;
                if (_cells[r * Size + c] == MapSource.Free) { _cells[r * Size + c] = src; changed = true; }
            }
        if (changed) Version++;
        return changed;
    }

    /// <summary>障害物の形状全体を登録(事前地図やドローン空撮で形が分かっている場合)。</summary>
    public bool MarkObstacle(Obstacle o, double inflate, MapSource src, double offN = 0, double offE = 0)
    {
        bool changed = false;
        double ext = (o.Shape == ObstacleShape.Circle ? o.R : Math.Max(o.R, o.HalfE)) + inflate;
        var (r0, c0) = ToCell(o.N + offN - ext, o.E + offE - ext);
        var (r1, c1) = ToCell(o.N + offN + ext, o.E + offE + ext);
        for (int r = r0; r <= r1; r++)
            for (int c = c0; c <= c1; c++)
            {
                if (!In(r, c)) continue;
                var (n, e) = ToWorld(r, c);
                var d = o.Distance(n - offN, e - offE);
                if (d < 0 && Raw[r * Size + c] == MapSource.Free) Raw[r * Size + c] = src;
                if (d < inflate && _cells[r * Size + c] == MapSource.Free) { _cells[r * Size + c] = src; changed = true; }
            }
        if (changed) Version++;
        return changed;
    }

    /// <summary>2 点間の直線が塞がれていないか(Bresenham 風にセルを走査)。</summary>
    public bool LineFree(double n0, double e0, double n1, double e1)
    {
        var len = Math.Sqrt((n1 - n0) * (n1 - n0) + (e1 - e0) * (e1 - e0));
        int steps = Math.Max(1, (int)(len / (Cell * 0.5)));
        for (int i = 0; i <= steps; i++)
        {
            double t = (double)i / steps;
            var (r, c) = ToCell(n0 + (n1 - n0) * t, e0 + (e1 - e0) * t);
            if (Blocked(r, c)) return false;
        }
        return true;
    }

    /// <summary>
    /// A* 探索(8 近傍・オクタイル距離ヒューリスティック)→ 視線が通る点を飛ばす平滑化。
    /// 経路が見つからなければ null。開始セルが膨張領域内の場合は最寄りの空きセルから始める。
    /// </summary>
    public List<Vec3>? Plan(double sn, double se, double gn, double ge, out int expanded)
    {
        expanded = 0;
        var (sr, sc) = ToCell(sn, se);
        var (gr, gc) = ToCell(gn, ge);
        if (!In(gr, gc) || Blocked(gr, gc)) { var g2 = NearestFree(gr, gc); if (g2 is null) return null; (gr, gc) = g2.Value; }
        if (Blocked(sr, sc)) { var s2 = NearestFree(sr, sc); if (s2 is null) return null; (sr, sc) = s2.Value; }
        int start = sr * Size + sc, goal = gr * Size + gc;
        var gScore = new Dictionary<int, double> { [start] = 0 };
        var came = new Dictionary<int, int>();
        var closed = new HashSet<int>();
        var open = new PriorityQueue<int, double>();
        open.Enqueue(start, H(sr, sc, gr, gc));
        ReadOnlySpan<(int dr, int dc, double cost)> nb =
        [
            (1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
            (1, 1, Math.Sqrt(2)), (1, -1, Math.Sqrt(2)), (-1, 1, Math.Sqrt(2)), (-1, -1, Math.Sqrt(2)),
        ];
        while (open.Count > 0)
        {
            var cur = open.Dequeue();
            if (!closed.Add(cur)) continue;
            expanded++;
            if (cur == goal) break;
            int r = cur / Size, c = cur % Size;
            foreach (var (dr, dc, cost) in nb)
            {
                int nr = r + dr, nc = c + dc;
                if (Blocked(nr, nc)) continue;
                if (dr != 0 && dc != 0 && (Blocked(r + dr, c) || Blocked(r, c + dc))) continue; // 角のすり抜け禁止
                int ni = nr * Size + nc;
                var g = gScore[cur] + cost;
                if (gScore.TryGetValue(ni, out var old) && old <= g) continue;
                gScore[ni] = g; came[ni] = cur;
                open.Enqueue(ni, g + H(nr, nc, gr, gc));
            }
        }
        if (!came.ContainsKey(goal) && start != goal) return null;
        var cells = new List<int> { goal };
        while (cells[^1] != start) cells.Add(came[cells[^1]]);
        cells.Reverse();
        var pts = cells.Select(i => { var (n, e) = ToWorld(i / Size, i % Size); return new Vec3(n, e, 0); }).ToList();
        pts[0] = new Vec3(sn, se, 0);
        if (!Blocked(ToCell(gn, ge).r, ToCell(gn, ge).c)) pts[^1] = new Vec3(gn, ge, 0);
        return Smooth(pts);
    }

    private static double H(int r, int c, int gr, int gc)
    {
        int dr = Math.Abs(r - gr), dc = Math.Abs(c - gc);
        return Math.Max(dr, dc) + (Math.Sqrt(2) - 1) * Math.Min(dr, dc);
    }

    private (int, int)? NearestFree(int r0, int c0)
    {
        for (int k = 1; k < 30; k++)
            for (int dr = -k; dr <= k; dr++)
                for (int dc = -k; dc <= k; dc++)
                    if (Math.Max(Math.Abs(dr), Math.Abs(dc)) == k && !Blocked(r0 + dr, c0 + dc)) return (r0 + dr, c0 + dc);
        return null;
    }

    private List<Vec3> Smooth(List<Vec3> p)
    {
        if (p.Count < 3) return p;
        var res = new List<Vec3> { p[0] };
        int i = 0;
        while (i < p.Count - 1)
        {
            int j = p.Count - 1;
            while (j > i + 1 && !LineFree(p[i].X, p[i].Y, p[j].X, p[j].Y)) j--;
            res.Add(p[j]); i = j;
        }
        return res;
    }

    /// <summary>経路の残り区間が塞がれたか。</summary>
    public bool PathBlocked(IReadOnlyList<Vec3> path, int fromIndex, Vec3 current)
    {
        if (path.Count == 0) return false;
        var prev = current;
        int i0 = Math.Max(0, fromIndex);
        var (cr, cc) = ToCell(current.X, current.Y);
        if (Blocked(cr, cc)) { if (i0 >= path.Count) return false; prev = path[i0]; i0++; } // 自車が膨張域内なら現在地からの線は問わない
        for (int i = i0; i < path.Count; i++)
        {
            if (!LineFree(prev.X, prev.Y, path[i].X, path[i].Y)) return true;
            prev = path[i];
        }
        return false;
    }
}

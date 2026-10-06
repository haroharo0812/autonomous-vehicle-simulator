using AutoSim.Core;

namespace AutoSim.Tests;

public class RoverTests
{
    [Fact]
    public void 自転車モデル_低速の定常旋回半径は_L_割る_tan_δ()
    {
        var r = new Rover(); var w = new World(1) { HalfSize = 1000 };
        r.Reset(0, 0, 0);
        r.SteerCmd = 0.5; // 14°
        double sumYaw = 0, n = 0;
        for (int i = 0; i < 400 * 6; i++)
        {
            r.ThrottleCmd = 0.3 * MathUtil.Clamp(1 - r.Speed, 0, 1) + 0.1;
            r.Step(0.0025, w);
            if (i > 400 * 3) { sumYaw += r.YawRate / Math.Max(r.Speed, 1e-6); n++; }
        }
        var radius = n / sumYaw;
        var expected = r.P.Wheelbase / Math.Tan(MathUtil.Rad(14));
        Assert.Equal(expected, radius, 2);
        Assert.False(r.Sliding);
    }

    [Fact]
    public void 自転車モデル_高速急旋回は摩擦限界で頭打ち()
    {
        var r = new Rover(); var w = new World(1) { HalfSize = 1000 };
        r.Reset(0, 0, 0);
        r.ThrottleCmd = 1;
        for (int i = 0; i < 400 * 3; i++) r.Step(0.0025, w);
        r.SteerCmd = 1;
        for (int i = 0; i < 200; i++) r.Step(0.0025, w);
        Assert.True(r.Sliding);
        Assert.True(Math.Abs(r.LatAccel) <= r.P.Mu * MathUtil.G + 1e-6);
    }

    [Fact]
    public void Pwm_ArduPilot_既定範囲()
    {
        var r = new Rover();
        r.SteerCmd = 0; r.ThrottleCmd = 0; Assert.Equal(1500, r.SteerPwm); Assert.Equal(1500, r.ThrottlePwm);
        r.SteerCmd = 1; r.ThrottleCmd = -1; Assert.Equal(1900, r.SteerPwm); Assert.Equal(1100, r.ThrottlePwm);
    }

    [Fact]
    public void AStar_壁を回り込み_膨張域に入らない()
    {
        var g = new OccupancyGrid(50);
        var wall = new Obstacle { Name = "壁", Shape = ObstacleShape.Box, N = 0, E = 0, R = 0.5, HalfE = 20 };
        g.MarkObstacle(wall, 0.9, MapSource.Prior);
        var path = g.Plan(-20, 0, 20, 0, out var exp);
        Assert.NotNull(path);
        Assert.True(exp > 0);
        for (int i = 1; i < path!.Count; i++) Assert.True(g.LineFree(path[i - 1].X, path[i - 1].Y, path[i].X, path[i].Y));
        double len = 0; for (int i = 1; i < path.Count; i++) len += (path[i] - path[i - 1]).LengthXY;
        Assert.True(len > 40 && len < 75, $"経路長 {len:F1}");
        Assert.True(path.Count <= 6, "平滑化で点が間引かれている");
    }

    [Fact]
    public void AStar_完全に囲まれていれば失敗()
    {
        var g = new OccupancyGrid(30);
        foreach (var (n, e, hn, he) in new[] { (5.0, 0.0, 0.5, 6.0), (-5.0, 0.0, 0.5, 6.0), (0.0, 5.0, 6.0, 0.5), (0.0, -5.0, 6.0, 0.5) })
            g.MarkObstacle(new Obstacle { Name = "囲い", Shape = ObstacleShape.Box, N = n, E = e, R = hn, HalfE = he }, 0.5, MapSource.Prior);
        Assert.Null(g.Plan(0, 0, 20, 20, out _));
    }

    [Fact]
    public void Lidar_円柱までの距離を測る()
    {
        var w = new World(1);
        w.Obstacles.Add(new Obstacle { Name = "柱", Shape = ObstacleShape.Circle, N = 10, E = 0, R = 1 });
        var l = new Lidar2D(1);
        l.Update(0.2, w, 0, 0, 0);
        var front = l.Scan.First(h => Math.Abs(h.Bearing) < 1e-9);
        Assert.True(front.Hit);
        Assert.Equal(9, front.Range, 1);
        Assert.False(l.Scan.First(h => Math.Abs(h.Bearing - Math.PI / 2) < 1e-9).Hit);
    }

    [Fact]
    public void PurePursuit_向きがずれた状態から経路に乗り横ずれが収束する()
    {
        var sim = new Simulation(Scenarios.Free);
        var r = sim.Rover;
        r.Reset(new Vec3(-70, -60, 0), MathUtil.Rad(35), sim.World); // 経路(真北)に対し 35° 右を向けて開始
        r.Waypoints.Add(new Vec3(-25, -60, 0));
        for (int i = 0; i < 800; i++) sim.Step();
        r.CmdAuto();
        double maxEarly = 0, maxLate = 0;
        for (int i = 0; i < 400 * 12; i++)
        {
            sim.Step();
            if (i < 400 * 3) maxEarly = Math.Max(maxEarly, r.CrossTrack);
            else if (i > 400 * 6) maxLate = Math.Max(maxLate, r.CrossTrack);
        }
        Assert.True(maxEarly > 0.3, $"初期の横ずれ {maxEarly:F2}m(向きのずれで一度膨らむ)");
        Assert.True(maxLate < 0.1, $"6 秒以降の横ずれ {maxLate:F2}m");
    }

    [Fact]
    public void PurePursuit_曲率は_2x_割る_Ld二乗()
    {
        var sim = new Simulation(Scenarios.Free);
        var r = sim.Rover;
        r.Reset(new Vec3(-70, -60, 0), 0, sim.World);
        r.Waypoints.Add(new Vec3(-50, -50, 0));
        for (int i = 0; i < 800; i++) sim.Step();
        r.CmdAuto();
        sim.Step();
        var la = r.LookaheadPoint!.Value - r.Est.Pos;
        var l2 = la.X * la.X + la.Y * la.Y;
        Assert.Equal(2 * r.LateralOffset / l2, r.Curvature, 9);
        Assert.True(r.Curvature > 0, "東(右)側の目標へは右旋回(正の曲率)");
    }

    [Fact]
    public void ローバー_未知障害物を回避して全ウェイポイントに到達()
    {
        var sim = new Simulation(Scenarios.RoverAvoid);
        sim.RequestStart();
        for (int i = 0; i < 400 * 170; i++) sim.Step();
        var r = sim.Rover;
        Assert.False(r.Body.Crashed, r.Body.CrashReason);
        Assert.Equal(RoverMode.Hold, r.Mode);
        Assert.Equal(3, r.WpIndex);
        Assert.True(r.Replans >= 3, "LiDAR による再計画が起きている");
        Assert.Contains(r.Map.Raw, c => c == MapSource.Lidar);
    }

    [Fact]
    public void 協調_ドローン情報でLiDAR圏外から再計画しゴールする()
    {
        var sim = new Simulation(Scenarios.Coop);
        sim.RequestStart();
        double firstCoopReplan = -1, roverDistAtReplan = -1;
        var wall = sim.World.Obstacles.First(o => o.Name == "長い塀");
        sim.EventLogged += e =>
        {
            if (firstCoopReplan < 0 && e.Text.Contains("ドローンから「長い塀」"))
            {
                firstCoopReplan = e.Time;
                roverDistAtReplan = wall.Distance(sim.Rover.Body.N, sim.Rover.Body.E);
            }
        };
        for (int i = 0; i < 400 * 110; i++) sim.Step();
        Assert.True(firstCoopReplan > 0, "ドローンからの情報で再計画していない");
        Assert.True(roverDistAtReplan > sim.Rover.Lidar.MaxRange, $"再計画時の壁までの距離 {roverDistAtReplan:F1}m(LiDAR 圏外のはず)");
        Assert.False(sim.Rover.Body.Crashed, sim.Rover.Body.CrashReason);
        Assert.Contains(sim.Events, e => e.Text.Contains("ミッション完了") && e.Vehicle == RoverAutopilot.Name);
        Assert.Contains(sim.Rover.Map.Raw, c => c == MapSource.Drone);
    }
}

using AutoSim.Core;

namespace AutoSim.Tests;

/// <summary>フェイルセーフ(PX4 Safety Configuration の既定値に合わせた判定)。</summary>
public class FailsafeTests
{
    private static Simulation Airborne(double alt = 15)
    {
        var sim = new Simulation(Scenarios.Free);
        for (int i = 0; i < 800; i++) sim.Step();
        sim.Drone.TakeoffAlt = alt;
        sim.Drone.CmdTakeoff();
        for (int i = 0; i < 400 * 15; i++) sim.Step();
        Assert.Equal(DroneMode.Hold, sim.Drone.Mode);
        return sim;
    }

    private static void Run(Simulation s, double sec) { for (int i = 0; i < (int)(sec * 400); i++) s.Step(); }

    [Fact]
    public void RC喪失_0点5秒で_RETURN()
    {
        var sim = Airborne();
        sim.Drone.RcLinkLost = true;
        Run(sim, 0.4);
        Assert.Equal(DroneMode.Hold, sim.Drone.Mode);
        Run(sim, 0.2);
        Assert.Equal(DroneMode.Return, sim.Drone.Mode);
        Run(sim, 60);
        Assert.Equal(DroneMode.Disarmed, sim.Drone.Mode); // 帰還して着陸
    }

    [Fact]
    public void RC喪失_地上では即ディスアーム()
    {
        var sim = new Simulation(Scenarios.Free);
        Run(sim, 2);
        Assert.True(sim.Drone.Arm());
        sim.Drone.RcLinkLost = true;
        Run(sim, 1);
        Assert.Equal(DroneMode.Disarmed, sim.Drone.Mode);
    }

    [Fact]
    public void 電池_10パーセントで_RETURN_5パーセントで_LAND()
    {
        var sim = Airborne(25);
        sim.Drone.Battery.ForceRemaining(0.19);
        Run(sim, 0.1);
        Assert.Equal(DroneMode.Hold, sim.Drone.Mode); // 20% 未満は警告のみ
        Assert.Contains(sim.Events, e => e.Text.Contains("BAT_LOW_THR"));
        sim.Drone.Battery.ForceRemaining(0.09);
        Run(sim, 0.1);
        Assert.Equal(DroneMode.Return, sim.Drone.Mode);
        sim.Drone.Battery.ForceRemaining(0.04);
        Run(sim, 0.1);
        Assert.Equal(DroneMode.Land, sim.Drone.Mode);
        // 重い方へ移った後は、条件が戻っても軽い動作へは戻らない
        sim.Drone.Battery.ForceRemaining(0.5);
        Run(sim, 1);
        Assert.Equal(DroneMode.Land, sim.Drone.Mode);
    }

    [Fact]
    public void ジオフェンス逸脱で_RETURN()
    {
        var sim = new Simulation(Scenarios.Failsafe);
        sim.RequestStart();
        Run(sim, 60);
        Assert.Contains(sim.Events, e => e.Text.Contains("ジオフェンス逸脱 → RETURN"));
        var maxDist = sim.DroneTrail.Max(p => (p - sim.Drone.Home).LengthXY);
        Assert.True(maxDist < sim.World.Fence.MaxHorizontal + 15, $"最大 {maxDist:F1}m");
    }

    [Fact]
    public void GPS喪失_推定が破綻したら_LAND()
    {
        var sim = Airborne();
        sim.Drone.Gps.Condition = GpsCondition.Lost;
        Run(sim, 30);
        Assert.Contains(sim.Events, e => e.Text.Contains("位置推定破綻"));
        Assert.True(sim.Drone.Mode is DroneMode.Land or DroneMode.Disarmed);
    }

    [Fact]
    public void GPS精度低下_マルチパスのジャンプはゲートで棄却される()
    {
        var sim = Airborne();
        sim.Drone.Gps.Condition = GpsCondition.Degraded;
        Run(sim, 60);
        Assert.True(sim.Drone.Gps.Jumps > 0);
        Assert.True(sim.Drone.Est.GpsRejected > 0);
        Assert.True((sim.Drone.Est.Pos - sim.Drone.Body.Pos).LengthXY < 6);
        Assert.False(sim.Drone.Body.Crashed);
    }

    [Fact]
    public void アーム前チェック_GPS精度不足ではアームできない()
    {
        var sim = new Simulation(Scenarios.Free);
        sim.Drone.Gps.Condition = GpsCondition.Degraded;
        Run(sim, 2);
        Assert.False(sim.Drone.Arm());
        Assert.Contains(sim.Events, e => e.Text.StartsWith("Preflight Fail"));
    }

    [Fact]
    public void モーター故障で墜落を検知してモーター停止()
    {
        var sim = Airborne();
        sim.Drone.Body.MotorFailed[0] = true;
        Run(sim, 10);
        Assert.Equal(DroneMode.Crashed, sim.Drone.Mode);
        Assert.All(sim.Drone.Body.MotorOut, u => Assert.Equal(0, u));
    }

    [Fact]
    public void ローバー_RC喪失でHOLD_LiDAR故障でHOLD()
    {
        var sim = new Simulation(Scenarios.RoverAvoid);
        sim.RequestStart();
        Run(sim, 8);
        Assert.Equal(RoverMode.Auto, sim.Rover.Mode);
        sim.Rover.RcLinkLost = true;
        Run(sim, 2);
        Assert.Equal(RoverMode.Hold, sim.Rover.Mode);
        sim.Rover.RcLinkLost = false;
        sim.Rover.CmdAuto();
        Run(sim, 1);
        sim.Rover.Lidar.Failed = true;
        Run(sim, 0.5);
        Assert.Equal(RoverMode.Hold, sim.Rover.Mode);
    }

    [Fact]
    public void ローバー_低電圧が10秒続いたらRTL()
    {
        var sim = new Simulation(Scenarios.RoverAvoid);
        sim.RequestStart();
        Run(sim, 5);
        sim.Rover.Battery.ForceRemaining(0.02);
        Run(sim, 9);
        Assert.Equal(RoverMode.Auto, sim.Rover.Mode);
        Run(sim, 2);
        Assert.Equal(RoverMode.Rtl, sim.Rover.Mode);
    }

    [Fact]
    public void 全シナリオが例外なく動き_同じシードなら同じ結果()
    {
        foreach (var sc in Scenarios.All)
        {
            var a = new Simulation(sc, 3); var b = new Simulation(sc, 3);
            a.RequestStart(); b.RequestStart();
            Run(a, 20); Run(b, 20);
            Assert.Equal(a.Drone.Body.Pos, b.Drone.Body.Pos);
            Assert.Equal(a.Rover.Body.Pos, b.Rover.Body.Pos);
        }
    }
}

using AutoSim.Core;

namespace AutoSim.Tests;

public class ControlTests
{
    [Fact]
    public void Pid_積分はクランプされ飽和中は増えない()
    {
        var p = new Pid(1, 10, 0, 2, 100);
        for (int i = 0; i < 1000; i++) p.Update(10, 0, 0.01);
        Assert.Equal(2, p.Integrator, 6);
        var p2 = new Pid(1, 10, 0, 100, 100);
        for (int i = 0; i < 100; i++) p2.Update(10, 0, 0.01, 0, saturated: true);
        Assert.Equal(0, p2.Integrator);
    }

    [Fact]
    public void Pid_D項は目標のステップで跳ねない()
    {
        var p = new Pid(0, 0, 5, 1, 100);
        p.Update(0, 0, 0.01);
        var o = p.Update(100, 0, 0.01); // 目標だけ急変
        Assert.Equal(0, o, 6);
    }

    [Fact]
    public void Mixer_各軸のトルクで正しいモーターが強まる()
    {
        var q = new Quadcopter(); var c = new QuadController(q);
        var hover = q.P.Mass * MathUtil.G;
        // ヨー正(上から見て時計回り)→ CCW の M1・M2 が強まる
        c.Mix(hover, new Vec3(0, 0, 0.05));
        Assert.True(q.MotorCmd[0] > q.MotorCmd[2] && q.MotorCmd[1] > q.MotorCmd[3]);
        // ロール正(右下げ)→ 左側の M2(左後)・M3(左前)が強まる
        c.Mix(hover, new Vec3(0.2, 0, 0));
        Assert.True(q.MotorCmd[1] > q.MotorCmd[0] && q.MotorCmd[2] > q.MotorCmd[3]);
        // ピッチ正(機首上げ)→ 前の M1・M3 が強まる
        c.Mix(hover, new Vec3(0, 0.2, 0));
        Assert.True(q.MotorCmd[0] > q.MotorCmd[1] && q.MotorCmd[2] > q.MotorCmd[3]);
    }

    [Fact]
    public void Mixer_飽和時はヨーを削って姿勢を守る()
    {
        var q = new Quadcopter(); var c = new QuadController(q);
        c.Mix(4 * q.P.MaxThrust * 0.9, new Vec3(0.3, 0, 0.5));
        Assert.True(c.Saturated);
        Assert.All(q.MotorCmd, u => Assert.InRange(u, 0, 1));
        Assert.True(q.MotorCmd[1] > q.MotorCmd[0]); // ロールの向きは保たれている
    }

    [Fact]
    public void 物理_ホバリング推力で浮いたまま静止する()
    {
        var q = new Quadcopter(); var w = new World(1);
        q.Reset(new Vec3(0, 0, -10), 0);
        // 空中から開始するため OnGround を解除
        for (int i = 0; i < 4; i++) q.MotorCmd[i] = q.P.HoverThrottle * 1.2;
        q.Step(0.0025, Vec3.Zero, w);
        for (int i = 0; i < 4; i++) { q.MotorCmd[i] = q.P.HoverThrottle; q.MotorOut[i] = q.P.HoverThrottle; }
        var z0 = q.Pos.Z;
        for (int k = 0; k < 400; k++) q.Step(0.0025, Vec3.Zero, w);
        Assert.InRange(q.Pos.Z - z0, -0.05, 0.05);
        Assert.InRange(q.P.HoverThrottle, 0.4, 0.46);
    }

    [Fact]
    public void ドローン_離陸して指定高度で保持する()
    {
        var sim = new Simulation(Scenarios.Free);
        for (int i = 0; i < 800; i++) sim.Step();
        sim.Drone.TakeoffAlt = 12;
        sim.Drone.CmdTakeoff();
        for (int i = 0; i < 400 * 20; i++) sim.Step();
        Assert.Equal(DroneMode.Hold, sim.Drone.Mode);
        Assert.InRange(sim.Drone.Body.AltitudeUp, 11.3, 12.7);
        Assert.True((sim.Drone.Body.Pos - sim.Drone.Home).LengthXY < 1.5);
    }

    [Fact]
    public void ドローン_風があっても位置を保持し風上へ傾く()
    {
        var sim = new Simulation(Scenarios.Free);
        sim.World.Wind.SpeedMs = 6; sim.World.Wind.FromDeg = 270; // 西風 = 東へ流される
        for (int i = 0; i < 800; i++) sim.Step();
        sim.Drone.CmdTakeoff();
        for (int i = 0; i < 400 * 30; i++) sim.Step();
        var b = sim.Drone.Body;
        Assert.True((b.Pos - new Vec3(sim.Drone.Home.X, sim.Drone.Home.Y, b.Pos.Z)).LengthXY < 2.0);
        // 機首は北のまま → 西へ傾けるにはロール負(左下げ)
        Assert.True(MathUtil.Deg(b.Roll) < -3);
    }

    [Fact]
    public void ドローン_ミッション全体を完了して着陸する()
    {
        var sim = new Simulation(Scenarios.DroneBasic);
        sim.RequestStart();
        for (int i = 0; i < 400 * 200; i++) sim.Step();
        var d = sim.Drone;
        Assert.Equal(DroneMode.Disarmed, d.Mode);
        Assert.False(d.Body.Crashed);
        Assert.True((d.Body.Pos - d.Home).LengthXY < 3, $"着陸位置 {d.Body.Pos}");
        Assert.Contains(sim.Events, e => e.Text.Contains("着陸検知"));
        Assert.Contains(sim.Events, e => e.Text.Contains("ミッション項目 6"));
    }

    [Fact]
    public void 推定器_外れ値はゲートで棄却される()
    {
        var k = new AxisKalman();
        k.Reset(0, 0, 0.25, 0.01);
        k.Fuse(0.1, 0.25, false, 5, out _, out var rej1);
        Assert.False(rej1);
        var ratio = k.Fuse(15, 0.25, false, 5, out var innov, out var rej2);
        Assert.True(rej2);
        Assert.True(ratio > 1);
        Assert.InRange(k.P, -0.2, 0.3); // ジャンプした観測は反映されない
    }

    [Fact]
    public void 推定器_観測が無いと不確かさが時間とともに増える()
    {
        var k = new AxisKalman();
        k.Reset(0, 0, 0.25, 0.01);
        var s0 = k.PosStd;
        for (int i = 0; i < 400 * 10; i++) k.Predict(0, 0.0025);
        Assert.True(k.PosStd > s0 * 5);
    }

    [Fact]
    public void Battery_開放電圧は単調で電流で電圧が下がる()
    {
        double prev = 0;
        for (double s = 0; s <= 1.0001; s += 0.05) { var v = Battery.CellOcv(s); Assert.True(v >= prev); prev = v; }
        Assert.Equal(4.2, Battery.CellOcv(1), 3);
        var b = new Battery(4, 5000, 0.035);
        b.Update(0, 0.01); var v0 = b.Voltage;
        b.Update(40, 0.01);
        Assert.True(v0 - b.Voltage > 1.3); // 40A × 35mΩ = 1.4V のサグ
    }

    [Fact]
    public void GeoRef_往復で元に戻る()
    {
        var g = new GeoRef(35.9, 139.9, 20);
        var (lat, lon) = g.ToLatLon(123.4, -56.7);
        var (n, e) = g.ToLocal(lat, lon);
        Assert.Equal(123.4, n, 6); Assert.Equal(-56.7, e, 6);
        Assert.Equal(35.9 + 123.4 / 111319.49, lat, 4);
    }

    [Fact]
    public void 回転_機体座標とNEDの往復()
    {
        var v = new Vec3(1, 2, 3);
        var n = MathUtil.BodyToNed(v, 0.3, -0.2, 1.1);
        var b = MathUtil.NedToBody(n, 0.3, -0.2, 1.1);
        Assert.Equal(v.X, b.X, 9); Assert.Equal(v.Y, b.Y, 9); Assert.Equal(v.Z, b.Z, 9);
        // ヨー 90°(東向き)で機首方向は東
        var f = MathUtil.BodyToNed(new Vec3(1, 0, 0), 0, 0, Math.PI / 2);
        Assert.Equal(1, f.Y, 9);
    }
}

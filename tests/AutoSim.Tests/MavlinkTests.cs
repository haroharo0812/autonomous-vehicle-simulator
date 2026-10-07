using System.Text;
using AutoSim.Core;

namespace AutoSim.Tests;

/// <summary>MAVLink 2 の組立・解析。期待値のバイト列は公式 Python 実装 pymavlink 2.4.50 で生成したもの。</summary>
public class MavlinkTests
{
    private static string Hex(byte[] b) => Convert.ToHexString(b).ToLowerInvariant();

    [Fact]
    public void Crc16Mcrf4xx_標準チェック値()
    {
        // CRC-16/MCRF4XX の "123456789" に対するチェック値は 0x6F91
        Assert.Equal(0x6F91, Mavlink.Crc(Encoding.ASCII.GetBytes("123456789")));
    }

    [Fact]
    public void Heartbeat_pymavlink_とバイト一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.Heartbeat, 7, 1, 1, new Dictionary<string, object>
        {
            ["custom_mode"] = (4u << 16) | (4u << 24), ["type"] = (byte)2, ["autopilot"] = (byte)12,
            ["base_mode"] = (byte)0x99, ["system_status"] = (byte)4, ["mavlink_version"] = (byte)3,
        });
        Assert.Equal("fd09000007010100000000000404020c990403f161", Hex(f));
    }

    [Fact]
    public void Attitude_末尾ゼロ切り詰めを含めて一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.Attitude, 8, 1, 1, new Dictionary<string, object>
        {
            ["time_boot_ms"] = 123456u, ["roll"] = 0.1, ["pitch"] = -0.2, ["yaw"] = 1.5,
            ["rollspeed"] = 0.01, ["pitchspeed"] = -0.02, ["yawspeed"] = 0.0,
        });
        Assert.Equal("fd1800000801011e000040e20100cdcccc3dcdcc4cbe0000c03f0ad7233c0ad7a3bcd342", Hex(f));
        Assert.Equal(24, f[1]); // 定義 28 バイトから yawspeed=0 の 4 バイトが切り詰められる
    }

    [Fact]
    public void ServoOutputRaw_一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.ServoOutputRaw, 200, 2, 1, new Dictionary<string, object>
        {
            ["time_usec"] = 5000000u, ["servo1_raw"] = (ushort)1500, ["servo3_raw"] = (ushort)1700, ["port"] = (byte)0,
        });
        Assert.Equal("fd0a0000c80201240000404b4c00dc050000a406c5fe", Hex(f));
    }

    [Fact]
    public void StatusText_一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.StatusText, 201, 2, 1, new Dictionary<string, object> { ["severity"] = (byte)4, ["text"] = "Hello MAV" });
        Assert.Equal("fd0a0000c90201fd00000448656c6c6f204d41563619", Hex(f));
    }

    [Fact]
    public void Vibration_pymavlink_とバイト一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.Vibration, 4, 1, 1, new Dictionary<string, object>
        {
            ["time_usec"] = 1000000ul, ["vibration_x"] = 12.5, ["vibration_y"] = 11.0, ["vibration_z"] = 20.25,
            ["clipping_0"] = 0u, ["clipping_1"] = 0u, ["clipping_2"] = 3u,
        });
        Assert.Equal("fd1d0000040101f1000040420f000000000000004841000030410000a24100000000000000000365b8", Hex(f));
    }

    [Fact]
    public void EscTelemetry1To4_ArduPilot方言_pymavlink_とバイト一致()
    {
        var f = Mavlink.BuildFrame(Mavlink.EscTelemetry1To4, 3, 1, 1, new Dictionary<string, object>
        {
            ["temperature"] = new byte[] { 40, 41, 42, 43 }, ["voltage"] = new ushort[] { 1500, 1500, 1499, 1498 },
            ["current"] = new ushort[] { 350, 360, 355, 340 }, ["totalcurrent"] = new ushort[] { 100, 101, 102, 103 },
            ["rpm"] = new ushort[] { 7000, 7100, 6900, 7050 }, ["count"] = new ushort[] { 10, 10, 10, 10 },
        });
        Assert.Equal("fd2c0000030101162b00dc05dc05db05da055e016801630154016400650066006700581bbc1bf41a8a1b0a000a000a000a0028292a2bcdf5", Hex(f));
    }

    [Fact]
    public void CrcExtra_pymavlink_の定義と一致()
    {
        var expected = new Dictionary<uint, byte> { [0] = 50, [1] = 124, [24] = 24, [30] = 39, [33] = 104, [36] = 222, [42] = 28, [74] = 20, [241] = 90, [253] = 83, [330] = 23, [11030] = 144 };
        foreach (var d in Mavlink.All) Assert.Equal(expected[d.Id], d.CrcExtra);
    }

    [Fact]
    public void 解析で元の値に戻る()
    {
        var f = Mavlink.BuildFrame(Mavlink.GlobalPositionInt, 1, 1, 1, new Dictionary<string, object>
        {
            ["time_boot_ms"] = 1000u, ["lat"] = 359000000, ["lon"] = 1399000000, ["alt"] = 45000, ["relative_alt"] = 25000,
            ["vx"] = (short)-120, ["vy"] = (short)300, ["vz"] = (short)0, ["hdg"] = (ushort)9000,
        });
        var p = Mavlink.Parse(f);
        Assert.NotNull(p);
        Assert.Equal("GLOBAL_POSITION_INT", p!.Value.def.Name);
        Assert.Equal(1399000000, p.Value.values["lon"]);
        Assert.Equal((short)-120, p.Value.values["vx"]);
        Assert.Equal((ushort)9000, p.Value.values["hdg"]);
    }

    [Fact]
    public void 一バイト壊れると_CRC_で棄却()
    {
        var f = Mavlink.BuildFrame(Mavlink.Heartbeat, 0, 1, 1, new Dictionary<string, object> { ["type"] = (byte)2 });
        f[12] ^= 0x01;
        Assert.Null(Mavlink.Parse(f));
    }

    [Fact]
    public void 全ゼロでもペイロードは1バイト残す()
    {
        var f = Mavlink.BuildFrame(Mavlink.MissionCurrent, 0, 1, 1, new Dictionary<string, object> { ["seq"] = (ushort)0 });
        Assert.Equal(1, f[1]);
        Assert.NotNull(Mavlink.Parse(f));
    }

    [Fact]
    public void ObstacleDistance_72本の配列を往復()
    {
        var d = new ushort[72];
        for (int i = 0; i < 72; i++) d[i] = (ushort)(100 + i);
        var f = Mavlink.BuildFrame(Mavlink.ObstacleDistance, 0, 2, 1, new Dictionary<string, object> { ["time_usec"] = 1ul, ["distances"] = d, ["max_distance"] = (ushort)1200, ["increment"] = (byte)5 });
        var p = Mavlink.Parse(f)!.Value;
        var arr = (object[])p.values["distances"];
        Assert.Equal(72, arr.Length);
        Assert.Equal((ushort)171, arr[71]);
        Assert.Equal(158, Mavlink.ObstacleDistance.Length);
    }

    [Fact]
    public void シミュレーションが出すフレームは全て解析できる()
    {
        var sim = new Simulation(Scenarios.Coop);
        sim.RequestStart();
        for (int i = 0; i < 400 * 30; i++) sim.Step();
        Assert.True(sim.FrameTotal > 500);
        Assert.All(sim.Frames, f => Assert.NotNull(Mavlink.Parse(f.Bytes)));
        // STATUSTEXT は 50 バイト以内に UTF-8 の文字境界で切られている
        foreach (var f in sim.Frames.Where(f => f.Def == Mavlink.StatusText))
            Assert.True(Encoding.UTF8.GetByteCount((string)f.Values["text"]) <= 50);
        // シーケンス番号は送信元ごとに連番
        var seq1 = sim.Frames.Where(f => f.SysId == 1).Select(f => (int)f.Seq).ToList();
        for (int i = 1; i < seq1.Count; i++) Assert.Equal((seq1[i - 1] + 1) % 256, seq1[i]);
    }
}

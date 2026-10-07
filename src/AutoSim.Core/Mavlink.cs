using System.Buffers.Binary;
using System.Text;

namespace AutoSim.Core;

public enum FType { U8, I8, U16, I16, U32, I32, U64, F32, Char }

public sealed record MavField(string Name, FType Type, int Count = 1)
{
    public int Size => Count * Type switch { FType.U8 or FType.I8 or FType.Char => 1, FType.U16 or FType.I16 => 2, FType.U32 or FType.I32 or FType.F32 => 4, _ => 8 };
}

/// <summary>
/// メッセージ定義。Fields は「ワイヤ順」(型サイズの大きい順に並べ替えた後の順。拡張フィールドは含めない)。
/// CrcExtra は common.xml の定義から算出される値で、送受信側の定義不一致を CRC で検出するために使う。
/// </summary>
public sealed record MavMsgDef(uint Id, string Name, byte CrcExtra, MavField[] Fields)
{
    public int Length => Fields.Sum(f => f.Size);
}

public sealed record MavFrame(double Time, byte Seq, byte SysId, byte CompId, MavMsgDef Def, byte[] Bytes, Dictionary<string, object> Values)
{
    public string Hex => Convert.ToHexString(Bytes).ToLowerInvariant() is var h ? string.Join(' ', Enumerable.Range(0, h.Length / 2).Select(i => h.Substring(i * 2, 2))) : "";
}

/// <summary>
/// MAVLink 2 のフレーム組立と解析。
///   [0]=0xFD STX, [1]=ペイロード長, [2]=incompat_flags, [3]=compat_flags, [4]=seq, [5]=sysid, [6]=compid,
///   [7..9]=msgid(24bit リトルエンディアン), ペイロード(末尾の 0 は切り詰め), CRC(2byte, CRC-16/MCRF4XX)
/// CRC は STX を除くヘッダー+ペイロードに対して計算し、最後に CRC_EXTRA を 1 バイト加える。
/// </summary>
public static class Mavlink
{
    public static readonly MavMsgDef Heartbeat = new(0, "HEARTBEAT", 50,
    [
        new("custom_mode", FType.U32), new("type", FType.U8), new("autopilot", FType.U8),
        new("base_mode", FType.U8), new("system_status", FType.U8), new("mavlink_version", FType.U8),
    ]);
    public static readonly MavMsgDef SysStatus = new(1, "SYS_STATUS", 124,
    [
        new("onboard_control_sensors_present", FType.U32), new("onboard_control_sensors_enabled", FType.U32),
        new("onboard_control_sensors_health", FType.U32), new("load", FType.U16), new("voltage_battery", FType.U16),
        new("current_battery", FType.I16), new("drop_rate_comm", FType.U16), new("errors_comm", FType.U16),
        new("errors_count1", FType.U16), new("errors_count2", FType.U16), new("errors_count3", FType.U16),
        new("errors_count4", FType.U16), new("battery_remaining", FType.I8),
    ]);
    public static readonly MavMsgDef GpsRawInt = new(24, "GPS_RAW_INT", 24,
    [
        new("time_usec", FType.U64), new("lat", FType.I32), new("lon", FType.I32), new("alt", FType.I32),
        new("eph", FType.U16), new("epv", FType.U16), new("vel", FType.U16), new("cog", FType.U16),
        new("fix_type", FType.U8), new("satellites_visible", FType.U8),
    ]);
    public static readonly MavMsgDef Attitude = new(30, "ATTITUDE", 39,
    [
        new("time_boot_ms", FType.U32), new("roll", FType.F32), new("pitch", FType.F32), new("yaw", FType.F32),
        new("rollspeed", FType.F32), new("pitchspeed", FType.F32), new("yawspeed", FType.F32),
    ]);
    public static readonly MavMsgDef GlobalPositionInt = new(33, "GLOBAL_POSITION_INT", 104,
    [
        new("time_boot_ms", FType.U32), new("lat", FType.I32), new("lon", FType.I32), new("alt", FType.I32),
        new("relative_alt", FType.I32), new("vx", FType.I16), new("vy", FType.I16), new("vz", FType.I16), new("hdg", FType.U16),
    ]);
    public static readonly MavMsgDef ServoOutputRaw = new(36, "SERVO_OUTPUT_RAW", 222,
    [
        new("time_usec", FType.U32), new("servo1_raw", FType.U16), new("servo2_raw", FType.U16), new("servo3_raw", FType.U16),
        new("servo4_raw", FType.U16), new("servo5_raw", FType.U16), new("servo6_raw", FType.U16), new("servo7_raw", FType.U16),
        new("servo8_raw", FType.U16), new("port", FType.U8),
    ]);
    public static readonly MavMsgDef MissionCurrent = new(42, "MISSION_CURRENT", 28, [new("seq", FType.U16)]);
    public static readonly MavMsgDef VfrHud = new(74, "VFR_HUD", 20,
    [
        new("airspeed", FType.F32), new("groundspeed", FType.F32), new("alt", FType.F32), new("climb", FType.F32),
        new("heading", FType.I16), new("throttle", FType.U16),
    ]);
    public static readonly MavMsgDef ObstacleDistance = new(330, "OBSTACLE_DISTANCE", 23,
    [
        new("time_usec", FType.U64), new("distances", FType.U16, 72), new("min_distance", FType.U16),
        new("max_distance", FType.U16), new("sensor_type", FType.U8), new("increment", FType.U8),
    ]);
    public static readonly MavMsgDef StatusText = new(253, "STATUSTEXT", 83,
    [
        new("severity", FType.U8), new("text", FType.Char, 50),
    ]);

    public static readonly MavMsgDef Vibration = new(241, "VIBRATION", 90,
    [
        new("time_usec", FType.U64), new("vibration_x", FType.F32), new("vibration_y", FType.F32), new("vibration_z", FType.F32),
        new("clipping_0", FType.U32), new("clipping_1", FType.U32), new("clipping_2", FType.U32),
    ]);
    /// <summary>ArduPilot 方言(ardupilotmega.xml)の ESC テレメトリ。電圧 cV・電流 cA・消費 mAh・回転数 rpm・温度 ℃。</summary>
    public static readonly MavMsgDef EscTelemetry1To4 = new(11030, "ESC_TELEMETRY_1_TO_4", 144,
    [
        new("voltage", FType.U16, 4), new("current", FType.U16, 4), new("totalcurrent", FType.U16, 4),
        new("rpm", FType.U16, 4), new("count", FType.U16, 4), new("temperature", FType.U8, 4),
    ]);

    public static readonly MavMsgDef[] All = [Heartbeat, SysStatus, GpsRawInt, Attitude, GlobalPositionInt, ServoOutputRaw, MissionCurrent, VfrHud, Vibration, ObstacleDistance, StatusText, EscTelemetry1To4];

    /// <summary>CRC-16/MCRF4XX(X.25 と同じ多項式 0x1021 反転、初期値 0xFFFF)。MAVLink の crc_accumulate と同じ手順。</summary>
    public static ushort CrcAccumulate(byte b, ushort crc)
    {
        int tmp = b ^ (crc & 0xFF);
        tmp ^= (tmp << 4) & 0xFF;
        return (ushort)((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
    }
    public static ushort Crc(ReadOnlySpan<byte> data, ushort crc = 0xFFFF)
    {
        foreach (var b in data) crc = CrcAccumulate(b, crc);
        return crc;
    }

    public static byte[] EncodePayload(MavMsgDef def, IReadOnlyDictionary<string, object> v)
    {
        var buf = new byte[def.Length];
        int o = 0;
        foreach (var f in def.Fields)
        {
            v.TryGetValue(f.Name, out var val);
            if (f.Type == FType.Char)
            {
                var s = Encoding.UTF8.GetBytes(val as string ?? "");
                Array.Copy(s, 0, buf, o, Math.Min(s.Length, f.Count));
                o += f.Count; continue;
            }
            for (int k = 0; k < f.Count; k++)
            {
                object x = f.Count > 1 ? ((Array?)val)?.GetValue(k) ?? 0 : val ?? 0;
                var span = buf.AsSpan(o);
                switch (f.Type)
                {
                    case FType.U8: buf[o] = Convert.ToByte(x); o += 1; break;
                    case FType.I8: buf[o] = unchecked((byte)Convert.ToSByte(x)); o += 1; break;
                    case FType.U16: BinaryPrimitives.WriteUInt16LittleEndian(span, Convert.ToUInt16(x)); o += 2; break;
                    case FType.I16: BinaryPrimitives.WriteInt16LittleEndian(span, Convert.ToInt16(x)); o += 2; break;
                    case FType.U32: BinaryPrimitives.WriteUInt32LittleEndian(span, Convert.ToUInt32(x)); o += 4; break;
                    case FType.I32: BinaryPrimitives.WriteInt32LittleEndian(span, Convert.ToInt32(x)); o += 4; break;
                    case FType.U64: BinaryPrimitives.WriteUInt64LittleEndian(span, Convert.ToUInt64(x)); o += 8; break;
                    case FType.F32: BinaryPrimitives.WriteSingleLittleEndian(span, Convert.ToSingle(x)); o += 4; break;
                }
            }
        }
        return buf;
    }

    public static byte[] BuildFrame(MavMsgDef def, byte seq, byte sysId, byte compId, IReadOnlyDictionary<string, object> values)
    {
        var payload = EncodePayload(def, values);
        int len = payload.Length;
        while (len > 1 && payload[len - 1] == 0) len--; // MAVLink 2 のペイロード切り詰め(先頭 1 バイトは残す)
        var frame = new byte[10 + len + 2];
        frame[0] = 0xFD; frame[1] = (byte)len; frame[2] = 0; frame[3] = 0;
        frame[4] = seq; frame[5] = sysId; frame[6] = compId;
        frame[7] = (byte)(def.Id & 0xFF); frame[8] = (byte)((def.Id >> 8) & 0xFF); frame[9] = (byte)((def.Id >> 16) & 0xFF);
        Array.Copy(payload, 0, frame, 10, len);
        var crc = Crc(frame.AsSpan(1, 9 + len));
        crc = CrcAccumulate(def.CrcExtra, crc);
        frame[10 + len] = (byte)(crc & 0xFF); frame[11 + len] = (byte)(crc >> 8);
        return frame;
    }

    /// <summary>フレームを解析。CRC 不一致や未知メッセージは null。</summary>
    public static (MavMsgDef def, byte seq, byte sys, byte comp, Dictionary<string, object> values)? Parse(ReadOnlySpan<byte> f)
    {
        if (f.Length < 12 || f[0] != 0xFD) return null;
        int len = f[1];
        if (f.Length < 12 + len) return null;
        uint id = (uint)(f[7] | f[8] << 8 | f[9] << 16);
        var def = All.FirstOrDefault(d => d.Id == id);
        if (def is null) return null;
        var crc = CrcAccumulate(def.CrcExtra, Crc(f.Slice(1, 9 + len)));
        if (f[10 + len] != (crc & 0xFF) || f[11 + len] != crc >> 8) return null;
        var payload = new byte[def.Length];               // 切り詰められた 0 を復元
        f.Slice(10, Math.Min(len, def.Length)).CopyTo(payload);
        return (def, f[4], f[5], f[6], DecodePayload(def, payload));
    }

    public static Dictionary<string, object> DecodePayload(MavMsgDef def, byte[] p)
    {
        var d = new Dictionary<string, object>();
        int o = 0;
        foreach (var fld in def.Fields)
        {
            if (fld.Type == FType.Char)
            {
                d[fld.Name] = Encoding.UTF8.GetString(p, o, fld.Count).TrimEnd('\0'); o += fld.Count; continue;
            }
            var arr = new object[fld.Count];
            for (int k = 0; k < fld.Count; k++)
            {
                var s = p.AsSpan(o);
                switch (fld.Type)
                {
                    case FType.U8: arr[k] = p[o]; o += 1; break;
                    case FType.I8: arr[k] = (sbyte)p[o]; o += 1; break;
                    case FType.U16: arr[k] = BinaryPrimitives.ReadUInt16LittleEndian(s); o += 2; break;
                    case FType.I16: arr[k] = BinaryPrimitives.ReadInt16LittleEndian(s); o += 2; break;
                    case FType.U32: arr[k] = BinaryPrimitives.ReadUInt32LittleEndian(s); o += 4; break;
                    case FType.I32: arr[k] = BinaryPrimitives.ReadInt32LittleEndian(s); o += 4; break;
                    case FType.U64: arr[k] = BinaryPrimitives.ReadUInt64LittleEndian(s); o += 8; break;
                    case FType.F32: arr[k] = BinaryPrimitives.ReadSingleLittleEndian(s); o += 4; break;
                }
            }
            d[fld.Name] = fld.Count == 1 ? arr[0] : arr;
        }
        return d;
    }
}

/// <summary>機体ごとのシーケンス番号を持つ送信器。</summary>
public sealed class MavlinkTx(byte sysId, byte compId)
{
    private byte _seq;
    public byte SysId { get; } = sysId;
    public MavFrame Send(double t, MavMsgDef def, Dictionary<string, object> v)
    {
        var bytes = Mavlink.BuildFrame(def, _seq, SysId, compId, v);
        return new MavFrame(t, _seq++, SysId, compId, def, bytes, v);
    }
}

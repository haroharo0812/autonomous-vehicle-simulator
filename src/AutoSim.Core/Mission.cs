namespace AutoSim.Core;

/// <summary>MAVLink の MAV_CMD 値(common.xml)。ミッションは実機と同じくこのコマンド列で表す。</summary>
public enum MavCmd
{
    NavWaypoint = 16,
    NavReturnToLaunch = 20,
    NavLand = 21,
    NavTakeoff = 22,
}

/// <summary>ミッション項目(MISSION_ITEM_INT 相当)。N/E はホーム基準のローカル座標、Alt は相対高度(上向き正)。</summary>
public sealed record MissionItem(MavCmd Cmd, double N, double E, double Alt, double HoldS = 0)
{
    public string Label => Cmd switch
    {
        MavCmd.NavTakeoff => $"TAKEOFF {Alt:F0}m",
        MavCmd.NavWaypoint => $"WAYPOINT ({N:F0},{E:F0}) {Alt:F0}m",
        MavCmd.NavReturnToLaunch => "RETURN_TO_LAUNCH",
        MavCmd.NavLand => "LAND",
        _ => Cmd.ToString(),
    };
}

public enum Severity { Emergency = 0, Alert = 1, Critical = 2, Error = 3, Warning = 4, Notice = 5, Info = 6, Debug = 7 }

public sealed record SimEvent(double Time, string Vehicle, Severity Severity, string Text);

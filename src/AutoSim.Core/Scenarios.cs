namespace AutoSim.Core;

public sealed class Scenario
{
    public required string Id { get; init; }
    public required string Title { get; init; }
    public required string Description { get; init; }
    /// <summary>このシナリオで観察してほしい点。</summary>
    public required string[] Points { get; init; }
    public required Action<Simulation> Setup { get; init; }
    public Action<Simulation>? Tick { get; init; }
    /// <summary>開始ボタンで自動的に発行するコマンド。</summary>
    public Action<Simulation>? AutoStart { get; init; }
    public override string ToString() => Title;
}

public static class Scenarios
{
    private static Obstacle Bldg(string name, double n, double e, double hn, double he, double h, bool known = true) =>
        new() { Name = name, Shape = ObstacleShape.Box, N = n, E = e, R = hn, HalfE = he, Height = h, PreKnown = known };
    private static Obstacle Wall(string name, double n, double e, double hn, double he, bool known = false) =>
        new() { Name = name, Shape = ObstacleShape.Box, N = n, E = e, R = hn, HalfE = he, Height = 2.5, PreKnown = known };
    private static Obstacle Pole(string name, double n, double e, double r, double h, bool known = false) =>
        new() { Name = name, Shape = ObstacleShape.Circle, N = n, E = e, R = r, Height = h, PreKnown = known };

    /// <summary>共通の演習場: 管理棟・倉庫・鉄塔(すべて既知)。</summary>
    private static void Base(World w)
    {
        w.Obstacles.Add(Bldg("管理棟", 70, -65, 8, 14, 12));
        w.Obstacles.Add(Bldg("倉庫", -20, 75, 12, 9, 9));
        w.Obstacles.Add(Pole("鉄塔", 40, 40, 2.5, 45, true));
    }

    private static List<MissionItem> DroneMission() =>
    [
        new(MavCmd.NavTakeoff, 0, 0, 15),
        new(MavCmd.NavWaypoint, -70, 40, 20),
        new(MavCmd.NavWaypoint, 10, 70, 25, 3),
        new(MavCmd.NavWaypoint, 60, 0, 25),
        new(MavCmd.NavWaypoint, 0, -50, 15),
        new(MavCmd.NavReturnToLaunch, 0, 0, 0),
    ];

    public static readonly Scenario DroneBasic = new()
    {
        Id = "drone-mission",
        Title = "① ドローン: 自動ミッション飛行",
        Description = "離陸 → 4 つのウェイポイント → 帰還(RTL)→ 着陸 を自動で行います。西風 3m/s。",
        Points =
        [
            "グラフタブ: 高度の目標値(破線)に実測が追従する様子と、旋回時のロール/ピッチ目標と実測のずれ",
            "制御ブロック図: 位置→速度→姿勢→角速度→ミキサーの各段の値が外側から内側へ伝わる様子",
            "西風を受けてもコースを保つため、機体が風上側へ傾いたまま飛ぶ(ロール/ピッチが 0 にならない)",
            "RTL: 帰還高度まで上昇 → ホーム上空 → 10m まで降下 → 着陸 → 自動ディスアーム",
        ],
        Setup = s =>
        {
            Base(s.World);
            s.World.Wind.SpeedMs = 3; s.World.Wind.FromDeg = 270;
            s.Drone.Reset(new Vec3(-70, -70, 0), 0);
            s.Drone.Mission.AddRange(DroneMission());
            s.Rover.Reset(new Vec3(-75, -80, 0), 0, s.World);
        },
        AutoStart = s => s.Drone.CmdMission(),
    };

    public static readonly Scenario RoverAvoid = new()
    {
        Id = "rover-avoid",
        Title = "② ラジコンカー: 未知障害物の回避走行",
        Description = "A* で計画した経路を Pure Pursuit で追従。地図に無い壁・コーンを LiDAR で見つけ次第、再計画します。",
        Points =
        [
            "地図: 灰色の破線 = ローバーがまだ知らない障害物。LiDAR(橙の点)で見つかると地図(橙のセル)に載る",
            "経路(緑線)が塞がれた瞬間に A* で再計画される(イベントログに展開セル数)",
            "黄色の点 = Pure Pursuit の注視点。曲率 κ = 2x/l² から舵角 δ = atan(L·κ) を決める",
            "グラフ: カーブ手前で速度目標が下がる(横加速度 3m/s² 制限)/ 横方向誤差(XTE)",
        ],
        Setup = s =>
        {
            Base(s.World);
            var w = s.World;
            w.Obstacles.Add(Wall("仮設フェンス A", -30, -60, 0.5, 22));
            w.Obstacles.Add(Wall("仮設フェンス B", 30, -88, 0.5, 14));
            for (int i = 0; i < 6; i++) w.Obstacles.Add(Pole($"コーン{i + 1}", 0 + i * 2.2, -70 + (i % 2) * 3, 0.35, 0.7));
            w.Obstacles.Add(Wall("資材置き場", 55, -45, 6, 4));
            w.Obstacles.Add(Wall("作業車", 40, 20, 2.5, 1.2));
            s.Drone.Reset(new Vec3(-70, -45, 0), 0);
            s.Rover.Reset(new Vec3(-80, -70, 0), 0, w);
            s.Rover.Waypoints.AddRange([new(60, -70, 0), new(60, 20, 0), new(-40, 30, 0)]);
        },
        AutoStart = s => s.Rover.CmdAuto(),
    };

    public static readonly Scenario Coop = new()
    {
        Id = "coop-scout",
        Title = "③ 協調: ドローン先行偵察 → ローバー事前回避",
        Description = "ドローンがローバーの進路を先行して上空から撮影し、見つけた障害物を共有地図へ送ります。ローバーは LiDAR で見える前に迂回経路へ切り替えます。",
        Points =
        [
            "水色の円 = ドローン下向きカメラの撮影範囲(半径 = 高度 × tan(画角/2))",
            "紫のセル = ドローンから受け取った障害物。ローバーは LiDAR 圏外(12m 以遠)でも再計画できる",
            "②と同じ『見えてから避ける』と比べ、急ブレーキや行き止まりが減る",
            "MAVLink タブ: SYS 1(ドローン, PX4)と SYS 2(ローバー, ArduPilot)が同じリンクに流れる",
        ],
        Setup = s =>
        {
            Base(s.World);
            var w = s.World;
            w.Wind.SpeedMs = 2; w.Wind.FromDeg = 200;
            w.Obstacles.Add(Wall("長い塀", 0, -20, 0.6, 38));
            w.Obstacles.Add(Wall("倒木", 45, 2, 1.0, 9));
            w.Obstacles.Add(Wall("水たまり(進入不可)", -40, -8, 5, 5));
            for (int i = 0; i < 5; i++) w.Obstacles.Add(Pole($"杭{i + 1}", 25 + i * 1.6, -14 + i * 1.6, 0.3, 1.0));
            s.Drone.Reset(new Vec3(-85, -14, 0), 0);
            s.Drone.Mission.AddRange(
            [
                new(MavCmd.NavTakeoff, 0, 0, 25),
                new(MavCmd.NavWaypoint, -45, -12, 25),
                new(MavCmd.NavWaypoint, 0, -12, 25),
                new(MavCmd.NavWaypoint, 40, -12, 25),
                new(MavCmd.NavWaypoint, 80, -12, 25, 2),
                new(MavCmd.NavReturnToLaunch, 0, 0, 0),
            ]);
            s.Rover.Reset(new Vec3(-85, -10, 0), 0, w);
            s.Rover.Waypoints.AddRange([new(80, -10, 0)]);
            s.CoopEnabled = true;
        },
        AutoStart = s => s.Drone.CmdMission(),
        Tick = s =>
        {
            // ドローンが先行して 1 つ目の WP に着いたらローバーを発進させる
            if (s.Rover.Mode == RoverMode.Disarmed && !s.Rover.Body.Crashed && s.Drone.Mode == DroneMode.Mission && s.Drone.MissionIndex >= 2)
                s.Rover.CmdAuto();
        },
    };

    public static readonly Scenario Failsafe = new()
    {
        Id = "failsafe",
        Title = "④ フェイルセーフ演習: 強風・ジオフェンス",
        Description = "西風 8m/s(突風あり)・ジオフェンス半径 90m。ミッションの 3 点目がフェンス外にあり、逸脱で自動 RETURN します。故障注入ボタンで GPS 喪失・RC 喪失・電池急減も試せます。",
        Points =
        [
            "強風で傾きが大きくなり、スロットル(推力)も増える → 電流が増え電池の減りが速い",
            "フェンス逸脱 → RETURN。その後に『電池急減』を押すと 10% で RETURN 継続・5% で LAND に格上げ",
            "『GPS 喪失』を押すと推定位置の σ が時間とともに広がり、5m を超えると LAND。位置を保持できないので風下へ流され、鉄塔などに接触することもある",
            "フェイルセーフは重い方へだけ遷移し、軽い動作には戻らない",
        ],
        Setup = s =>
        {
            Base(s.World);
            var w = s.World;
            w.Wind.SpeedMs = 8; w.Wind.FromDeg = 270; w.Wind.Gusty = true;
            w.Fence.Enabled = true; w.Fence.MaxHorizontal = 90; w.Fence.MaxAltitude = 60;
            s.Drone.Reset(new Vec3(-40, -40, 0), 0);
            s.Drone.Battery.ForceRemaining(0.45);
            s.Drone.Mission.AddRange(
            [
                new(MavCmd.NavTakeoff, 0, 0, 20),
                new(MavCmd.NavWaypoint, 10, -40, 20),
                new(MavCmd.NavWaypoint, 10, 10, 20),
                new(MavCmd.NavWaypoint, 60, 40, 20),
                new(MavCmd.NavReturnToLaunch, 0, 0, 0),
            ]);
            s.Rover.Reset(new Vec3(-45, -45, 0), 0, w);
        },
        AutoStart = s => s.Drone.CmdMission(),
    };

    public static readonly Scenario Free = new()
    {
        Id = "free",
        Title = "⑤ 自由演習(地図クリックで経路作成)",
        Description = "地図を左クリックするとウェイポイントを追加します(右上の『追加先』で機体を選択)。右クリックで最後の点を削除。",
        Points =
        [
            "ゲインを変えて応答の違いを観察(位置 P を上げると速いが行き過ぎ、姿勢 P を下げると揺れが遅い 等)",
            "注視距離を短くすると経路にぴったり沿うが蛇行しやすい / 長くすると角を内側へショートカットする",
            "風・GPS 状態を変えて推定誤差(グラフ)の変化を見る",
        ],
        Setup = s =>
        {
            Base(s.World);
            s.World.Obstacles.Add(Wall("フェンス", 0, 0, 0.5, 25));
            s.World.Obstacles.Add(Pole("看板", -30, 30, 1.0, 3));
            s.Drone.Reset(new Vec3(-60, -60, 0), 0);
            s.Rover.Reset(new Vec3(-70, -60, 0), 0, s.World);
        },
    };

    /// <summary>シナリオ⑥の自動進行(学習 → 配備 → 故障注入)を行うか。false なら AWS タブのボタンで手動操作。</summary>


    public static readonly Scenario AwsPredictive = new()
    {
        Id = "aws-ml",
        Title = "⑥ AWS 連携: センサー × 機械学習の予知保全",
        Description = "ドローンとローバーが巡回しながら、状態監視センサー(ESC テレメトリ・振動・温度)を AWS IoT Core へ 1 秒ごとに送信。" +
                      "Firehose で S3 に貯めたデータから SageMaker の Random Cut Forest で「正常」を学習し、エンドポイントで推論。" +
                      "その後に入れたプロペラ損傷・車輪軸受の損傷を異常として検知し、指令トピック経由で帰還/停止させます。",
        Points =
        [
            "AWS 連携タブの構成図: 各サービスを通ったメッセージ数と状態が増えていく。Firehose はバッファ間隔(この演習は 60 秒)ごとにしか S3 へ届かない",
            "S3 の学習用データ(動作中・暖機 90 秒以降)が 200 件たまると学習ジョブ(Starting → Downloading → Training → Uploading → Completed)→ エンドポイント作成(Creating → InService)",
            "InService の 25 秒後にドローンのプロペラ M2 を損傷させる → 振動・回転数のばらつきが増え、スコアがしきい値(平均+3σ)を 5 回連続で超えると RETURN 指令",
            "ローバーは 40 秒後に車輪の軸受を損傷 → 速度の 2 乗で増える振動を検知して HOLD。推論場所を『エッジ』にすると通信遅延なしで判断できる",
        ],
        Setup = s =>
        {
            Base(s.World);
            s.World.Wind.SpeedMs = 3; s.World.Wind.FromDeg = 240; s.World.Wind.Gusty = true;
            s.Drone.Reset(new Vec3(-60, -60, 0), 0);
            s.Drone.Mission.AddRange(
            [
                new(MavCmd.NavTakeoff, 0, 0, 20),
                new(MavCmd.NavWaypoint, -60, 20, 20),
                new(MavCmd.NavWaypoint, 20, 20, 25),
                new(MavCmd.NavWaypoint, 20, -40, 25),
                new(MavCmd.NavWaypoint, -40, -40, 20),
                new(MavCmd.DoJump, 1, -1, 0),
            ]);
            s.Rover.Reset(new Vec3(-75, -75, 0), 0, s.World);
            s.Rover.Waypoints.AddRange([new(-20, -75, 0), new(-20, -20, 0), new(-75, -20, 0), new(-75, -75, 0)]);
            s.Rover.LoopWaypoints = true;
            var aws = s.Aws;
            aws.Enabled = true;
            aws.SetFirehose(60, 5);
            aws.MinTrainingRecords = 200;
        },
        AutoStart = s => { s.Drone.CmdMission(); s.Rover.CmdAuto(); },
        Tick = s =>
        {
            if (!s.AwsAutoProgress) return;
            var aws = s.Aws;
            foreach (var t in aws.Things)
            {
                if (t.Job is null && aws.UsableRecords(t) >= aws.MinTrainingRecords)
                {
                    s.Log("シナリオ", Severity.Notice, $"[自動進行] {t.Name}: S3 の学習用データが {aws.UsableRecords(t)} 件 → 学習ジョブを開始");
                    aws.StartTraining(s.Time, t);
                }
                if (t.Job is { Status: "Completed" } && t.Endpoint is null)
                {
                    s.Log("シナリオ", Severity.Notice, $"[自動進行] {t.Name}: 学習完了 → エンドポイントを作成");
                    aws.DeployEndpoint(s.Time, t);
                }
            }
            double Since(ThingState t) => t.Endpoint?.Transitions.LastOrDefault(x => x.Status == "InService")?.Time is double at ? s.Time - at : -1;
            if (Since(aws.Drone) > 25 && s.DroneHealth.PropDamage[1] == 0)
            {
                s.DroneHealth.PropDamage[1] = 0.6;
                s.Log(DroneAutopilot.Name, Severity.Notice, "[故障注入] プロペラ M2(左後)が欠けた(損傷度 0.6)");
            }
            if (Since(aws.Rover) > 40 && s.RoverHealth.WheelBearingDamage == 0)
            {
                s.RoverHealth.WheelBearingDamage = 0.8;
                s.Log(RoverAutopilot.Name, Severity.Notice, "[故障注入] 右前輪の軸受が損傷(損傷度 0.8)");
            }
        },
    };

    public static readonly Scenario[] All = [DroneBasic, RoverAvoid, Coop, Failsafe, Free, AwsPredictive];
}

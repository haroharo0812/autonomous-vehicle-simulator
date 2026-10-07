using System.Text.Json.Nodes;
using System.Text.RegularExpressions;
using AutoSim.Core;

namespace AutoSim.Tests;

public class MqttAndSqlTests
{
    [Fact]
    public void トピック検証_AWS_IoT_Core_のクォータどおり()
    {
        Assert.Null(MqttTopic.ValidatePublish("dt/autosim/field-a/autosim-drone-01/health"));
        Assert.NotNull(MqttTopic.ValidatePublish("a/b/c/d/e/f/g/h/i"));                      // スラッシュ 8 個
        Assert.Null(MqttTopic.ValidatePublish("a/b/c/d/e/f/g/h"));                            // 7 個は OK
        Assert.Null(MqttTopic.ValidatePublish("$aws/rules/r1/a/b/c/d/e/f/g/h"));              // Basic Ingest の先頭 3 個は数えない
        Assert.NotNull(MqttTopic.ValidatePublish("dt/+/x"));                                  // ワイルドカード
        Assert.NotNull(MqttTopic.ValidatePublish("$foo/bar"));                                // 予約
        Assert.NotNull(MqttTopic.ValidatePublish(new string('a', 257)));                      // 256 バイト超
        Assert.NotNull(MqttTopic.ValidatePublish(new string('あ', 86)));                      // UTF-8 で 258 バイト
        Assert.Null(MqttTopic.ValidatePublish("$aws/things/autosim-drone-01/shadow/update"));
    }

    [Theory]
    [InlineData("dt/autosim/+/+/health", "dt/autosim/field-a/drone-01/health", true)]
    [InlineData("dt/autosim/+/+/health", "dt/autosim/field-a/drone-01/geo", false)]
    [InlineData("dt/#", "dt/autosim/field-a/drone-01/health", true)]
    [InlineData("dt/autosim/+", "dt/autosim/field-a/drone-01", false)]
    [InlineData("cmd/autosim/field-a/+/alert", "cmd/autosim/field-a/autosim-rover-01/alert", true)]
    public void トピックフィルター照合(string filter, string topic, bool expected) => Assert.Equal(expected, MqttTopic.Matches(filter, topic));

    private static JsonObject Sample() => (JsonObject)JsonNode.Parse("""{"thing":"autosim-drone-01","mode":"MISSION","vibe":{"x":35.5,"y":12},"features":[1,2]}""")!;

    [Fact]
    public void IoT_SQL_既定のルール_SELECT_星と関数()
    {
        var r = new IotSqlRule(AwsCloud.DefaultSql);
        var o = r.Evaluate("dt/autosim/field-a/autosim-drone-01/health", Sample(), "autosim-drone-01", 1791334800000)!;
        Assert.Equal("autosim-drone-01", (string?)o["thing_from_topic"]); // topic(4) は 1 始まり
        Assert.Equal(1791334800000, (double)o["ingest_ts"]!);
        Assert.Equal(35.5, (double)o["vibe"]!["x"]!);
        Assert.Null(r.Evaluate("dt/autosim/field-a/autosim-drone-01/geo", Sample(), "x", 0));
    }

    [Fact]
    public void IoT_SQL_WHERE_と_AS_とネストしたパス()
    {
        var r = new IotSqlRule("SELECT vibe.x AS vx, thing, vibe.x * 2 AS dbl FROM 'dt/#' WHERE vibe.x > 30 AND (mode = 'MISSION' OR mode = 'RETURN')");
        var o = r.Evaluate("dt/autosim/a/b/health", Sample(), "c", 0)!;
        Assert.Equal(35.5, (double)o["vx"]!);
        Assert.Equal(71.0, (double)o["dbl"]!);
        Assert.Equal("autosim-drone-01", (string?)o["thing"]);
        var low = Sample(); low["vibe"]!["x"] = 10;
        Assert.Null(r.Evaluate("dt/x", low, "c", 0));
        var r2 = new IotSqlRule("select * from 'dt/#' where not (mode <> 'MISSION')");
        Assert.NotNull(r2.Evaluate("dt/x", Sample(), "c", 0));
    }

    [Fact]
    public void IoT_SQL_構文エラーは例外_BasicIngest_は_FROM_を照合しない()
    {
        Assert.Throws<FormatException>(() => new IotSqlRule("SELECT * WHERE x > 1"));
        Assert.Throws<FormatException>(() => new IotSqlRule("SELECT * FROM dt/#"));
        var r = new IotSqlRule("SELECT thing FROM 'dt/#'");
        Assert.NotNull(r.Evaluate("$aws/rules/autosim_health/x", Sample(), "c", 0, basicIngest: true));
        Assert.Null(r.Evaluate("$aws/rules/autosim_health/x", Sample(), "c", 0, basicIngest: false));
    }
}

public class RcfTests
{
    [Fact]
    public void ハイパーパラメーターは_SageMaker_の有効範囲で検証()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => new RandomCutForest(0));
        Assert.Throws<ArgumentOutOfRangeException>(() => new RandomCutForest(3, numTrees: 49));
        Assert.Throws<ArgumentOutOfRangeException>(() => new RandomCutForest(3, numTrees: 1001));
        Assert.Throws<ArgumentOutOfRangeException>(() => new RandomCutForest(3, samplesPerTree: 2049));
        var ok = new RandomCutForest(3);
        Assert.Equal(100, ok.NumTrees); Assert.Equal(256, ok.SamplesPerTree); // SageMaker の既定値
    }

    [Fact]
    public void 外れ値はしきい値を超え_正常な新データはほとんど超えない()
    {
        var r = new Random(3); var n = new Noise(4);
        List<double[]> Gen(int k) => Enumerable.Range(0, k).Select(_ => new[] { n.Gauss(1), n.Gauss(1), n.Gauss(0.5) + 3 }).ToList();
        var rcf = new RandomCutForest(3, 100, 128, 5);
        rcf.Train(Gen(800));
        var normal = Gen(400).Select(rcf.Score).ToList();
        double exceed = normal.Count(s => s > rcf.Threshold) / (double)normal.Count;
        // スコアの分布は正規分布ではない(右に裾が長い)ので、平均+3σ を超える割合は 0.13% ではなく数 % になる。
        // 実運用で「連続 N 回」のデバウンスや移動平均を併用するのはこのため
        Assert.True(exceed < 0.06, $"正常データの超過率 {exceed:P1}");
        Assert.True(rcf.Score([6, 0, 3]) > rcf.Threshold);
        Assert.True(rcf.Score([0, 0, 9]) > rcf.Threshold);
        Assert.True(rcf.Score([0, 0, 3]) < rcf.Score([4, 4, 3]));
        Assert.Equal(rcf.ScoreMean + 3 * rcf.ScoreStd, rcf.Threshold, 9);
    }

    [Fact]
    public void リザーバサンプリングは偏りなく_k_点を選ぶ()
    {
        var counts = new int[10]; var r = new Random(1);
        for (int t = 0; t < 4000; t++)
            foreach (var x in RandomCutForest.ReservoirSample(Enumerable.Range(0, 10).Select(i => new double[] { i }), 3, r)) counts[(int)x[0]]++;
        // 各要素が選ばれる確率 = 3/10 → 期待 1200 回
        Assert.All(counts, c => Assert.InRange(c, 1050, 1350));
    }
}

public class HealthTests
{
    private static Simulation Hover(Action<Simulation>? fault = null, double seconds = 25)
    {
        var sim = new Simulation(Scenarios.Free);
        for (int i = 0; i < 800; i++) sim.Step();
        sim.Drone.TakeoffAlt = 15; sim.Drone.CmdTakeoff();
        for (int i = 0; i < 400 * 12; i++) sim.Step();
        fault?.Invoke(sim);
        for (int i = 0; i < (int)(400 * seconds); i++) sim.Step();
        return sim;
    }

    [Fact]
    public void 正常機の振動は_ArduPilot_の目安_30_未満()
    {
        var sim = Hover();
        var v = sim.DroneHealth.Vibe;
        Assert.True(Math.Max(v.X, Math.Max(v.Y, v.Z)) < 30, $"振動 {v}");
        Assert.InRange(sim.DroneHealth.Rpm.Average(), 4000, 7000); // 920KV × 4S × ホバー 43% ≒ 5000rpm 前後
        Assert.All(sim.DroneHealth.TempC, t => Assert.Equal(Math.Round(t), t)); // ESC 温度は 1℃ 単位
    }

    [Fact]
    public void プロペラ損傷で振動増大_推力低下を回転数で補う()
    {
        var sim = Hover(s => s.DroneHealth.PropDamage[1] = 0.9);
        var h = sim.DroneHealth;
        Assert.True(Math.Max(h.Vibe.X, h.Vibe.Y) > 30, $"振動 {h.Vibe}");
        Assert.True(h.Rpm[1] > h.Rpm.Where((_, i) => i != 1).Max(), "損傷したモーターが最も速く回る");
        Assert.True(h.RpmSpread > 0.1);
        Assert.Equal(DroneMode.Hold, sim.Drone.Mode); // 1 発の推力 27% 低下なら制御で持ちこたえる
    }

    [Fact]
    public void 軸受劣化で温度が上がる()
    {
        var sim = Hover(s => s.DroneHealth.BearingWear[2] = 1.0, 90);
        var t = sim.DroneHealth.TempTrue;
        Assert.True(t[2] - t.Where((_, i) => i != 2).Max() > 8, $"温度 {string.Join(",", t.Select(x => x.ToString("F1")))}");
    }
}

/// <summary>シナリオ⑥を 1 回だけ最後まで動かし、複数のテストで結果を共有する。</summary>
public sealed class AwsScenarioFixture
{
    public Simulation Sim { get; }
    public double DroneDamageAt = -1, DroneRtlAt = -1, RoverDamageAt = -1, RoverHoldAt = -1;
    public AwsScenarioFixture()
    {
        Sim = new Simulation(Scenarios.AwsPredictive, 1);
        Sim.EventLogged += e =>
        {
            if (e.Text.Contains("[故障注入] プロペラ")) DroneDamageAt = e.Time;
            if (e.Text.Contains("[故障注入] 右前輪")) RoverDamageAt = e.Time;
            if (DroneRtlAt < 0 && e.Vehicle == DroneAutopilot.Name && e.Text.Contains("クラウド(SageMaker)の指令")) DroneRtlAt = e.Time;
            if (RoverHoldAt < 0 && e.Vehicle == RoverAutopilot.Name && e.Text.Contains("クラウド(SageMaker)の指令")) RoverHoldAt = e.Time;
        };
        Sim.RequestStart();
        while (Sim.Time < 400) Sim.Step();
    }
}

public class AwsPipelineTests(AwsScenarioFixture f) : IClassFixture<AwsScenarioFixture>
{
    private readonly Simulation _s = f.Sim;

    [Fact]
    public void 故障を入れる前は誤報なし_入れた後に検知して帰還と停止()
    {
        Assert.True(f.DroneDamageAt > 0 && f.RoverDamageAt > 0);
        Assert.True(f.DroneRtlAt > f.DroneDamageAt && f.DroneRtlAt - f.DroneDamageAt < 15, $"ドローン: 故障 {f.DroneDamageAt:F1}s → 帰還 {f.DroneRtlAt:F1}s");
        Assert.True(f.RoverHoldAt > f.RoverDamageAt && f.RoverHoldAt - f.RoverDamageAt < 15, $"ローバー: 故障 {f.RoverDamageAt:F1}s → 停止 {f.RoverHoldAt:F1}s");
        Assert.Equal(1, _s.Aws.Drone.Alerts);
        Assert.Equal(0, _s.Aws.Drone.FP);
        Assert.True(_s.Aws.Drone.TP >= 5);
        Assert.InRange(_s.Aws.Drone.LastE2eMs, 10, 1000); // センサー計測 → 指令受信までの遅延
    }

    [Fact]
    public void 学習ジョブは公式の状態遷移をたどる()
    {
        var j = _s.Aws.Drone.Job!;
        Assert.Equal("Completed", j.Status);
        Assert.Equal(["Starting", "Downloading", "Training", "Uploading", "Completed"], j.Transitions.Select(t => t.Status).ToArray());
        Assert.Equal("6", j.HyperParameters["feature_dim"]);
        Assert.Matches("^[a-zA-Z0-9](-*[a-zA-Z0-9]){0,62}$", j.Name); // TrainingJobName の命名規則
        Assert.Equal("InService", _s.Aws.Drone.Endpoint!.Status);
        Assert.True(j.Records >= _s.Aws.MinTrainingRecords);
    }

    [Fact]
    public void InvokeEndpoint_の入出力は_RCF_の_JSON_形式()
    {
        var t = _s.Aws.Drone;
        Assert.StartsWith($"POST /endpoints/{t.Endpoint!.Name}/invocations", t.LastRequest);
        var req = JsonNode.Parse(t.LastRequest[t.LastRequest.IndexOf('{')..])!;
        Assert.Equal(6, req["instances"]![0]!["features"]!.AsArray().Count);
        var resp = JsonNode.Parse(t.LastResponse[t.LastResponse.IndexOf('{')..])!;
        Assert.True((double)resp["scores"]![0]!["score"]! > 0);
    }

    [Fact]
    public void Firehose_は間隔ごとに_S3_へ配信し_既定の命名規則()
    {
        Assert.True(_s.Aws.S3.Count >= 5);
        var times = _s.Aws.S3.Select(o => o.Time).ToList();
        for (int i = 1; i < times.Count; i++) Assert.InRange(times[i] - times[i - 1], 59.9, 61.1); // バッファ間隔 60 秒
        Assert.All(_s.Aws.S3, o => Assert.Matches(@"^autosim-datalake/\d{4}/\d{2}/\d{2}/\d{2}/autosim-health-stream-1-\d{4}-\d{2}-\d{2}-\d{2}-\d{2}-\d{2}-[0-9a-f]{8}$", o.Key));
        Assert.Equal(_s.Aws.FirehoseRecordsIn, _s.Aws.S3.Sum(o => o.Records) + _s.Aws.FirehoseBufferedRecords);
    }

    [Fact]
    public void シャドウは更新ごとに_version_が増え_モデル版を報告()
    {
        var sh = _s.Aws.Drone.Shadow;
        Assert.True(_s.Aws.Drone.ShadowVersion >= 2);
        Assert.Equal(_s.Aws.Drone.ShadowVersion, (int)sh["version"]!);
        Assert.Equal(1, (int)sh["state"]!["reported"]!["model_version"]!);
        Assert.Equal("anomaly", (string?)sh["state"]!["reported"]!["health"]);
        Assert.Contains(_s.Aws.Log, m => m.Topic == "cmd/autosim/field-a/autosim-drone-01/alert" && m.Dir == "↓");
        Assert.Contains(_s.Aws.Log, m => m.Topic == "cmd/autosim/field-a/autosim-drone-01/res");
    }

    [Fact]
    public void メッセージはすべてクォータ内で_課金は5KB単位()
    {
        Assert.All(_s.Aws.Log.Where(m => m.Dir == "↑" && !m.Topic.StartsWith("$aws/events")), m => Assert.Null(MqttTopic.ValidatePublish(m.Topic)));
        Assert.All(_s.Aws.Log, m => Assert.True(m.Bytes <= MqttTopic.MaxPayloadBytes));
        Assert.True(_s.Aws.MessagesMetered >= _s.Aws.BrokerMessages);
        Assert.True(_s.Aws.EstimatedIotUsd > 0);
    }
}

public class AwsModeTests
{
    private static void Run(Simulation s, double sec) { for (int i = 0; i < (int)(sec * 400); i++) s.Step(); }

    /// <summary>シナリオ⑥を学習・配備まで進めた状態を作る(故障注入は手動)。</summary>
    private static Simulation Trained(InferenceLocation where)
    {
        var s = new Simulation(Scenarios.AwsPredictive, 2) { AwsAutoProgress = false };
        s.RequestStart();
        while (s.Aws.UsableRecords(s.Aws.Drone) < s.Aws.MinTrainingRecords) Run(s, 5);
        Assert.Null(s.Aws.StartTraining(s.Time, s.Aws.Drone));
        Run(s, 25);
        if (where == InferenceLocation.Cloud) Assert.Null(s.Aws.DeployEndpoint(s.Time, s.Aws.Drone));
        else Assert.Null(s.Aws.DeployEdge(s.Time, s.Aws.Drone));
        s.Aws.Location = where;
        Run(s, 15);
        return s;
    }

    [Fact]
    public void 学習データ不足なら学習ジョブを開始できない()
    {
        var s = new Simulation(Scenarios.AwsPredictive);
        s.RequestStart(); Run(s, 20);
        var err = s.Aws.StartTraining(s.Time, s.Aws.Drone);
        Assert.NotNull(err);
        Assert.Contains("不足", err);
        Assert.Null(s.Aws.SetFirehose(0, 1));
        Assert.NotNull(s.Aws.SetFirehose(901, 5));
        Assert.NotNull(s.Aws.SetFirehose(60, 129));
    }

    [Fact]
    public void BasicIngest_はメッセージ料金の対象外でもルールは動く()
    {
        var s = new Simulation(Scenarios.AwsPredictive);
        s.Aws.UseBasicIngest = true;
        s.RequestStart(); Run(s, 10);
        Assert.Equal(0, s.Aws.MessagesMetered);
        Assert.True(s.Aws.RulesTriggered >= 15);
        Assert.Contains(s.Aws.Log, m => m.Topic.StartsWith("$aws/rules/autosim_health/"));
    }

    [Fact]
    public void 圏外の間はオフラインキューに貯め_再接続で毎秒100件以内に再送()
    {
        var s = new Simulation(Scenarios.AwsPredictive);
        s.RequestStart(); Run(s, 5);
        s.Aws.Drone.LinkUp = false;
        Run(s, 20);
        Assert.InRange(s.Aws.Drone.OfflineQueue.Count, 18, 22);
        var before = s.Aws.Drone.Published;
        s.Aws.Drone.LinkUp = true;
        Run(s, 1);
        Assert.Empty(s.Aws.Drone.OfflineQueue);
        Assert.True(s.Aws.Drone.Published - before >= 18);
        Assert.Contains(s.Events, e => e.Text.Contains("オフラインキュー"));
    }

    [Fact]
    public void エッジ推論は圏外でも機体上で判断して帰還する()
    {
        var s = Trained(InferenceLocation.Edge);
        Assert.Equal("COMPLETED", s.Aws.Drone.Edge!.Status);
        s.Aws.Drone.LinkUp = false;   // 圏外
        s.DroneHealth.PropDamage[0] = 0.7;
        Run(s, 12);
        Assert.Contains(s.Events, e => e.Text.Contains("機体上の推論(Greengrass)の指令"));
        Assert.True(s.Drone.Mode is DroneMode.Return or DroneMode.Land or DroneMode.Disarmed);
    }

    [Fact]
    public void クラウド推論は圏外だと指令が届かない()
    {
        var s = Trained(InferenceLocation.Cloud);
        s.Aws.Drone.LinkUp = false;
        s.DroneHealth.PropDamage[0] = 0.7;
        Run(s, 12);
        Assert.DoesNotContain(s.Events, e => e.Text.Contains("の指令(異常検知)"));
        Assert.Equal(DroneMode.Mission, s.Drone.Mode);
    }

    [Fact]
    public void 警告のみの方針では機体を動かさない()
    {
        var s = Trained(InferenceLocation.Cloud);
        s.Aws.Policy = AlertPolicy.WarnOnly;
        s.DroneHealth.PropDamage[3] = 0.7;
        Run(s, 12);
        Assert.Equal(1, s.Aws.Drone.Alerts);
        Assert.Equal(DroneMode.Mission, s.Drone.Mode);
        Assert.Contains(s.Aws.Log, m => m.Dir == "↓" && m.Payload.Contains("\"action\":\"NONE\""));
    }
}

using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace AutoSim.Core;

public enum InferenceLocation { Cloud, Edge }
public enum AlertPolicy { WarnOnly, AutoReturn }

public sealed record MqttLogEntry(double Time, string Dir, string Thing, string Topic, int Qos, int Bytes, string Payload, string Note);
public sealed record S3Object(double Time, string Key, int Records, long Bytes, List<JsonObject> Lines);
public sealed record StatusTransition(double Time, string Status, string Message);

/// <summary>SageMaker 学習ジョブ(DescribeTrainingJob の状態遷移を模擬)。</summary>
public sealed class TrainingJob
{
    public required string Name { get; init; }
    public required string Thing { get; init; }
    public string Status { get; set; } = "InProgress";           // TrainingJobStatus
    public string SecondaryStatus { get; set; } = "Starting";    // SecondaryStatus
    public List<StatusTransition> Transitions { get; } = [];
    public Dictionary<string, string> HyperParameters { get; } = [];
    public string InstanceType { get; init; } = "ml.c5.xlarge";
    public int Records { get; set; }
    public double StartedAt { get; init; }
    public double PhaseEndsAt { get; set; }
    public string ModelArtifact => $"s3://autosim-ml-artifacts/{Name}/output/model.tar.gz";
    public string? FailureReason { get; set; }
}

/// <summary>学習済みモデル(前処理の標準化パラメーター + RCF)。</summary>
public sealed class HealthModel
{
    public required string Name { get; init; }
    public required int Version { get; init; }
    public required RandomCutForest Forest { get; init; }
    public required double[] Mean { get; init; }
    public required double[] Std { get; init; }
    public required string[] FeatureNames { get; init; }
    public double[] Normalize(double[] x) => x.Select((v, i) => (v - Mean[i]) / Std[i]).ToArray();
    public double Score(double[] raw) => Forest.Score(Normalize(raw));
}

/// <summary>SageMaker リアルタイム推論エンドポイント。</summary>
public sealed class Endpoint
{
    public required string Name { get; init; }
    public string Status { get; set; } = "Creating";   // Creating / InService / Updating / Failed
    public HealthModel? Model { get; set; }
    public string InstanceType { get; init; } = "ml.c5.xlarge";
    public double ReadyAt { get; set; }
    public int Invocations { get; set; }
    public List<StatusTransition> Transitions { get; } = [];
}

/// <summary>Greengrass V2 のコンポーネント配備(エッジ推論)。</summary>
public sealed class EdgeDeployment
{
    public required string Component { get; init; }
    public required string Version { get; init; }
    public string Status { get; set; } = "IN_PROGRESS";  // IN_PROGRESS / COMPLETED / FAILED
    public double DoneAt { get; set; }
    public HealthModel? Model { get; set; }
}

/// <summary>1 台の機体(AWS IoT の「モノ」)の状態。</summary>
public sealed class ThingState
{
    public required string Name { get; init; }
    public required string Vehicle { get; init; }        // "drone" / "rover"
    public bool LinkUp { get; set; } = true;             // LTE 圏内か
    public bool Connected { get; set; }
    public int Seq { get; set; }
    public Queue<(string topic, string payload, double t)> OfflineQueue { get; } = new();
    public int Dropped { get; set; }
    public int Published { get; set; }
    public JsonObject Shadow { get; set; } = new();
    public int ShadowVersion { get; set; }
    public double LastScore { get; set; } = double.NaN;
    public double LastScoreTime { get; set; }
    public int Streak { get; set; }
    public int Alerts { get; set; }
    public bool AlertSent { get; set; }
    public string LastRequest { get; set; } = "";
    public string LastResponse { get; set; } = "";
    public double LastE2eMs { get; set; } = double.NaN;
    public Endpoint? Endpoint { get; set; }
    public EdgeDeployment? Edge { get; set; }
    public TrainingJob? Job { get; set; }
    public int ModelVersion { get; set; }
    // 評価用(シミュレーターだけが知る正解との突き合わせ)
    public int TP { get; set; }
    public int FP { get; set; }
    public int TN { get; set; }
    public int FN { get; set; }
}

/// <summary>
/// AWS 連携のシミュレーション。実サービスには接続せず、仕様(トピック規約・クォータ・API の入出力形式・状態遷移)に沿って
/// 「機体 → AWS IoT Core → ルールエンジン → Firehose → S3 → SageMaker 学習 → エンドポイント → Lambda → 指令トピック → 機体」
/// の流れを時間付きで再現する。所要時間・遅延は学習用に短縮した値(実環境の値ではない)。
/// </summary>
public sealed class AwsCloud
{
    public const string App = "autosim";
    public const string Site = "field-a";
    public string Region { get; set; } = "ap-northeast-1";
    public ThingState Drone { get; } = new() { Name = "autosim-drone-01", Vehicle = "drone" };
    public ThingState Rover { get; } = new() { Name = "autosim-rover-01", Vehicle = "rover" };
    public IEnumerable<ThingState> Things => [Drone, Rover];

    // ---- 設定 ----
    public bool Enabled { get; set; }
    public bool UseBasicIngest { get; set; }
    public const string RuleName = "autosim_health";
    public IotSqlRule Rule { get; private set; } = new(DefaultSql);
    public const string DefaultSql = "SELECT *, topic(4) AS thing_from_topic, timestamp() AS ingest_ts FROM 'dt/autosim/+/+/health'";
    /// <summary>Firehose のバッファ間隔(0〜900 秒・既定 300)とサイズ(1〜128 MiB・既定 5)。API BufferingHints の有効範囲。</summary>
    public int FirehoseIntervalS { get; private set; } = 300;
    public int FirehoseSizeMiB { get; private set; } = 5;
    public InferenceLocation Location { get; set; } = InferenceLocation.Cloud;
    public AlertPolicy Policy { get; set; } = AlertPolicy.AutoReturn;
    public int ConsecutiveRequired { get; set; } = 5;
    public double TelemetryHz { get; set; } = 1;
    /// <summary>LTE 片道遅延(平均 ms)。通信事業者・電波状況で大きく変わるため学習用の仮定値。</summary>
    public double LinkLatencyMs { get; set; } = 45;
    public double LinkLossRate { get; set; } = 0.002;
    public int MinTrainingRecords { get; set; } = 120;
    /// <summary>学習に使わない暖機時間(秒)。</summary>
    public double WarmupS { get; set; } = 90;
    public int RcfTrees { get; set; } = 100;
    public int RcfSamplesPerTree { get; set; } = 256;

    // ---- 状態 ----
    public List<MqttLogEntry> Log { get; } = [];
    public List<S3Object> S3 { get; } = [];
    private readonly List<(JsonObject rec, long bytes)> _fhBuffer = [];
    private double _fhFirstAt = -1;
    public int FirehoseRecordsIn { get; private set; }
    public long FirehoseBytesBuffered => _fhBuffer.Sum(b => b.bytes);
    public int FirehoseBufferedRecords => _fhBuffer.Count;
    public double FirehoseNextFlushIn(double now) => _fhFirstAt < 0 ? double.NaN : Math.Max(0, _fhFirstAt + FirehoseIntervalS - now);
    public int RulesTriggered { get; private set; }
    public int ActionsExecuted { get; private set; }
    public long MessagesMetered { get; private set; }  // 5KB 単位で数えた課金対象メッセージ数
    public int BrokerMessages { get; private set; }
    public double ConnectionMinutes { get; private set; }
    public int LambdaInvocations { get; private set; }
    public bool LambdaWarm { get; private set; }
    public string LastRuleOutput { get; private set; } = "";
    public string? RuleError { get; private set; }

    private readonly Noise _n;
    private readonly Action<string, Severity, string> _log;
    private readonly List<(double at, Action act)> _pending = [];
    private double _pubTimer;
    public static readonly DateTime Epoch = new(2026, 10, 7, 1, 0, 0, DateTimeKind.Utc);

    public AwsCloud(int seed, Action<string, Severity, string> log)
    {
        _n = new Noise(seed + 900);
        _log = log;
        foreach (var t in Things) InitShadow(t);
    }

    public static long EpochMs(double simTime) => new DateTimeOffset(Epoch.AddSeconds(simTime)).ToUnixTimeMilliseconds();

    public string TelemetryTopic(ThingState t) => UseBasicIngest
        ? $"$aws/rules/{RuleName}/dt/{App}/{Site}/{t.Name}/health"
        : $"dt/{App}/{Site}/{t.Name}/health";
    public static string CommandTopic(ThingState t) => $"cmd/{App}/{Site}/{t.Name}/alert";
    public static string ResponseTopic(ThingState t) => $"cmd/{App}/{Site}/{t.Name}/res";
    public static string InferenceTopic(ThingState t) => $"dt/{App}/{Site}/{t.Name}/inference";
    public static string ShadowUpdateTopic(ThingState t) => $"$aws/things/{t.Name}/shadow/update";

    public string? SetRuleSql(string sql)
    {
        try { Rule = new IotSqlRule(sql); RuleError = null; return null; }
        catch (Exception ex) { RuleError = ex.Message; return ex.Message; }
    }

    public string? SetFirehose(int intervalS, int sizeMiB)
    {
        if (intervalS is < 0 or > 900) return "IntervalInSeconds は 0〜900";
        if (sizeMiB is < 1 or > 128) return "SizeInMBs は 1〜128";
        FirehoseIntervalS = intervalS; FirehoseSizeMiB = sizeMiB; return null;
    }

    private void InitShadow(ThingState t)
    {
        t.Shadow = new JsonObject
        {
            ["state"] = new JsonObject
            {
                ["desired"] = new JsonObject { ["inference"] = "cloud", ["telemetry_hz"] = 1 },
                ["reported"] = new JsonObject { ["firmware"] = "1.4.2", ["inference"] = "cloud", ["model_version"] = 0, ["health"] = "unknown" },
            },
            ["version"] = 0,
        };
    }

    private void UpdateShadow(ThingState t, string section, JsonObject delta, double now)
    {
        var st = (JsonObject)t.Shadow["state"]!;
        var sec = (JsonObject)st[section]!;
        bool changed = false;
        foreach (var kv in delta)
        {
            var old = sec[kv.Key]?.ToJsonString();
            var nw = kv.Value?.ToJsonString();
            if (old == nw) continue;
            sec[kv.Key] = kv.Value?.DeepClone(); changed = true;
        }
        if (!changed) return;
        t.ShadowVersion++;
        t.Shadow["version"] = t.ShadowVersion;
        t.Shadow["timestamp"] = EpochMs(now) / 1000;
        var doc = new JsonObject { ["state"] = new JsonObject { [section] = delta.DeepClone() } };
        AddLog(now, section == "reported" ? "↑" : "☁", t, ShadowUpdateTopic(t), 1, doc.ToJsonString(), $"Device Shadow 更新 → version {t.ShadowVersion}");
    }

    private void AddLog(double t, string dir, ThingState th, string topic, int qos, string payload, string note)
    {
        Log.Add(new MqttLogEntry(t, dir, th.Name, topic, qos, Encoding.UTF8.GetByteCount(payload), payload, note));
        if (Log.Count > 1500) Log.RemoveRange(0, 300);
    }

    private double Latency() => Math.Max(5, LinkLatencyMs + _n.Gauss(LinkLatencyMs * 0.3)) / 1000;
    private void At(double t, Action a) => _pending.Add((t, a));

    // ================================================================
    //   1 ステップ
    // ================================================================
    public void Step(double now, double dt, Simulation sim)
    {
        if (!Enabled) return;
        // 予約済みの処理(通信遅延の後に届くメッセージ等)
        for (int i = 0; i < _pending.Count; i++)
            if (_pending[i].at <= now) { var a = _pending[i].act; _pending.RemoveAt(i--); a(); }

        foreach (var t in Things)
        {
            var wasConnected = t.Connected;
            t.Connected = t.LinkUp;
            if (t.Connected) ConnectionMinutes += dt / 60;
            if (!wasConnected && t.Connected)
            {
                AddLog(now, "↑", t, $"$aws/events/presence/connected/{t.Name}", 0, $"{{\"clientId\":\"{t.Name}\",\"eventType\":\"connected\"}}", "MQTT 接続(X.509 相互 TLS・ポート 8883)");
                FlushOffline(now, t);
            }
            if (wasConnected && !t.Connected)
                AddLog(now, "×", t, $"$aws/events/presence/disconnected/{t.Name}", 0, $"{{\"clientId\":\"{t.Name}\",\"eventType\":\"disconnected\"}}", "圏外: 送信はオフラインキューへ");
        }

        _pubTimer += dt;
        if (_pubTimer >= 1.0 / TelemetryHz - 1e-9)
        {
            _pubTimer = 0;
            DevicePublish(now, Drone, BuildDronePayload(now, sim), sim);
            DevicePublish(now, Rover, BuildRoverPayload(now, sim), sim);
        }

        StepFirehose(now);
        StepTraining(now);
        StepEndpoints(now);
    }

    // ---------------- 機体側(デバイス SDK) ----------------
    private JsonObject BuildDronePayload(double now, Simulation sim)
    {
        var d = sim.Drone; var h = sim.DroneHealth; var (lat, lon) = sim.Geo.ToLatLon(d.Est.Pos.X, d.Est.Pos.Y);
        var esc = new JsonArray();
        for (int i = 0; i < 4; i++)
            esc.Add(new JsonObject { ["rpm"] = Math.Round(h.Rpm[i]), ["a"] = R2(h.Current[i]), ["t"] = R2(h.TempC[i]), ["v"] = R2(h.EscVoltage[i]) });
        return new JsonObject
        {
            ["thing"] = Drone.Name, ["ts"] = EpochMs(now), ["seq"] = Drone.Seq + 1,
            ["mode"] = d.Mode.ToString().ToUpperInvariant(), ["armed"] = d.Armed,
            ["pos"] = new JsonObject { ["lat"] = Math.Round(lat, 7), ["lon"] = Math.Round(lon, 7), ["alt"] = R2(-d.Est.Pos.Z) },
            ["battery"] = new JsonObject { ["v"] = R2(d.Battery.Voltage), ["a"] = R2(d.Battery.Current), ["pct"] = Math.Round(d.Battery.Remaining * 100), ["t"] = R2(h.BatteryTempC) },
            ["esc"] = esc,
            ["vibe"] = new JsonObject { ["x"] = R2(h.Vibe.X), ["y"] = R2(h.Vibe.Y), ["z"] = R2(h.Vibe.Z), ["clip"] = new JsonArray(h.Clip[0], h.Clip[1], h.Clip[2]) },
            ["features"] = new JsonArray(h.Features().Select(v => (JsonNode)R3(v)).ToArray()),
            ["airborne"] = !d.Body.OnGround,
            ["uptime_s"] = Math.Round(h.Uptime),
        };
    }

    private JsonObject BuildRoverPayload(double now, Simulation sim)
    {
        var r = sim.Rover; var h = sim.RoverHealth; var (lat, lon) = sim.Geo.ToLatLon(r.Est.Pos.X, r.Est.Pos.Y);
        return new JsonObject
        {
            ["thing"] = Rover.Name, ["ts"] = EpochMs(now), ["seq"] = Rover.Seq + 1,
            ["mode"] = r.Mode.ToString().ToUpperInvariant(), ["armed"] = r.Armed,
            ["pos"] = new JsonObject { ["lat"] = Math.Round(lat, 7), ["lon"] = Math.Round(lon, 7) },
            ["battery"] = new JsonObject { ["v"] = R2(r.Battery.Voltage), ["a"] = R2(r.Battery.Current), ["pct"] = Math.Round(r.Battery.Remaining * 100) },
            ["speed"] = R2(r.Body.Speed),
            ["wheel"] = new JsonObject { ["rpm"] = Math.Round(h.WheelRpm) },
            ["motor"] = new JsonObject { ["t"] = R2(h.MotorTempC), ["a"] = R2(h.MotorCurrent) },
            ["vibe"] = new JsonObject { ["x"] = R2(h.Vibe.X), ["y"] = R2(h.Vibe.Y), ["z"] = R2(h.Vibe.Z) },
            ["features"] = new JsonArray(h.Features().Select(v => (JsonNode)R3(v)).ToArray()),
            ["airborne"] = Math.Abs(r.Body.Speed) > 0.3,
            ["uptime_s"] = Math.Round(h.Uptime),
        };
    }

    private static double R2(double v) => Math.Round(v, 2);
    private static double R3(double v) => Math.Round(v, 3);

    private void DevicePublish(double now, ThingState t, JsonObject payload, Simulation sim)
    {
        t.Seq++;
        var topic = TelemetryTopic(t);
        var text = payload.ToJsonString();
        if (MqttTopic.ValidatePublish(topic) is { } err) { _log(VName(t), Severity.Error, $"トピック不正: {err}"); return; }
        if (Encoding.UTF8.GetByteCount(text) > MqttTopic.MaxPayloadBytes) { _log(VName(t), Severity.Error, "ペイロードが 128KB を超えたため送信不可"); return; }

        // エッジ推論(Greengrass)は通信の有無に関係なく機体上で実行
        if (Location == InferenceLocation.Edge && t.Edge is { Status: "COMPLETED", Model: { } em })
            EdgeInfer(now, t, payload, em, sim);

        if (!t.Connected)
        {
            // オフラインキュー(上限 300 件。古いものから捨てる)
            if (t.OfflineQueue.Count >= 300) { t.OfflineQueue.Dequeue(); t.Dropped++; }
            t.OfflineQueue.Enqueue((topic, text, now));
            return;
        }
        SendUp(now, t, topic, text, now);
    }

    private void FlushOffline(double now, ThingState t)
    {
        // 1 接続あたり毎秒 100 PUBLISH のクォータを守って順に送る
        int i = 0;
        while (t.OfflineQueue.Count > 0)
        {
            var (topic, text, created) = t.OfflineQueue.Dequeue();
            var at = now + i / 100.0;
            At(at, () => SendUp(at, t, topic, text, created));
            i++;
        }
        if (i > 0) _log(VName(t), Severity.Notice, $"再接続: オフラインキューの {i} 件を毎秒 100 件以内で再送");
    }

    private void SendUp(double now, ThingState t, string topic, string text, double createdAt)
    {
        if (_n.Uniform(0, 1) < LinkLossRate)
        {
            // QoS 1: PUBACK が来なければ再送(ここでは 1 回の再送で届くとする)
            At(now + 1.0, () => SendUp(now + 1.0, t, topic, text, createdAt));
            return;
        }
        var arrive = now + Latency();
        At(arrive, () => BrokerReceive(arrive, t, topic, text, createdAt));
    }

    // ---------------- AWS IoT Core: メッセージブローカー + ルールエンジン ----------------
    private void BrokerReceive(double now, ThingState t, string topic, string text, double createdAt)
    {
        t.Published++;
        bool basic = topic.StartsWith("$aws/rules/", StringComparison.Ordinal);
        int bytes = Encoding.UTF8.GetByteCount(text);
        if (!basic) { BrokerMessages++; MessagesMetered += (bytes + 5119) / 5120; }  // 5KB 単位で課金(Basic Ingest は対象外)
        AddLog(now, "↑", t, topic, 1, text, basic ? "Basic Ingest(ブローカーを経由せずルールへ・メッセージ料金なし)" : "PUBLISH QoS1 → PUBACK");
        var payload = JsonNode.Parse(text) as JsonObject;
        if (payload is null) return;

        JsonObject? outp;
        try { outp = Rule.Evaluate(topic, payload, t.Name, EpochMs(now), basic); }
        catch (Exception ex) { RuleError = ex.Message; return; }
        if (outp is null) return;
        RulesTriggered++;
        LastRuleOutput = outp.ToJsonString(new JsonSerializerOptions { WriteIndented = true });

        // アクション 1: Firehose → S3(データレイク)
        ActionsExecuted++;
        FirehosePut(now, outp);

        // アクション 2: Lambda → SageMaker エンドポイントで推論(クラウド推論時)
        if (Location == InferenceLocation.Cloud && t.Endpoint is { Status: "InService" } ep)
        {
            ActionsExecuted++;
            InvokeLambda(now, t, outp, ep, createdAt);
        }
    }

    // ---------------- Amazon Data Firehose ----------------
    private void FirehosePut(double now, JsonObject rec)
    {
        FirehoseRecordsIn++;
        var line = rec.ToJsonString();
        _fhBuffer.Add(((JsonObject)rec.DeepClone(), Encoding.UTF8.GetByteCount(line) + 1));
        if (_fhFirstAt < 0) _fhFirstAt = now;
    }

    private void StepFirehose(double now)
    {
        if (_fhBuffer.Count == 0) return;
        bool bySize = FirehoseBytesBuffered >= FirehoseSizeMiB * 1024L * 1024;
        bool byTime = now - _fhFirstAt >= FirehoseIntervalS;
        if (!bySize && !byTime) return;
        var ts = Epoch.AddSeconds(now);
        // 既定のプレフィックスは UTC の YYYY/MM/dd/HH/、オブジェクト名は「ストリーム名-バージョン-日時-ランダム文字列」
        var key = $"autosim-datalake/{ts:yyyy/MM/dd/HH}/autosim-health-stream-1-{ts:yyyy-MM-dd-HH-mm-ss}-{Guid.NewGuid().ToString()[..8]}";
        var lines = _fhBuffer.Select(b => b.rec).ToList();
        S3.Add(new S3Object(now, key, lines.Count, FirehoseBytesBuffered, lines));
        foreach (var t in Things) { _s3Count[t.Name] = S3.Sum(o => o.Lines.Count(l => (string?)l["thing"] == t.Name)); _usableCount[t.Name] = TrainingData(t).Count; }
        _log("AWS", Severity.Info, $"Firehose → S3 配信({(bySize ? "サイズ" : "時間")}条件): {lines.Count} 件 / {FirehoseBytesBuffered:N0} バイト");
        _fhBuffer.Clear(); _fhFirstAt = -1;
    }

    /// <summary>S3 に届いた(= 学習に使える)その機体のレコード数。Firehose のバッファ中のものは含まない。</summary>
    public int S3Records(ThingState t) => _s3Count.GetValueOrDefault(t.Name);
    private readonly Dictionary<string, int> _s3Count = [], _usableCount = [];
    /// <summary>S3 のうち学習に使える(動作中・暖機後)レコード数。</summary>
    public int UsableRecords(ThingState t) => _usableCount.GetValueOrDefault(t.Name);

    // ---------------- Amazon SageMaker AI: 学習ジョブ ----------------
    public string? StartTraining(double now, ThingState t)
    {
        if (t.Job is { Status: "InProgress" }) return "学習ジョブが実行中です";
        var data = TrainingData(t);
        if (data.Count < MinTrainingRecords) return $"学習に使えるレコードが不足({data.Count} / {MinTrainingRecords} 件。動作中かつ暖機 {WarmupS:F0} 秒以降のみ)。Firehose が S3 へ配信するのを待ってください";
        var ts = Epoch.AddSeconds(now);
        var job = new TrainingJob { Name = $"autosim-rcf-{t.Vehicle}-{ts:yyyyMMdd-HHmmss}", Thing = t.Name, StartedAt = now, Records = data.Count };
        job.HyperParameters["feature_dim"] = data[0].Length.ToString(CultureInfo.InvariantCulture);
        job.HyperParameters["num_trees"] = RcfTrees.ToString(CultureInfo.InvariantCulture);
        job.HyperParameters["num_samples_per_tree"] = RcfSamplesPerTree.ToString(CultureInfo.InvariantCulture);
        t.Job = job;
        Transition(now, job, "Starting", "Starting the training job");
        job.PhaseEndsAt = now + 6;
        _log("AWS", Severity.Notice, $"SageMaker CreateTrainingJob: {job.Name}(RCF・{job.InstanceType}・{data.Count} レコード)");
        return null;
    }

    private List<double[]> TrainingData(ThingState t)
    {
        // 「正常時」のデータとして、動作中(飛行中・走行中)かつウォームアップ後(温度が落ち着いた後)のレコードだけを使う。
        // 停止中や暖機中は特徴量の分布が別物で、混ぜると「正常」の範囲がぼやけ、逆に除かないと後で温度が上がった時に誤報になる
        var res = new List<double[]>();
        foreach (var o in S3)
            foreach (var l in o.Lines)
                if ((string?)l["thing"] == t.Name && (bool?)l["airborne"] == true && ((double?)l["uptime_s"] ?? 0) >= WarmupS && l["features"] is JsonArray a)
                    res.Add(a.Select(x => (double)x!).ToArray());
        return res;
    }

    private static void Transition(double now, TrainingJob j, string s, string msg)
    {
        j.SecondaryStatus = s; j.Transitions.Add(new StatusTransition(now, s, msg));
    }

    private void StepTraining(double now)
    {
        foreach (var t in Things)
        {
            var j = t.Job;
            if (j is null || j.Status != "InProgress" || now < j.PhaseEndsAt) continue;
            switch (j.SecondaryStatus)
            {
                case "Starting":
                    Transition(now, j, "Downloading", $"Downloading input data(S3 から {j.Records} レコード)");
                    j.PhaseEndsAt = now + 3; break;
                case "Downloading":
                    Transition(now, j, "Training", "Training image download completed. Training in progress.");
                    j.PhaseEndsAt = now + 6 + j.Records / 400.0; break;
                case "Training":
                    {
                        var data = TrainingData(t);
                        int dim = data[0].Length;
                        var mean = new double[dim]; var std = new double[dim];
                        for (int k = 0; k < dim; k++)
                        {
                            mean[k] = data.Average(x => x[k]);
                            std[k] = Math.Max(1e-3, Math.Sqrt(data.Average(x => (x[k] - mean[k]) * (x[k] - mean[k]))));
                        }
                        var forest = new RandomCutForest(dim, RcfTrees, RcfSamplesPerTree, 7 + t.ModelVersion);
                        forest.Train(data.Select(x => x.Select((v, k) => (v - mean[k]) / std[k]).ToArray()).ToList());
                        t.ModelVersion++;
                        _trained[t.Name] = new HealthModel
                        {
                            Name = j.Name, Version = t.ModelVersion, Forest = forest, Mean = mean, Std = std,
                            FeatureNames = t.Vehicle == "drone" ? DroneHealth.FeatureNames : RoverHealth.FeatureNames,
                        };
                        Transition(now, j, "Uploading", "Uploading generated training model");
                        j.PhaseEndsAt = now + 3; break;
                    }
                case "Uploading":
                    Transition(now, j, "Completed", "Training job completed");
                    j.Status = "Completed";
                    var m = _trained[t.Name];
                    _log("AWS", Severity.Notice, $"学習完了 {j.Name}: しきい値 = 平均 {m.Forest.ScoreMean:F2} + 3σ({m.Forest.ScoreStd:F2}) = {m.Forest.Threshold:F2}(較正 {m.Forest.CalibrationPoints} 件)");
                    break;
            }
        }
    }

    private readonly Dictionary<string, HealthModel> _trained = [];
    public HealthModel? TrainedModel(ThingState t) => _trained.GetValueOrDefault(t.Name);

    // ---------------- エンドポイント・エッジ配備 ----------------
    public string? DeployEndpoint(double now, ThingState t)
    {
        var m = TrainedModel(t);
        if (m is null) return "学習済みモデルがありません";
        var ep = t.Endpoint ?? new Endpoint { Name = $"autosim-rcf-{t.Vehicle}" };
        ep.Status = ep.Model is null ? "Creating" : "Updating";
        ep.ReadyAt = now + 12;
        ep.Transitions.Add(new StatusTransition(now, ep.Status, ep.Model is null ? "CreateEndpoint" : "UpdateEndpoint(新しいモデル)"));
        _pendingModel[t.Name] = m;
        t.Endpoint = ep;
        _log("AWS", Severity.Notice, $"SageMaker {(ep.Model is null ? "CreateEndpoint" : "UpdateEndpoint")}: {ep.Name}({ep.InstanceType})");
        return null;
    }

    public string? DeployEdge(double now, ThingState t)
    {
        var m = TrainedModel(t);
        if (m is null) return "学習済みモデルがありません";
        if (!t.Connected) return "機体がオフラインのため配備できません(コンポーネントの取得にクラウド接続が必要)";
        t.Edge = new EdgeDeployment { Component = "com.autosim.HealthInference", Version = $"1.0.{m.Version}", DoneAt = now + 8 };
        _pendingEdge[t.Name] = m;
        _log("AWS", Severity.Notice, $"Greengrass CreateDeployment: {t.Edge.Component} {t.Edge.Version} → {t.Name}");
        return null;
    }

    private readonly Dictionary<string, HealthModel> _pendingModel = [];
    private readonly Dictionary<string, HealthModel> _pendingEdge = [];

    private void StepEndpoints(double now)
    {
        foreach (var t in Things)
        {
            if (t.Endpoint is { Status: "Creating" or "Updating" } ep && now >= ep.ReadyAt)
            {
                ep.Model = _pendingModel[t.Name]; ep.Status = "InService";
                ep.Transitions.Add(new StatusTransition(now, "InService", $"モデル v{ep.Model.Version}"));
                _log("AWS", Severity.Notice, $"エンドポイント {ep.Name} が InService(モデル v{ep.Model.Version})");
                UpdateShadow(t, "reported", new JsonObject { ["model_version"] = ep.Model.Version }, now);
            }
            if (t.Edge is { Status: "IN_PROGRESS" } ed && now >= ed.DoneAt)
            {
                ed.Model = _pendingEdge[t.Name]; ed.Status = "COMPLETED";
                _log(VName(t), Severity.Notice, $"Greengrass 配備完了: {ed.Component} {ed.Version}(機体上で推論可能)");
                UpdateShadow(t, "reported", new JsonObject { ["edge_component"] = $"{ed.Component}@{ed.Version}" }, now);
            }
        }
    }

    // ---------------- AWS Lambda → SageMaker InvokeEndpoint ----------------
    private void InvokeLambda(double now, ThingState t, JsonObject rec, Endpoint ep, double createdAt)
    {
        LambdaInvocations++;
        // コールドスタート / ウォーム時の処理時間・エンドポイント呼び出し時間は学習用の仮定値
        double lambdaMs = LambdaWarm ? 12 : 650;
        LambdaWarm = true;
        double invokeMs = 18 + Math.Abs(_n.Gauss(6));
        var features = ((JsonArray)rec["features"]!).Select(x => (double)x!).ToArray();
        var req = new JsonObject { ["instances"] = new JsonArray(new JsonObject { ["features"] = new JsonArray(features.Select(f => (JsonNode)f).ToArray()) }) };
        var score = ep.Model!.Score(features);
        ep.Invocations++;
        var resp = new JsonObject { ["scores"] = new JsonArray(new JsonObject { ["score"] = Math.Round(score, 4) }) };
        t.LastRequest = $"POST /endpoints/{ep.Name}/invocations\nContent-Type: application/json\nAccept: application/json\n\n{req.ToJsonString()}";
        t.LastResponse = $"HTTP/1.1 200\nContent-Type: application/json\nx-Amzn-Invoked-Production-Variant: AllTraffic\n\n{resp.ToJsonString()}";
        var done = now + (lambdaMs + invokeMs) / 1000;
        At(done, () => Decide(done, t, score, ep.Model.Forest.Threshold, createdAt, rec, "cloud"));
    }

    private void EdgeInfer(double now, ThingState t, JsonObject payload, HealthModel m, Simulation sim)
    {
        var f = ((JsonArray)payload["features"]!).Select(x => (double)x!).ToArray();
        var score = m.Score(f);
        var done = now + 0.004; // 機体上の推論(数 ms 程度を仮定)
        At(done, () => Decide(done, t, score, m.Forest.Threshold, now, payload, "edge"));
    }

    /// <summary>スコア判定: しきい値超えが ConsecutiveRequired 回続いたら異常(誤報を減らすためのデバウンス)。</summary>
    private void Decide(double now, ThingState t, double score, double thr, double createdAt, JsonObject rec, string where)
    {
        t.LastScore = score; t.LastScoreTime = now;
        bool active = (bool?)rec["airborne"] == true;
        bool over = active && score > thr;
        t.Streak = over ? t.Streak + 1 : 0;
        // 評価(シミュレーターが知る「本当に故障を入れているか」と比較)
        bool truth = FaultTruth?.Invoke(t) ?? false;
        if (active) { if (over && truth) t.TP++; else if (over) t.FP++; else if (truth) t.FN++; else t.TN++; }
        if (where == "edge")
        {
            // エッジ推論の結果もクラウドへ報告(つながっていれば)
            var inf = new JsonObject { ["thing"] = t.Name, ["ts"] = EpochMs(now), ["score"] = Math.Round(score, 4), ["threshold"] = Math.Round(thr, 4), ["model"] = t.Edge?.Version };
            if (t.Connected) AddLog(now, "↑", t, InferenceTopic(t), 0, inf.ToJsonString(), "Greengrass 推論結果の報告");
        }
        if (t.Streak < ConsecutiveRequired || t.AlertSent) return;
        t.AlertSent = true; t.Alerts++;
        var action = Policy == AlertPolicy.WarnOnly ? "NONE" : t.Vehicle == "drone" ? "RTL" : "HOLD";
        var cmd = new JsonObject
        {
            ["session-id"] = $"session-{Guid.NewGuid().ToString("N")[..12]}",
            ["res-topic"] = ResponseTopic(t),
            ["type"] = "health-alert", ["action"] = action,
            ["score"] = Math.Round(score, 4), ["threshold"] = Math.Round(thr, 4), ["consecutive"] = t.Streak,
            ["model_version"] = t.ModelVersion, ["inference"] = where,
        };
        _log(where == "edge" ? VName(t) : "AWS", Severity.Critical, $"異常検知({where}): スコア {score:F2} > しきい値 {thr:F2} が {t.Streak} 回連続 → 指令 {action}");
        if (where == "edge")
        {
            // 機体上で判断 → 通信を待たずに即実行
            DeliverCommand(now, t, cmd, createdAt);
        }
        else
        {
            var arrive = now + Latency();
            BrokerMessages++; MessagesMetered += 1;
            At(arrive, () =>
            {
                if (!t.Connected) { _log("AWS", Severity.Warning, $"{t.Name} が圏外のため指令は届かない(QoS1 持続セッションなら再接続後に配信)"); return; }
                AddLog(arrive, "↓", t, CommandTopic(t), 1, cmd.ToJsonString(), "Lambda → IoT Core Publish(指令)");
                DeliverCommand(arrive, t, cmd, createdAt);
            });
            UpdateShadow(t, "desired", new JsonObject { ["health"] = "inspect" }, now);
        }
    }

    public Func<ThingState, bool>? FaultTruth { get; set; }
    public Action<ThingState, string>? CommandHandler { get; set; }

    private void DeliverCommand(double now, ThingState t, JsonObject cmd, double createdAt)
    {
        t.LastE2eMs = (now - createdAt) * 1000;
        CommandHandler?.Invoke(t, (string)cmd["action"]!);
        var res = new JsonObject { ["session-id"] = cmd["session-id"]?.DeepClone(), ["status"] = "accepted", ["executed"] = cmd["action"]?.DeepClone() };
        if (t.Connected)
        {
            var at = now + Latency();
            At(at, () => AddLog(at, "↑", t, ResponseTopic(t), 1, res.ToJsonString(), "指令の実行結果(応答トピック)"));
        }
        UpdateShadow(t, "reported", new JsonObject { ["health"] = "anomaly", ["last_score"] = Math.Round(t.LastScore, 3) }, now);
    }

    public void ResetAlert(ThingState t) { t.AlertSent = false; t.Streak = 0; }

    // ---------------- 料金の概算(公式料金ページの例示単価) ----------------
    /// <summary>メッセージ 100 万件あたり 1.00 USD(料金ページの欧州(アイルランド)の例、5KB 単位で計量)。</summary>
    public const double UsdPerMillionMessages = 1.00;
    /// <summary>ルール起動・アクション実行 100 万件あたり 0.15 USD(料金ページのカナダ(中部)の例)。</summary>
    public const double UsdPerMillionRules = 0.15;
    /// <summary>接続 100 万分あたり 0.08 USD(料金ページの欧州(アイルランド)の例)。</summary>
    public const double UsdPerMillionConnMinutes = 0.08;
    public double EstimatedIotUsd =>
        MessagesMetered / 1e6 * UsdPerMillionMessages + (RulesTriggered + ActionsExecuted) / 1e6 * UsdPerMillionRules + ConnectionMinutes / 1e6 * UsdPerMillionConnMinutes;

    private static string VName(ThingState t) => t.Vehicle == "drone" ? DroneAutopilot.Name : RoverAutopilot.Name;
}

using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>「AWS 連携」タブ: 設定・故障注入・構成図・センサー・MQTT ログ・ルール/S3・学習/推論・シャドウ。</summary>
public sealed class AwsPanel : Panel
{
    private Simulation _sim = null!;
    private bool _sync;
    private readonly AwsDiagramView _diagram = new() { Dock = DockStyle.Fill };
    private readonly SensorPanel _sensor = new() { Dock = DockStyle.Fill };
    private readonly PlotView _plot = new() { Dock = DockStyle.Fill };
    private readonly TabControl _inner = new() { Dock = DockStyle.Fill };
    private readonly CheckBox _enabled = new() { Text = "AWS 連携を有効にする", AutoSize = true, Font = new Font("Yu Gothic UI", 9f, FontStyle.Bold) };
    private readonly CheckBox _auto = new() { Text = "シナリオ⑥の自動進行", AutoSize = true };
    private readonly ComboBox _ingest = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 150 };
    private readonly ComboBox _where = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 150 };
    private readonly ComboBox _policy = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 150 };
    private readonly NumericUpDown _consec = new() { Minimum = 1, Maximum = 20, Width = 45 };
    private readonly NumericUpDown _latency = new() { Minimum = 5, Maximum = 2000, Increment = 10, Width = 60 };
    private readonly CheckBox _droneOff = new() { Text = "ドローン圏外", AutoSize = true };
    private readonly CheckBox _roverOff = new() { Text = "ローバー圏外", AutoSize = true };
    private readonly ComboBox _propMotor = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 55 };
    private readonly NumericUpDown _propDmg = new() { Minimum = 0, Maximum = 1, Increment = 0.1m, DecimalPlaces = 1, Width = 50 };
    private readonly NumericUpDown _brgDmg = new() { Minimum = 0, Maximum = 1, Increment = 0.1m, DecimalPlaces = 1, Width = 50 };
    private readonly NumericUpDown _battAge = new() { Minimum = 0, Maximum = 3, Increment = 0.5m, DecimalPlaces = 1, Width = 50 };
    private readonly NumericUpDown _wheelDmg = new() { Minimum = 0, Maximum = 1, Increment = 0.1m, DecimalPlaces = 1, Width = 50 };
    private readonly NumericUpDown _cooling = new() { Minimum = 0, Maximum = 1, Increment = 0.1m, DecimalPlaces = 1, Width = 50 };
    // MQTT
    private readonly ListView _mqtt = new() { Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, VirtualMode = true, Font = new Font("Consolas", 9f) };
    private readonly TextBox _mqttDetail = Mono();
    private List<MqttLogEntry> _mqttView = [];
    private readonly ComboBox _mqttFilter = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 200 };
    // ルール・S3
    private readonly TextBox _sql = new() { Multiline = true, Dock = DockStyle.Top, Height = 52, Font = new Font("Consolas", 9.5f) };
    private readonly Label _sqlStatus = new() { Dock = DockStyle.Top, Height = 20 };
    private readonly TextBox _ruleOut = Mono();
    private readonly NumericUpDown _fhInterval = new() { Minimum = 0, Maximum = 900, Increment = 30, Width = 60 };
    private readonly NumericUpDown _fhSize = new() { Minimum = 1, Maximum = 128, Width = 50 };
    private readonly ListView _s3 = new() { Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, Font = new Font("Consolas", 8.5f) };
    // 学習・推論
    private readonly TextBox _ml = Mono();
    // シャドウ
    private readonly TextBox _shadow = Mono();
    private int _tick;

    private static TextBox Mono() => new() { Dock = DockStyle.Fill, Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Both, WordWrap = false, Font = new Font("Consolas", 9f), BackColor = Color.White };

    public AwsPanel()
    {
        Dock = DockStyle.Fill;
        var top = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 128, WrapContents = true, Padding = new Padding(2) };
        _ingest.Width = 120; _where.Width = 140; _policy.Width = 130;
        top.Controls.Add(_enabled); top.Controls.Add(_auto);
        top.Controls.Add(L("送信")); _ingest.Items.AddRange(["MQTT トピック", "Basic Ingest"]); top.Controls.Add(_ingest);
        top.SetFlowBreak(_ingest, true);
        top.Controls.Add(L("推論")); _where.Items.AddRange(["クラウド(SageMaker)", "エッジ(Greengrass)"]); top.Controls.Add(_where);
        top.Controls.Add(L("異常時")); _policy.Items.AddRange(["警告のみ", "自動で帰還/停止"]); top.Controls.Add(_policy);
        top.Controls.Add(L("連続")); top.Controls.Add(_consec); var lc = L("回で判定"); top.Controls.Add(lc);
        top.SetFlowBreak(lc, true);
        top.Controls.Add(L("LTE 片道遅延")); top.Controls.Add(_latency); top.Controls.Add(L("ms"));
        top.Controls.Add(_droneOff); top.Controls.Add(_roverOff);
        var reset = Btn("警報を解除", () => { foreach (var t in _sim.Aws.Things) _sim.Aws.ResetAlert(t); _sim.Log("AWS", Severity.Info, "警報状態を解除(再び検知可能)"); });
        top.Controls.Add(reset); top.SetFlowBreak(reset, true);
        top.Controls.Add(L("故障: プロペラ")); _propMotor.Items.AddRange(["M1", "M2", "M3", "M4"]); _propMotor.SelectedIndex = 1; top.Controls.Add(_propMotor); top.Controls.Add(_propDmg);
        top.Controls.Add(L("軸受")); top.Controls.Add(_brgDmg);
        top.Controls.Add(L("電池")); top.Controls.Add(_battAge);
        top.Controls.Add(L("ロ車輪")); top.Controls.Add(_wheelDmg);
        top.Controls.Add(L("冷却")); top.Controls.Add(_cooling);

        _inner.TabPages.Add(Page("構成図", _diagram));
        var sensorPage = new TabPage("センサー");
        var ss = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Horizontal, SplitterDistance = 400 };
        ss.Panel1.Controls.Add(_sensor); ss.Panel2.Controls.Add(_plot);
        sensorPage.Controls.Add(ss);
        sensorPage.Layout += (_, _) => { if (ss.Height > 500) ss.SplitterDistance = (int)(ss.Height * 0.56); };
        _inner.TabPages.Add(sensorPage);
        _plot.Plots =
        [
            new("異常スコア(ドローン)と しきい値 = 平均 + 3σ", "", [new("aws.drone.thr", "しきい値", Color.Red, true), new("aws.drone.score", "スコア", Color.DodgerBlue)]),
            new("異常スコア(ローバー)と しきい値", "", [new("aws.rover.thr", "しきい値", Color.Red, true), new("aws.rover.score", "スコア", Color.SeaGreen)]),
            new("ドローン振動 [m/s²](30 超は要注意)", "", [new("drone.vibe_x", "X", Color.Crimson), new("drone.vibe_y", "Y", Color.DarkOrange), new("drone.vibe_z", "Z", Color.SteelBlue)]),
            new("ローバー振動 Z [m/s²]・モーター温度 [℃]", "", [new("rover.vibe_z", "振動Z", Color.SeaGreen), new("rover.mtemp", "温度", Color.Firebrick)]),
        ];

        // MQTT
        var mqttPage = new TabPage("MQTT ログ");
        _mqtt.Columns.Add("時刻", 62); _mqtt.Columns.Add("向き", 36); _mqtt.Columns.Add("モノ", 130); _mqtt.Columns.Add("トピック", 330); _mqtt.Columns.Add("QoS", 36); _mqtt.Columns.Add("バイト", 52); _mqtt.Columns.Add("説明", 300);
        _mqtt.RetrieveVirtualItem += (_, e) =>
        {
            var m = e.ItemIndex < _mqttView.Count ? _mqttView[_mqttView.Count - 1 - e.ItemIndex] : null;
            e.Item = m is null ? new ListViewItem("") : new ListViewItem([$"{m.Time:F2}", m.Dir, m.Thing, m.Topic, m.Qos.ToString(), m.Bytes.ToString(), m.Note]);
            if (m is not null) e.Item.ForeColor = m.Dir switch { "↓" => Color.Firebrick, "☁" => Color.Purple, "×" => Color.Gray, _ => m.Thing.Contains("drone") ? Color.FromArgb(25, 90, 180) : Color.FromArgb(20, 120, 60) };
        };
        _mqtt.SelectedIndexChanged += (_, _) =>
        {
            if (_mqtt.SelectedIndices.Count == 0) return;
            var i = _mqtt.SelectedIndices[0];
            if (i >= _mqttView.Count) return;
            var m = _mqttView[_mqttView.Count - 1 - i];
            string pretty;
            try { pretty = JsonNode.Parse(m.Payload)!.ToJsonString(new JsonSerializerOptions { WriteIndented = true, Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping }); } catch { pretty = m.Payload; }
            var check = MqttTopic.ValidatePublish(m.Topic);
            _mqttDetail.Text = $"トピック: {m.Topic}\r\n  バイト数 {System.Text.Encoding.UTF8.GetByteCount(m.Topic)} / 256、スラッシュ {m.Topic.Count(c => c == '/')} 個(上限 7。Basic Ingest の先頭 3 個は数えない)  検証: {check ?? "OK"}\r\n" +
                $"QoS {m.Qos}  ペイロード {m.Bytes} バイト(上限 128KB・課金は 5KB 単位で {(m.Bytes + 5119) / 5120} 件分)\r\n{m.Note}\r\n\r\n{pretty.Replace("\n", "\r\n")}";
        };
        _mqttFilter.Items.AddRange(["すべて", "↑ 機体 → クラウド", "↓ クラウド → 機体", "シャドウ", "ドローンのみ", "ローバーのみ"]);
        _mqttFilter.SelectedIndex = 0;
        var mtop = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 30 };
        mtop.Controls.Add(L("絞り込み")); mtop.Controls.Add(_mqttFilter);
        var msplit = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Horizontal, SplitterDistance = 260 };
        msplit.Panel1.Controls.Add(_mqtt); msplit.Panel2.Controls.Add(_mqttDetail);
        mqttPage.Controls.Add(msplit); mqttPage.Controls.Add(mtop);
        _inner.TabPages.Add(mqttPage);

        // ルール・S3
        var rulePage = new TabPage("ルール・S3");
        var rtop = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 32 };
        rtop.Controls.Add(Btn("SQL を適用", () => { var err = _sim.Aws.SetRuleSql(_sql.Text.Trim()); _sqlStatus.Text = err is null ? "  適用しました(次のメッセージから有効)" : "  エラー: " + err; _sqlStatus.ForeColor = err is null ? Color.SeaGreen : Color.Firebrick; }, 90));
        rtop.Controls.Add(Btn("既定に戻す", () => { _sql.Text = AwsCloud.DefaultSql; _sim.Aws.SetRuleSql(AwsCloud.DefaultSql); }, 80));
        rtop.Controls.Add(L("│Firehose バッファ間隔")); rtop.Controls.Add(_fhInterval); rtop.Controls.Add(L("秒  サイズ")); rtop.Controls.Add(_fhSize); rtop.Controls.Add(L("MiB"));
        rtop.Controls.Add(Btn("適用", () => { var err = _sim.Aws.SetFirehose((int)_fhInterval.Value, (int)_fhSize.Value); _sqlStatus.Text = err ?? "  Firehose の BufferingHints を変更しました"; }, 50));
        var rsplit = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Vertical, SplitterDistance = 330 };
        var outBox = new GroupBox { Text = "ルールの出力(最新 1 件。SELECT で加工した結果が Firehose / Lambda へ渡る)", Dock = DockStyle.Fill };
        outBox.Controls.Add(_ruleOut); rsplit.Panel1.Controls.Add(outBox);
        var s3Box = new GroupBox { Text = "S3 バケット autosim-datalake(Firehose が配信したオブジェクト)", Dock = DockStyle.Fill };
        _s3.Columns.Add("配信時刻", 64); _s3.Columns.Add("件数", 44); _s3.Columns.Add("バイト", 66); _s3.Columns.Add("キー", 600);
        s3Box.Controls.Add(_s3); rsplit.Panel2.Controls.Add(s3Box);
        rulePage.Controls.Add(rsplit); rulePage.Controls.Add(_sqlStatus); rulePage.Controls.Add(_sql); rulePage.Controls.Add(rtop);
        rulePage.Layout += (_, _) => { if (rsplit.Width > 400) rsplit.SplitterDistance = (int)(rsplit.Width * 0.42); };
        _inner.TabPages.Add(rulePage);

        // 学習・推論
        var mlPage = new TabPage("学習・推論");
        var mtop2 = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 34 };
        foreach (var (label, veh) in new[] { ("ドローン", 0), ("ローバー", 1) })
        {
            mtop2.Controls.Add(L($"{label}:"));
            mtop2.Controls.Add(Btn("学習ジョブ開始", () => Msg(_sim.Aws.StartTraining(_sim.Time, T(veh))), 100));
            mtop2.Controls.Add(Btn("エンドポイント作成", () => Msg(_sim.Aws.DeployEndpoint(_sim.Time, T(veh))), 110));
            mtop2.Controls.Add(Btn("エッジへ配備", () => Msg(_sim.Aws.DeployEdge(_sim.Time, T(veh))), 90));
        }
        mlPage.Controls.Add(_ml); mlPage.Controls.Add(mtop2);
        _inner.TabPages.Add(mlPage);
        _inner.TabPages.Add(Page("デバイスシャドウ", _shadow));

        Controls.Add(_inner); Controls.Add(top);

        _enabled.CheckedChanged += (_, _) => { if (!_sync) { _sim.Aws.Enabled = _enabled.Checked; _sim.Log("AWS", Severity.Info, _enabled.Checked ? "AWS 連携を開始(MQTT 接続)" : "AWS 連携を停止"); } };
        _auto.CheckedChanged += (_, _) => { if (!_sync) _sim.AwsAutoProgress = _auto.Checked; };
        _ingest.SelectedIndexChanged += (_, _) => { if (!_sync) _sim.Aws.UseBasicIngest = _ingest.SelectedIndex == 1; };
        _where.SelectedIndexChanged += (_, _) => { if (!_sync) { _sim.Aws.Location = (InferenceLocation)_where.SelectedIndex; _sim.Log("AWS", Severity.Info, $"推論場所: {_where.SelectedItem}"); } };
        _policy.SelectedIndexChanged += (_, _) => { if (!_sync) _sim.Aws.Policy = (AlertPolicy)_policy.SelectedIndex; };
        _consec.ValueChanged += (_, _) => { if (!_sync) _sim.Aws.ConsecutiveRequired = (int)_consec.Value; };
        _latency.ValueChanged += (_, _) => { if (!_sync) _sim.Aws.LinkLatencyMs = (double)_latency.Value; };
        _droneOff.CheckedChanged += (_, _) => { if (!_sync) _sim.Aws.Drone.LinkUp = !_droneOff.Checked; };
        _roverOff.CheckedChanged += (_, _) => { if (!_sync) _sim.Aws.Rover.LinkUp = !_roverOff.Checked; };
        _propDmg.ValueChanged += (_, _) => { if (!_sync) Inject(DroneAutopilot.Name, $"プロペラ {_propMotor.SelectedItem} 損傷度", () => _sim.DroneHealth.PropDamage[_propMotor.SelectedIndex] = (double)_propDmg.Value, _propDmg.Value); };
        _propMotor.SelectedIndexChanged += (_, _) => { if (!_sync) { _sync = true; _propDmg.Value = (decimal)_sim.DroneHealth.PropDamage[_propMotor.SelectedIndex]; _brgDmg.Value = (decimal)_sim.DroneHealth.BearingWear[_propMotor.SelectedIndex]; _sync = false; } };
        _brgDmg.ValueChanged += (_, _) => { if (!_sync) Inject(DroneAutopilot.Name, $"モーター {_propMotor.SelectedItem} 軸受劣化", () => _sim.DroneHealth.BearingWear[_propMotor.SelectedIndex] = (double)_brgDmg.Value, _brgDmg.Value); };
        _battAge.ValueChanged += (_, _) => { if (!_sync) Inject(DroneAutopilot.Name, "電池劣化(内部抵抗の増加率)", () => _sim.DroneHealth.BatteryAging = (double)_battAge.Value, _battAge.Value); };
        _wheelDmg.ValueChanged += (_, _) => { if (!_sync) Inject(RoverAutopilot.Name, "車輪軸受の損傷度", () => _sim.RoverHealth.WheelBearingDamage = (double)_wheelDmg.Value, _wheelDmg.Value); };
        _cooling.ValueChanged += (_, _) => { if (!_sync) Inject(RoverAutopilot.Name, "モーター冷却不良", () => _sim.RoverHealth.CoolingBlocked = (double)_cooling.Value, _cooling.Value); };
    }

    public void SelectInner(string title) { foreach (TabPage p in _inner.TabPages) if (p.Text == title) _inner.SelectedTab = p; }
    public void SetMqttFilter(int i) => _mqttFilter.SelectedIndex = i;
    public void SelectMqttRow(int i) { if (_mqtt.VirtualListSize > i) { _mqtt.SelectedIndices.Clear(); _mqtt.SelectedIndices.Add(i); } }

    private ThingState T(int v) => v == 0 ? _sim.Aws.Drone : _sim.Aws.Rover;
    private void Msg(string? err) { if (err is not null) _sim.Log("AWS", Severity.Warning, err); }
    private void Inject(string who, string what, Action set, decimal v) { set(); _sim.Log(who, Severity.Notice, $"[故障注入] {what} = {v}"); }
    private static Label L(string s) => new() { Text = s, AutoSize = true, Padding = new Padding(0, 6, 0, 0) };
    private static Button Btn(string text, Action a, int w = 80) { var b = new Button { Text = text, Width = w, Height = 26 }; b.Click += (_, _) => a(); return b; }
    private static TabPage Page(string title, Control c) { var p = new TabPage(title); p.Controls.Add(c); return p; }

    public void Attach(Simulation sim)
    {
        _sim = sim;
        _diagram.Sim = _sensor.Sim = _plot.Sim = sim;
        _sync = true;
        var a = sim.Aws;
        _enabled.Checked = a.Enabled; _auto.Checked = sim.AwsAutoProgress;
        _ingest.SelectedIndex = a.UseBasicIngest ? 1 : 0; _where.SelectedIndex = (int)a.Location; _policy.SelectedIndex = (int)a.Policy;
        _consec.Value = a.ConsecutiveRequired; _latency.Value = (decimal)a.LinkLatencyMs;
        _droneOff.Checked = !a.Drone.LinkUp; _roverOff.Checked = !a.Rover.LinkUp;
        _propDmg.Value = 0; _brgDmg.Value = 0; _battAge.Value = 0; _wheelDmg.Value = 0; _cooling.Value = 0;
        _sql.Text = a.Rule.Sql; _sqlStatus.Text = ""; _fhInterval.Value = a.FirehoseIntervalS; _fhSize.Value = a.FirehoseSizeMiB;
        _sync = false;
        _mqttView = []; _mqtt.VirtualListSize = 0; _mqttDetail.Text = ""; _s3.Items.Clear(); _shownS3 = -1;
        RefreshView(true);
    }

    /// <summary>故障注入の数値が別経路(シナリオの自動進行)で変わったときに表示を合わせる。</summary>
    private void SyncFaults()
    {
        _sync = true;
        var h = _sim.DroneHealth; int m = Math.Max(0, _propMotor.SelectedIndex);
        if ((double)_propDmg.Value != h.PropDamage[m]) _propDmg.Value = (decimal)Math.Round(h.PropDamage[m], 1);
        if ((double)_wheelDmg.Value != _sim.RoverHealth.WheelBearingDamage) _wheelDmg.Value = (decimal)Math.Round(_sim.RoverHealth.WheelBearingDamage, 1);
        if (_enabled.Checked != _sim.Aws.Enabled) _enabled.Checked = _sim.Aws.Enabled;
        _sync = false;
    }

    private int _shownS3 = -1;

    public void RefreshView(bool force)
    {
        if (_sim is null) return;
        _tick++;
        SyncFaults();
        var tab = _inner.SelectedTab?.Text;
        switch (tab)
        {
            case "構成図": _diagram.Invalidate(); break;
            case "センサー": _sensor.Invalidate(); if (force || _tick % 2 == 0) _plot.Invalidate(); break;
            case "MQTT ログ":
                if (force || _tick % 6 == 0)
                {
                    int f = _mqttFilter.SelectedIndex;
                    _mqttView = _sim.Aws.Log.Where(m => f switch
                    {
                        1 => m.Dir == "↑", 2 => m.Dir == "↓", 3 => m.Topic.Contains("/shadow/"), 4 => m.Thing.Contains("drone"), 5 => m.Thing.Contains("rover"), _ => true,
                    }).TakeLast(500).ToList();
                    _mqtt.VirtualListSize = _mqttView.Count; _mqtt.Invalidate();
                }
                break;
            case "ルール・S3":
                if (force || _tick % 10 == 0)
                {
                    _ruleOut.Text = (_sim.Aws.LastRuleOutput == "" ? "(まだメッセージがありません)" : Unescape(_sim.Aws.LastRuleOutput)).Replace("\n", "\r\n");
                    if (_sim.Aws.S3.Count != _shownS3)
                    {
                        _s3.BeginUpdate(); _s3.Items.Clear();
                        foreach (var o in Enumerable.Reverse(_sim.Aws.S3)) _s3.Items.Add(new ListViewItem([$"{o.Time:F0}", o.Records.ToString(), o.Bytes.ToString("N0"), o.Key]));
                        _s3.EndUpdate(); _shownS3 = _sim.Aws.S3.Count;
                    }
                }
                break;
            case "学習・推論": if (force || _tick % 10 == 0) _ml.Text = MlText(); break;
            case "デバイスシャドウ":
                if (force || _tick % 10 == 0)
                {
                    var sb = new StringBuilder();
                    foreach (var t in _sim.Aws.Things)
                    {
                        sb.AppendLine($"=== {t.Name}(クラシックシャドウ $aws/things/{t.Name}/shadow)===");
                        sb.AppendLine(Unescape(t.Shadow.ToJsonString(new JsonSerializerOptions { WriteIndented = true })));
                        sb.AppendLine();
                    }
                    sb.AppendLine("desired(クラウドが望む状態)と reported(機体が報告した状態)の差分は /update/delta トピックで機体に通知される。");
                    sb.AppendLine("version は更新のたびに 1 増え、古い版での更新は拒否される(楽観的ロック)。");
                    _shadow.Text = sb.ToString().Replace("\n", "\r\n").Replace("\r\r", "\r");
                }
                break;
        }
    }

    private static string Unescape(string json)
    {
        try { return JsonNode.Parse(json)!.ToJsonString(new JsonSerializerOptions { WriteIndented = true, Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping }); }
        catch { return json; }
    }

    private string MlText()
    {
        var a = _sim.Aws; var sb = new StringBuilder();
        foreach (var t in a.Things)
        {
            sb.AppendLine($"■ {t.Name}");
            sb.AppendLine($"  S3 のレコード {a.S3Records(t)} 件 / うち学習に使える(動作中・暖機 {a.WarmupS:F0} 秒以降){a.UsableRecords(t)} 件(最低 {a.MinTrainingRecords} 件)");
            var j = t.Job;
            if (j is null) sb.AppendLine("  学習ジョブ: 未実行");
            else
            {
                sb.AppendLine($"  学習ジョブ {j.Name}  TrainingJobStatus={j.Status}  SecondaryStatus={j.SecondaryStatus}");
                sb.AppendLine($"    アルゴリズム: 組み込み Random Cut Forest  インスタンス {j.InstanceType}  入力 {j.Records} レコード(text/csv 相当)");
                sb.AppendLine($"    HyperParameters: {string.Join(", ", j.HyperParameters.Select(kv => $"{kv.Key}={kv.Value}"))}");
                foreach (var tr in j.Transitions) sb.AppendLine($"    {tr.Time,7:F1}s  {tr.Status,-12} {tr.Message}");
                if (j.Status == "Completed") sb.AppendLine($"    モデル成果物: {j.ModelArtifact}");
            }
            if (a.TrainedModel(t) is { } m)
            {
                sb.AppendLine($"  モデル v{m.Version}: 特徴量 [{string.Join(", ", m.FeatureNames)}]");
                sb.AppendLine($"    前処理(標準化) 平均 [{string.Join(", ", m.Mean.Select(x => x.ToString("F2")))}]");
                sb.AppendLine($"                   標準偏差 [{string.Join(", ", m.Std.Select(x => x.ToString("F2")))}]");
                sb.AppendLine($"    しきい値 = スコア平均 {m.Forest.ScoreMean:F3} + 3 × σ {m.Forest.ScoreStd:F3} = {m.Forest.Threshold:F3}(木の構築に使わなかった較正用 {m.Forest.CalibrationPoints} 件で算出)");
            }
            var ep = t.Endpoint;
            sb.AppendLine(ep is null ? "  エンドポイント: 未作成" : $"  エンドポイント {ep.Name}: {ep.Status}  {ep.InstanceType}  呼び出し {ep.Invocations} 回");
            if (ep is not null) foreach (var tr in ep.Transitions) sb.AppendLine($"    {tr.Time,7:F1}s  {tr.Status,-10} {tr.Message}");
            sb.AppendLine(t.Edge is null ? "  Greengrass: 未配備" : $"  Greengrass: {t.Edge.Component} {t.Edge.Version}  {t.Edge.Status}");
            sb.AppendLine($"  最新スコア {(double.IsNaN(t.LastScore) ? "―" : t.LastScore.ToString("F3"))}  連続超過 {t.Streak} / {a.ConsecutiveRequired}  警報 {t.Alerts} 回  直近の検知遅延 {(double.IsNaN(t.LastE2eMs) ? "―" : t.LastE2eMs.ToString("F0") + " ms")}");
            int tot = t.TP + t.FP + t.TN + t.FN;
            if (tot > 0)
            {
                double prec = t.TP + t.FP > 0 ? (double)t.TP / (t.TP + t.FP) : double.NaN, rec = t.TP + t.FN > 0 ? (double)t.TP / (t.TP + t.FN) : double.NaN;
                sb.AppendLine($"  評価(1 件ごとの判定 vs シミュレーターが知る正解): TP {t.TP}  FP {t.FP}  TN {t.TN}  FN {t.FN}  適合率 {Pct(prec)}  再現率 {Pct(rec)}  誤報率 {Pct(t.FP + t.TN > 0 ? (double)t.FP / (t.FP + t.TN) : double.NaN)}");
            }
            if (t.LastRequest != "")
            {
                sb.AppendLine("  直近の InvokeEndpoint(Lambda が送ったリクエストとレスポンス):");
                foreach (var l in (t.LastRequest + "\n---\n" + t.LastResponse).Split('\n')) sb.AppendLine("    " + l);
            }
            sb.AppendLine();
        }
        return sb.ToString().Replace("\r\n", "\n").Replace("\n", "\r\n");
    }

    private static string Pct(double v) => double.IsNaN(v) ? "―" : v.ToString("P1");
}

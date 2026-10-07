using System.Diagnostics;
using System.Text;
using AutoSim.Core;

namespace AutoSim.App;

public sealed class MainForm : Form
{
    private Simulation _sim;
    private readonly MapView _map = new() { Dock = DockStyle.Fill };
    private readonly InstrumentPanel _inst = new() { Dock = DockStyle.Fill };
    private readonly PlotView _plot = new() { Dock = DockStyle.Fill };
    private readonly BlockDiagramView _block = new() { Dock = DockStyle.Fill };
    private readonly AwsPanel _aws = new();
    private readonly TabControl _tabs = new() { Dock = DockStyle.Fill };
    private readonly ListView _log = new() { Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, HeaderStyle = ColumnHeaderStyle.Nonclickable };
    private readonly ListView _mav = new() { Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, VirtualMode = true, MultiSelect = false };
    private readonly TextBox _mavDetail = new() { Dock = DockStyle.Fill, Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Both, Font = new Font("Consolas", 9f), WordWrap = false, BackColor = Color.White };
    private readonly Label _mavStats = new() { Dock = DockStyle.Top, Height = 22, TextAlign = ContentAlignment.MiddleLeft };
    private readonly ComboBox _mavFilter = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 230 };
    private readonly CheckBox _mavPause = new() { Text = "表示を止める", AutoSize = true };
    private readonly ToolStripComboBox _scenarioBox = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 330 };
    private readonly ToolStripComboBox _speedBox = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 70 };
    private readonly ToolStripComboBox _followBox = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 90 };
    private readonly ToolStripButton _pauseBtn = new("⏸ 一時停止");
    private readonly ToolStripButton _startBtn = new("▶ 開始") { Font = new Font("Yu Gothic UI", 9.5f, FontStyle.Bold) };
    private readonly ToolStripStatusLabel _status = new() { Spring = true, TextAlign = ContentAlignment.MiddleLeft };
    private readonly ToolStripStatusLabel _perf = new();
    private readonly Label _scDesc = new() { AutoSize = false, Dock = DockStyle.Fill, Font = new Font("Yu Gothic UI", 9f) };
    private readonly Label _droneMode = new() { AutoSize = true, Font = new Font("Yu Gothic UI", 9.5f, FontStyle.Bold), ForeColor = Color.FromArgb(25, 110, 210) };
    private readonly Label _roverMode = new() { AutoSize = true, Font = new Font("Yu Gothic UI", 9.5f, FontStyle.Bold), ForeColor = Color.FromArgb(20, 140, 70) };
    private readonly RadioButton _addDrone = new() { Text = "ドローン", AutoSize = true };
    private readonly RadioButton _addRover = new() { Text = "ローバー", AutoSize = true, Checked = true };
    private readonly RadioButton _addNone = new() { Text = "追加しない", AutoSize = true };
    private readonly NumericUpDown _wpAlt = new() { Minimum = 5, Maximum = 100, Value = 20, Width = 55 };
    private readonly ComboBox _plotGroup = new() { DropDownStyle = ComboBoxStyle.DropDownList, Dock = DockStyle.Top };
    private readonly TreeView _guideTree = new() { Dock = DockStyle.Left, Width = 230, HideSelection = false, Font = new Font("Yu Gothic UI", 9.5f) };
    private readonly RichTextBox _guideText = new() { Dock = DockStyle.Fill, ReadOnly = true, BackColor = Color.White, Font = new Font("Yu Gothic UI", 10f), DetectUrls = true, BorderStyle = BorderStyle.None };

    // 故障注入・環境
    private readonly TrackBar _windSpeed = new() { Minimum = 0, Maximum = 15, TickFrequency = 1, Width = 170 };
    private readonly NumericUpDown _windDir = new() { Minimum = 0, Maximum = 359, Increment = 15, Width = 60 };
    private readonly CheckBox _gust = new() { Text = "突風", AutoSize = true };
    private readonly ComboBox _gpsDrone = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 95 };
    private readonly ComboBox _gpsRover = new() { DropDownStyle = ComboBoxStyle.DropDownList, Width = 95 };
    private readonly CheckBox _rcDrone = new() { Text = "ドローン RC 喪失", AutoSize = true };
    private readonly CheckBox _rcRover = new() { Text = "ローバー RC 喪失", AutoSize = true };
    private readonly CheckBox _motorFail = new() { Text = "モーター1 故障", AutoSize = true };
    private readonly CheckBox _lidarFail = new() { Text = "LiDAR 故障", AutoSize = true };
    private readonly CheckBox _fence = new() { Text = "ジオフェンス", AutoSize = true };
    private readonly NumericUpDown _fenceR = new() { Minimum = 30, Maximum = 150, Value = 90, Width = 55 };
    private readonly Label _windLbl = new() { AutoSize = true };

    // ゲイン
    private readonly Dictionary<string, NumericUpDown> _gain = [];
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 33 };
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private double _lastT, _speed = 1, _fpsAcc; private int _frames, _fps;
    private bool _paused, _syncing;
    private int _logCount;
    private List<MavFrame> _mavView = [];

    public MainForm(Scenario? first = null)
    {
        Text = "ラジコンカー × ドローン 自動制御シミュレーター";
        Font = new Font("Yu Gothic UI", 9f);
        Size = new Size(1600, 980);
        MinimumSize = new Size(1200, 760);
        StartPosition = FormStartPosition.CenterScreen;
        try { Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath); } catch { }

        _sim = new Simulation(first ?? Scenarios.DroneBasic);
        BuildToolbar();
        BuildLayout();
        AttachSim();
        _timer.Tick += (_, _) => OnTick();
        _timer.Start();
        Shown += (_, _) => _map.FitAll();
    }

    // ================= レイアウト =================
    private void BuildToolbar()
    {
        var ts = new ToolStrip { GripStyle = ToolStripGripStyle.Hidden, Padding = new Padding(6, 2, 6, 2), ImageScalingSize = new Size(16, 16) };
        _scenarioBox.AutoSize = false; _scenarioBox.Size = new Size(340, 25);
        _speedBox.AutoSize = false; _speedBox.Size = new Size(64, 25);
        _followBox.AutoSize = false; _followBox.Size = new Size(84, 25);
        ts.Items.Add(new ToolStripLabel("シナリオ"));
        foreach (var s in Scenarios.All) _scenarioBox.Items.Add(s);
        _scenarioBox.SelectedItem = _sim.Scenario;
        _scenarioBox.SelectedIndexChanged += (_, _) => { if (!_syncing && _scenarioBox.SelectedItem is Scenario s) LoadScenario(s); };
        ts.Items.Add(_scenarioBox);
        _startBtn.Click += (_, _) => { _sim.RequestStart(); if (_paused) TogglePause(); };
        ts.Items.Add(_startBtn);
        _pauseBtn.Click += (_, _) => TogglePause();
        ts.Items.Add(_pauseBtn);
        var reset = new ToolStripButton("⟲ リセット");
        reset.Click += (_, _) => LoadScenario(_sim.Scenario);
        ts.Items.Add(reset);
        ts.Items.Add(new ToolStripSeparator());
        ts.Items.Add(new ToolStripLabel("速度"));
        foreach (var s in new[] { "×0.25", "×0.5", "×1", "×2", "×4", "×8" }) _speedBox.Items.Add(s);
        _speedBox.SelectedItem = "×1";
        _speedBox.SelectedIndexChanged += (_, _) => _speed = double.Parse(((string)_speedBox.SelectedItem!)[1..]);
        ts.Items.Add(_speedBox);
        ts.Items.Add(new ToolStripSeparator());
        ts.Items.Add(new ToolStripLabel("追従"));
        _followBox.Items.AddRange(["なし", "ドローン", "ローバー"]);
        _followBox.SelectedIndex = 0;
        _followBox.SelectedIndexChanged += (_, _) => _map.Follow = _followBox.SelectedIndex switch { 1 => "drone", 2 => "rover", _ => "" };
        ts.Items.Add(_followBox);
        var fit = new ToolStripButton("全体表示");
        fit.Click += (_, _) => { _followBox.SelectedIndex = 0; _map.FitAll(); };
        ts.Items.Add(fit);
        var view = new ToolStripDropDownButton("表示");
        AddToggle(view, "軌跡", true, v => _map.ShowTrails = v);
        AddToggle(view, "LiDAR の光線", true, v => _map.ShowLidar = v);
        AddToggle(view, "推定位置と 2σ 円", true, v => _map.ShowEstimate = v);
        AddToggle(view, "カメラ撮影範囲", true, v => _map.ShowCamera = v);
        AddToggle(view, "未知の障害物(破線)", true, v => _map.ShowUnknown = v);
        AddToggle(view, "10m グリッド", true, v => _map.ShowGrid = v);
        ts.Items.Add(view);
        Controls.Add(ts);

        var ss = new StatusStrip();
        ss.Items.Add(_status); ss.Items.Add(_perf);
        Controls.Add(ss);
    }

    private void AddToggle(ToolStripDropDownButton dd, string text, bool init, Action<bool> set)
    {
        var item = new ToolStripMenuItem(text) { Checked = init, CheckOnClick = true };
        item.CheckedChanged += (_, _) => { set(item.Checked); _map.Invalidate(); };
        dd.DropDownItems.Add(item);
    }

    private void BuildLayout()
    {
        var split = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Vertical, FixedPanel = FixedPanel.Panel2, SplitterWidth = 5 };
        var left = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Horizontal, FixedPanel = FixedPanel.Panel2, SplitterWidth = 5 };
        left.Panel1.Controls.Add(_map);
        _log.Columns.Add("時刻", 70); _log.Columns.Add("機体", 70); _log.Columns.Add("重要度", 80); _log.Columns.Add("内容", 900);
        _log.Font = new Font("Yu Gothic UI", 9f);
        left.Panel2.Controls.Add(_log);
        split.Panel1.Controls.Add(left);
        split.Panel2.Controls.Add(_tabs);
        Controls.Add(split);
        split.BringToFront();
        Load += (_, _) =>
        {
            split.SplitterDistance = Math.Max(500, ClientSize.Width - 640);
            left.SplitterDistance = Math.Max(300, left.Height - 170);
        };

        _tabs.TabPages.Add(BuildOpsTab());
        var ti = new TabPage("計器"); ti.Controls.Add(_inst); _tabs.TabPages.Add(ti);
        var tp = new TabPage("グラフ");
        foreach (var k in PlotView.Groups.Keys) _plotGroup.Items.Add(k);
        _plotGroup.SelectedIndexChanged += (_, _) => { _plot.Plots = PlotView.Groups[(string)_plotGroup.SelectedItem!]; _plot.Invalidate(); };
        _plotGroup.SelectedIndex = 0;
        tp.Controls.Add(_plot); tp.Controls.Add(_plotGroup);
        _tabs.TabPages.Add(tp);
        var tb = new TabPage("制御ブロック図"); tb.Controls.Add(_block); _tabs.TabPages.Add(tb);
        _tabs.TabPages.Add(BuildMavTab());
        var tw = new TabPage("AWS連携"); tw.Controls.Add(_aws); _tabs.TabPages.Add(tw);
        _tabs.TabPages.Add(BuildGuideTab());
        _tabs.SelectedIndexChanged += (_, _) => RefreshTab(true);

        _map.MapClicked += OnMapClicked;
    }

    private TabPage BuildOpsTab()
    {
        var page = new TabPage("操作");
        var flow = new FlowLayoutPanel { Dock = DockStyle.Fill, FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoScroll = true, Padding = new Padding(4) };
        page.Controls.Add(flow);
        int W = 590;

        var desc = new GroupBox { Text = "シナリオと観察ポイント", Width = W, Height = 190 };
        desc.Controls.Add(_scDesc);
        flow.Controls.Add(desc);

        // ドローン
        var gd = new GroupBox { Text = "ドローン(PX4 流儀)", Width = W, Height = 82 };
        var fd = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = true };
        fd.Controls.Add(Btn("ARM", () => _sim.Drone.Arm()));
        fd.Controls.Add(Btn("離陸 10m", () => _sim.Drone.CmdTakeoff()));
        fd.Controls.Add(Btn("MISSION", () => _sim.Drone.CmdMission()));
        fd.Controls.Add(Btn("HOLD", () => _sim.Drone.CmdHold()));
        fd.Controls.Add(Btn("RETURN", () => _sim.Drone.CmdReturn()));
        fd.Controls.Add(Btn("LAND", () => _sim.Drone.CmdLand()));
        fd.Controls.Add(Btn("DISARM", () => { if (_sim.Drone.Body.OnGround) _sim.Drone.Disarm(); else _sim.Log(DroneAutopilot.Name, Severity.Warning, "飛行中はディスアームできません(墜落するため)"); }));
        fd.Controls.Add(_droneMode);
        gd.Controls.Add(fd); flow.Controls.Add(gd);

        var gr = new GroupBox { Text = "ローバー(ArduPilot Rover 流儀)", Width = W, Height = 56 };
        var fr = new FlowLayoutPanel { Dock = DockStyle.Fill };
        fr.Controls.Add(Btn("ARM", () => _sim.Rover.Arm()));
        fr.Controls.Add(Btn("AUTO", () => _sim.Rover.CmdAuto()));
        fr.Controls.Add(Btn("HOLD", () => _sim.Rover.CmdHold()));
        fr.Controls.Add(Btn("RTL", () => _sim.Rover.CmdRtl()));
        fr.Controls.Add(Btn("DISARM", () => _sim.Rover.Disarm()));
        fr.Controls.Add(_roverMode);
        gr.Controls.Add(fr); flow.Controls.Add(gr);

        var gw = new GroupBox { Text = "地図クリックでウェイポイント追加(右クリック = 最後の点を削除)", Width = W, Height = 56 };
        var fw = new FlowLayoutPanel { Dock = DockStyle.Fill };
        fw.Controls.Add(new Label { Text = "追加先", AutoSize = true, Padding = new Padding(0, 6, 0, 0) });
        fw.Controls.AddRange([_addRover, _addDrone, _addNone]);
        fw.Controls.Add(new Label { Text = "ドローン高度", AutoSize = true, Padding = new Padding(8, 6, 0, 0) });
        fw.Controls.Add(_wpAlt);
        fw.Controls.Add(Btn("経路を全消去", () => { _sim.Rover.Waypoints.Clear(); _sim.Drone.Mission.Clear(); _sim.Log("システム", Severity.Info, "ウェイポイントを消去しました"); }, 100));
        gw.Controls.Add(fw); flow.Controls.Add(gw);

        // 環境・故障注入
        var gf = new GroupBox { Text = "環境・故障注入", Width = W, Height = 150 };
        var tf = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1 };
        var r1 = new FlowLayoutPanel { AutoSize = true, WrapContents = false };
        r1.Controls.Add(new Label { Text = "風速", AutoSize = true, Padding = new Padding(0, 6, 0, 0) });
        r1.Controls.Add(_windSpeed); r1.Controls.Add(_windLbl);
        r1.Controls.Add(new Label { Text = "風向(から)", AutoSize = true, Padding = new Padding(6, 6, 0, 0) });
        r1.Controls.Add(_windDir); r1.Controls.Add(_gust);
        var r2 = new FlowLayoutPanel { AutoSize = true, WrapContents = false };
        foreach (var cb in new[] { _gpsDrone, _gpsRover }) cb.Items.AddRange(["正常", "精度低下", "喪失"]);
        r2.Controls.Add(new Label { Text = "GPS ドローン", AutoSize = true, Padding = new Padding(0, 6, 0, 0) }); r2.Controls.Add(_gpsDrone);
        r2.Controls.Add(new Label { Text = "ローバー", AutoSize = true, Padding = new Padding(4, 6, 0, 0) }); r2.Controls.Add(_gpsRover);
        r2.Controls.Add(_fence); r2.Controls.Add(_fenceR); r2.Controls.Add(new Label { Text = "m", AutoSize = true, Padding = new Padding(0, 6, 0, 0) });
        var r3 = new FlowLayoutPanel { AutoSize = true, WrapContents = false };
        r3.Controls.AddRange([_rcDrone, _rcRover, _motorFail, _lidarFail]);
        var r4 = new FlowLayoutPanel { AutoSize = true, WrapContents = false };
        r4.Controls.Add(Btn("ドローン電池 −15%", () => DrainBattery(_sim.Drone.Battery, DroneAutopilot.Name), 130));
        r4.Controls.Add(Btn("ローバー電池 −15%", () => DrainBattery(_sim.Rover.Battery, RoverAutopilot.Name), 130));
        tf.Controls.Add(r1); tf.Controls.Add(r2); tf.Controls.Add(r3); tf.Controls.Add(r4);
        gf.Controls.Add(tf); flow.Controls.Add(gf);

        _windSpeed.ValueChanged += (_, _) => { if (!_syncing) _sim.World.Wind.SpeedMs = _windSpeed.Value; _windLbl.Text = $"{_windSpeed.Value} m/s"; };
        _windDir.ValueChanged += (_, _) => { if (!_syncing) _sim.World.Wind.FromDeg = (double)_windDir.Value; };
        _gust.CheckedChanged += (_, _) => { if (!_syncing) _sim.World.Wind.Gusty = _gust.Checked; };
        _gpsDrone.SelectedIndexChanged += (_, _) => { if (!_syncing) { _sim.Drone.Gps.Condition = (GpsCondition)_gpsDrone.SelectedIndex; _sim.Log(DroneAutopilot.Name, Severity.Notice, $"[故障注入] GPS: {_gpsDrone.SelectedItem}"); } };
        _gpsRover.SelectedIndexChanged += (_, _) => { if (!_syncing) { _sim.Rover.Gps.Condition = (GpsCondition)_gpsRover.SelectedIndex; _sim.Log(RoverAutopilot.Name, Severity.Notice, $"[故障注入] GPS: {_gpsRover.SelectedItem}"); } };
        _rcDrone.CheckedChanged += (_, _) => { if (!_syncing) { _sim.Drone.RcLinkLost = _rcDrone.Checked; _sim.Log(DroneAutopilot.Name, Severity.Notice, _rcDrone.Checked ? "[故障注入] RC 送信機の電波が途絶" : "[故障注入] RC 信号が復帰"); } };
        _rcRover.CheckedChanged += (_, _) => { if (!_syncing) { _sim.Rover.RcLinkLost = _rcRover.Checked; _sim.Log(RoverAutopilot.Name, Severity.Notice, _rcRover.Checked ? "[故障注入] RC 送信機の電波が途絶" : "[故障注入] RC 信号が復帰"); } };
        _motorFail.CheckedChanged += (_, _) => { if (!_syncing) { _sim.Drone.Body.MotorFailed[0] = _motorFail.Checked; _sim.Log(DroneAutopilot.Name, Severity.Notice, _motorFail.Checked ? "[故障注入] モーター1(右前)停止" : "[故障注入] モーター1 復帰"); } };
        _lidarFail.CheckedChanged += (_, _) => { if (!_syncing) { _sim.Rover.Lidar.Failed = _lidarFail.Checked; _sim.Log(RoverAutopilot.Name, Severity.Notice, _lidarFail.Checked ? "[故障注入] LiDAR 停止" : "[故障注入] LiDAR 復帰"); } };
        _fence.CheckedChanged += (_, _) => { if (!_syncing) _sim.World.Fence.Enabled = _fence.Checked; _map.Invalidate(); };
        _fenceR.ValueChanged += (_, _) => { if (!_syncing) _sim.World.Fence.MaxHorizontal = (double)_fenceR.Value; };

        // ゲイン
        var gg = new GroupBox { Text = "制御パラメーター(変更は即時反映)", Width = W, Height = 168 };
        var tg = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 4, AutoSize = false };
        tg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 32)); tg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 18));
        tg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 32)); tg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 18));
        void Add(string key, string label, decimal min, decimal max, decimal inc, int dec)
        {
            tg.Controls.Add(new Label { Text = label, AutoSize = true, Anchor = AnchorStyles.Left, Padding = new Padding(0, 4, 0, 0) });
            var n = new NumericUpDown { Minimum = min, Maximum = max, Increment = inc, DecimalPlaces = dec, Width = 70 };
            n.ValueChanged += (_, _) => { if (!_syncing) ApplyGain(key, (double)n.Value); };
            _gain[key] = n; tg.Controls.Add(n);
        }
        Add("posP", "ドローン 位置 P", 0.1m, 5, 0.05m, 2);
        Add("velP", "ドローン 速度 P", 0.2m, 8, 0.1m, 2);
        Add("attP", "ドローン 姿勢 P", 0.5m, 20, 0.5m, 1);
        Add("rateP", "ドローン 角速度 P", 2, 60, 1, 0);
        Add("cruise", "ドローン 巡航 m/s", 1, 12, 0.5m, 1);
        Add("tilt", "ドローン 最大傾斜°", 10, 45, 1, 0);
        Add("laGain", "ローバー 注視ゲイン", 0, 2, 0.1m, 2);
        Add("laMin", "ローバー 最小注視 m", 0.5m, 6, 0.25m, 2);
        Add("rspd", "ローバー 巡航 m/s", 0.5m, 8, 0.5m, 1);
        Add("rspP", "ローバー 速度 P", 0.05m, 2, 0.05m, 2);
        gg.Controls.Add(tg); flow.Controls.Add(gg);
        flow.Controls.Add(Btn("パラメーターを既定値に戻す", () => { var s = _sim.Scenario; LoadScenario(s); }, 200));
        return page;
    }

    private static Button Btn(string text, Action a, int w = 72)
    {
        var b = new Button { Text = text, Width = w, Height = 28, Margin = new Padding(2) };
        b.Click += (_, _) => a();
        return b;
    }

    private void DrainBattery(Battery b, string who)
    {
        b.ForceRemaining(Math.Max(0, b.Remaining - 0.15));
        _sim.Log(who, Severity.Notice, $"[故障注入] 電池残量を {b.Remaining:P0} に減らしました");
    }

    private TabPage BuildMavTab()
    {
        var page = new TabPage("MAVLink");
        var top = new FlowLayoutPanel { Dock = DockStyle.Top, Height = 32 };
        top.Controls.Add(new Label { Text = "絞り込み", AutoSize = true, Padding = new Padding(0, 7, 0, 0) });
        _mavFilter.Items.Add("すべて");
        _mavFilter.Items.Add("SYS 1(ドローン)"); _mavFilter.Items.Add("SYS 2(ローバー)");
        foreach (var d in Mavlink.All) _mavFilter.Items.Add(d.Name);
        _mavFilter.SelectedIndex = 0;
        top.Controls.Add(_mavFilter); top.Controls.Add(_mavPause);
        _mav.Columns.Add("時刻", 70); _mav.Columns.Add("SYS", 40); _mav.Columns.Add("SEQ", 42); _mav.Columns.Add("メッセージ", 170); _mav.Columns.Add("長さ", 44); _mav.Columns.Add("バイト列(16 進)", 600);
        _mav.Font = new Font("Consolas", 9f);
        _mav.RetrieveVirtualItem += (_, e) =>
        {
            var f = e.ItemIndex < _mavView.Count ? _mavView[_mavView.Count - 1 - e.ItemIndex] : null;
            e.Item = f is null ? new ListViewItem("") : new ListViewItem([$"{f.Time:F2}", f.SysId.ToString(), f.Seq.ToString(), $"{f.Def.Name}({f.Def.Id})", f.Bytes.Length.ToString(), f.Hex]);
            if (f is not null) e.Item.ForeColor = f.SysId == 1 ? Color.FromArgb(25, 90, 180) : Color.FromArgb(20, 120, 60);
        };
        _mav.SelectedIndexChanged += (_, _) => ShowMavDetail();
        var split = new SplitContainer { Dock = DockStyle.Fill, Orientation = Orientation.Horizontal, SplitterDistance = 300 };
        split.Panel1.Controls.Add(_mav);
        split.Panel2.Controls.Add(_mavDetail);
        page.Controls.Add(split); page.Controls.Add(_mavStats); page.Controls.Add(top);
        page.Layout += (_, _) => { if (split.Height > 400) split.SplitterDistance = split.Height / 2; };
        return page;
    }

    private void ShowMavDetail()
    {
        if (_mav.SelectedIndices.Count == 0) return;
        var i = _mav.SelectedIndices[0];
        if (i >= _mavView.Count) return;
        var f = _mavView[_mavView.Count - 1 - i];
        var b = f.Bytes; int len = b[1];
        var sb = new StringBuilder();
        sb.AppendLine($"{f.Def.Name}  (msgid {f.Def.Id} / CRC_EXTRA {f.Def.CrcExtra})   送信元 SYS {f.SysId} COMP {f.CompId}   時刻 {f.Time:F3}s");
        sb.AppendLine(new string('─', 80));
        sb.AppendLine($"[0]     {b[0]:X2}         STX(MAVLink 2 の開始バイト 0xFD)");
        sb.AppendLine($"[1]     {b[1]:X2}         ペイロード長 = {len} バイト(定義 {f.Def.Length} バイトから末尾の 0 を切り詰め)");
        sb.AppendLine($"[2]     {b[2]:X2}         incompat_flags(1 なら署名付き)");
        sb.AppendLine($"[3]     {b[3]:X2}         compat_flags");
        sb.AppendLine($"[4]     {b[4]:X2}         シーケンス番号 {b[4]}(送信元ごとに 0〜255 で循環。欠落の検出に使う)");
        sb.AppendLine($"[5]     {b[5]:X2}         システム ID {b[5]}");
        sb.AppendLine($"[6]     {b[6]:X2}         コンポーネント ID {b[6]}(1 = オートパイロット)");
        sb.AppendLine($"[7..9]  {b[7]:X2} {b[8]:X2} {b[9]:X2}   メッセージ ID {f.Def.Id}(24bit リトルエンディアン)");
        sb.AppendLine($"[10..{9 + len}] ペイロード {len} バイト");
        sb.AppendLine($"[{10 + len}..{11 + len}] {b[10 + len]:X2} {b[11 + len]:X2}   CRC-16/MCRF4XX(ヘッダー[1..9]+ペイロード → 最後に CRC_EXTRA を加算)");
        var parsed = Mavlink.Parse(b);
        sb.AppendLine($"受信側での CRC 検証: {(parsed is null ? "NG" : "OK(解析できました)")}");
        sb.AppendLine(new string('─', 80));
        sb.AppendLine("フィールド(ワイヤ順 = 型サイズの大きい順)");
        if (parsed is { } p)
        {
            int off = 0;
            foreach (var fld in f.Def.Fields)
            {
                var v = p.values[fld.Name];
                string vs = v is object[] arr ? $"[{string.Join(",", arr.Take(12))}{(arr.Length > 12 ? ",…" : "")}]" : v.ToString() ?? "";
                sb.AppendLine($"  +{off,-4} {fld.Type,-4}{(fld.Count > 1 ? $"[{fld.Count}]" : ""),-6} {fld.Name,-34} = {vs}{Explain(f.Def, fld.Name, v)}");
                off += fld.Size;
            }
        }
        _mavDetail.Text = sb.ToString();
    }

    private string Explain(MavMsgDef d, string field, object v)
    {
        try
        {
            return (d.Name, field) switch
            {
                (_, "lat") or (_, "lon") => $"  → {Convert.ToDouble(v) / 1e7:F7}°",
                ("GLOBAL_POSITION_INT", "relative_alt") => $"  → {Convert.ToDouble(v) / 1000:F2} m(ホーム基準)",
                ("GLOBAL_POSITION_INT", "alt") or ("GPS_RAW_INT", "alt") => $"  → {Convert.ToDouble(v) / 1000:F2} m(海抜)",
                ("GLOBAL_POSITION_INT", "hdg") => $"  → {Convert.ToDouble(v) / 100:F1}°",
                ("ATTITUDE", "roll") or ("ATTITUDE", "pitch") or ("ATTITUDE", "yaw") => $"  → {MathUtil.Deg(Convert.ToDouble(v)):F1}°",
                ("HEARTBEAT", "type") => Convert.ToInt32(v) switch { 2 => "  → MAV_TYPE_QUADROTOR", 10 => "  → MAV_TYPE_GROUND_ROVER", _ => "" },
                ("HEARTBEAT", "autopilot") => Convert.ToInt32(v) switch { 12 => "  → MAV_AUTOPILOT_PX4", 3 => "  → MAV_AUTOPILOT_ARDUPILOTMEGA", _ => "" },
                ("HEARTBEAT", "base_mode") => $"  → {((Convert.ToInt32(v) & 128) != 0 ? "ARMED" : "DISARMED")}{((Convert.ToInt32(v) & 4) != 0 ? " / AUTO" : "")}",
                ("HEARTBEAT", "system_status") => Convert.ToInt32(v) switch { 3 => "  → STANDBY", 4 => "  → ACTIVE", 5 => "  → CRITICAL", 6 => "  → EMERGENCY", _ => "" },
                ("HEARTBEAT", "custom_mode") when d.Name == "HEARTBEAT" => CustomMode(Convert.ToUInt32(v)),
                ("SYS_STATUS", "voltage_battery") => $"  → {Convert.ToDouble(v) / 1000:F2} V",
                ("SYS_STATUS", "current_battery") => $"  → {Convert.ToDouble(v) / 100:F2} A",
                ("GPS_RAW_INT", "eph") or ("GPS_RAW_INT", "epv") => $"  → {Convert.ToDouble(v) / 100:F2} m",
                ("GPS_RAW_INT", "fix_type") => Convert.ToInt32(v) switch { 0 => "  → NO_GPS", 1 => "  → NO_FIX", 3 => "  → 3D_FIX", 6 => "  → RTK_FIXED", _ => "" },
                ("STATUSTEXT", "severity") => $"  → {(Severity)Convert.ToInt32(v)}",
                (_, var s) when s.StartsWith("servo") && Convert.ToInt32(v) > 0 => "  µs",
                _ => "",
            };
        }
        catch { return ""; }
    }

    private static string CustomMode(uint m) => m < 100 ? m switch { 4 => "  → Rover HOLD", 10 => "  → Rover AUTO", 11 => "  → Rover RTL", _ => "" }
        : $"  → PX4 main {(m >> 16) & 0xFF} / sub {(m >> 24) & 0xFF}" + ((m >> 24) switch { 2 => "(TAKEOFF)", 3 => "(LOITER)", 4 => "(MISSION)", 5 => "(RTL)", 6 => "(LAND)", 1 => "(READY)", _ => "" });

    private TabPage BuildGuideTab()
    {
        var page = new TabPage("解説");
        foreach (var grp in GuideContent.Topics.GroupBy(t => t.Group))
        {
            var n = _guideTree.Nodes.Add(grp.Key);
            foreach (var t in grp) n.Nodes.Add(new TreeNode(t.Title) { Tag = t });
        }
        _guideTree.ExpandAll();
        _guideTree.AfterSelect += (_, e) =>
        {
            if (e.Node?.Tag is GuideContent.Topic t)
            {
                _guideText.Clear();
                _guideText.SelectionFont = new Font("Yu Gothic UI", 13f, FontStyle.Bold);
                _guideText.AppendText(t.Title + "\n\n");
                _guideText.SelectionFont = new Font("Yu Gothic UI", 10f);
                _guideText.AppendText(t.Body.Trim() + "\n");
                _guideText.SelectionStart = 0; _guideText.ScrollToCaret();
            }
        };
        _guideText.LinkClicked += (_, e) => { try { Process.Start(new ProcessStartInfo(e.LinkText!) { UseShellExecute = true }); } catch { } };
        page.Controls.Add(_guideText);
        page.Controls.Add(new Splitter { Dock = DockStyle.Left, Width = 4 });
        page.Controls.Add(_guideTree);
        _guideTree.SelectedNode = _guideTree.Nodes[0].Nodes[0];
        return page;
    }

    // ================= シミュレーション =================
    private void LoadScenario(Scenario s)
    {
        _sim.EventLogged -= OnEvent;
        _sim = new Simulation(s);
        AttachSim();
        _map.FitAll();
    }

    private void AttachSim()
    {
        _map.Sim = _inst.Sim = _plot.Sim = _block.Sim = _sim;
        _aws.Attach(_sim);
        _log.Items.Clear(); _logCount = 0;
        _sim.EventLogged += OnEvent;
        foreach (var e in _sim.Events) AddLog(e);
        _syncing = true;
        _scenarioBox.SelectedItem = _sim.Scenario;
        var w = _sim.World;
        _windSpeed.Value = (int)Math.Round(w.Wind.SpeedMs); _windLbl.Text = $"{_windSpeed.Value} m/s";
        _windDir.Value = (decimal)w.Wind.FromDeg; _gust.Checked = w.Wind.Gusty;
        _gpsDrone.SelectedIndex = 0; _gpsRover.SelectedIndex = 0;
        _rcDrone.Checked = _rcRover.Checked = _motorFail.Checked = _lidarFail.Checked = false;
        _fence.Checked = w.Fence.Enabled; _fenceR.Value = (decimal)w.Fence.MaxHorizontal;
        var c = _sim.Drone.Ctrl; var r = _sim.Rover;
        _gain["posP"].Value = (decimal)c.PosP; _gain["velP"].Value = (decimal)c.VelN.Kp; _gain["attP"].Value = (decimal)c.AttP;
        _gain["rateP"].Value = (decimal)c.RateRoll.Kp; _gain["cruise"].Value = (decimal)_sim.Drone.CruiseSpeed; _gain["tilt"].Value = (decimal)c.MaxTiltDeg;
        _gain["laGain"].Value = (decimal)r.LookaheadGain; _gain["laMin"].Value = (decimal)r.LookaheadMin;
        _gain["rspd"].Value = (decimal)r.CruiseSpeed; _gain["rspP"].Value = (decimal)r.SpeedPid.Kp;
        _syncing = false;
        var sc = _sim.Scenario;
        _scDesc.Text = sc.Description + "\n\n" + string.Join("\n", sc.Points.Select(p => "● " + p)) +
            (sc.AutoStart is null ? "\n\n(このシナリオは自動操作なし。操作ボタンや地図クリックで動かします)" : "\n\n▶ ツールバーの『開始』でシナリオの自動操作を始めます");
        _mavView = []; _mav.VirtualListSize = 0; _mavDetail.Text = "";
        RefreshTab(true);
    }

    private void ApplyGain(string key, double v)
    {
        var c = _sim.Drone.Ctrl; var r = _sim.Rover;
        switch (key)
        {
            case "posP": c.PosP = v; break;
            case "velP": c.VelN.Kp = c.VelE.Kp = v; break;
            case "attP": c.AttP = v; break;
            case "rateP": c.RateRoll.Kp = c.RatePitch.Kp = v; break;
            case "cruise": _sim.Drone.CruiseSpeed = v; break;
            case "tilt": c.MaxTiltDeg = v; break;
            case "laGain": r.LookaheadGain = v; break;
            case "laMin": r.LookaheadMin = v; break;
            case "rspd": r.CruiseSpeed = v; break;
            case "rspP": r.SpeedPid.Kp = v; break;
        }
        _sim.Log("システム", Severity.Info, $"パラメーター変更: {key} = {v}");
    }

    private void TogglePause()
    {
        _paused = !_paused;
        _pauseBtn.Text = _paused ? "▶ 再開" : "⏸ 一時停止";
    }

    private void OnMapClicked(double n, double e, MouseButtons btn)
    {
        if (_addNone.Checked) return;
        if (_addRover.Checked)
        {
            if (btn == MouseButtons.Right) { if (_sim.Rover.Waypoints.Count > 0) _sim.Rover.Waypoints.RemoveAt(_sim.Rover.Waypoints.Count - 1); }
            else if (btn == MouseButtons.Left) { _sim.Rover.Waypoints.Add(new Vec3(n, e, 0)); _sim.Log(RoverAutopilot.Name, Severity.Info, $"WP{_sim.Rover.Waypoints.Count} 追加 ({n:F0},{e:F0})"); }
        }
        else
        {
            var m = _sim.Drone.Mission;
            if (btn == MouseButtons.Right)
            {
                var last = m.FindLastIndex(x => x.Cmd == MavCmd.NavWaypoint);
                if (last >= 0) m.RemoveAt(last);
            }
            else if (btn == MouseButtons.Left)
            {
                if (m.Count == 0 || m[0].Cmd != MavCmd.NavTakeoff) m.Insert(0, new MissionItem(MavCmd.NavTakeoff, 0, 0, (double)_wpAlt.Value));
                var rtl = m.FindIndex(x => x.Cmd == MavCmd.NavReturnToLaunch);
                var it = new MissionItem(MavCmd.NavWaypoint, n, e, (double)_wpAlt.Value);
                if (rtl >= 0) m.Insert(rtl, it); else { m.Add(it); m.Add(new MissionItem(MavCmd.NavReturnToLaunch, 0, 0, 0)); }
                _sim.Log(DroneAutopilot.Name, Severity.Info, $"ミッションに追加: {it.Label}");
            }
        }
        _map.Invalidate();
    }

    private void OnEvent(SimEvent e)
    {
        if (InvokeRequired) BeginInvoke(() => AddLog(e)); else AddLog(e);
    }

    private void AddLog(SimEvent e)
    {
        var it = new ListViewItem([$"{e.Time:F1}", e.Vehicle, e.Severity.ToString(), e.Text])
        {
            ForeColor = e.Severity switch
            {
                <= Severity.Critical => Color.Firebrick,
                Severity.Error => Color.OrangeRed,
                Severity.Warning => Color.DarkOrange,
                Severity.Notice => Color.FromArgb(90, 60, 160),
                _ => Color.Black,
            },
        };
        if (e.Severity <= Severity.Critical) it.Font = new Font(_log.Font, FontStyle.Bold);
        _log.BeginUpdate();
        _log.Items.Add(it);
        if (_log.Items.Count > 600) _log.Items.RemoveAt(0);
        _log.EndUpdate();
        _log.EnsureVisible(_log.Items.Count - 1);
        _logCount++;
    }

    private void OnTick()
    {
        var now = _clock.Elapsed.TotalSeconds;
        var dt = now - _lastT; _lastT = now;
        var sw = Stopwatch.StartNew();
        if (!_paused) _sim.Advance(dt * _speed);
        var simMs = sw.Elapsed.TotalMilliseconds;
        _map.Invalidate();
        RefreshTab(false);
        _frames++; _fpsAcc += dt;
        if (_fpsAcc >= 1) { _fps = _frames; _frames = 0; _fpsAcc = 0; }
        var d = _sim.Drone; var r = _sim.Rover;
        _droneMode.Text = $"  {d.Mode.ToString().ToUpperInvariant()}  {d.Phase}";
        _roverMode.Text = $"  {r.Mode.ToString().ToUpperInvariant()}  {r.Phase}";
        _status.Text = $"シミュレーション時刻 {_sim.Time,7:F1} s   {(_paused ? "【一時停止中】" : $"速度 ×{_speed}")}   ドローン {d.Mode} 高度 {d.Body.AltitudeUp:F1}m 電池 {d.Battery.Remaining:P0}   ローバー {r.Mode} {r.Body.Speed:F1}m/s   風 {_sim.World.Wind.Current.LengthXY:F1}m/s";
        _perf.Text = $"{_fps} fps  計算 {simMs:F1} ms/フレーム";
    }

    private int _slowTick;
    private void RefreshTab(bool force)
    {
        _slowTick++;
        var tab = _tabs.SelectedTab?.Text;
        switch (tab)
        {
            case "計器": _inst.Invalidate(); break;
            case "グラフ": if (force || _slowTick % 2 == 0) _plot.Invalidate(); break;
            case "制御ブロック図": if (force || _slowTick % 3 == 0) _block.Invalidate(); break;
            case "AWS連携": _aws.RefreshView(force); break;
            case "MAVLink":
                if (!_mavPause.Checked && (force || _slowTick % 6 == 0))
                {
                    var f = _mavFilter.SelectedIndex;
                    var name = _mavFilter.SelectedItem as string;
                    _mavView = _sim.Frames.Where(x => f == 0 || (f == 1 && x.SysId == 1) || (f == 2 && x.SysId == 2) || (f > 2 && x.Def.Name == name)).TakeLast(400).ToList();
                    _mav.VirtualListSize = _mavView.Count;
                    _mav.Invalidate();
                    var rate = _sim.Time > 0 ? _sim.FrameBytes / _sim.Time : 0;
                    _mavStats.Text = $"  生成フレーム {_sim.FrameTotal} 個 / {_sim.FrameBytes:N0} バイト(平均 {rate:F0} B/s ≒ {rate * 8 / 1000:F1} kbps)。新しい順に表示。行を選ぶとバイトの意味を分解表示します。";
                }
                break;
        }
    }

    // ================= 自動撮影(--shots) =================
    public void RunShots(string dir)
    {
        Directory.CreateDirectory(dir);
        _timer.Stop();
        WindowState = FormWindowState.Normal; Size = new Size(1600, 980);
        void Run(Scenario sc, double seconds, string tab, string file, Action<MainForm>? before = null, int plotGroup = 0, Action<MainForm>? mid = null)
        {
            _followBox.SelectedIndex = 0;
            LoadScenario(sc);
            before?.Invoke(this);
            _sim.RequestStart();
            bool midDone = false;
            for (double t = 0; t < seconds; t += 0.05)
            {
                if (!midDone && t >= seconds / 2) { mid?.Invoke(this); midDone = true; }
                _sim.Advance(0.05);
            }
            _tabs.SelectedTab = _tabs.TabPages.Cast<TabPage>().First(p => p.Text == tab);
            if (tab == "グラフ") _plotGroup.SelectedIndex = plotGroup;
            if (tab == "MAVLink" && _mav.VirtualListSize > 3) { _mav.SelectedIndices.Clear(); _mav.SelectedIndices.Add(2); }
            OnTick(); RefreshTab(true);
            Application.DoEvents();
            Refresh();
            using var bmp = new Bitmap(Width, Height);
            DrawToBitmap(bmp, new Rectangle(0, 0, Width, Height));
            bmp.Save(Path.Combine(dir, file), System.Drawing.Imaging.ImageFormat.Png);
        }
        Run(Scenarios.DroneBasic, 48, "操作", "01_ドローン_ミッション飛行_操作.png");
        Run(Scenarios.DroneBasic, 48, "計器", "02_ドローン_計器.png");
        Run(Scenarios.DroneBasic, 70, "グラフ", "03_ドローン_カスケード制御グラフ.png");
        Run(Scenarios.DroneBasic, 70, "制御ブロック図", "04_制御ブロック図.png");
        Run(Scenarios.RoverAvoid, 24, "計器", "05_ローバー_LiDAR回避_計器.png", f => f._followBox.SelectedIndex = 2);
        Run(Scenarios.RoverAvoid, 70, "グラフ", "06_ローバー_PurePursuitグラフ.png", null, 1);
        Run(Scenarios.Coop, 34, "制御ブロック図", "07_協調_ドローン先行偵察.png");
        Run(Scenarios.Coop, 60, "MAVLink", "08_MAVLink_フレーム解析.png");
        Run(Scenarios.Failsafe, 40, "操作", "09_フェイルセーフ_ジオフェンス.png");
        Run(Scenarios.Failsafe, 64, "グラフ", "10_GPS喪失_推定破綻.png", f => f._fence.Checked = false, 2, f => f._gpsDrone.SelectedIndex = 2);
        void AwsShot(double sec, string inner, string file)
        {
            Run(Scenarios.AwsPredictive, sec, "AWS連携", file, f => f._aws.SelectInner(inner));
            _aws.SelectInner(inner); _aws.RefreshView(true); if (inner == "MQTT ログ") { _aws.SetMqttFilter(4); _aws.RefreshView(true); _aws.SelectMqttRow(3); } Application.DoEvents(); Refresh();
            using var bmp = new Bitmap(Width, Height);
            DrawToBitmap(bmp, new Rectangle(0, 0, Width, Height));
            bmp.Save(Path.Combine(dir, file), System.Drawing.Imaging.ImageFormat.Png);
        }
        AwsShot(200, "構成図", "12_AWS_構成図_データ収集中.png");
        AwsShot(375, "構成図", "13_AWS_構成図_異常検知.png");
        AwsShot(375, "センサー", "14_AWS_センサーと異常スコア.png");
        AwsShot(363, "MQTT ログ", "15_AWS_MQTTログ.png");
        AwsShot(375, "学習・推論", "16_AWS_学習と推論.png");
        AwsShot(375, "ルール・S3", "17_AWS_ルールとS3.png");
        LoadScenario(Scenarios.DroneBasic);
        _tabs.SelectedTab = _tabs.TabPages.Cast<TabPage>().First(p => p.Text == "解説");
        _guideTree.SelectedNode = _guideTree.Nodes.Cast<TreeNode>().SelectMany(n => n.Nodes.Cast<TreeNode>()).First(n => n.Text.StartsWith("Pure"));
        OnTick(); Application.DoEvents(); Refresh();
        using (var bmp = new Bitmap(Width, Height)) { DrawToBitmap(bmp, new Rectangle(0, 0, Width, Height)); bmp.Save(Path.Combine(dir, "11_解説_PurePursuit.png")); }
    }
}

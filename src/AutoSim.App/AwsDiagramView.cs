using System.Drawing.Drawing2D;
using AutoSim.Core;

namespace AutoSim.App;

/// <summary>AWS 連携の構成図。各サービスの箱に「いまの状態と通過件数」を表示する。</summary>
public sealed class AwsDiagramView : Control
{
    public Simulation? Sim { get; set; }
    private static readonly Font F = new("Yu Gothic UI", 8f);
    private static readonly Font FB = new("Yu Gothic UI", 8.5f, FontStyle.Bold);
    private static readonly Font FT = new("Yu Gothic UI", 10f, FontStyle.Bold);
    private static readonly Color Aws = Color.FromArgb(255, 153, 0);

    public AwsDiagramView()
    {
        DoubleBuffered = true; ResizeRedraw = true;
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        BackColor = Color.White;
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics; g.Clear(BackColor); g.SmoothingMode = SmoothingMode.AntiAlias;
        var sim = Sim; if (sim is null) return;
        var a = sim.Aws;
        float W = Width, bw = Math.Max(118, (W - 20 - 66) / 4f), bh = 84;
        float x0 = 10, x1 = x0 + bw + 22, x2 = x1 + bw + 22, x3 = x2 + bw + 22;
        g.DrawString(a.Enabled ? $"AWS 連携(リージョン {a.Region} を想定・実サービスには接続しないシミュレーション)" : "AWS 連携は無効です(上の『AWS 連携を有効にする』をオン)", FT, a.Enabled ? Brushes.Black : Brushes.Gray, 10, 4);
        float y = 30;
        // ---- 機体 ----
        Box(g, x0, y, bw, bh, "ドローン(モノ)", Color.FromArgb(225, 238, 255), Thing(a.Drone, sim.DroneHealth.Vibe.X));
        Box(g, x0, y + bh + 14, bw, bh, "ローバー(モノ)", Color.FromArgb(226, 246, 232), Thing(a.Rover, sim.RoverHealth.Vibe.Z));
        // ---- IoT Core ----
        Box(g, x1, y, bw, bh, "AWS IoT Core(MQTT)", Color.FromArgb(255, 243, 224),
            $"受信 {a.BrokerMessages} 件", $"課金計量 {a.MessagesMetered} 件", a.UseBasicIngest ? "Basic Ingest(ブローカー非経由)" : "トピック dt/autosim/...", "X.509 証明書・TLS 8883");
        Arrow(g, x0 + bw, y + bh / 2, x1, y + bh / 2, a.Drone.Connected);
        Arrow(g, x0 + bw, y + bh + 14 + bh / 2, x1, y + bh * 0.8f, a.Rover.Connected);
        Box(g, x2, y, bw, bh, "ルールエンジン(SQL)", Color.FromArgb(255, 243, 224),
            $"起動 {a.RulesTriggered} 回", $"アクション {a.ActionsExecuted} 回", a.RuleError is null ? "SQL OK" : "SQL エラー", Short(a.Rule.TopicFilter, 24));
        Arrow(g, x1 + bw, y + bh / 2, x2, y + bh / 2, true);
        Box(g, x3, y, bw, bh, "Data Firehose", Color.FromArgb(240, 232, 255),
            $"受信 {a.FirehoseRecordsIn} 件", $"バッファ {a.FirehoseBufferedRecords} 件 / {a.FirehoseBytesBuffered / 1024.0:F1}KB",
            double.IsNaN(a.FirehoseNextFlushIn(sim.Time)) ? $"間隔 {a.FirehoseIntervalS}s・{a.FirehoseSizeMiB}MiB" : $"次の配信まで {a.FirehoseNextFlushIn(sim.Time):F0}s", "→ S3 へ一括配信");
        Arrow(g, x2 + bw, y + bh / 2, x3, y + bh / 2, true);
        float y2 = y + bh + 14;
        Box(g, x3, y2, bw, bh, "S3(データレイク)", Color.FromArgb(232, 246, 232),
            $"オブジェクト {a.S3.Count} 個", $"ド {a.S3Records(a.Drone)} 件(学習可 {a.UsableRecords(a.Drone)})", $"ロ {a.S3Records(a.Rover)} 件(学習可 {a.UsableRecords(a.Rover)})", "autosim-datalake/YYYY/MM/dd/HH/");
        Arrow(g, x3 + bw / 2, y + bh, x3 + bw / 2, y2, true);
        // ---- SageMaker ----
        float y3 = y2 + bh + 14;
        Box(g, x3, y3, bw, bh, "SageMaker 学習ジョブ", Color.FromArgb(225, 245, 245),
            JobLine("ド", a.Drone), JobLine("ロ", a.Rover), "組み込み RCF", "ml.c5.xlarge");
        Arrow(g, x3 + bw / 2, y2 + bh, x3 + bw / 2, y3, a.Drone.Job is not null || a.Rover.Job is not null);
        Box(g, x2, y3, bw, bh, "SageMaker 推論", Color.FromArgb(225, 245, 245),
            $"ド: {a.Drone.Endpoint?.Status ?? "未作成"}", $"ロ: {a.Rover.Endpoint?.Status ?? "未作成"}",
            $"呼び出し {(a.Drone.Endpoint?.Invocations ?? 0) + (a.Rover.Endpoint?.Invocations ?? 0)} 回", "InvokeEndpoint(JSON)");
        Arrow(g, x3, y3 + bh / 2, x2 + bw, y3 + bh / 2, a.Drone.Endpoint is not null || a.Rover.Endpoint is not null);
        Box(g, x1, y3, bw, bh, "AWS Lambda", Color.FromArgb(255, 243, 224),
            $"実行 {a.LambdaInvocations} 回", a.LambdaWarm ? "ウォーム" : "コールドスタート前", "スコア判定(連続回数)", "→ 指令トピックへ Publish");
        Arrow(g, x2, y3 + bh / 2, x1 + bw, y3 + bh / 2, a.Location == InferenceLocation.Cloud);
        Arrow(g, x2 + bw / 2, y + bh, x1 + bw * 0.8f, y3, a.Location == InferenceLocation.Cloud); // ルール → Lambda
        Box(g, x0, y3, bw, bh, "指令(cmd トピック)", Color.FromArgb(255, 232, 232),
            $"ド: 警報 {a.Drone.Alerts} 回", $"ロ: 警報 {a.Rover.Alerts} 回",
            $"遅延 ド {Ms(a.Drone.LastE2eMs)} / ロ {Ms(a.Rover.LastE2eMs)}", a.Policy == AlertPolicy.AutoReturn ? "RTL / HOLD を指令" : "警告のみ");
        Arrow(g, x1, y3 + bh / 2, x0 + bw, y3 + bh / 2, a.Drone.Alerts + a.Rover.Alerts > 0);
        // ---- エッジ ----
        float y4 = y3 + bh + 14;
        Box(g, x0, y4, bw * 2 + 22, 64, "AWS IoT Greengrass V2(機体上のエッジ推論)", a.Location == InferenceLocation.Edge ? Color.FromArgb(255, 250, 215) : Color.FromArgb(246, 246, 246),
            $"ド: {a.Drone.Edge?.Status ?? "未配備"} {a.Drone.Edge?.Version}   ロ: {a.Rover.Edge?.Status ?? "未配備"} {a.Rover.Edge?.Version}",
            a.Location == InferenceLocation.Edge ? "推論場所 = エッジ: 通信遅延なし・圏外でも判断できる" : "推論場所 = クラウド(切替は上のコンボボックス)", "", "");
        Box(g, x2, y4, bw * 2 + 22, 64, "料金の概算(IoT Core のみ・公式の例示単価)", Color.FromArgb(246, 246, 246),
            $"約 {a.EstimatedIotUsd * 1e6:F1} µUSD(メッセージ {a.MessagesMetered}・ルール/アクション {a.RulesTriggered + a.ActionsExecuted}・接続 {a.ConnectionMinutes:F1} 分)",
            "SageMaker・Firehose・S3・Lambda は別途(インスタンス時間などで課金)", "", "");
    }

    private static string Ms(double v) => double.IsNaN(v) ? "―" : $"{v:F0}ms";
    private static string Short(string s, int n) => s.Length <= n ? s : s[..(n - 1)] + "…";
    private static string JobLine(string who, ThingState t) => t.Job is null ? $"{who}: 未実行" : $"{who}: {t.Job.SecondaryStatus}";

    private static string[] Thing(ThingState t, double vibe) =>
    [
        t.Connected ? "接続中" : $"圏外(キュー {t.OfflineQueue.Count} 件)",
        $"送信 {t.Seq} 件 / 振動 {vibe:F1}",
        double.IsNaN(t.LastScore) ? "スコア ―" : $"スコア {t.LastScore:F2}(連続 {t.Streak})",
        $"モデル v{t.ModelVersion}",
    ];

    private static void Box(Graphics g, float x, float y, float w, float h, string title, Color bg, params string[] lines)
    {
        using var b = new SolidBrush(bg);
        using var path = new GraphicsPath();
        path.AddRectangle(new RectangleF(x, y, w, h));
        g.FillPath(b, path);
        using var p = new Pen(Color.FromArgb(150, Aws), 1.5f);
        g.DrawRectangle(p, x, y, w, h);
        using (var hb = new SolidBrush(Color.FromArgb(60, Aws))) g.FillRectangle(hb, x, y, w, 19);
        g.DrawString(title, FB, Brushes.Black, new RectangleF(x + 4, y + 1, w - 6, 18));
        float yy = y + 21;
        foreach (var l in lines) { if (l != "") g.DrawString(l, F, Brushes.DimGray, new RectangleF(x + 4, yy, w - 6, 16)); yy += 15.5f; }
    }

    private static void Arrow(Graphics g, float x0, float y0, float x1, float y1, bool active)
    {
        using var p = new Pen(active ? Color.FromArgb(230, 120, 0) : Color.Silver, active ? 2.2f : 1.5f) { CustomEndCap = new AdjustableArrowCap(4, 5) };
        if (!active) p.DashStyle = DashStyle.Dash;
        g.DrawLine(p, x0, y0, x1, y1);
    }
}

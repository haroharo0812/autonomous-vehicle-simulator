using AutoSim.Core;

namespace AutoSim.App;

internal static class Program
{
    [STAThread]
    private static void Main(string[] args)
    {
        ApplicationConfiguration.Initialize();
        // --shots <出力先>  … 主要画面を自動撮影して終了
        // --scenario <id>   … 指定シナリオで起動(drone-mission / rover-avoid / coop-scout / failsafe / free)
        var sc = Scenarios.All.FirstOrDefault(s => args.SkipWhile(a => a != "--scenario").Skip(1).FirstOrDefault() == s.Id);
        var form = new MainForm(sc);
        var shot = Array.IndexOf(args, "--shots");
        if (shot >= 0)
        {
            var dir = shot + 1 < args.Length ? args[shot + 1] : "docs/screenshots";
            form.Shown += (_, _) => { form.RunShots(dir); form.Close(); };
        }
        Application.Run(form);
    }
}

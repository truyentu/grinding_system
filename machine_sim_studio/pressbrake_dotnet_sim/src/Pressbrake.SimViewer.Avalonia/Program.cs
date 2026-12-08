using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Styling;
using Avalonia.Themes.Fluent;
using Pressbrake.Domain.Tooling;

namespace Pressbrake.SimViewer.Avalonia;

public sealed class SimViewerApp : Application
{
    public override void Initialize()
    {
        RequestedThemeVariant = ThemeVariant.Dark;
        Styles.Add(new FluentTheme());
    }
}

public static class Program
{
    [STAThread]
    public static int Main(string[] args)
    {
        args ??= [];
        if (args.Any(a => string.Equals(a, "--self-check", StringComparison.OrdinalIgnoreCase)))
        {
            var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
            if (seed.Tools.Count < 28 || seed.Holders.Count < 3 || seed.DieRisers.Count < 4)
                return 1;
            Console.WriteLine($"PRESSBRAKE_SIMVIEWER_SELF_CHECK=OK (tools={seed.Tools.Count}, holders={seed.Holders.Count}, risers={seed.DieRisers.Count})");
            return 0;
        }

        string? stepFile = ReadArg(args, "--step-file=");
        bool autoPlay = args.Any(a => string.Equals(a, "--auto-play", StringComparison.OrdinalIgnoreCase));

        return BuildAvaloniaApp()
            .AfterSetup(builder =>
            {
                if (builder.Instance?.ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
                    desktop.MainWindow = new SimViewerWindow(stepFile, autoPlay);
            })
            .StartWithClassicDesktopLifetime(args);
    }

    public static AppBuilder BuildAvaloniaApp() => AppBuilder
        .Configure<SimViewerApp>()
        .UsePlatformDetect()
        .With(new Win32PlatformOptions
        {
            CompositionMode =
            [
                Win32CompositionMode.LowLatencyDxgiSwapChain,
                Win32CompositionMode.WinUIComposition,
                Win32CompositionMode.DirectComposition,
                Win32CompositionMode.RedirectionSurface,
            ],
        })
        .WithInterFont()
        .With(new SkiaOptions { MaxGpuResourceSizeBytes = 128L * 1024 * 1024 });

    private static string? ReadArg(string[] args, string prefix)
    {
        string? raw = args.FirstOrDefault(a => a.StartsWith(prefix, StringComparison.OrdinalIgnoreCase));
        return raw is null ? null : raw[prefix.Length..].Trim().Trim('"');
    }
}

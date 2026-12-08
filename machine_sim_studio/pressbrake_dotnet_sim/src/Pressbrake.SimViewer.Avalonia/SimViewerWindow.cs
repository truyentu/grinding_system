using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Threading;
using Pressbrake.Hmi.Avalonia.Rendering;
using Pressbrake.Hmi.Avalonia.Shell.DelemV2;

namespace Pressbrake.SimViewer.Avalonia;

/// <summary>
/// Standalone 60+ fps OpenGL 3D Pressbrake Simulation Viewer window with interactive camera orbit/zoom,
/// golden .STEP loader, automatic CAM bend sequencing, live 6-phase telemetry, and FPS/VRAM HUD.
/// </summary>
public sealed class SimViewerWindow : Window
{
    private readonly SimViewerController _ctrl = new();
    private readonly OpenGlScene3DControl _gl3d;
    private readonly ComboBox _goldenPicker = new() { Width = 320, PlaceholderText = "Select Golden .STEP Part..." };
    private readonly ListBox _stepsList = new() { Background = new SolidColorBrush(Color.FromRgb(20, 26, 36)) };
    private readonly TextBlock _partHeader = new() { FontSize = 13, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White };
    private readonly TextBlock _statusText = new() { FontSize = 11.5, Foreground = new SolidColorBrush(Color.FromRgb(120, 224, 175)) };
    private readonly TextBlock _hudLeft = new() { FontFamily = new FontFamily("Consolas, monospace"), FontSize = 11.5, Foreground = Brushes.White };
    private readonly TextBlock _hudRight = new() { FontFamily = new FontFamily("Consolas, monospace"), FontSize = 11.5, Foreground = new SolidColorBrush(Color.FromRgb(168, 215, 255)) };
    private readonly TextBlock _phaseText = new() { FontFamily = new FontFamily("Consolas, monospace"), FontSize = 12, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White };
    private readonly Button _ghostBtn, _focusBtn;
    private readonly IReadOnlyList<(string Label, string FullPath)> _goldenParts;
    private Point? _dragStart;
    private double _yawDelta, _pitchDelta, _zoomFactor = 1.0;
    private long _lastHudTickMs;
    private bool _syncingPicker;

    public SimViewerWindow(string? initialStepFile = null, bool autoPlay = false)
    {
        Title = "Pressbrake Machine Simulation — 60+ FPS OpenGL 3D Viewer (hardware_authorized=false)";
        Width = 1440;
        Height = 860;
        MinWidth = 960;
        MinHeight = 620;
        Background = new SolidColorBrush(Color.FromRgb(15, 20, 28));
        WindowStartupLocation = WindowStartupLocation.CenterScreen;

        _gl3d = new OpenGlScene3DControl(_ctrl.GpuBudget) { Opacity = 1.0 };
        _gl3d.AttachNativeStore(_ctrl.SceneStore);
        _goldenParts = _ctrl.DiscoverGoldenStepParts();

        _ghostBtn = MakeBtn("Ghost Punch: ON", Color.FromRgb(196, 114, 24), () => _ctrl.ToggleGhostUpperTool());
        _focusBtn = MakeBtn("Tooling Focus", Color.FromRgb(42, 92, 148), () => { _yawDelta = _pitchDelta = 0; _zoomFactor = 1.0; _ctrl.ToggleToolingFocus(); });

        Content = BuildLayout();
        WireCameraPointerControls();

        _ctrl.StateChanged += () => Dispatcher.UIThread.Post(RefreshUi);
        _ctrl.TelemetryChanged += OnTelemetryTick;
        Opened += (_, _) =>
        {
            _ctrl.AttachAnimationFrameScheduler(_gl3d.ScheduleAnimationFrame);
            LoadInitialPart(initialStepFile);
            if (autoPlay) _ctrl.PlayAllSteps();
        };
        Closed += (_, _) => { _ctrl.AttachAnimationFrameScheduler(null); _gl3d.Dispose(); _ctrl.Dispose(); };
    }

    private Control BuildLayout()
    {
        _goldenPicker.ItemsSource = _goldenParts.Select(p => p.Label).ToArray();
        _goldenPicker.SelectionChanged += (_, _) =>
        {
            if (_syncingPicker || _goldenPicker.SelectedIndex < 0 || _goldenPicker.SelectedIndex >= _goldenParts.Count) return;
            _ctrl.LoadStepFile(_goldenParts[_goldenPicker.SelectedIndex].FullPath);
        };

        var topBar = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 8),
            Children =
            {
                _goldenPicker,
                MakeBtn("Open .STEP...", Color.FromRgb(56, 72, 94), () => _ = OpenStepDialogAsync()),
                MakeBtn("Auto-Plan", Color.FromRgb(28, 128, 112), () => _ctrl.RunAutoSequencePlan()),
                MakeBtn("▶ Play 1→N", Color.FromRgb(36, 138, 68), () => _ctrl.PlayAllSteps()),
                MakeBtn("Step 6-Phase", Color.FromRgb(42, 108, 178), () => _ctrl.PlayCurrentStepOnce()),
                MakeBtn("■ Stop", Color.FromRgb(186, 48, 48), () => _ctrl.Stop()),
                _ghostBtn,
                _focusBtn,
            },
        };

        var headerBorder = new Border
        {
            Background = new SolidColorBrush(Color.FromRgb(22, 30, 42)),
            BorderBrush = new SolidColorBrush(Color.FromRgb(48, 62, 82)),
            BorderThickness = new Thickness(0, 0, 0, 1),
            Child = new StackPanel
            {
                Children =
                {
                    topBar,
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = 16, Margin = new Thickness(12, 0, 12, 8), Children = { _partHeader, _statusText } },
                },
            },
        };

        _stepsList.SelectionChanged += (_, _) =>
        {
            if (_stepsList.SelectedIndex >= 0 && _stepsList.SelectedIndex != _ctrl.SelectedStepIndex)
                _ctrl.SelectStep(_stepsList.SelectedIndex);
        };

        var leftPane = new Border
        {
            Width = 340,
            Background = new SolidColorBrush(Color.FromRgb(18, 24, 34)),
            BorderBrush = new SolidColorBrush(Color.FromRgb(48, 62, 82)),
            BorderThickness = new Thickness(0, 0, 1, 0),
            Padding = new Thickness(10),
            Child = new DockPanel
            {
                Children =
                {
                    SetDock(new TextBlock { Text = "Planned Bend Sequence & Stations", FontWeight = FontWeight.Bold, Foreground = Brushes.White, Margin = new Thickness(0, 0, 0, 8) }, Dock.Top),
                    _stepsList,
                },
            },
        };

        var hudBar = new Border
        {
            Background = new SolidColorBrush(Color.FromArgb(215, 16, 22, 32)),
            CornerRadius = new CornerRadius(4), Padding = new Thickness(10, 5), Margin = new Thickness(10),
            VerticalAlignment = VerticalAlignment.Bottom,
            Child = new Grid
            {
                ColumnDefinitions = new ColumnDefinitions("*,Auto"),
                Children = { SetCol(_hudLeft, 0), SetCol(_hudRight, 1) },
            },
        };

        var viewportHost = new Grid
        {
            Name = "SimViewer_ViewportHost",
            Background = new SolidColorBrush(Color.FromRgb(18, 23, 31)),
            ClipToBounds = true,
            Children = { _gl3d, hudBar },
        };

        var bottomBar = new Border
        {
            Background = new SolidColorBrush(Color.FromRgb(22, 30, 42)),
            BorderBrush = new SolidColorBrush(Color.FromRgb(48, 62, 82)),
            BorderThickness = new Thickness(0, 1, 0, 0),
            Padding = new Thickness(12, 7),
            Child = _phaseText,
        };

        var body = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*") };
        body.Children.Add(SetCol(leftPane, 0));
        body.Children.Add(SetCol(viewportHost, 1));

        var root = new Grid { RowDefinitions = new RowDefinitions("Auto,*,Auto") };
        root.Children.Add(SetRow(headerBorder, 0));
        root.Children.Add(SetRow(body, 1));
        root.Children.Add(SetRow(bottomBar, 2));
        return root;
    }

    private void WireCameraPointerControls()
    {
        _gl3d.PointerWheelChanged += (_, e) =>
        {
            if (e.Delta.Y == 0) return;
            _zoomFactor = Math.Clamp(_zoomFactor * (e.Delta.Y > 0 ? 1.14 : 1.0 / 1.14), 0.45, 3.5);
            SyncCamera();
            e.Handled = true;
        };
        _gl3d.PointerPressed += (_, e) => _dragStart = e.GetPosition(_gl3d);
        _gl3d.PointerMoved += (_, e) =>
        {
            if (_dragStart is not { } p0) return;
            var p1 = e.GetPosition(_gl3d); _dragStart = p1;
            _yawDelta = Math.Clamp(_yawDelta + (p1.X - p0.X) * 0.42, -165.0, 165.0);
            _pitchDelta = Math.Clamp(_pitchDelta - (p1.Y - p0.Y) * 0.35, -55.0, 55.0);
            SyncCamera();
        };
        _gl3d.PointerReleased += (_, _) => _dragStart = null;
        _gl3d.PointerCaptureLost += (_, _) => _dragStart = null;
    }

    private void SyncCamera()
    {
        var preset = NativePressbrakeSceneStore.GetCameraForPreset(_ctrl.ToolingFocus ? "TOOLING_FOCUS" : "ISO_FRONT_RIGHT");
        _gl3d.SetCamera(new SceneCameraState(
            preset.YawDeg + _yawDelta, Math.Clamp(preset.PitchDeg + _pitchDelta, -80.0, 80.0),
            Math.Clamp(preset.Zoom * _zoomFactor, 0.35, 6.0), preset.PanX, preset.PanY));
    }

    private void LoadInitialPart(string? explicitPath)
    {
        if (!string.IsNullOrWhiteSpace(explicitPath) && File.Exists(explicitPath))
        {
            _ctrl.LoadStepFile(explicitPath);
            return;
        }
        int defIdx = _goldenParts.ToList().FindIndex(p => p.Label.Contains("L4_05", StringComparison.OrdinalIgnoreCase));
        if (defIdx < 0 && _goldenParts.Count > 0) defIdx = 0;
        if (defIdx >= 0)
        {
            _syncingPicker = true;
            _goldenPicker.SelectedIndex = defIdx;
            _syncingPicker = false;
            _ctrl.LoadStepFile(_goldenParts[defIdx].FullPath);
        }
    }

    private async Task OpenStepDialogAsync()
    {
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Open ISO-10303-21 .STEP Sheet-Metal File",
            AllowMultiple = false,
            FileTypeFilter = [new FilePickerFileType("STEP 3D CAD") { Patterns = ["*.step", "*.stp"] }],
        });
        string? path = files.FirstOrDefault()?.TryGetLocalPath();
        if (!string.IsNullOrWhiteSpace(path)) _ctrl.LoadStepFile(path);
    }

    private void RefreshUi()
    {
        SyncCamera();
        _partHeader.Text = _ctrl.ActivePartTitle;
        _statusText.Text = _ctrl.StatusMessage;
        _ghostBtn.Content = _ctrl.GhostUpperTool ? "Ghost Punch: ON" : "Ghost Punch: OFF";
        _focusBtn.Content = _ctrl.ToolingFocus ? "Focus: Die" : "Focus: ISO";

        var items = (_ctrl.ActivePlan?.Steps ?? []).Select(s =>
            $"#{s.StepNumber} [{s.BendId}] {s.IncludedAngleBetaDeg:F1}° L={s.BendLengthMm:F0}mm · ST{s.StationNumber} ({s.PunchId}) · {(s.Diagnostic.HasCollision ? "COLLISION!" : "SAFE")}")
            .ToArray();
        _stepsList.ItemsSource = items;
        if (items.Length > 0) _stepsList.SelectedIndex = Math.Clamp(_ctrl.SelectedStepIndex, 0, items.Length - 1);
        UpdateHud();
    }

    private void OnTelemetryTick()
    {
        long now = Environment.TickCount64;
        if (now - Interlocked.Read(ref _lastHudTickMs) < 40) return;
        Interlocked.Exchange(ref _lastHudTickMs, now);
        if (Dispatcher.UIThread.CheckAccess()) UpdateHud();
        else Dispatcher.UIThread.Post(UpdateHud);
    }

    private void UpdateHud()
    {
        var t = _ctrl.SixPhase.Latest;
        int total = _ctrl.ActivePlan?.Steps.Count ?? 0;
        int stepNum = total > 0 ? _ctrl.SelectedStepIndex + 1 : 0;
        double vramMb = Math.Max(3_250_000L, _gl3d.EstimateHudGpuBytes()) / (1024.0 * 1024.0);
        string fpsTxt = _gl3d.MeasuredFps >= 1.0 ? $" · {_gl3d.MeasuredFps:F0} fps" : "";
        _hudLeft.Text = $"{t.Code} ({t.FoldAngleThetaDeg:F1}°) | Step {stepNum}/{total} | Drag: Orbit · Wheel: Zoom";
        _hudRight.Text = string.Format(CultureInfo.InvariantCulture, "VRAM {0:F1}/128 MB{1}", vramMb, fpsTxt);
        _phaseText.Text = t.Phase == BendCyclePhase.Idle
            ? $"6-Phase Cycle: {t.LabelEn} | hardware_authorized=false"
            : $"Phase {(int)t.Phase}/6: {t.LabelEn} · Ram+{t.RamOffsetAbovePinchMm:F1} mm · θ={t.FoldAngleThetaDeg:F1}°"
              + (t.RetractActive ? $" · X-Ret+{t.BackgaugeRetractOffsetMm:F1} mm" : "")
              + (t.DwellActive ? " · DWELL" : "");
    }

    private static Button MakeBtn(string text, Color bg, Action onClick)
    {
        var b = new Button { Content = text, Background = new SolidColorBrush(bg), Foreground = Brushes.White, Padding = new Thickness(10, 5), CornerRadius = new CornerRadius(4) };
        b.Click += (_, _) => onClick();
        return b;
    }

    private static Control SetCol(Control c, int col) { Grid.SetColumn(c, col); return c; }
    private static Control SetRow(Control c, int row) { Grid.SetRow(c, row); return c; }
    private static Control SetDock(Control c, Dock d) { DockPanel.SetDock(c, d); return c; }
}

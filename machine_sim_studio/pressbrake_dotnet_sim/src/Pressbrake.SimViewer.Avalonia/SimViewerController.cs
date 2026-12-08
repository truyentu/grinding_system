using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Hmi.Avalonia.Rendering;
using Pressbrake.Hmi.Avalonia.Shell.DelemV2;
using Pressbrake.Simulation.Geometry;
using Pressbrake.Simulation.Geometry.Planning;

namespace Pressbrake.SimViewer.Avalonia;

/// <summary>
/// Standalone hardware-safe (<c>hardware_authorized=false</c>) 3D Pressbrake simulation controller
/// wiring pure <c>.NET 10</c> STEP unfolding, CAM sequence/station planning, 28-tool Amada/Wila seed
/// catalog, 6-phase bend animation, and 60+ fps OpenGL Foil rendering.
/// </summary>
public sealed class SimViewerController : IDisposable
{
    private readonly MachineProfileState _profile = MachineProfileState.CreateDefaultDualY1Y2("PB-SIM-VIEWER", bedLengthMm: 2500.0);
    private readonly ToolingCatalog _catalog = ToolingCatalog.CreateCommercialDefault();
    private readonly Dictionary<int, PlannedStationDto> _stationsByNum = new();
    private bool _autoRunAll;

    public SimViewerController()
    {
        SceneStore.ToggleGhostUpperTool(true);
        SixPhase.TelemetryChanged += OnSixPhaseTelemetry;
        SixPhase.CycleCompleted += OnSixPhaseCompleted;
    }

    public GpuResourceBudget GpuBudget { get; } = new();
    public NativePressbrakeSceneStore SceneStore { get; } = new();
    public SixPhaseBendCycleController SixPhase { get; } = new();
    public FoilHingeTreeDto? ActiveFoilTree { get; private set; }
    public CamSequencePlanResultDto? ActivePlan { get; private set; }
    public string ActivePartTitle { get; private set; } = "(No STEP loaded)";
    public string StatusMessage { get; private set; } = "Ready (hardware_authorized=false)";
    public int SelectedStepIndex { get; private set; }
    public bool GhostUpperTool { get; private set; } = true;
    public bool ToolingFocus { get; private set; }
    public bool IsAutoRunningAll => _autoRunAll && SixPhase.IsRunning;

    public event Action? StateChanged;
    public event Action? TelemetryChanged;

    public void AttachAnimationFrameScheduler(Action<Action<TimeSpan>>? scheduler)
        => SixPhase.AttachAnimationFrameScheduler(scheduler);

    public IReadOnlyList<(string Label, string FullPath)> DiscoverGoldenStepParts()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            string partsDir = Path.Combine(dir.FullName, "machine_sim_studio", "backend", "tests", "golden_step", "parts");
            if (Directory.Exists(partsDir))
            {
                return Directory.GetFiles(partsDir, "*.step")
                    .OrderBy(p => Path.GetFileName(p), StringComparer.OrdinalIgnoreCase)
                    .Select(p => (Path.GetFileNameWithoutExtension(p), p))
                    .ToArray();
            }
            dir = dir.Parent;
        }
        return [];
    }

    public bool LoadStepFile(string fullPath)
    {
        Stop();
        if (string.IsNullOrWhiteSpace(fullPath) || !File.Exists(fullPath))
        {
            StatusMessage = $"File not found: {fullPath}";
            StateChanged?.Invoke();
            return false;
        }

        string stepText = File.ReadAllText(fullPath);
        string fileName = Path.GetFileName(fullPath);
        var unfold = StepSheetMetalUnfolder.UnfoldStepContent(stepText, fileName);
        if (!unfold.Ok || unfold.FoilTree is null)
        {
            StatusMessage = $"Unfold failed ({unfold.ErrorCode}): {fileName}";
            StateChanged?.Invoke();
            return false;
        }

        ActiveFoilTree = unfold.FoilTree;
        ActivePartTitle = $"{fileName} — t={unfold.ThicknessMm:F2}mm ({unfold.FoilTree.Hinges.Count} bends)";
        RunAutoSequencePlan();
        return true;
    }

    public void RunAutoSequencePlan()
    {
        Stop();
        if (ActiveFoilTree is null) return;
        ActivePlan = BendSequencePlanner.PlanOptimalSequence(new BendSequencePlanner.PlanRequest(
            PartId: ActiveFoilTree.PartName,
            FoilTree: ActiveFoilTree,
            Profile: _profile,
            Catalog: _catalog,
            TimeBudgetMs: 2000));

        _stationsByNum.Clear();
        foreach (var st in ActivePlan.Stations) _stationsByNum[st.StationNumber] = st;
        SelectedStepIndex = 0;

        StatusMessage = ActivePlan.Ok && ActivePlan.AllStepsClear
            ? $"Sequence solved: {ActivePlan.Steps.Count}/{ActivePlan.Steps.Count} CLEAR ✓ ({ActivePlan.Stations.Count} station(s), {ActivePlan.ElapsedMs:F0} ms)"
            : $"Sequence warning: {ActivePlan.InfeasibilityReason ?? "COLLISION"} — {ActivePlan.InfeasibilityActionHint}";

        PushCurrentStepFrame(foldThetaDeg: GetStepTargetTheta(0), ramOffsetMm: 0.0, retractOffsetMm: 0.0);
        StateChanged?.Invoke();
    }

    public void SelectStep(int index)
    {
        if (ActivePlan is not { Steps.Count: > 0 }) return;
        Stop();
        SelectedStepIndex = Math.Clamp(index, 0, ActivePlan.Steps.Count - 1);
        PushCurrentStepFrame(GetStepTargetTheta(SelectedStepIndex), 0.0, 0.0);
        StateChanged?.Invoke();
    }

    public void PlayAllSteps()
    {
        if (ActivePlan is not { Steps.Count: > 0 }) return;
        _autoRunAll = true;
        SelectedStepIndex = 0;
        StartCurrentStepSixPhase();
        StateChanged?.Invoke();
    }

    public void PlayCurrentStepOnce()
    {
        if (ActivePlan is not { Steps.Count: > 0 }) return;
        _autoRunAll = false;
        StartCurrentStepSixPhase();
        StateChanged?.Invoke();
    }

    public void Stop()
    {
        _autoRunAll = false;
        SixPhase.Stop();
        StateChanged?.Invoke();
    }

    public void ToggleGhostUpperTool()
    {
        GhostUpperTool = SceneStore.ToggleGhostUpperTool(!GhostUpperTool);
        StateChanged?.Invoke();
    }

    public void ToggleToolingFocus()
    {
        ToolingFocus = !ToolingFocus;
        SceneStore.SetCameraPreset(ToolingFocus ? "TOOLING_FOCUS" : "ISO_FRONT_RIGHT");
        StateChanged?.Invoke();
    }

    private void StartCurrentStepSixPhase()
    {
        if (ActivePlan is not { Steps.Count: > 0 }) return;
        var step = ActivePlan.Steps[SelectedStepIndex];
        double targetTheta = GetStepTargetTheta(SelectedStepIndex);
        bool ret = step.Backgauge.RetractEnabled || step.Backgauge.RetractDistanceMm > 0.1;
        SixPhase.Start(targetTheta, openingMm: 95.0, muteMm: 6.0, retractEnabled: ret, retractMm: step.Backgauge.RetractDistanceMm, springbackDeg: 2.6);
    }

    private void OnSixPhaseTelemetry(SixPhaseBendCycleController.PhaseTelemetry t)
    {
        PushCurrentStepFrame(t.FoldAngleThetaDeg, t.RamOffsetAbovePinchMm, t.BackgaugeRetractOffsetMm);
        TelemetryChanged?.Invoke();
    }

    private void OnSixPhaseCompleted()
    {
        if (ActivePlan is not { Steps.Count: > 0 }) return;
        if (SelectedStepIndex + 1 < ActivePlan.Steps.Count)
        {
            SelectedStepIndex++;
            if (_autoRunAll)
            {
                StartCurrentStepSixPhase();
                StateChanged?.Invoke();
                return;
            }
        }
        _autoRunAll = false;
        PushCurrentStepFrame(GetStepTargetTheta(SelectedStepIndex), 0.0, 0.0);
        StateChanged?.Invoke();
    }

    private double GetStepTargetTheta(int idx)
    {
        if (ActivePlan is null || idx < 0 || idx >= ActivePlan.Steps.Count) return 90.0;
        var s = ActivePlan.Steps[idx];
        return s.Diagnostic.HasCollision ? s.Diagnostic.StopAngleThetaDeg : Math.Clamp(s.DeflectionAngleThetaDeg, 5.0, 179.0);
    }

    private void PushCurrentStepFrame(double foldThetaDeg, double ramOffsetMm, double retractOffsetMm)
    {
        if (ActiveFoilTree is null || ActivePlan is not { Steps.Count: > 0 }) return;
        int idx = Math.Clamp(SelectedStepIndex, 0, ActivePlan.Steps.Count - 1);
        var step = ActivePlan.Steps[idx];
        var committed = new Dictionary<string, double>(StringComparer.Ordinal);
        for (int i = 0; i < idx; i++)
            committed[ActivePlan.Steps[i].BendId] = Math.Clamp(ActivePlan.Steps[i].DeflectionAngleThetaDeg, 5.0, 179.0);

        _stationsByNum.TryGetValue(step.StationNumber, out var st);
        double stZ = st?.ZCenterMm ?? 1250.0;
        var diag = step.Diagnostic;
        bool showHit = diag.HasCollision && foldThetaDeg >= Math.Max(0.0, diag.StopAngleThetaDeg - 1.5);
        var dieEntry = _catalog.FindById(step.DieId);
        double vMm = dieEntry?.DieOpeningVMm ?? 16.0;

        var frame = FoilHingeKinematicsClient.BuildMachineReindexedFrame(
            ActiveFoilTree, step.BendId, committed, foldThetaDeg, stZ, step.FlippedPart,
            step.Backgauge.X1Mm + retractOffsetMm, step.Backgauge.RMm,
            showHit ? diag.CollidingFlangeId : null, showHit ? diag.CollidingGroup : "NONE",
            showHit ? diag.InterferenceMinMm : null, showHit ? diag.InterferenceMaxMm : null,
            dieOpeningVMm: vMm, punchHeightMm: st?.WorkingHeightMm ?? 170.0,
            backgaugeX2Mm: step.Backgauge.X2Mm + retractOffsetMm,
            fingerZ1Mm: step.Backgauge.Z1Mm, fingerZ2Mm: step.Backgauge.Z2Mm,
            retractEnabled: retractOffsetMm > 0.1 || step.Backgauge.RetractEnabled,
            punchShape: st?.PunchShape ?? "GOOSENECK", punchFlipped: st?.FlippedOrientation ?? false,
            punchCFeatures: st?.CFeatures, hasLeftHorn: st?.HasLeftHorn ?? false,
            hasRightHorn: st?.HasRightHorn ?? false, hornClearanceMm: st?.HornClearanceMm ?? 0.0,
            stationLengthMm: st?.LengthMm ?? 260.0);

        var visuals = BuildToolingVisuals(step.StationNumber);
        SceneStore.SetActiveFoilFrame(frame with
        {
            PunchTipYMm = ramOffsetMm > 0.01 ? frame.PunchTipYMm + ramOffsetMm : frame.PunchTipYMm,
            ToolingVisuals = visuals,
        });
    }

    private FoilToolingRenderData BuildToolingVisuals(int activeStationNum)
    {
        var specs = new List<FoilStationMeshSpec>();
        foreach (var st in ActivePlan?.Stations ?? [])
        {
            var punch = _catalog.FindById(st.PunchId);
            var die = _catalog.FindById(st.DieId);
            var holder = _catalog.FindHolder(st.HolderId);
            var riser = _catalog.FindDieRiser(st.RiserId);
            specs.Add(new FoilStationMeshSpec(
                st.StationNumber, st.StationNumber == activeStationNum, st.ZStartMm, st.LengthMm,
                st.FlippedOrientation, st.HasLeftHorn, st.HasRightHorn, st.HornClearanceMm,
                punch?.Extended?.HornEarHeightMm ?? 32.0, st.WorkingHeightMm, st.DieHeightMm,
                holder?.HeightMm ?? 0.0, holder?.FrontProtrusionXMm ?? 26.0, holder?.RearProtrusionXMm ?? 20.0,
                riser?.HeightMm ?? 0.0, riser?.HalfWidthMm ?? 30.0,
                punch?.ProfileContour2D ?? [], die?.ProfileContour2D ?? []));
        }
        return new FoilToolingRenderData(specs);
    }

    public void Dispose()
    {
        SixPhase.TelemetryChanged -= OnSixPhaseTelemetry;
        SixPhase.CycleCompleted -= OnSixPhaseCompleted;
        SixPhase.Dispose();
    }
}

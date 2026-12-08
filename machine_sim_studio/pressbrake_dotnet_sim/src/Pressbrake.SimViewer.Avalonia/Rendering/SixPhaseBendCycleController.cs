using System.Diagnostics;
using Avalonia.Threading;

namespace Pressbrake.Hmi.Avalonia.Shell.DelemV2;

/// <summary>Authentic 6-phase industrial press-brake bending cycle phases (<c>CNC-U6</c>).</summary>
public enum BendCyclePhase
{
    Idle = 0,
    FastApproach = 1,
    MuteTransition = 2,
    PinchAndXRetract = 3,
    BendAndDwell = 4,
    Decompression = 5,
    TdcReindex = 6,
}

/// <summary>
/// Deterministic 6-Phase Press-Brake Cycle State Machine driving 60 fps OpenGL 3D kinematics
/// (<c>Fast Approach → Mute → Pinch/X-Retract → Bend/Dwell → Decompression → TDC/Re-index</c>)
/// on <c>DM06-AUTO</c> and <c>DM07-MANUAL</c> (<c>hardware_authorized=false</c>).
/// </summary>
public sealed class SixPhaseBendCycleController : IDisposable
{
    public sealed record PhaseTelemetry(
        BendCyclePhase Phase,
        int PhaseNumber,
        string Code,
        string LabelVi,
        string LabelEn,
        double PhaseProgress01,
        double RamOffsetAbovePinchMm,
        double FoldAngleThetaDeg,
        double BackgaugeRetractOffsetMm,
        double ForceRatio01,
        bool IsRunning,
        bool DwellActive,
        bool RetractActive);

    private static readonly (BendCyclePhase Phase, double DurationSec, string Code, string Vi, string En)[] Schedule =
    [
        (BendCyclePhase.FastApproach,     0.75, "P1_FAST",   "1. Tiếp cận nhanh (TDC→Mute)", "1. Fast Approach (TDC→Mute)"),
        (BendCyclePhase.MuteTransition,   0.50, "P2_MUTE",   "2. Điểm chuyển tốc (Mute→Pinch)", "2. Mute Transition (Mute→Pinch)"),
        (BendCyclePhase.PinchAndXRetract, 0.55, "P3_PINCH",  "3. Kẹp phôi & Lùi cữ X-Retract", "3. Pinch & Backgauge X-Retract"),
        (BendCyclePhase.BendAndDwell,     1.10, "P4_BEND",   "4. Chấn tới BDC & Giữ đáy Dwell", "4. Bend to BDC & Dwell Hold"),
        (BendCyclePhase.Decompression,    0.55, "P5_DECOMP", "5. Giải áp & Đàn hồi Springback", "5. Decompression & Springback"),
        (BendCyclePhase.TdcReindex,       0.75, "P6_TDC",    "6. Hồi TDC & Đổi bước Re-index", "6. Return TDC & Re-index"),
    ];

    private DispatcherTimer? _timer;
    private Action<Action<TimeSpan>>? _vsyncScheduler;
    private TimeSpan? _lastVsyncTs;
    private long _lastTimerTs;
    private bool _vsyncPending;
    private int _scheduleIdx = -1;
    private double _elapsedInPhaseSec;
    private double _openingMm = 95.0;
    private double _muteMm = 6.0;
    private double _targetThetaDeg = 90.0;
    private double _springbackDeg = 2.6;
    private double _retractDistanceMm;
    private bool _retractEnabled;
    private bool _disposed;

    public BendCyclePhase CurrentPhase { get; private set; } = BendCyclePhase.Idle;
    public bool IsRunning { get; private set; }
    public PhaseTelemetry Latest { get; private set; } = new(
        BendCyclePhase.Idle, 0, "IDLE", "Chờ chu kỳ (Idle)", "Cycle Idle",
        0.0, 0.0, 0.0, 0.0, 0.0, false, false, false);

    public event Action<PhaseTelemetry>? TelemetryChanged;
    public event Action? CycleCompleted;

    public void AttachAnimationFrameScheduler(Action<Action<TimeSpan>>? scheduler) => _vsyncScheduler = scheduler;

    public void Start(
        double targetThetaDeg, double openingMm = 95.0, double muteMm = 6.0,
        bool retractEnabled = false, double retractMm = 0.0, double springbackDeg = 2.6,
        bool useTimer = true)
    {
        _targetThetaDeg = Math.Clamp(targetThetaDeg, 5.0, 179.0);
        _openingMm = Math.Clamp(openingMm, 15.0, 220.0);
        _muteMm = Math.Clamp(muteMm, 2.0, Math.Min(25.0, _openingMm * 0.5));
        _retractEnabled = retractEnabled && retractMm > 0.1;
        _retractDistanceMm = _retractEnabled ? Math.Clamp(retractMm, 0.0, 150.0) : 0.0;
        _springbackDeg = Math.Clamp(springbackDeg, 0.0, 18.0);
        _scheduleIdx = 0;
        _elapsedInPhaseSec = 0.0;
        IsRunning = true;
        CurrentPhase = Schedule[0].Phase;
        PublishState();
        if (useTimer) EnsureTimer();
    }

    public void Stop()
    {
        IsRunning = false;
        _timer?.Stop();
        PublishState();
    }

    public void ResetToIdle()
    {
        IsRunning = false;
        _timer?.Stop();
        _scheduleIdx = -1;
        _elapsedInPhaseSec = 0.0;
        CurrentPhase = BendCyclePhase.Idle;
        Latest = new(BendCyclePhase.Idle, 0, "IDLE", "Chờ chu kỳ (Idle)", "Cycle Idle",
            0.0, 0.0, 0.0, 0.0, 0.0, false, false, false);
        TelemetryChanged?.Invoke(Latest);
    }

    /// <summary>Deterministically step to the midpoint of the next phase (1 → 2 → 3 → 4 → 5 → 6 → Idle).</summary>
    public PhaseTelemetry StepNextPhase(
        double targetThetaDeg, double openingMm = 95.0, double muteMm = 6.0,
        bool retractEnabled = false, double retractMm = 0.0, double springbackDeg = 2.6)
    {
        _timer?.Stop();
        IsRunning = false;
        _targetThetaDeg = Math.Clamp(targetThetaDeg, 5.0, 179.0);
        _openingMm = Math.Clamp(openingMm, 15.0, 220.0);
        _muteMm = Math.Clamp(muteMm, 2.0, Math.Min(25.0, _openingMm * 0.5));
        _retractEnabled = retractEnabled && retractMm > 0.1;
        _retractDistanceMm = _retractEnabled ? Math.Clamp(retractMm, 0.0, 150.0) : 0.0;
        _springbackDeg = Math.Clamp(springbackDeg, 0.0, 18.0);

        _scheduleIdx++;
        if (_scheduleIdx >= Schedule.Length)
        {
            ResetToIdle();
            CycleCompleted?.Invoke();
            return Latest;
        }
        CurrentPhase = Schedule[_scheduleIdx].Phase;
        _elapsedInPhaseSec = Schedule[_scheduleIdx].DurationSec * 0.65;
        PublishState();
        return Latest;
    }

    /// <summary>Advance continuous animation by <paramref name="deltaSec"/> (safe for headless tests &amp; 60 fps timer).</summary>
    public bool AdvanceTick(double deltaSec)
    {
        if (!IsRunning || _scheduleIdx < 0 || _scheduleIdx >= Schedule.Length) return false;
        _elapsedInPhaseSec += Math.Clamp(deltaSec, 0.004, 0.25);
        while (_scheduleIdx < Schedule.Length && _elapsedInPhaseSec >= Schedule[_scheduleIdx].DurationSec)
        {
            _elapsedInPhaseSec -= Schedule[_scheduleIdx].DurationSec;
            _scheduleIdx++;
        }
        if (_scheduleIdx >= Schedule.Length)
        {
            IsRunning = false;
            _timer?.Stop();
            _scheduleIdx = -1;
            CurrentPhase = BendCyclePhase.Idle;
            Latest = new(BendCyclePhase.Idle, 0, "COMPLETED", "Hoàn tất 6 pha ✓", "6-Phase Completed ✓",
                1.0, _openingMm, _targetThetaDeg, 0.0, 0.0, false, false, false);
            TelemetryChanged?.Invoke(Latest);
            CycleCompleted?.Invoke();
            return false;
        }
        CurrentPhase = Schedule[_scheduleIdx].Phase;
        PublishState();
        return true;
    }

    private void PublishState()
    {
        if (_scheduleIdx < 0 || _scheduleIdx >= Schedule.Length)
        {
            TelemetryChanged?.Invoke(Latest);
            return;
        }
        var (phase, dur, code, vi, en) = Schedule[_scheduleIdx];
        double u = Math.Clamp(_elapsedInPhaseSec / Math.Max(0.05, dur), 0.0, 1.0);

        double ramMm = 0.0, foldDeg = 0.0, retractMm = 0.0, force01 = 0.0;
        bool dwell = false, retAct = false;
        switch (phase)
        {
            case BendCyclePhase.FastApproach:
                ramMm = _openingMm + (_muteMm - _openingMm) * u;
                break;
            case BendCyclePhase.MuteTransition:
                ramMm = _muteMm * (1.0 - u);
                break;
            case BendCyclePhase.PinchAndXRetract:
                ramMm = 0.0;
                retractMm = _retractEnabled ? _retractDistanceMm * u : 0.0;
                retAct = _retractEnabled;
                force01 = 0.12 * u;
                break;
            case BendCyclePhase.BendAndDwell:
                double bendU = Math.Min(1.0, u / 0.72);
                double overTheta = Math.Min(179.0, _targetThetaDeg + _springbackDeg);
                foldDeg = overTheta * bendU;
                retractMm = _retractEnabled ? _retractDistanceMm : 0.0;
                retAct = _retractEnabled;
                dwell = u >= 0.72;
                force01 = dwell ? 0.92 : (0.15 + 0.85 * Math.Sin(Math.Min(1.0, bendU * 1.15) * Math.PI * 0.5));
                break;
            case BendCyclePhase.Decompression:
                double overT = Math.Min(179.0, _targetThetaDeg + _springbackDeg);
                foldDeg = overT - _springbackDeg * u;
                ramMm = 1.8 * u;
                retractMm = _retractEnabled ? _retractDistanceMm : 0.0;
                retAct = _retractEnabled;
                force01 = Math.Max(0.0, 0.92 * (1.0 - u));
                break;
            case BendCyclePhase.TdcReindex:
                foldDeg = _targetThetaDeg;
                ramMm = 1.8 + (_openingMm - 1.8) * u;
                retractMm = _retractEnabled ? _retractDistanceMm * (1.0 - u) : 0.0;
                break;
        }

        Latest = new(phase, (int)phase, code, vi, en, u, Math.Round(ramMm, 2), Math.Round(foldDeg, 2),
            Math.Round(retractMm, 2), Math.Round(force01, 3), IsRunning, dwell, retAct);
        TelemetryChanged?.Invoke(Latest);
    }

    private void EnsureTimer()
    {
        if (_disposed) return;
        if (_vsyncScheduler is { } sched)
        {
            if (_vsyncPending) return;
            _lastVsyncTs = null;
            _vsyncPending = true;
            sched(OnVsyncFrame);
            return;
        }
        _lastTimerTs = Stopwatch.GetTimestamp();
        if (_timer is null)
        {
            _timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(8) };
            _timer.Tick += (_, _) =>
            {
                long now = Stopwatch.GetTimestamp();
                double dt = _lastTimerTs > 0 ? (now - _lastTimerTs) / (double)Stopwatch.Frequency : 0.016;
                _lastTimerTs = now;
                AdvanceTick(Math.Clamp(dt, 0.004, 0.05));
            };
        }
        if (!_timer.IsEnabled) _timer.Start();
    }

    private void OnVsyncFrame(TimeSpan ts)
    {
        _vsyncPending = false;
        if (_disposed || !IsRunning) return;
        double dt = _lastVsyncTs is { } prev ? (ts - prev).TotalSeconds : (1.0 / 60.0);
        _lastVsyncTs = ts;
        if (AdvanceTick(Math.Clamp(dt, 0.004, 0.05)) && IsRunning && _vsyncScheduler is { } sched)
        {
            _vsyncPending = true;
            sched(OnVsyncFrame);
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _timer?.Stop();
    }
}

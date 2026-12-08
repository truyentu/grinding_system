using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

/// <summary>
/// Pure .NET 10 Owner IP 1-Trial Analytical Jacobian &amp; 2-Trial Secant stroke correction solver
/// (<c>CNC-U6</c>, <c>kb/07 §2.3</c>, verified to &lt; 0.01 mm against <c>P35_YuGuan2021</c> Table 10).
/// Strictly preserves <see cref="AngleCorrectionCalculator"/>'s sign convention:
/// <c>AngleErrorCoreDeg = TargetAngleBetaDeg - MeasuredAngleBetaDeg</c> (&lt; 0 when underbent → <c>DeltaDepthYMm &gt; 0</c>).
/// Never uses the unnormalized <c>P35</c> Eq. 15 blowup formula.
/// </summary>
public static class JacobianAngleCorrectionSolver
{
    public const double WithinToleranceDeg = 0.05;
    public const double MaxSingleStepDeltaDepthMm = 1.50;
    public const double MinSecantAngleDeltaDeg = 0.20;
    public const string MethodAnalyticalJacobian = "ANALYTICAL_JACOBIAN";
    public const string MethodSecant2Trial = "SECANT_2TRIAL";
    public const string MethodWithinTolerance = "WITHIN_TOL";

    public sealed record TrialCorrectionRequest(
        string ObservationId,
        string MaterialCode,
        string LotCode,
        double TrialDepthYMm,
        double MeasuredAngleBetaDeg,
        double TargetAngleBetaDeg,
        double DieOpeningVMm,
        double DieShoulderRadiusMm,
        double DieAngleDeg,
        double PunchTipRadiusMm,
        double ThicknessMm,
        MachineProfileState? MachineProfile = null,
        double? PreviousTrialDepthYMm = null,
        double? PreviousMeasuredAngleBetaDeg = null,
        double MaxSingleStepAbsMm = MaxSingleStepDeltaDepthMm);

    public static TrialStrokeCorrectionDto ComputeOneTrialCorrection(TrialCorrectionRequest req)
    {
        ArgumentNullException.ThrowIfNull(req);
        if (!double.IsFinite(req.TrialDepthYMm) || req.TrialDepthYMm < 0.0)
            throw new DomainException("INVALID_TRIAL_DEPTH", "Trial depth must be finite and >= 0.");
        if (!double.IsFinite(req.MeasuredAngleBetaDeg) || req.MeasuredAngleBetaDeg <= 1.0 || req.MeasuredAngleBetaDeg >= 179.9)
            throw new DomainException("INVALID_MEASURED_ANGLE", "Measured angle must be in (1, 179.9).");
        if (!double.IsFinite(req.TargetAngleBetaDeg) || req.TargetAngleBetaDeg <= 1.0 || req.TargetAngleBetaDeg >= 179.9)
            throw new DomainException("INVALID_TARGET_ANGLE", "Target angle must be in (1, 179.9).");

        // Canonical repo-core sign convention (AngleCorrectionCalculator.cs L127):
        // AngleErrorCore = Target - Measured (<0 when underbent, e.g., target=90, meas=92 -> -2.0 deg -> DeltaDepth > 0)
        double angleErrCoreDeg = req.TargetAngleBetaDeg - req.MeasuredAngleBetaDeg;
        double underbendDeg = -angleErrCoreDeg; // = Measured - Target (>0 when underbent)
        double maxStep = Math.Clamp(double.IsFinite(req.MaxSingleStepAbsMm) && req.MaxSingleStepAbsMm > 0.05 ? req.MaxSingleStepAbsMm : MaxSingleStepDeltaDepthMm, 0.05, 5.0);

        if (Math.Abs(angleErrCoreDeg) < WithinToleranceDeg)
        {
            var (y1Tol, y2Tol) = MapProfileY(req.TrialDepthYMm, req.MachineProfile);
            return new TrialStrokeCorrectionDto(
                req.ObservationId, req.MaterialCode, req.LotCode,
                req.MeasuredAngleBetaDeg, req.TargetAngleBetaDeg, angleErrCoreDeg,
                0.0, req.TrialDepthYMm, 0.0, 0.0, y1Tol, y2Tol,
                MethodWithinTolerance, false, false, "Measured angle already within ±0.05° tolerance.");
        }

        double rawDeltaDy;
        string method;
        if (req.PreviousTrialDepthYMm is double prevD && req.PreviousMeasuredAngleBetaDeg is double prevBeta
            && double.IsFinite(prevD) && double.IsFinite(prevBeta)
            && Math.Abs(req.MeasuredAngleBetaDeg - prevBeta) > MinSecantAngleDeltaDeg
            && Math.Abs(req.TrialDepthYMm - prevD) > 1e-4)
        {
            double slopeMmPerDeg = (req.TrialDepthYMm - prevD) / (prevBeta - req.MeasuredAngleBetaDeg);
            if (double.IsFinite(slopeMmPerDeg) && slopeMmPerDeg > 0.0)
            {
                rawDeltaDy = slopeMmPerDeg * underbendDeg;
                method = MethodSecant2Trial;
            }
            else
            {
                rawDeltaDy = ComputeAnalyticalJacobianDelta(req, angleErrCoreDeg);
                method = MethodAnalyticalJacobian;
            }
        }
        else
        {
            rawDeltaDy = ComputeAnalyticalJacobianDelta(req, angleErrCoreDeg);
            method = MethodAnalyticalJacobian;
        }

        double clampedDeltaDy = Math.Clamp(rawDeltaDy, -maxStep, maxStep);
        bool clamped = Math.Abs(clampedDeltaDy - rawDeltaDy) > 1e-9;
        double nextDepth = Math.Max(0.0, req.TrialDepthYMm + clampedDeltaDy);

        var (oldY1, oldY2) = MapProfileY(req.TrialDepthYMm, req.MachineProfile);
        var (newY1, newY2) = MapProfileY(nextDepth, req.MachineProfile);
        double dY1 = (newY1.HasValue && oldY1.HasValue) ? (newY1.Value - oldY1.Value) : -clampedDeltaDy;
        double dY2 = (newY2.HasValue && oldY2.HasValue) ? (newY2.Value - oldY2.Value) : (req.MachineProfile?.Kind == MachineProfileKind.SingleY ? 0.0 : -clampedDeltaDy);

        string diag = clamped
            ? $"Clamped raw Δd_Y={rawDeltaDy:+0.000;-0.000} mm to safety bound ±{maxStep:F2} mm."
            : $"{method}: Δd_Y={clampedDeltaDy:+0.0000;-0.0000} mm for AngleErrorCore={angleErrCoreDeg:+0.00;-0.00}°";

        return new TrialStrokeCorrectionDto(
            req.ObservationId, req.MaterialCode, req.LotCode,
            req.MeasuredAngleBetaDeg, req.TargetAngleBetaDeg, angleErrCoreDeg,
            clampedDeltaDy, nextDepth, dY1, dY2, newY1, newY2,
            method, clamped, false, diag);
    }

    private static double ComputeAnalyticalJacobianDelta(TrialCorrectionRequest req, double angleErrCoreDeg)
    {
        double w = AirBendingPhysicsSolver.ComputeShoulderSpanW(req.DieOpeningVMm, req.DieShoulderRadiusMm, req.DieAngleDeg);
        var (ddYDth, _) = AirBendingPhysicsSolver.ComputeDepthSensitivity(
            w, req.PunchTipRadiusMm, req.ThicknessMm, req.DieShoulderRadiusMm, req.MeasuredAngleBetaDeg);
        double angleErrCoreRad = angleErrCoreDeg * (Math.PI / 180.0);
        // Δd_Y = 0.5 * (∂d_Y / ∂θ_half) * (-AngleErrorCoreRad)
        return 0.5 * ddYDth * (-angleErrCoreRad);
    }

    private static (double? Y1, double? Y2) MapProfileY(double depthMm, MachineProfileState? profile)
    {
        if (profile is null) return (null, null);
        var mapped = DatumAxisMapper.MapDepthToMachineY(Math.Max(0.0, depthMm), profile);
        return (mapped.TargetYLeftMm, mapped.TargetYRightMm);
    }
}

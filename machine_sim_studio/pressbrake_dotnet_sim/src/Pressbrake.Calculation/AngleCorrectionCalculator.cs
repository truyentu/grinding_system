using System.Collections.ObjectModel;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

public enum MeasuredLocationKind { Center = 1, LeftY1 = 2, RightY2 = 3 }

public static class MeasuredLocations
{
    public const string Center = "CENTER", LeftY1 = "LEFT_Y1", RightY2 = "RIGHT_Y2", DualY1Y2 = "LEFT_Y1+RIGHT_Y2";
}

public enum CorrectionOutcome
{
    Ok = 1, StaleRevision = 2, OutOfDomain = 3, InvalidMeasurement = 4, ExceedsSafetyBound = 5,
    SingleSideTiltForbidden = 6, DualSideRequiresDualProfile = 7, ObservationAlreadyConsumed = 8, IdempotentReplay = 9, ThicknessCorrectionLocked = 10
}

file static class CorrGuard
{
    public static string Text(string? v, string n, string code) => string.IsNullOrWhiteSpace(v) ? throw new DomainException(code, $"{n} is required.") : v;
    public static long Rev(long v, string n, string code) => v >= 1 ? v : throw new DomainException(code, $"{n} must be >= 1.");
    public static double OpenAngle(double v, string n) => double.IsFinite(v) && v > 0.0 && v < 180.0 ? v : throw new DomainException("INVALID_ANGLE_OBSERVATION", $"{n} must be in (0, 180).");
    public static double Pos(double v, string n, string code = "INVALID_ANGLE_OBSERVATION") => double.IsFinite(v) && v > 0.0 ? v : throw new DomainException(code, $"{n} must be > 0.");
    public static double Norm(double v, string n) => double.IsFinite(v) ? (v == 0.0 ? 0.0 : v) : throw new DomainException("INVALID_CORRECTION_PREVIEW", $"{n} must be finite.");
    public static double? NormNull(double? v, string n) => v.HasValue ? Norm(v.Value, n) : null;
}

public sealed record AngleObservation(
    string ObservationId, string PartId, string BendId, long InputRevision, long DatasetRevision,
    double TargetUnloadedAngleDeg, double MeasuredUnloadedAngleDeg, string MeasuredLocation,
    double ObservedAppliedDepthMm, double NominalDepthMm)
{
    public string ObservationId { get; init => field = CorrGuard.Text(value, nameof(ObservationId), "INVALID_ANGLE_OBSERVATION"); } = CorrGuard.Text(ObservationId, nameof(ObservationId), "INVALID_ANGLE_OBSERVATION");
    public string PartId { get; init => field = CorrGuard.Text(value, nameof(PartId), "INVALID_ANGLE_OBSERVATION"); } = CorrGuard.Text(PartId, nameof(PartId), "INVALID_ANGLE_OBSERVATION");
    public string BendId { get; init => field = CorrGuard.Text(value, nameof(BendId), "INVALID_ANGLE_OBSERVATION"); } = CorrGuard.Text(BendId, nameof(BendId), "INVALID_ANGLE_OBSERVATION");
    public long InputRevision { get; init => field = CorrGuard.Rev(value, nameof(InputRevision), "INVALID_ANGLE_OBSERVATION"); } = CorrGuard.Rev(InputRevision, nameof(InputRevision), "INVALID_ANGLE_OBSERVATION");
    public long DatasetRevision { get; init => field = CorrGuard.Rev(value, nameof(DatasetRevision), "INVALID_ANGLE_OBSERVATION"); } = CorrGuard.Rev(DatasetRevision, nameof(DatasetRevision), "INVALID_ANGLE_OBSERVATION");
    public double TargetUnloadedAngleDeg { get; init => field = CorrGuard.OpenAngle(value, nameof(TargetUnloadedAngleDeg)); } = CorrGuard.OpenAngle(TargetUnloadedAngleDeg, nameof(TargetUnloadedAngleDeg));
    public double MeasuredUnloadedAngleDeg { get; init => field = CorrGuard.OpenAngle(value, nameof(MeasuredUnloadedAngleDeg)); } = CorrGuard.OpenAngle(MeasuredUnloadedAngleDeg, nameof(MeasuredUnloadedAngleDeg));
    public string MeasuredLocation { get; init => field = RequireLoc(value); } = RequireLoc(MeasuredLocation);
    public double ObservedAppliedDepthMm { get; init => field = CorrGuard.Pos(value, nameof(ObservedAppliedDepthMm)); } = CorrGuard.Pos(ObservedAppliedDepthMm, nameof(ObservedAppliedDepthMm));
    public double NominalDepthMm { get; init => field = CorrGuard.Pos(value, nameof(NominalDepthMm)); } = CorrGuard.Pos(NominalDepthMm, nameof(NominalDepthMm));

    private static string RequireLoc(string? loc)
        => string.Equals(loc, MeasuredLocations.Center, StringComparison.Ordinal) || string.Equals(loc, MeasuredLocations.LeftY1, StringComparison.Ordinal) || string.Equals(loc, MeasuredLocations.RightY2, StringComparison.Ordinal)
            ? loc! : throw new DomainException("INVALID_MEASURED_LOCATION", $"Unsupported MeasuredLocation '{loc}'.");
}

public sealed record CorrectionPreview(
    IReadOnlyList<string> ObservationIds, string PartId, string BendId, long InputRevision, long DatasetRevision,
    double DeltaDepthMm, double CandidateDepthMm, double ReplacementTotalCorrectionMm, double AngleErrorDeg,
    double? Y1IndepCorrMm, double? Y2IndepCorrMm, string RequestDigest,
    double TargetUnloadedAngleDeg = 90.0, double MeasuredUnloadedAngleDeg = 90.0, string MeasuredLocation = MeasuredLocations.Center)
{
    public IReadOnlyList<string> ObservationIds { get; init => field = SnapshotIds(value); } = SnapshotIds(ObservationIds);
    public string PartId { get; init => field = CorrGuard.Text(value, nameof(PartId), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Text(PartId, nameof(PartId), "INVALID_CORRECTION_PREVIEW");
    public string BendId { get; init => field = CorrGuard.Text(value, nameof(BendId), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Text(BendId, nameof(BendId), "INVALID_CORRECTION_PREVIEW");
    public long InputRevision { get; init => field = CorrGuard.Rev(value, nameof(InputRevision), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Rev(InputRevision, nameof(InputRevision), "INVALID_CORRECTION_PREVIEW");
    public long DatasetRevision { get; init => field = CorrGuard.Rev(value, nameof(DatasetRevision), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Rev(DatasetRevision, nameof(DatasetRevision), "INVALID_CORRECTION_PREVIEW");
    public double DeltaDepthMm { get; init => field = CorrGuard.Norm(value, nameof(DeltaDepthMm)); } = CorrGuard.Norm(DeltaDepthMm, nameof(DeltaDepthMm));
    public double CandidateDepthMm { get; init => field = CorrGuard.Pos(value, nameof(CandidateDepthMm), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Pos(CandidateDepthMm, nameof(CandidateDepthMm), "INVALID_CORRECTION_PREVIEW");
    public double ReplacementTotalCorrectionMm { get; init => field = CorrGuard.Norm(value, nameof(ReplacementTotalCorrectionMm)); } = CorrGuard.Norm(ReplacementTotalCorrectionMm, nameof(ReplacementTotalCorrectionMm));
    public double AngleErrorDeg { get; init => field = CorrGuard.Norm(value, nameof(AngleErrorDeg)); } = CorrGuard.Norm(AngleErrorDeg, nameof(AngleErrorDeg));
    public double? Y1IndepCorrMm { get; init => field = CorrGuard.NormNull(value, nameof(Y1IndepCorrMm)); } = CorrGuard.NormNull(Y1IndepCorrMm, nameof(Y1IndepCorrMm));
    public double? Y2IndepCorrMm { get; init => field = CorrGuard.NormNull(value, nameof(Y2IndepCorrMm)); } = CorrGuard.NormNull(Y2IndepCorrMm, nameof(Y2IndepCorrMm));
    public string RequestDigest { get; init => field = CorrGuard.Text(value, nameof(RequestDigest), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Text(RequestDigest, nameof(RequestDigest), "INVALID_CORRECTION_PREVIEW");
    public double TargetUnloadedAngleDeg { get; init => field = CorrGuard.Norm(value, nameof(TargetUnloadedAngleDeg)); } = CorrGuard.Norm(TargetUnloadedAngleDeg, nameof(TargetUnloadedAngleDeg));
    public double MeasuredUnloadedAngleDeg { get; init => field = CorrGuard.Norm(value, nameof(MeasuredUnloadedAngleDeg)); } = CorrGuard.Norm(MeasuredUnloadedAngleDeg, nameof(MeasuredUnloadedAngleDeg));
    public string MeasuredLocation { get; init => field = CorrGuard.Text(value, nameof(MeasuredLocation), "INVALID_CORRECTION_PREVIEW"); } = CorrGuard.Text(MeasuredLocation, nameof(MeasuredLocation), "INVALID_CORRECTION_PREVIEW");

    public bool Equals(CorrectionPreview? o)
        => o is not null && ObservationIds.SequenceEqual(o.ObservationIds, StringComparer.Ordinal)
        && string.Equals(PartId, o.PartId, StringComparison.Ordinal) && string.Equals(BendId, o.BendId, StringComparison.Ordinal)
        && InputRevision == o.InputRevision && DatasetRevision == o.DatasetRevision && DeltaDepthMm == o.DeltaDepthMm
        && CandidateDepthMm == o.CandidateDepthMm && ReplacementTotalCorrectionMm == o.ReplacementTotalCorrectionMm
        && AngleErrorDeg == o.AngleErrorDeg && Y1IndepCorrMm == o.Y1IndepCorrMm && Y2IndepCorrMm == o.Y2IndepCorrMm
        && string.Equals(RequestDigest, o.RequestDigest, StringComparison.Ordinal) && TargetUnloadedAngleDeg == o.TargetUnloadedAngleDeg
        && MeasuredUnloadedAngleDeg == o.MeasuredUnloadedAngleDeg && string.Equals(MeasuredLocation, o.MeasuredLocation, StringComparison.Ordinal);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(ObservationIds.Count);
        for (int i = 0; i < ObservationIds.Count; i++) h.Add(ObservationIds[i], StringComparer.Ordinal);
        h.Add(PartId, StringComparer.Ordinal); h.Add(BendId, StringComparer.Ordinal); h.Add(InputRevision); h.Add(DatasetRevision);
        h.Add(DeltaDepthMm); h.Add(CandidateDepthMm); h.Add(ReplacementTotalCorrectionMm); h.Add(AngleErrorDeg);
        h.Add(Y1IndepCorrMm); h.Add(Y2IndepCorrMm); h.Add(RequestDigest, StringComparer.Ordinal);
        h.Add(TargetUnloadedAngleDeg); h.Add(MeasuredUnloadedAngleDeg); h.Add(MeasuredLocation, StringComparer.Ordinal);
        return h.ToHashCode();
    }

    private static ReadOnlyCollection<string> SnapshotIds(IReadOnlyList<string>? ids)
    {
        if (ids is null || ids.Count == 0) throw new DomainException("INVALID_CORRECTION_PREVIEW", "At least one ObservationId is required.");
        var copy = new string[ids.Count];
        for (int i = 0; i < ids.Count; i++)
        {
            copy[i] = CorrGuard.Text(ids[i], $"ObservationIds[{i}]", "INVALID_CORRECTION_PREVIEW");
            for (int j = 0; j < i; j++) if (string.Equals(copy[j], copy[i], StringComparison.Ordinal)) throw new DomainException("INVALID_CORRECTION_PREVIEW", $"Duplicate ObservationId '{copy[i]}'.");
        }
        return Array.AsReadOnly(copy);
    }
}

public sealed record CorrectionPreviewResult(CorrectionOutcome Outcome, CorrectionPreview? Preview, string? DiagnosticCode = null);

public static class AngleCorrectionCalculator
{
    private const double DomainBoundaryEpsMm = 1e-12;

    public static CorrectionPreviewResult PreviewCommon(
        AngleObservation obs, MonotoneCalibrationTable table, long currentInputRevision, double maxAbsTotalCorrectionMm = 5.0)
    {
        ArgumentNullException.ThrowIfNull(obs); ArgumentNullException.ThrowIfNull(table);
        if (!double.IsFinite(maxAbsTotalCorrectionMm) || maxAbsTotalCorrectionMm <= 0.0) return new(CorrectionOutcome.InvalidMeasurement, null, "INVALID_SAFETY_BOUND");
        if (!string.Equals(obs.MeasuredLocation, MeasuredLocations.Center, StringComparison.Ordinal)) return new(CorrectionOutcome.SingleSideTiltForbidden, null, "SINGLE_SIDE_TILT_FORBIDDEN");
        if (currentInputRevision < 1 || currentInputRevision != obs.InputRevision || table.Key.DatasetRevision != obs.DatasetRevision) return new(CorrectionOutcome.StaleRevision, null, "STALE_OBSERVATION_REVISION");

        var (outcome, dTarget, dMeasured) = EvalInversePair(table, obs.TargetUnloadedAngleDeg, obs.MeasuredUnloadedAngleDeg);
        if (outcome != CorrectionOutcome.Ok) return new(outcome, null, "INVERSE_LOOKUP_FAILED");

        double deltaD = dTarget - dMeasured, rawCand = obs.ObservedAppliedDepthMm + deltaD, angleErr = obs.TargetUnloadedAngleDeg - obs.MeasuredUnloadedAngleDeg;
        if (!double.IsFinite(deltaD) || !double.IsFinite(rawCand) || !double.IsFinite(angleErr)) return new(CorrectionOutcome.InvalidMeasurement, null, "CORRECTION_NUMERIC_OVERFLOW");
        if (!TryClampTableDomain(rawCand, table, out double candDepth)) return new(CorrectionOutcome.OutOfDomain, null, "CANDIDATE_DEPTH_OUT_OF_DOMAIN");
        double total = candDepth - obs.NominalDepthMm;
        if (!double.IsFinite(total)) return new(CorrectionOutcome.InvalidMeasurement, null, "CORRECTION_NUMERIC_OVERFLOW");
        if (Math.Abs(total) > maxAbsTotalCorrectionMm) return new(CorrectionOutcome.ExceedsSafetyBound, null, "EXCEEDS_MAX_TOTAL_CORRECTION");

        string[] ids = [obs.ObservationId];
        string digest = ComputeDigest("COMMON", [obs], obs.PartId, obs.BendId, obs.InputRevision, obs.DatasetRevision, deltaD, candDepth, total, angleErr, null, null);
        return new(CorrectionOutcome.Ok, new(ids, obs.PartId, obs.BendId, obs.InputRevision, obs.DatasetRevision, deltaD, candDepth, total, angleErr, null, null, digest, obs.TargetUnloadedAngleDeg, obs.MeasuredUnloadedAngleDeg, MeasuredLocations.Center));
    }

    public static CorrectionPreviewResult PreviewDualSide(
        AngleObservation leftObs, AngleObservation rightObs, MachineProfileKind profileKind,
        MonotoneCalibrationTable table, long currentInputRevision, double maxAbsTotalCorrectionMm = 5.0, double maxAllowedTiltMm = 0.5)
    {
        ArgumentNullException.ThrowIfNull(leftObs); ArgumentNullException.ThrowIfNull(rightObs); ArgumentNullException.ThrowIfNull(table);
        if (!double.IsFinite(maxAbsTotalCorrectionMm) || maxAbsTotalCorrectionMm <= 0.0 || !double.IsFinite(maxAllowedTiltMm) || maxAllowedTiltMm < 0.0) return new(CorrectionOutcome.InvalidMeasurement, null, "INVALID_SAFETY_BOUND");
        if (profileKind == MachineProfileKind.SingleY) return new(CorrectionOutcome.DualSideRequiresDualProfile, null, "DUAL_SIDE_REQUIRES_DUAL_PROFILE");
        if (profileKind != MachineProfileKind.DualY1Y2) return new(CorrectionOutcome.InvalidMeasurement, null, "INVALID_MACHINE_PROFILE");
        if (!string.Equals(leftObs.MeasuredLocation, MeasuredLocations.LeftY1, StringComparison.Ordinal) || !string.Equals(rightObs.MeasuredLocation, MeasuredLocations.RightY2, StringComparison.Ordinal)
            || string.Equals(leftObs.ObservationId, rightObs.ObservationId, StringComparison.Ordinal) || !string.Equals(leftObs.PartId, rightObs.PartId, StringComparison.Ordinal)
            || !string.Equals(leftObs.BendId, rightObs.BendId, StringComparison.Ordinal) || leftObs.TargetUnloadedAngleDeg != rightObs.TargetUnloadedAngleDeg || leftObs.NominalDepthMm != rightObs.NominalDepthMm)
            return new(CorrectionOutcome.InvalidMeasurement, null, "INVALID_DUAL_OBSERVATION_PAIR");
        if (currentInputRevision < 1 || leftObs.InputRevision != currentInputRevision || rightObs.InputRevision != currentInputRevision
            || leftObs.DatasetRevision != table.Key.DatasetRevision || rightObs.DatasetRevision != table.Key.DatasetRevision)
            return new(CorrectionOutcome.StaleRevision, null, "STALE_OBSERVATION_REVISION");

        var (oL, dTarget, dLeft) = EvalInversePair(table, leftObs.TargetUnloadedAngleDeg, leftObs.MeasuredUnloadedAngleDeg);
        var (oR, _, dRight) = EvalInversePair(table, rightObs.TargetUnloadedAngleDeg, rightObs.MeasuredUnloadedAngleDeg);
        if (oL != CorrectionOutcome.Ok) return new(oL, null, "INVERSE_LEFT_FAILED");
        if (oR != CorrectionOutcome.Ok) return new(oR, null, "INVERSE_RIGHT_FAILED");

        double rawL = leftObs.ObservedAppliedDepthMm + (dTarget - dLeft), rawR = rightObs.ObservedAppliedDepthMm + (dTarget - dRight);
        if (!double.IsFinite(rawL) || !double.IsFinite(rawR)) return new(CorrectionOutcome.InvalidMeasurement, null, "CORRECTION_NUMERIC_OVERFLOW");
        if (!TryClampTableDomain(rawL, table, out double candL) || !TryClampTableDomain(rawR, table, out double candR)) return new(CorrectionOutcome.OutOfDomain, null, "CANDIDATE_DEPTH_OUT_OF_DOMAIN");

        double totalL = candL - leftObs.NominalDepthMm, totalR = candR - rightObs.NominalDepthMm, tilt = Math.Abs(candL - candR);
        if (!double.IsFinite(totalL) || !double.IsFinite(totalR) || !double.IsFinite(tilt)) return new(CorrectionOutcome.InvalidMeasurement, null, "CORRECTION_NUMERIC_OVERFLOW");
        if (Math.Abs(totalL) > maxAbsTotalCorrectionMm || Math.Abs(totalR) > maxAbsTotalCorrectionMm || tilt > maxAllowedTiltMm) return new(CorrectionOutcome.ExceedsSafetyBound, null, "EXCEEDS_SAFETY_OR_TILT_BOUND");

        string[] ids = [leftObs.ObservationId, rightObs.ObservationId];
        string digest = ComputeDigest("DUAL", [leftObs, rightObs], leftObs.PartId, leftObs.BendId, leftObs.InputRevision, leftObs.DatasetRevision, 0.0, leftObs.NominalDepthMm, 0.0, 0.0, totalL, totalR);
        return new(CorrectionOutcome.Ok, new(ids, leftObs.PartId, leftObs.BendId, leftObs.InputRevision, leftObs.DatasetRevision, 0.0, leftObs.NominalDepthMm, 0.0, 0.0, totalL, totalR, digest, leftObs.TargetUnloadedAngleDeg, leftObs.MeasuredUnloadedAngleDeg, MeasuredLocations.DualY1Y2));
    }

    public static BendSnapshot ResetCorrection(BendSnapshot bend)
    {
        ArgumentNullException.ThrowIfNull(bend);
        return bend with { AngleCorrectionDeg = 0.0, DepthCorrectionMm = 0.0, Y1IndepCorrMm = null, Y2IndepCorrMm = null, Calculation = bend.Calculation is null ? null : bend.Calculation with { Status = CalculationStatus.Stale } };
    }

    public static (CorrectionOutcome Outcome, BendSnapshot? UpdatedTargetBend) CopyCorrectionToTarget(
        BendSnapshot sourceBend, BendSnapshot targetBend, MonotoneCalibrationTable targetTable)
    {
        ArgumentNullException.ThrowIfNull(sourceBend); ArgumentNullException.ThrowIfNull(targetBend); ArgumentNullException.ThrowIfNull(targetTable);
        if (string.Equals(sourceBend.BendId, targetBend.BendId, StringComparison.Ordinal) || sourceBend.Y1IndepCorrMm.HasValue || sourceBend.Y2IndepCorrMm.HasValue)
            return (CorrectionOutcome.InvalidMeasurement, null);
        var invNominal = targetTable.InverseDepth(targetBend.TargetAngleDeg);
        if (invNominal.Outcome == TableEvalOutcome.InvalidInput) return (CorrectionOutcome.InvalidMeasurement, null);
        if (invNominal.Outcome != TableEvalOutcome.Ok || !invNominal.Value.HasValue) return (CorrectionOutcome.OutOfDomain, null);

        double nominal = invNominal.Value.Value;
        if (!TryClampTableDomain(nominal + sourceBend.DepthCorrectionMm, targetTable, out double clampedCand)) return (CorrectionOutcome.OutOfDomain, null);
        double clampedCorr = clampedCand - nominal;
        if (nominal + clampedCorr < targetTable.MinDepthMm) clampedCorr = Math.BitIncrement(clampedCorr);
        if (nominal + clampedCorr > targetTable.MaxDepthMm) clampedCorr = Math.BitDecrement(clampedCorr);
        double verifiedEff = nominal + clampedCorr;
        if (!double.IsFinite(clampedCorr) || !double.IsFinite(verifiedEff) || verifiedEff <= 0.0 || verifiedEff < targetTable.MinDepthMm || verifiedEff > targetTable.MaxDepthMm)
            return (CorrectionOutcome.OutOfDomain, null);

        return (CorrectionOutcome.Ok, targetBend with { AngleCorrectionDeg = sourceBend.AngleCorrectionDeg, DepthCorrectionMm = clampedCorr, Y1IndepCorrMm = null, Y2IndepCorrMm = null, ConsumedObservationId = $"COPIED_FROM:{sourceBend.BendId}", Calculation = targetBend.Calculation is null ? null : targetBend.Calculation with { Status = CalculationStatus.Stale } });
    }

    public static CorrectionOutcome ProposeThicknessCorrection(double measuredThicknessMm) => CorrectionOutcome.ThicknessCorrectionLocked;

    private static (CorrectionOutcome Outcome, double TargetD, double MeasuredD) EvalInversePair(MonotoneCalibrationTable table, double targetAngle, double measuredAngle)
    {
        var it = table.InverseDepth(targetAngle); var im = table.InverseDepth(measuredAngle);
        if (it.Outcome == TableEvalOutcome.InvalidInput || im.Outcome == TableEvalOutcome.InvalidInput) return (CorrectionOutcome.InvalidMeasurement, 0.0, 0.0);
        return it.Outcome == TableEvalOutcome.Ok && im.Outcome == TableEvalOutcome.Ok && it.Value.HasValue && im.Value.HasValue ? (CorrectionOutcome.Ok, it.Value.Value, im.Value.Value) : (CorrectionOutcome.OutOfDomain, 0.0, 0.0);
    }

    private static bool TryClampTableDomain(double d, MonotoneCalibrationTable t, out double clamped)
    {
        if (!double.IsFinite(d) || d < t.MinDepthMm - DomainBoundaryEpsMm || d > t.MaxDepthMm + DomainBoundaryEpsMm) { clamped = 0.0; return false; }
        clamped = Math.Clamp(d, t.MinDepthMm, t.MaxDepthMm);
        if (clamped <= 0.0) { clamped = 0.0; return false; }
        return true;
    }

    private static string ComputeDigest(string mode, ReadOnlySpan<AngleObservation> observations, string partId, string bendId, long inRev, long dsRev, double deltaD, double candD, double totalCorr, double angleErr, double? y1, double? y2)
    {
        static double Z(double v) => v == 0.0 ? 0.0 : v;
        var ic = CultureInfo.InvariantCulture;
        int cap = 192 + mode.Length + partId.Length + bendId.Length;
        for (int i = 0; i < observations.Length; i++) cap += 128 + observations[i].ObservationId.Length + observations[i].MeasuredLocation.Length;
        Span<char> cbuf = cap <= 1024 ? stackalloc char[1024] : new char[cap];
        cbuf.TryWrite(ic, $"{mode.Length}:{mode}|{partId.Length}:{partId}|{bendId.Length}:{bendId}|{inRev}|{dsRev}|{observations.Length}", out int pos);
        for (int i = 0; i < observations.Length; i++)
        {
            var o = observations[i];
            cbuf[pos..].TryWrite(ic, $"|{o.ObservationId.Length}:{o.ObservationId}|{o.MeasuredLocation.Length}:{o.MeasuredLocation}|{Z(o.TargetUnloadedAngleDeg):R}|{Z(o.MeasuredUnloadedAngleDeg):R}|{Z(o.ObservedAppliedDepthMm):R}|{Z(o.NominalDepthMm):R}", out int w);
            pos += w;
        }
        cbuf[pos..].TryWrite(ic, $"|{Z(deltaD):R}|{Z(candD):R}|{Z(totalCorr):R}|{Z(angleErr):R}|", out int wTail); pos += wTail;
        if (y1.HasValue) { cbuf[pos..].TryWrite(ic, $"{Z(y1.Value):R}|", out int wy1); pos += wy1; } else { "null|".CopyTo(cbuf[pos..]); pos += 5; }
        if (y2.HasValue) { cbuf[pos..].TryWrite(ic, $"{Z(y2.Value):R}", out int wy2); pos += wy2; } else { "null".CopyTo(cbuf[pos..]); pos += 4; }
        int maxBytes = Encoding.UTF8.GetMaxByteCount(pos);
        Span<byte> utf8 = maxBytes <= 1536 ? stackalloc byte[1536] : new byte[maxBytes];
        Span<byte> hash = stackalloc byte[32];
        SHA256.HashData(utf8[..Encoding.UTF8.GetBytes(cbuf[..pos], utf8)], hash);
        return "sha256:" + Convert.ToHexStringLower(hash);
    }

    public sealed class ObservationLedger(int maxCapacity = 100_000)
    {
        private sealed record LedgerEntry(IReadOnlyList<string> ObservationIds, string RequestDigest, BendSnapshot UpdatedBend, AngleCorrectionDto AppliedDto);
        private readonly object _sync = new();
        private readonly int _maxCapacity = maxCapacity >= 2 ? maxCapacity : throw new DomainException("INVALID_LEDGER_CAPACITY", "Max capacity must be >= 2.");
        private readonly Dictionary<string, LedgerEntry> _consumed = new(StringComparer.Ordinal);
        private readonly Queue<LedgerEntry> _fifo = new();

        public (CorrectionOutcome Outcome, BendSnapshot? UpdatedBend, AngleCorrectionDto? AppliedDto) ApplyAtomic(
            CorrectionPreview preview, BendSnapshot currentBend, long currentInputRevision, long currentDatasetRevision, int bendIndex = 1)
        {
            ArgumentNullException.ThrowIfNull(preview); ArgumentNullException.ThrowIfNull(currentBend);
            lock (_sync)
            {
                LedgerEntry? first = null; bool anyFound = false, allSame = true;
                for (int i = 0; i < preview.ObservationIds.Count; i++)
                    if (_consumed.TryGetValue(preview.ObservationIds[i], out var e)) { anyFound = true; first ??= e; if (!ReferenceEquals(first, e)) allSame = false; } else allSame = false;
                if (anyFound)
                    return allSame && first is not null && first.ObservationIds.SequenceEqual(preview.ObservationIds, StringComparer.Ordinal) && string.Equals(first.RequestDigest, preview.RequestDigest, StringComparison.Ordinal)
                        ? (CorrectionOutcome.IdempotentReplay, first.UpdatedBend, first.AppliedDto) : (CorrectionOutcome.ObservationAlreadyConsumed, null, null);
                if (currentInputRevision < 1 || currentDatasetRevision < 1 || currentInputRevision != preview.InputRevision || currentDatasetRevision != preview.DatasetRevision || !string.Equals(currentBend.BendId, preview.BendId, StringComparison.Ordinal))
                    return (CorrectionOutcome.StaleRevision, null, null);
                if (bendIndex < 1 || preview.ObservationIds.Count > _maxCapacity) return (CorrectionOutcome.InvalidMeasurement, null, null);

                while (preview.ObservationIds.Count > _maxCapacity - _consumed.Count && _fifo.Count > 0)
                {
                    var evicted = _fifo.Dequeue();
                    for (int i = 0; i < evicted.ObservationIds.Count; i++) _consumed.Remove(evicted.ObservationIds[i]);
                }

                string joinedIds = preview.ObservationIds.Count == 1 ? preview.ObservationIds[0] : string.Join("+", preview.ObservationIds);
                var updated = currentBend with { DepthCorrectionMm = preview.ReplacementTotalCorrectionMm, AngleCorrectionDeg = preview.AngleErrorDeg, Y1IndepCorrMm = preview.Y1IndepCorrMm, Y2IndepCorrMm = preview.Y2IndepCorrMm, ConsumedObservationId = joinedIds, Calculation = currentBend.Calculation is null ? null : currentBend.Calculation with { Status = CalculationStatus.Stale } };
                var dto = new AngleCorrectionDto(preview.PartId, bendIndex, joinedIds, preview.TargetUnloadedAngleDeg, preview.MeasuredUnloadedAngleDeg, preview.MeasuredLocation, preview.DeltaDepthMm, preview.ReplacementTotalCorrectionMm);
                var entry = new LedgerEntry(preview.ObservationIds, preview.RequestDigest, updated, dto);
                for (int i = 0; i < preview.ObservationIds.Count; i++) _consumed[preview.ObservationIds[i]] = entry;
                _fifo.Enqueue(entry);
                return (CorrectionOutcome.Ok, updated, dto);
            }
        }
    }
}

using System.Collections.ObjectModel;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

public sealed record DatumMappingResult(double? TargetYLeftMm, double? TargetYRightMm, IReadOnlyList<string> Diagnostics)
{
    public IReadOnlyList<string> Diagnostics { get; init => field = Snapshot(value); } = Snapshot(Diagnostics);

    public bool Equals(DatumMappingResult? other)
        => other is not null && TargetYLeftMm == other.TargetYLeftMm && TargetYRightMm == other.TargetYRightMm
        && Diagnostics.SequenceEqual(other.Diagnostics, StringComparer.Ordinal);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(TargetYLeftMm); h.Add(TargetYRightMm); h.Add(Diagnostics.Count);
        for (int i = 0; i < Diagnostics.Count; i++) h.Add(Diagnostics[i], StringComparer.Ordinal);
        return h.ToHashCode();
    }

    private static IReadOnlyList<string> Snapshot(IReadOnlyList<string>? items)
    {
        ArgumentNullException.ThrowIfNull(items);
        return items.Count == 0 ? ReadOnlyCollection<string>.Empty : Array.AsReadOnly(items.ToArray());
    }
}

public static class DatumAxisMapper
{
    public static DatumMappingResult MapDepthToMachineY(double depthMm, MachineProfileState profile)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (!double.IsFinite(depthMm) || depthMm < 0.0)
            throw new DomainException("INVALID_DEPTH_FOR_DATUM", "Penetration depth must be finite and >= 0.");

        var diagnostics = new List<string>(2);
        double? yLeft = EvalSide(depthMm, profile.LeftDatum, "DATUM_LEFT_MISSING", "DATUM_LEFT_OVERFLOW", diagnostics);
        double? yRight = profile.Kind == MachineProfileKind.DualY1Y2
            ? EvalSide(depthMm, profile.RightDatum, "DATUM_RIGHT_MISSING", "DATUM_RIGHT_OVERFLOW", diagnostics)
            : null;
        return new DatumMappingResult(yLeft, yRight, diagnostics);
    }

    private static double? EvalSide(double depthMm, AxisDatum? datum, string missingCode, string overflowCode, List<string> diagnostics)
    {
        if (datum is null) { diagnostics.Add(missingCode); return null; }
        double candidate = datum.Y0Mm + datum.Sign * (depthMm - datum.D0Mm);
        if (double.IsFinite(candidate)) return candidate;
        diagnostics.Add(overflowCode);
        return null;
    }
}

public sealed record BendCalculationRequest(
    string PartId, string BendId, long InputRevision, MachineProfileState? Profile,
    MaterialSnapshot? Material, string? MaterialLot, double? ThicknessMm,
    PunchSnapshot? Punch, DieSnapshot? Die, double? TargetAngleDeg, double? BendLengthMm,
    double AppliedDepthOffsetMm = 0.0, bool IsEccentricOrSegmented = false,
    CalibrationDatasetKind RequiredDatasetKind = CalibrationDatasetKind.Demo, long? DatasetRevision = null,
    long? CurrentInputRevision = null, long? CurrentProfileRevision = null)
{
    public string PartId { get; init => field = RequireText(value, nameof(PartId)); } = RequireText(PartId, nameof(PartId));
    public string BendId { get; init => field = RequireText(value, nameof(BendId)); } = RequireText(BendId, nameof(BendId));
    public long InputRevision { get; init => field = value >= 1 ? value : throw new DomainException("INVALID_CALCULATION_REQUEST", "InputRevision must be >= 1."); }
        = InputRevision >= 1 ? InputRevision : throw new DomainException("INVALID_CALCULATION_REQUEST", "InputRevision must be >= 1.");
    public CalibrationDatasetKind RequiredDatasetKind { get; init => field = CalibrationKey.RequireValidKind(value); } = CalibrationKey.RequireValidKind(RequiredDatasetKind);

    private static string RequireText(string? v, string name)
        => string.IsNullOrWhiteSpace(v) ? throw new DomainException("INVALID_CALCULATION_REQUEST", $"{name} is required.") : v;
}

public sealed class BendCalculationEngine(ICalibrationCatalog catalog)
{
    private readonly ICalibrationCatalog _catalog = catalog ?? throw new ArgumentNullException(nameof(catalog));

    public BendCalculationDto Calculate(BendCalculationRequest request)
    {
        ArgumentNullException.ThrowIfNull(request);

        var forceAdvisory = AirBendingForceEstimator.Estimate(
            request.Material?.NominalUtsMpa, request.BendLengthMm, request.ThicknessMm,
            request.Die is { GeometryUsable: true } usableDie ? usableDie.VOpeningMm : null,
            request.Profile?.MaxForceTon, request.Punch?.MaxLoadTonPerMeter,
            request.Die?.MaxLoadTonPerMeter, request.IsEccentricOrSegmented);

        if ((request.CurrentInputRevision.HasValue && request.CurrentInputRevision.Value != request.InputRevision)
            || (request.CurrentProfileRevision.HasValue && request.Profile is not null && request.CurrentProfileRevision.Value != request.Profile.ProfileRevision))
            return Fail(CalculationStatus.Stale, forceAdvisory, ["STALE_REVISION_MISMATCH"]);

        var missing = new List<string>(8);
        if (request.Profile is null) missing.Add("MISSING_PROFILE");
        if (request.Material is null) missing.Add("MISSING_MATERIAL");
        if (string.IsNullOrWhiteSpace(request.MaterialLot)) missing.Add("MISSING_MATERIAL_LOT");
        if (!request.ThicknessMm.HasValue) missing.Add("MISSING_THICKNESS");
        if (request.Punch is null) missing.Add("MISSING_PUNCH");
        if (request.Die is null) missing.Add("MISSING_DIE");
        if (!request.TargetAngleDeg.HasValue) missing.Add("MISSING_TARGET_ANGLE");
        if (!request.BendLengthMm.HasValue) missing.Add("MISSING_BEND_LENGTH");
        if (missing.Count > 0) return Fail(CalculationStatus.NeedsData, forceAdvisory, missing);

        var profile = request.Profile!; var material = request.Material!; var lot = request.MaterialLot!;
        var punch = request.Punch!; var die = request.Die!;
        double thickness = request.ThicknessMm!.Value, targetAngle = request.TargetAngleDeg!.Value, bendLength = request.BendLengthMm!.Value;

        var invalid = new List<string>(6);
        if (!punch.GeometryUsable || !die.GeometryUsable) invalid.Add("TOOL_GEOMETRY_NOT_USABLE");
        if (!double.IsFinite(thickness) || Math.Round(thickness, 6, MidpointRounding.AwayFromZero) <= 0.0) invalid.Add("INVALID_THICKNESS");
        if (!double.IsFinite(bendLength) || bendLength <= 0.0) invalid.Add("INVALID_BEND_LENGTH");
        if (!double.IsFinite(targetAngle) || targetAngle <= 0.0 || targetAngle >= 180.0) invalid.Add("INVALID_TARGET_ANGLE");
        if (!double.IsFinite(request.AppliedDepthOffsetMm)) invalid.Add("INVALID_DEPTH_OFFSET");
        long datasetRev = request.DatasetRevision ?? material.Revision;
        if (datasetRev < 1) invalid.Add("INVALID_DATASET_REVISION");
        if (invalid.Count > 0) return Fail(CalculationStatus.Invalid, forceAdvisory, invalid);

        string expectedKind = request.RequiredDatasetKind == CalibrationDatasetKind.PhysicalVerified ? "PHYSICAL_VERIFIED" : "DEMO";
        if (!string.Equals(material.DatasetKind, expectedKind, StringComparison.Ordinal))
            return Fail(CalculationStatus.NeedsCalibration, forceAdvisory, ["DATASET_KIND_MISMATCH"]);

        var key = new CalibrationKey(profile.MachineId, material.MaterialId, lot, thickness, die.DieId, punch.PunchId, datasetRev, request.RequiredDatasetKind);
        var table = _catalog.Find(key);
        if (table is null) return Fail(CalculationStatus.NeedsCalibration, forceAdvisory, ["CALIBRATION_DATASET_NOT_FOUND"]);

        var inv = table.InverseDepth(targetAngle);
        if (inv.Outcome == TableEvalOutcome.InvalidInput) return Fail(CalculationStatus.Invalid, forceAdvisory, [inv.DiagnosticCode ?? "INVALID_TARGET_ANGLE"]);
        if (inv.Outcome != TableEvalOutcome.Ok || !inv.Value.HasValue) return Fail(CalculationStatus.OutOfDomain, forceAdvisory, [inv.DiagnosticCode ?? "ANGLE_OUT_OF_DOMAIN"]);

        double effectiveDepth = inv.Value.Value + request.AppliedDepthOffsetMm;
        if (!double.IsFinite(effectiveDepth) || effectiveDepth <= 0.0 || effectiveDepth < table.MinDepthMm || effectiveDepth > table.MaxDepthMm)
            return Fail(CalculationStatus.OutOfDomain, forceAdvisory, ["EFFECTIVE_DEPTH_OUT_OF_DOMAIN"]);

        var fwd = table.ForwardAngle(effectiveDepth);
        if (fwd.Outcome != TableEvalOutcome.Ok || !fwd.Value.HasValue)
            return Fail(CalculationStatus.OutOfDomain, forceAdvisory, [fwd.DiagnosticCode ?? "EFFECTIVE_DEPTH_OUT_OF_DOMAIN"]);

        var datum = DatumAxisMapper.MapDepthToMachineY(effectiveDepth, profile);
        return new BendCalculationDto(CalculationStatus.CalculatedSim, fwd.Value.Value, effectiveDepth, datum.TargetYLeftMm, datum.TargetYRightMm, null, forceAdvisory, datum.Diagnostics);
    }

    private static BendCalculationDto Fail(CalculationStatus status, ForceAdvisoryDto advisory, IReadOnlyList<string> diagnostics)
        => new(status, null, null, null, null, null, advisory, diagnostics);
}

using Pressbrake.Contracts.Dto;

namespace Pressbrake.Calculation;

public static class AirBendingForceEstimator
{
    public const double StandardAirBendFactorK = 1.33;
    public const double GravityNPerKgf = 9.80665;
    public const string UtStrengthDefinition = "UTS_TENSILE_NOMINAL";

    public static ForceAdvisoryDto Estimate(
        double? nominalUtsMpa, double? bendLengthMm, double? thicknessMm, double? dieVOpeningMm,
        double? machineLimitTon, double? punchMaxLoadTonPerM, double? dieMaxLoadTonPerM,
        bool isEccentricOrSegmented = false)
    {
        double? safeMachineLimit = IsValidPositive(machineLimitTon) ? machineLimitTon : null;
        double? safeToolLimit = IsValidPositive(punchMaxLoadTonPerM) && IsValidPositive(dieMaxLoadTonPerM)
            ? Math.Min(punchMaxLoadTonPerM!.Value, dieMaxLoadTonPerM!.Value) : null;

        if (!nominalUtsMpa.HasValue || !bendLengthMm.HasValue || !thicknessMm.HasValue || !dieVOpeningMm.HasValue)
            return NullForce(safeMachineLimit, safeToolLimit, "FORCE_MISSING_INPUT");

        if (IsInvalidProvided(nominalUtsMpa) || IsInvalidProvided(bendLengthMm) || IsInvalidProvided(thicknessMm)
            || IsInvalidProvided(dieVOpeningMm) || IsInvalidProvided(machineLimitTon)
            || IsInvalidProvided(punchMaxLoadTonPerM) || IsInvalidProvided(dieMaxLoadTonPerM))
            return NullForce(safeMachineLimit, safeToolLimit, "FORCE_INVALID_INPUT");

        double sigma = nominalUtsMpa.Value, lengthMm = bendLengthMm.Value, tMm = thicknessMm.Value, vMm = dieVOpeningMm.Value;
        double tSq = tMm * tMm;
        double qNPerMm = (StandardAirBendFactorK * sigma / vMm) * tSq;
        double forceN = qNPerMm * lengthMm;
        double forceKn = forceN / 1000.0;
        double forceTon = forceKn / GravityNPerKgf;
        double qTonPerM = qNPerMm / GravityNPerKgf;
        double vRatio = vMm / tMm;

        if (!double.IsFinite(tSq) || !double.IsFinite(qNPerMm) || !double.IsFinite(forceN)
            || !double.IsFinite(forceKn) || !double.IsFinite(forceTon) || !double.IsFinite(qTonPerM) || !double.IsFinite(vRatio)
            || tSq <= 0.0 || qNPerMm <= 0.0 || forceN <= 0.0 || forceTon <= 0.0 || qTonPerM <= 0.0 || vRatio <= 0.0)
            return NullForce(safeMachineLimit, safeToolLimit, "FORCE_NUMERIC_OVERFLOW");

        var warnings = new List<string>(5);
        if (vRatio < 6.0 || vRatio > 12.0) warnings.Add("FORCE_DOMAIN_WARNING");
        if (isEccentricOrSegmented) warnings.Add("FORCE_ECCENTRIC_OR_SEGMENTED_WARNING");
        if (safeMachineLimit.HasValue && forceTon > safeMachineLimit.Value) warnings.Add("FORCE_EXCEEDS_MACHINE_LIMIT");
        if ((punchMaxLoadTonPerM.HasValue && qTonPerM > punchMaxLoadTonPerM.Value)
            || (dieMaxLoadTonPerM.HasValue && qTonPerM > dieMaxLoadTonPerM.Value))
            warnings.Add("FORCE_EXCEEDS_TOOL_LIMIT");
        if (!safeToolLimit.HasValue) warnings.Add("TOOL_LIMIT_UNKNOWN");

        return new ForceAdvisoryDto(
            UtStrengthDefinition, forceN, qNPerMm, forceTon, qTonPerM,
            safeMachineLimit, safeToolLimit, ForceAdvisoryDto.RequiredBadge, warnings);
    }

    private static ForceAdvisoryDto NullForce(double? machineLimit, double? toolLimit, string warning)
        => new(UtStrengthDefinition, null, null, null, null, machineLimit, toolLimit, ForceAdvisoryDto.RequiredBadge, [warning]);

    private static bool IsValidPositive(double? v) => v.HasValue && double.IsFinite(v.Value) && v.Value > 0.0;
    private static bool IsInvalidProvided(double? v) => v.HasValue && (!double.IsFinite(v.Value) || v.Value <= 0.0);
}

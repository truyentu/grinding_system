namespace Pressbrake.Calculation;

/// <summary>
/// Pure .NET 10 Owner IP sheet-metal unfolding &amp; bend compensation math (<c>kb/02</c>):
/// DIN 6935 clamped neutral factor (<c>K_ISO ∈ [0.25, 0.50]</c>), continuous 180° Hem
/// <c>BA_hem / BD_hem</c> without <c>tan(90°)</c> singularity, and exact <c>BD ↔ K</c> inversion.
/// </summary>
public static class BendCompensationMath
{
    public sealed record BendCompensationResult(
        double IncludedAngleBetaDeg,
        double DeflectionAngleThetaDeg,
        double EffectiveKFactor,
        double BendAllowanceMm,
        double OutsideSetbackMm,
        double BendDeductionMm,
        double Din6935LengthCorrectionMm,
        bool IsHem);

    /// <summary>
    /// DIN 6935 neutral layer factor clamped smoothly to <c>K_ISO ∈ [0.25, 0.50]</c>.
    /// At <c>R_i = 0</c> returns continuous lower limit <c>0.25</c> (<c>k_DIN = 0.50</c>).
    /// </summary>
    public static double Din6935KIso(double innerRadiusMm, double thicknessMm)
    {
        if (!double.IsFinite(thicknessMm) || thicknessMm <= 0.0)
            throw new ArgumentOutOfRangeException(nameof(thicknessMm), "Thickness must be positive.");
        double ratio = Math.Max(0.0, double.IsFinite(innerRadiusMm) ? innerRadiusMm : 0.0) / thicknessMm;
        if (ratio <= 0.0) return 0.25;
        double kDin = Math.Clamp(0.65 + 0.5 * Math.Log10(ratio), 0.50, 1.00);
        return 0.5 * kDin;
    }

    /// <summary>
    /// Continuous 180° hem compensation (<c>g_hem >= 0</c>, <c>R_i = g_hem / 2</c>, <c>R_o = t + g_hem / 2</c>).
    /// Smooth as <c>g_hem → 0+</c>; never evaluates <c>tan(90°)</c>.
    /// </summary>
    public static (double BaMm, double OssbMm, double BdMm) ComputeHemCompensation(
        double thicknessMm, double gapMm = 0.0, double kHem = 0.38)
    {
        if (!double.IsFinite(thicknessMm) || thicknessMm <= 0.0)
            throw new ArgumentOutOfRangeException(nameof(thicknessMm));
        double g = Math.Max(0.0, double.IsFinite(gapMm) ? gapMm : 0.0);
        double k = Math.Clamp(double.IsFinite(kHem) ? kHem : 0.38, 0.25, 0.50);
        double rIn = 0.5 * g;
        double rOut = thicknessMm + rIn;
        double ba = Math.PI * (rIn + k * thicknessMm);
        double bd = 2.0 * rOut - ba;
        return (ba, rOut, bd);
    }

    /// <summary>Canonical ISO bend compensation for included interior angle <c>β ∈ [0°, 180°)</c>.</summary>
    public static BendCompensationResult ComputeIsoBend(
        double innerRadiusMm, double thicknessMm, double includedAngleBetaDeg,
        double? kIsoOverride = null, double hemGapMm = 0.0)
    {
        double beta = Math.Clamp(includedAngleBetaDeg, 0.0, 179.9);
        double thetaDeg = 180.0 - beta;
        double rIn = Math.Max(0.0, innerRadiusMm);
        double kEff = kIsoOverride is double ko && double.IsFinite(ko)
            ? Math.Clamp(ko, 0.20, 0.50)
            : Din6935KIso(rIn, thicknessMm);

        if (thetaDeg > 175.0)
        {
            double kHem = Math.Clamp(kEff, 0.25, 0.50);
            var (baH, ossbH, bdH) = ComputeHemCompensation(thicknessMm, hemGapMm, kHem);
            return new(beta, thetaDeg, kHem, baH, ossbH, bdH, -bdH, true);
        }

        double thetaRad = thetaDeg * (Math.PI / 180.0);
        double ba = thetaRad * (rIn + kEff * thicknessMm);
        double ossb = (rIn + thicknessMm) * Math.Tan(0.5 * thetaRad);
        double bd = 2.0 * ossb - ba;
        return new(beta, thetaDeg, kEff, ba, ossb, bd, -bd, false);
    }

    /// <summary>Invert shop Bend Deduction (<c>BD &gt; 0</c>) back to effective ISO K-factor.</summary>
    public static double KFactorFromBendDeduction(
        double innerRadiusMm, double thicknessMm, double bendDeductionMm, double includedAngleBetaDeg)
    {
        double thetaRad = (180.0 - Math.Clamp(includedAngleBetaDeg, 5.0, 179.0)) * (Math.PI / 180.0);
        double ossb = (Math.Max(0.0, innerRadiusMm) + thicknessMm) * Math.Tan(0.5 * thetaRad);
        double ba = 2.0 * ossb - bendDeductionMm;
        return (ba / thetaRad - Math.Max(0.0, innerRadiusMm)) / thicknessMm;
    }
}

using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Pure .NET 10 industrial tooling physics &amp; envelope rules (<c>kb/08 §2.1–2.4</c>, <c>T08-1..T08-4</c>):
/// Amada-Promecam <c>TipOffsetX</c> flip compensation, <c>Common Shut-Height</c> with <c>Die Riser</c>,
/// reground <c>MeasuredHeightMm</c> wear offset, <c>HOLDER</c> / <c>Multi-V</c> / <c>Narrow T-Die</c>
/// envelopes, <c>Offset Z / Spring Hem</c> tonnage multipliers, and <c>Rolla-V</c> minimum outside flange.
/// </summary>
public static class ToolingPhysicsRules
{
    public const double CommonShutHeightToleranceMm = 0.5;
    public const double MaxSafeRegroundWearMm = 3.0;

    /// <summary>T08-1: Tip X position relative to clamp centerline (<c>+e_x</c> normal, <c>-e_x</c> reversed).</summary>
    public static double ComputeTipXPositionMm(double tipOffsetXMm, bool punchFlipped)
        => punchFlipped ? -tipOffsetXMm : tipOffsetXMm;

    /// <summary>T08-1: Relative shift <c>ΔX_flip = -2 * TipOffsetXMm</c> when reversing an eccentric punch.</summary>
    public static double ComputeTipFlipDeltaXMm(double tipOffsetXMm, bool punchFlipped)
        => punchFlipped ? -2.0 * tipOffsetXMm : 0.0;

    /// <summary>T08-1: Backgauge X command compensated for punch reversal (<c>X_cmd = X_flange + ΔX_flip</c>).</summary>
    public static double CompensateBackgaugeXForTipFlip(double xFlangeMm, double tipOffsetXMm, bool punchFlipped)
        => Math.Round(xFlangeMm + ComputeTipFlipDeltaXMm(tipOffsetXMm, punchFlipped), 4);

    /// <summary>T08-1: Apply eccentric punch flip shift (<c>ΔX_flip = -2 * TipOffsetX</c>) to a CPF backgauge pose.</summary>
    public static BackgaugeCpfPoseDto ApplyTipFlipToPose(
        BackgaugeCpfPoseDto pose, ToolCatalogEntryDto? punch, bool punchFlipped)
    {
        double tipOff = punch?.Extended?.TipOffsetXMm ?? 0.0;
        if (!punchFlipped || Math.Abs(tipOff) <= 1e-6) return pose;
        return pose with
        {
            X1Mm = Math.Max(5.0, CompensateBackgaugeXForTipFlip(pose.X1Mm, tipOff, true)),
            X2Mm = Math.Max(5.0, CompensateBackgaugeXForTipFlip(pose.X2Mm, tipOff, true)),
        };
    }

    /// <summary>Check clamping tang standard compatibility (<c>AMADA_PROMECAM 13mm</c> vs <c>WILA_NEW_STANDARD 20mm</c>).</summary>
    public static bool IsHolderClampingCompatible(ToolCatalogEntryDto? punch, ToolHolderSpecDto? holder)
    {
        if (punch?.Extended is null || holder is null) return true;
        if (string.IsNullOrWhiteSpace(punch.Extended.ClampingStandard) || string.IsNullOrWhiteSpace(holder.ClampingStandard)) return true;
        return string.Equals(punch.Extended.ClampingStandard.Trim(), holder.ClampingStandard.Trim(), StringComparison.OrdinalIgnoreCase);
    }

    /// <summary>T08-2: Geometric Common Shut-Height <c>H_shut = H_punch + H_holder + H_die + H_riser</c>.</summary>
    public static double ComputeCommonShutHeightMm(
        double punchNominalHeightMm, double holderHeightMm, double dieNominalHeightMm, double riserHeightMm)
        => Math.Round(punchNominalHeightMm + holderHeightMm + dieNominalHeightMm + riserHeightMm, 4);

    public static bool AreShutHeightsCompatible(double shutHeightAMm, double shutHeightBMm, double tolMm = CommonShutHeightToleranceMm)
        => Math.Abs(shutHeightAMm - shutHeightBMm) <= tolMm + 1e-9;

    /// <summary>
    /// T08-2: Reground tool wear offset <c>ΔH_wear = (H_p,nom - H_p,meas) + (H_d,nom - H_d,meas)</c>.
    /// Positive <c>ΔH_wear</c> requires deeper ram penetration (<c>d_Y,eff = d_Y,nom + ΔH_wear</c>).
    /// </summary>
    public static double ComputeRegroundWearDeltaYMm(
        ToolCatalogEntryDto? punch, ToolCatalogEntryDto? die, out bool exceedsSafeWearLimit)
    {
        double pWear = punch?.Extended is { } pe ? Math.Max(0.0, pe.NominalHeightMm - pe.MeasuredHeightMm) : 0.0;
        double dWear = die?.Extended is { } de ? Math.Max(0.0, de.NominalHeightMm - de.MeasuredHeightMm) : 0.0;
        double total = Math.Round(pWear + dWear, 4);
        exceedsSafeWearLimit = total > MaxSafeRegroundWearMm;
        return total;
    }

    public static double ComputeRegroundWearDeltaYMm(
        double punchNomMm, double punchMeasMm, double dieNomMm, double dieMeasMm, out bool exceedsSafeWearLimit)
    {
        double total = Math.Round(Math.Max(0.0, punchNomMm - punchMeasMm) + Math.Max(0.0, dieNomMm - dieMeasMm), 4);
        exceedsSafeWearLimit = total > MaxSafeRegroundWearMm;
        return total;
    }

    /// <summary>T08-3: Real lower die X span <c>[-W_block/2 - e_groove, +W_block/2 - e_groove]</c>.</summary>
    public static (double XMinMm, double XMaxMm) ComputeDieBodyXSpanMm(ToolCatalogEntryDto? die, double fallbackHalfWidthMm = 32.0)
    {
        if (die is null) return (-fallbackHalfWidthMm, fallbackHalfWidthMm);
        double halfBlock = die.Extended?.MultiVBlockWidthMm is double bw && bw > 0.0
            ? 0.5 * bw
            : Math.Max(6.0, die.BodyHalfWidthMm);
        double grooveOff = die.Extended?.MultiVGrooveOffsetXMm ?? 0.0;
        return (-halfBlock - grooveOff, halfBlock - grooveOff);
    }

    /// <summary>T08-3: Point-in-envelope test for <c>HOLDER</c> front protrusion and real <c>DIE</c> body width.</summary>
    public static string CheckPointAgainstPunchHolderDie(
        double ptXMm, double ptYMm, double punchHeightMm, ToolHolderSpecDto? holder, ToolCatalogEntryDto? die)
    {
        if (holder is not null
            && ptYMm >= punchHeightMm - 1e-6 && ptYMm <= punchHeightMm + holder.HeightMm + 1e-6
            && ptXMm >= -holder.FrontProtrusionXMm - 1e-6 && ptXMm <= holder.RearProtrusionXMm + 1e-6)
        {
            return "COLLISION_HOLDER";
        }
        if (die is not null)
        {
            var (dxMin, dxMax) = ComputeDieBodyXSpanMm(die);
            if (ptYMm <= 0.0 && ptYMm >= -die.WorkingHeightMm && ptXMm >= dxMin - 1e-6 && ptXMm <= dxMax + 1e-6)
                return "COLLISION_DIE";
        }
        return "CLEAR";
    }

    /// <summary>T08-4: Effective tonnage multiplier (<c>4.0×</c> Hem, <c>4.5×</c> Offset Z, <c>0.9×</c> Rolla-V).</summary>
    public static double ResolveEffectiveTonnageMultiplier(ToolCatalogEntryDto? punch, ToolCatalogEntryDto? die)
    {
        double pm = punch?.Extended?.TonnageMultiplier ?? 1.0;
        double dm = die?.Extended?.TonnageMultiplier ?? 1.0;
        if (pm > 1.01 || dm > 1.01) return Math.Max(pm, dm);
        return Math.Min(pm, dm);
    }

    /// <summary>T08-4: Minimum outside flange length (<c>Rolla-V M1=3.0, M2=8.5, M2.5=16.8</c>; V-die <c>0.7 * V</c>).</summary>
    public static double ComputeMinOutsideFlangeMm(ToolCatalogEntryDto? die, double fallbackVMm = 16.0)
    {
        if (die?.Extended?.MinOutsideFlangeMm is double minF && minF > 0.0)
            return minF;
        double v = die?.DieOpeningVMm ?? fallbackVMm;
        return Math.Round(0.7 * Math.Max(4.0, v), 3);
    }

    /// <summary>T08-4: Verify Rolla-V thickness ceiling (M1 ≤ 1.5 mm, M2 ≤ 3.4 mm, M2.5 ≤ 5.0 mm).</summary>
    public static bool IsRollaVThicknessAllowed(ToolCatalogEntryDto? die, double thicknessMm, out double maxThicknessMm)
    {
        maxThicknessMm = 99.0;
        if (die?.Extended is not { ToolCategory: "ROLLA_V" }) return true;
        double minF = die.Extended.MinOutsideFlangeMm ?? 8.5;
        maxThicknessMm = minF <= 4.0 ? 1.5 : (minF <= 10.0 ? 3.4 : 5.0);
        return thicknessMm <= maxThicknessMm + 1e-6;
    }

    /// <summary>Find a Die Riser bridging <c>targetShutHeight - candidateBaseShutHeight</c> within ±0.5 mm.</summary>
    public static DieRiserSpecDto? FindMatchingRiser(
        double targetShutHeightMm, double candidateBaseShutHeightMm, IReadOnlyList<DieRiserSpecDto> risers)
    {
        double needed = targetShutHeightMm - candidateBaseShutHeightMm;
        if (needed <= CommonShutHeightToleranceMm) return null;
        return risers
            .Where(r => Math.Abs(r.HeightMm - needed) <= CommonShutHeightToleranceMm + 1e-6)
            .OrderBy(r => Math.Abs(r.HeightMm - needed))
            .FirstOrDefault();
    }
}

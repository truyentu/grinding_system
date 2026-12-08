using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

/// <summary>Input specification for commercial Air-Bending physics (<c>CNC-U6</c>, <c>kb/06</c>).</summary>
public sealed record AirBendingPhysicsRequest(
    int StepNumber,
    double ThicknessMm,
    double BendLengthMm,
    double TargetAngleBetaDeg,
    double DieOpeningVMm,
    double DieShoulderRadiusMm,
    double DieAngleDeg,
    double PunchTipRadiusMm,
    double PunchAngleDeg,
    MaterialConstitutiveDto Material,
    double ToolMaxLoadKnPerM = 1000.0,
    double MachineMaxTonnageKn = 1000.0,
    MachineProfileState? MachineProfile = null,
    YFeedbackModeKind FeedbackMode = YFeedbackModeKind.WithLinearScale,
    double ComplianceMmPerTon = 0.0,
    double NoScaleMaxCapMm = 1.5,
    bool CrowningEnabled = true,
    double CrowningGainMmPerTonPerM = 0.015,
    double CylinderSpanLcMm = AirBendingBeamAndDeVin.DefaultCylinderSpanLcMm,
    double FlexuralRigidityEiNmm2 = AirBendingBeamAndDeVin.DefaultFlexuralRigidityEiNmm2,
    double ShearRigidityKappaGaN = AirBendingBeamAndDeVin.DefaultTimoshenkoKappaGaN,
    double AppliedDepthOffsetMm = 0.0,
    double LearnedSpringbackDeltaDeg = 0.0,
    double PolymerFilmThicknessMm = 0.0,
    string? HardeningModeOverride = null,
    Func<double, double, (string DieId, string DieName)?>? DieRecommender = null);

/// <summary>
/// Analytical De Vin 3-section <c>E'I</c> drop (<c>P26_DeVin1996</c> Eqs. 14–19),
/// 4-point large-radius effective die opening (<c>P32_Vorkov2018Reg</c> Eq. 5),
/// and Timoshenko press-brake beam deflection (Euler-Bernoulli bending + shear).
/// </summary>
public static class AirBendingBeamAndDeVin
{
    public const double DefaultCylinderSpanLcMm = 2600.0;
    public const double DefaultFlexuralRigidityEiNmm2 = 2.5e14;
    public const double DefaultTimoshenkoKappaGaN = 2.4e9;

    /// <summary>
    /// <c>P26_DeVin1996</c> Eqs. 14–19: effective flexural stiffness ratio <c>E'I_eff / E'I_const ∈ [0.84, 1.00]</c>
    /// capturing the 16% linear Young's modulus drop across <c>[ε_ep, ε_ep + 0.07]</c>.
    /// </summary>
    public static double ComputeDeVinEiDropRatio(
        double thicknessMm, double middleRadiusMm, double elasticLimitStrainEpsEp = 0.0015)
    {
        if (!double.IsFinite(thicknessMm) || thicknessMm <= 0.0)
            throw new ArgumentOutOfRangeException(nameof(thicknessMm));
        if (!double.IsFinite(middleRadiusMm) || middleRadiusMm <= 0.0)
            throw new ArgumentOutOfRangeException(nameof(middleRadiusMm));
        double epsEp = Math.Clamp(elasticLimitStrainEpsEp, 1e-5, 0.05);

        double halfT = 0.5 * thicknessMm;
        double yEp = Math.Min(halfT, epsEp * middleRadiusMm);
        double yStar = Math.Min(halfT, (0.07 + epsEp) * middleRadiusMm);

        double ei1 = (2.0 / 3.0) * (yEp * yEp * yEp);
        double ei2 = (2.0 / 3.0) * (1.0 + (0.16 / 0.07) * epsEp) * (Math.Pow(yStar, 3.0) - Math.Pow(yEp, 3.0))
            - (0.32 / (0.28 * middleRadiusMm)) * (Math.Pow(yStar, 4.0) - Math.Pow(yEp, 4.0));
        double ei3 = (1.68 / 3.0) * (Math.Pow(thicknessMm, 3.0) / 8.0 - Math.Pow(yStar, 3.0));
        double eiConst = Math.Pow(thicknessMm, 3.0) / 12.0;

        return Math.Clamp((ei1 + ei2 + ei3) / eiConst, 0.84, 1.0);
    }

    /// <summary>
    /// <c>P32_Vorkov2018Reg</c> Eq. 5: effective die span <c>w_ef</c> under 4-point multi-breakage
    /// (<c>R_p / V &gt; 0.25</c>). Explicitly preserves radian conversion for both angle terms.
    /// </summary>
    public static double ComputeLargeRadiusEffectiveOpeningMm(
        double shoulderSpanWMm, double dieRadiusMm, double punchRadiusMm, double loadedBetaDeg)
    {
        double thetaHalfRad = ((180.0 - Math.Clamp(loadedBetaDeg, 1.0, 179.9)) * 0.5) * (Math.PI / 180.0);
        double lCp = thetaHalfRad * punchRadiusMm; // P31 Eq. 4: l_c = θ_half * R_p
        double wEf = shoulderSpanWMm
            - dieRadiusMm * Math.Sin(thetaHalfRad)
            - punchRadiusMm * Math.Sin(punchRadiusMm > 1e-6 ? lCp / punchRadiusMm : 0.0);
        return Math.Max(1.0, wEf);
    }

    /// <summary>
    /// Center press-brake beam deflection under centered UDL <c>F_bdc</c> over length <c>b</c>
    /// spanning cylinder centers <c>L_c</c>: returns Euler-Bernoulli bending <c>δ_bend</c>
    /// (exact oracle <c>T06-3</c>), Timoshenko shear <c>δ_shear</c>, and total <c>δ_total</c>.
    /// </summary>
    public static (double BendingMm, double ShearMm, double TotalMm) ComputeTimoshenkoDeflection(
        double forceBdcKn,
        double bendLengthMm,
        double cylinderSpanLcMm = DefaultCylinderSpanLcMm,
        double flexuralRigidityEiNmm2 = DefaultFlexuralRigidityEiNmm2,
        double shearRigidityKappaGaN = DefaultTimoshenkoKappaGaN)
    {
        if (!double.IsFinite(forceBdcKn) || forceBdcKn <= 0.0 || !double.IsFinite(bendLengthMm) || bendLengthMm <= 0.0)
            return (0.0, 0.0, 0.0);
        double lc = Math.Max(bendLengthMm, cylinderSpanLcMm);
        double b = Math.Min(bendLengthMm, lc);
        double fN = forceBdcKn * 1000.0;

        double bendMm = flexuralRigidityEiNmm2 > 0.0
            ? (fN / (48.0 * flexuralRigidityEiNmm2)) * (Math.Pow(lc, 3.0) - 0.5 * lc * b * b + Math.Pow(b, 3.0) / 8.0)
            : 0.0;
        double shearMm = shearRigidityKappaGaN > 0.0
            ? (fN / (4.0 * shearRigidityKappaGaN)) * Math.Max(0.0, lc - 0.5 * b)
            : 0.0;
        return (Math.Max(0.0, bendMm), Math.Max(0.0, shearMm), Math.Max(0.0, bendMm + shearMm));
    }
}

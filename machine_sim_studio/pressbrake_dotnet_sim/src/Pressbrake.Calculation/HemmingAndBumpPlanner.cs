using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

/// <summary>
/// Pure .NET 10 Owner IP planners for special press-brake operations (<c>CNC-U6</c>, <c>kb/07 §2.1–2.2</c>):
/// <list type="bullet">
///   <item>Bump / Step Bending with explicit <c>ArcIncrementMm</c> vs <c>ChordPitchMm</c>, sagitta &amp; <c>0.5·V</c> guards, and cumulative per-hit springback.</item>
///   <item>2-Stage Hemming (<c>30° pre-bend → flatten h_close = 2t + g_hem</c>), 4× force interlock, continuous <c>BA_hem/BD_hem</c>, and cracking guard.</item>
/// </list>
/// </summary>
public static class HemmingAndBumpPlanner
{
    public const double DefaultPreHemIncludedBetaDeg = 30.0;
    public const double DefaultHemForceMultiplier = 4.0;
    public const double DefaultHemKFactor = 0.38;

    /// <summary>
    /// Plan multi-hit Bump / Step Bending for a large-radius arc (<c>totalIncludedBetaDeg</c> is interior angle <c>β</c>,
    /// <c>totalDeflectionThetaDeg = 180° - β</c> avoids the legacy <c>TurnAngleBetaDeg</c> naming trap!).
    /// </summary>
    public static BumpBendPlanDto PlanBumpBend(
        double innerRadiusMm,
        double totalIncludedBetaDeg,
        double thicknessMm,
        double bendLengthMm,
        double dieOpeningVMm,
        double kIso,
        MaterialConstitutiveDto material,
        double maxSagittaErrMm = 0.20,
        double dieShoulderRadiusMm = 2.0,
        double dieAngleDeg = 85.0,
        double punchTipRadiusMm = 2.0,
        double punchAngleDeg = 85.0,
        double startOuterFlangeXMm = 180.0,
        bool incrementalForwardGauge = false)
    {
        if (!double.IsFinite(innerRadiusMm) || innerRadiusMm <= 0.0
            || !double.IsFinite(thicknessMm) || thicknessMm <= 0.0
            || !double.IsFinite(dieOpeningVMm) || dieOpeningVMm <= 0.0
            || !double.IsFinite(totalIncludedBetaDeg) || totalIncludedBetaDeg <= 1.0 || totalIncludedBetaDeg >= 179.0)
            throw new DomainException("INVALID_BUMP_INPUT", "Invalid Bump/Step bending parameters.");

        double safeK = Math.Clamp(double.IsFinite(kIso) ? kIso : BendCompensationMath.Din6935KIso(innerRadiusMm, thicknessMm), 0.25, 0.50);
        double epsMax = Math.Clamp(double.IsFinite(maxSagittaErrMm) && maxSagittaErrMm > 1e-4 ? maxSagittaErrMm : 0.20, 0.005, innerRadiusMm * 0.5);
        double totalThetaDeg = 180.0 - totalIncludedBetaDeg;
        double totalThetaRad = totalThetaDeg * (Math.PI / 180.0);
        double rN = innerRadiusMm + safeK * thicknessMm;
        double arcLenMm = rN * totalThetaRad;

        double pMaxChord = 2.0 * Math.Sqrt(Math.Max(1e-9, 2.0 * innerRadiusMm * epsMax - epsMax * epsMax));
        double pMinDie = 0.50 * dieOpeningVMm;
        double pUpper = Math.Min(pMaxChord, 0.65 * dieOpeningVMm);

        var warnings = new List<string>(4);
        bool vTooWide = false;
        if (pUpper < pMinDie)
        {
            vTooWide = true;
            pUpper = pMinDie;
            warnings.Add($"BUMP_V_DIE_TOO_WIDE: p_max_chord={pMaxChord:F2} mm < 0.5*V={pMinDie:F2} mm (cân nhắc cối V nhỏ hơn nếu V/t >= 6)");
        }

        int nHits = vTooWide
            ? Math.Max((int)Math.Floor(arcLenMm / pMinDie), 3)
            : Math.Max((int)Math.Ceiling(arcLenMm / pUpper), 3);
        double stepThetaDeg = totalThetaDeg / nHits;
        double stepThetaRad = stepThetaDeg * (Math.PI / 180.0);
        double stepIncludedBetaDeg = 180.0 - stepThetaDeg;
        double arcIncMm = arcLenMm / nHits;
        double chordPitchMm = 2.0 * rN * Math.Sin(0.5 * stepThetaRad);
        double actualSagittaMm = innerRadiusMm * (1.0 - Math.Cos(0.5 * stepThetaRad));

        if (chordPitchMm < pMinDie - 1e-6)
            warnings.Add($"BUMP_PITCH_BELOW_HALF_V: chord={chordPitchMm:F2} mm < {pMinDie:F2} mm");
        if (actualSagittaMm > epsMax + 1e-6)
            warnings.Add($"BUMP_SAGITTA_EXCEEDS_TOL: sagitta={actualSagittaMm:F4} mm > {epsMax:F4} mm");

        // Compute per-hit springback & punch depth d_Y via AirBendingPhysicsSolver.
        // Keep EVERY hit's target unloaded angle at stepIncludedBetaDeg (so N * stepThetaDeg == totalThetaDeg),
        // adding +4% local springback stiffness margin on first/last flat-to-arc transition hits.
        var perHitDepth = new double[nHits];
        var perHitSb = new double[nHits];
        var perHitX = new double[nHits];
        double cumSb = 0.0;
        double hitBetaTarget = Math.Clamp(stepIncludedBetaDeg, 90.0, 179.4);
        var midHit = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, thicknessMm, Math.Max(10.0, bendLengthMm), hitBetaTarget,
            dieOpeningVMm, dieShoulderRadiusMm, dieAngleDeg, punchTipRadiusMm, punchAngleDeg, material));
        var endHit = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, thicknessMm, Math.Max(10.0, bendLengthMm), hitBetaTarget,
            dieOpeningVMm, dieShoulderRadiusMm, dieAngleDeg, punchTipRadiusMm, punchAngleDeg, material,
            LearnedSpringbackDeltaDeg: 0.04 * midHit.PredictedSpringbackDeg));

        for (int k = 0; k < nHits; k++)
        {
            var hitRes = (k == 0 || k == nHits - 1) ? endHit : midHit;
            perHitDepth[k] = Math.Round(hitRes.PunchDepthMm, 4);
            perHitSb[k] = Math.Round(hitRes.PredictedSpringbackDeg, 4);
            cumSb += hitRes.PredictedSpringbackDeg;

            double xVal = incrementalForwardGauge
                ? startOuterFlangeXMm + k * chordPitchMm
                : Math.Max(0.0, startOuterFlangeXMm - k * arcIncMm);
            perHitX[k] = Math.Round(xVal, 4);
        }

        return new BumpBendPlanDto(
            nHits, innerRadiusMm, rN, totalIncludedBetaDeg, totalThetaDeg, arcLenMm,
            stepThetaDeg, stepIncludedBetaDeg, arcIncMm, chordPitchMm,
            actualSagittaMm, epsMax, pMinDie, vTooWide, Math.Round(cumSb, 4),
            perHitDepth, perHitSb, perHitX, warnings);
    }

    /// <summary>
    /// Materialize a <see cref="BumpBendPlanDto"/> into <see cref="BendSnapshot"/> sub-bends compatible with
    /// <see cref="StepBendExpander"/> (preserving interior included angle <c>β_i</c> and per-hit backgauge <c>X</c>).
    /// </summary>
    public static IReadOnlyList<BendSnapshot> ToSubBendSnapshots(
        BendSnapshot parentBend, BumpBendPlanDto plan, string stepGroupId)
    {
        ArgumentNullException.ThrowIfNull(parentBend);
        ArgumentNullException.ThrowIfNull(plan);
        if (string.IsNullOrWhiteSpace(stepGroupId))
            throw new DomainException("INVALID_STEP_INPUT", "StepGroupId is required.");

        var list = new BendSnapshot[plan.HitCountN];
        for (int k = 0; k < plan.HitCountN; k++)
        {
            double xMm = k < plan.PerHitBackgaugeXMm.Count ? plan.PerHitBackgaugeXMm[k] : parentBend.BackgaugeXMm + k * plan.ChordPitchMm;
            list[k] = parentBend with
            {
                BendId = $"{parentBend.BendId}-BUMP-{k + 1}",
                TargetAngleDeg = plan.StepIncludedBetaDeg,
                BackgaugeXMm = Math.Max(0.0, xMm),
                StepGroupId = stepGroupId,
                RepeatCount = 1,
                AngleCorrectionDeg = 0.0,
                DepthCorrectionMm = 0.0,
                Y1IndepCorrMm = null,
                Y2IndepCorrMm = null,
                ConsumedObservationId = null,
                Calculation = null,
            };
        }
        return Array.AsReadOnly(list);
    }

    /// <summary>
    /// Plan 2-Stage Hemming (<c>Pre-bend β = 30° → Flatten h_close = 2t + g_hem</c>) with 4× tonnage interlock,
    /// continuous <c>BA_hem / BD_hem</c> as <c>g_hem → 0+</c>, and <c>P33_Swillo2013</c> low-ductility crack guard.
    /// </summary>
    public static HemmingTwoStagePlanDto PlanTwoStageHem(
        string hemKind,
        double thicknessMm,
        double bendLengthMm,
        MaterialConstitutiveDto material,
        double preBendDieOpeningVMm,
        double innerGapMm = 0.0,
        double kHem = DefaultHemKFactor,
        double machineMaxTonnageKn = 1000.0,
        double hemmingDieMaxKnPerM = 800.0)
    {
        if (!double.IsFinite(thicknessMm) || thicknessMm <= 0.0
            || !double.IsFinite(bendLengthMm) || bendLengthMm <= 0.0
            || !double.IsFinite(preBendDieOpeningVMm) || preBendDieOpeningVMm <= 0.0)
            throw new DomainException("INVALID_HEM_INPUT", "Thickness, bend length, and pre-bend die opening must be > 0.");

        string normKind = string.IsNullOrWhiteSpace(hemKind) ? "CLOSED_HEM" : hemKind.Trim().ToUpperInvariant();
        if (normKind == "HEM_CLOSED") normKind = "CLOSED_HEM";
        else if (normKind == "HEM_OPEN") normKind = "OPEN_HEM";

        double gHem = normKind == "CLOSED_HEM" ? 0.0 : Math.Max(0.0, double.IsFinite(innerGapMm) ? innerGapMm : 0.0);
        double hClose = 2.0 * thicknessMm + gHem;

        double fAir90Kn = (AirBendingForceEstimator.StandardAirBendFactorK * material.UtsMpa * bendLengthMm * thicknessMm * thicknessMm / preBendDieOpeningVMm) / 1000.0;
        double fHemKn = DefaultHemForceMultiplier * fAir90Kn;
        double hemLoadKnPerM = fHemKn / (bendLengthMm / 1000.0);

        var (baHem, _, bdHem) = BendCompensationMath.ComputeHemCompensation(thicknessMm, gHem, kHem);

        var warnings = new List<string>(4);
        bool tonnageOk = fHemKn <= machineMaxTonnageKn && hemLoadKnPerM <= hemmingDieMaxKnPerM;
        if (!tonnageOk)
            warnings.Add($"HEM_TONNAGE_OVERLOAD_LOCK: F_hem={fHemKn:F1} kN ({hemLoadKnPerM:F0} kN/m) vượt giới hạn máy/cối gập gấu!");

        bool crackRisk = material.ElongationPct < 15.0 && gHem < thicknessMm;
        if (crackRisk)
            warnings.Add($"HEM_CRACK_RISK ({material.MaterialCode} e={material.ElongationPct:F0}% < 15%): chuyển sang OPEN_HEM (g >= {thicknessMm:F1} mm) hoặc TEARDROP [P33]");

        return new HemmingTwoStagePlanDto(
            normKind, gHem, DefaultPreHemIncludedBetaDeg, hClose, fAir90Kn, fHemKn, hemLoadKnPerM,
            baHem, bdHem, tonnageOk, crackRisk, warnings);
    }
}

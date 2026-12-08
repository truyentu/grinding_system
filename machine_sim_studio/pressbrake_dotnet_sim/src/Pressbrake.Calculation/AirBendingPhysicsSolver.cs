using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

/// <summary>
/// Pure .NET 10 Owner IP Air-Bending mechanics solver (<c>P31_Vorkov2018Circ</c> + <c>P26_DeVin1996</c>,
/// <c>kb/06</c>): fixed-point springback compensation, exact <c>-</c> sign punch depth <c>d_Y</c>,
/// 3 mandatory safety interlocks (dual tool angle + <c>DIE_BOTTOMING_INTERLOCK</c>, full-stroke peak
/// tonnage scan <c>F_peak</c>, obtuse <c>ELASTIC_ONLY_UNLOAD</c>), Datum <c>Y1/Y2</c>, and Crowning <c>V</c>.
/// </summary>
public static class AirBendingPhysicsSolver
{
    public const string RegimeSmallRadius3Pt = "SMALL_RADIUS_3PT";
    public const string RegimeLargeRadius4Pt = "LARGE_RADIUS_4PT";

    public sealed record SingleAngleEval(
        double ShoulderSpanWMm,
        double NeutralRadiusRAMm,
        double CurvedArcLaMm,
        double StraightLegLdMm,
        double BendingStrainEpsB,
        double UnitMomentSigmaAMpa,
        double UnitMomentSwiftSimplifiedMpa,
        string UnitMomentModelUsed,
        double ForceBdcKn,
        double PredictedSpringbackDeg,
        double PunchDepthMm,
        double AngleSensitivityDegPerMm,
        bool DieBottomingRisk,
        bool ElasticOnlyUnload,
        double UnloadedAngleBetaPrimeDeg,
        double? UnloadedRadiusRbaMm,
        double? VorkovDinVMm,
        double? BendAllowanceIsoMm,
        double? BendDeductionIsoMm);

    /// <summary>Die shoulder center-to-center distance <c>w</c> (<c>P31</c> Eq. 3).</summary>
    public static double ComputeShoulderSpanW(double vOpeningMm, double dieShoulderRadiusMm, double dieAngleDeg)
        => vOpeningMm + 2.0 * dieShoulderRadiusMm * Math.Tan((45.0 - dieAngleDeg / 4.0) * (Math.PI / 180.0));

    /// <summary>
    /// Exact rigid-plastic punch penetration depth <c>d_Y</c> with verified <c>-</c> sign
    /// (prevents <c>P34_Cruz2021</c> Eq. 2 <c>+</c> sign typo causing +4.971 mm crash).
    /// </summary>
    public static double ComputePunchDepthY(
        double shoulderSpanWMm, double punchRadiusMm, double thicknessEffMm, double dieRadiusMm, double loadedBetaDeg)
    {
        double th = ((180.0 - loadedBetaDeg) * 0.5) * (Math.PI / 180.0);
        double cosTh = Math.Cos(th);
        return (shoulderSpanWMm * 0.5) * Math.Tan(th)
            - (punchRadiusMm + thicknessEffMm + dieRadiusMm) * (1.0 / cosTh - 1.0);
    }

    /// <summary>Analytical derivative <c>∂d_Y / ∂θ_half</c> [mm/rad] and sensitivity <c>|∂β/∂d_Y|</c> [deg/mm].</summary>
    public static (double DdYPerDThetaHalfMmPerRad, double SensitivityDegPerMm) ComputeDepthSensitivity(
        double shoulderSpanWMm, double punchRadiusMm, double thicknessEffMm, double dieRadiusMm, double loadedBetaDeg)
    {
        double th = ((180.0 - loadedBetaDeg) * 0.5) * (Math.PI / 180.0);
        double cosTh = Math.Cos(th);
        double ddY = (shoulderSpanWMm * 0.5 - (punchRadiusMm + thicknessEffMm + dieRadiusMm) * Math.Sin(th)) / (cosTh * cosTh);
        if (!double.IsFinite(ddY) || ddY <= 0.0)
            throw new DomainException("GEOMETRY_INTERFERENCE", $"Non-positive dd_Y/dtheta_h={ddY:F4} mm/rad at beta={loadedBetaDeg:F2} deg.");
        double sens = (2.0 / ddY) * (180.0 / Math.PI);
        return (ddY, sens);
    }

    /// <summary>Evaluate Vorkov Circular Approximation (<c>P31</c> Eqs. 1–30) at a specified loaded angle <c>β_load</c>.</summary>
    public static SingleAngleEval EvaluateAtLoadedAngle(
        double vOpeningMm, double dieRadiusMm, double dieAngleDeg, double punchRadiusMm,
        double thicknessMm, double bendLengthMm, double loadedBetaDeg,
        MaterialConstitutiveDto mat, double polymerFilmMm = 0.0, string? hardeningModeOverride = null)
    {
        if (!double.IsFinite(loadedBetaDeg) || loadedBetaDeg <= 0.5 || loadedBetaDeg >= 179.9)
            throw new DomainException("INVALID_LOADED_ANGLE", $"Loaded angle {loadedBetaDeg:F2} must be in (0.5, 179.9).");

        double tEff = thicknessMm + Math.Max(0.0, polymerFilmMm);
        double th = ((180.0 - loadedBetaDeg) * 0.5) * (Math.PI / 180.0);
        double w = ComputeShoulderSpanW(vOpeningMm, dieRadiusMm, dieAngleDeg);
        double rA = punchRadiusMm + 0.5 * thicknessMm;
        double lA = th * rA;
        double lD = w / (2.0 * Math.Cos(th)) - (dieRadiusMm + 0.5 * thicknessMm + rA) * Math.Tan(th);
        if (!double.IsFinite(lD) || lD <= 0.0)
            throw new DomainException("GEOMETRY_INTERFERENCE", $"Non-positive straight leg l_d={lD:F4} mm at beta={loadedBetaDeg:F2} deg.");

        double epsB = thicknessMm / (2.0 * rA);
        var (sigmaA, modelUsed) = MaterialConstitutiveCatalog.EvaluateUnitMoment(epsB, mat, hardeningModeOverride);
        double sigmaSimp = MaterialConstitutiveCatalog.ComputeSwiftUnitMomentSimplified(epsB, mat);

        double mA = sigmaA * bendLengthMm * thicknessMm * thicknessMm;
        double fN = mA / (lD + mat.FrictionCoeffMu * 0.5 * thicknessMm);
        double fBKn = (2.0 * fN * Math.Cos(th) * (1.0 + mat.FrictionCoeffMu * Math.Tan(th))) / 1000.0;

        double nuSq = mat.PoissonRatio * mat.PoissonRatio;
        double ePrime = mat.ElasticModulusMpa / (1.0 - nuSq);
        double eSecPrime = mat.SecantModulusMpa / (1.0 - nuSq);
        double deltaBetaRad = (12.0 * sigmaA / thicknessMm) * ((2.0 * lA) / eSecPrime + lD / ePrime);
        double deltaBetaDeg = deltaBetaRad * (180.0 / Math.PI);

        double dY = ComputePunchDepthY(w, punchRadiusMm, tEff, dieRadiusMm, loadedBetaDeg);
        var (_, sensitivity) = ComputeDepthSensitivity(w, punchRadiusMm, tEff, dieRadiusMm, loadedBetaDeg);
        bool dieBottoming = loadedBetaDeg <= dieAngleDeg;

        double betaPrime = loadedBetaDeg + deltaBetaDeg;
        if (betaPrime >= 180.0)
        {
            return new SingleAngleEval(
                w, rA, lA, lD, epsB, sigmaA, sigmaSimp, modelUsed, fBKn, deltaBetaDeg, dY, sensitivity,
                dieBottoming, ElasticOnlyUnload: true, betaPrime, null, null, null, null);
        }

        double thPrime = ((180.0 - betaPrime) * 0.5) * (Math.PI / 180.0);
        double rBa = rA * (th / thPrime);
        double vVorkov = 2.0 * thPrime * rBa - 2.0 * (rBa + 0.5 * thicknessMm) * Math.Tan(thPrime);
        double baIso = 2.0 * thPrime * rBa;
        double bdIso = -vVorkov;

        return new SingleAngleEval(
            w, rA, lA, lD, epsB, sigmaA, sigmaSimp, modelUsed, fBKn, deltaBetaDeg, dY, sensitivity,
            dieBottoming, ElasticOnlyUnload: false, betaPrime, rBa, vVorkov, baIso, bdIso);
    }

    /// <summary>Full-stroke peak force scan <c>F_peak = max_{β ∈ [β_load, 170°]} F_b(β)</c> (0.5° step).</summary>
    public static double ScanPeakStrokeForceKn(
        double loadedBetaDeg, double vOpeningMm, double dieRadiusMm, double dieAngleDeg,
        double punchRadiusMm, double thicknessMm, double bendLengthMm,
        MaterialConstitutiveDto mat, double polymerFilmMm = 0.0, string? hardeningModeOverride = null)
    {
        double peak = EvaluateAtLoadedAngle(
            vOpeningMm, dieRadiusMm, dieAngleDeg, punchRadiusMm, thicknessMm, bendLengthMm,
            loadedBetaDeg, mat, polymerFilmMm, hardeningModeOverride).ForceBdcKn;

        int startHalf = (int)Math.Ceiling(loadedBetaDeg * 2.0);
        int endHalf = Math.Max(startHalf, 340); // up to 170.0 deg in 0.5 deg steps
        for (int b2 = startHalf; b2 <= endHalf; b2++)
        {
            double b = Math.Max(loadedBetaDeg, b2 * 0.5);
            if (b >= 179.5) break;
            try
            {
                double f = EvaluateAtLoadedAngle(
                    vOpeningMm, dieRadiusMm, dieAngleDeg, punchRadiusMm, thicknessMm, bendLengthMm,
                    b, mat, polymerFilmMm, hardeningModeOverride).ForceBdcKn;
                if (double.IsFinite(f) && f > peak) peak = f;
            }
            catch (DomainException) { }
        }
        return peak;
    }

    /// <summary>Fixed-point Air-Bending solver solving <c>β_load + Δβ(β_load) = β_target</c> with all 3 safety interlocks.</summary>
    public static AirBendingPhysicsResultDto SolveCompensated(AirBendingPhysicsRequest req)
    {
        ArgumentNullException.ThrowIfNull(req);
        if (!double.IsFinite(req.ThicknessMm) || req.ThicknessMm <= 0.0 || !double.IsFinite(req.DieOpeningVMm) || req.DieOpeningVMm <= 0.0)
            throw new DomainException("INVALID_PHYSICS_INPUT", "Thickness and die opening V must be finite and > 0.");
        if (!double.IsFinite(req.BendLengthMm) || req.BendLengthMm <= 0.0 || !double.IsFinite(req.TargetAngleBetaDeg) || req.TargetAngleBetaDeg <= 1.0 || req.TargetAngleBetaDeg >= 179.5)
            throw new DomainException("INVALID_PHYSICS_INPUT", "Bend length and target included angle must be valid.");

        var warnings = new List<string>(8);
        double vt = req.DieOpeningVMm / req.ThicknessMm;
        if (vt < 6.0) warnings.Add($"VT_TOO_SMALL ({vt:F2} < 6): nguy cơ hằn lún / nứt tôn / quá tải dao");
        else if (vt > 12.0) warnings.Add($"VT_TOO_LARGE ({vt:F2} > 12): đàn hồi ngược lớn, kém chính xác");

        string regime = (req.PunchTipRadiusMm / req.DieOpeningVMm) > 0.25 ? RegimeLargeRadius4Pt : RegimeSmallRadius3Pt;
        if (regime == RegimeLargeRadius4Pt)
            warnings.Add($"LARGE_RADIUS_4PT (Rp/V={req.PunchTipRadiusMm / req.DieOpeningVMm:F2} > 0.25): chế độ uốn 4 điểm multi-breakage");

        double betaLoad = req.TargetAngleBetaDeg;
        SingleAngleEval eval = null!;
        for (int iter = 0; iter < 25; iter++)
        {
            eval = EvaluateAtLoadedAngle(
                req.DieOpeningVMm, req.DieShoulderRadiusMm, req.DieAngleDeg, req.PunchTipRadiusMm,
                req.ThicknessMm, req.BendLengthMm, betaLoad, req.Material, req.PolymerFilmThicknessMm, req.HardeningModeOverride);
            double totalSb = eval.PredictedSpringbackDeg + req.LearnedSpringbackDeltaDeg;
            double next = Math.Clamp(req.TargetAngleBetaDeg - totalSb, 1.0, 179.5);
            if (Math.Abs(next - betaLoad) < 1e-7)
            {
                betaLoad = next;
                eval = EvaluateAtLoadedAngle(
                    req.DieOpeningVMm, req.DieShoulderRadiusMm, req.DieAngleDeg, req.PunchTipRadiusMm,
                    req.ThicknessMm, req.BendLengthMm, betaLoad, req.Material, req.PolymerFilmThicknessMm, req.HardeningModeOverride);
                break;
            }
            betaLoad = next;
        }

        // Interlock 1: Dual tool angle lock (punch angle AND die bottoming interlock)
        bool punchCol = req.PunchAngleDeg >= betaLoad;
        bool dieBottom = req.DieAngleDeg >= betaLoad;
        string? recDieId = null, recDieName = null;
        if (punchCol)
            warnings.Add($"PUNCH_ANGLE_COLLISION: α_p={req.PunchAngleDeg:F1}° >= β_load={betaLoad:F2}°");
        if (dieBottom)
        {
            if (req.DieRecommender?.Invoke(betaLoad, req.DieOpeningVMm) is { } rec)
                (recDieId, recDieName) = rec;
            string hint = recDieName is not null ? $" → Đề xuất đổi sang {recDieName} ({recDieId})" : " → Bắt buộc đổi cối 85°/86°/30°";
            warnings.Add($"DIE_BOTTOMING_INTERLOCK: α_d={req.DieAngleDeg:F1}° >= β_load={betaLoad:F2}°{hint}");
        }

        // Interlock 2: Full-stroke peak force scan vs shop estimate
        double fPeakKn = ScanPeakStrokeForceKn(
            betaLoad, req.DieOpeningVMm, req.DieShoulderRadiusMm, req.DieAngleDeg,
            req.PunchTipRadiusMm, req.ThicknessMm, req.BendLengthMm, req.Material,
            req.PolymerFilmThicknessMm, req.HardeningModeOverride);
        double fShopKn = (AirBendingForceEstimator.StandardAirBendFactorK * req.Material.UtsMpa * req.BendLengthMm * req.ThicknessMm * req.ThicknessMm / req.DieOpeningVMm) / 1000.0;
        double fGuardKn = Math.Max(fPeakKn, fShopKn);
        double loadKnPerM = fGuardKn / (req.BendLengthMm / 1000.0);
        bool overload = loadKnPerM > req.ToolMaxLoadKnPerM || fGuardKn > req.MachineMaxTonnageKn;
        if (overload)
            warnings.Add($"TONNAGE_OVERLOAD_LOCK: F_guard={fGuardKn:F1} kN ({loadKnPerM:F0} kN/m) vượt giới hạn dao/máy!");

        // Interlock 3: Elastic-only unload guard (includes learned springback delta!)
        double totalSpringbackDeg = eval.PredictedSpringbackDeg + req.LearnedSpringbackDeltaDeg;
        double betaPrimeDeg = betaLoad + totalSpringbackDeg;
        bool elasticOnly = eval.ElasticOnlyUnload || betaPrimeDeg >= 180.0;
        if (elasticOnly)
            warnings.Add($"ELASTIC_ONLY_UNLOAD: β'={betaPrimeDeg:F2}° >= 180° (đàn hồi hoàn toàn về phẳng)");

        // Datum Y1/Y2 + No-Scale Deflection + Timoshenko Beam + Crowning V
        double noScaleMm = MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(
            eval.ForceBdcKn, req.FeedbackMode, req.ComplianceMmPerTon, req.NoScaleMaxCapMm);
        double effectiveDepth = Math.Max(0.0, eval.PunchDepthMm + req.AppliedDepthOffsetMm + noScaleMm);
        double? y1 = null, y2 = null;
        if (req.MachineProfile is not null)
        {
            var mapped = DatumAxisMapper.MapDepthToMachineY(effectiveDepth, req.MachineProfile);
            y1 = mapped.TargetYLeftMm;
            y2 = mapped.TargetYRightMm;
        }
        double crownMm = MachineKinematicsCalculator.ComputeCrowningTargetMm(
            eval.ForceBdcKn, req.BendLengthMm, req.CrowningEnabled, req.CrowningGainMmPerTonPerM) ?? 0.0;
        var (dBend, dShear, dTotal) = AirBendingBeamAndDeVin.ComputeTimoshenkoDeflection(
            eval.ForceBdcKn, req.BendLengthMm, req.CylinderSpanLcMm, req.FlexuralRigidityEiNmm2, req.ShearRigidityKappaGaN);

        double epsEp = Math.Clamp(req.Material.YieldStrengthMpa / req.Material.ElasticModulusMpa, 0.0008, 0.015);
        double eiDrop = AirBendingBeamAndDeVin.ComputeDeVinEiDropRatio(req.ThicknessMm, eval.NeutralRadiusRAMm, epsEp);
        double wEff = regime == RegimeLargeRadius4Pt
            ? AirBendingBeamAndDeVin.ComputeLargeRadiusEffectiveOpeningMm(eval.ShoulderSpanWMm, req.DieShoulderRadiusMm, req.PunchTipRadiusMm, betaLoad)
            : eval.ShoulderSpanWMm;

        return new AirBendingPhysicsResultDto(
            req.StepNumber, regime, eval.UnitMomentModelUsed, eval.ShoulderSpanWMm, wEff,
            eval.NeutralRadiusRAMm, eval.CurvedArcLaMm, eval.StraightLegLdMm, eval.BendingStrainEpsB, eval.UnitMomentSigmaAMpa,
            req.TargetAngleBetaDeg, betaLoad, totalSpringbackDeg,
            betaPrimeDeg, elasticOnly, eval.PunchDepthMm, y1, y2, noScaleMm,
            eval.AngleSensitivityDegPerMm, eval.ForceBdcKn, fPeakKn, fShopKn, fGuardKn, loadKnPerM,
            crownMm, dBend, dShear, dTotal, eiDrop,
            elasticOnly ? null : eval.VorkovDinVMm,
            elasticOnly ? null : eval.BendAllowanceIsoMm,
            elasticOnly ? null : eval.BendDeductionIsoMm,
            elasticOnly ? null : eval.UnloadedRadiusRbaMm,
            dieBottom, punchCol, overload, recDieId, recDieName,
            req.DieAngleDeg, req.DieOpeningVMm, req.PunchAngleDeg, req.PunchTipRadiusMm, warnings);
    }
}

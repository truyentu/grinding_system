using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Xunit;

namespace Pressbrake.Calculation.Tests;

/// <summary>
/// 100% C# xUnit port of <c>docs/step-sheet-metal-papers/tools/verify_formulas.py</c> Topic 07:
/// Bump Bending (<c>N=16</c>), 2-Stage Hemming (continuous <c>BA/BD</c> &amp; 4× force interlock),
/// 1-Trial Analytical Jacobian (<c>P35 Table 10 &lt; 0.01 mm</c>), Secant 2-Trial, and 4-Quadrant BenDFM / Effort.
/// </summary>
public sealed class BumpHemJacobianDfmOracleTests
{
    [Fact]
    public void Oracle_T07_1_BumpBending_N16_SagittaAndHalfVPitch_AndCumulativeSpringback()
    {
        var plan = HemmingAndBumpPlanner.PlanBumpBend(
            innerRadiusMm: 100.0,
            totalIncludedBetaDeg: 90.0,
            thicknessMm: 2.0,
            bendLengthMm: 1000.0,
            dieOpeningVMm: 16.0,
            kIso: 0.44,
            material: MaterialConstitutiveCatalog.S235Jr,
            maxSagittaErrMm: 0.20);

        Assert.Equal(16, plan.HitCountN);
        Assert.InRange(Math.Abs(plan.NeutralRadiusRnMm - 100.88), 0.0, 1e-3);
        Assert.InRange(Math.Abs(plan.ArcLengthMm - 158.462), 0.0, 2e-3);
        Assert.InRange(Math.Abs(plan.StepAngleThetaDeg - 5.625), 0.0, 1e-4);
        Assert.InRange(Math.Abs(plan.StepIncludedBetaDeg - 174.375), 0.0, 1e-4);
        Assert.InRange(Math.Abs(plan.ArcIncrementMm - 9.9039), 0.0, 1e-3);
        Assert.InRange(Math.Abs(plan.ChordPitchMm - 9.8999), 0.0, 1e-3);
        Assert.True(plan.ArcIncrementMm > plan.ChordPitchMm);
        Assert.True(plan.ChordPitchMm >= 8.0); // >= 0.5 * V
        Assert.InRange(Math.Abs(plan.ActualSagittaErrMm - 0.1205), 0.0, 1e-3);
        Assert.True(plan.ActualSagittaErrMm <= 0.20);
        Assert.False(plan.VDieTooWideWarning);
        Assert.Equal(16, plan.PerHitDepthYMm.Count);
        Assert.Equal(16, plan.PerHitBackgaugeXMm.Count);
        Assert.True(plan.CumulativeSpringbackDeg > 0.0);
        Assert.All(plan.PerHitDepthYMm, d => Assert.True(d > 0.0 && double.IsFinite(d)));
        Assert.True(plan.PerHitDepthYMm[0] > plan.PerHitDepthYMm[1]); // end-hit flat-to-arc stiffness margin
        Assert.Equal(90.0, plan.HitCountN * plan.StepAngleThetaDeg, 6);

        // Edge: wide V-die (V=32 -> 0.5*V=16 mm > p_max_chord=12.64 mm) MUST keep ArcIncrement >= 0.5*V while warning!
        var wideV = HemmingAndBumpPlanner.PlanBumpBend(100.0, 90.0, 2.0, 1000.0, 32.0, 0.44, MaterialConstitutiveCatalog.S235Jr, 0.20);
        Assert.True(wideV.VDieTooWideWarning);
        Assert.True(wideV.ArcIncrementMm >= wideV.MinDiePitchMm - 1e-6);
        Assert.Contains(wideV.Warnings, w => w.StartsWith("BUMP_V_DIE_TOO_WIDE", StringComparison.Ordinal));

        // StepBendExpander BendSnapshot bridge preserves interior angle β_i
        var parent = new BendSnapshot("B1", 90.0, 1000.0, 180.0, 10.0, 200.0, 800.0, 35.0, 10.0, 200);
        var subs = HemmingAndBumpPlanner.ToSubBendSnapshots(parent, plan, "GRP-BUMP");
        Assert.Equal(16, subs.Count);
        Assert.All(subs, s => Assert.Equal(plan.StepIncludedBetaDeg, s.TargetAngleDeg, 6));
    }

    [Fact]
    public void Oracle_T07_2_TwoStageHemming_4xForceLock_ContinuousBaBd_AndAl5052CrackWarning()
    {
        var s235 = MaterialConstitutiveCatalog.S235Jr;
        var closedK50 = HemmingAndBumpPlanner.PlanTwoStageHem(
            "CLOSED_HEM", 2.0, 1000.0, s235, 16.0, innerGapMm: 0.0, kHem: 0.50,
            machineMaxTonnageKn: 1000.0, hemmingDieMaxKnPerM: 800.0);
        Assert.Equal(30.0, closedK50.PreBendIncludedBetaDeg, 6);
        Assert.Equal(4.0, closedK50.FlattenCloseHeightMm, 6);
        Assert.InRange(Math.Abs(closedK50.AirBend90ForceKn - 133.0), 0.0, 1e-3);
        Assert.InRange(Math.Abs(closedK50.EstimatedHemForceKn - 532.0), 0.0, 1e-3);
        Assert.InRange(Math.Abs(closedK50.FlatBendAllowanceMm - 3.1416), 0.0, 1e-3);
        Assert.InRange(Math.Abs(closedK50.FlatBendDeductionMm - 0.8584), 0.0, 1e-3); // 0.4292 * t!
        Assert.True(closedK50.TonnageSafetyApproved);
        Assert.False(closedK50.CrackRiskWarning);

        // Continuity as g_hem -> 0+ with K_hem = 0.38
        var closed38 = HemmingAndBumpPlanner.PlanTwoStageHem("CLOSED_HEM", 2.0, 1000.0, s235, 16.0, 0.0, 0.38);
        var openEps = HemmingAndBumpPlanner.PlanTwoStageHem("OPEN_HEM", 2.0, 1000.0, s235, 16.0, 1e-4, 0.38);
        var open1mm = HemmingAndBumpPlanner.PlanTwoStageHem("OPEN_HEM", 2.0, 1000.0, s235, 16.0, 1.0, 0.38);
        Assert.InRange(Math.Abs(closed38.FlatBendAllowanceMm - 2.3876), 0.0, 1e-3);
        Assert.InRange(Math.Abs(closed38.FlatBendDeductionMm - 1.6124), 0.0, 1e-3);
        Assert.InRange(Math.Abs(openEps.FlatBendAllowanceMm - closed38.FlatBendAllowanceMm), 0.0, 1e-3);
        Assert.InRange(Math.Abs(openEps.FlatBendDeductionMm - closed38.FlatBendDeductionMm), 0.0, 1e-3);
        Assert.Equal(5.0, open1mm.FlattenCloseHeightMm, 6);

        // Tonnage interlock locks when machine capacity < F_hem (532 kN > 400 kN)
        var locked = HemmingAndBumpPlanner.PlanTwoStageHem(
            "CLOSED_HEM", 2.0, 1000.0, s235, 16.0, 0.0, 0.38, machineMaxTonnageKn: 400.0);
        Assert.False(locked.TonnageSafetyApproved);
        Assert.Contains(locked.SafetyWarnings, w => w.Contains("HEM_TONNAGE_OVERLOAD_LOCK", StringComparison.Ordinal));

        // Low ductility Al5052 triggers P33 crack risk warning on Closed Hem
        var alHem = HemmingAndBumpPlanner.PlanTwoStageHem("CLOSED_HEM", 2.0, 500.0, MaterialConstitutiveCatalog.Al5052, 16.0);
        Assert.True(alHem.CrackRiskWarning);
        Assert.Contains(alHem.SafetyWarnings, w => w.Contains("HEM_CRACK_RISK", StringComparison.Ordinal));
    }

    [Fact]
    public void Oracle_T07_3_To_T07_5_OneTrialJacobian_MatchesP35Table10Under001Mm_SignConvention_AndSecant()
    {
        var profile = MachineProfileState.CreateDefaultDualY1Y2("PB-JAC") with
        {
            LeftDatum = new AxisDatum(120.0, 0.0, -1),
            RightDatum = new AxisDatum(120.0, 0.0, -1),
        };

        // P35_YuGuan2021 Table 10 (#1 HC220YD, #2 HC220YD, #8 Al5182): B_V=12, Rp=1.0, Rd=1.5, ad=88 deg
        var rows = new[]
        {
            ("HC220YD #1", 0.66, 97.745, 96.0, 4.460, 4.578 - 4.460, 0.1223),
            ("HC220YD #2", 0.66, 101.520, 100.0, 4.252, 4.364 - 4.252, 0.1026),
            ("Al5182 #8", 1.20, 106.470, 104.0, 3.835, 3.990 - 3.835, 0.1485),
        };
        foreach (var (name, tMm, betaMeas, betaTgt, dTrial, dP35, dOracle) in rows)
        {
            var r = JacobianAngleCorrectionSolver.ComputeOneTrialCorrection(new(
                $"OBS-{name}", name, "LOT-P35", dTrial, betaMeas, betaTgt,
                DieOpeningVMm: 12.0, DieShoulderRadiusMm: 1.5, DieAngleDeg: 88.0,
                PunchTipRadiusMm: 1.0, ThicknessMm: tMm, MachineProfile: profile));

            // Canonical sign convention: Target - Measured < 0 (underbent) -> DeltaDepthY > 0 (punch deeper!)
            Assert.Equal(betaTgt - betaMeas, r.AngleErrorCoreDeg, 6);
            Assert.True(r.AngleErrorCoreDeg < 0.0);
            Assert.True(r.DeltaDepthYMm > 0.0);
            Assert.InRange(Math.Abs(r.DeltaDepthYMm - dOracle), 0.0, 1e-3);
            Assert.True(Math.Abs(r.DeltaDepthYMm - dP35) < 0.010, $"{name} diff {Math.Abs(r.DeltaDepthYMm - dP35):F4} >= 0.01 mm");
            Assert.Equal(JacobianAngleCorrectionSolver.MethodAnalyticalJacobian, r.MethodUsed);
            Assert.InRange(Math.Abs(r.DeltaY1Mm - (-r.DeltaDepthYMm)), 0.0, 1e-9); // Sign=-1 moves Y1 downward
            Assert.Equal(r.DeltaY1Mm, r.DeltaY2Mm, 9);
        }

        // T07-5: Small angle error (+0.01 deg) returns 0.0 mm WITHIN_TOL — never P35 Eq. 15 blowup (1.204 mm)!
        var tiny = JacobianAngleCorrectionSolver.ComputeOneTrialCorrection(new(
            "OBS-TINY", "S235JR", "LOT-1", 6.60, 90.01, 90.0, 16.0, 2.0, 85.0, 2.0, 2.0, profile));
        Assert.Equal(0.0, tiny.DeltaDepthYMm, 9);
        Assert.Equal(JacobianAngleCorrectionSolver.MethodWithinTolerance, tiny.MethodUsed);
        double p35Eq15Blowup = 0.41426 * 2.0 * Math.Pow(16.0 / 2.0, 0.01508) * Math.Pow(659.0 / 220000.0, 0.0285)
            * Math.Pow(235.0 / 220000.0, 0.0302) * Math.Pow(0.22, 0.00994) * Math.Pow(0.01, -0.1584);
        Assert.True(p35Eq15Blowup > 1.0); // Proof of unnormalized P35 Eq. 15 blowup (~1.204 mm)

        // 2-Trial Secant interpolation eliminates material model bias
        var secant = JacobianAngleCorrectionSolver.ComputeOneTrialCorrection(new(
            "OBS-SEC", "S235JR", "LOT-1", 6.60, 91.0, 90.0, 16.0, 2.0, 85.0, 2.0, 2.0, profile,
            PreviousTrialDepthYMm: 6.40, PreviousMeasuredAngleBetaDeg: 93.0));
        Assert.Equal(JacobianAngleCorrectionSolver.MethodSecant2Trial, secant.MethodUsed);
        Assert.InRange(Math.Abs(secant.DeltaDepthYMm - 0.10), 0.0, 1e-6);

        // Safety clamp +/-1.5 mm guards against operator typo (e.g. entering 135° instead of 95°)
        var typo = JacobianAngleCorrectionSolver.ComputeOneTrialCorrection(new(
            "OBS-TYPO", "S235JR", "LOT-1", 6.60, 135.0, 90.0, 16.0, 2.0, 85.0, 2.0, 2.0, profile));
        Assert.True(typo.ClampedBySafetyBound);
        Assert.Equal(JacobianAngleCorrectionSolver.MaxSingleStepDeltaDepthMm, typo.DeltaDepthYMm, 6);
    }

    [Fact]
    public void DfmAndEffortEstimator_EvaluatesAllFourBenDfmQuadrants_AndCycleTime()
    {
        var stepOk = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 400.0, 90.0, 16.0, 2.0, 85.0, 2.0, 85.0, MaterialConstitutiveCatalog.S235Jr));
        var okRes = DfmAndEffortEstimator.Evaluate(new(
            2.0, 220.0, 400.0, false, false, true,
            [stepOk, stepOk], [50.0, 50.0], [false, true], [1, 2], TotalOperatorWalkMm: 600.0));
        Assert.True(okRes.GeometricFeasible && okRes.ConfigurationFeasible);
        Assert.Equal(1, okRes.PredictedPartFlips);
        Assert.Equal(1, okRes.PredictedToolChanges);
        Assert.True(okRes.EstimatedBendTimeSec > 10.0);
        Assert.InRange(okRes.DfmScore0To100, 70, 100);

        var badStep = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 400.0, 90.0, 16.0, 2.0, 88.0, 2.0, 85.0, MaterialConstitutiveCatalog.S235Jr));
        var badRes = DfmAndEffortEstimator.Evaluate(new(
            2.0, 220.0, 400.0, Has2DSelfOverlap: true, false, false,
            [badStep], [8.0], [false], [1]));
        Assert.False(badRes.GeometricFeasible);
        Assert.False(badRes.ConfigurationFeasible);
        Assert.True(badRes.DfmScore0To100 <= 20);
        Assert.Contains(badRes.Diagnostics, d => d.Contains("DIE_BOTTOMING_INTERLOCK", StringComparison.Ordinal));
    }
}

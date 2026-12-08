using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Xunit;

namespace Pressbrake.Calculation.Tests;

/// <summary>
/// 100% C# xUnit port of <c>docs/step-sheet-metal-papers/tools/verify_formulas.py</c> Topic 06
/// plus Aerens &amp; P31 Tables 3–4 HSS Unit-Moment verification (<c>&lt;= 1e-3</c> oracle tolerance).
/// </summary>
public sealed class AirBendingPhysicsOracleTests
{
    private static readonly MachineProfileState DualDatum120 =
        MachineProfileState.CreateDefaultDualY1Y2("PB-CNC-U6") with
        {
            LeftDatum = new AxisDatum(120.0, 0.0, -1),
            RightDatum = new AxisDatum(120.0, 0.0, -1),
            MaxForceTon = 100.0,
        };

    [Fact]
    public void Oracle_T06_1_To_T06_3_CanonicalS235_Die85Ok_Die88BottomingInterlock_Datum_AndCrowning()
    {
        var s235 = MaterialConstitutiveCatalog.S235Jr;
        var res90 = AirBendingPhysicsSolver.EvaluateAtLoadedAngle(16.0, 2.0, 85.0, 2.0, 2.0, 1000.0, 90.0, s235);
        Assert.InRange(Math.Abs(res90.PunchDepthMm - 6.3947), 0.0, 1e-3);
        Assert.InRange(Math.Abs(res90.UnitMomentSigmaAMpa - res90.UnitMomentSwiftSimplifiedMpa), 0.0, 3.0);

        // T06-1: Compensated S235 with 85-deg die -> AIR_BEND_OK
        var comp85 = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 1000.0, 90.0, 16.0, 2.0, 85.0, 2.0, 85.0, s235,
            ToolMaxLoadKnPerM: 1100.0, MachineMaxTonnageKn: 1000.0,
            MachineProfile: DualDatum120, CrowningEnabled: true, CrowningGainMmPerTonPerM: 0.015));

        Assert.Equal(AirBendingPhysicsSolver.RegimeSmallRadius3Pt, comp85.Regime);
        Assert.False(comp85.DieBottomingInterlock);
        Assert.False(comp85.PunchAngleCollision);
        Assert.False(comp85.TonnageOverloadLock);
        Assert.False(comp85.ElasticOnlyUnload);

        Assert.InRange(Math.Abs(comp85.ShoulderSpanWMm - 17.7600), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.UnitMomentSigmaAMpa - 142.181977), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.ForceBdcKn - 140.215691), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.ForcePeakStrokeKn - 157.265828), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.ForceShopEstimateKn - 133.00), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.PredictedSpringbackDeg - 2.661446), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.LoadedAngleBetaDeg - 87.338554), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.PunchDepthMm - 6.612970), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.AngleSensitivityDegPerMm - 12.034215), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.VorkovDinVMm!.Value - (-3.325688)), 0.0, 1e-3);
        Assert.True(comp85.BendAllowanceIsoMm > 0.0 && comp85.BendDeductionIsoMm > 0.0);
        Assert.InRange(Math.Abs(comp85.BendDeductionIsoMm!.Value - (-comp85.VorkovDinVMm.Value)), 0.0, 1e-9);

        // Two equivalent d_Y forms identity check (verify_formulas.py L417-419)
        double thComp = ((180.0 - comp85.LoadedAngleBetaDeg) * 0.5) * (Math.PI / 180.0);
        double dyAlt = (comp85.ShoulderSpanWMm * 0.5 - 6.0 * Math.Sin(thComp)) * Math.Tan(thComp) + 6.0 * (1.0 - Math.Cos(thComp));
        Assert.InRange(Math.Abs(comp85.PunchDepthMm - dyAlt), 0.0, 1e-9);

        // T06-2(a): Datum Y1/Y2 mapping (Y0=120, D0=0, Sign=-1 -> 113.3870 mm)
        Assert.InRange(Math.Abs(comp85.MachineY1Mm!.Value - 113.3870), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.MachineY2Mm!.Value - 113.3870), 0.0, 1e-3);

        // T06-3: Crowning V = 0.2145 mm & Euler-Bernoulli δ_bend = 0.1916 mm + Timoshenko shear > 0
        Assert.InRange(Math.Abs(comp85.CrowningTargetMm - 0.2145), 0.0, 1e-3);
        Assert.InRange(Math.Abs(comp85.BeamDeflectionBendingMm - 0.1916), 0.0, 1e-3);
        Assert.True(comp85.TimoshenkoShearDeflectionMm > 0.0);
        Assert.Equal(comp85.BeamDeflectionBendingMm + comp85.TimoshenkoShearDeflectionMm, comp85.BeamDeflectionTotalMm, 9);

        // T06-2(b): Safety Proof — Die 88° MUST trigger DIE_BOTTOMING_INTERLOCK (β_load = 87.348° < 88°) & recommend 85° die!
        var comp88 = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 1000.0, 90.0, 16.0, 2.0, 88.0, 2.0, 85.0, s235,
            DieRecommender: (_, _) => ("DIE-V16-85", "Wila OZU-013 V16 85° H60")));
        Assert.True(comp88.DieBottomingInterlock);
        Assert.True(comp88.LoadedAngleBetaDeg < 88.0);
        Assert.InRange(Math.Abs(comp88.LoadedAngleBetaDeg - 87.347799), 0.0, 1e-3);
        Assert.Equal("DIE-V16-85", comp88.RecommendedDieId);
        Assert.Contains(comp88.SafetyWarnings, w => w.Contains("DIE_BOTTOMING_INTERLOCK", StringComparison.Ordinal));

        // Verify No-Scale deflection compensation & LearnedSpringbackDeltaDeg betaPrime consistency
        var noScale = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 1000.0, 90.0, 16.0, 2.0, 85.0, 2.0, 85.0, s235,
            MachineProfile: DualDatum120, FeedbackMode: YFeedbackModeKind.WithoutLinearScaleServoOaOb,
            ComplianceMmPerTon: 0.015, LearnedSpringbackDeltaDeg: 1.5));
        Assert.True(noScale.NoScaleDeflectionMm > 0.15);
        Assert.InRange(Math.Abs(noScale.UnloadedAngleBetaPrimeDeg - 90.0), 0.0, 1e-3);
    }

    [Fact]
    public void Oracle_T06_4_HssLargeRadius_Acute35PeakForce387x_Obtuse175Guard_AndAllEdgeMaterials()
    {
        // (a) Strenx 700 MC HSS large radius (P31 Fig. 22): Swift tensile + Aerens + Tables 3 & 4 Unit Moment
        var s700 = MaterialConstitutiveCatalog.Strenx700Mc;
        var hssSwift = AirBendingPhysicsSolver.EvaluateAtLoadedAngle(
            60.0, 5.0, 86.0, 30.0, 4.0, 1000.0, 90.0, s700, hardeningModeOverride: MaterialConstitutiveCatalog.ModeSwift);
        Assert.InRange(Math.Abs(hssSwift.ForceBdcKn - 997.510004), 0.0, 1e-3);
        Assert.InRange(Math.Abs(hssSwift.PredictedSpringbackDeg - 11.860088), 0.0, 1e-3);

        var hss4Pt = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 4.0, 1000.0, 90.0, 60.0, 5.0, 60.0, 30.0, 60.0, s700,
            ToolMaxLoadKnPerM: 2000.0, MachineMaxTonnageKn: 2000.0,
            HardeningModeOverride: MaterialConstitutiveCatalog.ModeAerensUmTable4));
        Assert.Equal(AirBendingPhysicsSolver.RegimeLargeRadius4Pt, hss4Pt.Regime);
        Assert.Equal(MaterialConstitutiveCatalog.ModeAerensUmTable4, hss4Pt.UnitMomentModelUsed);
        Assert.True(hss4Pt.EffectiveDieOpeningMm < hss4Pt.ShoulderSpanWMm);

        // Verify P31 Table 2 (Aerens tensile), Table 3 (Swift UM), Table 4 (Aerens UM) on Strenx 700 & 1300
        double eps625 = 4.0 / (2.0 * (30.0 + 2.0)); // 0.0625 (Fig. 10 & Fig. 11)
        var (um700T3, _) = MaterialConstitutiveCatalog.EvaluateUnitMoment(eps625, s700, MaterialConstitutiveCatalog.ModeSwiftUmTable3);
        var (um700T4, _) = MaterialConstitutiveCatalog.EvaluateUnitMoment(eps625, s700, MaterialConstitutiveCatalog.ModeAerensUmTable4);
        var (um700Aer, _) = MaterialConstitutiveCatalog.EvaluateUnitMoment(eps625, s700, MaterialConstitutiveCatalog.ModeAerensTensile);
        Assert.InRange(um700T3, 210.0, 230.0);
        Assert.InRange(um700T4, 215.0, 235.0);
        Assert.InRange(um700Aer, 200.0, 260.0);

        var s1300 = MaterialConstitutiveCatalog.Strenx1300;
        var (um1300T3, _) = MaterialConstitutiveCatalog.EvaluateUnitMoment(eps625, s1300, MaterialConstitutiveCatalog.ModeSwiftUmTable3);
        var (um1300T4, _) = MaterialConstitutiveCatalog.EvaluateUnitMoment(eps625, s1300, MaterialConstitutiveCatalog.ModeAerensUmTable4);
        Assert.InRange(um1300T3, 420.0, 445.0);
        Assert.InRange(um1300T4, 445.0, 452.0); // P31 Fig. 11 plateau at 450 MPa

        // (b) Acute 35° bend: F_BDC = 37.80 kN vs F_peak = 146.17 kN (3.87x!) -> tonnage interlock catches F_peak!
        var s235 = MaterialConstitutiveCatalog.S235Jr;
        var acute35Eval = AirBendingPhysicsSolver.EvaluateAtLoadedAngle(16.0, 2.0, 30.0, 1.0, 2.0, 1000.0, 35.0, s235);
        double fPeak35 = AirBendingPhysicsSolver.ScanPeakStrokeForceKn(35.0, 16.0, 2.0, 30.0, 1.0, 2.0, 1000.0, s235);
        Assert.InRange(Math.Abs(acute35Eval.ForceBdcKn - 37.799368), 0.0, 1e-3);
        Assert.InRange(Math.Abs(fPeak35 - 146.166703), 0.0, 1e-3);
        Assert.True(fPeak35 / acute35Eval.ForceBdcKn > 3.86);

        var acuteLock = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 2.0, 1000.0, 38.0, 16.0, 2.0, 30.0, 1.0, 28.0, s235,
            ToolMaxLoadKnPerM: 100.0, MachineMaxTonnageKn: 100.0));
        Assert.True(acuteLock.TonnageOverloadLock);
        Assert.Contains(acuteLock.SafetyWarnings, w => w.Contains("TONNAGE_OVERLOAD_LOCK", StringComparison.Ordinal));

        // (c) Obtuse 175° Strenx 700 -> β' >= 180° -> ElasticOnlyUnload guarded (null R_BA, null v_Vorkov!)
        var obtuse = AirBendingPhysicsSolver.EvaluateAtLoadedAngle(
            60.0, 5.0, 86.0, 30.0, 4.0, 1000.0, 175.0, s700, hardeningModeOverride: MaterialConstitutiveCatalog.ModeSwift);
        Assert.True(obtuse.ElasticOnlyUnload);
        Assert.True(obtuse.UnloadedAngleBetaPrimeDeg >= 180.0);
        Assert.Null(obtuse.UnloadedRadiusRbaMm);
        Assert.Null(obtuse.VorkovDinVMm);

        // (d) Exact <= 1e-3 assertions for all 4 verify_formulas.py edge cases: t=0.5, t=10, Al5052, Strenx 1300 (e0=0)
        (AirBendingPhysicsRequest Req, double ExpBl, double ExpSb, double ExpDy, double ExpF)[] cases =
        [
            (new(1, 0.5, 1000.0, 90.0, 4.0, 0.6, 85.0, 0.6, 85.0, s235), 87.345254, 2.654746, 1.609562, 37.422008),
            (new(2, 10.0, 1000.0, 90.0, 80.0, 8.0, 85.0, 8.0, 85.0, s235, ToolMaxLoadKnPerM: 2000, MachineMaxTonnageKn: 2000), 87.322595, 2.677405, 33.943138, 664.129988),
            (new(3, 2.0, 1000.0, 90.0, 16.0, 2.0, 80.0, 2.0, 80.0, MaterialConstitutiveCatalog.Al5052), 85.301444, 4.698556, 6.841172, 82.763772),
            (new(4, 4.0, 1000.0, 90.0, 60.0, 5.0, 60.0, 20.0, 60.0, s1300, ToolMaxLoadKnPerM: 2500, MachineMaxTonnageKn: 2500, HardeningModeOverride: MaterialConstitutiveCatalog.ModeSwift), 64.218319, 25.781681, 26.848292, 787.768660),
        ];
        foreach (var (req, expBl, expSb, expDy, expF) in cases)
        {
            var r = AirBendingPhysicsSolver.SolveCompensated(req);
            Assert.False(r.DieBottomingInterlock);
            Assert.InRange(Math.Abs(r.LoadedAngleBetaDeg - expBl), 0.0, 1e-3);
            Assert.InRange(Math.Abs(r.PredictedSpringbackDeg - expSb), 0.0, 1e-3);
            Assert.InRange(Math.Abs(r.PunchDepthMm - expDy), 0.0, 1e-3);
            Assert.InRange(Math.Abs(r.ForceBdcKn - expF), 0.0, 1e-3);
            Assert.True(double.IsFinite(r.AngleSensitivityDegPerMm));
        }
    }

    [Fact]
    public void Oracle_T06_5_DeVinEiDrop16Pct_And_T06_6_P34SignTypoProof_AndVtGuards()
    {
        // T06-5: P26_DeVin1996 Eqs. 14-19 (s=2, Rm=4, eps_ep=0.0015 -> 0.8410 in [0.84, 1.00])
        double eiRatio = AirBendingBeamAndDeVin.ComputeDeVinEiDropRatio(2.0, 4.0, 0.0015);
        Assert.InRange(eiRatio, 0.840, 0.842);

        // T06-6: P34 Eq. 2 '+' sign typo proof (w=16, t=2, Rp=Rd=2, 90 deg -> exact 5.5147 vs typo 10.4853 = +4.9706 mm!)
        double exactDy = AirBendingPhysicsSolver.ComputePunchDepthY(16.0, 2.0, 2.0, 2.0, 90.0);
        double typoP34 = (16.0 / 2.0) / Math.Tan(Math.PI / 4.0)
            + (2.0 + 2.0 + 2.0) * (1.0 - Math.Sin(Math.PI / 4.0)) / Math.Sin(Math.PI / 4.0);
        Assert.InRange(Math.Abs(exactDy - 5.5147), 0.0, 1e-3);
        Assert.InRange(Math.Abs((typoP34 - exactDy) - 4.9706), 0.0, 1e-3);

        // V/t domain warnings (<6 and >12) & Polymer film offset
        var vtSmall = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 3.0, 500.0, 90.0, 12.0, 1.5, 85.0, 1.0, 85.0, MaterialConstitutiveCatalog.S235Jr));
        Assert.Contains(vtSmall.SafetyWarnings, w => w.StartsWith("VT_TOO_SMALL", StringComparison.Ordinal));

        var vtLarge = AirBendingPhysicsSolver.SolveCompensated(new AirBendingPhysicsRequest(
            1, 1.0, 500.0, 90.0, 16.0, 2.0, 85.0, 1.0, 85.0, MaterialConstitutiveCatalog.S235Jr));
        Assert.Contains(vtLarge.SafetyWarnings, w => w.StartsWith("VT_TOO_LARGE", StringComparison.Ordinal));
    }
}

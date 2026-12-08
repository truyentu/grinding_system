using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Xunit;
using Xunit.Abstractions;

namespace Pressbrake.Calculation.Tests;

public sealed class CalculationSafetyR3Tests(ITestOutputHelper output)
{
    private static string ResolveReferenceCasesJsonPath()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir is not null; dir = dir.Parent)
            if (File.Exists(Path.Combine(dir.FullName, "docs", "calculation-reference-cases.json"))) return Path.Combine(dir.FullName, "docs", "calculation-reference-cases.json");
        throw new FileNotFoundException("Could not locate docs/calculation-reference-cases.json above AppContext.BaseDirectory.");
    }

    private static double ParseRationalOrNumber(JsonElement elem)
    {
        if (elem.ValueKind == JsonValueKind.Number) return elem.GetDouble();
        var p = (elem.GetString() ?? throw new InvalidOperationException("Missing expected value.")).Split('/');
        return p.Length == 2 ? double.Parse(p[0], CultureInfo.InvariantCulture) / double.Parse(p[1], CultureInfo.InvariantCulture) : double.Parse(p[0], CultureInfo.InvariantCulture);
    }

    private static MaterialSnapshot DemoMaterial() => new(DemoCalibrationCatalog.DefaultS235MaterialId, "S235JR", 1, 420.0, 210.0, 0.44, false, true, "DEMO");
    private static PunchSnapshot DemoPunch() => new(DemoCalibrationCatalog.DefaultStdPunchId, "P88", 1, 120.0, 1.0, 88.0, 50.0, true, "CATALOG");
    private static DieSnapshot DemoDie() => new(DemoCalibrationCatalog.DefaultV24DieId, "V24-88", 1, 24.0, 60.0, 2.0, 88.0, 80.0, true, "CATALOG");
    private static MachineProfileState CalibratedDualProfile() => MachineProfileState.CreateDefaultDualY1Y2(DemoCalibrationCatalog.DefaultMachineId) with { LeftDatum = new AxisDatum(100.0, 2.0, 1), RightDatum = new AxisDatum(250.0, 0.0, -1) };
    private static BendSnapshot SampleBend(string id = "bend-1", double targetAngle = 90.0, BendCalculationDto? calc = null) => new(id, targetAngle, 1000.0, 40.0, 0.0, 100.0, 900.0, 50.0, 10.0, 200, Calculation: calc);

    [Fact, Trait("SafetyGroup", "Unit")]
    public void Unit_GoldenReferenceCases_M01_Through_M05_CloseAllFiveCasesWithinDemoTolerance()
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(ResolveReferenceCasesJsonPath()));
        double tol = doc.RootElement.GetProperty("numerical_demo_tolerance").GetDouble();
        var goldenTable = DemoCalibrationCatalog.CreateGoldenReferenceTable();
        var closedIds = new HashSet<string>(StringComparer.Ordinal);
        foreach (var item in doc.RootElement.GetProperty("cases").EnumerateArray())
        {
            var id = item.GetProperty("id").GetString()!; var inputs = item.GetProperty("inputs");
            if (id is "M01" or "M02")
            {
                var eval = goldenTable.InverseDepth(inputs.GetProperty("angle").GetDouble());
                Assert.True(eval.Outcome == TableEvalOutcome.Ok && Math.Abs(eval.Value!.Value - ParseRationalOrNumber(item.GetProperty("expected_depth"))) <= tol);
                closedIds.Add(id);
            }
            else if (id == "M03")
            {
                Assert.True(Math.Abs(GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(inputs.GetProperty("V").GetDouble(), inputs.GetProperty("alpha").GetDouble()) - ParseRationalOrNumber(item.GetProperty("expected_depth"))) <= tol);
                closedIds.Add(id);
            }
            else if (id == "M04")
            {
                double expectedTotal = ParseRationalOrNumber(item.GetProperty("expected_total"));
                var obs = new AngleObservation("obs-m04", "part-golden", "bend-golden", 1, goldenTable.Key.DatasetRevision, inputs.GetProperty("target").GetDouble(), inputs.GetProperty("measured").GetDouble(), MeasuredLocations.Center, inputs.GetProperty("applied").GetDouble(), inputs.GetProperty("nominal").GetDouble());
                var previewRes = AngleCorrectionCalculator.PreviewCommon(obs, goldenTable, currentInputRevision: 1);
                Assert.True(previewRes.Outcome == CorrectionOutcome.Ok && Math.Abs(previewRes.Preview!.DeltaDepthMm - expectedTotal) <= tol && Math.Abs(previewRes.Preview.CandidateDepthMm - (20.0 / 3.0)) <= tol && Math.Abs(previewRes.Preview.ReplacementTotalCorrectionMm - expectedTotal) <= tol);
                closedIds.Add(id);
            }
            else if (id == "M05")
            {
                var stepRes = StepBendExpander.PreviewAndExpand(SampleBend("bend-m05", 180.0 - inputs.GetProperty("turn").GetDouble()), StepBendExpander.UniformCircularToken, inputs.GetProperty("radius").GetDouble(), inputs.GetProperty("count").GetInt32(), 1.0, "GRP-M05", goldenTable);
                Assert.True(stepRes.Outcome == StepExpandOutcome.Ok && stepRes.ChordPitchMm.HasValue && Math.Abs(stepRes.ChordPitchMm.Value - ParseRationalOrNumber(item.GetProperty("expected_pitch"))) <= tol);
                closedIds.Add(id);
            }
        }
        Assert.Equal(["M01", "M02", "M03", "M04", "M05"], closedIds.OrderBy(x => x, StringComparer.Ordinal).ToArray());
    }

    [Fact, Trait("SafetyGroup", "Unit")]
    public void Unit_AngleCorrectionCalculator_EnforcesSingleSide_DualSide_Bounds_LedgerIdempotency_Reset_Copy_AndThicknessLock()
    {
        var table = DemoCalibrationCatalog.CreateS235Thickness3MmV24Table();
        var golden = DemoCalibrationCatalog.CreateGoldenReferenceTable();
        Assert.Throws<DomainException>(() => new AngleObservation("", "p1", "b1", 1, 1, 90.0, 92.0, MeasuredLocations.Center, 9.1, 9.1));
        Assert.Throws<DomainException>(() => new AngleObservation("o1", "p1", "b1", 1, 1, 90.0, 92.0, "BAD_LOC", 9.1, 9.1));
        Assert.Throws<DomainException>(() => new AngleObservation("o1", "p1", "b1", 1, 1, 180.0, 92.0, MeasuredLocations.Center, 9.1, 9.1));

        var zeroMinTable = new MonotoneCalibrationTable(DemoCalibrationCatalog.GoldenReferenceKey, [new(0.0, 150.0), new(6.0, 90.0)]);
        Assert.Equal(CorrectionOutcome.OutOfDomain, AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-z", "p1", "b1", 1, 1, 150.0, 120.0, MeasuredLocations.Center, 3.0, 3.0), zeroMinTable, 1).Outcome);

        var leftOnly = new AngleObservation("obs-left-solo", "p1", "b1", 1, 1, 90.0, 93.0, MeasuredLocations.LeftY1, 9.1, 9.1);
        Assert.Equal(CorrectionOutcome.SingleSideTiltForbidden, AngleCorrectionCalculator.PreviewCommon(leftOnly, table, 1).Outcome);

        var centerObs = new AngleObservation("obs-c1", "p1", "b1", 2, 1, 90.0, 95.0, MeasuredLocations.Center, 9.1, 9.1);
        Assert.Equal(CorrectionOutcome.StaleRevision, AngleCorrectionCalculator.PreviewCommon(centerObs, table, currentInputRevision: 1).Outcome);
        Assert.Equal(CorrectionOutcome.OutOfDomain, AngleCorrectionCalculator.PreviewCommon(centerObs with { MeasuredUnloadedAngleDeg = 45.0 }, table, 2).Outcome);
        Assert.Equal(CorrectionOutcome.OutOfDomain, AngleCorrectionCalculator.PreviewCommon(centerObs with { ObservedAppliedDepthMm = 13.4 }, table, 2).Outcome);
        Assert.Equal(CorrectionOutcome.ExceedsSafetyBound, AngleCorrectionCalculator.PreviewCommon(centerObs, table, 2, maxAbsTotalCorrectionMm: 0.1).Outcome);

        var validCommon = AngleCorrectionCalculator.PreviewCommon(centerObs, table, 2);
        var validCommonDup = AngleCorrectionCalculator.PreviewCommon(centerObs, table, 2);
        Assert.True(validCommon.Outcome == CorrectionOutcome.Ok && validCommon.Preview == validCommonDup.Preview && validCommon.Preview!.GetHashCode() == validCommonDup.Preview!.GetHashCode());

        var leftObs = new AngleObservation("obs-L1", "p1", "b1", 2, 1, 90.0, 93.0, MeasuredLocations.LeftY1, 9.1, 9.1);
        var rightObs = new AngleObservation("obs-R1", "p1", "b1", 2, 1, 90.0, 91.5, MeasuredLocations.RightY2, 9.1, 9.1);
        Assert.Equal(CorrectionOutcome.DualSideRequiresDualProfile, AngleCorrectionCalculator.PreviewDualSide(leftObs, rightObs, MachineProfileKind.SingleY, table, 2).Outcome);
        Assert.Equal(CorrectionOutcome.InvalidMeasurement, AngleCorrectionCalculator.PreviewDualSide(leftObs, leftObs with { MeasuredLocation = MeasuredLocations.RightY2 }, MachineProfileKind.DualY1Y2, table, 2).Outcome);

        var dualOk = AngleCorrectionCalculator.PreviewDualSide(leftObs, rightObs, MachineProfileKind.DualY1Y2, table, 2, maxAbsTotalCorrectionMm: 5.0, maxAllowedTiltMm: 0.5);
        Assert.True(dualOk.Outcome == CorrectionOutcome.Ok && dualOk.Preview!.Y1IndepCorrMm != dualOk.Preview.Y2IndepCorrMm && dualOk.Preview.ReplacementTotalCorrectionMm == 0.0);
        Assert.Equal(CorrectionOutcome.ExceedsSafetyBound, AngleCorrectionCalculator.PreviewDualSide(leftObs, rightObs with { ObservationId = "obs-R2", MeasuredUnloadedAngleDeg = 105.0 }, MachineProfileKind.DualY1Y2, table, 2, 5.0, 0.5).Outcome);

        var simCalc = new BendCalculationDto(CalculationStatus.CalculatedSim, 90.0, 9.1, 107.1, 240.9, null, null, []);
        var bend = SampleBend("b1", 90.0, simCalc);
        var ledger = new AngleCorrectionCalculator.ObservationLedger();

        Assert.Equal(CorrectionOutcome.StaleRevision, ledger.ApplyAtomic(validCommon.Preview!, bend, currentInputRevision: 99, currentDatasetRevision: 1).Outcome);
        var applied = ledger.ApplyAtomic(validCommon.Preview!, bend, currentInputRevision: 2, currentDatasetRevision: 1);
        Assert.True(applied.Outcome == CorrectionOutcome.Ok && applied.UpdatedBend!.ConsumedObservationId == "obs-c1" && applied.UpdatedBend.Calculation!.Status == CalculationStatus.Stale);
        var replay = ledger.ApplyAtomic(validCommon.Preview!, applied.UpdatedBend, currentInputRevision: 50, currentDatasetRevision: 9);
        Assert.True(replay.Outcome == CorrectionOutcome.IdempotentReplay && replay.AppliedDto == applied.AppliedDto);

        var col1 = AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-eq", "p1", "b1", 1, 1, 90.0, 90.0, MeasuredLocations.Center, 6.1, 6.0), golden, 1);
        var col2 = AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-eq", "p1", "b1", 1, 1, 90.0, 105.0, MeasuredLocations.Center, 5.1, 6.0), golden, 1);
        var dualCol1 = AngleCorrectionCalculator.PreviewDualSide(new("obs-dL", "p1", "b1", 1, 1, 90.0, 90.0, MeasuredLocations.LeftY1, 6.1, 6.0), new("obs-dR", "p1", "b1", 1, 1, 90.0, 90.0, MeasuredLocations.RightY2, 6.0, 6.0), MachineProfileKind.DualY1Y2, golden, 1);
        var dualCol2 = AngleCorrectionCalculator.PreviewDualSide(new("obs-dL", "p1", "b1", 1, 1, 90.0, 105.0, MeasuredLocations.LeftY1, 5.1, 6.0), new("obs-dR", "p1", "b1", 1, 1, 90.0, 90.0, MeasuredLocations.RightY2, 6.0, 6.0), MachineProfileKind.DualY1Y2, golden, 1);
        Assert.Equal(CorrectionOutcome.Ok, ledger.ApplyAtomic(col1.Preview!, bend, 1, 1).Outcome);
        Assert.Equal(CorrectionOutcome.ObservationAlreadyConsumed, ledger.ApplyAtomic(col2.Preview!, bend, 1, 1).Outcome);
        Assert.Equal(CorrectionOutcome.Ok, ledger.ApplyAtomic(dualCol1.Preview!, bend, 1, 1).Outcome);
        Assert.Equal(CorrectionOutcome.ObservationAlreadyConsumed, ledger.ApplyAtomic(dualCol2.Preview!, bend, 1, 1).Outcome);

        var fifoLedger = new AngleCorrectionCalculator.ObservationLedger(maxCapacity: 2);
        for (int k = 1; k <= 5; k++)
            Assert.Equal(CorrectionOutcome.Ok, fifoLedger.ApplyAtomic(AngleCorrectionCalculator.PreviewCommon(new AngleObservation($"obs-fifo-{k}", "p1", "b1", 1, 1, 90.0, 92.0, MeasuredLocations.Center, 9.1, 9.1), table, 1).Preview!, bend, 1, 1).Outcome);

        var dualApplied = ledger.ApplyAtomic(dualOk.Preview!, bend, 2, 1);
        Assert.True(dualApplied.Outcome == CorrectionOutcome.Ok && dualApplied.UpdatedBend!.ConsumedObservationId == "obs-L1+obs-R1");
        Assert.Equal(CorrectionOutcome.InvalidMeasurement, AngleCorrectionCalculator.CopyCorrectionToTarget(applied.UpdatedBend, applied.UpdatedBend, table).Outcome);
        Assert.Equal(CorrectionOutcome.InvalidMeasurement, AngleCorrectionCalculator.CopyCorrectionToTarget(dualApplied.UpdatedBend, SampleBend("b2", 105.0), table).Outcome);

        var resetBend = AngleCorrectionCalculator.ResetCorrection(applied.UpdatedBend with { Calculation = simCalc });
        Assert.True(resetBend.DepthCorrectionMm == 0.0 && resetBend.AngleCorrectionDeg == 0.0 && resetBend.Y1IndepCorrMm is null && resetBend.Y2IndepCorrMm is null && resetBend.ConsumedObservationId == "obs-c1" && resetBend.Calculation!.Status == CalculationStatus.Stale);

        var boundarySrc = SampleBend("b-src-edge", 90.0) with { DepthCorrectionMm = (0.2 - 9.1) - 5e-13 };
        var boundaryCopy = AngleCorrectionCalculator.CopyCorrectionToTarget(boundarySrc, SampleBend("b2", 90.0, simCalc), table);
        Assert.True(boundaryCopy.Outcome == CorrectionOutcome.Ok && boundaryCopy.UpdatedTargetBend!.ConsumedObservationId == "COPIED_FROM:b-src-edge");
        var engine = new BendCalculationEngine(DemoCalibrationCatalog.CreateDefault());
        var calcCopied = engine.Calculate(new BendCalculationRequest("p1", "b2", 1, CalibratedDualProfile(), DemoMaterial(), DemoCalibrationCatalog.DefaultS235Lot, 3.0, DemoPunch(), DemoDie(), 90.0, 1000.0, AppliedDepthOffsetMm: boundaryCopy.UpdatedTargetBend.DepthCorrectionMm));
        Assert.Equal(CalculationStatus.CalculatedSim, calcCopied.Status);

        var copyOut = AngleCorrectionCalculator.CopyCorrectionToTarget(applied.UpdatedBend with { DepthCorrectionMm = 5.0 }, SampleBend("b3", 60.0), table);
        Assert.True(copyOut.Outcome == CorrectionOutcome.OutOfDomain && copyOut.UpdatedTargetBend is null);
        Assert.Equal(CorrectionOutcome.ThicknessCorrectionLocked, AngleCorrectionCalculator.ProposeThicknessCorrection(3.15));
    }

    [Fact, Trait("SafetyGroup", "Unit")]
    public void Unit_StepBendExpander_EnforcesModelToken_Sentinel99MaxSolver_MinPitch_SmallAngleGate_AndCleanSubBends()
    {
        var table = DemoCalibrationCatalog.CreateS235Thickness3MmV24Table();
        var parent = SampleBend("B1", 90.0, new BendCalculationDto(CalculationStatus.CalculatedSim, 90.0, 9.1, 100.0, 240.0, null, null, []))
            with { AngleCorrectionDeg = -1.5, DepthCorrectionMm = 0.25, Y1IndepCorrMm = 0.1, Y2IndepCorrMm = -0.1, ConsumedObservationId = "obs-old", RepeatCount = 4 };

        Assert.Equal(StepExpandOutcome.ModelMissing, StepBendExpander.PreviewAndExpand(parent, "PARABOLIC_SPLINE", 50.0, 3, 2.0, "GRP-1", table).Outcome);
        Assert.Equal(StepExpandOutcome.InvalidInput, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 50.0, 0, 2.0, "GRP-1", table).Outcome);
        Assert.Equal(StepExpandOutcome.InvalidInput, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 50.0, 100, 2.0, "GRP-1", table).Outcome);
        Assert.Equal(StepExpandOutcome.InvalidInput, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 50.0, 3, 2.0, " ", table).Outcome);
        Assert.Equal(StepExpandOutcome.PitchTooSmall, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 10.0, 10, 5.0, "GRP-1", table).Outcome);
        Assert.Equal(StepExpandOutcome.UnsupportedSmallAngleDomain, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 500.0, 90, 1.0, "GRP-1", table).Outcome);

        var max10 = StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 100.0, 99, minPitchMm: 15.0, "GRP-MAX", table);
        Assert.True(max10.Outcome == StepExpandOutcome.Ok && max10.SubBends.Count == 10 && max10.ChordPitchMm!.Value >= 15.0);
        var wideTable = new MonotoneCalibrationTable(DemoCalibrationCatalog.GoldenReferenceKey, [new(0.05, 179.5), new(13.5, 60.0)]);
        var max98 = StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 100.0, 99, minPitchMm: 0.1, "GRP-CAP98", wideTable);
        Assert.True(max98.Outcome == StepExpandOutcome.Ok && max98.SubBends.Count == 98);
        Assert.Equal(StepExpandOutcome.PitchTooSmall, StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 100.0, 99, minPitchMm: 200.0, "GRP-NONE", table).Outcome);

        var ok = StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 50.0, 3, minPitchMm: 5.0, "GRP-ARC-01", table);
        var okDup = StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 50.0, 3, minPitchMm: 5.0, "GRP-ARC-01", table);
        Assert.True(ok.Outcome == StepExpandOutcome.Ok && ok == okDup && ok.GetHashCode() == okDup.GetHashCode() && ok.SubBends.Count == 3);
        for (int i = 0; i < 3; i++)
        {
            var sub = ok.SubBends[i];
            Assert.True(sub.BendId == $"B1-STEP-{i + 1}" && sub.StepGroupId == "GRP-ARC-01" && sub.RepeatCount == 1);
            Assert.Equal(150.0, sub.TargetAngleDeg, 9);
            Assert.Equal(parent.BackgaugeXMm + i * ok.ChordPitchMm!.Value, sub.BackgaugeXMm, 9);
            Assert.True(sub.AngleCorrectionDeg == 0.0 && sub.DepthCorrectionMm == 0.0 && sub.Y1IndepCorrMm is null && sub.Y2IndepCorrMm is null && sub.ConsumedObservationId is null && sub.Calculation is null);
        }
    }

    [Fact, Trait("SafetyGroup", "Property")]
    public async Task Property_AngleCorrection_DatumSign_StepGeometry_And_ConcurrentLedgerAtomicity()
    {
        var table = DemoCalibrationCatalog.CreateS235Thickness3MmV24Table();
        double nominalDepth = table.InverseDepth(90.0).Value!.Value;
        for (int ti = 0; ti < 10; ti++)
        {
            double targetAngle = table.MinAngleDeg + (table.MaxAngleDeg - table.MinAngleDeg) * ti / 9.0;
            for (int mi = 0; mi < 10; mi++)
            {
                double measuredAngle = table.MinAngleDeg + (table.MaxAngleDeg - table.MinAngleDeg) * mi / 9.0;
                var obs = new AngleObservation($"prop-{ti}-{mi}", "p-prop", "b-prop", 1, table.Key.DatasetRevision, targetAngle, measuredAngle, MeasuredLocations.Center, table.InverseDepth(measuredAngle).Value!.Value, nominalDepth);
                var preview = AngleCorrectionCalculator.PreviewCommon(obs, table, currentInputRevision: 1, maxAbsTotalCorrectionMm: 20.0);
                Assert.Equal(CorrectionOutcome.Ok, preview.Outcome);
                var fwd = table.ForwardAngle(preview.Preview!.CandidateDepthMm);
                Assert.True(fwd.Outcome == TableEvalOutcome.Ok && Math.Abs(fwd.Value!.Value - targetAngle) <= 1e-9);
            }
        }

        var dualProfile = CalibratedDualProfile();
        for (int s = 0; s < 50; s++)
        {
            var m1 = DatumAxisMapper.MapDepthToMachineY(s * 0.25, dualProfile);
            var m2 = DatumAxisMapper.MapDepthToMachineY(s * 0.25 + 0.15, dualProfile);
            Assert.True(m2.TargetYLeftMm!.Value > m1.TargetYLeftMm!.Value && m2.TargetYRightMm!.Value < m1.TargetYRightMm!.Value);
        }

        var parent = SampleBend("b-step-prop", 90.0);
        double prevChord = double.PositiveInfinity;
        for (int n = 1; n <= 30; n++)
        {
            var res = StepBendExpander.PreviewAndExpand(parent, StepBendExpander.UniformCircularToken, 120.0, n, minPitchMm: 0.1, "GRP-PROP", table);
            Assert.True(res.Outcome == StepExpandOutcome.Ok && Math.Abs(n * res.SubDeflectionDeltaDeg!.Value - res.TurnAngleBetaDeg!.Value) <= 1e-11 && res.ChordPitchMm!.Value < res.ArcIncrementMm!.Value && res.ChordPitchMm.Value < prevChord);
            prevChord = res.ChordPitchMm.Value;
        }

        var raceLedger = new AngleCorrectionCalculator.ObservationLedger();
        var prevA = AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-race", "p1", "b-step-prop", 1, 1, 90.0, 92.0, MeasuredLocations.Center, 9.1, 9.1), table, 1).Preview!;
        var prevB = AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-race", "p1", "b-step-prop", 1, 1, 90.0, 94.0, MeasuredLocations.Center, 9.1, 9.1), table, 1).Preview!;
        using var startGate = new ManualResetEventSlim(false);
        var tasks = Enumerable.Range(0, 24).Select(idx => Task.Run(() => { var chosen = idx % 2 == 0 ? prevA : prevB; startGate.Wait(); return (chosen.RequestDigest, Result: raceLedger.ApplyAtomic(chosen, parent, 1, 1)); })).ToArray();
        startGate.Set();
        var outcomes = await Task.WhenAll(tasks);
        var winners = outcomes.Where(x => x.Result.Outcome == CorrectionOutcome.Ok).ToArray();
        Assert.Single(winners);
        Assert.Equal(11, outcomes.Count(x => x.RequestDigest == winners[0].RequestDigest && x.Result.Outcome == CorrectionOutcome.IdempotentReplay));
        Assert.Equal(12, outcomes.Count(x => x.RequestDigest != winners[0].RequestDigest && x.Result.Outcome == CorrectionOutcome.ObservationAlreadyConsumed));
    }

    [Fact, Trait("SafetyGroup", "Fuzz")]
    public void Fuzz_Deterministic2500Iterations_AcrossAllSixCalculationComponents_ZeroUnhandledExceptions_AndAllOutputsFinite()
    {
        var rng = new Random(20261122);
        double[] extremes = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -0.0, double.Epsilon, -double.Epsilon, 1e-200, -1e-200, 1e200, -1e200, double.MaxValue, double.MinValue, 3.0, 9.1, 24.0, 90.0, 92.0, 100.0, 179.999999, 180.0, -45.0];
        string[] tokens = ["", " ", "\t", DemoCalibrationCatalog.DefaultS235Lot, MeasuredLocations.Center, MeasuredLocations.LeftY1, MeasuredLocations.RightY2, StepBendExpander.UniformCircularToken, "SPLINE_UNKNOWN"];
        int[] stepCounts = [-50, -1, 0, 1, 2, 15, 98, 99, 100, int.MaxValue, int.MinValue];
        double NextVal() => rng.Next(4) < 3 ? extremes[rng.Next(extremes.Length)] : rng.NextDouble() * 190.0 - 5.0;
        double? NextNull() => rng.Next(5) == 0 ? null : NextVal();

        var s235Table = DemoCalibrationCatalog.CreateS235Thickness3MmV24Table();
        var engine = new BendCalculationEngine(DemoCalibrationCatalog.CreateDefault());
        var profile = CalibratedDualProfile(); var mat = DemoMaterial(); var punch = DemoPunch(); var die = DemoDie();
        var baseBend = SampleBend("b-fuzz", 90.0);
        var ledger = new AngleCorrectionCalculator.ObservationLedger();
        int domainGuardHits = 0, validCalcHits = 0, validDualPreviewHits = 0;

        for (int iter = 0; iter < 2500; iter++)
        {
            try
            {
                var tbl = new MonotoneCalibrationTable(DemoCalibrationCatalog.GoldenReferenceKey, [new(NextVal(), NextVal()), new(NextVal(), NextVal())]);
                var f = tbl.ForwardAngle(NextVal());
                if (f.Value.HasValue) Assert.True(double.IsFinite(f.Value.Value));
            }
            catch (DomainException) { domainGuardHits++; }

            var fwdRef = s235Table.ForwardAngle(NextVal()); var invRef = s235Table.InverseDepth(NextVal());
            Assert.True((!fwdRef.Value.HasValue || double.IsFinite(fwdRef.Value.Value)) && (!invRef.Value.HasValue || double.IsFinite(invRef.Value.Value)));

            var force = AirBendingForceEstimator.Estimate(NextNull(), NextNull(), NextNull(), NextNull(), NextNull(), NextNull(), NextNull(), rng.Next(2) == 0);
            Assert.True((!force.ForceN.HasValue || double.IsFinite(force.ForceN.Value)) && (!force.ForceTon.HasValue || double.IsFinite(force.ForceTon.Value)));

            double dVal = NextVal();
            try
            {
                var mapped = DatumAxisMapper.MapDepthToMachineY(NextVal(), profile with { LeftDatum = new AxisDatum(double.IsFinite(dVal) ? dVal : 100.0, 0.0, rng.Next(2) == 0 ? 1 : -1) });
                Assert.True((!mapped.TargetYLeftMm.HasValue || double.IsFinite(mapped.TargetYLeftMm.Value)) && (!mapped.TargetYRightMm.HasValue || double.IsFinite(mapped.TargetYRightMm.Value)));
            }
            catch (DomainException) { domainGuardHits++; }

            var calcDto = engine.Calculate(new BendCalculationRequest("p-f", "b-f", 1, rng.Next(8) == 0 ? null : profile, mat, tokens[rng.Next(tokens.Length)],
                rng.Next(3) == 0 ? 3.0 : NextNull(), punch, die, rng.Next(3) == 0 ? 90.0 : NextNull(), rng.Next(3) == 0 ? 1000.0 : NextNull(), rng.Next(3) == 0 ? 0.0 : NextVal(), rng.Next(2) == 0));
            if (calcDto.Status == CalculationStatus.CalculatedSim) validCalcHits++;
            Assert.True((!calcDto.PenetrationDepthMm.HasValue || double.IsFinite(calcDto.PenetrationDepthMm.Value)) && (!calcDto.UnloadedAngleDeg.HasValue || double.IsFinite(calcDto.UnloadedAngleDeg.Value)));

            Assert.Equal(CorrectionOutcome.ThicknessCorrectionLocked, AngleCorrectionCalculator.ProposeThicknessCorrection(NextVal()));
            Assert.True(double.IsFinite(AngleCorrectionCalculator.ResetCorrection(baseBend).DepthCorrectionMm));
            var srcCopy = baseBend with { BendId = rng.Next(4) == 0 ? "b-fuzz" : "b-src", DepthCorrectionMm = double.IsFinite(dVal) ? dVal : 1e100 };
            var copyRes = AngleCorrectionCalculator.CopyCorrectionToTarget(srcCopy, baseBend, s235Table);
            if (copyRes.UpdatedTargetBend is not null) Assert.True(double.IsFinite(copyRes.UpdatedTargetBend.DepthCorrectionMm));

            try
            {
                var obs = new AngleObservation($"obs-{iter % 40}", "p-f", "b-f", rng.Next(3), 1, NextVal(), NextVal(), tokens[rng.Next(tokens.Length)], NextVal(), NextVal());
                var prev = AngleCorrectionCalculator.PreviewCommon(obs, s235Table, 1, NextVal());
                if (prev.Preview is not null)
                {
                    Assert.True(double.IsFinite(prev.Preview.CandidateDepthMm) && prev.Preview.CandidateDepthMm > 0.0 && double.IsFinite(prev.Preview.ReplacementTotalCorrectionMm));
                    var app = ledger.ApplyAtomic(prev.Preview, baseBend with { BendId = "b-f" }, 1, 1);
                    if (app.UpdatedBend is not null) Assert.True(double.IsFinite(app.UpdatedBend.DepthCorrectionMm));
                }
            }
            catch (DomainException) { domainGuardHits++; }

            try
            {
                bool structured = rng.Next(3) != 0;
                var dLeft = new AngleObservation($"obs-L-{iter % 60}", "p-f", "b-f", 1, 1, structured ? 90.0 : NextVal(), structured ? 88.0 + rng.NextDouble() * 4.0 : NextVal(), structured ? MeasuredLocations.LeftY1 : tokens[rng.Next(tokens.Length)], structured ? 9.1 : NextVal(), 9.1);
                var dRight = new AngleObservation($"obs-R-{iter % 60}", "p-f", structured ? "b-f" : "b-other", 1, 1, dLeft.TargetUnloadedAngleDeg, structured ? 88.0 + rng.NextDouble() * 4.0 : NextVal(), structured ? MeasuredLocations.RightY2 : tokens[rng.Next(tokens.Length)], structured ? 9.1 : NextVal(), dLeft.NominalDepthMm);
                var dual = AngleCorrectionCalculator.PreviewDualSide(dLeft, dRight, structured ? MachineProfileKind.DualY1Y2 : (MachineProfileKind)rng.Next(4), s235Table, 1, structured ? 5.0 : NextVal(), structured ? 0.6 : NextVal());
                if (dual.Outcome == CorrectionOutcome.Ok && dual.Preview is not null)
                {
                    validDualPreviewHits++;
                    Assert.True(double.IsFinite(dual.Preview.Y1IndepCorrMm!.Value) && double.IsFinite(dual.Preview.Y2IndepCorrMm!.Value));
                    var dualApp = ledger.ApplyAtomic(dual.Preview, baseBend with { BendId = "b-f" }, 1, 1);
                    if (dualApp.UpdatedBend is not null) Assert.True(double.IsFinite(dualApp.UpdatedBend.Y1IndepCorrMm!.Value) && double.IsFinite(dualApp.UpdatedBend.Y2IndepCorrMm!.Value));
                }
            }
            catch (DomainException) { domainGuardHits++; }

            var fuzzyParent = double.IsFinite(dVal) && dVal >= 0.0 ? baseBend with { BackgaugeXMm = dVal } : baseBend;
            var stepRes = StepBendExpander.PreviewAndExpand(fuzzyParent, tokens[rng.Next(tokens.Length)], NextVal(), stepCounts[rng.Next(stepCounts.Length)], NextVal(), tokens[rng.Next(tokens.Length)], s235Table);
            if (stepRes.ChordPitchMm.HasValue) Assert.True(double.IsFinite(stepRes.ChordPitchMm.Value));
            for (int si = 0; si < stepRes.SubBends.Count; si++) Assert.True(double.IsFinite(stepRes.SubBends[si].TargetAngleDeg) && double.IsFinite(stepRes.SubBends[si].BackgaugeXMm));
        }
        output.WriteLine($"[Fuzz R3] Completed 2500 deterministic iterations (seed=20261122): domainGuardHits={domainGuardHits}, validCalcHits={validCalcHits}, validDualPreviewHits={validDualPreviewHits}, unhandledExceptions=0");
        Assert.True(domainGuardHits > 0 && validCalcHits > 0 && validDualPreviewHits > 0);
    }

    // === [4/4] [Timing-Resource] ===

    [Fact, Trait("SafetyGroup", "Timing-Resource")]
    public void TimingResource_10000FullCalculationCycles_Under5000Ms_AndUnder4096BytesPerCycle()
    {
        var engine = new BendCalculationEngine(DemoCalibrationCatalog.CreateDefault());
        var table = DemoCalibrationCatalog.CreateS235Thickness3MmV24Table();
        var profile = CalibratedDualProfile(); var mat = DemoMaterial(); var punch = DemoPunch(); var die = DemoDie();
        var parentBend = SampleBend("b-perf", 90.0);

        double RunSingleCycle(int i)
        {
            double angle = 85.0 + (i % 20) * 0.5;
            var calc = engine.Calculate(new BendCalculationRequest("p-perf", "b-perf", 1, profile, mat, DemoCalibrationCatalog.DefaultS235Lot, 3.0, punch, die, angle, 1000.0));
            var corr = AngleCorrectionCalculator.PreviewCommon(new AngleObservation("obs-perf", "p-perf", "b-perf", 1, 1, angle, angle + 1.5, MeasuredLocations.Center, 9.1, 9.1), table, 1);
            var step = StepBendExpander.PreviewAndExpand(parentBend, StepBendExpander.UniformCircularToken, 80.0, 3, 2.0, "GRP-PERF", table);
            return (calc.PenetrationDepthMm ?? 0.0) + (corr.Preview?.ReplacementTotalCorrectionMm ?? 0.0) + (step.ChordPitchMm ?? 0.0);
        }

        double sink = 0.0;
        for (int w = 0; w < 200; w++) sink += RunSingleCycle(w);
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();

        long allocBefore = GC.GetAllocatedBytesForCurrentThread();
        var sw = Stopwatch.StartNew();
        const int cycles = 10_000;
        for (int i = 0; i < cycles; i++) sink += RunSingleCycle(i);
        sw.Stop();
        long totalBytes = GC.GetAllocatedBytesForCurrentThread() - allocBefore;
        double elapsedMs = sw.Elapsed.TotalMilliseconds, bytesPerCycle = (double)totalBytes / cycles;

        output.WriteLine($"[Timing-Resource R3] cycles={cycles}, elapsedMs={elapsedMs:F2} ms ({elapsedMs / cycles:F5} ms/cycle), totalAlloc={totalBytes} B ({bytesPerCycle:F1} B/cycle), sink={sink:F2}");
        Assert.True(double.IsFinite(sink) && elapsedMs < 5000.0 && bytesPerCycle < 4096.0);
    }
}

using System.Globalization;
using System.Text.Json;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Xunit;

namespace Pressbrake.Calculation.Tests;

public sealed class CalculationCoreTests
{
    private static string ResolveReferenceCasesJsonPath()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir is not null; dir = dir.Parent)
        {
            var candidate = Path.Combine(dir.FullName, "docs", "calculation-reference-cases.json");
            if (File.Exists(candidate)) return candidate;
        }
        throw new FileNotFoundException("Could not locate docs/calculation-reference-cases.json above AppContext.BaseDirectory.");
    }

    private static double ParseRationalOrNumber(JsonElement elem)
    {
        if (elem.ValueKind == JsonValueKind.Number) return elem.GetDouble();
        var parts = (elem.GetString() ?? throw new InvalidOperationException("Missing expected value.")).Split('/');
        return parts.Length == 2
            ? double.Parse(parts[0], CultureInfo.InvariantCulture) / double.Parse(parts[1], CultureInfo.InvariantCulture)
            : double.Parse(parts[0], CultureInfo.InvariantCulture);
    }

    private static MaterialSnapshot DemoMaterial(string id = DemoCalibrationCatalog.DefaultS235MaterialId, double uts = 420.0, string kind = "DEMO")
        => new(id, "S235JR", 1, uts, 210.0, 0.44, false, true, kind);
    private static PunchSnapshot DemoPunch(string id = DemoCalibrationCatalog.DefaultStdPunchId, double? maxLoad = 50.0, bool usable = true)
        => new(id, "P88", 1, 120.0, 1.0, 88.0, maxLoad, usable, "CATALOG");
    private static DieSnapshot DemoDie(string id = DemoCalibrationCatalog.DefaultV24DieId, double vMm = 24.0, double? maxLoad = 80.0, bool usable = true)
        => new(id, "V24-88", 1, vMm, 60.0, 2.0, 88.0, maxLoad, usable, "CATALOG");
    private static MachineProfileState CalibratedDualProfile(string machineId = DemoCalibrationCatalog.DefaultMachineId)
        => MachineProfileState.CreateDefaultDualY1Y2(machineId) with { LeftDatum = new AxisDatum(100.0, 2.0, 1), RightDatum = new AxisDatum(250.0, 0.0, -1) };

    [Fact]
    public void GoldenReferenceCases_M01_M02_M03_MatchJsonWithinDemoTolerance()
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(ResolveReferenceCasesJsonPath()));
        double tol = doc.RootElement.GetProperty("numerical_demo_tolerance").GetDouble();
        Assert.Equal(1e-9, tol);

        var goldenTable = DemoCalibrationCatalog.CreateDefault().Find(DemoCalibrationCatalog.GoldenReferenceKey);
        Assert.NotNull(goldenTable);

        int matched = 0;
        foreach (var item in doc.RootElement.GetProperty("cases").EnumerateArray())
        {
            var id = item.GetProperty("id").GetString();
            var inputs = item.GetProperty("inputs");
            if (id is "M01" or "M02")
            {
                double expected = ParseRationalOrNumber(item.GetProperty("expected_depth"));
                var eval = goldenTable.InverseDepth(inputs.GetProperty("angle").GetDouble());
                Assert.True(eval.Outcome == TableEvalOutcome.Ok && eval.Value.HasValue && Math.Abs(eval.Value.Value - expected) <= tol);
                if (id == "M02") Assert.Equal(6.0, eval.Value.Value);
                matched++;
            }
            else if (id == "M03")
            {
                double expected = ParseRationalOrNumber(item.GetProperty("expected_depth"));
                double actual = GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(inputs.GetProperty("V").GetDouble(), inputs.GetProperty("alpha").GetDouble());
                Assert.True(Math.Abs(actual - expected) <= tol);
                matched++;
            }
        }
        Assert.Equal(3, matched);
        Assert.Equal(0.0, GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(24.0, 180.0));
        Assert.Equal("INVALID_GEOMETRIC_INPUT", Assert.Throws<DomainException>(() => GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(0.0, 90.0)).ErrorCode);
        Assert.Equal("INVALID_GEOMETRIC_INPUT", Assert.Throws<DomainException>(() => GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(24.0, 0.0)).ErrorCode);
        Assert.Equal("INVALID_GEOMETRIC_INPUT", Assert.Throws<DomainException>(() => GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(24.0, 181.0)).ErrorCode);
        Assert.Equal("INVALID_GEOMETRIC_INPUT", Assert.Throws<DomainException>(() => GeometricAirBendReference.ComputeIdealZeroThicknessDepthMm(double.NaN, 90.0)).ErrorCode);
    }

    [Fact]
    public void MonotoneCalibrationTable_Enforces200PointMonotonicity_InverseRoundTrip_NoExtrapolation_AndKnotGuards()
    {
        Assert.True(CalibrationKnot.ToDeflectionThetaDeg(180.0) == 0.0 && CalibrationKnot.ToDeflectionThetaDeg(90.0) == 90.0);
        Assert.Throws<DomainException>(() => CalibrationKnot.ToDeflectionThetaDeg(0.0));
        Assert.Throws<DomainException>(() => CalibrationKnot.ToDeflectionThetaDeg(180.1));

        foreach (var table in new[] { DemoCalibrationCatalog.CreateGoldenReferenceTable(), DemoCalibrationCatalog.CreateS235Thickness3MmV24Table() })
        {
            double prevD = double.NegativeInfinity, prevAlpha = double.PositiveInfinity;
            for (int i = 0; i < 200; i++)
            {
                double d = table.MinDepthMm + (table.MaxDepthMm - table.MinDepthMm) * i / 199.0;
                var fwd = table.ForwardAngle(d);
                Assert.True(fwd.Outcome == TableEvalOutcome.Ok && fwd.Value.HasValue);
                if (i > 0) Assert.True(d > prevD && fwd.Value.Value < prevAlpha);
                var inv = table.InverseDepth(fwd.Value.Value);
                Assert.True(inv.Outcome == TableEvalOutcome.Ok && inv.Value.HasValue && Math.Abs(inv.Value.Value - d) <= 1e-12);
                prevD = d; prevAlpha = fwd.Value.Value;
            }
            Assert.Equal(TableEvalOutcome.OutOfDomain, table.ForwardAngle(table.MinDepthMm - 1e-6).Outcome);
            Assert.Equal(TableEvalOutcome.OutOfDomain, table.ForwardAngle(table.MaxDepthMm + 1e-6).Outcome);
            Assert.Equal(TableEvalOutcome.OutOfDomain, table.InverseDepth(table.MinAngleDeg - 1e-6).Outcome);
            Assert.Equal(TableEvalOutcome.OutOfDomain, table.InverseDepth(table.MaxAngleDeg + 1e-6).Outcome);
            Assert.Equal(TableEvalOutcome.InvalidInput, table.ForwardAngle(double.NaN).Outcome);
            Assert.Equal(TableEvalOutcome.InvalidInput, table.InverseDepth(0.0).Outcome);
            Assert.Equal(TableEvalOutcome.InvalidInput, table.InverseDepth(180.5).Outcome);
        }

        var key = DemoCalibrationCatalog.GoldenReferenceKey;
        Assert.Equal("CALIBRATION_NON_MONOTONE", Assert.Throws<DomainException>(() => new MonotoneCalibrationTable(key, [new(4.0, 120.0), new(4.0, 90.0)])).ErrorCode);
        Assert.Equal("CALIBRATION_NON_MONOTONE", Assert.Throws<DomainException>(() => new MonotoneCalibrationTable(key, [new(6.0, 120.0), new(5.0, 90.0)])).ErrorCode);
        Assert.Equal("CALIBRATION_NON_MONOTONE", Assert.Throws<DomainException>(() => new MonotoneCalibrationTable(key, [new(4.0, 90.0), new(6.0, 90.0)])).ErrorCode);
        Assert.Equal("CALIBRATION_NON_MONOTONE", Assert.Throws<DomainException>(() => new MonotoneCalibrationTable(key, [new(4.0, 90.0), new(6.0, 100.0)])).ErrorCode);
        Assert.Throws<DomainException>(() => new MonotoneCalibrationTable(key, [new(4.0, 120.0)]));

        var mutableList = new List<CalibrationKnot> { new(4.0, 120.0), new(6.0, 90.0) };
        var immutableTable = new MonotoneCalibrationTable(key, mutableList);
        mutableList[0] = new(1.0, 170.0);
        Assert.Equal(4.0, immutableTable.MinDepthMm);
    }

    [Fact]
    public void CalibrationCatalog_StrictlyIsolatesDemoFromPhysicalVerified_AndBlocksCrossThicknessOrLotLookup()
    {
        var catalog = DemoCalibrationCatalog.CreateDefault();
        var engine = new BendCalculationEngine(catalog);
        var baseReq = new BendCalculationRequest("part-1", "bend-1", 1, CalibratedDualProfile(), DemoMaterial(), DemoCalibrationCatalog.DefaultS235Lot, 3.0, DemoPunch(), DemoDie(), 90.0, 1000.0);

        Assert.Equal(CalculationStatus.CalculatedSim, engine.Calculate(baseReq).Status);
        Assert.Null(catalog.Find(DemoCalibrationCatalog.S235Thickness3MmV24Key with { Kind = CalibrationDatasetKind.PhysicalVerified }));
        Assert.Equal(CalculationStatus.NeedsCalibration, engine.Calculate(baseReq with { RequiredDatasetKind = CalibrationDatasetKind.PhysicalVerified }).Status);
        Assert.Equal(CalculationStatus.NeedsCalibration, engine.Calculate(baseReq with { ThicknessMm = 4.0 }).Status);
        Assert.Equal(CalculationStatus.NeedsCalibration, engine.Calculate(baseReq with { MaterialLot = "LOT-OTHER" }).Status);
        Assert.Equal(CalculationStatus.NeedsCalibration, engine.Calculate(baseReq with { Die = DemoDie("DIE-V16", 16.0) }).Status);

        var k1 = new CalibrationKey("M1", "Mat", "L1", 0.1 + 0.2, "D1", "P1", 1, CalibrationDatasetKind.Demo);
        var k2 = DemoCalibrationCatalog.S235Thickness3MmV24Key with { MachineId = "M1", MaterialId = "Mat", MaterialLot = "L1", ThicknessMm = 0.3, DieId = "D1", PunchId = "P1" };
        Assert.True(k1 == k2 && k1.GetHashCode() == k2.GetHashCode() && k2 != (k2 with { ThicknessMm = 0.30001 }));

        var physKey = DemoCalibrationCatalog.S235Thickness3MmV24Key with { Kind = CalibrationDatasetKind.PhysicalVerified };
        var customCat = new InMemoryCalibrationCatalog([new MonotoneCalibrationTable(physKey, [new(2.0, 150.0), new(9.0, 90.0)])]);
        var mismatchDemoMat = new BendCalculationEngine(customCat).Calculate(baseReq with { RequiredDatasetKind = CalibrationDatasetKind.PhysicalVerified });
        Assert.True(mismatchDemoMat.Status == CalculationStatus.NeedsCalibration && mismatchDemoMat.Diagnostics.Contains("DATASET_KIND_MISMATCH"));
        var mismatchPhysMat = engine.Calculate(baseReq with { Material = DemoMaterial(kind: "PHYSICAL_VERIFIED"), RequiredDatasetKind = CalibrationDatasetKind.Demo });
        Assert.True(mismatchPhysMat.Status == CalculationStatus.NeedsCalibration && mismatchPhysMat.Diagnostics.Contains("DATASET_KIND_MISMATCH"));
        Assert.Equal(CalculationStatus.CalculatedSim, new BendCalculationEngine(customCat).Calculate(baseReq with { Material = DemoMaterial(kind: "PHYSICAL_VERIFIED"), RequiredDatasetKind = CalibrationDatasetKind.PhysicalVerified }).Status);
    }

    [Fact]
    public void DatumAxisMapper_And_BendCalculationEngine_EnforceSignMapping_MissingDatumNull_SingleY_AndSixStateAlgebra()
    {
        var dual = CalibratedDualProfile();
        var mapped = DatumAxisMapper.MapDepthToMachineY(9.1, dual);
        Assert.True(Math.Abs(mapped.TargetYLeftMm!.Value - 107.1) <= 1e-9 && Math.Abs(mapped.TargetYRightMm!.Value - 240.9) <= 1e-9 && mapped.Diagnostics.Count == 0);

        var mappedMissing = DatumAxisMapper.MapDepthToMachineY(9.1, MachineProfileState.CreateDefaultDualY1Y2("M1"));
        var mappedMissing2 = new DatumMappingResult(null, null, ["DATUM_LEFT_MISSING", "DATUM_RIGHT_MISSING"]);
        Assert.True(mappedMissing.TargetYLeftMm is null && mappedMissing.TargetYRightMm is null);
        Assert.True(mappedMissing == mappedMissing2 && mappedMissing.GetHashCode() == mappedMissing2.GetHashCode());

        var singleY = MachineProfileState.CreateDefaultSingleY("M1") with { LeftDatum = new AxisDatum(100.0, 0.0, -1) };
        var mappedSingle = DatumAxisMapper.MapDepthToMachineY(9.1, singleY);
        Assert.True(Math.Abs(mappedSingle.TargetYLeftMm!.Value - 90.9) <= 1e-9 && mappedSingle.TargetYRightMm is null && mappedSingle.Diagnostics.Count == 0);

        var mappedOverflow = DatumAxisMapper.MapDepthToMachineY(1e308, singleY with { LeftDatum = new AxisDatum(double.MaxValue, 0.0, 1) });
        Assert.True(mappedOverflow.TargetYLeftMm is null && mappedOverflow.Diagnostics.Contains("DATUM_LEFT_OVERFLOW"));

        var engine = new BendCalculationEngine(DemoCalibrationCatalog.CreateDefault());
        var req = new BendCalculationRequest("p1", "b1", 1, dual, DemoMaterial(), DemoCalibrationCatalog.DefaultS235Lot, 3.0, DemoPunch(), DemoDie(), 90.0, 1000.0);
        var staleIn = engine.Calculate(req with { CurrentInputRevision = 2 });
        var staleProf = engine.Calculate(req with { CurrentProfileRevision = 99 });
        Assert.True(staleIn.Status == CalculationStatus.Stale && staleIn.Diagnostics.Contains("STALE_REVISION_MISMATCH"));
        Assert.True(staleProf.Status == CalculationStatus.Stale && staleProf.Diagnostics.Contains("STALE_REVISION_MISMATCH"));
        Assert.Equal(CalculationStatus.NeedsData, engine.Calculate(req with { MaterialLot = " " }).Status);
        Assert.Equal(CalculationStatus.NeedsData, engine.Calculate(req with { TargetAngleDeg = null }).Status);
        Assert.Equal(CalculationStatus.Invalid, engine.Calculate(req with { TargetAngleDeg = 180.0 }).Status);
        Assert.Equal(CalculationStatus.Invalid, engine.Calculate(req with { TargetAngleDeg = 0.0 }).Status);
        Assert.Equal(CalculationStatus.Invalid, engine.Calculate(req with { AppliedDepthOffsetMm = double.NaN }).Status);
        Assert.Equal(CalculationStatus.Invalid, engine.Calculate(req with { AppliedDepthOffsetMm = double.PositiveInfinity }).Status);
        Assert.Equal(CalculationStatus.Invalid, engine.Calculate(req with { Punch = PunchSnapshot.CreateDxfDraft("p-dxf", "Draft") }).Status);
        Assert.Equal(CalculationStatus.OutOfDomain, engine.Calculate(req with { TargetAngleDeg = 45.0 }).Status);

        var effOut = engine.Calculate(req with { AppliedDepthOffsetMm = 10.0 });
        Assert.True(effOut.Status == CalculationStatus.OutOfDomain && effOut.Diagnostics.Contains("EFFECTIVE_DEPTH_OUT_OF_DOMAIN"));

        var sim = engine.Calculate(req with { AppliedDepthOffsetMm = 1.05 });
        Assert.True(sim.Status == CalculationStatus.CalculatedSim && sim.CrowningMm is null);
        Assert.Equal(10.15, sim.PenetrationDepthMm!.Value, 9);
        Assert.Equal(82.5, sim.UnloadedAngleDeg!.Value, 9);

        var part = new PartAggregate(new SavedPartSnapshot("p1", "Bracket", 1, 3.0, DemoMaterial(), DemoPunch(), DemoDie(), "VI", [new BendSnapshot("b1", 90.0, 1000.0, 40.0, 0.0, 100.0, 900.0, 50.0, 10.0, 200)]));
        Assert.True(part.TryAttachCalculation("b1", part.InputRevision, part.BoundProfileRevision, sim));
    }

    [Fact]
    public void AirBendingForceEstimator_ComputesExactAdvisoryMath_Warnings_ToolLimits_AndRemainsIndependentFromAngleDepth()
    {
        var adv = AirBendingForceEstimator.Estimate(420.0, 1000.0, 3.0, 24.0, machineLimitTon: 12.0, punchMaxLoadTonPerM: 15.0, dieMaxLoadTonPerM: null, isEccentricOrSegmented: true);
        double expectedTon = 209.475 / AirBendingForceEstimator.GravityNPerKgf;
        Assert.True(adv.StrengthDefinition == AirBendingForceEstimator.UtStrengthDefinition && adv.Badge == ForceAdvisoryDto.RequiredBadge && adv.ToolLimitTonPerMeter is null);
        Assert.Equal(209_475.0, adv.ForceN!.Value, 9);
        Assert.Equal(209.475, adv.ForcePerLengthNPerMm!.Value, 9);
        Assert.Equal(expectedTon, adv.ForceTon!.Value, 9);
        Assert.Equal(expectedTon, adv.ToolLoadTonPerMeter!.Value, 9);
        Assert.DoesNotContain("FORCE_DOMAIN_WARNING", adv.Warnings);
        Assert.Contains("FORCE_ECCENTRIC_OR_SEGMENTED_WARNING", adv.Warnings);
        Assert.Contains("FORCE_EXCEEDS_MACHINE_LIMIT", adv.Warnings);
        Assert.Contains("TOOL_LIMIT_UNKNOWN", adv.Warnings);
        Assert.Contains("FORCE_EXCEEDS_TOOL_LIMIT", adv.Warnings);

        var bothTools = AirBendingForceEstimator.Estimate(420.0, 1000.0, 3.0, 15.0, 30.0, 50.0, 35.0);
        Assert.True(bothTools.ToolLimitTonPerMeter == 35.0 && bothTools.Warnings.Contains("FORCE_DOMAIN_WARNING") && !bothTools.Warnings.Contains("TOOL_LIMIT_UNKNOWN"));
        Assert.Contains("FORCE_DOMAIN_WARNING", AirBendingForceEstimator.Estimate(420.0, 1000.0, 3.0, 42.0, 30.0, 50.0, 35.0).Warnings);
        Assert.Contains("FORCE_MISSING_INPUT", AirBendingForceEstimator.Estimate(null, 1000.0, 3.0, 24.0, 12.0, 50.0, 80.0).Warnings);
        Assert.Contains("FORCE_INVALID_INPUT", AirBendingForceEstimator.Estimate(420.0, -5.0, 3.0, 24.0, 12.0, 50.0, 80.0).Warnings);
        var badToolLoad = AirBendingForceEstimator.Estimate(420.0, 1000.0, 3.0, 24.0, 12.0, 0.0, double.NaN);
        Assert.True(badToolLoad.ForceN is null && badToolLoad.ToolLimitTonPerMeter is null && badToolLoad.Warnings.Contains("FORCE_INVALID_INPUT"));
        Assert.Contains("FORCE_NUMERIC_OVERFLOW", AirBendingForceEstimator.Estimate(1e308, 1e308, 3.0, 1.0, 12.0, 50.0, 80.0).Warnings);
        var underflow = AirBendingForceEstimator.Estimate(420.0, 1000.0, 1e-200, 24.0, 12.0, 50.0, 80.0);
        Assert.True(underflow.ForceN is null && underflow.Warnings.Contains("FORCE_NUMERIC_OVERFLOW"));

        var engine = new BendCalculationEngine(DemoCalibrationCatalog.CreateDefault());
        var noCal = engine.Calculate(new BendCalculationRequest("p1", "b1", 1, CalibratedDualProfile(), DemoMaterial(), "MISSING-LOT", 3.0, DemoPunch(), DemoDie(), 90.0, 1000.0));
        Assert.True(noCal.Status == CalculationStatus.NeedsCalibration && noCal.CrowningMm is null && Math.Abs(noCal.ForceAdvisory!.ForceN!.Value - 209_475.0) <= 1e-9);
    }
}

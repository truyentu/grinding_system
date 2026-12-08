using System.Collections.ObjectModel;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

public enum CalibrationDatasetKind { Demo = 1, PhysicalVerified = 2 }

public enum TableEvalOutcome { Ok = 1, InvalidInput = 2, OutOfDomain = 3 }

public sealed record TableEvalResult(TableEvalOutcome Outcome, double? Value, string? DiagnosticCode);

public sealed record CalibrationKey(
    string MachineId, string MaterialId, string MaterialLot, double ThicknessMm,
    string DieId, string PunchId, long DatasetRevision, CalibrationDatasetKind Kind)
{
    public string MachineId { get; init => field = RequireKeyText(value, nameof(MachineId)); } = RequireKeyText(MachineId, nameof(MachineId));
    public string MaterialId { get; init => field = RequireKeyText(value, nameof(MaterialId)); } = RequireKeyText(MaterialId, nameof(MaterialId));
    public string MaterialLot { get; init => field = RequireKeyText(value, nameof(MaterialLot)); } = RequireKeyText(MaterialLot, nameof(MaterialLot));
    public double ThicknessMm { get; init => field = QuantizeThickness(value); } = QuantizeThickness(ThicknessMm);
    public string DieId { get; init => field = RequireKeyText(value, nameof(DieId)); } = RequireKeyText(DieId, nameof(DieId));
    public string PunchId { get; init => field = RequireKeyText(value, nameof(PunchId)); } = RequireKeyText(PunchId, nameof(PunchId));
    public long DatasetRevision { get; init => field = RequireRevision(value); } = RequireRevision(DatasetRevision);
    public CalibrationDatasetKind Kind { get; init => field = RequireValidKind(value); } = RequireValidKind(Kind);

    internal static CalibrationDatasetKind RequireValidKind(CalibrationDatasetKind kind)
        => kind is CalibrationDatasetKind.Demo or CalibrationDatasetKind.PhysicalVerified
            ? kind : throw new DomainException("INVALID_DATASET_KIND", $"Unsupported dataset kind: {kind}.");

    private static string RequireKeyText(string? value, string name)
        => string.IsNullOrWhiteSpace(value) ? throw new DomainException("INVALID_CALIBRATION_KEY", $"{name} is required.") : value;

    private static long RequireRevision(long rev)
        => rev >= 1 ? rev : throw new DomainException("INVALID_CALIBRATION_KEY", "DatasetRevision must be >= 1.");

    internal static double QuantizeThickness(double thicknessMm)
    {
        if (!double.IsFinite(thicknessMm) || thicknessMm <= 0.0)
            throw new DomainException("INVALID_CALIBRATION_KEY", "ThicknessMm must be finite and > 0.");
        double q = Math.Round(thicknessMm, 6, MidpointRounding.AwayFromZero);
        return q > 0.0 ? q : throw new DomainException("INVALID_CALIBRATION_KEY", "ThicknessMm is below 1e-6 mm quantization limit.");
    }
}

public sealed record CalibrationKnot(double DepthMm, double UnloadedIncludedAngleDeg)
{
    public double DepthMm { get; init => field = ValidateDepth(value); } = ValidateDepth(DepthMm);
    public double UnloadedIncludedAngleDeg { get; init => field = ValidateAngle(value); } = ValidateAngle(UnloadedIncludedAngleDeg);

    public static double ToDeflectionThetaDeg(double includedAlphaDeg)
        => double.IsFinite(includedAlphaDeg) && includedAlphaDeg > 0.0 && includedAlphaDeg <= 180.0
            ? 180.0 - includedAlphaDeg
            : throw new DomainException("INVALID_BEND_ANGLE", "Included angle alpha must be finite and in (0, 180].");

    private static double ValidateDepth(double d)
        => double.IsFinite(d) && d >= 0.0 ? (d == 0.0 ? 0.0 : d) : throw new DomainException("INVALID_CALIBRATION_KNOT", "DepthMm must be finite and >= 0.");

    private static double ValidateAngle(double a)
        => double.IsFinite(a) && a > 0.0 && a <= 180.0 ? a : throw new DomainException("INVALID_CALIBRATION_KNOT", "UnloadedIncludedAngleDeg must be finite and in (0, 180].");
}

public sealed class MonotoneCalibrationTable
{
    public CalibrationKey Key { get; }
    public ReadOnlyCollection<CalibrationKnot> Knots { get; }
    public double MinDepthMm => Knots[0].DepthMm;
    public double MaxDepthMm => Knots[^1].DepthMm;
    public double MaxAngleDeg => Knots[0].UnloadedIncludedAngleDeg;
    public double MinAngleDeg => Knots[^1].UnloadedIncludedAngleDeg;

    public MonotoneCalibrationTable(CalibrationKey key, IReadOnlyList<CalibrationKnot> knots)
    {
        ArgumentNullException.ThrowIfNull(key);
        ArgumentNullException.ThrowIfNull(knots);
        if (knots.Count < 2) throw new DomainException("CALIBRATION_MIN_TWO_KNOTS", "Calibration table requires at least two knots.");

        var copy = new CalibrationKnot[knots.Count];
        for (int i = 0; i < knots.Count; i++)
        {
            copy[i] = knots[i] ?? throw new DomainException("INVALID_CALIBRATION_KNOT", $"Knot[{i}] cannot be null.");
            if (i > 0 && (copy[i].DepthMm <= copy[i - 1].DepthMm || copy[i].UnloadedIncludedAngleDeg >= copy[i - 1].UnloadedIncludedAngleDeg))
                throw new DomainException("CALIBRATION_NON_MONOTONE", "Calibration knots must strictly increase in depth and strictly decrease in angle.");
        }
        Key = key;
        Knots = Array.AsReadOnly(copy);
    }

    public TableEvalResult ForwardAngle(double depthMm)
    {
        if (!double.IsFinite(depthMm)) return new(TableEvalOutcome.InvalidInput, null, "INVALID_DEPTH_INPUT");
        if (depthMm < MinDepthMm || depthMm > MaxDepthMm) return new(TableEvalOutcome.OutOfDomain, null, "DEPTH_OUT_OF_DOMAIN");

        int lo = 0, hi = Knots.Count - 1;
        while (lo <= hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            double kd = Knots[mid].DepthMm;
            if (depthMm == kd) return new(TableEvalOutcome.Ok, Knots[mid].UnloadedIncludedAngleDeg, null);
            if (depthMm > kd) lo = mid + 1; else hi = mid - 1;
        }
        double d0 = Knots[hi].DepthMm, d1 = Knots[hi + 1].DepthMm;
        double a0 = Knots[hi].UnloadedIncludedAngleDeg, a1 = Knots[hi + 1].UnloadedIncludedAngleDeg;
        return new(TableEvalOutcome.Ok, Math.Clamp(a0 - ((depthMm - d0) / (d1 - d0)) * (a0 - a1), a1, a0), null);
    }

    public TableEvalResult InverseDepth(double targetUnloadedAngleDeg)
    {
        if (!double.IsFinite(targetUnloadedAngleDeg) || targetUnloadedAngleDeg <= 0.0 || targetUnloadedAngleDeg > 180.0)
            return new(TableEvalOutcome.InvalidInput, null, "INVALID_ANGLE_INPUT");
        if (targetUnloadedAngleDeg < MinAngleDeg || targetUnloadedAngleDeg > MaxAngleDeg)
            return new(TableEvalOutcome.OutOfDomain, null, "ANGLE_OUT_OF_DOMAIN");

        int lo = 0, hi = Knots.Count - 1;
        while (lo <= hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            double ka = Knots[mid].UnloadedIncludedAngleDeg;
            if (targetUnloadedAngleDeg == ka) return new(TableEvalOutcome.Ok, Knots[mid].DepthMm, null);
            if (targetUnloadedAngleDeg < ka) lo = mid + 1; else hi = mid - 1;
        }
        double d0 = Knots[hi].DepthMm, d1 = Knots[hi + 1].DepthMm;
        double a0 = Knots[hi].UnloadedIncludedAngleDeg, a1 = Knots[hi + 1].UnloadedIncludedAngleDeg;
        return new(TableEvalOutcome.Ok, Math.Clamp(d0 + (d1 - d0) * ((a0 - targetUnloadedAngleDeg) / (a0 - a1)), d0, d1), null);
    }
}

/// <summary>Ideal zero-thickness point-support geometric reference only (M03); never used as a physical sheet calibration table.</summary>
public static class GeometricAirBendReference
{
    public static double ComputeIdealZeroThicknessDepthMm(double vOpeningMm, double includedAngleDeg)
    {
        if (!double.IsFinite(vOpeningMm) || vOpeningMm <= 0.0 || !double.IsFinite(includedAngleDeg) || includedAngleDeg <= 0.0 || includedAngleDeg > 180.0)
            throw new DomainException("INVALID_GEOMETRIC_INPUT", "V-opening must be > 0 and included angle must be in (0, 180].");
        if (includedAngleDeg == 180.0) return 0.0;
        double depth = (vOpeningMm * 0.5) / Math.Tan((includedAngleDeg * Math.PI / 180.0) * 0.5);
        return double.IsFinite(depth) ? depth : throw new DomainException("INVALID_GEOMETRIC_INPUT", "Geometric depth overflowed.");
    }
}

public interface ICalibrationCatalog
{
    MonotoneCalibrationTable? Find(CalibrationKey key);
}

public sealed class InMemoryCalibrationCatalog : ICalibrationCatalog
{
    private readonly Dictionary<CalibrationKey, MonotoneCalibrationTable> _tables = [];
    public IReadOnlyCollection<MonotoneCalibrationTable> Tables => _tables.Values;

    public InMemoryCalibrationCatalog(IEnumerable<MonotoneCalibrationTable> tables)
    {
        ArgumentNullException.ThrowIfNull(tables);
        foreach (var t in tables)
        {
            ArgumentNullException.ThrowIfNull(t);
            if (!_tables.TryAdd(t.Key, t))
                throw new DomainException("DUPLICATE_CALIBRATION_KEY", $"Duplicate calibration key for '{t.Key.MachineId}/{t.Key.MaterialId}'.");
        }
    }

    public MonotoneCalibrationTable? Find(CalibrationKey key) { ArgumentNullException.ThrowIfNull(key); return _tables.GetValueOrDefault(key); }
}

public static class DemoCalibrationCatalog
{
    public const string DefaultMachineId = "DEMO-MACHINE-01";
    public const string DefaultS235MaterialId = "MAT-S235-DEMO";
    public const string DefaultS235Lot = "LOT-DEMO-S235-3MM";
    public const string DefaultV24DieId = "DIE-V24-88";
    public const string DefaultStdPunchId = "PUNCH-STD-88";

    public static CalibrationKey GoldenReferenceKey { get; } = new(
        "DEMO-GOLDEN-M01", "MAT-GOLDEN-DEMO", "LOT-GOLDEN", 3.0, "DIE-V24-GOLDEN", "PUNCH-STD-GOLDEN", 1, CalibrationDatasetKind.Demo);

    public static CalibrationKey S235Thickness3MmV24Key { get; } = new(
        DefaultMachineId, DefaultS235MaterialId, DefaultS235Lot, 3.0, DefaultV24DieId, DefaultStdPunchId, 1, CalibrationDatasetKind.Demo);

    public static MonotoneCalibrationTable CreateGoldenReferenceTable()
        => new(GoldenReferenceKey, [new(4.0, 120.0), new(6.0, 90.0), new(8.0, 60.0)]);

    public static MonotoneCalibrationTable CreateS235Thickness3MmV24Table()
        => new(S235Thickness3MmV24Key, [
            new(0.2, 178.0), new(1.5, 165.0), new(3.5, 145.0), new(5.5, 125.0),
            new(7.4, 105.0), new(9.1, 90.0), new(11.2, 75.0), new(13.5, 60.0)
        ]);

    public static InMemoryCalibrationCatalog CreateDefault()
        => new([CreateGoldenReferenceTable(), CreateS235Thickness3MmV24Table()]);
}

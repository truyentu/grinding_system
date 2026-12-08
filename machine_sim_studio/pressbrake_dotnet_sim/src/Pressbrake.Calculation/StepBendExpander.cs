using System.Collections.ObjectModel;
using Pressbrake.Domain;

namespace Pressbrake.Calculation;

public enum StepExpandOutcome { Ok = 1, ModelMissing = 2, InvalidInput = 3, PitchTooSmall = 4, UnsupportedSmallAngleDomain = 5 }

public sealed record StepExpandResult(
    StepExpandOutcome Outcome, double? TurnAngleBetaDeg, double? SubDeflectionDeltaDeg,
    double? ArcIncrementMm, double? ChordPitchMm, IReadOnlyList<BendSnapshot> SubBends, string? DiagnosticCode)
{
    public IReadOnlyList<BendSnapshot> SubBends { get; init => field = Snapshot(value); } = Snapshot(SubBends);

    public bool Equals(StepExpandResult? o)
        => o is not null && Outcome == o.Outcome && TurnAngleBetaDeg == o.TurnAngleBetaDeg && SubDeflectionDeltaDeg == o.SubDeflectionDeltaDeg
        && ArcIncrementMm == o.ArcIncrementMm && ChordPitchMm == o.ChordPitchMm && string.Equals(DiagnosticCode, o.DiagnosticCode, StringComparison.Ordinal) && SubBends.SequenceEqual(o.SubBends);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(Outcome); h.Add(TurnAngleBetaDeg); h.Add(SubDeflectionDeltaDeg); h.Add(ArcIncrementMm); h.Add(ChordPitchMm);
        h.Add(DiagnosticCode, StringComparer.Ordinal); h.Add(SubBends.Count);
        for (int i = 0; i < SubBends.Count; i++) h.Add(SubBends[i]);
        return h.ToHashCode();
    }

    private static ReadOnlyCollection<BendSnapshot> Snapshot(IReadOnlyList<BendSnapshot>? items)
    {
        ArgumentNullException.ThrowIfNull(items);
        if (items.Count == 0) return ReadOnlyCollection<BendSnapshot>.Empty;
        var copy = new BendSnapshot[items.Count];
        for (int i = 0; i < items.Count; i++) copy[i] = items[i] ?? throw new DomainException("INVALID_STEP_RESULT", $"SubBends[{i}] cannot be null.");
        return Array.AsReadOnly(copy);
    }
}

public static class StepBendExpander
{
    public const string UniformCircularToken = "UNIFORM_CIRCULAR";
    public const int MaxStepCount = 99, MaxLiteralStepCount = 98;

    public static StepExpandResult PreviewAndExpand(
        BendSnapshot parentBend, string distributionToken, double neutralRadiusMm,
        int stepCount, double minPitchMm, string stepGroupId, MonotoneCalibrationTable table)
    {
        ArgumentNullException.ThrowIfNull(parentBend); ArgumentNullException.ThrowIfNull(table);
        if (!string.Equals(distributionToken, UniformCircularToken, StringComparison.Ordinal)) return Fail(StepExpandOutcome.ModelMissing, "MODEL_MISSING");
        if (!double.IsFinite(neutralRadiusMm) || neutralRadiusMm <= 0.0 || !double.IsFinite(minPitchMm) || minPitchMm <= 0.0
            || stepCount < 1 || stepCount > MaxStepCount || !double.IsFinite(parentBend.TargetAngleDeg)
            || parentBend.TargetAngleDeg <= 0.0 || parentBend.TargetAngleDeg >= 180.0 || string.IsNullOrWhiteSpace(stepGroupId))
            return Fail(StepExpandOutcome.InvalidInput, "INVALID_STEP_INPUT");

        double betaDeg = 180.0 - parentBend.TargetAngleDeg;
        if (!double.IsFinite(betaDeg) || betaDeg <= 0.0) return Fail(StepExpandOutcome.InvalidInput, "STEP_NUMERIC_OUT_OF_RANGE");

        int resolvedCount = stepCount;
        if (stepCount == MaxStepCount)
        {
            resolvedCount = 0;
            for (int n = MaxLiteralStepCount; n >= 1; n--)
            {
                double candChord = ComputeChord(neutralRadiusMm, betaDeg, n);
                if (double.IsFinite(candChord) && candChord >= minPitchMm) { resolvedCount = n; break; }
            }
            if (resolvedCount == 0)
            {
                double c1 = ComputeChord(neutralRadiusMm, betaDeg, 1), a1 = neutralRadiusMm * (betaDeg * (Math.PI / 180.0));
                return double.IsFinite(c1) && c1 > 0.0 && double.IsFinite(a1) && a1 > 0.0
                    ? new(StepExpandOutcome.PitchTooSmall, betaDeg, betaDeg, a1, c1, [], "STEP_PITCH_BELOW_MIN")
                    : Fail(StepExpandOutcome.InvalidInput, "STEP_NUMERIC_OUT_OF_RANGE");
            }
        }

        double deltaDeg = betaDeg / resolvedCount, deltaRad = deltaDeg * (Math.PI / 180.0);
        double arcIncrementMm = neutralRadiusMm * deltaRad, chordPitchMm = ComputeChord(neutralRadiusMm, betaDeg, resolvedCount);
        double subIncludedAngleDeg = 180.0 - deltaDeg;
        if (!double.IsFinite(deltaDeg) || deltaDeg <= 0.0 || !double.IsFinite(arcIncrementMm) || arcIncrementMm <= 0.0
            || !double.IsFinite(chordPitchMm) || chordPitchMm <= 0.0 || !double.IsFinite(subIncludedAngleDeg) || subIncludedAngleDeg <= 0.0 || subIncludedAngleDeg >= 180.0)
            return Fail(StepExpandOutcome.InvalidInput, "STEP_NUMERIC_OUT_OF_RANGE");

        double maxBackgaugeX = parentBend.BackgaugeXMm + (resolvedCount - 1) * chordPitchMm;
        if (!double.IsFinite(maxBackgaugeX) || maxBackgaugeX < 0.0) return Fail(StepExpandOutcome.InvalidInput, "STEP_BACKGAUGE_OVERFLOW");
        if (chordPitchMm < minPitchMm) return new(StepExpandOutcome.PitchTooSmall, betaDeg, deltaDeg, arcIncrementMm, chordPitchMm, [], "STEP_PITCH_BELOW_MIN");

        var invSub = table.InverseDepth(subIncludedAngleDeg);
        if (invSub.Outcome != TableEvalOutcome.Ok || !invSub.Value.HasValue)
            return new(StepExpandOutcome.UnsupportedSmallAngleDomain, betaDeg, deltaDeg, arcIncrementMm, chordPitchMm, [], "STEP_SUBANGLE_UNSUPPORTED");

        var subBends = new BendSnapshot[resolvedCount];
        for (int i = 1; i <= resolvedCount; i++)
        {
            double childX = parentBend.BackgaugeXMm + (i - 1) * chordPitchMm;
            if (!double.IsFinite(childX) || childX < 0.0) return Fail(StepExpandOutcome.InvalidInput, "STEP_BACKGAUGE_OVERFLOW");
            subBends[i - 1] = parentBend with
            {
                BendId = $"{parentBend.BendId}-STEP-{i}", TargetAngleDeg = subIncludedAngleDeg, BackgaugeXMm = childX == 0.0 ? 0.0 : childX,
                StepGroupId = stepGroupId, RepeatCount = 1, AngleCorrectionDeg = 0.0, DepthCorrectionMm = 0.0,
                Y1IndepCorrMm = null, Y2IndepCorrMm = null, ConsumedObservationId = null, Calculation = null
            };
        }
        return new(StepExpandOutcome.Ok, betaDeg, deltaDeg, arcIncrementMm, chordPitchMm, subBends, null);
    }

    private static double ComputeChord(double rMm, double betaDeg, int n) => rMm * (2.0 * Math.Sin(((betaDeg / n) * (Math.PI / 180.0)) * 0.5));
    private static StepExpandResult Fail(StepExpandOutcome outcome, string code) => new(outcome, null, null, null, null, [], code);
}

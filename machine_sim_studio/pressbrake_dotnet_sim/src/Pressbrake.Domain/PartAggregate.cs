using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Domain;

public sealed record BendSnapshot(
    string BendId, double TargetAngleDeg, double BendLengthMm, double BackgaugeXMm, double BackgaugeRMm,
    double FingerZ1Mm, double FingerZ2Mm, double OpeningMm, double SpeedMmPerSec, int DwellMs,
    double AngleCorrectionDeg = 0.0, double DepthCorrectionMm = 0.0, double? Y1IndepCorrMm = null,
    double? Y2IndepCorrMm = null, int RepeatCount = 1, string? StepGroupId = null,
    string? ConsumedObservationId = null, BendCalculationDto? Calculation = null)
{
    public string BendId { get; init => field = DomainGuard.RequireText(value, nameof(BendId)); } = DomainGuard.RequireText(BendId, nameof(BendId));
    public double TargetAngleDeg { get; init => field = RequireTargetAngle(value); } = RequireTargetAngle(TargetAngleDeg);
    public double BendLengthMm { get; init => field = DomainGuard.RequirePositive(value, nameof(BendLengthMm)); } = DomainGuard.RequirePositive(BendLengthMm, nameof(BendLengthMm));
    public double BackgaugeXMm { get; init => field = DomainGuard.RequireNonNegative(value, nameof(BackgaugeXMm)); } = DomainGuard.RequireNonNegative(BackgaugeXMm, nameof(BackgaugeXMm));
    public double BackgaugeRMm { get; init => field = DomainGuard.RequireFinite(value, nameof(BackgaugeRMm)); } = DomainGuard.RequireFinite(BackgaugeRMm, nameof(BackgaugeRMm));
    public double FingerZ1Mm { get; init => field = DomainGuard.RequireFinite(value, nameof(FingerZ1Mm)); } = DomainGuard.RequireFinite(FingerZ1Mm, nameof(FingerZ1Mm));
    public double FingerZ2Mm { get; init => field = DomainGuard.RequireFinite(value, nameof(FingerZ2Mm)); } = DomainGuard.RequireFinite(FingerZ2Mm, nameof(FingerZ2Mm));
    public double OpeningMm { get; init => field = DomainGuard.RequireNonNegative(value, nameof(OpeningMm)); } = DomainGuard.RequireNonNegative(OpeningMm, nameof(OpeningMm));
    public double SpeedMmPerSec { get; init => field = DomainGuard.RequirePositive(value, nameof(SpeedMmPerSec)); } = DomainGuard.RequirePositive(SpeedMmPerSec, nameof(SpeedMmPerSec));
    public int DwellMs { get; init => field = DomainGuard.RequireMin(value, 0, nameof(DwellMs)); } = DomainGuard.RequireMin(DwellMs, 0, nameof(DwellMs));
    public double AngleCorrectionDeg { get; init => field = DomainGuard.RequireFinite(value, nameof(AngleCorrectionDeg)); } = DomainGuard.RequireFinite(AngleCorrectionDeg, nameof(AngleCorrectionDeg));
    public double DepthCorrectionMm { get; init => field = DomainGuard.RequireFinite(value, nameof(DepthCorrectionMm)); } = DomainGuard.RequireFinite(DepthCorrectionMm, nameof(DepthCorrectionMm));
    public double? Y1IndepCorrMm { get; init => field = DomainGuard.RequireFinite(value, nameof(Y1IndepCorrMm)); } = DomainGuard.RequireFinite(Y1IndepCorrMm, nameof(Y1IndepCorrMm));
    public double? Y2IndepCorrMm { get; init => field = DomainGuard.RequireFinite(value, nameof(Y2IndepCorrMm)); } = DomainGuard.RequireFinite(Y2IndepCorrMm, nameof(Y2IndepCorrMm));
    public int RepeatCount { get; init => field = DomainGuard.RequireMin(value, 1, nameof(RepeatCount)); } = DomainGuard.RequireMin(RepeatCount, 1, nameof(RepeatCount));
    public BendCalculationDto? Calculation { get; init => field = ValidateCalc(value); } = ValidateCalc(Calculation);

    private static double RequireTargetAngle(double a) => DomainGuard.RequireFinite(a, nameof(TargetAngleDeg)) is > 0.0 and <= 180.0 ? a : throw new DomainException("INVALID_BEND_ANGLE", "TargetAngleDeg must be in (0, 180].");
    internal static BendCalculationDto? ValidateCalc(BendCalculationDto? c)
    {
        if (c is null) return null;
        if (c.CrowningMm is not null) throw new DomainException("CROWNING_NOT_APPLICABLE_MVP", "Crowning must be null in MVP.");
        if (c.Status == CalculationStatus.Unknown || !Enum.IsDefined(c.Status)) throw new DomainException("INVALID_CALCULATION_STATUS", "Invalid calculation status.");
        if (c.Status == CalculationStatus.CalculatedSim && (c.PenetrationDepthMm is not > 0.0 || c.UnloadedAngleDeg is not (> 0.0 and <= 180.0)))
            throw new DomainException("INVALID_CALCULATED_SIM_PAYLOAD", "CalculatedSim requires valid depth and unloaded angle.");
        return c;
    }

    public BendStepDto ToDto(int bendIndex) => new(bendIndex, TargetAngleDeg, BendLengthMm, BackgaugeXMm, BackgaugeRMm, FingerZ1Mm, FingerZ2Mm, OpeningMm, SpeedMmPerSec, DwellMs, AngleCorrectionDeg, DepthCorrectionMm, Y1IndepCorrMm, Y2IndepCorrMm, RepeatCount, StepGroupId, Calculation);
}

public sealed record SavedPartSnapshot(
    string PartId, string Name, long SavedRevision, double ThicknessMm,
    MaterialSnapshot PinnedMaterial, PunchSnapshot PinnedPunch, DieSnapshot PinnedDie,
    string LanguageHint, IReadOnlyList<BendSnapshot> Bends, long SavedProfileRevision = 1)
{
    public string PartId { get; init => field = DomainGuard.RequireText(value, nameof(PartId)); } = DomainGuard.RequireText(PartId, nameof(PartId));
    public string Name { get; init => field = DomainGuard.RequireText(value, nameof(Name)); } = DomainGuard.RequireText(Name, nameof(Name));
    public long SavedRevision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(SavedRevision)); } = DomainGuard.RequireMin(SavedRevision, 1, nameof(SavedRevision));
    public double ThicknessMm { get; init => field = DomainGuard.RequirePositive(value, nameof(ThicknessMm)); } = DomainGuard.RequirePositive(ThicknessMm, nameof(ThicknessMm));
    public MaterialSnapshot PinnedMaterial { get; init => field = DomainGuard.RequireNotNull(value, nameof(PinnedMaterial)); } = DomainGuard.RequireNotNull(PinnedMaterial, nameof(PinnedMaterial));
    public PunchSnapshot PinnedPunch { get; init => field = DomainGuard.RequireNotNull(value, nameof(PinnedPunch)); } = DomainGuard.RequireNotNull(PinnedPunch, nameof(PinnedPunch));
    public DieSnapshot PinnedDie { get; init => field = DomainGuard.RequireNotNull(value, nameof(PinnedDie)); } = DomainGuard.RequireNotNull(PinnedDie, nameof(PinnedDie));
    public string LanguageHint { get; init => field = DomainGuard.RequireChoice(value, "VI", "EN", "INVALID_LANGUAGE_CODE", nameof(LanguageHint)); } = DomainGuard.RequireChoice(LanguageHint, "VI", "EN", "INVALID_LANGUAGE_CODE", nameof(LanguageHint));
    public IReadOnlyList<BendSnapshot> Bends { get; init => field = RequireBends(value); } = RequireBends(Bends);
    public long SavedProfileRevision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(SavedProfileRevision)); } = DomainGuard.RequireMin(SavedProfileRevision, 1, nameof(SavedProfileRevision));

    internal static IReadOnlyList<BendSnapshot> RequireBends(IReadOnlyList<BendSnapshot> bends)
    {
        var snap = DomainGuard.Snapshot(bends, nameof(Bends));
        if (snap.Count == 0) throw new DomainException("PART_MIN_ONE_BEND", "Part must contain at least one bend.");
        var seen = new HashSet<string>(StringComparer.Ordinal);
        for (int i = 0; i < snap.Count; i++) if (!seen.Add(snap[i].BendId)) throw new DomainException("DUPLICATE_BEND_ID", $"Duplicate BendId '{snap[i].BendId}'.");
        return snap;
    }

    public bool Equals(SavedPartSnapshot? o) => o is not null && string.Equals(PartId, o.PartId, StringComparison.Ordinal) && string.Equals(Name, o.Name, StringComparison.Ordinal)
        && SavedRevision == o.SavedRevision && SavedProfileRevision == o.SavedProfileRevision && ThicknessMm == o.ThicknessMm
        && PinnedMaterial == o.PinnedMaterial && PinnedPunch == o.PinnedPunch && PinnedDie == o.PinnedDie && string.Equals(LanguageHint, o.LanguageHint, StringComparison.Ordinal) && Bends.SequenceEqual(o.Bends);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(PartId, StringComparer.Ordinal); h.Add(Name, StringComparer.Ordinal); h.Add(SavedRevision); h.Add(SavedProfileRevision);
        h.Add(ThicknessMm); h.Add(PinnedMaterial); h.Add(PinnedPunch); h.Add(PinnedDie); h.Add(LanguageHint, StringComparer.Ordinal);
        DomainGuard.AddSeq(ref h, Bends);
        return h.ToHashCode();
    }
}

public sealed class PartAggregate
{
    public SavedPartSnapshot SavedSnapshot { get; private set; }
    public string PartId => SavedSnapshot.PartId;
    public long SavedRevision => SavedSnapshot.SavedRevision;
    public string Name { get; private set; } = null!;
    public double ThicknessMm { get; private set; }
    public MaterialSnapshot PinnedMaterial { get; private set; } = null!;
    public PunchSnapshot PinnedPunch { get; private set; } = null!;
    public DieSnapshot PinnedDie { get; private set; } = null!;
    public string LanguageHint { get; private set; } = null!;
    public string SelectedBendId { get; private set; } = null!;
    public long WorkRevision { get; private set; } = 1;
    public long InputRevision { get; private set; } = 1;
    public long BoundProfileRevision { get; private set; }
    public bool IsDirty { get; private set; }
    public bool MachineReady { get; private set; }
    public IReadOnlyList<BendSnapshot> Bends { get; private set; } = null!;
    public bool ValidationRequired => !PinnedPunch.GeometryUsable || !PinnedDie.GeometryUsable || Bends.Any(b => b.Calculation is null || b.Calculation.Status != CalculationStatus.CalculatedSim);

    public PartAggregate(SavedPartSnapshot savedSnapshot, long boundProfileRevision = 1)
    {
        SavedSnapshot = DomainGuard.RequireNotNull(savedSnapshot, nameof(savedSnapshot));
        BoundProfileRevision = DomainGuard.RequireMin(boundProfileRevision, 1, nameof(boundProfileRevision));
        ApplySavedToWork(priorIds: null);
    }

    public bool HasLibraryDrift(long latestMaterialRev, long latestPunchRev, long latestDieRev)
        => DomainGuard.RequireMin(latestMaterialRev, 1, nameof(latestMaterialRev)) != PinnedMaterial.Revision
        || DomainGuard.RequireMin(latestPunchRev, 1, nameof(latestPunchRev)) != PinnedPunch.Revision
        || DomainGuard.RequireMin(latestDieRev, 1, nameof(latestDieRev)) != PinnedDie.Revision;

    public void MarkSimulationReady(long profileRevision)
    {
        if (profileRevision != BoundProfileRevision) throw new DomainException("PROFILE_REVISION_MISMATCH", "Profile revision mismatch.");
        if (ValidationRequired) throw new DomainException("PART_VALIDATION_REQUIRED", "Part requires valid tooling and CalculatedSim bends.");
        MachineReady = true;
    }

    public void UpdateThickness(double thicknessMm) { ThicknessMm = DomainGuard.RequirePositive(thicknessMm, nameof(thicknessMm)); InvalidateAllBendsForSetupChange(); }
    public void AssignMaterial(MaterialSnapshot material) { PinnedMaterial = DomainGuard.RequireNotNull(material, nameof(material)); InvalidateAllBendsForSetupChange(); }
    public void ReplacePunch(PunchSnapshot punch) { PinnedPunch = DomainGuard.RequireNotNull(punch, nameof(punch)); InvalidateAllBendsForSetupChange(); }
    public void ReplaceDie(DieSnapshot die) { PinnedDie = DomainGuard.RequireNotNull(die, nameof(die)); InvalidateAllBendsForSetupChange(); }

    public void UpdateBendParameters(string bendId, double? targetAngleDeg = null, double? bendLengthMm = null, double? backgaugeXMm = null, double? backgaugeRMm = null, double? fingerZ1Mm = null, double? fingerZ2Mm = null, double? openingMm = null, double? speedMmPerSec = null, int? dwellMs = null, int? repeatCount = null)
    {
        int idx = FindBendIndexOrThrow(bendId);
        var cur = Bends[idx];
        var list = Bends.ToArray();
        list[idx] = cur with { TargetAngleDeg = targetAngleDeg ?? cur.TargetAngleDeg, BendLengthMm = bendLengthMm ?? cur.BendLengthMm, BackgaugeXMm = backgaugeXMm ?? cur.BackgaugeXMm, BackgaugeRMm = backgaugeRMm ?? cur.BackgaugeRMm, FingerZ1Mm = fingerZ1Mm ?? cur.FingerZ1Mm, FingerZ2Mm = fingerZ2Mm ?? cur.FingerZ2Mm, OpeningMm = openingMm ?? cur.OpeningMm, SpeedMmPerSec = speedMmPerSec ?? cur.SpeedMmPerSec, DwellMs = dwellMs ?? cur.DwellMs, RepeatCount = repeatCount ?? cur.RepeatCount, AngleCorrectionDeg = 0.0, DepthCorrectionMm = 0.0, Y1IndepCorrMm = null, Y2IndepCorrMm = null, ConsumedObservationId = null, Calculation = MarkStale(cur.Calculation) };
        CommitWorkInputMutation(list);
    }

    public void InsertBend(int index, string newBendId, BendSnapshot template)
    {
        DomainGuard.RequireNotNull(template, nameof(template)); DomainGuard.RequireText(newBendId, nameof(newBendId));
        if (index < 0 || index > Bends.Count) throw new DomainException("INVALID_BEND_INDEX", "Insert index out of range.");
        EnsureBendIdUnused(newBendId);
        var list = Bends.ToList(); list.Insert(index, ScrubBendCache(template, newBendId));
        CommitWorkInputMutation(list);
    }

    public void CopyBend(string sourceBendId, string newBendId)
    {
        int sourceIdx = FindBendIndexOrThrow(sourceBendId);
        DomainGuard.RequireText(newBendId, nameof(newBendId)); EnsureBendIdUnused(newBendId);
        var list = Bends.ToList(); list.Insert(sourceIdx + 1, ScrubBendCache(Bends[sourceIdx], newBendId));
        CommitWorkInputMutation(list);
    }

    public void DeleteBend(string bendId)
    {
        int idx = FindBendIndexOrThrow(bendId);
        if (Bends.Count <= 1) throw new DomainException("PART_MIN_ONE_BEND", "Part must retain at least one bend.");
        var priorIds = Bends.Select(b => b.BendId).ToArray();
        var list = Bends.ToList(); list.RemoveAt(idx);
        SelectedBendId = ReturnTicket.ResolveNearestSurvivor(SelectedBendId, list.Select(b => b.BendId).ToArray(), priorIds)!;
        CommitWorkInputMutation(list);
    }

    public void InvalidateForProfileChange(long newProfileRevision)
    {
        BoundProfileRevision = DomainGuard.RequireMin(newProfileRevision, 1, nameof(newProfileRevision));
        MachineReady = false;
        Bends = SavedPartSnapshot.RequireBends(Bends.Select(b => b.Calculation is null ? b : b with { Calculation = MarkStale(b.Calculation) }).ToArray());
    }

    public bool TryAttachCalculation(string bendId, long forInputRevision, long forProfileRevision, BendCalculationDto calculation)
    {
        BendSnapshot.ValidateCalc(DomainGuard.RequireNotNull(calculation, nameof(calculation)));
        if (forInputRevision != InputRevision || forProfileRevision != BoundProfileRevision) return false;
        int idx = FindBendIndex(bendId);
        if (idx < 0) return false;
        var list = Bends.ToArray();
        list[idx] = list[idx] with { Calculation = calculation };
        Bends = SavedPartSnapshot.RequireBends(list);
        MachineReady = false;
        return true;
    }

    public void SetLanguageHint(string languageCode) => LanguageHint = DomainGuard.RequireChoice(languageCode, "VI", "EN", "INVALID_LANGUAGE_CODE", nameof(languageCode));
    public void SelectBend(string bendId) { _ = FindBendIndexOrThrow(bendId); SelectedBendId = bendId; }

    public SavedPartSnapshot CommitSave(long expectedSavedRevision)
    {
        if (expectedSavedRevision != SavedSnapshot.SavedRevision) throw new DomainException(IpcProtocolV1.RevisionConflictCode, "Part saved revision conflict.");
        SavedSnapshot = new SavedPartSnapshot(PartId, Name, SavedSnapshot.SavedRevision + 1, ThicknessMm, PinnedMaterial, PinnedPunch, PinnedDie, LanguageHint, Bends, BoundProfileRevision);
        IsDirty = false;
        return SavedSnapshot;
    }

    public void DiscardWorkCopy() { ApplySavedToWork(Bends.Select(b => b.BendId).ToArray()); WorkRevision++; InputRevision++; }
    public PartProgramDto ToDto() => new(PartId, Name, SavedRevision, PinnedMaterial.MaterialId, ThicknessMm, PinnedPunch.PunchId, PinnedDie.DieId, LanguageHint, ValidationRequired, Bends.Select((b, i) => b.ToDto(i + 1)).ToArray());

    private void ApplySavedToWork(IReadOnlyList<string>? priorIds)
    {
        Name = SavedSnapshot.Name; ThicknessMm = SavedSnapshot.ThicknessMm; PinnedMaterial = SavedSnapshot.PinnedMaterial;
        PinnedPunch = SavedSnapshot.PinnedPunch; PinnedDie = SavedSnapshot.PinnedDie; LanguageHint = SavedSnapshot.LanguageHint;
        Bends = SavedSnapshot.SavedProfileRevision == BoundProfileRevision ? SavedSnapshot.Bends
            : SavedPartSnapshot.RequireBends(SavedSnapshot.Bends.Select(b => b.Calculation is { Status: CalculationStatus.CalculatedSim } ? b with { Calculation = MarkStale(b.Calculation) } : b).ToArray());
        SelectedBendId = priorIds is null ? Bends[0].BendId : ReturnTicket.ResolveNearestSurvivor(SelectedBendId, Bends.Select(b => b.BendId).ToArray(), priorIds)!;
        IsDirty = false; MachineReady = false;
    }

    private void InvalidateAllBendsForSetupChange() => CommitWorkInputMutation(Bends.Select(b => b with { AngleCorrectionDeg = 0.0, DepthCorrectionMm = 0.0, Y1IndepCorrMm = null, Y2IndepCorrMm = null, ConsumedObservationId = null, Calculation = MarkStale(b.Calculation) }).ToArray());
    private void CommitWorkInputMutation(IReadOnlyList<BendSnapshot> nextBends) { Bends = SavedPartSnapshot.RequireBends(nextBends); WorkRevision++; InputRevision++; IsDirty = true; MachineReady = false; }
    private static BendCalculationDto? MarkStale(BendCalculationDto? calc) => calc is null ? null : calc with { Status = CalculationStatus.Stale };
    private static BendSnapshot ScrubBendCache(BendSnapshot s, string id) => s with { BendId = id, AngleCorrectionDeg = 0.0, DepthCorrectionMm = 0.0, Y1IndepCorrMm = null, Y2IndepCorrMm = null, RepeatCount = 1, StepGroupId = null, ConsumedObservationId = null, Calculation = null };
    private int FindBendIndex(string bendId) { for (int i = 0; i < Bends.Count; i++) if (string.Equals(Bends[i].BendId, bendId, StringComparison.Ordinal)) return i; return -1; }
    private int FindBendIndexOrThrow(string bendId) => FindBendIndex(bendId) is >= 0 and var idx ? idx : throw new DomainException("BEND_NOT_FOUND", $"Bend '{bendId}' not found.");
    private void EnsureBendIdUnused(string bendId) { if (FindBendIndex(bendId) >= 0) throw new DomainException("DUPLICATE_BEND_ID", $"Duplicate BendId '{bendId}'."); }
}

public static class ScopedToolReplacer
{
    public static int ReplacePunchAtomic(IReadOnlyList<PartAggregate> candidates, ScopedToolReplaceFilter filter, PunchSnapshot targetPunch)
    {
        DomainGuard.RequireNotNull(filter, nameof(filter));
        if (!DomainGuard.RequireNotNull(targetPunch, nameof(targetPunch)).GeometryUsable) throw new DomainException("REPLACE_TARGET_NOT_USABLE", "Target punch geometry is not usable.");
        var matched = FilterAndPrecheck(candidates, filter, targetPunch.PunchId, p => (p.PinnedPunch.PunchId, p.PinnedPunch.AngleDeg, p.PinnedPunch.HeightMm));
        for (int i = 0; i < matched.Count; i++) matched[i].ReplacePunch(targetPunch);
        return matched.Count;
    }

    public static int ReplaceDieAtomic(IReadOnlyList<PartAggregate> candidates, ScopedToolReplaceFilter filter, DieSnapshot targetDie)
    {
        DomainGuard.RequireNotNull(filter, nameof(filter));
        if (!DomainGuard.RequireNotNull(targetDie, nameof(targetDie)).GeometryUsable) throw new DomainException("REPLACE_TARGET_NOT_USABLE", "Target die geometry is not usable.");
        var matched = FilterAndPrecheck(candidates, filter, targetDie.DieId, p => (p.PinnedDie.DieId, p.PinnedDie.AngleDeg, p.PinnedDie.HeightMm));
        for (int i = 0; i < matched.Count; i++) matched[i].ReplaceDie(targetDie);
        return matched.Count;
    }

    private static List<PartAggregate> FilterAndPrecheck(IReadOnlyList<PartAggregate> candidates, ScopedToolReplaceFilter f, string targetId, Func<PartAggregate, (string Id, double Angle, double Height)> proj)
    {
        var snap = DomainGuard.Snapshot(candidates, nameof(candidates));
        if (f.SourceToolId is not null && string.Equals(f.SourceToolId, targetId, StringComparison.Ordinal)) throw new DomainException("REPLACE_SAME_TOOL", "Target tool matches source tool.");
        var matched = new List<PartAggregate>();
        var seen = new HashSet<PartAggregate>(ReferenceEqualityComparer.Instance);
        for (int i = 0; i < snap.Count; i++)
        {
            var p = snap[i];
            var t = proj(p);
            if ((f.SourceToolId is null || string.Equals(t.Id, f.SourceToolId, StringComparison.Ordinal)) && (!f.AngleDeg.HasValue || t.Angle == f.AngleDeg.Value) && (!f.MinHeightMm.HasValue || t.Height >= f.MinHeightMm.Value) && seen.Add(p))
            {
                if (string.Equals(t.Id, targetId, StringComparison.Ordinal)) throw new DomainException("REPLACE_SAME_TOOL", "Pinned tool already matches target.");
                if (p.IsDirty) throw new DomainException("REPLACE_PART_DIRTY_CONFLICT", $"Part '{p.PartId}' has unsaved changes.");
                matched.Add(p);
            }
        }
        return matched;
    }
}

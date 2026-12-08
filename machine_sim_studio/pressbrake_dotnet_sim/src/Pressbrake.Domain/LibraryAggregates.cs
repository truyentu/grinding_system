using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Domain;

public sealed record MaterialSnapshot(
    string MaterialId, string Name, long Revision, double NominalUtsMpa,
    double EModulusGpa, double KFactor, bool IsCustom, bool IsSystemDefault, string DatasetKind)
{
    public string MaterialId { get; init => field = DomainGuard.RequireText(value, nameof(MaterialId)); } = DomainGuard.RequireText(MaterialId, nameof(MaterialId));
    public string Name { get; init => field = DomainGuard.RequireText(value, nameof(Name)); } = DomainGuard.RequireText(Name, nameof(Name));
    public long Revision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(Revision)); } = DomainGuard.RequireMin(Revision, 1, nameof(Revision));
    public double NominalUtsMpa { get; init => field = DomainGuard.RequirePositive(value, nameof(NominalUtsMpa)); } = DomainGuard.RequirePositive(NominalUtsMpa, nameof(NominalUtsMpa));
    public double EModulusGpa { get; init => field = DomainGuard.RequirePositive(value, nameof(EModulusGpa)); } = DomainGuard.RequirePositive(EModulusGpa, nameof(EModulusGpa));
    public double KFactor { get; init => field = DomainGuard.RequireOpenRange(value, 0.0, 1.0, nameof(KFactor), "INVALID_K_FACTOR"); } = DomainGuard.RequireOpenRange(KFactor, 0.0, 1.0, nameof(KFactor), "INVALID_K_FACTOR");
    public bool IsCustom { get; init => field = value && IsSystemDefault ? throw new DomainException("MATERIAL_CONFLICTING_FLAGS", "Conflicting flags.") : value; } = IsCustom && IsSystemDefault ? throw new DomainException("MATERIAL_CONFLICTING_FLAGS", "Conflicting flags.") : IsCustom;
    public bool IsSystemDefault { get; init => field = value && IsCustom ? throw new DomainException("MATERIAL_CONFLICTING_FLAGS", "Conflicting flags.") : value; } = IsSystemDefault;
    public string DatasetKind { get; init => field = DomainGuard.RequireChoice(value, "DEMO", "PHYSICAL_VERIFIED", "INVALID_DATASET_KIND", nameof(DatasetKind)); } = DomainGuard.RequireChoice(DatasetKind, "DEMO", "PHYSICAL_VERIFIED", "INVALID_DATASET_KIND", nameof(DatasetKind));

    public bool HasSameIdentity(MaterialSnapshot? other) => other is not null && string.Equals(MaterialId, other.MaterialId, StringComparison.Ordinal);
    public MaterialDto ToDto() => new(MaterialId, Name, Revision, NominalUtsMpa, EModulusGpa, KFactor, IsCustom, DatasetKind);
}

public sealed class MaterialAggregate
{
    public MaterialSnapshot Saved { get; private set; }
    public MaterialSnapshot Work { get; private set; }
    public bool IsDirty { get; private set; }

    public MaterialAggregate(MaterialSnapshot saved) => Saved = Work = DomainGuard.RequireNotNull(saved, nameof(saved));
    public void EnsureDeletable() { if (Saved.IsSystemDefault) throw new DomainException("MATERIAL_SYSTEM_DEFAULT_PROTECTED", "System default material cannot be deleted."); }
    public void DiscardWork() { Work = Saved; IsDirty = false; }

    public MaterialAggregate CloneAsCustom(string newMaterialId, string newName)
    {
        DomainGuard.RequireText(newMaterialId, nameof(newMaterialId));
        DomainGuard.RequireText(newName, nameof(newName));
        if (string.Equals(newMaterialId, Saved.MaterialId, StringComparison.Ordinal)) throw new DomainException("DUPLICATE_MATERIAL_ID", "Distinct MaterialId required.");
        return new MaterialAggregate(new MaterialSnapshot(newMaterialId, newName, 1, Saved.NominalUtsMpa, Saved.EModulusGpa, Saved.KFactor, IsCustom: true, IsSystemDefault: false, Saved.DatasetKind));
    }

    public void EditWork(string name, double nominalUtsMpa, double eModulusGpa, double kFactor, string? datasetKind = null)
    {
        Work = Work with { Name = name, NominalUtsMpa = nominalUtsMpa, EModulusGpa = eModulusGpa, KFactor = kFactor, DatasetKind = datasetKind ?? Work.DatasetKind };
        IsDirty = true;
    }

    public MaterialSnapshot CommitSave(long expectedRevision)
    {
        if (Saved.IsSystemDefault) throw new DomainException("MATERIAL_SYSTEM_DEFAULT_PROTECTED", "System default material cannot be overwritten.");
        if (expectedRevision != Saved.Revision) throw new DomainException(IpcProtocolV1.RevisionConflictCode, "Material expected revision mismatch.");
        Saved = Work = Work with { MaterialId = Saved.MaterialId, Revision = Saved.Revision + 1 };
        IsDirty = false;
        return Saved;
    }
}

public sealed record PunchSnapshot(
    string PunchId, string Name, long Revision, double HeightMm, double RadiusMm,
    double AngleDeg, double? MaxLoadTonPerMeter, bool GeometryUsable, string Provenance)
{
    public string PunchId { get; init => field = DomainGuard.RequireText(value, nameof(PunchId)); } = DomainGuard.RequireText(PunchId, nameof(PunchId));
    public string Name { get; init => field = DomainGuard.RequireText(value, nameof(Name)); } = DomainGuard.RequireText(Name, nameof(Name));
    public long Revision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(Revision)); } = DomainGuard.RequireMin(Revision, 1, nameof(Revision));
    public double HeightMm { get; init => field = DomainGuard.RequirePositive(value, nameof(HeightMm)); } = DomainGuard.RequirePositive(HeightMm, nameof(HeightMm));
    public double RadiusMm { get; init => field = DomainGuard.RequireNonNegative(value, nameof(RadiusMm)); } = DomainGuard.RequireNonNegative(RadiusMm, nameof(RadiusMm));
    public double AngleDeg { get; init => field = DomainGuard.RequireOpenRange(value, 0.0, 180.0, nameof(AngleDeg), "INVALID_TOOL_ANGLE"); } = DomainGuard.RequireOpenRange(AngleDeg, 0.0, 180.0, nameof(AngleDeg), "INVALID_TOOL_ANGLE");
    public double? MaxLoadTonPerMeter { get; init => field = DomainGuard.RequirePositiveOrNull(value, nameof(MaxLoadTonPerMeter)); } = DomainGuard.RequirePositiveOrNull(MaxLoadTonPerMeter, nameof(MaxLoadTonPerMeter));
    public string Provenance { get; init => field = DomainGuard.RequireText(value, nameof(Provenance)); } = DomainGuard.RequireText(Provenance, nameof(Provenance));

    public static PunchSnapshot CreateDxfDraft(string punchId, string name) => new(punchId, name, 1, 100.0, 0.0, 90.0, null, GeometryUsable: false, Provenance: "DXF_DRAFT");
    public PunchSnapshot NextRevision(long expectedRevision, Func<PunchSnapshot, PunchSnapshot>? mutator = null)
    {
        if (expectedRevision != Revision) throw new DomainException(IpcProtocolV1.RevisionConflictCode, "Punch expected revision mismatch.");
        return (mutator is null ? this : DomainGuard.RequireNotNull(mutator(this), nameof(mutator))) with { PunchId = PunchId, Revision = Revision + 1 };
    }
    public bool HasSameIdentity(PunchSnapshot? other) => other is not null && string.Equals(PunchId, other.PunchId, StringComparison.Ordinal);
    public PunchDto ToDto() => new(PunchId, Name, Revision, HeightMm, RadiusMm, AngleDeg, MaxLoadTonPerMeter, GeometryUsable, Provenance);
}

public sealed record DieSnapshot(
    string DieId, string Name, long Revision, double VOpeningMm, double HeightMm,
    double RadiusMm, double AngleDeg, double? MaxLoadTonPerMeter, bool GeometryUsable, string Provenance)
{
    public string DieId { get; init => field = DomainGuard.RequireText(value, nameof(DieId)); } = DomainGuard.RequireText(DieId, nameof(DieId));
    public string Name { get; init => field = DomainGuard.RequireText(value, nameof(Name)); } = DomainGuard.RequireText(Name, nameof(Name));
    public long Revision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(Revision)); } = DomainGuard.RequireMin(Revision, 1, nameof(Revision));
    public double VOpeningMm { get; init => field = DomainGuard.RequirePositive(value, nameof(VOpeningMm)); } = DomainGuard.RequirePositive(VOpeningMm, nameof(VOpeningMm));
    public double HeightMm { get; init => field = DomainGuard.RequirePositive(value, nameof(HeightMm)); } = DomainGuard.RequirePositive(HeightMm, nameof(HeightMm));
    public double RadiusMm { get; init => field = DomainGuard.RequireNonNegative(value, nameof(RadiusMm)); } = DomainGuard.RequireNonNegative(RadiusMm, nameof(RadiusMm));
    public double AngleDeg { get; init => field = DomainGuard.RequireOpenRange(value, 0.0, 180.0, nameof(AngleDeg), "INVALID_TOOL_ANGLE"); } = DomainGuard.RequireOpenRange(AngleDeg, 0.0, 180.0, nameof(AngleDeg), "INVALID_TOOL_ANGLE");
    public double? MaxLoadTonPerMeter { get; init => field = DomainGuard.RequirePositiveOrNull(value, nameof(MaxLoadTonPerMeter)); } = DomainGuard.RequirePositiveOrNull(MaxLoadTonPerMeter, nameof(MaxLoadTonPerMeter));
    public string Provenance { get; init => field = DomainGuard.RequireText(value, nameof(Provenance)); } = DomainGuard.RequireText(Provenance, nameof(Provenance));

    public static DieSnapshot CreateDxfDraft(string dieId, string name) => new(dieId, name, 1, 16.0, 60.0, 0.0, 90.0, null, GeometryUsable: false, Provenance: "DXF_DRAFT");
    public DieSnapshot NextRevision(long expectedRevision, Func<DieSnapshot, DieSnapshot>? mutator = null)
    {
        if (expectedRevision != Revision) throw new DomainException(IpcProtocolV1.RevisionConflictCode, "Die expected revision mismatch.");
        return (mutator is null ? this : DomainGuard.RequireNotNull(mutator(this), nameof(mutator))) with { DieId = DieId, Revision = Revision + 1 };
    }
    public bool HasSameIdentity(DieSnapshot? other) => other is not null && string.Equals(DieId, other.DieId, StringComparison.Ordinal);
    public DieDto ToDto() => new(DieId, Name, Revision, VOpeningMm, HeightMm, RadiusMm, AngleDeg, MaxLoadTonPerMeter, GeometryUsable, Provenance);
}

public sealed record ScopedToolReplaceFilter
{
    public string? SourceToolId { get; }
    public double? AngleDeg { get; }
    public double? MinHeightMm { get; }

    public ScopedToolReplaceFilter(string? SourceToolId = null, double? AngleDeg = null, double? MinHeightMm = null)
    {
        if (SourceToolId is null && !AngleDeg.HasValue && !MinHeightMm.HasValue) throw new DomainException("REPLACE_FILTER_EMPTY", "At least one criterion required.");
        this.SourceToolId = SourceToolId is null ? null : DomainGuard.RequireText(SourceToolId, nameof(SourceToolId));
        this.AngleDeg = AngleDeg.HasValue ? DomainGuard.RequireOpenRange(AngleDeg.Value, 0.0, 180.0, nameof(AngleDeg), "INVALID_TOOL_ANGLE") : null;
        this.MinHeightMm = DomainGuard.RequirePositiveOrNull(MinHeightMm, nameof(MinHeightMm));
    }
}

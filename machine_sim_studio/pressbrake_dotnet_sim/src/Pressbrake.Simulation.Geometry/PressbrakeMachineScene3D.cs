using System.Numerics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry.Planning;
using Aabb3 = Pressbrake.Simulation.Geometry.AabbBvh4Level.Aabb3;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Constructs the 6 canonical Pressbrake CNC 3D collision obstacle groups (<c>kb/03 §1.1</c>):
/// <c>PUNCH</c> (multi-prism with true hollow <c>C-Feature</c> gooseneck recess &amp; <c>Horn</c> end cutouts),
/// <c>DIE</c>, <c>RAM</c>, <c>TABLE</c>, <c>FRAME</c>, and <c>BACKGAUGE</c>
/// in canonical machine coordinates (<c>+Y</c> up, <c>+X</c> rear backgauge, <c>+Z</c> left-to-right).
/// </summary>
public sealed class PressbrakeMachineScene3D
{
    public readonly record struct MachineObstacle(
        string Group,
        string Label,
        Aabb3 Bounds,
        bool ExcludeAdjacentInContactZone);

    public IReadOnlyList<MachineObstacle> Obstacles { get; }
    public Aabb3 ActiveContactZone { get; }
    public Aabb3 PunchBodyBounds { get; }
    public double PunchHalfWidthMm { get; }
    public double PunchTipYMm { get; }
    public double StationZMinMm { get; }
    public double StationZMaxMm { get; }
    public double BedLengthMm { get; }
    public IReadOnlyList<PunchCFeatureDto> EffectiveCFeatures { get; }

    private PressbrakeMachineScene3D(
        IReadOnlyList<MachineObstacle> obstacles,
        Aabb3 activeContactZone,
        Aabb3 punchBodyBounds,
        double punchHalfWidthMm,
        double punchTipYMm,
        double stationZMinMm,
        double stationZMaxMm,
        double bedLengthMm,
        IReadOnlyList<PunchCFeatureDto> effectiveCFeatures)
    {
        Obstacles = obstacles;
        ActiveContactZone = activeContactZone;
        PunchBodyBounds = punchBodyBounds;
        PunchHalfWidthMm = punchHalfWidthMm;
        PunchTipYMm = punchTipYMm;
        StationZMinMm = stationZMinMm;
        StationZMaxMm = stationZMaxMm;
        BedLengthMm = bedLengthMm;
        EffectiveCFeatures = effectiveCFeatures;
    }

    public static PressbrakeMachineScene3D Build(
        MachineProfileState profile,
        PunchSnapshot punch,
        DieSnapshot die,
        ToolStationSegmentDto station,
        double thicknessMm,
        double activeThetaDeg,
        double backgaugeX1Mm,
        double backgaugeX2Mm,
        double backgaugeRMm,
        double fingerZ1Mm,
        double fingerZ2Mm,
        double penetrationDepthMm = 2.0,
        double throatDepthMm = 400.0,
        ToolCatalogEntryDto? punchCatalog = null,
        ToolCatalogEntryDto? dieCatalog = null,
        bool? hasLeftHorn = null,
        bool? hasRightHorn = null,
        ToolHolderSpecDto? holder = null,
        DieRiserSpecDto? dieRiser = null)
    {
        double bedLen = Math.Max(400.0, profile.BedLengthMm);
        double zMin = Math.Clamp(station.ZStartMm, 0.0, bedLen);
        double zMax = Math.Clamp(station.ZStartMm + Math.Max(20.0, station.LengthMm), zMin + 20.0, bedLen);

        double halfThetaRad = Math.Clamp(activeThetaDeg, 0.0, 179.0) * 0.5 * (Math.PI / 180.0);
        double dieApexY = activeThetaDeg <= 0.5 ? 0.5 * thicknessMm : -Math.Max(0.0, penetrationDepthMm) * Math.Sin(halfThetaRad);
        double punchTipY = dieApexY + thicknessMm / Math.Max(0.25, Math.Cos(halfThetaRad));

        var pCat = punchCatalog ?? ToolingCatalog.ResolvePunchEntry(punch);
        double punchHeight = Math.Max(65.0, punchCatalog?.WorkingHeightMm ?? punch.HeightMm);
        double punchTopY = punchTipY + punchHeight;
        double bodyHalfW = Math.Max(6.0, pCat.BodyHalfWidthMm);
        var effCFeatures = pCat.CFeatures
            .Select(cf => ToolingDxfCFeatureExtractor.ApplyFlip(cf, station.FlippedOrientation))
            .ToArray();

        // Horn end recess: notch only ends that actually have Left/Right Horn segments active
        double hornRecess = pCat.HasHornEndSegments && station.HornClearanceMm > 0.0 && (zMax - zMin) > 2.0 * station.HornClearanceMm + 20.0
            ? Math.Min(station.HornClearanceMm, 0.28 * (zMax - zMin))
            : 0.0;
        bool leftHorn = hasLeftHorn ?? (hornRecess > 0.0);
        bool rightHorn = hasRightHorn ?? (hornRecess > 0.0);
        double upperZMin = leftHorn ? zMin + hornRecess : zMin;
        double upperZMax = rightHorn ? zMax - hornRecess : zMax;

        var list = new List<MachineObstacle>(18);
        Aabb3 punchBodySummary;

        if (effCFeatures.Length > 0)
        {
            // Multi-prism Gooseneck / Dual-Cavity Omega punch with REAL hollow C-Feature cavity(ies):
            // Supports both single-sided gooseneck and dual-sided narrow-neck (-X and +X) punches!
            var negCf = effCFeatures.FirstOrDefault(f => f.CSide < 0);
            var posCf = effCFeatures.FirstOrDefault(f => f.CSide > 0);
            double rawLow = (negCf, posCf) switch
            {
                (not null, not null) => Math.Min(negCf.CLowMm, posCf.CLowMm),
                (not null, null) => negCf.CLowMm,
                (null, not null) => posCf.CLowMm,
                _ => 20.0,
            };
            double rawHigh = (negCf, posCf) switch
            {
                (not null, not null) => Math.Max(negCf.CHighMm, posCf.CHighMm),
                (not null, null) => negCf.CHighMm,
                (null, not null) => posCf.CHighMm,
                _ => punchHeight - 20.0,
            };
            double cLowY = punchTipY + Math.Clamp(rawLow, 16.0, punchHeight - 28.0);
            double cHighY = punchTipY + Math.Clamp(rawHigh, cLowY - punchTipY + 12.0, punchHeight - 16.0);
            double noseHalfW = Math.Min(10.0, bodyHalfW);

            if (cLowY > punchTipY + 18.5)
            {
                list.Add(new("PUNCH", "PunchGooseLowerNeck", new(
                    new((float)-noseHalfW, (float)(punchTipY + 18.0), (float)zMin),
                    new((float)noseHalfW, (float)cLowY, (float)zMax)), ExcludeAdjacentInContactZone: true));
            }

            // Solid spine stays strictly OUTSIDE every C-Feature cavity (leaving hollow recess(es) genuinely empty!)
            double spineMinX, spineMaxX;
            if (negCf is not null && posCf is not null)
            {
                spineMinX = negCf.CDepthMm;
                spineMaxX = posCf.CDepthMm;
                if (spineMaxX - spineMinX < 4.0)
                {
                    double mid = 0.5 * (spineMinX + spineMaxX);
                    spineMinX = mid - 2.0; spineMaxX = mid + 2.0;
                }
            }
            else if (negCf is not null)
            {
                spineMinX = negCf.CDepthMm;
                spineMaxX = Math.Max(negCf.CDepthMm + 4.6, Math.Min(negCf.CDepthMm + 14.0, bodyHalfW));
            }
            else
            {
                spineMaxX = posCf!.CDepthMm;
                spineMinX = Math.Min(posCf.CDepthMm - 4.6, Math.Max(posCf.CDepthMm - 14.0, -bodyHalfW));
            }

            double maxSpineAbsX = Math.Max(Math.Abs(spineMinX), Math.Abs(spineMaxX));
            double spineLowY = Math.Min(cHighY - 8.0, Math.Max(cLowY, punchTipY + maxSpineAbsX * 1.12 + 2.0));
            var spineBox = new Aabb3(
                new((float)spineMinX, (float)spineLowY, (float)upperZMin),
                new((float)spineMaxX, (float)cHighY, (float)upperZMax));
            list.Add(new("PUNCH", "PunchGooseneckSpine", spineBox, ExcludeAdjacentInContactZone: false));

            // Upper transition & clamp collar above C-high (recessed by Horn at both Z ends when Horn active)
            var clampBox = new Aabb3(
                new(-22f, (float)cHighY, (float)upperZMin),
                new(22f, (float)punchTopY, (float)upperZMax));
            list.Add(new("PUNCH", "PunchClamp", clampBox, ExcludeAdjacentInContactZone: false));
            punchBodySummary = spineBox.Merge(clampBox);
        }
        else
        {
            // Standard Straight Punch: solid body + upper clamp collar
            var punchBody = new Aabb3(
                new((float)-bodyHalfW, (float)(punchTipY + 18.0), (float)zMin),
                new((float)bodyHalfW, (float)punchTopY, (float)zMax));
            list.Add(new("PUNCH", "PunchBody", punchBody, ExcludeAdjacentInContactZone: true));
            list.Add(new("PUNCH", "PunchClamp", new(
                new(-24f, (float)(punchTopY - 22.0), (float)upperZMin),
                new(24f, (float)punchTopY, (float)upperZMax)), ExcludeAdjacentInContactZone: false));
            punchBodySummary = punchBody;
        }

        // 2. DIE (real body width + Multi-V groove offset + optional Die Riser block, kb/08 §2.3)
        double halfV = Math.Max(4.0, die.VOpeningMm * 0.5);
        var (dieXMin, dieXMax) = dieCatalog is not null
            ? ToolingPhysicsRules.ComputeDieBodyXSpanMm(dieCatalog, Math.Max(halfV + 4.0, dieCatalog.BodyHalfWidthMm))
            : (-Math.Max(halfV + 22.0, 32.0), Math.Max(halfV + 22.0, 32.0));
        dieXMin = Math.Min(dieXMin, -(halfV + 2.5));
        dieXMax = Math.Max(dieXMax, halfV + 2.5);
        double dieH = Math.Max(40.0, dieCatalog?.WorkingHeightMm ?? die.HeightMm);
        double riserH = dieRiser is not null ? Math.Max(0.0, dieRiser.HeightMm) : 0.0;
        list.Add(new("DIE", "DieFrontShoulder", new(
            new((float)dieXMin, (float)-dieH, (float)zMin),
            new((float)-(halfV + 1.5), -2.5f, (float)zMax)), ExcludeAdjacentInContactZone: true));
        list.Add(new("DIE", "DieRearShoulder", new(
            new((float)(halfV + 1.5), (float)-dieH, (float)zMin),
            new((float)dieXMax, -2.5f, (float)zMax)), ExcludeAdjacentInContactZone: true));
        list.Add(new("DIE", "DieBase", new(
            new((float)dieXMin, (float)-dieH, (float)zMin),
            new((float)dieXMax, (float)-(halfV * 0.9 + 6.0), (float)zMax)), ExcludeAdjacentInContactZone: true));
        if (dieRiser is not null && riserH > 0.5)
        {
            float rHw = (float)Math.Max(10.0, dieRiser.HalfWidthMm);
            list.Add(new("DIE", "DieRiser", new(
                new(-rHw, (float)-(dieH + riserH), (float)zMin),
                new(rHw, (float)-dieH, (float)zMax)), ExcludeAdjacentInContactZone: false));
        }

        // 2b. INTERMEDIATE HOLDER (asymmetric front clamp lever protrusion, kb/08 §2.3, T08-3)
        double holderH = holder is not null ? Math.Max(0.0, holder.HeightMm) : 0.0;
        if (holder is not null && holderH > 1.0)
        {
            list.Add(new("HOLDER", holder.HolderId, new(
                new((float)-Math.Max(10.0, holder.FrontProtrusionXMm), (float)punchTopY, (float)upperZMin),
                new((float)Math.Max(10.0, holder.RearProtrusionXMm), (float)(punchTopY + holderH), (float)upperZMax)),
                ExcludeAdjacentInContactZone: false));
        }

        // 3. UPPER_BEAM / RAM (automatically elevated above Punch + Intermediate Holder)
        double ramBottomY = punchTopY + holderH;
        list.Add(new("RAM", "UpperBeam", new(
            new(-52f, (float)ramBottomY, 0f),
            new(52f, (float)(ramBottomY + 160.0), (float)bedLen)), ExcludeAdjacentInContactZone: false));

        // 4. LOWER_TABLE / BED (spans full bed below die + riser base)
        double tableTopY = -(dieH + riserH);
        list.Add(new("TABLE", "LowerTable", new(
            new(-95f, (float)(tableTopY - 180.0), 0f),
            new(95f, (float)(tableTopY - 1.0), (float)bedLen)), ExcludeAdjacentInContactZone: false));

        // 5. SIDE_FRAMES / C-FRAME (Left upright Z <= 0, Right upright Z >= bedLen, Throat wall X >= throatDepth)
        list.Add(new("FRAME", "LeftSideFrame", new(
            new(-240f, -350f, -180f), new(550f, 550f, -1.0f)), ExcludeAdjacentInContactZone: false));
        list.Add(new("FRAME", "RightSideFrame", new(
            new(-240f, -350f, (float)(bedLen + 1.0)), new(550f, 550f, (float)(bedLen + 180.0))), ExcludeAdjacentInContactZone: false));
        list.Add(new("FRAME", "ThroatBackFrame", new(
            new((float)Math.Max(220.0, throatDepthMm), -350f, -180f),
            new((float)(Math.Max(220.0, throatDepthMm) + 120.0), 550f, (float)(bedLen + 180.0))), ExcludeAdjacentInContactZone: false));

        // 6. BACKGAUGE_FINGERS (Left finger Z1, Right finger Z2, plus rear gauge beam)
        double x1 = Math.Max(8.0, backgaugeX1Mm);
        double x2 = Math.Max(8.0, backgaugeX2Mm);
        double rY = backgaugeRMm;
        double fHalfW = 10.0;
        list.Add(new("BACKGAUGE", "FingerZ1", new(
            new((float)(x1 + 2.5), (float)(rY - 18.0), (float)(fingerZ1Mm - fHalfW)),
            new((float)(x1 + 38.0), (float)(rY - 1.5), (float)(fingerZ1Mm + fHalfW))), ExcludeAdjacentInContactZone: false));
        list.Add(new("BACKGAUGE", "FingerZ2", new(
            new((float)(x2 + 2.5), (float)(rY - 18.0), (float)(fingerZ2Mm - fHalfW)),
            new((float)(x2 + 38.0), (float)(rY - 1.5), (float)(fingerZ2Mm + fHalfW))), ExcludeAdjacentInContactZone: false));
        list.Add(new("BACKGAUGE", "BackgaugeBeam", new(
            new((float)(Math.Max(x1, x2) + 38.0), (float)(rY - 38.0), 0f),
            new((float)(Math.Max(x1, x2) + 88.0), (float)(rY - 10.0), (float)bedLen)), ExcludeAdjacentInContactZone: false));

        double excX = Math.Max(12.0, 0.72 * die.VOpeningMm);
        var contactExc = new Aabb3(
            new((float)-excX, (float)-(halfV + 12.0), (float)(zMin - 20.0)),
            new((float)excX, (float)(punchTipY + 18.5), (float)(zMax + 20.0)));

        double effHalfW = effCFeatures.Length > 0 ? Math.Min(10.0, bodyHalfW) : bodyHalfW;
        return new PressbrakeMachineScene3D(list, contactExc, punchBodySummary, effHalfW, punchTipY, zMin, zMax, bedLen, effCFeatures);
    }
}

using Pressbrake.Calculation;
using Xunit;

namespace Pressbrake.Calculation.Tests;

/// <summary>
/// 100% C# xUnit port of <c>docs/step-sheet-metal-papers/tools/verify_formulas.py</c> Topics 01–05
/// (complementing Topic 06 in <see cref="AirBendingPhysicsOracleTests"/> and Topic 07 in
/// <see cref="BumpHemJacobianDfmOracleTests"/> so all 7/7 Oracle topics run in xUnit at <c>&lt;= 1e-3</c>).
/// </summary>
public sealed class VerifyFormulasTopics01To05OracleTests
{
    [Fact]
    public void Oracle_Topic01_SlantedCutP16_And_P04Gupta2014Table1All4Rows()
    {
        // P16_Slyadnev2026 p.5: x = t / cos(alpha - pi/2)
        double t = 2.0;
        (double AlphaDeg, double ExpectedX)[] cuts =
        [
            (90.0, 2.0),
            (120.0, 2.0 / Math.Cos(30.0 * Math.PI / 180.0)),
            (60.0, 2.0 / Math.Cos(-30.0 * Math.PI / 180.0)),
        ];
        foreach (var (aDeg, expX) in cuts)
        {
            double x = t / Math.Cos(aDeg * Math.PI / 180.0 - 0.5 * Math.PI);
            Assert.InRange(Math.Abs(x - expX), 0.0, 1e-9);
        }

        // P04_Gupta2014 p.8 Table 1: all 4 published rows (tau=100, Ys=210, t=2, h=10, Kd=1/3)
        const double tau = 100.0, ys = 210.0, tG = 2.0, hG = 10.0, kd = 1.0 / 3.0;
        (int NIie, double TlIie, double TlCie, double TlCee, double Fs, double Fd, double Fh, double H1, double H2, double FdTol)[] rows =
        [
            (3, 130.0, 30.0, 0.0, 26000.0, 4200.0, 5200.0, 2.0 / 3.0, 10.0 - 2.0 / 3.0, 0.1),
            (0, 0.0, 62.83, 0.0, 0.0, 8800.0, 1760.0, 0.0, 10.0, 5.0),
            (1, 50.0, 71.0, 0.0, 10000.0, 9940.0, 2000.0, 2.0 / 3.0, 10.0 - 2.0 / 3.0, 0.1),
            (2, 100.0, 60.0, 0.0, 20000.0, 8400.0, 4000.0, 2.0 / 3.0, 10.0 - 2.0 / 3.0, 0.1),
        ];
        foreach (var r in rows)
        {
            double h1 = r.NIie > 0 ? tG / 3.0 : 0.0;
            double h2 = hG - h1;
            double fs = tau * tG * r.TlIie;
            double fd = kd * ys * tG * (r.TlCie + r.TlCee);
            double fh = 0.2 * Math.Max(fs, fd);
            Assert.InRange(Math.Abs(h1 - r.H1), 0.0, 1e-6);
            Assert.InRange(Math.Abs(h2 - r.H2), 0.0, 1e-6);
            Assert.InRange(Math.Abs(fs - r.Fs), 0.0, 0.1);
            Assert.InRange(Math.Abs(fd - r.Fd), 0.0, r.FdTol);
            Assert.InRange(Math.Abs(fh - r.Fh), 0.0, r.FdTol * 0.25 + 0.1);
        }
    }

    [Fact]
    public void Oracle_Topic02_All6IsoBendCases_KannanP11Equivalence_Hem_And_P10CubeTopology()
    {
        const double t = 2.0, rNat = 2.56;
        double kDinNat = BendCompensationMath.Din6935KIso(rNat, t);
        Assert.InRange(Math.Abs(BendCompensationMath.Din6935KIso(3.0, 1.0) - 0.4443), 0.0, 5e-4);

        (double Ri, double K, double Beta, double ExpBa, double ExpOssb, double ExpBd)[] cases =
        [
            (rNat, kDinNat, 90.0, 5.1265, 4.5600, 3.9935),
            (2.00, 0.3300, 90.0, 4.1783, 4.0000, 3.8217),
            (2.00, 0.4400, 90.0, 4.5239, 4.0000, 3.4761),
            (rNat, kDinNat, 45.0, 7.6897, 11.0088, 14.3279),
            (rNat, kDinNat, 135.0, 2.5632, 1.8888, 1.2144),
            (0.00, 0.3300, 90.0, 1.0367, 2.0000, 2.9633),
        ];
        foreach (var c in cases)
        {
            var res = BendCompensationMath.ComputeIsoBend(c.Ri, t, c.Beta, c.K);
            Assert.InRange(Math.Abs(res.BendAllowanceMm - c.ExpBa), 0.0, 1e-3);
            Assert.InRange(Math.Abs(res.OutsideSetbackMm - c.ExpOssb), 0.0, 1e-3);
            Assert.InRange(Math.Abs(res.BendDeductionMm - c.ExpBd), 0.0, 1e-3);
            Assert.Equal(-res.BendDeductionMm, res.Din6935LengthCorrectionMm, 9);
            Assert.Equal(c.K, BendCompensationMath.KFactorFromBendDeduction(c.Ri, t, res.BendDeductionMm, c.Beta), 9);

            // Kannan P11 equivalence: k_kannan = 0.5 - K_ISO, La = ((Ri + t/2) - k_kannan*t) * theta_rad
            double kKannan = 0.5 - c.K;
            double laKannan = ((c.Ri + 0.5 * t) - kKannan * t) * (res.DeflectionAngleThetaDeg * Math.PI / 180.0);
            Assert.Equal(res.BendAllowanceMm, laKannan, 9);
        }

        // P10_LiuTai2007 cube box topology (F=6, Ec=12 -> Ef=5, Es=7)
        int fCube = 6, ecCube = 12;
        Assert.Equal(5, fCube - 1);
        Assert.Equal(7, ecCube - fCube + 1);
    }

    [Fact]
    public void Oracle_Topic03_P16UnfoldTransform_And_P17DeVinFtuRule()
    {
        // P16_Slyadnev2026: T = T_BA * R * T_R (L1=50, L2=40, Ri=2, t=2, K=0.44, beta=90 deg -> flat=86.5239 mm)
        double l1 = 50.0, l2 = 40.0, rI = 2.0, t = 2.0, k = 0.44;
        var comp = BendCompensationMath.ComputeIsoBend(rI, t, 90.0, k);
        double expectedFlat = l1 + l2 - comp.BendDeductionMm;
        double theta = Math.PI * 0.5;
        double rx0 = l1 - l1, ry0 = l2 - (rI + t);
        double rx1 = rx0 * Math.Cos(-theta) - ry0 * Math.Sin(-theta);
        double ry1 = rx0 * Math.Sin(-theta) + ry0 * Math.Cos(-theta);
        double ux = rx1 + (l1 - (rI + t)) + comp.BendAllowanceMm;
        double uy = ry1;
        Assert.InRange(Math.Abs(ux - expectedFlat), 0.0, 1e-9);
        Assert.InRange(Math.Abs(ux - 86.5239), 0.0, 1e-3);
        Assert.InRange(Math.Abs(uy), 0.0, 1e-9);

        // P17_DeVin1994 p.7-8 FTU-rule: 0.5*W > Db*sin(alpha/2) + Ls*sin(beta)*cos(alpha/2)
        double a = Math.PI * 0.5, b = Math.PI * 0.5;
        double rhs = 15.0 * Math.Sin(0.5 * a) + 25.0 * Math.Sin(b) * Math.Cos(0.5 * a);
        Assert.InRange(Math.Abs(rhs - 28.2843), 0.0, 1e-3);
        Assert.True(0.5 * 60.0 > rhs);     // Straight punch W=60 -> COLLIDE
        Assert.False(-15.0 > rhs);          // Gooseneck recessed W_R=-15 -> CLEAR
    }

    [Fact]
    public void Oracle_Topic04_DeVinToleranceConversion_And_Backgauge2PointSpread()
    {
        double dL = 0.20, dP = 0.10, dAlphaRad = 0.50 * Math.PI / 180.0, l3 = 50.0;
        double tol3Min = 0.5 * dL + dP;
        double tol1Loss = 0.5 * dL + dP + 0.5 * dAlphaRad * l3;
        Assert.InRange(Math.Abs(tol3Min - 0.2000), 0.0, 1e-9);
        Assert.InRange(Math.Abs(tol1Loss - 0.418166), 0.0, 1e-5);

        Assert.True(0.30 >= tol3Min && (0.50 - tol1Loss) > 0.0);  // Case A: PASS
        Assert.False(0.30 >= tol3Min && (0.40 - tol1Loss) > 0.0); // Case B: PRUNE
        Assert.False(0.15 >= tol3Min && (1.00 - tol1Loss) > 0.0); // Case C: PRUNE

        double minSpread = Math.Max(0.45 * 1000.0, 60.0);
        Assert.Equal(450.0, minSpread, 6);
        Assert.True((888.0 - 112.0) >= minSpread);
    }

    [Fact]
    public void Oracle_Topic05_Verlinden2007ZLayout_And_ToolSegmentationDp()
    {
        // P25_Verlinden2007 p.10 worked example: [2,1] -> D_walk=360 mm vs [1,2] -> D_walk=340 mm (optimal)
        static (double Z1, double Z2, double Walk) PlacePair(bool oneFirst)
        {
            double w1 = 100, w2 = 80, l1 = 90, l2 = 80, r1 = 70, r2 = 50;
            double z1, z2;
            if (oneFirst) { z1 = l1 + 0.5 * w1; z2 = z1 + 0.5 * w1 + Math.Max(r1, l2) + 0.5 * w2; }
            else { z2 = l2 + 0.5 * w2; z1 = z2 + 0.5 * w2 + Math.Max(r2, l1) + 0.5 * w1; }
            double walk = Math.Abs(z2 - z1) + Math.Abs(z1 - z2); // seq [1, 2, 1]
            return (z1, z2, walk);
        }
        var p21 = PlacePair(oneFirst: false);
        Assert.Equal(120.0, p21.Z2, 6); Assert.Equal(300.0, p21.Z1, 6); Assert.Equal(360.0, p21.Walk, 6);
        var p12 = PlacePair(oneFirst: true);
        Assert.Equal(140.0, p12.Z1, 6); Assert.Equal(310.0, p12.Z2, 6); Assert.Equal(340.0, p12.Walk, 6);

        // Bounded knapsack Tool Segmentation DP matching verify_formulas.py
        static List<int>? SegmentDp(int lMin, int lMax, (int Len, int Qty)[] stock)
        {
            const int inf = 1_000_000;
            var dpCnt = Enumerable.Repeat(inf, lMax + 1).ToArray();
            var dpLst = new List<int>?[lMax + 1];
            dpCnt[0] = 0; dpLst[0] = [];
            foreach (var (seg, qty) in stock)
                for (int q = 0; q < qty; q++)
                    for (int s = lMax; s >= seg; s--)
                        if (dpCnt[s - seg] + 1 < dpCnt[s]) { dpCnt[s] = dpCnt[s - seg] + 1; dpLst[s] = [.. dpLst[s - seg]!, seg]; }
            int bestS = -1, bestCnt = inf;
            for (int s = lMin; s <= lMax; s++)
                if (dpLst[s] is not null && (dpCnt[s] < bestCnt || (dpCnt[s] == bestCnt && s > bestS))) { bestCnt = dpCnt[s]; bestS = s; }
            return bestS < 0 ? null : dpLst[bestS]!.OrderByDescending(x => x).ToList();
        }

        var coreSegs = SegmentDp(340, 344, [(500, 2), (200, 2), (100, 2), (50, 2), (25, 2), (15, 2), (10, 2)]);
        Assert.NotNull(coreSegs);
        Assert.Equal(4, coreSegs!.Count);
        Assert.InRange(coreSegs.Sum(), 340, 344);

        var euHorn = SegmentDp(140, 144, [(200, 2), (100, 2), (50, 2), (40, 2), (20, 2), (15, 2), (10, 2)]);
        Assert.NotNull(euHorn);
        Assert.Equal([100, 40], euHorn!);
        Assert.Equal(340, 200 + euHorn!.Sum());
    }
}

using Pressbrake.Calculation;
using Xunit;

namespace Pressbrake.Calculation.Tests;

public sealed class BendCompensationMathTests
{
    [Fact]
    public void Din6935KIso_MatchesSchmid2026_AndClampsSmoothlyAtZeroRadius()
    {
        // P13_Schmid2026 p.6: t=1.0, Ri=3.0 -> K_ISO = 0.4443
        Assert.InRange(Math.Abs(BendCompensationMath.Din6935KIso(3.0, 1.0) - 0.4443), 0.0, 0.0005);
        // Zero and tiny radius clamp smoothly at lower bound 0.25 (never negative!)
        foreach (double ri in new[] { 0.0, 0.001, 0.01, 0.05, 0.2 })
        {
            double k = BendCompensationMath.Din6935KIso(ri, 2.0);
            Assert.InRange(k, 0.25, 0.50);
        }
        Assert.Equal(0.25, BendCompensationMath.Din6935KIso(0.0, 2.0), 12);
        Assert.Equal(0.50, BendCompensationMath.Din6935KIso(50.0, 2.0), 12);
    }

    [Fact]
    public void HemCompensation_IsContinuousAsGapApproachesZero_WithNoTan90Singularity()
    {
        var (ba05, ossb05, bd05) = BendCompensationMath.ComputeHemCompensation(2.0, gapMm: 0.0, kHem: 0.50);
        Assert.Equal(Math.PI, ba05, 6);
        Assert.Equal(2.0, ossb05, 6);
        Assert.Equal((2.0 - 0.5 * Math.PI) * 2.0, bd05, 6); // 0.4292 * t

        var (ba38, _, bd38) = BendCompensationMath.ComputeHemCompensation(2.0, gapMm: 0.0, kHem: 0.38);
        var (baEps, _, bdEps) = BendCompensationMath.ComputeHemCompensation(2.0, gapMm: 1e-4, kHem: 0.38);
        Assert.InRange(Math.Abs(baEps - ba38), 0.0, 1e-3);
        Assert.InRange(Math.Abs(bdEps - bd38), 0.0, 1e-3);

        var res = BendCompensationMath.ComputeIsoBend(0.0, 2.0, includedAngleBetaDeg: 0.0, kIsoOverride: 0.38, hemGapMm: 0.0);
        Assert.True(res.IsHem && double.IsFinite(res.BendAllowanceMm) && double.IsFinite(res.BendDeductionMm));
    }

    [Theory]
    [InlineData(45.0, 2.56, 2.0, 0.3518)]
    [InlineData(90.0, 2.00, 2.0, 0.4400)]
    [InlineData(135.0, 2.56, 2.0, 0.3518)]
    public void IsoBendCompensation_RoundTripsKFromBd(double betaDeg, double ri, double t, double k)
    {
        var comp = BendCompensationMath.ComputeIsoBend(ri, t, betaDeg, kIsoOverride: k);
        Assert.False(comp.IsHem);
        Assert.Equal(180.0 - betaDeg, comp.DeflectionAngleThetaDeg, 6);
        Assert.Equal(-comp.BendDeductionMm, comp.Din6935LengthCorrectionMm, 9);
        double kBack = BendCompensationMath.KFactorFromBendDeduction(ri, t, comp.BendDeductionMm, betaDeg);
        Assert.Equal(k, kBack, 9);
    }
}

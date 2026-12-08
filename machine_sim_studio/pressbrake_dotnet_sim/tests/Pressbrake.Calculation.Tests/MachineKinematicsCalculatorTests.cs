using System.Buffers.Binary;
using Pressbrake.Contracts.Dto;
using Xunit;

namespace Pressbrake.Calculation.Tests;

public sealed class MachineKinematicsCalculatorTests
{
    private static AxisDrivetrainConfigDto MakeAxis(
        int motorPpr = 10000,
        int gearNum = 5,
        int gearDen = 1,
        int teethMotor = 24,
        int teethScrew = 48,
        int screwLeadUm = 16000)
        => new(
            "Y1", true, AxisChannelKind.Db25Axis0, PulseOutputModeKind.PulseDirMode0,
            motorPpr, gearNum, gearDen, teethMotor, teethScrew, screwLeadUm,
            InvertPulseDir: false, InvertEncoderDir: false, HomingMethodKind.OrgAndEzLatch, 0x0F);

    [Fact]
    public void ComputeAxis_OddGear7AndPulley24To38_ProducesExactReducedDintRatio()
    {
        var ax = MakeAxis(motorPpr: 10000, gearNum: 7, gearDen: 1, teethMotor: 24, teethScrew: 38, screwLeadUm: 16000);

        var d = MachineKinematicsCalculator.ComputeAxis(
            ax, servoMaxRpm: 3000, ratedTorqueNm: 19.1, peakPct: 250, eff: 0.85, approachMmS: 100.0);

        Assert.Equal("Y1", d.AxisId);
        Assert.Equal(83125, d.PlcRatioNumerator);
        Assert.Equal(12, d.PlcRatioDenominator);
        Assert.False(d.ExceedsSafePulseFreq);
        Assert.True(d.SingleScrewPeakTonnageTon > 18.0);
    }

    [Fact]
    public void ComputeAxis_Standard5To1GearAnd24To48Belt_MatchesExactLeadAndPulseFrequency()
    {
        var ax = MakeAxis(motorPpr: 10000, gearNum: 5, gearDen: 1, teethMotor: 24, teethScrew: 48, screwLeadUm: 16000);

        var d = MachineKinematicsCalculator.ComputeAxis(
            ax, servoMaxRpm: 3000, ratedTorqueNm: 19.1, peakPct: 250, eff: 0.85, approachMmS: 100.0);

        Assert.Equal(10.0, d.TotalReductionRatio, 9);
        Assert.Equal(1.6000, d.EffectiveLeadMmPerRev, 9);
        Assert.Equal(6250.0, d.PulsesPerMm, 9);
        Assert.Equal(6250, d.PlcRatioNumerator);
        Assert.Equal(1, d.PlcRatioDenominator);
        Assert.Equal(80.0, d.MaxSpeedAtMaxRpmMmS, 9);
        Assert.Equal(625_000.0, d.PeakPulseFreqAtApproachHz, 6);
        Assert.False(d.ExceedsSafePulseFreq);
    }

    [Fact]
    public void ComputeAxis_LargePrimeTermsExceeding2Billion_BoundsToDintWithSub1e12RelativeError()
    {
        var highNumAx = MakeAxis(
            motorPpr: 8_388_608, gearNum: 9973, gearDen: 10000, teethMotor: 24, teethScrew: 38, screwLeadUm: 15991);
        var d1 = MachineKinematicsCalculator.ComputeAxis(highNumAx, 3000, 19.1, 250, 0.85, 2.0);

        Assert.InRange(d1.PlcRatioNumerator, 1, MachineKinematicsCalculator.MaxPlcDintRatioTerm);
        Assert.InRange(d1.PlcRatioDenominator, 1, MachineKinematicsCalculator.MaxPlcDintRatioTerm);
        double relErr1 = Math.Abs(((double)d1.PlcRatioNumerator / d1.PlcRatioDenominator) - d1.PulsesPerMm) / d1.PulsesPerMm;
        Assert.True(relErr1 < 1e-12, $"Expected relErr1 < 1e-12, got {relErr1:E4}");

        var highDenAx = MakeAxis(
            motorPpr: 2048, gearNum: 9973, gearDen: 9967, teethMotor: 499, teethScrew: 491, screwLeadUm: 199_999);
        var d2 = MachineKinematicsCalculator.ComputeAxis(highDenAx, 3000, 19.1, 250, 0.85, 100.0);

        Assert.InRange(d2.PlcRatioNumerator, 1, MachineKinematicsCalculator.MaxPlcDintRatioTerm);
        Assert.InRange(d2.PlcRatioDenominator, 1, MachineKinematicsCalculator.MaxPlcDintRatioTerm);
        double relErr2 = Math.Abs(((double)d2.PlcRatioNumerator / d2.PlcRatioDenominator) - d2.PulsesPerMm) / d2.PulsesPerMm;
        Assert.True(relErr2 < 1e-12, $"Expected relErr2 < 1e-12, got {relErr2:E4}");
    }

    [Fact]
    public void ComputeAxis_SafePulseFrequencyGate_FlagsStrictlyAbove1p8Mhz()
    {
        var ax = MakeAxis(motorPpr: 20000, gearNum: 5, gearDen: 1, teethMotor: 24, teethScrew: 48, screwLeadUm: 10000);

        var atLimit = MachineKinematicsCalculator.ComputeAxis(ax, 3000, 19.1, 250, 0.85, approachMmS: 90.0);
        Assert.Equal(1_800_000.0, atLimit.PeakPulseFreqAtApproachHz, 6);
        Assert.False(atLimit.ExceedsSafePulseFreq);

        var overLimit = MachineKinematicsCalculator.ComputeAxis(ax, 3000, 19.1, 250, 0.85, approachMmS: 95.0);
        Assert.True(overLimit.PeakPulseFreqAtApproachHz > 1_800_000.0);
        Assert.True(overLimit.ExceedsSafePulseFreq);
    }

    [Fact]
    public void ComputeAxis_InvalidOrNonFiniteInputs_ThrowArgumentOutOfRangeException()
    {
        var v = MakeAxis();
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(null!, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { MotorPulsesPerRev = 0 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { GearboxNum = 0 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { GearboxDenom = -1 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { PulleyTeethMotor = 0 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { PulleyTeethScrew = 0 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v with { ScrewLeadUm = 0 }, 3000, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 0, 19.1, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 0.0, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, double.NaN, 250, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 0, 0.85, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 250, 0.0, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 250, double.PositiveInfinity, 100.0));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 250, 0.85, -0.1));
        Assert.Throws<ArgumentOutOfRangeException>(() => MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 250, 0.85, double.NaN));

        var zeroSpeed = MachineKinematicsCalculator.ComputeAxis(v, 3000, 19.1, 250, 0.85, 0.0);
        Assert.Equal(0.0, zeroSpeed.PeakPulseFreqAtApproachHz);
    }

    [Fact]
    public void ComputeNoScaleDeflectionMm_RespectsFeedbackModeForceAndMaxCap()
    {
        Assert.Equal(0.0, MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(200.0, YFeedbackModeKind.WithLinearScale, 0.015, 2.0));
        Assert.Equal(0.0, MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(0.0, YFeedbackModeKind.WithoutLinearScaleServoOaOb, 0.015, 2.0));
        Assert.Equal(0.0, MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(-50.0, YFeedbackModeKind.WithoutLinearScaleServoOaOb, 0.015, 2.0));

        double comp20t = MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(
            20.0 * 9.80665, YFeedbackModeKind.WithoutLinearScaleServoOaOb, 0.015, 2.0);
        Assert.Equal(0.30, comp20t, 6);

        double capped = MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(
            500.0 * 9.80665, YFeedbackModeKind.WithoutLinearScaleServoOaOb, 0.015, 2.0);
        Assert.Equal(2.0, capped, 6);
        Assert.Throws<ArgumentOutOfRangeException>(
            () => MachineKinematicsCalculator.ComputeNoScaleDeflectionMm(double.NaN, YFeedbackModeKind.WithoutLinearScaleServoOaOb, 0.015, 2.0));
    }

    [Fact]
    public void ComputeCrowningTargetMm_ReturnsNullWhenDisabledOrNonPositiveAndRoundsTo4Decimals()
    {
        Assert.Null(MachineKinematicsCalculator.ComputeCrowningTargetMm(200.0, 2500.0, false, 0.012));
        Assert.Null(MachineKinematicsCalculator.ComputeCrowningTargetMm(200.0, 0.0, true, 0.012));
        Assert.Null(MachineKinematicsCalculator.ComputeCrowningTargetMm(0.0, 2500.0, true, 0.012));
        Assert.Null(MachineKinematicsCalculator.ComputeCrowningTargetMm(-10.0, 2500.0, true, 0.012));

        double? target = MachineKinematicsCalculator.ComputeCrowningTargetMm(50.0 * 9.80665, 2500.0, true, 0.01234);
        Assert.Equal(0.2468, target);
        Assert.Throws<ArgumentOutOfRangeException>(
            () => MachineKinematicsCalculator.ComputeCrowningTargetMm(double.NaN, 2500.0, true, 0.012));
    }

    [Fact]
    public void ComputeStagingCrc32_MatchesIeee8023LittleEndianAndSimulatorForNegativeInts()
    {
        Assert.Equal(0x9BE3_E0A3u, MachineKinematicsCalculator.ComputeStagingCrc32([0x3433_3231]));
        Assert.Equal(0u, MachineKinematicsCalculator.ComputeStagingCrc32([]));
        Assert.Throws<ArgumentNullException>(() => MachineKinematicsCalculator.ComputeStagingCrc32(null!));

        int[] mixed = [6250, 1, -1, int.MinValue, int.MaxValue, -123_456_789];
        Assert.Equal(ReferenceLittleEndianCrc32(mixed), MachineKinematicsCalculator.ComputeStagingCrc32(mixed));
    }

    private static uint ReferenceLittleEndianCrc32(IReadOnlyList<int> regs)
    {
        uint crc = 0xFFFF_FFFFu;
        Span<byte> b = stackalloc byte[4];
        foreach (int r in regs)
        {
            BinaryPrimitives.WriteInt32LittleEndian(b, r);
            for (int i = 0; i < 4; i++)
            {
                crc ^= b[i];
                for (int k = 0; k < 8; k++) crc = (crc & 1u) != 0u ? (crc >> 1) ^ 0xEDB8_8320u : crc >> 1;
            }
        }
        return ~crc;
    }
}

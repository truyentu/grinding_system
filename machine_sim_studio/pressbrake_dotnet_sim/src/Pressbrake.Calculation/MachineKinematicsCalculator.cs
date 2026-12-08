using System.Buffers.Binary;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Calculation;

public static class MachineKinematicsCalculator
{
    public const double MaxSafePulseFrequencyHz = 1_800_000.0;
    public const int MaxPlcDintRatioTerm = 2_000_000_000;

    private const double GravityKnPerTon = 9.80665;
    private const uint Crc32Polynomial = 0xEDB8_8320u;

    public static DerivedAxisKinematicsDto ComputeAxis(
        AxisDrivetrainConfigDto ax, int servoMaxRpm, double ratedTorqueNm, int peakPct, double eff, double approachMmS)
    {
        if (ax is null || string.IsNullOrWhiteSpace(ax.AxisId))
            throw new ArgumentOutOfRangeException(nameof(ax), "Axis drivetrain configuration must be non-null.");

        RequirePositive(ax.MotorPulsesPerRev, nameof(ax.MotorPulsesPerRev));
        RequirePositive(ax.GearboxNum, nameof(ax.GearboxNum));
        RequirePositive(ax.GearboxDenom, nameof(ax.GearboxDenom));
        RequirePositive(ax.PulleyTeethMotor, nameof(ax.PulleyTeethMotor));
        RequirePositive(ax.PulleyTeethScrew, nameof(ax.PulleyTeethScrew));
        RequirePositive(ax.ScrewLeadUm, nameof(ax.ScrewLeadUm));
        RequirePositive(servoMaxRpm, nameof(servoMaxRpm));
        RequireFinitePositive(ratedTorqueNm, nameof(ratedTorqueNm));
        RequirePositive(peakPct, nameof(peakPct));
        RequireFinitePositive(eff, nameof(eff));
        RequireFiniteNonNegative(approachMmS, nameof(approachMmS));

        double iTotal = ((double)ax.GearboxNum / ax.GearboxDenom) * ((double)ax.PulleyTeethScrew / ax.PulleyTeethMotor);
        double effLeadMm = (ax.ScrewLeadUm / 1000.0) / iTotal;

        Int128 rawNum = (Int128)1000 * ax.MotorPulsesPerRev * ax.GearboxNum * ax.PulleyTeethScrew;
        Int128 rawDen = (Int128)ax.ScrewLeadUm * ax.GearboxDenom * ax.PulleyTeethMotor;
        Int128 g = Gcd(rawNum, rawDen);
        Int128 n = rawNum / g, d = rawDen / g;

        var (plcNum, plcDen) = BoundToDint(n, d);
        double pulsesPerMm = (double)n / (double)d;
        double maxSpeedMmS = (servoMaxRpm / 60.0) * effLeadMm;
        double freqHz = approachMmS * pulsesPerMm;
        double peakTorqueNm = ratedTorqueNm * (peakPct / 100.0);
        double peakForceN = (2.0 * Math.PI * peakTorqueNm * iTotal * eff) / (ax.ScrewLeadUm * 1e-6);
        double peakTon = (peakForceN / 1000.0) / GravityKnPerTon;

        return new DerivedAxisKinematicsDto(
            ax.AxisId, iTotal, effLeadMm, pulsesPerMm, plcNum, plcDen,
            maxSpeedMmS, freqHz, peakTon, freqHz > MaxSafePulseFrequencyHz);
    }

    public static double ComputeNoScaleDeflectionMm(
        double predictedForceKn, YFeedbackModeKind feedbackMode, double complianceMmPerTon, double maxCapMm)
    {
        if (!Enum.IsDefined(feedbackMode))
            throw new ArgumentOutOfRangeException(nameof(feedbackMode), feedbackMode, "Undefined feedback mode.");
        if (!double.IsFinite(predictedForceKn))
            throw new ArgumentOutOfRangeException(nameof(predictedForceKn), predictedForceKn, "Force must be finite.");
        RequireFiniteNonNegative(complianceMmPerTon, nameof(complianceMmPerTon));
        RequireFiniteNonNegative(maxCapMm, nameof(maxCapMm));

        if (feedbackMode == YFeedbackModeKind.WithLinearScale
            || predictedForceKn <= 0.0 || complianceMmPerTon <= 0.0 || maxCapMm <= 0.0)
            return 0.0;

        double rawMm = (predictedForceKn / GravityKnPerTon) * complianceMmPerTon;
        return !double.IsFinite(rawMm) ? maxCapMm : Math.Min(maxCapMm, rawMm);
    }

    public static double? ComputeCrowningTargetMm(
        double predictedForceKn, double bendLengthMm, bool crowningEnabled, double gainMmPerTonPerM)
    {
        if (!double.IsFinite(predictedForceKn))
            throw new ArgumentOutOfRangeException(nameof(predictedForceKn), predictedForceKn, "Force must be finite.");
        if (!double.IsFinite(bendLengthMm))
            throw new ArgumentOutOfRangeException(nameof(bendLengthMm), bendLengthMm, "Bend length must be finite.");
        RequireFiniteNonNegative(gainMmPerTonPerM, nameof(gainMmPerTonPerM));

        if (!crowningEnabled || bendLengthMm <= 0.0 || predictedForceKn <= 0.0)
            return null;

        double tonPerM = (predictedForceKn / GravityKnPerTon) / (bendLengthMm / 1000.0);
        double targetMm = tonPerM * gainMmPerTonPerM;
        if (!double.IsFinite(targetMm))
            throw new ArgumentOutOfRangeException(nameof(predictedForceKn), "Computed crowning target overflowed.");
        return Math.Round(targetMm, 4);
    }

    public static uint ComputeStagingCrc32(IReadOnlyList<int> registers)
    {
        ArgumentNullException.ThrowIfNull(registers);
        uint crc = 0xFFFF_FFFFu;
        Span<byte> buf = stackalloc byte[4];
        for (int i = 0; i < registers.Count; i++)
        {
            BinaryPrimitives.WriteInt32LittleEndian(buf, registers[i]);
            for (int b = 0; b < 4; b++)
            {
                crc ^= buf[b];
                for (int bit = 0; bit < 8; bit++)
                    crc = (crc & 1u) != 0u ? (crc >> 1) ^ Crc32Polynomial : crc >> 1;
            }
        }
        return ~crc;
    }

    private static Int128 Gcd(Int128 a, Int128 b)
    {
        while (b != 0) { Int128 t = b; b = a % b; a = t; }
        return a <= 0 ? 1 : a;
    }

    private static (int Num, int Den) BoundToDint(Int128 n, Int128 d)
    {
        if (n <= MaxPlcDintRatioTerm && d <= MaxPlcDintRatioTerm)
            return ((int)n, (int)d);

        Int128 a = n, b = d, p0 = 0, q0 = 1, p1 = 1, q1 = 0;
        while (b != 0)
        {
            Int128 q = a / b, r = a % b;
            Int128 p2 = q * p1 + p0, q2 = q * q1 + q0;
            if (p2 > MaxPlcDintRatioTerm || q2 > MaxPlcDintRatioTerm)
            {
                Int128 tp = p1 == 0 ? q : (MaxPlcDintRatioTerm - p0) / p1;
                Int128 tq = q1 == 0 ? q : (MaxPlcDintRatioTerm - q0) / q1;
                Int128 t = Int128.Min(tp, tq);
                if (t > 0)
                {
                    Int128 ps = t * p1 + p0, qs = t * q1 + q0;
                    if (p1 == 0 || q1 == 0 || (a - t * b) * q1 < b * qs) { p1 = ps; q1 = qs; }
                }
                break;
            }
            p0 = p1; q0 = q1; p1 = p2; q1 = q2; a = b; b = r;
        }

        return ((int)Int128.Clamp(p1, 1, MaxPlcDintRatioTerm), (int)Int128.Clamp(q1, 1, MaxPlcDintRatioTerm));
    }

    private static void RequirePositive(int value, string paramName)
    {
        if (value <= 0) throw new ArgumentOutOfRangeException(paramName, value, "Value must be > 0.");
    }

    private static void RequireFinitePositive(double value, string paramName)
    {
        if (!double.IsFinite(value) || value <= 0.0)
            throw new ArgumentOutOfRangeException(paramName, value, "Value must be finite and > 0.");
    }

    private static void RequireFiniteNonNegative(double value, string paramName)
    {
        if (!double.IsFinite(value) || value < 0.0)
            throw new ArgumentOutOfRangeException(paramName, value, "Value must be finite and >= 0.");
    }
}

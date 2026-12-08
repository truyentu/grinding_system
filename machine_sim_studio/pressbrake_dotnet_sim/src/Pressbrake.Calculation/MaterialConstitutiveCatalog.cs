using Pressbrake.Contracts.Dto;

namespace Pressbrake.Calculation;

/// <summary>
/// Commercial constitutive material library (<c>P31_Vorkov2018Circ</c> Tables 1–4 + <c>Al5052</c>)
/// and unit-moment evaluators (<c>Swift</c> Eqs. 15–17, <c>Aerens</c> Eqs. 7/12–13,
/// <c>Unit-Moment Swift Table 3</c>, <c>Unit-Moment Aerens Table 4</c> Eqs. 18–19).
/// </summary>
public static class MaterialConstitutiveCatalog
{
    public const string ModeAuto = "AUTO";
    public const string ModeSwift = "SWIFT";
    public const string ModeSwiftSimplified = "SWIFT_SIMP";
    public const string ModeAerensTensile = "AERENS_TENSILE";
    public const string ModeSwiftUmTable3 = "SWIFT_UM";
    public const string ModeAerensUmTable4 = "AERENS_UM";

    public static readonly MaterialConstitutiveDto S235Jr = new(
        "S235JR", "St-37 / S235JR", 220_000.0, 162_000.0, 0.30, 235.0, 400.0,
        659.0, 0.220, 0.021, 0.20, 26.0, ModeSwift);

    public static readonly MaterialConstitutiveDto Aisi304 = new(
        "AISI304", "AISI 304 (1.4301)", 220_000.0, 145_000.0, 0.30, 290.0, 620.0,
        1491.0, 0.511, 0.044, 0.20, 45.0, ModeSwift);

    public static readonly MaterialConstitutiveDto Aisi316L = new(
        "AISI316L", "AISI 316L (1.4404)", 193_000.0, 134_000.0, 0.30, 270.0, 580.0,
        1337.0, 0.504, 0.048, 0.20, 40.0, ModeSwift);

    public static readonly MaterialConstitutiveDto Al5052 = new(
        "AL5052", "Aluminum 5052-H32", 70_000.0, 60_000.0, 0.33, 193.0, 228.0,
        390.0, 0.190, 0.005, 0.20, 12.0, ModeSwift);

    public static readonly MaterialConstitutiveDto Strenx700Mc = new(
        "STRENX700MC", "Strenx 700 MC", 205_000.0, 188_000.0, 0.30, 700.0, 800.0,
        1088.0, 0.073, 0.007, 0.20, 12.0, ModeAerensUmTable4,
        AerensKMpa: 1253.0, AerensN: 0.140, AerensEps0: 0.034, AerensSigmaElMpa: 702.8, AerensEpsEl: 0.0034,
        UnitMomentSwiftCMpa: 331.4, UnitMomentSwiftN: 0.148, UnitMomentSwiftEpsD: 0.0,
        UnitMomentAerensCMpa: 302.0, UnitMomentAerensN: 0.109, UnitMomentAerensEpsD: 0.008,
        UnitMomentAerensEbMpa: 37_546.0, UnitMomentAerensSigmaElMpa: 112.6, UnitMomentAerensEpsBEl: 0.003);

    public static readonly MaterialConstitutiveDto Strenx1300 = new(
        "STRENX1300", "Strenx 1300", 197_500.0, 182_000.0, 0.30, 1300.0, 1450.0,
        2540.0, 0.133, 0.000, 0.30, 8.0, ModeAerensUmTable4,
        AerensKMpa: 2138.0, AerensN: 0.081, AerensEps0: 0.000, AerensSigmaElMpa: 1098.4, AerensEpsEl: 0.0056,
        UnitMomentSwiftCMpa: 495.0, UnitMomentSwiftN: 0.050, UnitMomentSwiftEpsD: 0.0,
        UnitMomentAerensCMpa: 450.0, UnitMomentAerensN: 0.000, UnitMomentAerensEpsD: 0.000,
        UnitMomentAerensEbMpa: 36_123.0, UnitMomentAerensSigmaElMpa: 180.6, UnitMomentAerensEpsBEl: 0.005);

    public static IReadOnlyList<MaterialConstitutiveDto> BuiltInAll { get; } =
        [S235Jr, Aisi304, Aisi316L, Al5052, Strenx700Mc, Strenx1300];

    public static MaterialConstitutiveDto Resolve(string? codeOrName, double? utsOverrideMpa = null)
    {
        string raw = (codeOrName ?? string.Empty).Trim().ToUpperInvariant();
        MaterialConstitutiveDto matched =
            raw.Contains("1300", StringComparison.Ordinal) || raw.Contains("HARDOX", StringComparison.Ordinal) ? Strenx1300 :
            raw.Contains("700", StringComparison.Ordinal) || raw.Contains("STRENX", StringComparison.Ordinal) ? Strenx700Mc :
            raw.Contains("316", StringComparison.Ordinal) ? Aisi316L :
            raw.Contains("304", StringComparison.Ordinal) || raw.Contains("STAINLESS", StringComparison.Ordinal) || raw.Contains("INOX", StringComparison.Ordinal) ? Aisi304 :
            raw.Contains("5052", StringComparison.Ordinal) || raw.Contains("ALUM", StringComparison.Ordinal) || raw.Contains("AL-", StringComparison.Ordinal) ? Al5052 :
            S235Jr;

        if (utsOverrideMpa is double uts && double.IsFinite(uts) && uts > 50.0 && Math.Abs(uts - matched.UtsMpa) > 1.0 && matched == S235Jr && !raw.Contains("S235", StringComparison.Ordinal) && !raw.Contains("ST-37", StringComparison.Ordinal))
        {
            double scale = uts / matched.UtsMpa;
            return matched with
            {
                UtsMpa = uts,
                YieldStrengthMpa = Math.Round(matched.YieldStrengthMpa * scale, 1),
                SwiftKMpa = Math.Round(matched.SwiftKMpa * scale, 1),
            };
        }
        return matched;
    }

    public static (double SigmaAMpa, string ModelUsed) EvaluateUnitMoment(
        double epsB, MaterialConstitutiveDto mat, string? modeOverride = null)
    {
        if (!double.IsFinite(epsB) || epsB <= 0.0)
            throw new ArgumentOutOfRangeException(nameof(epsB), "Bending strain eps_b must be positive.");
        string mode = string.IsNullOrWhiteSpace(modeOverride) || string.Equals(modeOverride, ModeAuto, StringComparison.OrdinalIgnoreCase)
            ? mat.HardeningMode
            : modeOverride.Trim().ToUpperInvariant();

        return mode switch
        {
            ModeAerensUmTable4 when mat.UnitMomentAerensCMpa.HasValue => (ComputeUnitMomentAerensTable4(epsB, mat), ModeAerensUmTable4),
            ModeSwiftUmTable3 when mat.UnitMomentSwiftCMpa.HasValue => (ComputeUnitMomentSwiftTable3(epsB, mat), ModeSwiftUmTable3),
            ModeAerensTensile when mat.AerensKMpa.HasValue => (ComputeAerensTensileUnitMoment(epsB, mat), ModeAerensTensile),
            ModeSwiftSimplified => (ComputeSwiftUnitMomentSimplified(epsB, mat), ModeSwiftSimplified),
            _ => (ComputeSwiftUnitMomentExact(epsB, mat), ModeSwift),
        };
    }

    /// <summary>Exact plane-strain Swift unit moment <c>σ_A*</c> (<c>P31_Vorkov2018Circ</c> Eq. 15).</summary>
    public static double ComputeSwiftUnitMomentExact(double epsB, MaterialConstitutiveDto mat)
    {
        double cPs = Math.Pow(2.0 / Math.Sqrt(3.0), mat.SwiftN + 1.0);
        double e0 = Math.Max(0.0, mat.SwiftEps0);
        double termA = (Math.Pow(epsB + e0, mat.SwiftN + 2.0) - Math.Pow(e0, mat.SwiftN + 2.0)) / (mat.SwiftN + 2.0);
        double termB = e0 * (Math.Pow(epsB + e0, mat.SwiftN + 1.0) - Math.Pow(e0, mat.SwiftN + 1.0)) / (mat.SwiftN + 1.0);
        return cPs * (mat.SwiftKMpa / (2.0 * epsB * epsB)) * (termA - termB);
    }

    /// <summary>Simplified Swift unit moment (<c>P31_Vorkov2018Circ</c> Eqs. 16–17).</summary>
    public static double ComputeSwiftUnitMomentSimplified(double epsB, MaterialConstitutiveDto mat)
    {
        double cPs = Math.Pow(2.0 / Math.Sqrt(3.0), mat.SwiftN + 1.0);
        double e0 = Math.Max(0.0, mat.SwiftEps0);
        double eD = e0 > 0.0 && mat.SwiftN > 1e-9 ? e0 * Math.Pow(1.0 + 0.5 * mat.SwiftN, 1.0 / mat.SwiftN) : 0.0;
        return cPs * (mat.SwiftKMpa / (2.0 * (mat.SwiftN + 2.0))) * Math.Pow(epsB + eD, mat.SwiftN);
    }

    /// <summary>Measured Unit-Moment Swift-like fit (<c>P31_Vorkov2018Circ</c> Table 3).</summary>
    public static double ComputeUnitMomentSwiftTable3(double epsB, MaterialConstitutiveDto mat)
    {
        double c = mat.UnitMomentSwiftCMpa ?? throw new InvalidOperationException($"Material '{mat.MaterialCode}' lacks P31 Table 3 parameters.");
        double n = mat.UnitMomentSwiftN ?? 0.0;
        double ed = mat.UnitMomentSwiftEpsD ?? 0.0;
        return c * Math.Pow(Math.Max(1e-9, epsB + ed), n);
    }

    /// <summary>Measured Unit-Moment Aerens-like fit (<c>P31_Vorkov2018Circ</c> Eqs. 18–19, Table 4).</summary>
    public static double ComputeUnitMomentAerensTable4(double epsB, MaterialConstitutiveDto mat)
    {
        double c = mat.UnitMomentAerensCMpa ?? throw new InvalidOperationException($"Material '{mat.MaterialCode}' lacks P31 Table 4 parameters.");
        double n = mat.UnitMomentAerensN ?? 0.0;
        double ed = mat.UnitMomentAerensEpsD ?? 0.0;
        double eb = mat.UnitMomentAerensEbMpa ?? 36_000.0;
        double sEl = mat.UnitMomentAerensSigmaElMpa ?? 100.0;
        double eBEl = mat.UnitMomentAerensEpsBEl ?? 0.003;

        if (epsB <= eBEl)
            return Math.Min(sEl, eb * epsB);

        double asympAtEl = c * Math.Pow(Math.Max(1e-9, eBEl + ed), n);
        double kb = eb / Math.Max(1e-6, asympAtEl - sEl);
        double asymp = c * Math.Pow(Math.Max(1e-9, epsB + ed), n);
        return (1.0 - Math.Exp(-kb * (epsB - eBEl))) * (asymp - sEl) + sEl;
    }

    /// <summary>Numerical Simpson integration of <c>P31</c> Eq. 7 with Aerens tensile law (Eqs. 8–9, 12–13, Table 2).</summary>
    public static double ComputeAerensTensileUnitMoment(double epsB, MaterialConstitutiveDto mat)
    {
        double kA = mat.AerensKMpa ?? throw new InvalidOperationException($"Material '{mat.MaterialCode}' lacks P31 Table 2 Aerens parameters.");
        double nA = mat.AerensN ?? 0.1;
        double e0A = mat.AerensEps0 ?? 0.0;
        double sEl = mat.AerensSigmaElMpa ?? mat.YieldStrengthMpa;
        double eEl = mat.AerensEpsEl ?? (sEl / mat.ElasticModulusMpa);
        double denom = Math.Max(1e-6, kA * Math.Pow(Math.Max(1e-9, eEl + e0A), nA) - sEl);
        double kExp = mat.ElasticModulusMpa / denom;
        double ps = 2.0 / Math.Sqrt(3.0);

        const int steps = 200;
        double h = epsB / steps;
        double sum = 0.0;
        for (int i = 0; i <= steps; i++)
        {
            double ex = i * h;
            double ef = ps * ex;
            double sf = ef <= eEl
                ? Math.Min(sEl, mat.ElasticModulusMpa * ef)
                : (1.0 - Math.Exp(-kExp * (ef - eEl))) * (kA * Math.Pow(Math.Max(1e-9, ef + e0A), nA) - sEl) + sEl;
            double val = (ps * sf) * ex;
            double w = (i == 0 || i == steps) ? 1.0 : ((i & 1) == 1 ? 4.0 : 2.0);
            sum += w * val;
        }
        double integral = (h / 3.0) * sum;
        return integral / (2.0 * epsB * epsB);
    }
}

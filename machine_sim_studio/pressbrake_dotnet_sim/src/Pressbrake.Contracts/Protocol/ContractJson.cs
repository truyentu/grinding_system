using System.Collections.ObjectModel;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace Pressbrake.Contracts.Protocol;

public sealed class StrictStringEnumConverter<TEnum>()
    : JsonStringEnumConverter<TEnum>(namingPolicy: null, allowIntegerValues: false)
    where TEnum : struct, Enum;

public static class ContractJson
{
    public static JsonSerializerOptions DefaultOptions { get; } = CreateDefaultOptions();

    private static JsonSerializerOptions CreateDefaultOptions()
    {
        var options = new JsonSerializerOptions
        {
            PropertyNamingPolicy = null,
            PropertyNameCaseInsensitive = false,
            RespectNullableAnnotations = true,
            RespectRequiredConstructorParameters = true
        };
        options.MakeReadOnly(populateMissingResolver: true);
        return options;
    }
}

internal static class ContractGuard
{
    public static string RequireExact(string value, string expected, string paramName)
        => string.Equals(value, expected, StringComparison.Ordinal)
            ? value
            : throw new ArgumentException($"Value must be exact advisory badge '{expected}'.", paramName);

    public static double RequireFinite(double value, string paramName)
        => double.IsFinite(value)
            ? value
            : throw new ArgumentOutOfRangeException(paramName, value, "Value must be finite (not NaN or Infinity).");

    public static double? RequireFinite(double? value, string paramName)
        => value.HasValue ? RequireFinite(value.Value, paramName) : null;

    public static IReadOnlyList<T> Snapshot<T>(IReadOnlyList<T> source, string paramName)
    {
        ArgumentNullException.ThrowIfNull(source, paramName);
        if (source.Count == 0) return Array.Empty<T>();
        var copy = new T[source.Count];
        for (var i = 0; i < source.Count; i++) copy[i] = source[i];
        return new ReadOnlyCollection<T>(copy);
    }

    public static bool SeqEq<T>(IReadOnlyList<T> left, IReadOnlyList<T> right)
    {
        if (ReferenceEquals(left, right)) return true;
        if (left.Count != right.Count) return false;
        var cmp = EqualityComparer<T>.Default;
        for (var i = 0; i < left.Count; i++)
            if (!cmp.Equals(left[i], right[i])) return false;
        return true;
    }

    public static void AddSeq<T>(ref HashCode hash, IReadOnlyList<T> items)
    {
        hash.Add(items.Count);
        for (var i = 0; i < items.Count; i++) hash.Add(items[i]);
    }
}

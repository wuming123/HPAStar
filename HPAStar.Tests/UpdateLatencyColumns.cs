using System.Collections.Concurrent;
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using BenchmarkDotNet.Configs;
using BenchmarkDotNet.Reports;
using BenchmarkDotNet.Running;

namespace HPAStar;

public sealed class UpdateLatencyConfig : ManualConfig
{
    public UpdateLatencyConfig() { foreach (string name in new[] { "单次P50µs", "单次P95µs", "单次Maxµs" }) AddColumn(new UpdateLatencyColumn(name)); }
}
internal sealed record UpdateLatencyMetrics(UpdateCase Scenario, double MedianUs, double P95Us, double MaxUs, int Gen0, int Gen1, int Gen2, double[] SamplesUs);
internal static class UpdateLatencyEvaluation
{
    private static readonly ConcurrentDictionary<UpdateCase, Lazy<UpdateLatencyMetrics>> Cache = new();
    private static readonly ConcurrentDictionary<string, byte> Exported = new();
    internal static UpdateLatencyMetrics Get(UpdateCase scenario) => Cache.GetOrAdd(scenario, s => new Lazy<UpdateLatencyMetrics>(() => Measure(s))).Value;
    private static UpdateLatencyMetrics Measure(UpdateCase scenario)
    {
        var benchmark = new UpdateBenchmark { Scenario = scenario }; benchmark.Setup();
        int g0 = GC.CollectionCount(0), g1 = GC.CollectionCount(1), g2 = GC.CollectionCount(2);
        var samples = benchmark.MeasureSingleCommitLatencies(32);
        int end0 = GC.CollectionCount(0), end1 = GC.CollectionCount(1), end2 = GC.CollectionCount(2);
        var sorted = samples.Order().ToArray();
        return new(scenario, (sorted[127] + sorted[128]) / 2, sorted[(int)Math.Ceiling(sorted.Length * .95) - 1], sorted[^1],
            end0 - g0, end1 - g1, end2 - g2, samples);
    }
    internal static void Export(string directory, UpdateLatencyMetrics metrics)
    {
        string path = Path.Combine(directory, $"UpdateLatency-{metrics.Scenario}.json");
        if (Exported.TryAdd(path, 0))
        {
            Directory.CreateDirectory(directory);
            File.WriteAllText(path, JsonSerializer.Serialize(metrics, new JsonSerializerOptions { WriteIndented = true, Converters = { new JsonStringEnumConverter() } }));
        }
    }
}
internal sealed class UpdateLatencyColumn(string name) : ReportColumn(name)
{
    public override bool IsNumeric => true;
    public override int PriorityInCategory => 10;
    public override string Legend => "Separate host diagnostic pass: 256 edit+commit samples on the same four positions; includes edit and restore, not the distribution of BDN iteration means. Raw ordered samples and GC counts exported to UpdateLatency-*.json.";
    public override string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style)
    {
        var metrics = UpdateLatencyEvaluation.Get((UpdateCase)BenchmarkReportColumns.Scenario(benchmarkCase));
        UpdateLatencyEvaluation.Export(summary.ResultsDirectoryPath, metrics);
        double value = ColumnName == "单次P50µs" ? metrics.MedianUs : ColumnName == "单次P95µs" ? metrics.P95Us : metrics.MaxUs;
        return value.ToString("F1", CultureInfo.InvariantCulture);
    }
}

using BenchmarkDotNet.Columns;
using BenchmarkDotNet.Configs;
using BenchmarkDotNet.Reports;
using BenchmarkDotNet.Running;
using System.Globalization;

namespace HPAStar;

public sealed class PathQualityConfig : ManualConfig
{
    public PathQualityConfig()
    {
        foreach (string metric in new[] { "CostAvg%", "CostP95%", "CostMax%", "StepsAvg%", "Reached" })
            AddColumn(new PathQualityColumn(metric));
    }
}

internal sealed class PathQualityColumn(string metric) : IColumn
{
    public string Id => metric;
    public string ColumnName => metric;
    public bool AlwaysShow => true;
    public ColumnCategory Category => ColumnCategory.Custom;
    public int PriorityInCategory => metric switch { "CostAvg%" => 0, "CostP95%" => 1, "CostMax%" => 2, "StepsAvg%" => 3, _ => 4 };
    public bool IsNumeric => metric != "Reached";
    public UnitType UnitType => UnitType.Dimensionless;
    public string Legend => metric == "Reached" ? "Reachable pairs / total pairs; mismatches or invalid paths fail quality evaluation."
        : "Per-query percentage excess vs the cost-optimal Flat A* path. Steps may be negative on weighted maps. Evaluated outside timed code.";
    public bool IsAvailable(Summary summary) => true;
    public bool IsDefault(Summary summary, BenchmarkCase benchmarkCase) => false;
    public string GetValue(Summary summary, BenchmarkCase benchmarkCase) => GetValue(summary, benchmarkCase, summary.Style);
    public string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style)
    {
        T Param<T>(string name) => (T)(benchmarkCase.Parameters.Items.Single(p => p.Name == name).Value
            ?? throw new InvalidOperationException($"Missing benchmark parameter: {name}"));
        var quality = PathQualityEvaluation.Get(Param<QueryCase>("Scenario"));
        if (metric == "Reached") return $"{quality.Reachable}/{quality.Queries}";
        if (quality.Reachable == 0) return "NA";
        if (benchmarkCase.Descriptor.WorkloadMethod.Name == nameof(PathfindingBenchmark.RunFlatAStarBatch)) return "0.000";
        double value = metric switch
        {
            "CostAvg%" => quality.CostMeanPct,
            "CostP95%" => quality.CostP95Pct,
            "CostMax%" => quality.CostMaxPct,
            _ => quality.StepsMeanPct
        };
        return double.IsNaN(value) ? "NA" : value.ToString("F3", CultureInfo.InvariantCulture);
    }
}

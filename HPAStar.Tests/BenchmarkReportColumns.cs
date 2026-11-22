using System.Globalization;
using BenchmarkDotNet.Columns;
using BenchmarkDotNet.Reports;
using BenchmarkDotNet.Running;

namespace HPAStar;

internal static class BenchmarkReportColumns
{
    internal static readonly IColumn[] Common = [new ScenarioColumn("地图"), new ScenarioColumn("尺寸"), new ScenarioColumn("权重"), new ScenarioColumn("操作"), new SampleCountColumn(), new AccuracyColumn()];
    internal static object Scenario(BenchmarkCase benchmark) => benchmark.Parameters.Items.Single(p => p.Name == "Scenario").Value!;
    internal static TerrainCase Terrain(object scenario) => scenario switch { QueryCase q => q.Terrain, UpdateCase u => u.Terrain, TerrainCase t => t, _ => throw new ArgumentException("Unknown benchmark scenario") };
}
internal abstract class ReportColumn(string name) : IColumn
{
    public string Id => name;
    public string ColumnName => name;
    public bool AlwaysShow => true;
    public virtual ColumnCategory Category => ColumnCategory.Custom;
    public virtual int PriorityInCategory => 0;
    public virtual bool IsNumeric => false;
    public UnitType UnitType => UnitType.Dimensionless;
    public abstract string Legend { get; }
    public bool IsAvailable(Summary summary) => true;
    public bool IsDefault(Summary summary, BenchmarkCase benchmarkCase) => false;
    public string GetValue(Summary summary, BenchmarkCase benchmarkCase) => GetValue(summary, benchmarkCase, summary.Style);
    public abstract string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style);
}
internal sealed class ScenarioColumn(string name) : ReportColumn(name)
{
    public override ColumnCategory Category => ColumnCategory.Params;
    public override int PriorityInCategory => ColumnName switch { "地图" => -10, "尺寸" => -9, "权重" => -8, _ => -7 };
    public override string Legend => "Fixed scenario metadata; operations include both edit and restore directions. Distance is Manhattan distance.";
    public override string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style)
    {
        object scenario = BenchmarkReportColumns.Scenario(benchmarkCase);
        var terrain = BenchmarkReportColumns.Terrain(scenario);
        return ColumnName switch
        {
            "地图" => terrain.Map switch { MapKind.Empty => "空地图", MapKind.RandomObstacles => "随机障碍20%", _ => "迷宫" },
            "尺寸" => $"{terrain.Size}×{terrain.Size}",
            "权重" => terrain.Weights switch { WeightMode.Uniform1 => "全部1", WeightMode.Uniform31 => "全部31", _ => "随机1～31" },
            _ => DescribeOperation(scenario)
        };
    }
    internal static string DescribeOperation(object scenario) => scenario switch
    {
        QueryCase { Route: QueryRoute.Short128 } => "距离128",
        QueryCase { Route: QueryRoute.Medium512 } => "距离512",
        QueryCase { Route: QueryRoute.SameGoal } => "固定终点(已预热)",
        QueryCase => "随机起终点",
        UpdateCase { Edit: EditKind.SingleCost } => "1格权重修改/恢复",
        UpdateCase { Edit: EditKind.Costs8 } => "8×8权重修改/恢复",
        UpdateCase => "32×32按簇对齐封闭/恢复",
        _ => "构建"
    };
}
internal sealed class AccuracyColumn() : ReportColumn("精度")
{
    public override int PriorityInCategory => 20;
    public override string Legend => "99.9% CI half-width divided by mean; target 3%. Reaching the sampling cap does not imply success.";
    public override string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style)
    {
        var stats = summary.Reports.Single(r => r.BenchmarkCase == benchmarkCase).ResultStatistics;
        if (stats == null || stats.N < 2 || stats.Mean <= 0) return "样本不足";
        double error = stats.ConfidenceInterval.Margin / stats.Mean;
        return error <= 0.03 ? "≤3%" : $"未达3%({error.ToString("P1", CultureInfo.InvariantCulture)})";
    }
}

internal sealed class SampleCountColumn() : ReportColumn("采样轮数")
{
    public override bool IsNumeric => true;
    public override int PriorityInCategory => 19;
    public override string Legend => "Measured BDN iterations; each normalized iteration averages a batch of operations.";
    public override string GetValue(Summary summary, BenchmarkCase benchmarkCase, SummaryStyle style)
        => (summary.Reports.Single(r => r.BenchmarkCase == benchmarkCase).ResultStatistics?.N ?? 0).ToString(CultureInfo.InvariantCulture);
}

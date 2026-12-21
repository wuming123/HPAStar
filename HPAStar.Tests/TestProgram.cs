using BenchmarkDotNet.Configs;
using BenchmarkDotNet.Columns;
using BenchmarkDotNet.Jobs;
using BenchmarkDotNet.Engines;
using BenchmarkDotNet.Reports;
using BenchmarkDotNet.Running;
using Perfolizer.Mathematics.OutlierDetection;
using Perfolizer.Horology;

namespace HPAStar;

public static class Program
{
    public static void Main(string[] args)
    {
        if (args.Length > 0) args[0] = args[0].ToLowerInvariant();
        if (args.Length > 0 && args[0] == "asyncpooltest") { AsyncQueryPoolTests.RunAsync().GetAwaiter().GetResult(); return; }
        if (args.Length > 0 && args[0] == "opt124test") { Opt124Report.RunTests(); return; }
        if (args.Length > 0 && args[0] == "opt124bench") { Opt124Report.RunBench(); return; }
        if (args.Length > 0 && args[0] == "shiftbench") { Opt124Report.RunShiftBench(); return; }
        if (args.Length > 0 && args[0] == "openuniformtest") { OpenUniformTests.Run(); return; }
        if (args.Length > 0 && args[0] == "incrementalopttest") { IncrementalOptimizationTests.Run(); return; }
        if (args.Length > 0 && args[0] == "localopttest") { LocalOptimizationTests.Run(); return; }
        if (args.Length > 0 && args[0] == "repairtest") { RepairTests.Run(); return; }
        if (args.Length > 0 && args[0] == "storageperf") { StorageReport.Run(args.Length > 1 ? int.Parse(args[1]) : 512, args.Length > 2 ? args[2] : ""); return; }
        if (args.Length > 0 && args[0] == "storagetest") { StorageTests.Run(); return; }
        if (args.Length > 0 && args[0] == "covertest") { EntranceCoverTests.Run(); return; }
        if (args.Length > 0 && args[0] == "weightanalysis")
        {
            MixedWeightAnalysis.Run(args[1..]);
            return;
        }

        if (args.Length > 0 && args[0] == "benchmarktest")
        {
            BenchmarkChecks.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "qualityreport")
        {
            PathQualityEvaluation.RunReport(args[1..]);
            return;
        }

        if (args.Length > 0 && args[0] == "gameperf")
        {
            GameOptimizationReport.Run(args.Length > 1 ? args[1] : "current");
            return;
        }

        if (args.Length > 0 && args[0] == "heuristictest")
        {
            HeuristicTests.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "lowerboundperf")
        {
            if (args.Length > 1 && args[1] == "short") LowerBoundReport.RunShort();
            else LowerBoundReport.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "regression")
        {
            RegressionTests.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "optimizationperf")
        {
            OptimizationReport.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "queryupdateperf")
        {
            QueryUpdateReport.Run(args.Length > 1 ? args[1] : "");
            return;
        }

        if (args.Length > 0 && args[0] == "weightedprofile")
        {
            WeightedProfileReport.Run(args.Length > 1 ? args[1] : "");
            return;
        }

        if (args.Length > 0 && args[0] == "flatcompare")
        {
            FlatComparisonReport.Run();
            return;
        }

        var config = ManualConfig.Create(DefaultConfig.Instance)
            .WithOptions(ConfigOptions.DisableOptimizationsValidator)
            .WithSummaryStyle(SummaryStyle.Default.WithMaxParameterColumnWidth(40));
        config.HideColumns("Scenario");
        config.AddColumn(StatisticColumn.Median);
        foreach (var column in BenchmarkReportColumns.Common) config.AddColumn(column);

        if (!args.Contains("--job")) config.AddJob(Job.Default.WithId("Bounded").WithLaunchCount(1)
            .WithStrategy(RunStrategy.Throughput).WithJitTieringMode(JitTieringMode.Skip).WithWarmupCount(5)
            .WithMinIterationCount(15).WithMaxIterationCount(30).WithMaxRelativeError(0.03)
            .WithOutlierMode(OutlierMode.DontRemove).WithMinInvokeCount(1)
            .WithIterationTime(TimeInterval.FromMilliseconds(200)).WithMinIterationTime(TimeInterval.FromMilliseconds(100))
            .WithUnrollFactor(1));

        if (args.Length > 0 && args[0] == "pathbench")
        {
            BenchmarkRunner.Run<PathfindingBenchmark>(config, args[1..]);
            return;
        }

        if (args.Length > 0 && args[0] == "buildbench")
        {
            BenchmarkRunner.Run<BuildBenchmark>(config, args[1..]);
            return;
        }

        if (args.Length > 0 && args[0] == "pathfusion")
        {
            PathFusionCheck.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "flowxref")
        {
            DifferentialUpdateTest.RunFlowCrossCheck();
            return;
        }

        if (args.Length > 0 && args[0] == "mazerepro")
        {
            DifferentialUpdateTest.RunMazeFallbackRepro();
            return;
        }

        if (args.Length > 0 && args[0] == "updatetest")
        {
            DifferentialUpdateTest.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "qualitycheck")
        {
            QualityCheck.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "updateperf")
        {
            DifferentialUpdateTest.RunPerf();
            return;
        }

        if (args.Length > 0 && args[0] == "updatebench")
        {
            BenchmarkRunner.Run<UpdateBenchmark>(config, args[1..]);
            return;
        }

        var options = args.Length > 0 && args[0] == "bench" ? args[1..] : args;
        if (!options.Contains("--filter")) options = options.Concat(new[] { "--filter", "*" }).ToArray();
        BenchmarkSwitcher.FromTypes(new[] { typeof(PathfindingBenchmark), typeof(BuildBenchmark), typeof(UpdateBenchmark) }).Run(options, config);
    }
}

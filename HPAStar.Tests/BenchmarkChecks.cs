namespace HPAStar;

internal static class BenchmarkChecks
{
    public static void Run()
    {
        Require(BenchmarkCases.Queries.Length == 8 && BenchmarkCases.Builds.Length == 4 && BenchmarkCases.Updates.Length == 5, "Unexpected suite size");
        var unit = BenchmarkScenario.CreateMap(MapKind.RandomObstacles, WeightMode.Uniform1, 256);
        foreach (var mode in Enum.GetValues<WeightMode>())
        {
            var weighted = BenchmarkScenario.CreateMap(MapKind.RandomObstacles, mode, 256);
            Require(unit.Select(c => c == 0).SequenceEqual(weighted.Select(c => c == 0)), "Weights changed geometry");
            Require(BenchmarkScenario.CreateQueries(unit, 256, 32).SequenceEqual(BenchmarkScenario.CreateQueries(weighted, 256, 32)), "Weights changed query pairs");
        }
        foreach (var source in BenchmarkCases.Queries)
        {
            var scenario = source with { Terrain = source.Terrain with { Size = 512 } };
            var map = scenario.Terrain.CreateMap();
            Require(map.AsSpan().SequenceEqual(scenario.Terrain.CreateMap()), "Map is not deterministic");
            var queries = scenario.CreateQueries(map, 32);
            if (scenario.Route == QueryRoute.Short128 || scenario.Route == QueryRoute.Medium512)
                Require(queries.All(q => Math.Abs(q.sx - q.gx) + Math.Abs(q.sy - q.gy) == (scenario.Route == QueryRoute.Short128 ? 128 : 512)), "Distance fixture mismatch");
            if (scenario.Route == QueryRoute.SameGoal) Require(queries.All(q => q.gx == queries[0].gx && q.gy == queries[0].gy), "Goal fixture mismatch");
            if (scenario.Terrain.Weights == WeightMode.Uniform31) Require(map.All(c => c == 0 || c == 31), "High-cost fixture mismatch");
            var benchmark = new PathfindingBenchmark { Scenario = scenario }; benchmark.SetupHpa(); benchmark.RunHpa2LevelBatch();
            benchmark.SetupFlat(); Require(benchmark.RunFlatAStarBatch() > 0, "Flat benchmark produced no path");
            var quality = PathQualityEvaluation.Get(scenario);
            Require(quality.Queries == 32 && quality.Reachable + quality.Unreachable == 32 && quality.Fallback == 0, "Quality accounting");
        }
        foreach (var source in BenchmarkCases.Builds)
        {
            var scenario = source with { Size = 256 }; var benchmark = new BuildBenchmark { Scenario = scenario }; benchmark.Setup();
            Require(benchmark.BuildHpa().Walk.AsSpan().SequenceEqual(scenario.CreateMap()), "Build fixture mismatch");
        }
        foreach (var source in BenchmarkCases.Updates)
        {
            var scenario = source with { Terrain = source.Terrain with { Size = 256 } };
            var original = scenario.Terrain.CreateMap();
            var benchmark = new UpdateBenchmark { Scenario = scenario }; benchmark.Setup();
            for (int i = 0; i < 3; i++)
            {
                benchmark.ApplyBatch(); Require(original.AsSpan().SequenceEqual(benchmark.CurrentMap), "Batch failed to restore original terrain");
            }
            var samples = benchmark.MeasureSingleCommitLatencies(2);
            Require(samples.Length == 16 && samples.All(t => t >= 0), "Invalid single-commit latency samples");
            Require(original.AsSpan().SequenceEqual(benchmark.CurrentMap), "Latency pass failed to restore terrain");
            var rebuilt = new HpaStar2Level((byte[])original.Clone(), 256, 256, 2); rebuilt.Build();
            DifferentialUpdateTest.CompareAll(benchmark.Engine, rebuilt, "Balanced benchmark batch");
        }
        Console.WriteLine("BENCHMARK CHECKS PASS: 17 scenarios / 25 method cases; Flat/HPA fixtures, deterministic geometry, distance bands, quality, balanced updates and rebuilt tables");
    }
    private static void Require(bool ok, string message) { if (!ok) throw new InvalidOperationException(message); }
}

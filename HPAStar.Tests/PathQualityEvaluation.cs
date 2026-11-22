using System.Collections.Concurrent;
using System.Globalization;
using System.Text;
using System.Text.Json;

namespace HPAStar;

internal sealed record PathQualityMetrics(int Size, MapKind MapType, WeightMode Weights, int Queries,
    int Reachable, int Unreachable, double CostMeanPct, double CostP95Pct, double CostMaxPct,
    double StepsMeanPct, double StepsP95Pct, double StepsMaxPct, int Fallback);

internal static class PathQualityEvaluation
{
    private static readonly ConcurrentDictionary<QueryCase, Lazy<PathQualityMetrics>> ScenarioCache = new();
    internal static PathQualityMetrics Get(QueryCase scenario) => ScenarioCache.GetOrAdd(scenario,
        c => new Lazy<PathQualityMetrics>(() => Evaluate(c.Terrain.Size, c.Terrain.Map, c.Terrain.Weights, PathfindingBenchmark.QueryBatchSize, c))).Value;
    private static readonly ConcurrentDictionary<(int, MapKind, WeightMode, int), Lazy<PathQualityMetrics>> Cache = new();

    internal static PathQualityMetrics Get(int size, MapKind kind, WeightMode weights, int count = PathfindingBenchmark.QueryBatchSize) =>
        Cache.GetOrAdd((size, kind, weights, count), key => new Lazy<PathQualityMetrics>(() => Evaluate(key.Item1, key.Item2, key.Item3, key.Item4))).Value;

    private static PathQualityMetrics Evaluate(int size, MapKind kind, WeightMode weights, int count, QueryCase? scenario = null)
    {
        var map = BenchmarkScenario.CreateMap(kind, weights, size);
        var queries = scenario?.CreateQueries(map, count) ?? BenchmarkScenario.CreateQueries(map, size, count);
        var flat = new FlatAStarEngine(map, size, size);
        var hpa = new HpaStar2Level(map, size, size, 2);
        hpa.Build();
        var ctx = hpa.CreateContext();
        var a = new List<int>();
        var b = new List<int>();
        var costs = new List<double>();
        var steps = new List<double>();
        int unreachable = 0;
        foreach (var q in queries)
        {
            bool fa = flat.TryFindPath(q.sx, q.sy, q.gx, q.gy, a);
            bool fb = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, b);
            if (fa != fb) throw new InvalidOperationException($"Reachability mismatch: {kind}/{weights}/{size}, {q}");
            if (!fa) { unreachable++; continue; }
            long ca = Cost(map, size, q.sx, q.sy, q.gx, q.gy, a);
            long cb = Cost(map, size, q.sx, q.sy, q.gx, q.gy, b);
            if (cb < ca) throw new InvalidOperationException("HPA cost is below Flat reference");
            costs.Add((cb / (double)ca - 1) * 100);
            steps.Add(((b.Count - 1) / (double)(a.Count - 1) - 1) * 100);
        }
        costs.Sort(); steps.Sort();
        static double Mean(List<double> values) => values.Count == 0 ? double.NaN : values.Average();
        static double P95(List<double> values) => values.Count == 0 ? double.NaN : values[(int)Math.Ceiling(values.Count * 0.95) - 1];
        static double Max(List<double> values) => values.Count == 0 ? double.NaN : values[^1];
        return new(size, kind, weights, count, costs.Count, unreachable, Mean(costs), P95(costs), Max(costs),
            Mean(steps), P95(steps), Max(steps), ctx.FallbackCount);
    }

    private static long Cost(byte[] map, int width, int sx, int sy, int gx, int gy, List<int> path)
    {
        if (path.Count == 0 || path[0] != sy * width + sx || path[^1] != gy * width + gx)
            throw new InvalidOperationException("Invalid path endpoints");
        long result = 0;
        for (int i = 1; i < path.Count; i++)
        {
            int u = path[i - 1], v = path[i];
            if ((uint)v >= (uint)map.Length || map[v] == 0 || Math.Abs(u % width - v % width) + Math.Abs(u / width - v / width) != 1)
                throw new InvalidOperationException("Invalid path step");
            result += map[v];
        }
        return result;
    }

    internal static void RunReport(string[] args)
    {
        int size = args.Length > 0 ? int.Parse(args[0], CultureInfo.InvariantCulture) : 256;
        int count = args.Length > 1 ? int.Parse(args[1], CultureInfo.InvariantCulture) : 100;
        if (size < 32 || size > 2048 || size % 32 != 0 || count <= 0) throw new ArgumentException("Use size 32..2048, multiple of 32; count > 0.");
        string directory = Path.GetFullPath(args.Length > 2 ? args[2] : "BenchmarkDotNet.Artifacts/quality");
        Directory.CreateDirectory(directory);
        var rows = new List<PathQualityMetrics>();
        foreach (MapKind kind in Enum.GetValues<MapKind>())
            foreach (WeightMode weights in Enum.GetValues<WeightMode>())
            {
                var metrics = Get(size, kind, weights, count);
                rows.Add(metrics);
                Console.WriteLine(JsonSerializer.Serialize(metrics, new JsonSerializerOptions
                {
                    NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals
                }));
            }
        var csv = new StringBuilder("Size,Map,Weights,Queries,Reachable,Unreachable,CostAvgPct,CostP95Pct,CostMaxPct,StepsAvgPct,StepsP95Pct,StepsMaxPct,Fallback\n");
        var md = new StringBuilder("# Path quality vs Flat A*\n\nIndependent random-query quality sweep (the quick benchmark also includes explicit distance bands). HPA entrance spacing=2, heuristic=105%. Cost excludes the start cell. Values are per-query percentage differences. Steps compare against the cost-optimal Flat path, not the minimum-step path. Unreachable pairs are excluded from ratio statistics.\n\n| Map | Weights | Reachable | Cost avg % | Cost P95 % | Cost max % | Steps avg % |\n|---|---|---:|---:|---:|---:|---:|\n");
        foreach (var r in rows)
        {
            csv.AppendLine(FormattableString.Invariant($"{r.Size},{r.MapType},{r.Weights},{r.Queries},{r.Reachable},{r.Unreachable},{r.CostMeanPct},{r.CostP95Pct},{r.CostMaxPct},{r.StepsMeanPct},{r.StepsP95Pct},{r.StepsMaxPct},{r.Fallback}"));
            md.AppendLine(FormattableString.Invariant($"| {r.MapType} | {r.Weights} | {r.Reachable}/{r.Queries} | {r.CostMeanPct:F3} | {r.CostP95Pct:F3} | {r.CostMaxPct:F3} | {r.StepsMeanPct:F3} |"));
        }
        File.WriteAllText(Path.Combine(directory, $"quality-{size}.csv"), csv.ToString());
        File.WriteAllText(Path.Combine(directory, $"quality-{size}.md"), md.ToString());
        Console.WriteLine($"Quality reports: {directory}");
    }
}

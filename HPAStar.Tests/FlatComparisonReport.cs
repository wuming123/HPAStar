using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

internal static class FlatComparisonReport
{
    public static void Run()
    {
        foreach (int size in new[] { 1024, 2048 })
        foreach (string kind in new[] { "Unit", "Uniform31", "Mixed31" })
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
            Measure(size, kind);
        }
    }

    private static void Measure(int size, string kind)
    {
        byte[] map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42);
        var weights = new Random(1928);
        for (int i = 0; i < map.Length; i++)
            if (map[i] != 0) map[i] = kind == "Uniform31" ? (byte)31 : kind == "Mixed31" ? (byte)weights.Next(1, 32) : (byte)1;
        var hpa = new HpaStar2Level(map, size, size, 2);
        hpa.Build();
        var context = hpa.CreateContext();
        var flat = new FlatAStarEngine(map, size, size);
        var flatPath = new List<int>(65536);
        var hpaPath = new List<int>(65536);
        var rng = new Random(1042);
        var queries = new (int sx, int sy, int gx, int gy)[32];
        for (int i = 0; i < queries.Length; i++)
        {
            int s, g;
            do { s = rng.Next(map.Length); } while (map[s] == 0);
            do { g = rng.Next(map.Length); } while (map[g] == 0);
            queries[i] = (s % size, s / size, g % size, g / size);
        }
        int[] flatCosts = new int[queries.Length], hpaCosts = new int[queries.Length];
        long checksum = 0;
        void Batch(bool useFlat, bool capture)
        {
            for (int i = 0; i < queries.Length; i++)
            {
                var q = queries[i];
                var path = useFlat ? flatPath : hpaPath;
                bool found = useFlat
                    ? flat.TryFindPath(q.sx, q.sy, q.gx, q.gy, path)
                    : context.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                checksum += path.Count;
                if (!capture) continue;
                int cost = -1;
                if (found)
                {
                    if (path.Count == 0 || path[0] != q.sy * size + q.sx || path[^1] != q.gy * size + q.gx)
                        throw new InvalidOperationException("Invalid path endpoints");
                    cost = 0;
                    for (int j = 1; j < path.Count; j++)
                    {
                        int a = path[j - 1], b = path[j];
                        if (map[b] == 0 || Math.Abs(a % size - b % size) + Math.Abs(a / size - b / size) != 1)
                            throw new InvalidOperationException("Invalid path step");
                        cost += map[b];
                    }
                }
                (useFlat ? flatCosts : hpaCosts)[i] = cost;
            }
        }
        void Warm(bool useFlat)
        {
            long start = Stopwatch.GetTimestamp();
            Batch(useFlat, true);
            while (Stopwatch.GetElapsedTime(start).TotalSeconds < 1) Batch(useFlat, false);
        }
        Warm(false);
        Warm(true);
        var flatTimes = new List<double>();
        var hpaTimes = new List<double>();
        double Timed(bool useFlat)
        {
            long start = Stopwatch.GetTimestamp();
            Batch(useFlat, false);
            return Stopwatch.GetElapsedTime(start).TotalMilliseconds / queries.Length;
        }
        for (int sample = 0; sample < 5; sample++)
        {
            if ((sample & 1) == 0) { flatTimes.Add(Timed(true)); hpaTimes.Add(Timed(false)); }
            else { hpaTimes.Add(Timed(false)); flatTimes.Add(Timed(true)); }
        }
        flatTimes.Sort(); hpaTimes.Sort();
        int reachable = 0;
        double ratioSum = 0, ratioMax = 1;
        long flatCostSum = 0, hpaCostSum = 0;
        for (int i = 0; i < queries.Length; i++)
        {
            if ((flatCosts[i] < 0) != (hpaCosts[i] < 0)) throw new InvalidOperationException("Reachability differs");
            if (flatCosts[i] < 0) continue;
            if (hpaCosts[i] < flatCosts[i]) throw new InvalidOperationException("HPA cost is cheaper than Flat A*");
            reachable++;
            double ratio = flatCosts[i] == 0 ? 1 : hpaCosts[i] / (double)flatCosts[i];
            ratioSum += ratio;
            ratioMax = Math.Max(ratioMax, ratio);
            flatCostSum += flatCosts[i]; hpaCostSum += hpaCosts[i];
        }
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            size, kind, queries = queries.Length, samples = flatTimes.Count,
            flatMs = flatTimes[flatTimes.Count / 2], hpaMs = hpaTimes[hpaTimes.Count / 2],
            speedup = flatTimes[flatTimes.Count / 2] / hpaTimes[hpaTimes.Count / 2],
            reachable, fallback = context.FallbackCount,
            costRatioMean = ratioSum / Math.Max(1, reachable), costRatioMax = ratioMax,
            flatCostSum, hpaCostSum, heuristicPercent = QueryContext2Level.HeuristicWeightPercent
        }));
        GC.KeepAlive(checksum);
    }
}

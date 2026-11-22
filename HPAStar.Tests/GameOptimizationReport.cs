using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

// Portable harness: also copied unchanged to the pre-optimization source snapshot.
internal static class GameOptimizationReport
{
    public static void Run(string label)
    {
        foreach (int size in new[] { 1024, 2048 })
        foreach (string kind in new[] { "Unit", "Uniform31", "Mixed31", "Patchy" })
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
            Measure(size, kind, label);
        }
    }

    private static void Measure(int size, string kind, string label)
    {
        var map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42);
        var weights = new Random(1928);
        for (int i = 0; i < map.Length; i++)
            if (map[i] != 0) map[i] = kind switch
            {
                "Uniform31" => 31,
                "Mixed31" => (byte)weights.Next(1, 32),
                "Patchy" => (byte)(1 + ((i % size / 32 * 7 + i / size / 32 * 11) % 31)),
                _ => 1
            };
        var engine = new HpaStar2Level(map, size, size, 2);
        long beginBuild = Stopwatch.GetTimestamp();
        engine.Build();
        double buildMs = Stopwatch.GetElapsedTime(beginBuild).TotalMilliseconds;
        var ctx = engine.CreateContext();
        var path = new List<int>(65536);
        var rng = new Random(1042);
        var queries = new (int sx, int sy, int gx, int gy)[32];
        var costs = new long[queries.Length];
        var lengths = new int[queries.Length];
        for (int i = 0; i < queries.Length; i++)
        {
            int s, g;
            do { s = rng.Next(map.Length); } while (map[s] == 0);
            do { g = rng.Next(map.Length); } while (map[g] == 0);
            queries[i] = (s % size, s / size, g % size, g / size);
        }
        long checksum = 0;
        void QueryBatch(bool capture)
        {
            for (int i = 0; i < queries.Length; i++)
            {
                var q = queries[i];
                bool found = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                checksum += path.Count;
                if (!capture) continue;
                costs[i] = found ? path.Skip(1).Sum(c => (long)map[c]) : -1;
                lengths[i] = path.Count;
            }
        }
        long warm = Stopwatch.GetTimestamp();
        do { QueryBatch(false); } while (Stopwatch.GetElapsedTime(warm).TotalSeconds < 0.5);
        var samples = new List<double>();
        for (int i = 0; i < 5; i++)
        {
            long start = Stopwatch.GetTimestamp();
            QueryBatch(false);
            samples.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds / queries.Length);
        }
        samples.Sort();
        QueryBatch(true);
        // Same destination, varying starting cells: target-distance-cache workload.
        for (int i = 0; i < queries.Length; i++) queries[i].gx = queries[0].gx;
        for (int i = 0; i < queries.Length; i++) queries[i].gy = queries[0].gy;
        QueryBatch(false);
        long repeatedStart = Stopwatch.GetTimestamp();
        for (int i = 0; i < 5; i++) QueryBatch(false);
        double repeatedGoalUs = Stopwatch.GetElapsedTime(repeatedStart).TotalMicroseconds / (5 * queries.Length);

        var edits = new Random(777);
        var positions = new (int x, int y)[32];
        for (int i = 0; i < positions.Length; i++) positions[i] = (edits.Next(size - 33), edits.Next(size - 33));
        var updateTimes = new List<double>();
        long totalBytes = 0;
        for (int i = 0; i < 96; i++)
        {
            var p = positions[i % positions.Length];
            long bytes = GC.GetTotalAllocatedBytes(true);
            long start = Stopwatch.GetTimestamp();
            engine.SetRegionCost(p.x, p.y, p.x + 32, p.y + 32, map[p.y * size + p.x] == 0 ? (byte)1 : (byte)0);
            engine.ApplyUpdates();
            double us = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
            long allocated = GC.GetTotalAllocatedBytes(true) - bytes;
            if (i >= 64) { updateTimes.Add(us); totalBytes += allocated; }
        }
        updateTimes.Sort();
        // Edits reversed within one transaction should not rebuild tables.
        var noops = new List<double>();
        for (int i = 0; i < 32; i++)
        {
            var p = positions[i];
            byte before = map[p.y * size + p.x];
            long start = Stopwatch.GetTimestamp();
            engine.SetCellCost(p.x, p.y, before == 0 ? (byte)1 : (byte)0);
            engine.SetCellCost(p.x, p.y, before);
            engine.ApplyUpdates();
            noops.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds);
        }
        noops.Sort();
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            label, size, kind, buildMs, queryUs = samples[2], repeatedGoalUs,
            regionP50Us = updateTimes[updateTimes.Count / 2], regionP95Us = updateTimes[(int)(updateTimes.Count * 0.95)],
            regionKiB = totalBytes / (double)updateTimes.Count / 1024, netNoopUs = noops[noops.Count / 2],
            costs, lengths, fallback = ctx.FallbackCount
        }));
        GC.KeepAlive(checksum);
    }
}

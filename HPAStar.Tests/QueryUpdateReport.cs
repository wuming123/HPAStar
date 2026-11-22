using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

// Same harness is run in separate baseline/current processes, sequentially to avoid CPU contention.
internal static class QueryUpdateReport
{
    public static void Run(string label)
    {
        foreach (int size in new[] { 1024, 2048 })
        foreach (string kind in new[] { "Empty", "RandomObstacles", "Maze", "WeightedRandom" })
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
            Measure(size, kind, label);
        }
    }

    private static void Measure(int size, string kind, string label)
    {
        byte[] map = kind switch
        {
            "Empty" => MapGenerators.GenerateEmptyMap(size, size),
            "Maze" => MapGenerators.GenerateBraidMaze(size, size, 0.20, 42),
            _ => MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42)
        };
        if (kind == "WeightedRandom")
        {
            var weights = new Random(1928);
            for (int i = 0; i < map.Length; i++)
                if (map[i] != 0) map[i] = (byte)weights.Next(1, 32);
        }
        var engine = new HpaStar2Level(map, size, size, 2);
        engine.Build();
        var context = engine.CreateContext();
        var path = new List<int>(65536);
        var rng = new Random(1042);
        var queries = new (int sx, int sy, int gx, int gy)[kind == "WeightedRandom" ? 32 : 256];
        for (int i = 0; i < queries.Length; i++)
        {
            int s, g;
            do { s = rng.Next(map.Length); } while (map[s] == 0);
            do { g = rng.Next(map.Length); } while (map[g] == 0);
            queries[i] = (s % size, s / size, g % size, g / size);
        }
        long checksum = 0;
        void QueryBatch()
        {
            foreach (var q in queries)
                if (context.TryFindPath(q.sx, q.sy, q.gx, q.gy, path)) checksum += path.Count;
        }
        long warm = Stopwatch.GetTimestamp();
        do { QueryBatch(); } while (Stopwatch.GetElapsedTime(warm).TotalSeconds < 1);
        var queryTimes = new List<double>();
        long sampleChecksum = checksum;
        int queryRepeats = kind == "WeightedRandom" ? 1 : 4;
        for (int i = 0; i < 7; i++)
        {
            long start = Stopwatch.GetTimestamp();
            for (int repeat = 0; repeat < queryRepeats; repeat++) QueryBatch();
            queryTimes.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds / (queryRepeats * queries.Length));
        }
        sampleChecksum = checksum - sampleChecksum;
        queryTimes.Sort();

        var updateRng = new Random(777);
        var single = new (int x, int y)[128];
        for (int i = 0; i < single.Length; i++) single[i] = (updateRng.Next(size), updateRng.Next(size));
        var singleTimes = new List<double>();
        long singleBytes = 0;
        for (int i = 0; i < 768; i++)
        {
            var op = single[i % single.Length];
            long bytes = GC.GetTotalAllocatedBytes(precise: true);
            long start = Stopwatch.GetTimestamp();
            byte old = map[op.y * size + op.x];
            engine.SetCellCost(op.x, op.y, old == 0 ? (byte)(kind == "WeightedRandom" ? 31 : 1) : (byte)0);
            engine.ApplyUpdates();
            double us = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
            long allocated = GC.GetTotalAllocatedBytes(precise: true) - bytes;
            if (i >= 512) { singleTimes.Add(us); singleBytes += allocated; }
        }
        singleTimes.Sort();

        var regions = new (int x, int y)[16];
        for (int i = 0; i < regions.Length; i++) regions[i] = (updateRng.Next(size - 33), updateRng.Next(size - 33));
        var regionTimes = new List<double>();
        long regionBytes = 0;
        for (int i = 0; i < 96; i++)
        {
            var op = regions[i % regions.Length];
            long bytes = GC.GetTotalAllocatedBytes(precise: true);
            long start = Stopwatch.GetTimestamp();
            engine.SetRegionCost(op.x, op.y, op.x + 32, op.y + 32, map[op.y * size + op.x] == 0 ? (byte)1 : (byte)0);
            engine.ApplyUpdates();
            double us = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
            long allocated = GC.GetTotalAllocatedBytes(precise: true) - bytes;
            if (i >= 32) { regionTimes.Add(us); regionBytes += allocated; }
        }
        regionTimes.Sort();
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            label, size, kind,
            queryUs = queryTimes[queryTimes.Count / 2], sampleChecksum, fallback = context.FallbackCount,
            singleP50Us = singleTimes[singleTimes.Count / 2], singleP95Us = singleTimes[(int)(singleTimes.Count * 0.95)],
            singleMeanUs = singleTimes.Average(), singleKiB = singleBytes / (double)singleTimes.Count / 1024,
            regionP50Us = regionTimes[regionTimes.Count / 2], regionP95Us = regionTimes[(int)(regionTimes.Count * 0.95)],
            regionMeanUs = regionTimes.Average(), regionKiB = regionBytes / (double)regionTimes.Count / 1024
        }));
        GC.KeepAlive(checksum);
    }
}

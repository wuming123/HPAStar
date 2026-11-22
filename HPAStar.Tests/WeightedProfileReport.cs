using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

internal static class WeightedProfileReport
{
    public static void Run(string filter)
    {
        foreach (int size in new[] { 1024, 2048 })
        foreach (string kind in new[] { "Unit", "Uniform31", "Mixed31" })
        {
            if (filter.Length > 0 && filter != "structure" && filter != kind) continue;
            GC.Collect();
            GC.WaitForPendingFinalizers();
            Measure(size, kind, filter == "structure");
        }
    }

    private static void Measure(int size, string kind, bool structureOnly)
    {
        byte[] map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42);
        var weights = new Random(1928);
        for (int i = 0; i < map.Length; i++)
            if (map[i] != 0) map[i] = kind == "Uniform31" ? (byte)31 : kind == "Mixed31" ? (byte)weights.Next(1, 32) : (byte)1;
        var hpa = new HpaStar2Level(map, size, size, 2);
        hpa.Build();
        if (structureOnly)
        {
            Console.WriteLine(JsonSerializer.Serialize(new
            {
                size, kind,
                l1MeanK = hpa.L1Tables.Average(t => t.K), l2MeanK = hpa.L2Tables.Average(t => t.K),
                l2Nodes = hpa.L2Tables.Sum(t => t.K), l2Edges = hpa.L2Tables.Sum(t => (long)t.AdjOffset[t.K])
            }));
            return;
        }
        var ctx = hpa.CreateContext();
        var result = new List<int>(65536);
        var rng = new Random(1042);
        var queries = new (int sx, int sy, int gx, int gy)[32];
        for (int i = 0; i < queries.Length; i++)
        {
            int s, g;
            do { s = rng.Next(map.Length); } while (map[s] == 0);
            do { g = rng.Next(map.Length); } while (map[g] == 0);
            queries[i] = (s % size, s / size, g % size, g / size);
        }
        long checksum = 0;
        void Batch()
        {
            foreach (var q in queries)
                if (ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, result)) checksum += result.Count;
        }
        long warm = Stopwatch.GetTimestamp();
        do { Batch(); } while (Stopwatch.GetElapsedTime(warm).TotalSeconds < 1);
        var times = new List<double>();
        for (int i = 0; i < 5; i++)
        {
            long start = Stopwatch.GetTimestamp();
            Batch();
            times.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds / queries.Length);
        }
        times.Sort();

        ctx.TicksInsert = ctx.TicksComp = ctx.TicksAStarL2 = ctx.TicksStitch = ctx.TicksSmooth = ctx.TicksL2Intra = 0;
        ctx.L2PopsEntry = ctx.L2PopsExit = ctx.L2Pushes = ctx.L2InnerEdges = ctx.L2Searches = 0;
        QueryContext2Level.PerfTicks = true;
        try { for (int i = 0; i < 3; i++) Batch(); }
        finally { QueryContext2Level.PerfTicks = false; }
        double Us(long ticks) => ticks * 1_000_000.0 / Stopwatch.Frequency / (3 * queries.Length);
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            size, kind, queryUs = times[times.Count / 2],
            insertUs = Us(ctx.TicksInsert), componentUs = Us(ctx.TicksComp), searchUs = Us(ctx.TicksAStarL2),
            stitchUs = Us(ctx.TicksStitch), smoothUs = Us(ctx.TicksSmooth), intraUs = Us(ctx.TicksL2Intra),
            entries = ctx.L2PopsEntry / (double)(3 * queries.Length), exits = ctx.L2PopsExit / (double)(3 * queries.Length),
            edges = ctx.L2InnerEdges / (double)(3 * queries.Length), pushes = ctx.L2Pushes / (double)(3 * queries.Length),
            searches = ctx.L2Searches, fallback = ctx.FallbackCount,
            heuristicPercent = QueryContext2Level.HeuristicWeightPercent
        }));
        GC.KeepAlive(checksum);
    }
}

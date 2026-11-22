using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

internal static class LowerBoundReport
{
    internal static void RunShort()
    {
        const int size = 2048;
        var map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.2, 42);
        var random = new Random(1928);
        for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)random.Next(1, 32);
        var hpa = new HpaStar2Level(map, size, size, 2);
        hpa.Build();
        foreach (int distance in new[] { 16, 64, 128, 256 })
        foreach (bool enabled in new[] { false, true })
        {
            var ctx = hpa.CreateContext();
            ctx.UseLowerBoundHeuristic = enabled;
            ctx.LowerBoundMinimumDistance = 0; // Measure raw overhead, without the default short-query gate.
            var path = new List<int>(65536);
            var samples = new List<double>();
            for (int run = 0; run < 30; run++)
            {
                long start = Stopwatch.GetTimestamp();
                for (int q = 0; q < 32; q++)
                {
                    int sx = 1023 - distance / 2, gx = 1024 + distance / 2, y = 900 + q;
                    ctx.TryFindPath(sx, y, gx, y, path);
                }
                if (run >= 10) samples.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds / 32);
            }
            samples.Sort();
            Console.WriteLine(JsonSerializer.Serialize(new { distance, enabled, queryUs = samples[samples.Count / 2] }));
        }
    }

    public static void Run()
    {
        int originalShift = HpaStar2Level.LowerBoundGroupShift;
        foreach (int size in new[] { 1024, 2048 })
        foreach (string kind in new[] { "Mixed31", "Patchy" })
        {
            GC.Collect();
            var map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42);
            var weights = new Random(1928);
            for (int i = 0; i < map.Length; i++)
                if (map[i] != 0) map[i] = kind == "Mixed31" ? (byte)weights.Next(1, 32)
                    : (byte)(1 + ((i % size / 32 * 7 + i / size / 32 * 11) % 31));
            var hpa = new HpaStar2Level(map, size, size, 2);
            hpa.Build();
            var rng = new Random(1042);
            var queries = new (int sx, int sy, int gx, int gy)[32];
            for (int i = 0; i < queries.Length; i++)
            {
                int s, g;
                do { s = rng.Next(map.Length); } while (map[s] == 0);
                do { g = rng.Next(map.Length); } while (map[g] == 0);
                queries[i] = (s % size, s / size, g % size, g / size);
            }
            foreach (int shift in new[] { 0, 4, 3, 2 })
            {
                HpaStar2Level.LowerBoundGroupShift = shift == 0 ? 4 : shift;
                var ctx = hpa.CreateContext();
                ctx.UseLowerBoundHeuristic = shift != 0;
                var path = new List<int>(65536);
                long checksum = 0;
                void Batch()
                {
                    foreach (var q in queries)
                        if (ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path)) checksum += path.Count;
                }
                long cold = Stopwatch.GetTimestamp();
                Batch();
                double coldUs = Stopwatch.GetElapsedTime(cold).TotalMicroseconds / queries.Length;
                long warm = Stopwatch.GetTimestamp();
                do { Batch(); } while (Stopwatch.GetElapsedTime(warm).TotalSeconds < 0.5);
                var samples = new List<double>();
                for (int i = 0; i < 5; i++)
                {
                    long start = Stopwatch.GetTimestamp();
                    Batch();
                    samples.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds / queries.Length);
                }
                samples.Sort();
                ctx.L2InnerEdges = ctx.L2PopsEntry = ctx.L2PopsExit = ctx.TicksLowerBound = 0;
                QueryContext2Level.PerfTicks = true;
                try { Batch(); } finally { QueryContext2Level.PerfTicks = false; }
                Console.WriteLine(JsonSerializer.Serialize(new
                {
                    size, kind, groupSize = shift == 0 ? 0 : 1 << shift,
                    queryUs = samples[2], coldUs,
                    lowerUs = ctx.TicksLowerBound * 1_000_000.0 / Stopwatch.Frequency / queries.Length,
                    edges = ctx.L2InnerEdges / (double)queries.Length, fallback = ctx.FallbackCount
                }));
                GC.KeepAlive(checksum);
            }
        }
        HpaStar2Level.LowerBoundGroupShift = originalShift;
    }
}

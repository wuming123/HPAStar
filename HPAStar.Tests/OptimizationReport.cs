using System.Diagnostics;

namespace HPAStar;

// Quick comparative report; use BenchmarkDotNet for publication-quality measurements.
internal static class OptimizationReport
{
    public static void Run()
    {
        foreach (int size in new[] { 1024, 2048 })
        {
            var map = MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42);
            var totalMs = new List<double>();
            var l1Ms = new List<double>();
            for (int run = 0; run < 7; run++)
            {
                GC.Collect();
                GC.WaitForPendingFinalizers();
                var engine = new HpaStar2Level(map, size, size, 4);
                HpaStar2Level.BuildProfile = true;
                engine.Build();
                if (run >= 2)
                {
                    totalMs.Add(HpaStar2Level.BpTotal * 1000.0 / Stopwatch.Frequency);
                    l1Ms.Add(HpaStar2Level.BpL1 * 1000.0 / Stopwatch.Frequency);
                }
                HpaStar2Level.BuildProfile = false;
            }
            totalMs.Sort(); l1Ms.Sort();
            Console.WriteLine($"RandomObstacles {size}: Build median={totalMs[2]:F2} ms, L1 median={l1Ms[2]:F2} ms (5 samples)");
        }

        const int updateSize = 1024;
        var updateMap = MapGenerators.GenerateRandomObstacleMap(updateSize, updateSize, 0.20, 42);
        var inc = new HpaStar2Level(updateMap, updateSize, updateSize, 4);
        inc.Build();
        var elapsed = new List<double>();
        long allocated = 0;
        for (int i = 0; i < 28; i++)
        {
            long bytes = GC.GetTotalAllocatedBytes(precise: true);
            long start = Stopwatch.GetTimestamp();
            // Crosses L1 and L2 boundaries, repeatedly changing the entrance layout.
            inc.SetRegionCost(124, 60, 132, 68, (byte)((i & 1) == 0 ? 0 : 1));
            inc.ApplyUpdates();
            double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            long delta = GC.GetTotalAllocatedBytes(precise: true) - bytes;
            if (i >= 8) { elapsed.Add(ms); allocated += delta; }
        }
        elapsed.Sort();
        Console.WriteLine($"Region update 8x8: median={elapsed[elapsed.Count / 2]:F3} ms, mean allocation={allocated / (double)elapsed.Count / 1024:F1} KiB (20 samples after warmup)");
    }
}

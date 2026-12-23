using System.Diagnostics;
using System.Text.Json;

namespace HPAStar;

internal static class Opt124Report
{
    private static void Require(bool ok, string msg)
    {
        if (!ok) throw new InvalidOperationException(msg);
    }

    public static void RunShiftBench()
    {
        const int size = 2048;
        int originalShift = HpaStar2Level.LowerBoundGroupShift;
        Console.WriteLine($"=== A/B Benchmark: LowerBoundGroupShift 2 vs 3 ({size}x{size} Mixed1To31, spacing=2) ===");
        var expectedCosts = new Dictionary<string, long[]>();
        try
        {
            var randomMixedMap = BenchmarkCases.RandomMixed.CreateMap();
            var mazeMixedMap = BenchmarkCases.MazeMixed.CreateMap();
            var emptyMixedMap = BenchmarkCases.EmptyMixed.CreateMap();
            var querySuites = new (string name, byte[] map, (int sx, int sy, int gx, int gy)[] queries)[]
            {
                ("RandomMixed Short128", randomMixedMap, new QueryCase(BenchmarkCases.RandomMixed, QueryRoute.Short128).CreateQueries(randomMixedMap, 32)),
                ("RandomMixed Medium512", randomMixedMap, new QueryCase(BenchmarkCases.RandomMixed, QueryRoute.Medium512).CreateQueries(randomMixedMap, 32)),
                ("RandomMixed Long", randomMixedMap, new QueryCase(BenchmarkCases.RandomMixed, QueryRoute.Long).CreateQueries(randomMixedMap, 32)),
                ("RandomMixed SameGoal", randomMixedMap, new QueryCase(BenchmarkCases.RandomMixed, QueryRoute.SameGoal).CreateQueries(randomMixedMap, 32)),
                ("MazeMixed Long", mazeMixedMap, new QueryCase(BenchmarkCases.MazeMixed, QueryRoute.Long).CreateQueries(mazeMixedMap, 32)),
                ("EmptyMixed Long", emptyMixedMap, new QueryCase(BenchmarkCases.EmptyMixed, QueryRoute.Long).CreateQueries(emptyMixedMap, 32)),
            };

            foreach (int shift in new[] { 2, 3 })
            {
                HpaStar2Level.LowerBoundGroupShift = shift;
                GC.Collect();
                GC.WaitForPendingFinalizers();

                var h = new HpaStar2Level((byte[])randomMixedMap.Clone(), size, size, 2);
                long t0 = Stopwatch.GetTimestamp();
                h.Build();
                double buildMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;

                // Measure isolated auxiliary graph build time and allocated bytes
                var hAux = new HpaStar2Level((byte[])randomMixedMap.Clone(), size, size, 2)
                {
                    EnableLowerBoundHeuristic = false
                };
                hAux.Build();
                GC.Collect();
                GC.WaitForPendingFinalizers();
                long auxAllocStart = GC.GetAllocatedBytesForCurrentThread();
                long ta0 = Stopwatch.GetTimestamp();
                var auxGraph = new L2LowerBoundGraph(hAux.Nc2, shift);
                auxGraph.Ensure(hAux);
                double auxBuildMs = Stopwatch.GetElapsedTime(ta0).TotalMilliseconds;
                long auxAllocBytes = GC.GetAllocatedBytesForCurrentThread() - auxAllocStart;
                long denseBytes = 0;
                long boundaryBytes = 0;
                foreach (var block in auxGraph.Blocks)
                {
                    denseBytes += 2L * block.Internal.DenseInternal.Length + 4L * block.Internal.DenseInternalWide.Length;
                    boundaryBytes += 4L * (block.Boundary.Offset.Length + block.Boundary.Weight.Length + block.SingleBoundary.Length) + 2L * block.Boundary.Target.Length;
                }
                Console.WriteLine(JsonSerializer.Serialize(new
                {
                    shift,
                    groupSize = 1 << shift,
                    groupsPerSc = 4 * (128 >> shift),
                    nodeCount = auxGraph.NodeCount,
                    buildMs = Math.Round(buildMs, 1),
                    auxBuildMs = Math.Round(auxBuildMs, 1),
                    auxAllocMiB = Math.Round(auxAllocBytes / 1048576.0, 2),
                    denseMiB = Math.Round(denseBytes / 1048576.0, 2),
                    boundaryMiB = Math.Round(boundaryBytes / 1048576.0, 2),
                    auxStructMiB = Math.Round((denseBytes + boundaryBytes + 2L * auxGraph.NodeGroup.Length) / 1048576.0, 2)
                }));

                foreach (var (name, map, queries) in querySuites)
                {
                    HpaStar2Level eng = ReferenceEquals(map, randomMixedMap) ? h : new HpaStar2Level((byte[])map.Clone(), size, size, 2);
                    if (!ReferenceEquals(eng, h)) eng.Build();
                    var ctx = eng.CreateContext();
                    var path = new List<int>(65536);
                    long[] costs = new long[queries.Length];
                    long checksum = 0;

                    long coldStart = Stopwatch.GetTimestamp();
                    for (int i = 0; i < queries.Length; i++)
                    {
                        var q = queries[i];
                        bool ok = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                        costs[i] = ok ? EntranceCoverTests.Cost(map, size, q, path) : -1;
                        if (ok) checksum += path.Count;
                    }
                    double coldUs = Stopwatch.GetElapsedTime(coldStart).TotalMicroseconds / queries.Length;

                    int diffCount = 0;
                    double costDiffSumPct = 0, costDiffMinPct = 0, costDiffMaxPct = 0;
                    int comparable = 0;
                    if (expectedCosts.TryGetValue(name, out var prevCosts))
                    {
                        for (int i = 0; i < costs.Length; i++)
                        {
                            Require((costs[i] >= 0) == (prevCosts[i] >= 0), $"Shift {shift} reachability mismatch on {name}[{i}]");
                            if (costs[i] > 0 && prevCosts[i] > 0)
                            {
                                comparable++;
                                double pct = (costs[i] - prevCosts[i]) * 100.0 / prevCosts[i];
                                if (costs[i] != prevCosts[i]) diffCount++;
                                costDiffSumPct += pct;
                                if (comparable == 1 || pct < costDiffMinPct) costDiffMinPct = pct;
                                if (comparable == 1 || pct > costDiffMaxPct) costDiffMaxPct = pct;
                            }
                        }
                    }
                    else expectedCosts[name] = costs;

                    void RunBatch()
                    {
                        foreach (var q in queries)
                            if (ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path)) checksum += path.Count;
                    }
                    long warm = Stopwatch.GetTimestamp();
                    do { RunBatch(); } while (Stopwatch.GetElapsedTime(warm).TotalMilliseconds < 300);
                    var times = new double[7];
                    for (int i = 0; i < times.Length; i++)
                    {
                        long qs = Stopwatch.GetTimestamp();
                        RunBatch();
                        times[i] = Stopwatch.GetElapsedTime(qs).TotalMicroseconds / queries.Length;
                    }
                    Array.Sort(times);
                    ctx.L2InnerEdges = ctx.L2PopsEntry = ctx.L2PopsExit = ctx.TicksLowerBound = 0;
                    QueryContext2Level.PerfTicks = true;
                    try { RunBatch(); } finally { QueryContext2Level.PerfTicks = false; }
                    Console.WriteLine(JsonSerializer.Serialize(new
                    {
                        shift,
                        metric = "query",
                        suite = name,
                        coldUs = Math.Round(coldUs, 1),
                        medianUs = Math.Round(times[times.Length / 2], 1),
                        lowerUs = Math.Round(ctx.TicksLowerBound * 1_000_000.0 / Stopwatch.Frequency / queries.Length, 1),
                        edges = Math.Round(ctx.L2InnerEdges / (double)queries.Length, 1),
                        fallback = ctx.FallbackCount,
                        diffCount,
                        costDiffAvgPct = comparable > 0 ? Math.Round(costDiffSumPct / comparable, 3) : 0,
                        costDiffMinPct = Math.Round(costDiffMinPct, 3),
                        costDiffMaxPct = Math.Round(costDiffMaxPct, 3)
                    }));
                    GC.KeepAlive(checksum);
                }

                foreach (var uCase in BenchmarkCases.Updates)
                {
                    var original = uCase.Terrain.CreateMap();
                    var engine = new HpaStar2Level((byte[])original.Clone(), size, size, 2);
                    engine.Build();
                    var rng = new Random(777);
                    var used = new HashSet<int>();
                    var points = new (int x, int y)[4];
                    for (int i = 0; i < points.Length; i++)
                    {
                        int x, y, cid;
                        do
                        {
                            x = rng.Next(size / 32) * 32 + rng.Next(4, 24);
                            y = rng.Next(size / 32) * 32 + rng.Next(4, 24);
                            cid = (y / 32) * (size / 32) + x / 32;
                        } while (original[y * size + x] == 0 || !used.Add(cid));
                        points[i] = uCase.Edit == EditKind.Topology32 ? (x / 32 * 32, y / 32 * 32) : (x, y);
                    }
                    int len = uCase.Edit == EditKind.SingleCost ? 1 : uCase.Edit == EditKind.Costs8 ? 8 : 32;
                    int ApplyCycle()
                    {
                        int total = 0;
                        for (int phase = 0; phase < 2; phase++)
                            foreach (var p in points)
                            {
                                for (int dy = 0; dy < len; dy++)
                                    for (int dx = 0; dx < len; dx++)
                                    {
                                        byte orig = original[(p.y + dy) * size + p.x + dx];
                                        byte cost = phase == 1 ? orig : uCase.Edit == EditKind.Topology32 ? (byte)0 : orig == 0 ? (byte)0 : orig == 31 ? (byte)1 : (byte)31;
                                        engine.SetCellCost(p.x + dx, p.y + dy, cost);
                                    }
                                var r = engine.ApplyUpdates();
                                total += r.l1Rebuilt + r.l1Changed + r.l2Rebuilt;
                            }
                        return total;
                    }
                    for (int w = 0; w < 6; w++) ApplyCycle();
                    var samples = new double[15];
                    int sink = 0;
                    for (int i = 0; i < samples.Length; i++)
                    {
                        long us = Stopwatch.GetTimestamp();
                        sink += ApplyCycle();
                        samples[i] = Stopwatch.GetElapsedTime(us).TotalMicroseconds / 8.0;
                    }
                    Array.Sort(samples);
                    Console.WriteLine(JsonSerializer.Serialize(new
                    {
                        shift,
                        metric = "update",
                        scenario = uCase.ToString(),
                        medianUs = Math.Round(samples[samples.Length / 2], 1),
                        meanUs = Math.Round(samples.Average(), 1)
                    }));
                    GC.KeepAlive(sink);
                }

                foreach (bool region in new[] { false, true })
                {
                    var liveMap = (byte[])randomMixedMap.Clone();
                    var eng = new HpaStar2Level((byte[])randomMixedMap.Clone(), size, size, 2)
                    {
                        EnableLowerBoundHeuristic = false
                    };
                    eng.Build();
                    var costs = BenchmarkScenario.CreateCosts(randomMixedMap.Length, WeightMode.Mixed1To31);
                    var rng = new Random(777);
                    var singles = new (int x, int y)[1024];
                    for (int i = 0; i < singles.Length; i++) singles[i] = (rng.Next(size), rng.Next(size));
                    var regions = new (int x, int y)[64];
                    for (int i = 0; i < regions.Length; i++) regions[i] = (rng.Next(size - 33), rng.Next(size - 33));
                    int cursor = 0;
                    long auxTicks = 0;
                    void Step()
                    {
                        var p = region ? regions[cursor++ & 63] : singles[cursor++ & 1023];
                        bool open = liveMap[p.y * size + p.x] == 0;
                        int ext = region ? 32 : 1;
                        for (int y = p.y; y < p.y + ext; y++)
                            for (int x = p.x; x < p.x + ext; x++)
                            {
                                byte c = open ? costs[y * size + x] : (byte)0;
                                liveMap[y * size + x] = c;
                                eng.SetCellCost(x, y, c);
                            }
                        eng.ApplyUpdates();
                        long s = Stopwatch.GetTimestamp();
                        eng.GetLowerBoundGraph();
                        auxTicks += Stopwatch.GetTimestamp() - s;
                    }
                    for (int i = 0; i < (region ? 128 : 512); i++) Step();
                    auxTicks = 0;
                    int count = region ? 64 : 256;
                    UpdatePhaseStats.Reset(); UpdatePhaseStats.Enabled = true;
                    long start = Stopwatch.GetTimestamp();
                    try { for (int i = 0; i < count; i++) Step(); }
                    finally { UpdatePhaseStats.Enabled = false; }
                    double totalUs = Stopwatch.GetElapsedTime(start).TotalMicroseconds / count;
                    double Us(long ticks) => ticks * 1_000_000.0 / Stopwatch.Frequency / count;
                    Console.WriteLine(JsonSerializer.Serialize(new
                    {
                        shift,
                        metric = "updatePhase",
                        region,
                        totalUs = Math.Round(totalUs, 1),
                        l1Us = Math.Round(Us(UpdatePhaseStats.L1Ticks), 1),
                        l2Us = Math.Round(Us(UpdatePhaseStats.L2Ticks), 1),
                        rowUs = Math.Round(Us(UpdatePhaseStats.L2RowTicks), 1),
                        csrUs = Math.Round(Us(UpdatePhaseStats.L2CsrTicks), 1),
                        auxUs = Math.Round(Us(auxTicks), 1)
                    }));
                }
            }
        }
        finally
        {
            HpaStar2Level.LowerBoundGroupShift = originalShift;
        }
    }
}

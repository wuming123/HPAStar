using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Reflection;
using System.Text.Json;

namespace HPAStar;

// Diagnostic measurements of the exact benchmark fixtures; not a BenchmarkDotNet replacement.
internal static class MixedWeightAnalysis
{
    internal static void Run(string[] args)
    {
        string mode = args.Length > 0 ? args[0] : "structure";
        int size = args.Length > 1 ? int.Parse(args[1]) : 2048;
        if (mode == "flow") { Flow(size); return; }
        // Warm the code at a small size before collecting phase timings.
        new HpaStar2Level(BenchmarkScenario.CreateMap(MapKind.RandomObstacles, WeightMode.Mixed1To31, 256), 256, 256, 2).Build();
        foreach (MapKind kind in Enum.GetValues<MapKind>())
        foreach (string weights in new[] { "Uniform1", "Uniform31", "Mixed1To31" })
        {
            if (args.Length > 2 && args[2] != weights) continue;
            if (mode == "structure" && weights == "Uniform31") continue;
            foreach (int spacing in mode == "structure" ? new[] { 4, 2 } : new[] { 2 })
            {
                GC.Collect();
                GC.WaitForPendingFinalizers();
                if (mode == "structure") Structure(size, kind, weights, spacing);
                else if (mode == "query") Query(size, kind, weights);
                else if (mode == "update")
                {
                    Update(size, kind, weights, false);
                    GC.Collect();
                    Update(size, kind, weights, true);
                }
                else throw new ArgumentException("Expected structure, query, or update.");
            }
        }
    }

    private static byte[] Map(int size, MapKind kind, string weights)
    {
        var map = BenchmarkScenario.CreateMap(kind, weights == "Mixed1To31" ? WeightMode.Mixed1To31 : WeightMode.Uniform1, size);
        if (weights == "Uniform31")
            for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = 31;
        return map;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Structure(int size, MapKind kind, string weights, int spacing)
    {
        var h = new HpaStar2Level(Map(size, kind, weights), size, size, spacing);
        HpaStar2Level.BuildProfile = true;
        long allocated = GC.GetTotalAllocatedBytes(true);
        h.Build();
        allocated = GC.GetTotalAllocatedBytes(true) - allocated;
        HpaStar2Level.BuildProfile = false;
        long flow = h.L1Tables.Sum(t => (long)t.Area * t.K);
        long d1 = h.L1Tables.Sum(t => (long)t.K * t.K);
        long d2 = h.L2Tables.Sum(t => (long)t.K * t.TotalL1Nodes);
        long edges = h.L2Tables.Sum(t => (long)t.AdjOffset[t.K]);
        Console.WriteLine(JsonSerializer.Serialize(new {
            mode = "structure", size, map = kind.ToString(), weights, spacing,
            l1K = h.L1Tables.Average(t => t.K), l2K = h.L2Tables.Average(t => t.K),
            l1Nodes = h.L1Tables.Sum(t => t.K), l2Nodes = h.L2Tables.Sum(t => t.K),
            l1FlowEntries = flow, l1DistanceEntries = d1, l2DistanceEntries = d2, l2Edges = edges,
            l1DataMiB = (flow * 2.5 + d1 * 2) / 1048576,
            l2DistanceMiB = d2 * 6.0 / 1048576, l2AdjacencyMiB = edges * 6.0 / 1048576,
            allocatedMiB = allocated / 1048576.0,
            buildMs = Ms(HpaStar2Level.BpTotal), l1Ms = Ms(HpaStar2Level.BpL1),
            l2Ms = Ms(HpaStar2Level.BpL2), componentsMs = Ms(HpaStar2Level.BpComp),
            lookupAndAuxMs = Ms(HpaStar2Level.BpLookup)
        }));
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Query(int size, MapKind kind, string weights)
    {
        var map = Map(size, kind, weights);
        var h = new HpaStar2Level(map, size, size, 2);
        h.Build();
        var queries = BenchmarkScenario.CreateQueries(map, size, 100);
        foreach (bool auxiliary in weights == "Mixed1To31" ? new[] { true, false } : new[] { true })
        {
            var ctx = h.CreateContext();
            ctx.UseLowerBoundHeuristic = auxiliary;
            var path = new List<int>(65536);
            void Batch() { foreach (var q in queries) ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path); }
            long warm = Stopwatch.GetTimestamp();
            do { Batch(); } while (Stopwatch.GetElapsedTime(warm).TotalSeconds < 0.5);
            var times = new double[3];
            for (int i = 0; i < times.Length; i++)
            {
                long begin = Stopwatch.GetTimestamp(); Batch();
                times[i] = Stopwatch.GetElapsedTime(begin).TotalMicroseconds / queries.Length;
            }
            Array.Sort(times);
            QueryContext2Level.PerfTicks = true;
            try { Batch(); }
            finally { QueryContext2Level.PerfTicks = false; }
            double Us(long t) => Ms(t) * 1000 / queries.Length;
            Console.WriteLine(JsonSerializer.Serialize(new {
                mode = "query", size, map = kind.ToString(), weights, auxiliary, queryUs = times[1],
                insertUs = Us(ctx.TicksInsert), searchUs = Us(ctx.TicksAStarL2),
                lowerBoundUs = Us(ctx.TicksLowerBound), denseRelaxUs = Us(ctx.TicksL2Intra),
                stitchUs = Us(ctx.TicksStitch), smoothUs = Us(ctx.TicksSmooth),
                entries = ctx.L2PopsEntry / 100.0, exits = ctx.L2PopsExit / 100.0,
                edges = ctx.L2InnerEdges / 100.0, pushes = ctx.L2Pushes / 100.0,
                searchFraction = ctx.L2Searches / 100.0, fallback = ctx.FallbackCount
            }));
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Update(int size, MapKind kind, string weights, bool region)
    {
        var map = Map(size, kind, weights);
        var costs = BenchmarkScenario.CreateCosts(map.Length, weights == "Mixed1To31" ? WeightMode.Mixed1To31 : WeightMode.Uniform1);
        if (weights == "Uniform31") Array.Fill(costs, (byte)31);
        var h = new HpaStar2Level(map, size, size, 2);
        h.Build();
        var rng = new Random(777);
        // Execute the same eager maintenance explicitly to time it separately.
        bool splitAuxiliary = weights == "Mixed1To31";
        if (splitAuxiliary) h.EnableLowerBoundHeuristic = false;
        long auxiliaryTicks = 0;
        var singles = new (int x, int y)[1024];
        for (int i = 0; i < singles.Length; i++) singles[i] = (rng.Next(size), rng.Next(size));
        var regions = new (int x, int y)[64];
        for (int i = 0; i < regions.Length; i++) regions[i] = (rng.Next(size - 33), rng.Next(size - 33));
        int cursor = 0;
        (int, int, int) Apply()
        {
            var p = region ? regions[cursor++ & 63] : singles[cursor++ & 1023];
            bool open = map[p.y * size + p.x] == 0;
            int extent = region ? 32 : 1;
            for (int y = p.y; y < p.y + extent; y++)
                for (int x = p.x; x < p.x + extent; x++)
                    h.SetCellCost(x, y, open ? costs[y * size + x] : (byte)0);
            var result = h.ApplyUpdates();
            if (splitAuxiliary)
            {
                long start = Stopwatch.GetTimestamp();
                h.GetLowerBoundGraph();
                auxiliaryTicks += Stopwatch.GetTimestamp() - start;
            }
            return result;
        }
        for (int i = 0; i < (region ? 256 : 2048); i++) Apply();
        auxiliaryTicks = 0;
        int count = region ? 128 : 512;
        UpdatePhaseStats.Reset(); UpdatePhaseStats.Enabled = true;
        long begin = Stopwatch.GetTimestamp();
        int dirty = 0, changed = 0, l2 = 0;
        try { for (int i = 0; i < count; i++) { var r = Apply(); dirty += r.Item1; changed += r.Item2; l2 += r.Item3; } }
        finally { UpdatePhaseStats.Enabled = false; }
        double totalUs = Stopwatch.GetElapsedTime(begin).TotalMicroseconds / count;
        double Us(long t) => Ms(t) * 1000 / count;
        Console.WriteLine(JsonSerializer.Serialize(new {
            mode = "update", size, map = kind.ToString(), weights, region, totalUs,
            l1Us = Us(UpdatePhaseStats.L1Ticks), l1FlowUs = Us(UpdatePhaseStats.L1FlowTicks),
            l1BfsUs = Us(UpdatePhaseStats.L1BfsTicks), l1FinalizeUs = Us(UpdatePhaseStats.L1FinTicks),
            l2Us = Us(UpdatePhaseStats.L2Ticks), selectUs = Us(UpdatePhaseStats.L2SelectTicks),
            rowWorkerUs = Us(UpdatePhaseStats.L2RowTicks), graphWorkerUs = Us(UpdatePhaseStats.L2GraphTicks),
            csrWorkerUs = Us(UpdatePhaseStats.L2CsrTicks), componentsUs = Us(UpdatePhaseStats.CompTicks),
            lookupUs = Us(UpdatePhaseStats.FastLookupTicks), componentRuns = UpdatePhaseStats.CompL2Runs,
            auxiliaryUs = Us(auxiliaryTicks),
            residualUs = totalUs - Us(UpdatePhaseStats.L1Ticks + UpdatePhaseStats.L2Ticks + UpdatePhaseStats.CompTicks + UpdatePhaseStats.FastLookupTicks + auxiliaryTicks),
            l1Dirty = dirty / (double)count, l1Changed = changed / (double)count, l2Dirty = l2 / (double)count,
            l1FlowRows = UpdatePhaseStats.L1FlowItems / (double)count,
            rebuilt = UpdatePhaseStats.L2RowsRebuilt / (double)count, reused = UpdatePhaseStats.L2RowsReused / (double)count,
            kept = UpdatePhaseStats.L2LayoutKept, mismatch = UpdatePhaseStats.L2LayoutMismatch,
            layoutMismatchRows = UpdatePhaseStats.L2LayoutMismatchRows / (double)count
        }));
    }

    private static double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;

    // Hold entrance positions and K fixed, measuring only L1 flow computation and transpose.
    // Reflection reaches private kernels without changing the pathfinding implementation.
    private static void Flow(int size)
    {
        const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
        var buildEntrance = typeof(HpaStar2Level).GetMethod("BuildL1Entrances", flags)!;
        var buildFlow = typeof(HpaStar2Level).GetMethod("BuildFlowDirect", flags)!;
        var contextType = typeof(HpaStar2Level).GetNestedType("L1FlowCtx", BindingFlags.NonPublic)!;
        foreach (MapKind kind in Enum.GetValues<MapKind>())
        {
            var unit = new HpaStar2Level(Map(size, kind, "Uniform1"), size, size, 2);
            var random = new Random(119);
            var tables = Enumerable.Range(0, 128).Select(_ =>
                (L1ClusterTable)buildEntrance.Invoke(unit, new object[] { random.Next(unit.Nc1) })!).ToArray();
            foreach (string weights in new[] { "Uniform1", "Uniform31", "Mixed1To31" })
            {
                var engine = weights == "Uniform1" ? unit : new HpaStar2Level(Map(size, kind, weights), size, size, 2);
                object context = Activator.CreateInstance(contextType)!;
                var arguments = new object[2]; arguments[1] = context;
                void Batch() { foreach (var table in tables) { arguments[0] = table; buildFlow.Invoke(engine, arguments); } }
                for (int i = 0; i < 3; i++) Batch();
                var samples = new double[5];
                for (int i = 0; i < samples.Length; i++)
                {
                    long start = Stopwatch.GetTimestamp(); Batch();
                    samples[i] = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
                }
                Array.Sort(samples);
                Console.WriteLine(JsonSerializer.Serialize(new {
                    mode = "flow", size, map = kind.ToString(), weights, clusters = tables.Length,
                    fixedRows = tables.Sum(t => t.K), flowUs = samples[2],
                    usPerRow = samples[2] / tables.Sum(t => t.K)
                }));
            }
        }
    }
}

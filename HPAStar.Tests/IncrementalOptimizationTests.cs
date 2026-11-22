namespace HPAStar;

internal static class IncrementalOptimizationTests
{
    internal static void Run()
    {
        try { RunCore(); }
        finally { UpdatePhaseStats.Enabled = false; }
    }

    private static void RunCore()
    {
        UpdatePhaseStats.Enabled = true; UpdatePhaseStats.Reset();
        CheckCacheDependencies();
        var random = new Random(90621);
        int batches = 0, queries = 0;
        foreach (string kind in new[] { "Empty", "Random", "Maze", "Uniform1", "Uniform31", "Patchy" })
        {
            const int w = 288, height = 160;
            byte[] map = kind == "Empty" ? MapGenerators.GenerateEmptyMap(w, height) :
                kind == "Maze" ? MapGenerators.GenerateBraidMaze(w, height, .2, 42) :
                MapGenerators.GenerateRandomObstacleMap(w, height, .2, 42);
            for (int i = 0; i < map.Length; i++) if (map[i] != 0)
                map[i] = kind switch { "Uniform1" => 1, "Uniform31" => 31,
                    "Patchy" => (byte)(1 + (i % w / 32 * 7 + i / w / 32 * 11) % 31), _ => (byte)random.Next(1, 32) };
            var engine = new HpaStar2Level(map, w, height, 2); engine.Build();
            var context = engine.CreateContext(); var path = new List<int>(); var other = new List<int>();
            for (int batch = 0; batch < 32; batch++)
            {
                int cx = random.Next(w / 32), cy = random.Next(height / 32);
                int x = cx * 32 + 4, y = cy * 32 + 4;
                for (int i = 0; i < 1 + batch % 8; i++)
                {
                    int px = x + i, py = y + i % 3, pos = py * w + px;
                    byte cost = batch % 4 == 0 ? (byte)Math.Min(31, map[pos] + 1) :
                        batch % 4 == 1 ? (byte)0 : batch % 4 == 2 ? (byte)1 : (byte)random.Next(1, 32);
                    engine.SetCellCost(px, py, cost);
                }
                // Both visitation orders of adjacent interior and boundary edits.
                if (batch % 5 == 0) engine.SetCellCost(cx * 32, y, (byte)random.Next(32));
                if (batch % 7 == 0) engine.SetRegionCost(cx * 32, cy * 32, cx * 32 + 32, cy * 32 + 32, (byte)(batch % 2 == 0 ? 0 : 7));
                engine.ApplyUpdates();
                var fresh = new HpaStar2Level((byte[])map.Clone(), w, height, 2); fresh.Build();
                DifferentialUpdateTest.CompareAll(engine, fresh, $"Local optimization {kind}/{batch}");
                var reference = fresh.CreateContext();
                for (int q = 0; q < 12; q++)
                {
                    int sx = random.Next(w), sy = random.Next(height), gx = random.Next(w), gy = random.Next(height);
                    bool a = context.TryFindPath(sx, sy, gx, gy, path), b = reference.TryFindPath(sx, sy, gx, gy, other);
                    if (a != b) throw new Exception("Cached reachability differs after update");
                    if (a && path.Count > 1 && engine.DirectLOrder(sx, sy, gx, gy) == 0)
                    {
                        context.CopyRawPathForTest(path); reference.CopyRawPathForTest(other);
                        long ca = path.Skip(1).Sum(c => (long)map[c]), cb = other.Skip(1).Sum(c => (long)map[c]);
                        if (ca != cb) throw new Exception("Cached stitched cost differs after update");
                    }
                    queries++;
                }
                if (batch % 8 == 0) engine.TrimTableStorage();
                batches++;
            }
        }
        if (UpdatePhaseStats.L1RowsReused == 0 || UpdatePhaseStats.L1EntrancesReused == 0)
            throw new Exception("Incremental shortcuts were not exercised");
        Console.WriteLine($"INCREMENTAL OPTIMIZATION PASS: {batches} rebuild comparisons, {queries} queries; {UpdatePhaseStats.L1RowsReused} flow rows and {UpdatePhaseStats.L1EntrancesReused} entrance sets reused; mixed/uniform/patchy, interior/boundary, increase/decrease, split/reopen");
    }

    private static void CheckCacheDependencies()
    {
        const int w = 256;
        var map = Enumerable.Repeat((byte)7, w * w).ToArray();
        map[0] = 1;
        var engine = new HpaStar2Level(map, w, w, 2); engine.Build();
        var graph = engine.GetLowerBoundGraph();
        // Isolated from every entrance: local changes must not invalidate the abstract graph.
        engine.SetRegionCost(9, 9, 16, 16, 0); engine.ApplyUpdates();
        long revision = graph.Revision;
        var context = engine.CreateContext(); var path = new List<int>();
        if (!context.TryFindPath(1, 1, 250, 250, path)) throw new Exception("Cache fixture disconnected");
        int cachedComputations = context.LowerBoundComputations;
        if (cachedComputations == 0) throw new Exception("Cache fixture did not use lower bound");
        engine.SetCellCost(12, 12, 31); engine.ApplyUpdates();
        if (graph.Revision != revision) throw new Exception("Isolated edit invalidated abstract graph");
        context.TryFindPath(1, 1, 250, 250, path);
        if (context.LowerBoundComputations != cachedComputations) throw new Exception("Isolated edit discarded goal cache");
        engine.SetCellCost(250, 250, 31); engine.ApplyUpdates();
        context.TryFindPath(1, 1, 250, 250, path);
        if (context.LowerBoundComputations <= cachedComputations) throw new Exception("Goal insertion change retained stale cache");
        var search = new L2LowerBoundSearch(graph.NodeCount);
        var goal = new InsDataL2 { Cid = 3, ECount = 1 };
        goal.EIdx[0] = 0; goal.Ed[0] = 1;
        search.Prepare(graph, goal, w * w - 1, graph.Revision);
        int computations = search.Computations;
        search.Prepare(graph, goal, w * w - 1, graph.Revision);
        if (search.Computations != computations) throw new Exception("Unchanged goal seeds reset search");
        goal.Ed[0] = 31;
        search.Prepare(graph, goal, w * w - 1, graph.Revision);
        if (search.Computations != computations + 1) throw new Exception("Changed goal seeds did not reset search");
        engine.SetCellCost(128, 24, 31); engine.ApplyUpdates();
        if (graph.Revision == revision) throw new Exception("Boundary cost change retained stale graph");
        var fresh = new HpaStar2Level((byte[])map.Clone(), w, w, 2); fresh.Build();
        DifferentialUpdateTest.CompareAll(engine, fresh, "Cache dependency fixture");
        Console.WriteLine("Abstract graph / goal seed invalidation: PASS");
    }
}

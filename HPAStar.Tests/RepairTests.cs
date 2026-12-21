namespace HPAStar;

internal static class RepairTests
{
    internal static void Run()
    {
        try { RunCore(); CheckUniformAndLongPaths(); CheckDenseWeighted(); CheckCrossBoundaryRebuild(); }
        finally { UpdatePhaseStats.Enabled = false; }
    }
    private static void RunCore()
    {
        var random = new Random(31863); int batches = 0, queries = 0, changed = 0;
        UpdatePhaseStats.Enabled = true; UpdatePhaseStats.Reset();
        foreach (var shape in new[] { (96, 160), (256, 256) })
            foreach (MapKind kind in Enum.GetValues<MapKind>())
            {
                int w = shape.Item1, h = shape.Item2;
                var map = kind switch { MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h), MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, .2, 42), _ => MapGenerators.GenerateBraidMaze(w, h, .2, 42) };
                for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)random.Next(1, 32);
                var repaired = new HpaStar2Level(map, w, h, new PathStorageOptions(2L << 20), 2); repaired.Build();
                var ctx = repaired.CreateContext();
                for (int batch = 0; batch < 20; batch++)
                {
                    for (int j = 0; j < 12; j++)
                    {
                        int x = random.Next(w), y = random.Next(h); byte cost = (byte)random.Next(batch % 3 == 0 ? 0 : 1, 32);
                        repaired.SetCellCost(x, y, cost);
                    }
                    if (batch % 4 == 0) { int x = random.Next(w - 17), y = random.Next(h - 17); repaired.SetRegionCost(x, y, x + 16, y + 16, (byte)(batch % 8 == 0 ? 0 : 31)); }
                    repaired.ApplyUpdates();
                    var fresh = new HpaStar2Level((byte[])map.Clone(), w, h, new PathStorageOptions(), 2); fresh.Build();
                    DifferentialUpdateTest.CompareAll(repaired, fresh, "Repair distances", false);
                    CheckParents(repaired);
                    var reference = fresh.CreateContext();
                    var a = new List<int>(); var b = new List<int>();
                    for (int j = 0; j < 40; j++)
                    {
                        var q = (sx: random.Next(w), sy: random.Next(h), gx: random.Next(w), gy: random.Next(h));
                        bool fa = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, a), fb = reference.TryFindPath(q.sx, q.sy, q.gx, q.gy, b);
                        if (fa != fb) throw new InvalidOperationException("Repair reachability");
                        if (fa)
                        {
                            if (EntranceCoverTests.Cost(map, w, q, a) != EntranceCoverTests.Cost(map, w, q, b)) changed++;
                            if (a.Count > 1 && repaired.DirectLOrder(q.sx, q.sy, q.gx, q.gy) == 0)
                            {
                                ctx.CopyRawPathForTest(a); reference.CopyRawPathForTest(b);
                                if (EntranceCoverTests.Cost(map, w, q, a) != EntranceCoverTests.Cost(map, w, q, b)) throw new InvalidOperationException("Repaired stitched cost changed");
                            }
                        }
                        queries++;
                    }
                    if (ctx.FallbackCount != 0) throw new InvalidOperationException("Repair fallback"); batches++;
                }
            }
        UpdatePhaseStats.Enabled = false;
        if (UpdatePhaseStats.L2RowsRepaired == 0) throw new InvalidOperationException("Repair never exercised");
        Console.WriteLine($"REPAIR PASS: {batches} batches, {queries} legal queries ({changed} different smoothed costs), {UpdatePhaseStats.L2RowsRepaired} repaired rows, {UpdatePhaseStats.L2RepairFallback} full-row fallbacks");
    }

    internal static void CheckParents(HpaStar2Level h)
    {
        foreach (var sc in h.L2Tables)
            for (int row = 0; row < sc.K; row++)
                for (int v = 0; v < sc.TotalL1Nodes; v++)
                {
                    int d = sc.ReadDistance(v * sc.K + row), p = sc.L2ToL1Parent[row * sc.TotalL1Nodes + v];
                    if (d == int.MaxValue) { if (p != -1) throw new InvalidOperationException("Unreachable parent"); continue; }
                    if (v == sc.L2EntToFlatL1[row]) { if (d != 0 || p != -2) throw new InvalidOperationException("Root parent"); continue; }
                    if (p < 0 || p >= sc.TotalL1Nodes) throw new InvalidOperationException("Parent range");
                    int ug = sc.L1NodeToGlobal[p], vg = sc.L1NodeToGlobal[v], uc = ug >> 7, vc = vg >> 7, ui = ug & 127, vi = vg & 127;
                    var u = h.L1Tables[uc]; var t = h.L1Tables[vc]; int weight;
                    if (uc == vc) weight = u.Dist[ui * u.K + vi];
                    else
                    {
                        if (Math.Abs(u.Gx[ui] - t.Gx[vi]) + Math.Abs(u.Gy[ui] - t.Gy[vi]) != 1) throw new InvalidOperationException("Nonadjacent boundary parent");
                        weight = h.Walk[t.Gy[vi] * h.W + t.Gx[vi]];
                    }
                    if ((long)sc.ReadDistance(p * sc.K + row) + weight != d) throw new InvalidOperationException("Parent edge is not tight");
                }
    }

    private static void CheckUniformAndLongPaths()
    {
        var random = new Random(730);
        foreach (byte weight in new byte[] { 1, 31 })
        {
            const int size = 256;
            var map = MapGenerators.GenerateRandomObstacleMap(size, size, .2, 42);
            for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = weight;
            var h = new HpaStar2Level(map, size, size, new PathStorageOptions(1L << 20), 2); h.Build();
            for (int batch = 0; batch < 16; batch++)
            {
                for (int j = 0; j < 8; j++) { int x = random.Next(size), y = random.Next(size); h.SetCellCost(x, y, map[y * size + x] == 0 ? weight : (byte)0); }
                h.ApplyUpdates();
                var rebuilt = new HpaStar2Level((byte[])map.Clone(), size, size, new PathStorageOptions(), 2); rebuilt.Build();
                DifferentialUpdateTest.CompareAll(h, rebuilt, "Uniform repair", false); CheckParents(h);
            }
        }
        const int w = 128, height = 256;
        var snake = new byte[w * height];
        for (int y = 0; y < height; y++)
            if ((y & 1) == 0) Array.Fill(snake, (byte)31, y * w, w);
            else snake[y * w + ((y / 2 & 1) == 0 ? w - 1 : 0)] = 31;
        var engine = new HpaStar2Level(snake, w, height, new PathStorageOptions(1L << 20), 2); engine.Build();
        if (!engine.L2Tables.Any(t => t.L2ToL1DistT.Length != 0 && t.L2ToL1DistT.AsSpan(0, t.K * t.TotalL1Nodes).ContainsAnyInRange(65536, int.MaxValue - 1))) throw new InvalidOperationException("Missing long repair fixture");
        var ctx = engine.CreateContext(); var path = new List<int>();
        foreach (byte cost in new byte[] { 30, 31, 0, 31, 1, 31 })
        {
            engine.SetCellCost(64, 32, cost); engine.ApplyUpdates();
            var rebuilt = new HpaStar2Level((byte[])snake.Clone(), w, height, new PathStorageOptions(), 2); rebuilt.Build();
            DifferentialUpdateTest.CompareAll(engine, rebuilt, "Long repair", false); CheckParents(engine);
            var other = rebuilt.CreateContext(); var reference = new List<int>();
            bool a = ctx.TryFindPath(0, 0, 0, 255, path), b = other.TryFindPath(0, 0, 0, 255, reference);
            if (a != b || (a && EntranceCoverTests.Cost(snake, w, (0, 0, 0, 255), path) != EntranceCoverTests.Cost(snake, w, (0, 0, 0, 255), reference))) throw new InvalidOperationException("Long repaired query");
        }
        Console.WriteLine("Uniform 1/31 topology and L2 >65535 repair: PASS");
    }

    private static void CheckDenseWeighted()
    {
        foreach (var (w, h) in new[] { (256, 256), (288, 160), (32, 128) })
        {
            var random = new Random(w + h); var map = new byte[w * h];
            for (int i = 0; i < map.Length; i++) map[i] = random.Next(5) == 0 ? (byte)0 : (byte)random.Next(1, 32);
            var engine = new HpaStar2Level(map, w, h, new PathStorageOptions(), 4); engine.Build();
            var ctx = engine.CreateContext(); var a = new List<int>(); var b = new List<int>();
            for (int batch = 0; batch < 8; batch++)
            {
                for (int i = 0; i < 12; i++) engine.SetCellCost(random.Next(w), random.Next(h), (byte)random.Next(32));
                if (batch % 2 == 0) { int x = random.Next(w - 8), y = random.Next(h - 8); engine.SetRegionCost(x, y, x + 8, y + 8, (byte)random.Next(32)); }
                engine.ApplyUpdates(); var fresh = new HpaStar2Level((byte[])map.Clone(), w, h, new PathStorageOptions(), 4); fresh.Build();
                DifferentialUpdateTest.CompareAll(engine, fresh, "Dense repaired distances", false); CheckParents(engine);
                var reference = fresh.CreateContext();
                for (int j = 0; j < 12; j++)
                {
                    var q = (sx: random.Next(w), sy: random.Next(h), gx: random.Next(w), gy: random.Next(h));
                    bool fa = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, a), fb = reference.TryFindPath(q.sx, q.sy, q.gx, q.gy, b);
                    if (fa != fb) throw new InvalidOperationException("Dense repaired reachability");
                    if (fa && a.Count > 1 && engine.DirectLOrder(q.sx, q.sy, q.gx, q.gy) == 0)
                    {
                        ctx.CopyRawPathForTest(a); reference.CopyRawPathForTest(b);
                        if (EntranceCoverTests.Cost(map, w, q, a) != EntranceCoverTests.Cost(map, w, q, b)) throw new InvalidOperationException("Dense stitched cost changed");
                    }
                }
            }
        }
        Console.WriteLine("Dense weighted repairs: exact distances, legal tight parents and equal stitched costs PASS");
    }

    private static void CheckCrossBoundaryRebuild()
    {
        const int size = 256, x0 = 90, y0 = 124, extent = 8;
        var map = MapGenerators.GenerateRandomObstacleMap(size, size, .2, 777);
        var random = new Random(42);
        for (int i = 0; i < map.Length; i++)
        {
            if (i % size is >= 93 and <= 95) map[i] = 10;
            else if (map[i] != 0) map[i] = (byte)random.Next(10, 32);
        }
        var original = (byte[])map.Clone();
        var engine = new HpaStar2Level(map, size, size, 2);
        engine.Build();

        for (int pass = 0; pass < 2; pass++)
        {
            if (pass == 0) engine.SetRegionCost(x0, y0, x0 + extent, y0 + extent, 0);
            else
                for (int y = y0; y < y0 + extent; y++)
                    for (int x = x0; x < x0 + extent; x++)
                        engine.SetCellCost(x, y, original[y * size + x]);

            UpdatePhaseStats.Reset();
            UpdatePhaseStats.Enabled = true;
            var result = engine.ApplyUpdates();
            UpdatePhaseStats.Enabled = false;
            if (result.l2Rebuilt != 2 || UpdatePhaseStats.L2LayoutMismatch != 2)
                throw new InvalidOperationException("Expected a full rebuild on both sides of the L2 boundary");
            if (engine.L1Tables.Any(t => t.DistSpan.ContainsAnyInRange((ushort)2048, (ushort)65534)))
                throw new InvalidOperationException("Expected L1 edges within the bucket window");
            foreach (int cid in new[] { 0, 2 })
            {
                var sc = engine.L2Tables[cid];
                if (sc.K < 64 || sc.TotalL1Nodes < 512 || !sc.CompactDistances.AsSpan(0, sc.K * sc.TotalL1Nodes)
                    .ContainsAnyInRange((ushort)2048, (ushort)65534))
                    throw new InvalidOperationException("Expected a dense rebuild with distances that wrap buckets");
            }

            var rebuilt = new HpaStar2Level((byte[])map.Clone(), size, size, 2);
            rebuilt.Build();
            DifferentialUpdateTest.CompareAll(engine, rebuilt, "Cross-boundary rebuild", compareParents: false);
            CheckParents(engine);
        }
        Console.WriteLine("Cross-boundary rebuild and restore: exact distances and parents PASS");
    }
}

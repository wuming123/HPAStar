namespace HPAStar;

internal static class LocalOptimizationTests
{
    internal static void Run()
    {
        CheckSmallEntranceDistances();
        CheckSameL1DetourAndUniformDirectL();
        var random = new Random(42019);
        int checks = 0;
        foreach (int k in new[] { 0, 1, 7, 8, 9, 31, 128, 511, 512 })
        for (int trial = 0; trial < 20; trial++)
        {
            const int n = 12;
            var weights = new int[n * n];
            for (int i = 0; i < weights.Length; i++) weights[i] = random.Next(4) == 0 ? int.MaxValue : random.Next(1, 1000001);
            if (trial % 3 == 0)
                for (int i = 0; i < n; i++) { weights[(n - 1) * n + i] = int.MaxValue; weights[i * n + n - 1] = int.MaxValue; }
            var table = new L2SuperClusterTable { K = k, TotalL1Nodes = n,
                L2ToL1DistT = new int[n * k], L2ToL1Parent = new short[n * k] };
            for (int row = 0; row < k; row++)
            {
                int root = row % n;
                var d = Enumerable.Repeat(int.MaxValue, n).ToArray();
                var parents = Enumerable.Repeat((short)-1, n).ToArray();
                var queue = new PriorityQueue<int, int>(); d[root] = 0; parents[root] = -2; queue.Enqueue(root, 0);
                while (queue.TryDequeue(out int u, out int du))
                {
                    if (du != d[u]) continue;
                    for (int v = 0; v < n; v++)
                    {
                        int weight = weights[u * n + v];
                        if (weight == int.MaxValue || du + weight >= d[v]) continue;
                        d[v] = du + weight; parents[v] = (short)u; queue.Enqueue(v, d[v]);
                    }
                }
                for (int v = 0; v < n; v++) { table.L2ToL1DistT[v * k + row] = d[v]; table.L2ToL1Parent[row * n + v] = parents[v]; }
            }
            var edges = new (int u, int v, int before, int after)[40];
            for (int e = 0; e < edges.Length; e++) {
                int u = random.Next(n), v = random.Next(n);
                edges[e] = (u, v, weights[u * n + v], random.Next(4) == 0 ? int.MaxValue : random.Next(1, 1000001));
            }
            var expected = new bool[k]; var actual = new bool[k];
            for (int row = 0; row < k; row++) foreach (var e in edges) {
                int du = table.L2ToL1DistT[e.u * k + row], dv = table.L2ToL1DistT[e.v * k + row];
                if ((e.after > e.before && table.L2ToL1Parent[row * n + e.v] == e.u)
                    || (e.after < e.before && du != int.MaxValue && du + e.after <= dv)) { expected[row] = true; break; }
            }
            HpaStar2Level.SelectChangedRows(table, edges, actual);
            if (!expected.SequenceEqual(actual)) throw new Exception("Row selection differs from original predicate");
            checks += k;
        }
        bool previousRaw = QueryContext2Level.KeepRawForTest, previousTicks = QueryContext2Level.PerfTicks;
        try {
            QueryContext2Level.KeepRawForTest = true; QueryContext2Level.PerfTicks = true;
            foreach (bool uniform in new[] { true, false }) {
                const int size = 256;
                var map = BenchmarkScenario.CreateMap(MapKind.Maze, WeightMode.Uniform1, size);
                for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = uniform ? (byte)31 : (byte)random.Next(2, 32);
                var h = new HpaStar2Level(map, size, size, 2); h.Build();
                var ctx = h.CreateContext(); var path = new List<int>();
                foreach (var q in BenchmarkScenario.CreateQueries(map, size, 100))
                    ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                int cell = Array.FindIndex(map, c => c != 0); byte old = map[cell];
                h.SetCellCost(cell % size, cell / size, 1); h.ApplyUpdates();
                if (h.MinimumCost != 1) throw new Exception("MinimumCost transition to 1 failed");
                foreach (var q in BenchmarkScenario.CreateQueries(map, size, 20))
                    ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                h.SetCellCost(cell % size, cell / size, old); h.ApplyUpdates();
                if (uniform && h.MinimumCost != 31) throw new Exception("MinimumCost restore to 31 failed");
            }
            var blocked = new HpaStar2Level(new byte[32 * 32], 32, 32); blocked.Build();
            if (blocked.DirectLOrder(0, 0, 5, 5) != 0) throw new Exception("Blocked map returned DirectLOrder");
        } finally { QueryContext2Level.KeepRawForTest = previousRaw; QueryContext2Level.PerfTicks = previousTicks; }
        Console.WriteLine($"LOCAL OPTIMIZATION PASS: {checks} row decisions; 240 paths checked against legacy smoothing; diff bitsets; SIMD={System.Runtime.Intrinsics.Vector256.IsHardwareAccelerated}");
    }

    private static void CheckSameL1DetourAndUniformDirectL()
    {
        // 1. Uniform-31 open map must hit DirectLOrder in O(1), even when start sits on an expensive cell
        //    on a mixed map where the rest of the L-path is MinimumCost.
        const int w = 64, hSize = 64;
        var uniform31 = new byte[w * hSize];
        Array.Fill(uniform31, (byte)31);
        var uEng = new HpaStar2Level(uniform31, w, hSize, 2);
        uEng.Build();
        if (uEng.DirectLOrder(2, 3, 60, 58) == 0)
            throw new Exception("Uniform-31 open map lost DirectLOrder");
        var uCtx = uEng.CreateContext();
        var path = new List<int>();
        if (!uCtx.TryFindPath(2, 3, 60, 58, path) || path.Count != (60 - 2) + (58 - 3) + 1)
            throw new Exception("Uniform-31 DirectLOrder path length mismatch");

        // Start on a cost-31 cell surrounded by MinimumCost=5 plain: DirectLOrder still fires!
        var plain5 = new byte[w * hSize];
        Array.Fill(plain5, (byte)5);
        plain5[3 * w + 2] = 31;
        var pEng = new HpaStar2Level(plain5, w, hSize, 2);
        pEng.Build();
        if (pEng.MinimumCost != 5 || pEng.DirectLOrder(2, 3, 60, 58) == 0)
            throw new Exception("High-cost start on MinimumCost=5 plain missed DirectLOrder");
        // Changing one cell on the plain to cost=1 lowers MinimumCost to 1 without breaking DirectLOrder safety.
        pEng.SetCellCost(0, 0, 1);
        pEng.ApplyUpdates();
        if (pEng.MinimumCost != 1 || pEng.DirectLOrder(2, 3, 60, 58) != 0)
            throw new Exception("DirectLOrder did not invalidate when MinimumCost dropped below plain cost");

        // 2. Multi-terrain PathSmoother: smooths across cost-5 grass and cost-1 road L-turns, never increases cost.
        var multi = new byte[w * hSize];
        Array.Fill(multi, (byte)5); // cost-5 grass
        for (int x = 0; x < w; x++) multi[10 * w + x] = 1; // cost-1 horizontal road at y=10
        var mEng = new HpaStar2Level(multi, w, hSize, 2);
        mEng.Build();
        var rawTurns = new List<int>();
        // Zigzag raw path from (5,10) -> (20,10) along road then zigzagging up to (25,25) in grass.
        var zigzag = new List<int>();
        int cx = 5, cy = 10;
        zigzag.Add(cy * w + cx);
        while (cx < 20) { cx++; zigzag.Add(cy * w + cx); }
        while (cy < 25)
        {
            cy++; zigzag.Add(cy * w + cx);
            if (cx < 25) { cx++; zigzag.Add(cy * w + cx); }
        }
        long rawCost = zigzag.Skip(1).Sum(c => (long)multi[c]);
        var smoothed = new List<int>();
        PathSmoother.SmoothSpan(mEng, w, zigzag.ToArray(), smoothed, rawTurns);
        long smoothCost = EntranceCoverTests.Cost(multi, w, (5, 10, 25, 25), smoothed);
        if (smoothCost > rawCost || smoothed.Count > zigzag.Count)
            throw new Exception($"Multi-terrain smoother worsened path: smooth={smoothCost}, raw={rawCost}");
        // Dual-terrain L-bend (5,10) -> (25,10) along road (20*1=20) then (25,10) -> (25,25) in grass (15*5=75) = 95!
        if (smoothCost != 95)
            throw new Exception($"Multi-terrain smoother missed cheaper dual-terrain road+grass L-bend: got={smoothCost}, expected=95");

        // 3. Same L1 cluster with a cost-31 swamp and a cost-1 bypass just outside the L1 border.
        var swamp = new byte[w * hSize];
        Array.Fill(swamp, (byte)1);
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
                swamp[y * w + x] = 31;
        var sEng = new HpaStar2Level(swamp, w, hSize, 2);
        sEng.Build();
        var sCtx = sEng.CreateContext();
        var flat = new FlatAStarEngine(swamp, w, hSize);
        var refPath = new List<int>();
        if (!sCtx.TryFindPath(28, 4, 28, 26, path) || !flat.TryFindPath(28, 4, 28, 26, refPath))
            throw new Exception("Same-L1 open-uniform swamp detour unreachable");
        long gotCost = EntranceCoverTests.Cost(swamp, w, (28, 4, 28, 26), path);
        long refCost = EntranceCoverTests.Cost(swamp, w, (28, 4, 28, 26), refPath);
        if (gotCost >= 22 * 31 || gotCost > refCost * 1.15)
            throw new Exception($"Same-L1 open-uniform swamp did not take outer bypass: got={gotCost}, ref={refCost}");

        // 4. Same L1 cluster with a U-shaped obstacle wall inside cluster (0,0) forcing a long inside detour
        //    while a short cost-1 bypass exists at x = 32 (non-open-uniform SearchLocal path).
        var uWall = new byte[w * hSize];
        Array.Fill(uWall, (byte)1);
        for (int x = 1; x < 32; x++) uWall[15 * w + x] = 0;
        var wEng = new HpaStar2Level(uWall, w, hSize, 2);
        wEng.Build();
        var wCtx = wEng.CreateContext();
        var wFlat = new FlatAStarEngine(uWall, w, hSize);
        if (!wCtx.TryFindPath(30, 14, 30, 16, path) || !wFlat.TryFindPath(30, 14, 30, 16, refPath))
            throw new Exception("Same-L1 U-wall detour unreachable");
        long wGot = EntranceCoverTests.Cost(uWall, w, (30, 14, 30, 16), path);
        long wRef = EntranceCoverTests.Cost(uWall, w, (30, 14, 30, 16), refPath);
        if (wGot > wRef + 4)
            throw new Exception($"Same-L1 U-wall did not take outer bypass: got={wGot}, ref={wRef}");

        Console.WriteLine($"Same-L1 detour, diff-bitset DirectLOrder & multi-terrain smooth PASS (swamp {gotCost}/{refCost}, u-wall {wGot}/{wRef}, dual-L {smoothCost}/{rawCost})");
    }

    private static void CheckSmallEntranceDistances()
    {
        const int width = 64, height = 32;
        var map = new byte[width * height];
        for (int x = 0; x <= 32; x++)
        {
            map[3 * width + x] = (byte)(2 + x % 3);
            map[23 * width + x] = 5;
        }
        var h = new HpaStar2Level(map, width, height, 2);
        h.Build();
        var ctx = h.CreateContext();
        CheckShortComponent();
        h.SetCellCost(0, 3, 9);
        h.ApplyUpdates();
        CheckShortComponent();

        var snake = new byte[width * height];
        var chain = new List<int>();
        for (int row = 0; row < height / 2; row++)
        {
            for (int i = 0; i < 32; i++)
                chain.Add(row * 2 * width + ((row & 1) == 0 ? 31 - i : i));
            if (row + 1 < height / 2)
                chain.Add((row * 2 + 1) * width + ((row & 1) == 0 ? 0 : 31));
        }
        for (int i = 0; i < chain.Count; i++) snake[chain[i]] = (byte)(2 + i % 3);
        snake[32] = 2;
        var longPath = new HpaStar2Level(snake, width, height, 2);
        longPath.Build();
        var longTable = longPath.L1Tables[0];
        int end = chain[^1], localEnd = end / width * 32 + end % width;
        var longDistances = longPath.CreateContext().EntranceDistances(longTable, localEnd);
        if (longTable.K != 1 || chain.Count - 1 <= longTable.Area / 4 ||
            longDistances[0] != chain.Skip(1).Sum(pos => (int)snake[pos]))
            throw new Exception("Bounded entrance distance fallback changed the weighted corridor cost");

        Console.WriteLine("Small entrance distances: reverse flow cost, unreachable entrances, updated endpoints and long fallback PASS");

        void CheckShortComponent()
        {
            var table = h.L1Tables[0];
            if (table.K != 2) throw new Exception("Expected two disconnected entrances");
            int expected = 0;
            for (int x = 0; x < 31; x++) expected += map[3 * width + x];
            var fromCell = ctx.EntranceDistances(table, 3 * 32);
            for (int e = 0; e < table.K; e++)
                if (fromCell[e] != (table.Ly[e] == 3 ? expected : ushort.MaxValue))
                    throw new Exception("Entrance flow distance or unreachable marker is incorrect");
            var atEntrance = ctx.EntranceDistances(table, 3 * 32 + 31);
            for (int e = 0; e < table.K; e++)
                if (atEntrance[e] != (table.Ly[e] == 3 ? 0 : ushort.MaxValue))
                    throw new Exception("Entrance root must have zero forward cost");
        }
    }
}

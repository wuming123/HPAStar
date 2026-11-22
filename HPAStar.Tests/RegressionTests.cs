using System.Reflection;
using System.Runtime.Intrinsics;

namespace HPAStar;

// dotnet run --project HPAStar.Tests -c Release -- regression
internal static class RegressionTests
{
    private const BindingFlags PrivateStatic = BindingFlags.NonPublic | BindingFlags.Static;
    private const BindingFlags PrivateInstance = BindingFlags.NonPublic | BindingFlags.Instance;

    public static void Run()
    {
        CheckHeapPacking();
        CheckWeightedHeuristicOverflow();
        CheckRowGenerationWrap();
        CheckCompactDistancePromotion();
        CheckPackedAdjacencyPromotion();
        CheckWeightedSnake();
        CheckWeightedUpdates();
        CheckLongGlobalPath();
        Console.WriteLine($"REGRESSION PASS (Vector256={Vector256.IsHardwareAccelerated}, Vector128={Vector128.IsHardwareAccelerated})");
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private static void CheckWeightedHeuristicOverflow()
    {
        var weight = typeof(QueryContext2Level).GetMethod("WeightedDistance", PrivateStatic)!
            .CreateDelegate<Func<int,int>>();
        int saved = QueryContext2Level.HeuristicWeightPercent;
        try
        {
            foreach (int percent in new[] { 100, 105 })
            {
                QueryContext2Level.HeuristicWeightPercent = percent;
                foreach (int distance in new[] { 0, 126914, 20452226, (2048 * 2048 - 1) * 31 })
                    Require(weight(distance) == (int)((long)distance * percent / 100), "Auxiliary heuristic scaling overflow");
            }
        }
        finally { QueryContext2Level.HeuristicWeightPercent = saved; }
        Console.WriteLine("Large auxiliary heuristic scaling: PASS");
    }

    private static void CheckRowGenerationWrap()
    {
        CheckRowGenerationWrap(256, 4, 0, dense: false);
        CheckRowGenerationWrap(512, 2, 5, dense: true);
        Console.WriteLine("Stamped and dense L2 rows clear full generation capacity and agree with stored distances: PASS");
    }

    private static void CheckRowGenerationWrap(int size, int spacing, int cid, bool dense)
    {
        var h = new HpaStar2Level(MapGenerators.GenerateEmptyMap(size, size), size, size, spacing);
        h.Build();
        var sc = h.L2Tables[cid];
        Type engine = typeof(HpaStar2Level), buffers = engine.GetNestedType("L2RowBuffers", BindingFlags.NonPublic)!;
        int denseThreshold = (int)engine.GetField("DenseL2RowMinimumNodes", PrivateStatic)!.GetRawConstantValue()!;
        Require((sc.TotalL1Nodes >= denseThreshold) == dense, "Generation fixture must exercise the requested row kernel");
        object buffer = Activator.CreateInstance(buffers, nonPublic:true)!;
        const BindingFlags members = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance;
        buffers.GetMethod("Ensure",members)!.Invoke(buffer,new object[]{2048});
        var distStamp=(int[])buffers.GetField("DistStamp",members)!.GetValue(buffer)!;
        var heapStamp=(int[])buffers.GetField("HeapStamp",members)!.GetValue(buffer)!;
        Array.Fill(distStamp,1);Array.Fill(heapStamp,1);
        buffers.GetField("Gen",members)!.SetValue(buffer,int.MaxValue);
        object graph=engine.GetMethod("RentL2Graph",PrivateInstance)!.Invoke(h,null)!;
        try
        {
            engine.GetMethod("BuildL2LocalGraph", PrivateInstance)!.Invoke(h,
                [sc, h.L1Tables, sc.X0 >> 5, sc.Y0 >> 5, (sc.X1 - 1) >> 5, (sc.Y1 - 1) >> 5, graph]);
            var output = new int[sc.TotalL1Nodes];
            buffers.GetField("Output", members)!.SetValue(buffer, output);
            engine.GetMethod("ComputeL2Row",PrivateInstance)!.Invoke(h,new object[]{sc,graph,0,buffer,0});
            Require(distStamp.AsSpan(sc.TotalL1Nodes).IndexOfAnyExcept(0)<0 && heapStamp.AsSpan(sc.TotalL1Nodes).IndexOfAnyExcept(0)<0,
                "Generation reset retained stale stamps outside the current logical size");
            for (int i = 0; i < output.Length; i++)
                Require(output[i] == sc.ReadDistance(i * sc.K), "Row recomputed after wrapping differs from the built row");
        }
        finally { engine.GetMethod("ReturnL2Graph",PrivateInstance)!.Invoke(h,new[]{graph}); }
    }

    private static void CheckHeapPacking()
    {
        const int maxCost = (2048 * 2048 - 1) * 31;
        foreach (int f in new[] { 0, 8_388_607, 8_388_608, maxCost, int.MaxValue })
        foreach (int id in new[] { 0, 131_071, 131_072, 131_073 })
        {
            long key = QueryContext2Level.PackPriority(id, f, 4298);
            Require(key >= 0 && key >> 30 == f && (key & 0x3FFFF) == id, "L2 packed key overflow");
        }
        foreach (int f in new[] { 8_388_608, maxCost })
        {
            long key = FlatAStarEngine.PackPriority(4_194_303, f, 4094);
            Require(key >= 0 && key >> 34 == f && (key & 0x3FFFFF) == 4_194_303, "Flat packed key overflow");
        }

        var push = typeof(QueryContext2Level).GetMethod("HpPush2In", PrivateStatic)!;
        var decrease = typeof(QueryContext2Level).GetMethod("HpDecreaseKey2In", PrivateStatic)!;
        var pop = typeof(QueryContext2Level).GetMethod("HpPop2In", PrivateStatic)!;
        var heap = new long[16];
        var indices = new int[131_074];
        int count = 0;
        foreach (var (id, f, h) in new[] { (131_073, maxCost, 4094), (3, 8_388_608, 20), (4, 8_388_607, 10), (5, 8_388_608, 10) })
        {
            object[] args = { heap, indices, count, id, f, h };
            push.Invoke(null, args);
            count = (int)args[2];
        }
        object[] decArgs = { heap, indices, 131_073, maxCost - 7_000_000 };
        decrease.Invoke(null, decArgs);
        foreach (int expected in new[] { 131_073, 4, 5, 3 })
        {
            object[] args = { heap, indices, count };
            Require((int)pop.Invoke(null, args)! == expected, "L2 heap push/decrease/pop order");
            count = (int)args[2];
        }

        var flat = new FlatAStarEngine(new byte[32 * 32], 32, 32);
        var flatPush = typeof(FlatAStarEngine).GetMethod("HpPush", PrivateInstance)!;
        var flatPop = typeof(FlatAStarEngine).GetMethod("HpPop", PrivateInstance)!;
        flatPush.Invoke(flat, new object[] { 1, maxCost, 4094 });
        flatPush.Invoke(flat, new object[] { 2, 8_388_607, 0 });
        flatPush.Invoke(flat, new object[] { 3, 8_388_608, 0 });
        foreach (var (id, f) in new[] { (2, 8_388_607), (3, 8_388_608), (1, maxCost) })
        {
            object[] args = { 0 };
            Require((int)flatPop.Invoke(flat, args)! == id && (int)args[0] == f, "Flat heap order/f extraction");
        }
        Console.WriteLine("Heap packing and decrease-key: PASS");
    }

    private static void CheckCompactDistancePromotion()
    {
        const int width = 384, height = 128;
        var map = new byte[width * height];
        for (int y = 0; y < height; y += 2)
        {
            Array.Fill(map, (byte)1, y * width + 128, 128);
            if (y + 2 < height) map[(y + 1) * width + (y % 4 == 0 ? 255 : 128)] = 1;
        }
        map[126 * width + 127] = 1;
        for (int y = 4; y < height; y += 16) map[y * width + 256] = 1;

        var engine = new HpaStar2Level(map, width, height);
        engine.Build();
        var middle = engine.L2Tables[1];
        Require(middle.CompactDistances.Length != 0, "Small finite distances should use compact storage");
        var context = engine.CreateContext();
        context.UseLowerBoundHeuristic = false;
        var path = new List<int>();
        Require(context.TryFindPath(256, 4, 128, 0, path), "Expected to warm the goal insertion");
        for (int y = 0; y < height; y++)
            for (int x = 128; x < 256; x++)
                if (map[y * width + x] != 0) engine.SetCellCost(x, y, 31);

        engine.ApplyUpdates();
        Require(ReferenceEquals(middle, engine.L2Tables[1]) && middle.CompactDistances.Length == 0,
            "A layout-compatible update should promote the compact matrix in place");
        Require(middle.L2ToL1DistT.AsSpan(0, middle.K * middle.TotalL1Nodes).ContainsAnyInRange(65535, int.MaxValue - 1),
            "Promotion fixture did not exceed the compact range");
        CheckDistancesAgainstGrid(engine, 1);
        CompareRebuild(engine, "compact-to-wide update");
        var cold = engine.CreateContext();
        cold.UseLowerBoundHeuristic = false;
        var reference = new List<int>();
        Require(context.TryFindPath(256, 4, 128, 0, path) && cold.TryFindPath(256, 4, 128, 0, reference)
            && path.SequenceEqual(reference), "The cached goal insertion must be refreshed after an edit");
        Console.WriteLine("Compact L2 promotion, exact distance and warmed goal invalidation: PASS");
    }

    private static void CheckPackedAdjacencyPromotion()
    {
        const int max = L2SuperClusterTable.MaxPackedAdjWeight;
        var table = new L2SuperClusterTable
        {
            K = 2, TotalL1Nodes = 2, L2EntToFlatL1 = [0, 1],
            L2ToL1DistT = [0, 5, max, 0]
        };
        var build = typeof(HpaStar2Level).GetMethod("BuildL2Csr", PrivateStatic)!;
        build.Invoke(null, [table]);
        Require(table.PackedAdjacency.Length == 2, "Expected packed CSR at the weight limit");
        table.ReadAdjacencyEdge(0, out int target, out int weight);
        Require(target == 1 && weight == max, "Packed CSR truncated the largest compact edge");

        table.L2ToL1DistT[2]++;
        object[] args = [table, new[] { 0 }, 1, false];
        var patch = typeof(HpaStar2Level).GetMethod("TryPatchL2CsrInPlace", PrivateStatic)!;
        Require((bool)patch.Invoke(null, args)! && (bool)args[3], "Expected an in-place weight update");
        Require(table.PackedAdjacency.Length == 0, "Expected promotion beyond the compact weight limit");
        table.ReadAdjacencyEdge(0, out target, out weight);
        Require(target == 1 && weight == max + 1, "Promotion lost the updated edge weight");
        table.ReadAdjacencyEdge(1, out target, out weight);
        Require(target == 0 && weight == 5, "Promotion lost an untouched edge");
        var rebuilt = new L2SuperClusterTable
        {
            K = 2, TotalL1Nodes = 2, L2EntToFlatL1 = [0, 1], L2ToL1DistT = table.L2ToL1DistT
        };
        build.Invoke(null, [rebuilt]);
        Require(rebuilt.PackedAdjacency.Length == 0 && rebuilt.AdjacencyEqual(table), "Wide CSR rebuild differs");
        table.L2ToL1DistT[2] = max;
        Require((bool)patch.Invoke(null, args)! && (bool)args[3], "Expected a weight decrease on the wide table");
        var compact = new L2SuperClusterTable
        {
            K = 2, TotalL1Nodes = 2, L2EntToFlatL1 = [0, 1], L2ToL1DistT = table.L2ToL1DistT
        };
        build.Invoke(null, [compact]);
        Require(compact.PackedAdjacency.Length == 2 && compact.AdjacencyEqual(table) && table.AdjacencyTargetsEqual(compact),
            "Equivalent compact and wide adjacency rows should compare equal");
        Console.WriteLine("Packed CSR weight limit, promotion and wide rebuild: PASS");
    }

    private static void CheckWeightedSnake()
    {
        const int w = 384, h = 128;
        var map = new byte[w * h];
        // A single 31-cost snake within the middle supercluster, with dead-end exits on its right.
        for (int row = 0; row < 64; row++)
        {
            int y = row * 2;
            for (int x = 128; x < 256; x++) map[y * w + x] = 31;
            if (row < 63) map[(y + 1) * w + ((row & 1) == 0 ? 255 : 128)] = 31;
        }
        map[127] = map[126] = map[126 * w + 127] = map[126 * w + 126] = 31;
        for (int y = 4; y < 128; y += 16) map[y * w + 256] = 31;
        var inc = new HpaStar2Level(map, w, h, 0);
        inc.Build();
        Require(inc.L2Tables[1].K >= 8, "Snake must exercise SIMD insertion");
        CheckDistancesAgainstGrid(inc, 1);
        CheckInsertionAgainstGrid(inc, 130, 0);
        CheckQuery(inc, 130, 0, 126, 126, true);
        CheckQuery(inc, 126, 126, 130, 0, true);

        var original = inc.L2Tables[1];
        inc.SetCellCost(140, 10, 1);
        inc.ApplyUpdates();
        Require(ReferenceEquals(original, inc.L2Tables[1]), "Weight-only update should preserve L2 table");
        CompareRebuild(inc, "long distance decrease");
        CheckDistancesAgainstGrid(inc, 1);
        inc.SetCellCost(140, 10, 31);
        inc.ApplyUpdates();
        CompareRebuild(inc, "long distance increase");

        // Force layout changes, first shrinking and then recovering the original capacity.
        var distances = inc.L2Tables[1].L2ToL1DistT;
        var parents = inc.L2Tables[1].L2ToL1Parent;
        var adjacency = inc.L2Tables[1].PackedAdjacency;
        Require(adjacency.Length != 0, "Expected compact CSR despite wide L2 distances");
        for (int cycle = 0; cycle < 3; cycle++)
        {
            inc.SetCellCost(256, 4, 0);
            inc.ApplyUpdates();
            CompareRebuild(inc, $"pooled shrink {cycle}");
            inc.SetCellCost(256, 4, 31);
            inc.ApplyUpdates();
            CompareRebuild(inc, $"pooled restore {cycle}");
            Require(ReferenceEquals(distances, inc.L2Tables[1].L2ToL1DistT)
                && ReferenceEquals(parents, inc.L2Tables[1].L2ToL1Parent)
                && ReferenceEquals(adjacency, inc.L2Tables[1].PackedAdjacency), "L2 large arrays were not reused");
        }

        inc.SetCellCost(128, 63, 0);
        inc.ApplyUpdates();
        CompareRebuild(inc, "split snake");
        CheckDistancesAgainstGrid(inc, 1);
        CheckInsertionAgainstGrid(inc, 130, 0);
        CheckQuery(inc, 130, 0, 126, 126, false);
        // A goal whose supercluster has both reachable and unreachable SIMD lanes.
        CheckQuery(inc, 130, 0, 256, 116, false);
        inc.SetCellCost(128, 63, 31);
        inc.ApplyUpdates();
        CompareRebuild(inc, "reconnected snake");
        CheckQuery(inc, 130, 0, 126, 126, true);

        inc.SetRegionCost(256, 0, 257, h, 0);
        inc.ApplyUpdates();
        CompareRebuild(inc, "removed all side exits");
        Require(inc.L2Tables[1].K == 2 && inc.L2Tables[2].K == 0, "Scalar/empty-table fixture");
        // Both exits now exceed ushort.MaxValue: the old code falsely reported unreachable.
        CheckInsertionAgainstGrid(inc, 190, 62);
        CheckQuery(inc, 190, 62, 126, 126, true);
        for (int y = 4; y < h; y += 16) inc.SetCellCost(256, y, 31);
        inc.ApplyUpdates();
        CompareRebuild(inc, "restored previously empty supercluster");
        Console.WriteLine("Weighted L2 >65535, SIMD unreachable lanes, layout reuse: PASS");
    }

    private static void CheckInsertionAgainstGrid(HpaStar2Level engine, int x, int y)
    {
        int cid = engine.Cid2Of(x, y);
        var sc = engine.L2Tables[cid];
        int[] grid = GridDistances(engine.Walk, engine.W, engine.H, x, y, sc.X0, sc.Y0, sc.X1, sc.Y1);
        var insert = typeof(QueryContext2Level).GetMethod("InsertL2RobustFast", PrivateInstance)!;
        foreach (bool isStart in new[] { true, false })
        {
            var ins = new InsDataL2();
            insert.Invoke(engine.CreateContext(), new object[] { ins, cid, x, y, isStart });
            var actual = new int[sc.K];
            Array.Fill(actual, int.MaxValue);
            for (int i = 0; i < ins.ECount; i++) actual[ins.EIdx[i]] = ins.Ed[i];
            for (int e = 0; e < sc.K; e++)
            {
                int cell = sc.Gy[e] * engine.W + sc.Gx[e];
                int expected = grid[cell];
                if (!isStart && expected != int.MaxValue) expected += engine.Walk[y * engine.W + x] - engine.Walk[cell];
                Require(actual[e] == expected, $"Insertion differs from grid Dijkstra: start={isStart}, entrance={e}, expected={expected}, actual={actual[e]}");
            }
        }
    }

    private static void CheckDistancesAgainstGrid(HpaStar2Level engine, int cid)
    {
        var sc = engine.L2Tables[cid];
        bool sawLarge = false;
        for (int e = 0; e < sc.K; e++)
        {
            int[] expected = GridDistances(engine.Walk, engine.W, engine.H, sc.Gx[e], sc.Gy[e], sc.X0, sc.Y0, sc.X1, sc.Y1);
            for (int flat = 0; flat < sc.TotalL1Nodes; flat++)
            {
                int global = sc.L1NodeToGlobal[flat];
                var t = engine.L1Tables[global >> 7];
                int cell = t.Gy[global & 127] * engine.W + t.Gx[global & 127];
                int d = expected[cell];
                Require(sc.ReadDistance(flat * sc.K + e) == d, $"L2 distance differs from grid Dijkstra: row={e} flat={flat}");
                sawLarge |= d != int.MaxValue && d > 65535;
            }
            for (int edge = sc.AdjOffset[e]; edge < sc.AdjOffset[e + 1]; edge++)
            {
                sc.ReadAdjacencyEdge(edge, out int j, out int weight);
                Require(weight == expected[sc.Gy[j] * engine.W + sc.Gx[j]], "L2 edge was truncated");
            }
        }
        Require(sawLarge, "Missing long-distance regression coverage");
    }

    private static void CheckWeightedUpdates()
    {
        foreach (var (w, h) in new[] { (256, 256), (288, 160), (32, 128) })
        {
            var rng = new Random(w + h);
            byte[] map = new byte[w * h];
            for (int i = 0; i < map.Length; i++) map[i] = rng.Next(5) == 0 ? (byte)0 : (byte)rng.Next(1, 32);
            var inc = new HpaStar2Level(map, w, h, 4);
            inc.Build();
            for (int batch = 0; batch < 8; batch++)
            {
                for (int i = 0; i < 12; i++) inc.SetCellCost(rng.Next(w), rng.Next(h), (byte)rng.Next(32));
                if (batch % 2 == 0)
                {
                    int x = rng.Next(w - 8), y = rng.Next(h - 8);
                    inc.SetRegionCost(x, y, x + 8, y + 8, (byte)rng.Next(32));
                }
                inc.ApplyUpdates();
                CompareRebuild(inc, $"weighted {w}x{h} batch {batch}", 4);
                for (int q = 0; q < 12; q++) CheckQuery(inc, rng.Next(w), rng.Next(h), rng.Next(w), rng.Next(h));
            }
        }
        Console.WriteLine("Mixed 0..31 weights, rectangles, incremental/full rebuild: PASS");
    }

    private static void CheckLongGlobalPath()
    {
        // Unique global snake with cost > the former signed 23-bit f limit.
        const int size = 768;
        var map = new byte[size * size];
        for (int row = 0; row < size / 2; row++)
        {
            int y = row * 2;
            Array.Fill(map, (byte)31, y * size, size);
            if (row + 1 < size / 2) map[(y + 1) * size + ((row & 1) == 0 ? size - 1 : 0)] = 31;
        }
        var engine = new HpaStar2Level(map, size, size, 0);
        engine.Build();
        CheckQuery(engine, 0, 0, 0, size - 2, true);
        Console.WriteLine("Global weighted path > 8,388,607: PASS");
    }

    private static void CompareRebuild(HpaStar2Level inc, string tag, int entranceSpacing = 0)
    {
        var rebuilt = new HpaStar2Level(inc.Walk, inc.W, inc.H, entranceSpacing);
        rebuilt.Build();
        DifferentialUpdateTest.CompareAll(inc, rebuilt, tag);
    }

    private static void CheckQuery(HpaStar2Level engine, int sx, int sy, int gx, int gy, bool? reachable = null)
    {
        int expected = GridDistances(engine.Walk, engine.W, engine.H, sx, sy, 0, 0, engine.W, engine.H)[gy * engine.W + gx];
        bool foundExpected = expected != int.MaxValue;
        if (reachable.HasValue) Require(foundExpected == reachable.Value, "Invalid query fixture");
        var ctx = engine.CreateContext();
        var path = new List<int>();
        Require(ctx.TryFindPath(sx, sy, gx, gy, path) == foundExpected, "HPA reachability differs from grid Dijkstra");
        Require(ctx.FallbackCount == 0, "Unexpected HPA fallback");
        if (foundExpected)
        {
            Require(path.Count > 0 && path[0] == sy * engine.W + sx && path[^1] == gy * engine.W + gx, "Path endpoints");
            int cost = 0;
            for (int i = 1; i < path.Count; i++)
            {
                int a = path[i - 1], b = path[i];
                Require(engine.Walk[b] != 0 && Math.Abs(a % engine.W - b % engine.W) + Math.Abs(a / engine.W - b / engine.W) == 1, "Invalid path step");
                cost += engine.Walk[b];
            }
            Require(cost >= expected, "Returned path is cheaper than Dijkstra");
            if (reachable == true) Require(cost == expected, "Unique snake path cost differs from Dijkstra");
        }
        var flatPath = new List<int>();
        Require(new FlatAStarEngine(engine.Walk, engine.W, engine.H).TryFindPath(sx, sy, gx, gy, flatPath) == foundExpected, "Flat reachability differs from Dijkstra");
        if (foundExpected) Require(flatPath.Skip(1).Sum(cell => (int)engine.Walk[cell]) == expected, "Flat path is not optimal");
    }

    private static int[] GridDistances(byte[] map, int w, int h, int sx, int sy, int x0, int y0, int x1, int y1)
    {
        var d = new int[w * h];
        Array.Fill(d, int.MaxValue);
        int source = sy * w + sx;
        if (map[source] == 0) return d;
        d[source] = 0;
        var queue = new PriorityQueue<int, int>();
        queue.Enqueue(source, 0);
        while (queue.TryDequeue(out int u, out int du))
        {
            if (d[u] != du) continue;
            int x = u % w, y = u / w;
            Step(x + 1, y); Step(x - 1, y); Step(x, y + 1); Step(x, y - 1);
            void Step(int nx, int ny)
            {
                if (nx < x0 || nx >= x1 || ny < y0 || ny >= y1) return;
                int v = ny * w + nx;
                if (map[v] == 0 || du + map[v] >= d[v]) return;
                d[v] = du + map[v];
                queue.Enqueue(v, d[v]);
            }
        }
        return d;
    }
}

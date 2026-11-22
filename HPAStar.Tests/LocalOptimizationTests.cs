namespace HPAStar;

internal static class LocalOptimizationTests
{
    internal static void Run()
    {
        CheckSmallEntranceDistances();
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
                if (h.HasUnitCostCells) throw new Exception("Unexpected unit cells");
                var ctx = h.CreateContext(); var path = new List<int>();
                foreach (var q in BenchmarkScenario.CreateQueries(map, size, 100))
                    ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
                if (ctx.TicksSmooth != 0) throw new Exception("Unit-free smoothing was executed");
                int cell = Array.FindIndex(map, c => c != 0); byte old = map[cell];
                h.SetCellCost(cell % size, cell / size, 1); h.ApplyUpdates();
                if (!h.HasUnitCostCells) throw new Exception("First unit cell not recorded");
                h.SetCellCost(cell % size, cell / size, old); h.ApplyUpdates();
                if (h.HasUnitCostCells) throw new Exception("Last unit cell not removed");
            }
            var blocked = new HpaStar2Level(new byte[32 * 32], 32, 32); blocked.Build();
            if (blocked.HasUnitCostCells) throw new Exception("Blocked map has unit cells");
        } finally { QueryContext2Level.KeepRawForTest = previousRaw; QueryContext2Level.PerfTicks = previousTicks; }
        Console.WriteLine($"LOCAL OPTIMIZATION PASS: {checks} row decisions; 200 paths checked against legacy smoothing; unit-cell transitions; SIMD={System.Runtime.Intrinsics.Vector256.IsHardwareAccelerated}");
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

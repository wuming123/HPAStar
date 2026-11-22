using System.Reflection;

namespace HPAStar;

internal static class HeuristicTests
{
    private static void Require(bool ok, string message)
    {
        if (!ok) throw new InvalidOperationException(message);
    }

    public static void Run()
    {
        CheckBoundaryDeduplication();
        CheckSparsificationWidths();
        CheckMaximumAuxiliaryIndex();
        CheckFlowQueues();
        CheckNetUpdates();
        int oldPercent = QueryContext2Level.HeuristicWeightPercent;
        int oldShift = HpaStar2Level.LowerBoundGroupShift;
        try
        {
            QueryContext2Level.HeuristicWeightPercent = 100;
            HpaStar2Level.LowerBoundGroupShift = 2;
            CheckGuideProjection();
            foreach (int shift in new[] { 4, 3, 2 })
            {
                HpaStar2Level.LowerBoundGroupShift = shift;
                CheckDynamicGraph();
            }
        }
        finally
        {
            QueryContext2Level.HeuristicWeightPercent = oldPercent;
            HpaStar2Level.LowerBoundGroupShift = oldShift;
        }
        Console.WriteLine("HEURISTIC TESTS PASS");
    }

    private static void CheckBoundaryDeduplication()
    {
        var scratch = new L2LowerBoundGraph.EdgeBlock(3)
        {
            Target = [3, 9, 3, 3, 7, 9, 3, 8, 3],
            Weight = [5, 4, 2, 2, 7, 4, 6, 1, 8]
        };
        scratch.Offset[1] = scratch.Offset[2] = 6;
        scratch.Offset[3] = 9;
        var compact = new L2LowerBoundGraph.EdgeBlock(3);
        L2LowerBoundGraph.CopyUniqueBoundaryRows(scratch, compact);
        Require(compact.Offset.AsSpan().SequenceEqual(new[] { 0, 3, 3, 5 }), "Boundary CSR offsets");
        Require(compact.Target.AsSpan().SequenceEqual(new ushort[] { 9, 3, 7, 3, 8 }), "Boundary minimum edge order");
        Require(compact.Weight.AsSpan().SequenceEqual(new[] { 4, 2, 7, 6, 1 }), "Boundary directed minimum costs");
        Console.WriteLine("Boundary deduplication retains each row's first minimum edge order: PASS");
    }

    private static void CheckSparsificationWidths()
    {
        var rng = new Random(7481);
        for (int shift = 2; shift <= 5; shift++)
        {
            var graph = new L2LowerBoundGraph(1, shift);
            int groups = graph.GroupMask + 1;
            foreach (bool sparse in new[] { false, true })
                foreach (bool allowWide in new[] { false, true })
                {
                    int[] active = Enumerable.Range(0, groups).Where(i => !sparse || (i & 1) == 0).ToArray();
                    var matrix = new int[groups * groups];
                    Array.Fill(matrix, int.MaxValue);
                    foreach (int a in active)
                        foreach (int b in active)
                            if (a != b && rng.Next(3) == 0)
                                matrix[a * groups + b] = rng.Next(1, allowWide ? 150_000 : 65_535);

                    // Isolate these rows to exercise equality, saturation and the sentinel.
                    foreach (int a in active.AsSpan(0, 8))
                        for (int b = 0; b < groups; b++)
                        {
                            matrix[a * groups + b] = int.MaxValue;
                            matrix[b * groups + a] = int.MaxValue;
                        }
                    void Edge(int a, int b, int w) => matrix[active[a] * groups + active[b]] = w;
                    Edge(0, 1, 32_767);
                    Edge(1, 2, 32_767);
                    Edge(0, 2, 65_534);
                    Edge(3, 4, 32_768);
                    Edge(4, 5, 32_767);
                    Edge(3, 5, 65_534);
                    Edge(6, 7, allowWide ? 65_535 : 65_534);

                    var expected = (int[])matrix.Clone();
                    foreach (int a in active)
                        foreach (int b in active)
                        {
                            int direct = matrix[a * groups + b];
                            if (direct == int.MaxValue) continue;
                            foreach (int k in active)
                                if ((long)matrix[a * groups + k] + matrix[k * groups + b] <= direct)
                                {
                                    expected[a * groups + b] = int.MaxValue;
                                    break;
                                }
                        }
                    graph.Sparsify(matrix, active);
                    Require(matrix.AsSpan().SequenceEqual(expected), $"Sparsify width/reference mismatch, {shift}, {allowWide}, {sparse}");
                }
        }
        Console.WriteLine("Sparsification matches the wide reference at equality, saturation, missing edges and wide costs: PASS");
    }

    private static void CheckGuideProjection()
    {
        const int size = 384;
        var map = BenchmarkScenario.CreateMap(MapKind.RandomObstacles, WeightMode.Mixed1To31, size);
        var engine = new HpaStar2Level(map, size, size, 2);
        engine.Build();
        var guide = engine.GetLowerBoundGraph().Guide!;
        var direct = new L2LowerBoundGraph(engine.Nc2, 3, forward: true);

        void Compare()
        {
            direct.Ensure(engine);
            Require(guide.NodeGroup.AsSpan().SequenceEqual(direct.NodeGroup), "Projected guide maps entrances differently");
            for (int cid = 0; cid < engine.Nc2; cid++)
            {
                int groupBase = cid << direct.GroupBits;
                CompareEdges(guide.Blocks[cid].Internal, direct.Blocks[cid].Internal, groupBase);
                CompareEdges(guide.Blocks[cid].Boundary, direct.Blocks[cid].Boundary, groupBase);
            }
        }

        Compare();
        engine.SetRegionCost(120, 120, 136, 136, 0);
        engine.ApplyUpdates();
        for (int cid = 0; cid < engine.Nc2; cid++) direct.Invalidate(cid);
        Compare();
        Console.WriteLine("Projected guide matches direct projection before and after a topology update: PASS");
    }

    private static void CompareEdges(L2LowerBoundGraph.EdgeBlock a, L2LowerBoundGraph.EdgeBlock b, int groupBase)
    {
        Require(a.Offset.AsSpan().SequenceEqual(b.Offset), "Projected guide row offsets differ");
        for (int edge = 0; edge < a.Offset[^1]; edge++)
        {
            a.ReadEdge(edge, groupBase, out int target, out int weight);
            b.ReadEdge(edge, groupBase, out int referenceTarget, out int referenceWeight);
            Require(target == referenceTarget && weight == referenceWeight, "Projected guide edge differs");
        }
    }

    private static void CheckMaximumAuxiliaryIndex()
    {
        var graph = new L2LowerBoundGraph(256, 2);
        const int physicalBase = 255 * 512;
        graph.NodeGroup[physicalBase] = 32767;
        graph.NodeGroup[physicalBase + 1] = 32766;
        graph.NodeGroup[physicalBase + 2] = 32765;
        var block = graph.Blocks[255].Internal;
        block.Offset[126] = 2; block.Offset[127] = block.Offset[128] = 3;
        block.Target = [32767, 32766, 32767]; block.Weight = [1, 2, 1];
        var goal = new InsDataL2 { Cid = 255, ECount = 3 };
        goal.EIdx[0] = 0; goal.Ed[0] = 200000;
        goal.EIdx[1] = 1; goal.Ed[1] = 210000;
        goal.EIdx[2] = 2; goal.Ed[2] = 70000;
        var search = new L2LowerBoundSearch(graph.NodeCount);
        search.Prepare(graph, goal, 0, 0);
        Require(search.Bound(32767) == 70001 && search.Bound(32766) == 70002 && search.Bound(32765) == 70000,
            "Maximum group id or high-cost decrease-key failed");
        block.PackedInternal = [
            (1u << L2LowerBoundGraph.EdgeBlock.InternalTargetBits) | 127u,
            (2u << L2LowerBoundGraph.EdgeBlock.InternalTargetBits) | 126u,
            (1u << L2LowerBoundGraph.EdgeBlock.InternalTargetBits) | 127u
        ];
        block.Target = [];
        block.Weight = [];
        // Request group 127 in the last supercluster; exercise the upper mask bit.
        var start = new InsDataL2 { Cid = 255, ECount = 1 };
        graph.Guide!.NodeGroup[physicalBase] = graph.Guide.NodeGroup[physicalBase + 1] = 16383;
        graph.Guide.NodeGroup[physicalBase + 2] = 16382;
        typeof(L2LowerBoundSearch).GetField("_generation", BindingFlags.NonPublic | BindingFlags.Instance)!.SetValue(search, int.MaxValue);
        search.Prepare(graph, goal, 1, 0, start);
        Require(search.Bound(32767) == 70001, "High request-mask bit or generation wrap failed");
        search.Prepare(graph, goal, 1, 0);
        Require(search.Bound(32766) == 70002, "Resumed high-index auxiliary search failed");
        Console.WriteLine("Auxiliary id 32767, costs >65535, request bit 127 and generation wrap: PASS");
    }

    private static void CheckFlowQueues()
    {
        bool old = HpaStar2Level.UseDialFlow;
        try
        {
            foreach (int seed in new[] { 42, 712, 1928 })
            {
                var random = new Random(seed);
                var map = MapGenerators.GenerateRandomObstacleMap(256, 256, 0.2, seed);
                for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)random.Next(1, 32);
                HpaStar2Level.UseDialFlow = false;
                var heap = new HpaStar2Level(map, 256, 256, 2);
                heap.Build();
                HpaStar2Level.UseDialFlow = true;
                var dial = new HpaStar2Level(map, 256, 256, 2);
                dial.Build();
                DifferentialUpdateTest.CompareAll(heap, dial, $"Dial/heap seed {seed}", compareParents: true);
                DifferentialUpdateTest.CrossCheckEngineFlow(dial, map, 256, $"Dial/reference {seed}");
            }
        }
        finally { HpaStar2Level.UseDialFlow = old; }
        Console.WriteLine("Dial vs heap: all distances, directions, parents and tables identical");
    }

    private static void CheckNetUpdates()
    {
        var map = Enumerable.Repeat((byte)7, 256 * 256).ToArray();
        var h = new HpaStar2Level(map, 256, 256, 2);
        h.Build();
        Require(h.MinimumCost == 7 && h.MaximumCost == 7, "Initial histogram");
        int version = h.MapVersion;
        long revision = h.NavigationRevision;
        h.SetCellCost(127, 127, 0);
        h.SetCellCost(127, 127, 31);
        h.SetCellCost(127, 127, 7);
        h.SetRegionCost(60, 60, 140, 140, 3);
        h.SetRegionCost(60, 60, 140, 140, 7);
        Require(h.ApplyUpdates() == (0, 0, 0), "Reverted batch must do no rebuilding");
        Require(h.MapVersion == version && h.NavigationRevision == revision, "Net-noop changed version");
        Require(h.MinimumCost == 7 && h.MaximumCost == 7, "Reverted histogram");
        h.SetCellCost(5, 5, 31);
        h.ApplyUpdates();
        Require(!h.IsLowerBoundUseful, "One expensive outlier must keep the inexpensive heuristic");
        h.SetCellCost(4, 4, 1);
        h.SetCellCost(5, 5, 31);
        h.ApplyUpdates();
        Require(h.MinimumCost == 1 && h.MaximumCost == 31, "Expanded histogram");
        Require(h.IsLowerBoundUseful, "Weak global minimum should enable the lower-bound workload gate");
        h.SetCellCost(4, 4, 7);
        h.SetCellCost(5, 5, 7);
        h.ApplyUpdates();
        Require(h.MinimumCost == 7 && h.MaximumCost == 7, "Removed last min/max");
        var rebuilt = new HpaStar2Level(map, 256, 256, 2);
        rebuilt.Build();
        DifferentialUpdateTest.CompareAll(h, rebuilt, "Batch final values");
        Console.WriteLine("Net batches and minimum/maximum cost histogram: PASS");
    }

    private static void CheckDynamicGraph()
    {
        const int w = 288, height = 160;
        var map = MapGenerators.GenerateRandomObstacleMap(w, height, 0.20, 42);
        var rng = new Random(1928);
        for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)rng.Next(1, 32);
        for (int y = 0; y < height; y++) map[y * w + 1] = 3;
        for (int x = 0; x < w; x++) map[(height - 2) * w + x] = 3;
        var h = new HpaStar2Level(map, w, height, 2);
        h.Build();
        var on = h.CreateContext();
        on.UseLowerBoundHeuristic = true;
        var off = h.CreateContext();
        off.UseLowerBoundHeuristic = false;
        var a = new List<int>();
        var b = new List<int>();
        for (int batch = 0; batch < 8; batch++)
        {
            if (batch > 0)
            {
                for (int i = 0; i < 20; i++) h.SetCellCost(rng.Next(w), rng.Next(height), (byte)rng.Next(32));
                h.SetCellCost(127, 100, (byte)(batch % 2 == 0 ? 1 : 31));
                h.SetRegionCost(128, 40, 130, 48, (byte)(batch % 2 == 0 ? 0 : 5));
                h.ApplyUpdates();
            }
            for (int q = 0; q < 20; q++)
            {
                int sx = rng.Next(w), sy = rng.Next(height), gx = rng.Next(w), gy = rng.Next(height);
                bool fa = on.TryFindPath(sx, sy, gx, gy, a);
                bool fb = off.TryFindPath(sx, sy, gx, gy, b);
                Require(fa == fb, "Lower-bound reachability");
                if (fa) Require(Cost(map, w, a) == Cost(map, w, b), "100% lower-bound changed abstract optimum");
            }
            on.TryFindPath(1, 1, w - 2, height - 2, a);
            CheckBounds(h, w - 2, height - 2);
            int computed = on.LowerBoundComputations;
            on.TryFindPath(1, 2, w - 2, height - 2, a);
            Require(on.LowerBoundComputations == computed, "Same destination did not reuse distances");
            var rebuilt = new HpaStar2Level(map, w, height, 2);
            rebuilt.Build();
            DifferentialUpdateTest.CompareAll(h, rebuilt, $"Aux dynamic {batch}");
        }
        int before = on.LowerBoundComputations;
        h.EnableLowerBoundHeuristic = false;
        h.SetCellCost(127, 100, 1);
        h.ApplyUpdates();
        on.TryFindPath(1, 1, w - 2, height - 2, a);
        Require(on.LowerBoundComputations == before, "Disabled engine still used auxiliary distances");
        h.EnableLowerBoundHeuristic = true;
        on.TryFindPath(1, 1, w - 2, height - 2, a);
        Require(on.LowerBoundComputations == before + 1, "Re-enabled cache was not refreshed");
        CheckBounds(h, w - 2, height - 2);
        before = on.LowerBoundComputations;
        h.Build();
        on.TryFindPath(1, 1, w - 2, height - 2, a);
        Require(on.LowerBoundComputations == before + 1, "Build did not invalidate destination cache");
        h.SetRegionCost(128, 0, 129, height, 0);
        h.ApplyUpdates();
        Require(!on.TryFindPath(1, 1, w - 2, height - 2, a), "Partitioned map reported reachable");
        h.SetCellCost(128, height - 2, 3);
        h.ApplyUpdates();
        Require(on.TryFindPath(1, 1, w - 2, height - 2, a), "New passage not found");
        CheckBounds(h, w - 2, height - 2);
        Require(on.FallbackCount == 0 && off.FallbackCount == 0, "Unexpected fallback");
        Console.WriteLine($"Auxiliary groups {1 << HpaStar2Level.LowerBoundGroupShift}: consistency, cache, rebuild, split/reconnect PASS");
    }

    private static void CheckBounds(HpaStar2Level h, int gx, int gy)
    {
        var insert = typeof(QueryContext2Level).GetMethod("InsertL2RobustFast", BindingFlags.NonPublic | BindingFlags.Instance)!;
        var goal = new InsDataL2();
        insert.Invoke(h.CreateContext(), new object[] { goal, h.Cid2Of(gx, gy), gx, gy, false });
        var graph = h.GetLowerBoundGraph();
        var search = new L2LowerBoundSearch(graph.NodeCount);
        var start = new InsDataL2();
        insert.Invoke(h.CreateContext(), new object[] { start, h.Cid2Of(1, 1), 1, 1, true });
        search.Prepare(graph, goal, gy * h.W + gx, h.NavigationRevision, start);
        var stampField = typeof(L2LowerBoundSearch).GetField("_blockStamp", BindingFlags.NonPublic | BindingFlags.Instance)!;
        var stampsBefore = ((int[])stampField.GetValue(search)!).ToArray();
        var potentialMethod = typeof(L2LowerBoundSearch).GetMethod("Potential", BindingFlags.NonPublic | BindingFlags.Instance)!;
        var potentialBefore = Enumerable.Range(0, graph.NodeCount).Select(i => (int)potentialMethod.Invoke(search, new object[] { i })!).ToArray();
        // Independent full reverse Dijkstra checks the partially settled, potential-
        // guided radix search against exact distances on the auxiliary graph itself.
        var exact = Enumerable.Repeat(int.MaxValue, graph.NodeCount).ToArray();
        var queue = new PriorityQueue<int, int>();
        void Seed(int node, int distance)
        {
            if (distance >= exact[node]) return;
            exact[node] = distance; queue.Enqueue(node, distance);
        }
        for (int i = 0; i < goal.ECount; i++)
            Seed(graph.NodeGroup[goal.Cid * 512 + goal.EIdx[i]], goal.Ed[i]);
        while (queue.TryDequeue(out int u, out int du))
        {
            if (du != exact[u]) continue;
            var cluster = graph.Blocks[u >> graph.GroupBits];
            int local = u & graph.GroupMask;
            foreach (var block in new[] { cluster.Internal, cluster.Boundary })
            for (int e = block.Offset[local]; e < block.Offset[local + 1]; e++)
            {
                block.ReadEdge(e, u - local, out int target, out int weight);
                Seed(target, du + weight);
            }
        }
        for (int u = 0; u < graph.NodeCount; u++)
        {
            Require(search.Bound(u) <= exact[u], "Auxiliary bound exceeds exact reverse distance");
            var cluster = graph.Blocks[u >> graph.GroupBits];
            int local = u & graph.GroupMask;
            foreach (var block in new[] { cluster.Internal, cluster.Boundary })
            for (int e = block.Offset[local]; e < block.Offset[local + 1]; e++)
            {
                block.ReadEdge(e, u - local, out int target, out int weight);
                Require((long)search.Bound(target) <= (long)weight + search.Bound(u),
                    "Inconsistent auxiliary radix frontier");
            }
        }
        Require(stampsBefore.SequenceEqual((int[])stampField.GetValue(search)!), "Bound initialized untouched blocks");
        search.Prepare(graph, goal, gy * h.W + gx, h.NavigationRevision);
        for (int i = 0; i < graph.NodeCount; i++)
            Require(potentialBefore[i] == (int)potentialMethod.Invoke(search, new object[] { i })!, "Potential changed during resumed search");
        for (int u = 0; u < graph.NodeCount; u++)
            Require(search.Bound(u) == exact[u], "Completed radix search differs from independent Dijkstra");
        // Reusing generation 1 must not expose stale data, including in the guide.
        void ForceWrap(L2LowerBoundSearch instance) {
            var flags = BindingFlags.NonPublic | BindingFlags.Instance;
            typeof(L2LowerBoundSearch).GetField("_generation", flags)!.SetValue(instance, int.MaxValue);
            Array.Fill((int[])stampField.GetValue(instance)!, 1);
            Array.Fill((int[])typeof(L2LowerBoundSearch).GetField("_potentialStamp", flags)!.GetValue(instance)!, 1);
            Array.Fill((int[])typeof(L2LowerBoundSearch).GetField("_potentialCache", flags)!.GetValue(instance)!, int.MaxValue);
            Array.Fill(instance.Distance, 0);
            Array.Fill((sbyte[])typeof(L2LowerBoundSearch).GetField("_bucket", flags)!.GetValue(instance)!, (sbyte)-2);
            if (typeof(L2LowerBoundSearch).GetField("_guideSearch", flags)!.GetValue(instance) is L2LowerBoundSearch guide) ForceWrap(guide);
        }
        ForceWrap(search);
        search.Prepare(graph, goal, gy * h.W + gx, h.NavigationRevision + 1, start);
        int cap = (int)typeof(L2LowerBoundSearch).GetField("_potentialCap", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(search)!;
        for (int i = 0; i < graph.NodeCount; i++)
            Require((int)potentialMethod.Invoke(search, new object[] { i })! <= cap, "Stale potential cache after wrap");
        search.Prepare(graph, goal, gy * h.W + gx, h.NavigationRevision + 1);
        for (int u = 0; u < graph.NodeCount; u++)
            Require(search.Bound(u) == exact[u], "Stamp generation wrap corrupted distances");
        int Bound(int node) => search.Bound(graph.NodeGroup[node]);
        void CheckEdge(int u, int v, int cost)
        {
            int hv = Bound(v);
            if (hv == int.MaxValue) return;
            Require(Bound(u) != int.MaxValue && (long)Bound(u) <= (long)cost + hv, "Inconsistent directed lower bound");
        }
        for (int cid = 0; cid < h.Nc2; cid++)
        {
            var sc = h.L2Tables[cid];
            for (int i = 0; i < sc.K; i++)
            {
                int u = cid * 512 + i;
                for (int edge = sc.AdjOffset[i]; edge < sc.AdjOffset[i + 1]; edge++)
                {
                    sc.ReadAdjacencyEdge(edge, out int target, out int weight);
                    CheckEdge(u, cid * 512 + target, weight);
                }
                long partners = h.BoundaryPartner[u];
                foreach (int v in new[] { (int)partners, (int)(partners >> 32) })
                {
                    if (v < 0) continue;
                    int pos = h.FlatPos2[v];
                    CheckEdge(u, v, h.Walk[(pos & 0xFFFF) * h.W + (pos >> 16)]);
                }
            }
        }
        for (int i = 0; i < goal.ECount; i++)
            Require(Bound(goal.Cid * 512 + goal.EIdx[i]) <= goal.Ed[i], "Goal seed overestimated");
    }

    private static long Cost(byte[] map, int width, List<int> path)
    {
        long cost = 0;
        for (int i = 1; i < path.Count; i++)
        {
            int a = path[i - 1], b = path[i];
            Require(map[b] != 0 && Math.Abs(a % width - b % width) + Math.Abs(a / width - b / width) == 1, "Invalid step");
            cost += map[b];
        }
        return cost;
    }
}

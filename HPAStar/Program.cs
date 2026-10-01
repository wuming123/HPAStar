using System.Diagnostics;
using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Configs;
using BenchmarkDotNet.Order;
using BenchmarkDotNet.Running;

namespace HPAStar;


public enum MapKind {
    Empty,
    RandomObstacles,
    Maze
}


public static class MapGenerators {
    public static byte[] GenerateEmptyMap(int w, int h) {
        byte[] map = new byte[w * h];
        Array.Fill(map, (byte)1);
        return map;
    }

    public static byte[] GenerateRandomObstacleMap(int w, int h, double obstacleDensity = 0.20, int seed = 42) {
        byte[] map = new byte[w * h];
        var rng = new Random(seed);
        for (int i = 0; i < map.Length; i++) {
            map[i] = (byte)(rng.NextDouble() >= obstacleDensity ? 1 : 0);
        }

        return map;
    }

    public static byte[] GenerateBraidMaze(int w, int h, double loopProbability = 0.20, int seed = 42) {
        byte[] map = new byte[w * h];
        var rng = new Random(seed);
        int[] stack = new int[(w / 2) * (h / 2) + 10];
        int top = 0;

        map[1 * w + 1] = 1;
        stack[top++] = (1 << 16) | 1;

        int[] dirs = { 0, 1, 2, 3 };
        int[] dx = { 0, 2, 0, -2 };
        int[] dy = { -2, 0, 2, 0 };

        while (top > 0) {
            int cur = stack[top - 1];
            int cx = cur >> 16, cy = cur & 0xFFFF;

            for (int i = 0; i < 4; i++) {
                int r = rng.Next(i, 4);
                (dirs[i], dirs[r]) = (dirs[r], dirs[i]);
            }

            bool moved = false;
            for (int i = 0; i < 4; i++) {
                int d = dirs[i];
                int nx = cx + dx[d], ny = cy + dy[d];

                if (nx > 0 && nx < w - 1 && ny > 0 && ny < h - 1 && map[ny * w + nx] == 0) {
                    map[(cy + dy[d] / 2) * w + (cx + dx[d] / 2)] = 1;
                    map[ny * w + nx] = 1;
                    stack[top++] = (nx << 16) | ny;
                    moved = true;
                    break;
                }
            }

            if (!moved) top--;
        }

        for (int y = 1; y < h - 1; y += 2) {
            for (int x = 1; x < w - 1; x += 2) {
                if (map[y * w + x] == 1 && rng.NextDouble() < loopProbability) {
                    int d = rng.Next(4);
                    int nx = x + dx[d] / 2, ny = y + dy[d] / 2;
                    if (nx > 0 && nx < w - 1 && ny > 0 && ny < h - 1)
                        map[ny * w + nx] = 1;
                }
            }
        }

        return map;
    }
}

[MemoryDiagnoser]
[Orderer(SummaryOrderPolicy.FastestToSlowest)]
[RankColumn]
public class PathfindingBenchmark {
    private const int QueryBatchSize = 100;
    private const int MasterSeed = 42;

    [Params(256, 512, 1024, 2048)] public int Size { get; set; }

    [Params(MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze)]
    public MapKind MapType { get; set; }

    private byte[] _map = Array.Empty<byte>();
    private (int sx, int sy, int gx, int gy)[] _queries = Array.Empty<(int, int, int, int)>();

    private FlatAStarEngine _flatEngine = null!;
    private HpaStar2Level _hpa = null!;
    private QueryContext2Level _hpaContext = null!;
    private readonly List<int> _reusablePathBuffer = new(65536);

    [GlobalSetup]
    public void Setup() {
        int w = Size, h = Size;

        _map = MapType switch {
            MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h),
            MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, obstacleDensity: 0.20,
                seed: MasterSeed),
            MapKind.Maze => MapGenerators.GenerateBraidMaze(w, h, loopProbability: 0.20, seed: MasterSeed),
            _ => throw new ArgumentOutOfRangeException()
        };

        _flatEngine = new FlatAStarEngine(_map, w, h);
        _hpa = new HpaStar2Level(_map, w, h,2);
        _hpa.Build();
        _hpaContext = _hpa.CreateContext();

        var rng = new Random(MasterSeed + 1000);
        _queries = new (int, int, int, int)[QueryBatchSize];
        for (int i = 0; i < QueryBatchSize; i++) {
            int sx, sy, gx, gy;
            do {
                sx = rng.Next(w);
                sy = rng.Next(h);
            } while (_map[sy * w + sx] == 0);

            do {
                gx = rng.Next(w);
                gy = rng.Next(h);
            } while (_map[gy * w + gx] == 0);

            _queries[i] = (sx, sy, gx, gy);
        }
    }

    [Benchmark(Baseline = true, Description = "Global Flat A* (Baseline)")]
    public int RunFlatAStarBatch() {
        int totalNodes = 0;
        for (int i = 0; i < _queries.Length; i++) {
            var q = _queries[i];
            if (_flatEngine.TryFindPath(q.sx, q.sy, q.gx, q.gy, _reusablePathBuffer)) {
                totalNodes += _reusablePathBuffer.Count;
            }
        }

        return totalNodes;
    }

    [Benchmark(Description = "2-Level HPA* (Hierarchical)")]
    public int RunHpa2LevelBatch() {
        int totalNodes = 0;
        for (int i = 0; i < _queries.Length; i++) {
            var q = _queries[i];
            if (_hpaContext.TryFindPath(q.sx, q.sy, q.gx, q.gy, _reusablePathBuffer)) {
                totalNodes += _reusablePathBuffer.Count;
            }
        }

        return totalNodes;
    }
}

[MemoryDiagnoser]
[Orderer(SummaryOrderPolicy.FastestToSlowest)]
[ShortRunJob]
public class BuildBenchmark {
    [Params(256, 512, 1024, 2048)] public int Size { get; set; }

    [Params(MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze)]
    public MapKind MapType { get; set; }

    private byte[] _map = Array.Empty<byte>();

    [GlobalSetup]
    public void Setup() {
        int w = Size, h = Size;
        _map = MapType switch {
            MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h),
            MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, obstacleDensity: 0.20, seed: 42),
            MapKind.Maze => MapGenerators.GenerateBraidMaze(w, h, loopProbability: 0.20, seed: 42),
            _ => throw new ArgumentOutOfRangeException()
        };
    }

    [Benchmark(Description = "HPA* 2-Level Build")]
    public HpaStar2Level BuildHpa() {
        var hpa = new HpaStar2Level(_map, Size, Size, 4);
        hpa.Build();
        return hpa;
    }
}

/// <summary>
/// 增量更新差分测试：随机翻转格子 → ApplyUpdates，与"同地图全量 Build"逐字节对比全部表
/// （强证明 增量==重算），再在更新后地图上与扁平 A* 比可达性并逐格校验路径合法性。
/// 运行：dotnet run -c Release -- updatetest
/// </summary>
public static class DifferentialUpdateTest {
    private static int _errors;

    public static void Run() {
        int[] sizes = { 256, 512, 1024 };
        foreach (int size in sizes)
        foreach (MapKind kind in new[] { MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze }) {
            string tag = $"{kind} {size}";
            byte[] map = GenMap(kind, size);
            var inc = new HpaStar2Level(map, size, size,4);
            inc.Build();
            var rng = new Random(1234 + size);

            // 第一阶段：批量随机翻转 + 逐批与全量重建对比
            int batches = size >= 1024 ? 12 : 20;
            long totL1 = 0, totChanged = 0, totL2 = 0;
            for (int b = 0; b < batches; b++) {
                int n = rng.Next(1, 51);
                for (int i = 0; i < n; i++)
                    inc.SetCell(rng.Next(size), rng.Next(size), rng.Next(2) == 1);
                // 20% 的批次改用区域修改，覆盖 SetRegion 路径
                if (rng.Next(5) == 0) {
                    int rx = rng.Next(size), ry = rng.Next(size);
                    inc.SetRegion(rx, ry, Math.Min(size, rx + 1 + rng.Next(40)), Math.Min(size, ry + 1 + rng.Next(40)),
                        rng.Next(2) == 1);
                }

                var (l1, changed, l2) = inc.ApplyUpdates();
                totL1 += l1;
                totChanged += changed;
                totL2 += l2;

                var refHpa = new HpaStar2Level(map, size, size,4);
                refHpa.Build();
                CompareAll(inc, refHpa, $"{tag} batch{b}");
            }

            Console.WriteLine(
                $"[{tag}] 结构对比完成：{batches} 批, 平均重建L1 {totL1 / (double)batches:F1} 簇/批 " +
                $"(其中结构变化 {totChanged / (double)batches:F1}), 重建L2 {totL2 / (double)batches:F1} 超簇/批");

            // 第二阶段：更新后地图上的查询正确性（可达性以扁平 A* 为准，路径逐格校验）
            var flat = new FlatAStarEngine(map, size, size);
            var ctx = inc.CreateContext();
            var pathA = new List<int>();
            var pathB = new List<int>();
            const int queryCount = 2000;
            for (int i = 0; i < queryCount; i++) {
                int sx = rng.Next(size), sy = rng.Next(size), gx = rng.Next(size), gy = rng.Next(size);
                bool fFlat = flat.TryFindPath(sx, sy, gx, gy, pathA);
                bool fHpa = ctx.TryFindPath(sx, sy, gx, gy, pathB);
                if (fFlat != fHpa) {
                    Fail($"{tag} query{i} 可达性分歧: flat={fFlat} hpa={fHpa} ({sx},{sy})->({gx},{gy})");
                    continue;
                }

                if (fHpa) ValidatePath(map, size, sx, sy, gx, gy, pathB, $"{tag} query{i}");
            }

            if (ctx.FallbackCount != 0)
                Fail($"{tag} 兜底引擎被触发 {ctx.FallbackCount} 次（按设计应恒为0，说明抽象层有bug）");
            if (inc.DroppedBoundaryEdges != 0)
                Fail($"{tag} DroppedBoundaryEdges={inc.DroppedBoundaryEdges}（正常地图应恒为0）");
            Console.WriteLine($"[{tag}] 查询校验完成：{queryCount} 组, 可达性零分歧");
        }

        RunRectangularCases();

        if (_errors > 0) {
            Console.WriteLine($"FAILED: {_errors} 处不一致");
            Environment.Exit(1);
        }

        Console.WriteLine("ALL PASS");
    }

    private static void RunRectangularCases() {
        foreach (var (w, h) in new[] { (33, 129), (129, 65), (255, 191) }) {
            byte[] map = MapGenerators.GenerateRandomObstacleMap(w, h, 0.20, 789);
            var inc = new HpaStar2Level(map, w, h, 4);
            inc.Build();
            int version = inc.MapVersion;
            inc.SetCell(0, 0, map[0] == 1);
            Check(inc.ApplyUpdates() == (0, 0, 0) && inc.MapVersion == version,
                $"{w}x{h} 单格无效修改");
            inc.SetRegion(3, 4, 10, 11, false);
            inc.ApplyUpdates();
            version = inc.MapVersion;
            inc.SetRegion(3, 4, 10, 11, false);
            Check(inc.ApplyUpdates() == (0, 0, 0) && inc.MapVersion == version,
                $"{w}x{h} 区域无效修改");

            var rng = new Random(w * 1000 + h);
            for (int batch = 0; batch < 12; batch++) {
                for (int i = 0; i < 8; i++) {
                    int x = rng.Next(w), y = rng.Next(h);
                    inc.SetCell(x, y, map[y * w + x] == 0);
                }
                inc.ApplyUpdates();
                var rebuilt = new HpaStar2Level(map, w, h, 4);
                rebuilt.Build();
                CompareAll(inc, rebuilt, $"{w}x{h} batch{batch}");
            }

            var ctx = inc.CreateContext();
            var flat = new FlatAStarEngine(map, w, h);
            var a = new List<int>();
            var b = new List<int>();
            for (int i = 0; i < 300; i++) {
                int sx = rng.Next(w), sy = rng.Next(h), gx = rng.Next(w), gy = rng.Next(h);
                bool expected = flat.TryFindPath(sx, sy, gx, gy, a);
                bool actual = ctx.TryFindPath(sx, sy, gx, gy, b);
                Check(expected == actual, $"{w}x{h} query{i} 可达性");
                if (actual) ValidatePath(map, w, sx, sy, gx, gy, b, $"{w}x{h} query{i}");
            }
            Check(ctx.FallbackCount == 0, $"{w}x{h} 兜底次数");
            Console.WriteLine($"[{w}x{h}] 12 批增量对照和 300 次查询完成");
        }
    }

    private static byte[] GenMap(MapKind kind, int size) => kind switch {
        MapKind.Empty => MapGenerators.GenerateEmptyMap(size, size),
        MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42),
        MapKind.Maze => MapGenerators.GenerateBraidMaze(size, size, 0.20, 42),
        _ => throw new ArgumentOutOfRangeException()
    };

    private static void ValidatePath(byte[] map, int w, int sx, int sy, int gx, int gy, List<int> path, string tag) {
        if (path.Count < 1 || path[0] != sy * w + sx || path[^1] != gy * w + gx) {
            Fail($"{tag} 路径端点错误 len={path.Count}");
            return;
        }

        for (int i = 0; i < path.Count; i++) {
            int cell = path[i];
            if (cell < 0 || cell >= map.Length || map[cell] != 1) {
                Fail($"{tag} 路径经过不可行走格 {cell}");
                return;
            }

            if (i > 0) {
                int px = path[i - 1] % w, py = path[i - 1] / w, cx = cell % w, cy = cell / w;
                if (Math.Abs(px - cx) + Math.Abs(py - cy) != 1) {
                    Fail($"{tag} 路径在 i={i} 处不连续");
                    return;
                }
            }
        }
    }

    private static void CompareAll(HpaStar2Level a, HpaStar2Level b, string tag) {
        for (int c = 0; c < a.Nc1; c++) {
            var ta = a.L1Tables[c];
            var tb = b.L1Tables[c];
            Check(ta.K == tb.K, $"{tag} L1[{c}].K {ta.K}!={tb.K}");
            Check(ta.Gx.AsSpan().SequenceEqual(tb.Gx), $"{tag} L1[{c}].Gx");
            Check(ta.Gy.AsSpan().SequenceEqual(tb.Gy), $"{tag} L1[{c}].Gy");
            Check(ta.Lx.AsSpan().SequenceEqual(tb.Lx), $"{tag} L1[{c}].Lx");
            Check(ta.Ly.AsSpan().SequenceEqual(tb.Ly), $"{tag} L1[{c}].Ly");
            Check(ta.Sides.AsSpan().SequenceEqual(tb.Sides), $"{tag} L1[{c}].Sides");
            Check(ta.Offs.AsSpan().SequenceEqual(tb.Offs), $"{tag} L1[{c}].Offs");
            Check(ta.Slot.AsSpan().SequenceEqual(tb.Slot), $"{tag} L1[{c}].Slot");
            Check(ta.Dist.AsSpan().SequenceEqual(tb.Dist), $"{tag} L1[{c}].Dist");
            Check(ta.NibbleFlowField.AsSpan().SequenceEqual(tb.NibbleFlowField), $"{tag} L1[{c}].NibbleFlowField");
            Check(ta.FlowDist.AsSpan().SequenceEqual(tb.FlowDist), $"{tag} L1[{c}].FlowDist");
        }

        for (int c = 0; c < a.Nc2; c++) {
            var sa = a.L2Tables[c];
            var sb = b.L2Tables[c];
            Check(sa.K == sb.K, $"{tag} L2[{c}].K {sa.K}!={sb.K}");
            Check(sa.Gx.AsSpan().SequenceEqual(sb.Gx), $"{tag} L2[{c}].Gx");
            Check(sa.Gy.AsSpan().SequenceEqual(sb.Gy), $"{tag} L2[{c}].Gy");
            Check(sa.Sides.AsSpan().SequenceEqual(sb.Sides), $"{tag} L2[{c}].Sides");
            Check(sa.Slot.AsSpan().SequenceEqual(sb.Slot), $"{tag} L2[{c}].Slot");
            Check(sa.CompId.AsSpan().SequenceEqual(sb.CompId), $"{tag} L2[{c}].CompId");
            Check(sa.LocalGroup.AsSpan().SequenceEqual(sb.LocalGroup), $"{tag} L2[{c}].LocalGroup");
            Check(sa.L1Cid.AsSpan().SequenceEqual(sb.L1Cid), $"{tag} L2[{c}].L1Cid");
            Check(sa.L1EntIdx.AsSpan().SequenceEqual(sb.L1EntIdx), $"{tag} L2[{c}].L1EntIdx");
            Check(sa.AdjOffset.AsSpan().SequenceEqual(sb.AdjOffset), $"{tag} L2[{c}].AdjOffset");
            Check(sa.AdjTarget.AsSpan().SequenceEqual(sb.AdjTarget), $"{tag} L2[{c}].AdjTarget");
            Check(sa.AdjWeight.AsSpan().SequenceEqual(sb.AdjWeight), $"{tag} L2[{c}].AdjWeight");
            Check(sa.L1Offsets.AsSpan().SequenceEqual(sb.L1Offsets), $"{tag} L2[{c}].L1Offsets");
            Check(sa.TotalL1Nodes == sb.TotalL1Nodes, $"{tag} L2[{c}].TotalL1Nodes");
            Check(sa.L1NodeToGlobal.AsSpan().SequenceEqual(sb.L1NodeToGlobal), $"{tag} L2[{c}].L1NodeToGlobal");
            Check(sa.L2EntToFlatL1.AsSpan().SequenceEqual(sb.L2EntToFlatL1), $"{tag} L2[{c}].L2EntToFlatL1");
            Check(sa.L2ToL1DistT.AsSpan().SequenceEqual(sb.L2ToL1DistT), $"{tag} L2[{c}].L2ToL1DistT");
            Check(sa.L2ToL1Parent.AsSpan().SequenceEqual(sb.L2ToL1Parent), $"{tag} L2[{c}].L2ToL1Parent");
        }

        Check(a.FlatPos2.AsSpan().SequenceEqual(b.FlatPos2), $"{tag} FlatPos2");
        Check(a.BoundaryPartner.AsSpan().SequenceEqual(b.BoundaryPartner), $"{tag} BoundaryPartner");
        Check(a.DroppedBoundaryEdges == b.DroppedBoundaryEdges, $"{tag} DroppedBoundaryEdges");
    }

    private static void Check(bool ok, string what) {
        if (!ok) Fail(what);
    }

    private static void Fail(string what) {
        _errors++;
        if (_errors <= 20) Console.WriteLine($"MISMATCH: {what}");
    }

    /// <summary>
    /// 单格翻转延迟分位数测量（updateperf）：每次翻转都取当前值的反（保证是真实变更），
    /// 按"是否引起 L1 结构变化"分开统计——两类操作成本差两个数量级，均值没有代表性。
    /// 同时输出 ApplyUpdates 分阶段耗时构成与 CompId 重算触发率。
    /// </summary>
    public static void RunPerf() {
        foreach (MapKind kind in new[] { MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze }) {
            const int size = 2048;
            byte[] map = GenMap(kind, size);
            var hpa = new HpaStar2Level(map, size, size, 4);
            hpa.Build();

            var rng = new Random(999);
            var cheap = new List<double>(2000); // 结构未变（流场-only 或完全无变化）的耗时 µs
            var topo = new List<double>(2000);  // 结构变化（触发 L2 重建评估）的耗时 µs
            const int iters = 2000;
            UpdatePhaseStats.Enabled = true;
            UpdatePhaseStats.Reset();
            for (int i = 0; i < iters; i++) {
                int x = rng.Next(size), y = rng.Next(size);
                bool v = map[y * size + x] == 0; // 取反，保证真实翻转
                long t0 = Stopwatch.GetTimestamp();
                hpa.SetCell(x, y, v);
                var (_, changed, _) = hpa.ApplyUpdates();
                double us = Stopwatch.GetElapsedTime(t0).TotalMicroseconds;
                (changed > 0 ? topo : cheap).Add(us);
            }

            UpdatePhaseStats.Enabled = false;
            Console.WriteLine($"[{kind} {size}] 单格翻转 {iters} 次：");
            Report("  结构未变", cheap);
            Report("  结构变化", topo);
            double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
            Console.WriteLine(
                $"  阶段构成(总): L1重建+比较 {Ms(UpdatePhaseStats.L1Ticks):F1}ms, " +
                $"L2重建+比较 {Ms(UpdatePhaseStats.L2Ticks):F1}ms, " +
                $"配对切片 {Ms(UpdatePhaseStats.FastLookupTicks):F1}ms, " +
                $"CompId {Ms(UpdatePhaseStats.CompTicks):F1}ms " +
                $"(L2重算 {UpdatePhaseStats.CompL2Runs} 次), " +
                $"L2行重算 {UpdatePhaseStats.L2RowsRebuilt}, 复用 {UpdatePhaseStats.L2RowsReused}");
        }
    }

    private static void Report(string label, List<double> us) {
        if (us.Count == 0) {
            Console.WriteLine($"{label}: 无样本");
            return;
        }

        us.Sort();
        double sum = 0;
        foreach (double v in us) sum += v;
        Console.WriteLine(
            $"{label}: n={us.Count} P50={Pct(us, 0.50):F0}µs P90={Pct(us, 0.90):F0}µs " +
            $"P99={Pct(us, 0.99):F0}µs Mean={sum / us.Count:F0}µs Max={us[^1]:F0}µs");
    }

    private static double Pct(List<double> sorted, double q) =>
        sorted[Math.Min(sorted.Count - 1, (int)(sorted.Count * q))];
}

/// <summary>
/// 路径质量校验（qualitycheck）：N 组随机查询统计 HPA* 路径长 / 扁平 A* 最短路径长比率，
/// 用作优化前后的质量回归——比率不劣化即路径质量未受损。运行：dotnet run -c Release -- qualitycheck
/// </summary>
public static class QualityCheck {
    public static void Run() {
        int[] sizes = { 512, 1024, 2048 };
        const int queryCount = 2000;
        foreach (int size in sizes)
        foreach (MapKind kind in new[] { MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze }) {
            string tag = $"{kind} {size}";
            byte[] map = kind switch {
                MapKind.Empty => MapGenerators.GenerateEmptyMap(size, size),
                MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42),
                MapKind.Maze => MapGenerators.GenerateBraidMaze(size, size, 0.20, 42),
                _ => throw new ArgumentOutOfRangeException()
            };
            var flat = new FlatAStarEngine(map, size, size);
            var hpa = new HpaStar2Level(map, size, size,4);
            hpa.Build();
            var ctx = hpa.CreateContext();
            var pathA = new List<int>();
            var pathB = new List<int>();
            var rng = new Random(555 + size);
            var ratios = new List<double>(queryCount);
            int unreachable = 0, mismatch = 0;
            for (int i = 0; i < queryCount; i++) {
                int sx = rng.Next(size), sy = rng.Next(size), gx = rng.Next(size), gy = rng.Next(size);
                bool fFlat = flat.TryFindPath(sx, sy, gx, gy, pathA);
                bool fHpa = ctx.TryFindPath(sx, sy, gx, gy, pathB);
                if (fFlat != fHpa) {
                    mismatch++;
                    continue;
                }

                if (!fFlat) {
                    unreachable++;
                    continue;
                }

                if (pathA.Count < 2) continue;
                ratios.Add((pathB.Count - 1) / (double)(pathA.Count - 1));
            }

            if (ratios.Count == 0) {
                Console.WriteLine($"[{tag}] 全部不可达，无比率样本 (unreachable={unreachable} mismatch={mismatch})");
                continue;
            }

            ratios.Sort();
            double sum = 0;
            foreach (double r in ratios) sum += r;
            Console.WriteLine(
                $"[{tag}] found={ratios.Count} unreachable={unreachable} mismatch={mismatch} " +
                $"ratio avg={sum / ratios.Count:F4} " +
                $"P50={ratios[Math.Min(ratios.Count - 1, (int)(ratios.Count * 0.50))]:F4} " +
                $"P99={ratios[Math.Min(ratios.Count - 1, (int)(ratios.Count * 0.99))]:F4} " +
                $"max={ratios[^1]:F4}");
            if (ctx.FallbackCount != 0)
                Console.WriteLine($"[{tag}] WARNING: FallbackCount={ctx.FallbackCount}（按设计应恒为0）");
        }
    }
}

[MemoryDiagnoser]
[Orderer(SummaryOrderPolicy.FastestToSlowest)]
[ShortRunJob]
public class UpdateBenchmark {
    [Params(1024, 2048)] public int Size { get; set; }

    [Params(MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze)]
    public MapKind MapType { get; set; }

    private HpaStar2Level _hpa = null!;
    private byte[] _map = Array.Empty<byte>();
    private (int x, int y)[] _singleOps = Array.Empty<(int, int)>();
    private (int x, int y)[] _regionOps = Array.Empty<(int, int)>();
    private int _cursor;

    [GlobalSetup]
    public void Setup() {
        int w = Size, h = Size;
        _map = MapType switch {
            MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h),
            MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, 0.20, 42),
            MapKind.Maze => MapGenerators.GenerateBraidMaze(w, h, 0.20, 42),
            _ => throw new ArgumentOutOfRangeException()
        };
        _hpa = new HpaStar2Level(_map, w, h, 2);
        _hpa.Build();

        // 预生成操作序列：迭代间地图会漂移，但更新成本剖面稳定，足够做相对测量
        var rng = new Random(777);
        _singleOps = new (int, int)[1024];
        for (int i = 0; i < _singleOps.Length; i++)
            _singleOps[i] = (rng.Next(w), rng.Next(h));
        _regionOps = new (int, int)[64];
        for (int i = 0; i < _regionOps.Length; i++)
            _regionOps[i] = (rng.Next(w - 33), rng.Next(h - 33));
    }

    [Benchmark(Description = "单格翻转 + ApplyUpdates")]
    public int SingleCellUpdate() {
        var op = _singleOps[_cursor++ & 1023];
        _hpa.SetCell(op.x, op.y, _map[op.y * Size + op.x] == 0);
        var (l1, changed, l2) = _hpa.ApplyUpdates();
        return l1 + changed + l2;
    }

    [Benchmark(Description = "32×32 区域翻转 + ApplyUpdates")]
    public int RegionUpdate() {
        var op = _regionOps[_cursor++ & 63];
        _hpa.SetRegion(op.x, op.y, op.x + 32, op.y + 32, _map[op.y * Size + op.x] == 0);
        var (l1, changed, l2) = _hpa.ApplyUpdates();
        return l1 + changed + l2;
    }
}

public static class Program {
    public static void Main(string[] args) {
        var config = ManualConfig.Create(DefaultConfig.Instance)
            .WithOptions(ConfigOptions.DisableOptimizationsValidator);

        if (args.Length > 0 && args[0] == "buildbench") {
            BenchmarkRunner.Run<BuildBenchmark>(config, args[1..]);
            return;
        }

        if (args.Length > 0 && args[0] == "updatetest") {
            DifferentialUpdateTest.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "qualitycheck") {
            QualityCheck.Run();
            return;
        }

        if (args.Length > 0 && args[0] == "updateperf") {
            DifferentialUpdateTest.RunPerf();
            return;
        }

        if (args.Length > 0 && args[0] == "updatebench") {
            BenchmarkRunner.Run<UpdateBenchmark>(config, args[1..]);
            return;
        }

        BenchmarkRunner.Run<PathfindingBenchmark>(config, args);
    }
}

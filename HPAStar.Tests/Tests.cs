using System.Diagnostics;

namespace HPAStar;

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

    /// <summary>
    /// Maze 256 偶发兜底复现器（mazerepro）：复刻 updatetest 的批处理+查询序列，
    /// 一旦出现兜底就定位查询并做确定性对照（同 context 重试 / 新 context / 全量重建引擎）。
    /// </summary>
    public static void RunMazeFallbackRepro() {
        const int size = 256;
        const int queryCount = 2000;
        for (int iter = 0; iter < 8; iter++) {
            byte[] map = GenMap(MapKind.Maze, size);
            var inc = new HpaStar2Level(map, size, size, 4);
            inc.Build();
            var rng = new Random(1234 + size);

            const int batches = 20;
            for (int b = 0; b < batches; b++) {
                int n = rng.Next(1, 51);
                for (int i = 0; i < n; i++)
                    inc.SetCell(rng.Next(size), rng.Next(size), rng.Next(2) == 1);
                if (rng.Next(5) == 0) {
                    int rx = rng.Next(size), ry = rng.Next(size);
                    inc.SetRegion(rx, ry, Math.Min(size, rx + 1 + rng.Next(40)),
                        Math.Min(size, ry + 1 + rng.Next(40)), rng.Next(2) == 1);
                }
                inc.ApplyUpdates();
            }

            var queries = new (int sx, int sy, int gx, int gy)[queryCount];
            for (int i = 0; i < queryCount; i++)
                queries[i] = (rng.Next(size), rng.Next(size), rng.Next(size), rng.Next(size));

            if (iter == 0) {
                CrossCheckEngineFlow(inc, map, size, "增量引擎(批处理后地图)");
                var freshXref = new HpaStar2Level(map, size, size, 4);
                freshXref.Build();
                CrossCheckEngineFlow(freshXref, map, size, "全量重建(批处理后地图)");
                int savedErr = _errors;
                _errors = 0;
                CompareAll(inc, freshXref, "增量vs重建");
                Console.WriteLine($"[增量vs全量重建表对比] 不一致 {_errors}");
                _errors = savedErr;
            }

            var ctx = inc.CreateContext();
            var pathB = new List<int>();
            var pathA = new List<int>();
            int fallbackAt = -1;
            for (int i = 0; i < queryCount; i++) {
                var q = queries[i];
                int before = ctx.FallbackCount;
                try {
                    ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                } catch (Exception ex) {
                    Console.Write($"iter{iter}: 查询{i} ({q.sx},{q.sy})->({q.gx},{q.gy}) 抛出 {ex.GetType().Name}: {ex.Message}");
                    try {
                        var ctxR = inc.CreateContext();
                        ctxR.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                        Console.Write(" 同引擎新context重跑=无异常");
                    } catch (Exception ex2) {
                        Console.Write($" 同引擎新context重跑=同样异常({ex2.GetType().Name})");
                    }
                    try {
                        var fresh2 = new HpaStar2Level(map, size, size, 4);
                        fresh2.Build();
                        var ctxF2 = fresh2.CreateContext();
                        ctxF2.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                        Console.Write(" 全量重建=无异常");
                    } catch (Exception ex3) {
                        Console.Write($" 全量重建=同样异常({ex3.GetType().Name})");
                    }
                    Console.WriteLine();
                    throw;
                }
                if (ctx.FallbackCount != before) { fallbackAt = i; break; }
            }

            Console.Write($"iter{iter}: fallbackAt={fallbackAt} fallbackTotal={ctx.FallbackCount}");
            if (fallbackAt >= 0) {
                var q = queries[fallbackAt];
                if (iter == 0) {
                    Console.WriteLine();
                    QueryContext2Level.DebugAbs = true;
                    var ctxD = inc.CreateContext();
                    ctxD.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                    QueryContext2Level.DebugAbs = false;
                }
                int again = ctx.FallbackCount;
                ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                bool sameCtxAgain = ctx.FallbackCount != again;

                var ctx2 = inc.CreateContext();
                int before2 = ctx2.FallbackCount;
                ctx2.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                bool freshCtxSameTables = ctx2.FallbackCount != before2;

                var fresh = new HpaStar2Level(map, size, size, 4);
                fresh.Build();
                var ctxF = fresh.CreateContext();
                int beforeF = ctxF.FallbackCount;
                ctxF.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathB);
                bool freshRebuildFallback = ctxF.FallbackCount != beforeF;

                int saved = _errors;
                _errors = 0;
                CompareAll(inc, fresh, $"iter{iter} repro");
                int tableDiff = _errors;
                _errors = saved;

                var flat = new FlatAStarEngine(map, size, size);
                bool flatFound = flat.TryFindPath(q.sx, q.sy, q.gx, q.gy, pathA);

                Console.Write(
                    $" | q=({q.sx},{q.sy})->({q.gx},{q.gy}) sameCtxAgain={sameCtxAgain} " +
                    $"newCtxSameTables={freshCtxSameTables} freshRebuild={freshRebuildFallback} " +
                    $"flatFound={flatFound} tableDiff={tableDiff}");
            }
            Console.WriteLine();
        }
    }

    /// <summary>原始串行流场实现的参照版（与 git HEAD 逐行等价），用于对照批量版本是否有语义偏差。</summary>
    private static ushort[] RefBuildFlow(byte[] walk, int W, int H, L1ClusterTable t) {
        if (t.K == 0) return Array.Empty<ushort>();
        int bw = t.X1 - t.X0, bh = t.Y1 - t.Y0;
        int area = bw * bh;
        int k = t.K;
        int totalCells = area * k;

        t.NibbleFlowField = new byte[(totalCells + 1) >> 1];
        var flowDist = new ushort[totalCells];
        Array.Fill(flowDist, ushort.MaxValue);

        Span<byte> localWalk = stackalloc byte[area];
        Span<byte> validDirs = stackalloc byte[area];
        byte maxW = 1;

        for (int ly = 0; ly < bh; ly++) {
            int srcRow = (t.Y0 + ly) * W + t.X0;
            int dstRow = ly * bw;
            for (int lx = 0; lx < bw; lx++) {
                byte w = walk[srcRow + lx];
                localWalk[dstRow + lx] = w;
                if (w > maxW) maxW = w;
            }
        }

        for (int ly = 0; ly < bh; ly++) {
            int row = ly * bw;
            for (int lx = 0; lx < bw; lx++) {
                int u = row + lx;
                byte mask = 0;
                if (lx + 1 < bw && localWalk[u + 1] != 0) mask |= 1;
                if (lx - 1 >= 0 && localWalk[u - 1] != 0) mask |= 2;
                if (ly + 1 < bh && localWalk[u + bw] != 0) mask |= 4;
                if (ly - 1 >= 0 && localWalk[u - bw] != 0) mask |= 8;
                validDirs[u] = mask;
            }
        }

        var nibbleField = t.NibbleFlowField;

        if (maxW == 1) {
            Span<int> queue = stackalloc int[area];
            for (int e = 0; e < k; e++) {
                int eBase = e * area;
                int root = t.Ly[e] * bw + t.Lx[e];
                flowDist[root * k + e] = 0;
                WriteNibbleStatic(nibbleField, eBase + root, 5);
                int head = 0, tail = 0;
                queue[tail++] = root;
                while (head < tail) {
                    int u = queue[head++];
                    byte mask = validDirs[u];
                    if (mask == 0) continue;
                    ushort nd = (ushort)(flowDist[u * k + e] + 1);
                    if ((mask & 1) != 0) {
                        int v = u + 1;
                        if (flowDist[v * k + e] == ushort.MaxValue) { flowDist[v * k + e] = nd; WriteNibbleStatic(nibbleField, eBase + v, (byte)((int)Dir.Left + 1)); queue[tail++] = v; }
                    }
                    if ((mask & 2) != 0) {
                        int v = u - 1;
                        if (flowDist[v * k + e] == ushort.MaxValue) { flowDist[v * k + e] = nd; WriteNibbleStatic(nibbleField, eBase + v, (byte)((int)Dir.Right + 1)); queue[tail++] = v; }
                    }
                    if ((mask & 4) != 0) {
                        int v = u + bw;
                        if (flowDist[v * k + e] == ushort.MaxValue) { flowDist[v * k + e] = nd; WriteNibbleStatic(nibbleField, eBase + v, (byte)((int)Dir.Up + 1)); queue[tail++] = v; }
                    }
                    if ((mask & 8) != 0) {
                        int v = u - bw;
                        if (flowDist[v * k + e] == ushort.MaxValue) { flowDist[v * k + e] = nd; WriteNibbleStatic(nibbleField, eBase + v, (byte)((int)Dir.Down + 1)); queue[tail++] = v; }
                    }
                }
                for (int j = 0; j < k; j++) {
                    if (j == e) { t.Dist[e * k + e] = localWalk[root]; continue; }
                    int rootJ = t.Ly[j] * bw + t.Lx[j];
                    ushort dj = flowDist[rootJ * k + e];
                    if (dj != ushort.MaxValue) t.Dist[e * k + j] = dj;
                }
            }
            return flowDist;
        }

        Span<uint> heap = stackalloc uint[area * 4];
        for (int e = 0; e < k; e++) {
            int eBase = e * area;
            int root = t.Ly[e] * bw + t.Lx[e];
            flowDist[root * k + e] = 0;
            WriteNibbleStatic(nibbleField, eBase + root, 5);
            int hCount = 0;
            HpPushFlow(heap, ref hCount, root, 0);
            while (hCount > 0) {
                int u = HpPopFlow(heap, ref hCount, out int du);
                if (flowDist[u * k + e] < du) continue;
                byte mask = validDirs[u];
                if (mask == 0) continue;
                if ((mask & 1) != 0) RefRelax(flowDist, nibbleField, localWalk, e, k, eBase, du, u + 1, Dir.Left, heap, ref hCount);
                if ((mask & 2) != 0) RefRelax(flowDist, nibbleField, localWalk, e, k, eBase, du, u - 1, Dir.Right, heap, ref hCount);
                if ((mask & 4) != 0) RefRelax(flowDist, nibbleField, localWalk, e, k, eBase, du, u + bw, Dir.Up, heap, ref hCount);
                if ((mask & 8) != 0) RefRelax(flowDist, nibbleField, localWalk, e, k, eBase, du, u - bw, Dir.Down, heap, ref hCount);
            }
            for (int j = 0; j < k; j++) {
                if (j == e) { t.Dist[e * k + e] = localWalk[root]; continue; }
                int rootJ = t.Ly[j] * bw + t.Lx[j];
                ushort dj = flowDist[rootJ * k + e];
                if (dj != ushort.MaxValue) t.Dist[e * k + j] = dj;
            }
        }
        return flowDist;
    }

    private static void RefRelax(ushort[] flowDist, byte[] nibbleField, ReadOnlySpan<byte> localWalk, int e, int k, int eBase,
        int du, int v, Dir stepToParent, Span<uint> heap, ref int hCount) {
        int nd = Math.Min(0xFFFE, du + localWalk[v]);
        int cellIdx = v * k + e;
        if (flowDist[cellIdx] <= nd) return;
        flowDist[cellIdx] = (ushort)nd;
        WriteNibbleStatic(nibbleField, eBase + v, (byte)((int)stepToParent + 1));
        HpPushFlow(heap, ref hCount, v, nd);
    }

    private static void WriteNibbleStatic(byte[] field, int idx, byte val) {
        if ((idx & 1) == 0) field[idx >> 1] = (byte)((field[idx >> 1] & 0xF0) | val);
        else field[idx >> 1] = (byte)((field[idx >> 1] & 0x0F) | (byte)(val << 4));
    }

    private static void HpPushFlow(Span<uint> heap, ref int hCount, int v, int dist) {
        int i = hCount++;
        uint val = ((uint)dist << 10) | (uint)v;
        while (i > 0) {
            int p = (i - 1) >> 1;
            if (heap[p] <= val) break;
            heap[i] = heap[p];
            i = p;
        }
        heap[i] = val;
    }

    private static int HpPopFlow(Span<uint> heap, ref int hCount, out int dist) {
        uint top = heap[0];
        int topV = (int)(top & 0x3FF);
        dist = (int)(top >> 10);
        int n = --hCount;
        if (n == 0) return topV;
        uint val = heap[n];
        int i = 0;
        while (true) {
            int l = (i << 1) + 1;
            if (l >= n) break;
            int r = l + 1;
            int best = (r < n && heap[r] < heap[l]) ? r : l;
            if (heap[best] >= val) break;
            heap[i] = heap[best];
            i = best;
        }
        heap[i] = val;
        return topV;
    }

    /// <summary>
    /// 流场构建交叉验证（flowxref）：对每种地图的 256 尺寸，把当前实现的 L1 流场/距离表
    /// 与"原始串行参照实现"逐字节对比，确认批量并行版本没有语义偏差。
    /// </summary>
    public static void RunFlowCrossCheck() {
        foreach (MapKind kind in new[] { MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze }) {
            const int size = 256;
            byte[] map = GenMap(kind, size);
            var hpa = new HpaStar2Level(map, size, size, 4);
            hpa.Build();
            CrossCheckEngineFlow(hpa, map, size, kind.ToString());
        }
        Console.WriteLine(_errors == 0 ? "FLOW XREF PASS" : $"FLOW XREF FAILED: {_errors}");
    }

    /// <summary>把某个引擎的 L1 流场/距离表与原始串行参照实现逐字节对比。</summary>
    internal static void CrossCheckEngineFlow(HpaStar2Level hpa, byte[] map, int size, string tag) {
        int bad = 0;
        for (int c = 0; c < hpa.Nc1; c++) {
            var cur = hpa.L1Tables[c];
            var nibBackup = cur.NibbleFlowField;
            var distBackup = cur.Dist;
            var refT = new L1ClusterTable { Cid = cur.Cid, X0 = cur.X0, Y0 = cur.Y0, X1 = cur.X1, Y1 = cur.Y1, K = cur.K };
            refT.Lx = cur.Lx; refT.Ly = cur.Ly;
            refT.Dist = new ushort[cur.K * cur.K];
            Array.Fill(refT.Dist, (ushort)0xFFFF);
            var expectedFlow = RefBuildFlow(map, size, size, refT);
            int cells = cur.K * cur.Area;
            var context = hpa.CreateContext();
            for (int cell = 0; cell < cur.Area; cell++) {
                int bw = cur.X1-cur.X0;
                if (map[(cur.Y0+cell/bw)*size+cur.X0+cell%bw] == 0) continue;
                if (!context.EntranceDistances(cur,cell).SequenceEqual(expectedFlow.AsSpan(cell*cur.K,cur.K))) { bad++; Fail($"{tag} L1[{c}] endpoint distances differ"); }
            }
            if (cur.IsOpenUniform) {
                nibBackup = new byte[(cells + 1) >> 1];
                for (int e = 0; e < cur.K; e++)
                    for (int cell = 0; cell < cur.Area; cell++) {
                        cur.TryGetDirection(e, cell, cur.Area, out var direction);
                        int root = cur.Ly[e] * (cur.X1 - cur.X0) + cur.Lx[e];
                        WriteNibbleStatic(nibBackup, e * cur.Area + cell,
                            cell == root ? (byte)5 : (byte)((int)direction + 1));
                    }
            }
            if (!nibBackup.AsSpan(0, (cells + 1) >> 1).SequenceEqual(refT.NibbleFlowField.AsSpan(0, (cells + 1) >> 1))) { bad++; Fail($"{tag} L1[{c}] NibbleFlowField 与参照不一致"); }
            if (!distBackup.AsSpan(0, cur.K * cur.K).SequenceEqual(refT.Dist.AsSpan(0, cur.K * cur.K))) { bad++; Fail($"{tag} L1[{c}] Dist 与参照不一致"); }
        }
        Console.WriteLine($"[{tag}] 流场交叉验证：{hpa.Nc1} 簇, 不一致 {bad}");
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

    internal static void CompareAll(HpaStar2Level a, HpaStar2Level b, string tag, bool compareParents = false) {
        int errorsBefore = _errors;
        for (int c = 0; c < a.Nc1; c++) {
            var ta = a.L1Tables[c];
            var tb = b.L1Tables[c];
            Check(ta.K == tb.K, $"{tag} L1[{c}].K {ta.K}!={tb.K}");
            Check(ta.Gx.AsSpan(0, ta.K).SequenceEqual(tb.Gx.AsSpan(0, tb.K)), $"{tag} L1[{c}].Gx");
            Check(ta.Gy.AsSpan(0, ta.K).SequenceEqual(tb.Gy.AsSpan(0, tb.K)), $"{tag} L1[{c}].Gy");
            Check(ta.Lx.AsSpan(0, ta.K).SequenceEqual(tb.Lx.AsSpan(0, tb.K)), $"{tag} L1[{c}].Lx");
            Check(ta.Ly.AsSpan(0, ta.K).SequenceEqual(tb.Ly.AsSpan(0, tb.K)), $"{tag} L1[{c}].Ly");
            Check(ta.Sides.AsSpan(0, ta.K).SequenceEqual(tb.Sides.AsSpan(0, tb.K)), $"{tag} L1[{c}].Sides");
            Check(ta.Offs.AsSpan(0, ta.K).SequenceEqual(tb.Offs.AsSpan(0, tb.K)), $"{tag} L1[{c}].Offs");
            Check(ta.Slot.AsSpan().SequenceEqual(tb.Slot), $"{tag} L1[{c}].Slot");
            Check(ta.DistSpan.SequenceEqual(tb.DistSpan), $"{tag} L1[{c}].Dist");
            Check(ta.NibbleSpan.SequenceEqual(tb.NibbleSpan), $"{tag} L1[{c}].NibbleFlowField");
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
            Check(sa.AdjOffset.AsSpan(0, sa.K + 1).SequenceEqual(sb.AdjOffset.AsSpan(0, sb.K + 1)), $"{tag} L2[{c}].AdjOffset");
            Check(sa.AdjacencyTargetsEqual(sb), $"{tag} L2[{c}].AdjTarget");
            Check(sa.AdjacencyEqual(sb), $"{tag} L2[{c}].AdjWeight");
            Check(sa.L1Offsets.AsSpan().SequenceEqual(sb.L1Offsets), $"{tag} L2[{c}].L1Offsets");
            Check(sa.TotalL1Nodes == sb.TotalL1Nodes, $"{tag} L2[{c}].TotalL1Nodes");
            Check(sa.L1NodeToGlobal.AsSpan().SequenceEqual(sb.L1NodeToGlobal), $"{tag} L2[{c}].L1NodeToGlobal");
            Check(sa.L2EntToFlatL1.AsSpan().SequenceEqual(sb.L2EntToFlatL1), $"{tag} L2[{c}].L2EntToFlatL1");
            Check(sa.DistancesEqual(sb), $"{tag} L2[{c}].L2ToL1DistT");
            if (compareParents) Check(sa.ParentSpan.SequenceEqual(sb.ParentSpan), $"{tag} L2[{c}].L2ToL1Parent");
        }

        Check(a.FlatPos2.AsSpan().SequenceEqual(b.FlatPos2), $"{tag} FlatPos2");
        Check(a.BoundaryPartner.AsSpan().SequenceEqual(b.BoundaryPartner), $"{tag} BoundaryPartner");
        if (_errors != errorsBefore) throw new InvalidOperationException($"{tag}: table comparison failed");
        RepairTests.CheckParents(a); RepairTests.CheckParents(b);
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
            var allocs = new List<long>(2000);
            const int iters = 2000;
            UpdatePhaseStats.Enabled = true;
            UpdatePhaseStats.Reset();
            for (int i = 0; i < iters; i++) {
                int x = rng.Next(size), y = rng.Next(size);
                bool v = map[y * size + x] == 0; // 取反，保证真实翻转
                long alloc0 = GC.GetAllocatedBytesForCurrentThread();
                long t0 = Stopwatch.GetTimestamp();
                hpa.SetCell(x, y, v);
                var (_, changed, _) = hpa.ApplyUpdates();
                double us = Stopwatch.GetElapsedTime(t0).TotalMicroseconds;
                allocs.Add(GC.GetAllocatedBytesForCurrentThread() - alloc0);
                (changed > 0 ? topo : cheap).Add(us);
            }

            UpdatePhaseStats.Enabled = false;
            Console.WriteLine($"[{kind} {size}] 单格翻转 {iters} 次：");
            Report("  结构未变", cheap);
            Report("  结构变化", topo);
            double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
            long allocSum = 0;
            foreach (long v in allocs) allocSum += v;
            Console.WriteLine($"  每翻转分配均值 {(allocSum / (double)iters) / 1024:F0}KB");
            Console.WriteLine(
                $"  阶段构成(总): L1重建+比较 {Ms(UpdatePhaseStats.L1Ticks):F1}ms (入口 {Ms(UpdatePhaseStats.L1EntTicks):F1} + 流场 {Ms(UpdatePhaseStats.L1FlowTicks):F1} [prep {Ms(UpdatePhaseStats.L1PrepTicks):F1} + bfs {Ms(UpdatePhaseStats.L1BfsTicks):F1} + fin {Ms(UpdatePhaseStats.L1FinTicks):F1}; {UpdatePhaseStats.L1FlowClusters} 簇/{UpdatePhaseStats.L1FlowItems} 入口] + 比较 {Ms(UpdatePhaseStats.L1CmpTicks):F1}), " +
                $"L2重建+比较 {Ms(UpdatePhaseStats.L2Ticks):F1}ms (图 {Ms(UpdatePhaseStats.L2GraphTicks):F1} + 选行 {Ms(UpdatePhaseStats.L2SelectTicks):F1} + 行重算 {Ms(UpdatePhaseStats.L2RowTicks):F1} + CSR {Ms(UpdatePhaseStats.L2CsrTicks):F1} + 等值比较 {Ms(UpdatePhaseStats.L2CmpTicks):F1}), " +
                $"配对切片 {Ms(UpdatePhaseStats.FastLookupTicks):F1}ms, " +
                $"CompId {Ms(UpdatePhaseStats.CompTicks):F1}ms " +
                $"(L2重算 {UpdatePhaseStats.CompL2Runs} 次), " +
                $"L2行重算 {UpdatePhaseStats.L2RowsRebuilt}, 复用 {UpdatePhaseStats.L2RowsReused}, " +
                $"布局保留 {UpdatePhaseStats.L2LayoutKept}/{UpdatePhaseStats.L2IntraCalls} (失配行 {UpdatePhaseStats.L2LayoutMismatchRows}), " +
                $"选行评估 {UpdatePhaseStats.L2NeedsEval} 次/重算行 {UpdatePhaseStats.L2NeedsRows}, kSc总 {UpdatePhaseStats.L2ScKSum}");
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

public static class PathFusionCheck {
    /// <summary>
    /// 缝合-平滑融合回归（pathfusion）：开启 KeepRawForTest 后，每条查询都会用旧管线
    /// （完整 raw path + SmoothSpan）生成参照，与融合输出逐点比对；不一致直接抛异常。
    /// </summary>
    public static void Run() {
        int[] sizes = { 256, 512, 1024, 2048 };
        const int queryCount = 3000;
        foreach (int size in sizes)
        foreach (MapKind kind in new[] { MapKind.Empty, MapKind.RandomObstacles, MapKind.Maze }) {
            byte[] map = kind switch {
                MapKind.Empty => MapGenerators.GenerateEmptyMap(size, size),
                MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42),
                MapKind.Maze => MapGenerators.GenerateBraidMaze(size, size, 0.20, 42),
                _ => throw new ArgumentOutOfRangeException()
            };
            var hpa = new HpaStar2Level(map, size, size, 2);
            hpa.Build();
            var ctx = hpa.CreateContext();
            var path = new List<int>();
            var rng = new Random(777 + size);
            int found = 0, unreachable = 0;
            QueryContext2Level.KeepRawForTest = true;
            try {
                for (int i = 0; i < queryCount; i++) {
                    int sx = rng.Next(size), sy = rng.Next(size), gx = rng.Next(size), gy = rng.Next(size);
                    if (ctx.TryFindPath(sx, sy, gx, gy, path)) found++;
                    else unreachable++;
                }
            } finally {
                QueryContext2Level.KeepRawForTest = false;
            }
            Console.WriteLine($"[{kind} {size}] 融合回归: {queryCount} 查询 (found={found}, unreachable={unreachable}, fallback={ctx.FallbackCount})");
        }

        // 奇数尺寸矩形地图（含边界簇、奇数 area 的流场路径）
        foreach (var (w, h) in new[] { (33, 129), (129, 65), (255, 191) }) {
            byte[] map = MapGenerators.GenerateRandomObstacleMap(w, h, 0.20, 789);
            var hpa = new HpaStar2Level(map, w, h, 2);
            hpa.Build();
            var ctx = hpa.CreateContext();
            var path = new List<int>();
            var rng = new Random(w * 1000 + h);
            QueryContext2Level.KeepRawForTest = true;
            try {
                for (int i = 0; i < queryCount; i++) {
                    int sx = rng.Next(w), sy = rng.Next(h), gx = rng.Next(w), gy = rng.Next(h);
                    ctx.TryFindPath(sx, sy, gx, gy, path);
                }
            } finally {
                QueryContext2Level.KeepRawForTest = false;
            }
            Console.WriteLine($"[{w}x{h}] 融合回归: {queryCount} 查询 (fallback={ctx.FallbackCount})");
        }
        Console.WriteLine("PATH FUSION PASS");
    }
}

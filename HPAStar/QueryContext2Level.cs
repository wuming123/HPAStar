using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;

namespace HPAStar;

public sealed class QueryContext2Level {
    private const int Cs1 = HpaStar2Level.Cs1;

    private readonly HpaStar2Level _h;
    private readonly int W, H, NC2;

    private readonly byte[] _walk;

    // 扁平兜底改为懒加载：三态修复后它理论上永不触发，不再让每个线程白付约118MB
    private FlatAStarEngine? _fallbackFlatEngine;

    private int _absSearchId2, _absSearchId1, _localSearchId;

    // 局部A*按cluster内局部坐标索引（最大32×32=1024格）——原来5张全图数组（2048地图约84MB/线程）不再需要
    private readonly int[] _lParent = new int[Cs1 * Cs1];
    private readonly int[] _lG = new int[Cs1 * Cs1];
    private readonly int[] _lGId = new int[Cs1 * Cs1];
    private readonly int[] _lClosed = new int[Cs1 * Cs1];
    private readonly int[] _pathB = new int[Cs1 * Cs1];
    private long[] _heap = Array.Empty<long>();
    private int _hCount;

    private int[] _aG2 = Array.Empty<int>(),
        _aGId2 = Array.Empty<int>(),
        _aCf2 = Array.Empty<int>(),
        _absPath2 = Array.Empty<int>();

    private int[] _aClosed2 = Array.Empty<int>();
    private readonly InsDataL2 _insS2 = new(), _insG2 = new();

    private int[] _aG1 = Array.Empty<int>(),
        _aGId1 = Array.Empty<int>(),
        _aCf1 = Array.Empty<int>(),
        _absPath1 = Array.Empty<int>();

    private int[] _aClosed1 = Array.Empty<int>();
    private readonly int[] _boundedCid = new int[16];
    private int _boundedStartC1X, _boundedStartC1Y, _boundedWidthC1;

    private int[] _rawPathBuffer = Array.Empty<int>();

    private int _rawPathLen;
    private bool _rawIsDirect;

    // 折直（去绕路）用的复用缓冲，见 PathSmoother。
    private readonly List<int> _smoothScratch = new(), _smoothTurns = new(), _smoothVia = new();

    /// <summary>
    /// 是否对结果做折直。默认开；基准与回归可以关掉它来观察**抽象层本身**的路径质量
    /// （两者差值就是折直省下来的绕路，测试靠这个做反向对照）。
    /// </summary>
    public const bool SmoothPaths = true;

    // 父指针链最长不超过一个supercluster的L1节点总数：16 cluster × MaxK(128) = 2048
    private readonly int[] _hopChain = new int[2056];

    // AppendFlowPathReversed 先压起点再做最多4096次迭代，理论峰值 count=1+4096，留4格余量防off-by-one
    private readonly int[] _chain = new int[4100];

    /// <summary>扁平兜底被触发的累计次数；按设计应恒为0，不为0说明抽象层有bug，值得报警</summary>
    public int FallbackCount { get; private set; }

    internal QueryContext2Level(HpaStar2Level h) {
        _h = h;
        W = h.W;
        H = h.H;
        NC2 = h.Nc2;
        _walk = h.Walk;
        Ensure();
    }

    private void Ensure() {
        int an2 = NC2 * 512 + 2;
        if (_aG2.Length < an2) {
            _aG2 = new int[an2];
            _aGId2 = new int[an2];
            _aCf2 = new int[an2];
            _aClosed2 = new int[an2];
            _absPath2 = new int[an2];
        }

        int an1 = 16 * L1ClusterTable.MaxK + 2;
        if (_aG1.Length < an1) {
            _aG1 = new int[an1];
            _aGId1 = new int[an1];
            _aCf1 = new int[an1];
            _aClosed1 = new int[an1];
            _absPath1 = new int[an1];
        }

        // 堆容量：L1有界搜索活堆项最多约4×2048；瓶颈是L2抽象搜索。
        // 节点pop即closed且g只降不升，活堆项实测远低于节点数，这里给4倍余量；
        // HpPush另有容量守卫——真溢出也只是丢节点退化为"找不到"，由上层升级Uncertain兜底，绝不写穿数组。
        // L1有界搜索活堆项≤4×2050，局部搜索≤4096，真正的规模项只有L2抽象搜索的节点空间
        int maxHeap = 4 * Math.Max(an2, 4 * (16 * L1ClusterTable.MaxK + 2) + Cs1 * Cs1) + 4;
        if (_heap.Length < maxHeap) _heap = new long[maxHeap];

        // 迷宫最短路可逼近地图面积，按面积预分配，避免查询中途resize破坏零GC
        int pathCap = Math.Max(65536, (W * H) / 8);
        if (_rawPathBuffer.Length < pathCap) _rawPathBuffer = new int[pathCap];
    }

    // 4 叉堆（d-ary, d=4）：相对二叉堆层数减半，sift-down 每层 3 路比较；打包键与位宽预算不变
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void HpPush(int id, int f, int h) {
        int i = _hCount++;
        if (i >= _heap.Length) {
            _hCount--;
            return;
        } // 容量守卫：溢出只丢节点不写穿；搜索退化为"找不到"，由上层兜底

        long val = ((long)f << 40) | ((long)(h & 0xFFFF) << 24) | (uint)(id & 0xFFFFFF);
        while (i > 0) {
            int p = (i - 1) >> 2;
            if (_heap[p] <= val) break;
            _heap[i] = _heap[p];
            i = p;
        }

        _heap[i] = val;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int HpPop(out int f) {
        long topVal = _heap[0];
        int topId = (int)(topVal & 0xFFFFFF);
        f = (int)(topVal >> 40);
        int n = --_hCount;
        if (n == 0) return topId;

        long val = _heap[n];
        int i = 0;
        while (true) {
            int c = (i << 2) + 1;
            if (c >= n) break;
            int end = c + 4 < n ? c + 4 : n;
            long best = _heap[c];
            int bestI = c;
            for (int k = c + 1; k < end; k++)
                if (_heap[k] < best) {
                    best = _heap[k];
                    bestI = k;
                }

            if (best >= val) break;
            _heap[i] = best;
            i = bestI;
        }

        _heap[i] = val;
        return topId;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Heuristic(int ax, int ay, int bx, int by) => Math.Abs(ax - bx) + Math.Abs(ay - by);

    // 上面这个启发式是**可采纳的**（等于四向网格上的真实最短距离），两个抽象 A*
    // 都按 f = g + h 排序，所以抽出的路径在抽象图意义下最短。
    //
    // 别再加权（曾经是 h + h/2，即 ε=1.5 的加权 A*）：那只省下几十微秒的搜索时间
    // ——实测整个查询本来就只要 10~60 µs，而每 tick 的预算是 20 ms——
    // 换来的却是「在地形碎的地方挑一条明显更绕的路」：
    // 1024×1024 的密集城区图上，300 次随机查询平均多绕 41.9 格、最差 142 格；
    // 改成可采纳之后是平均 7.2 格、最差 62 格（再叠上 PathSmoother 是 1.8 / 46）。
    // 玩家能直接看出「他在绕远路」，而这个搜索省下来的时间谁也感觉不到。

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PushCellFast(int cell) {
        if (_rawPathLen > 0 && _rawPathBuffer[_rawPathLen - 1] == cell) return;
        if (_rawPathLen >= _rawPathBuffer.Length)
            Array.Resize(ref _rawPathBuffer, _rawPathBuffer.Length * 2);
        _rawPathBuffer[_rawPathLen++] = cell;
    }

    public bool TryFindPath(int sx, int sy, int gx, int gy, List<int> result) {
        _rawIsDirect = false;
        _rawPathLen = 0;
        var r = TryFindPathCore(sx, sy, gx, gy);

        if (r == PathResult.Found) {
            result.Clear();
            result.AddRange(new ReadOnlySpan<int>(_rawPathBuffer, 0, _rawPathLen));
            if (SmoothPaths && _h.UsesUnitWeights && !_rawIsDirect)
                PathSmoother.Smooth(_h, W, result, _smoothScratch, _smoothTurns, _smoothVia);
            return true;
        }

        if (r == PathResult.Unreachable) {
            // 不可达是抽象图连通性的证明（插入失败/CompId不同），不再做任何搜索
            result.Clear();
            return false;
        }

        // Uncertain：唯一会触发扁平兜底的分支。按设计不应发生；兜底引擎懒加载，不触发就不占内存。
        // 扁平引擎给出的本来就是最短路，不需要再折直。
        FallbackCount++;
        _fallbackFlatEngine ??= new FlatAStarEngine(_walk, W, H);
        return _fallbackFlatEngine.TryFindPath(sx, sy, gx, gy, result);
    }

    private PathResult TryFindPathCore(int sx, int sy, int gx, int gy) {
        if (_walk[sy * W + sx] != 1 || _walk[gy * W + gx] != 1) return PathResult.Unreachable;
        int s = sy * W + sx, g = gy * W + gx;
        int directOrder = _h.DirectLOrder(sx, sy, gx, gy);
        if (directOrder != 0) {
            PushCellFast(s);
            int x = sx, y = sy;
            int dx = Math.Sign(gx - sx), dy = Math.Sign(gy - sy);
            if (directOrder == 1) {
                while (x != gx) {
                    x += dx;
                    PushCellFast(y * W + x);
                }
                while (y != gy) {
                    y += dy;
                    PushCellFast(y * W + x);
                }
            }
            else {
                while (y != gy) {
                    y += dy;
                    PushCellFast(y * W + x);
                }
                while (x != gx) {
                    x += dx;
                    PushCellFast(y * W + x);
                }
            }
            _rawIsDirect = true;
            return PathResult.Found;
        }

        int c1S = _h.Cid1Of(sx, sy), c1G = _h.Cid1Of(gx, gy);
        int c2S = _h.Cid2Of(sx, sy), c2G = _h.Cid2Of(gx, gy);

        // 第一级：同cluster，有界局部A*。失败只说明cluster内部不连通（路径仍可能绕行cluster外），继续升级
        if (c1S == c1G) {
            var (x0, y0, x1, y1) = _h.ClusterBounds1(c1S);
            int n = SearchLocal(s, g, x0, y0, x1, y1);
            if (n > 0) {
                for (int i = 0; i < n; i++) PushCellFast(_pathB[i]);
                return PathResult.Found;
            }
        }

        // 第二级：同supercluster，L1抽象有界A*。失败同理不结论（路径可能借道外部supercluster），继续升级
        if (c2S == c2G) {
            int l1N = AbstractAStarL1Bounded(c2S, sx, sy, gx, gy);
            if (l1N > 0) {
                StitchL1Path(l1N, sx, sy, gx, gy);
                return PathResult.Found;
            }
        }

        // 插入失败：起点或终点够不到所在supercluster的任何L2入口。
        // c2不同 → 目标在界外，必然不可达；c2相同 → 有界搜索已证界内不连通，又出不了界，同样不可达。
        if (!InsertL2RobustFast(_insS2, c2S, sx, sy) || !InsertL2RobustFast(_insG2, c2G, gx, gy))
            return PathResult.Unreachable;

        // 连通性预检：CompId无交集即证明不可达（前提是角落入口的两条边都在图里——见PutL1的掩码修复）
        var scS = _h.L2Tables[c2S];
        var scG = _h.L2Tables[c2G];
        bool connected = false;
        for (int i = 0; i < _insS2.ECount; i++) {
            int compS = scS.CompId[_insS2.EIdx[i]];
            if (compS == 0) continue;
            for (int j = 0; j < _insG2.ECount; j++) {
                if (compS == scG.CompId[_insG2.EIdx[j]]) {
                    connected = true;
                    break;
                }
            }

            if (connected) break;
        }

        if (!connected) return PathResult.Unreachable;

        int absN2 = AbstractAStarL2Fast(sx, sy, gx, gy);
        if (absN2 == 0) return PathResult.Uncertain; // 连通性已确认却不收敛：理论上不发生

        StitchL2Path(absN2, sx, sy, gx, gy);
        return PathResult.Found;
    }

    private bool InsertL2RobustFast(InsDataL2 ins, int c2, int x, int y) {
        var sc = _h.L2Tables[c2];
        ins.ECount = 0;
        if (sc.K == 0) return false;
        ins.Cid = c2;

        int c1 = _h.Cid1Of(x, y);
        var t1 = _h.L1Tables[c1];
        int startC1X = sc.X0 / Cs1, startC1Y = sc.Y0 / Cs1;
        int numC1X = (sc.X1 - 1) / Cs1 - startC1X + 1;
        int c1X = c1 % _h.Ncx1, c1Y = c1 / _h.Ncx1;
        int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);

        int l1Base = sc.L1Offsets[localC1];
        int bw1 = t1.X1 - t1.X0, area1 = bw1 * (t1.Y1 - t1.Y0);
        int localCell = (y - t1.Y0) * bw1 + (x - t1.X0);

        Span<int> localD = stackalloc int[t1.K];

        for (int e = 0; e < t1.K; e++) {
            ushort d =
                t1.FlowDist[e * area1 + localCell];

            localD[e] =
                d == ushort.MaxValue
                    ? int.MaxValue
                    : d;
        }

        int kSc = sc.K;
        // 使用 ushort 存储最佳距离与来源 e，内存占用减半且完美对齐 SIMD 寄存器
        Span<ushort> bestD = stackalloc ushort[L2SuperClusterTable.MaxK];
        Span<ushort> bestE = stackalloc ushort[L2SuperClusterTable.MaxK];
        bestD[..kSc].Fill(0xFFFF);

        var distT = sc.L2ToL1DistT;

        // ======================== SIMD 向量化核心循环 ========================
        if (Vector256.IsHardwareAccelerated && kSc >= Vector256<ushort>.Count) {
            // AVX2 / AVX-512 (每次处理 16 个 ushort)
            int vecCount = Vector256<ushort>.Count; // 16
            int limit = kSc - (kSc % vecCount);

            for (int e = 0; e < t1.K; e++) {
                int ld = localD[e];
                if (ld == int.MaxValue) continue; // 不可达入口整行剪枝

                int rowOff = (l1Base + e) * kSc;
                var vLd = Vector256.Create((ushort)ld);
                var vE = Vector256.Create((ushort)e);

                ref ushort distTRef = ref distT[rowOff];
                ref ushort bestDRef = ref bestD[0];
                ref ushort bestERef = ref bestE[0];

                for (int j = 0; j < limit; j += vecCount) {
                    // 1. 连续加载 16 个目标入口的超簇内距离
                    var vD = Vector256.LoadUnsafe(ref distTRef, (nuint)j);

                    // 2. 饱和加法：0xFFFF + ld 依然是 0xFFFF，避免溢出环绕
                    var vSum = Vector256.AddSaturate(vD, vLd);

                    // 3. 加载当前各通道的最佳距离
                    var vCurBestD = Vector256.LoadUnsafe(ref bestDRef, (nuint)j);

                    // 4. 生成掩码：vSum < vCurBestD
                    var mask = Vector256.LessThan(vSum, vCurBestD);

                    // 5. 无分支更新距离与来源 e
                    var vNewBestD = Vector256.Min(vCurBestD, vSum);
                    var vCurBestE = Vector256.LoadUnsafe(ref bestERef, (nuint)j);
                    var vNewBestE = Vector256.ConditionalSelect(mask, vE, vCurBestE);

                    // 6. 写回栈内存
                    vNewBestD.StoreUnsafe(ref bestDRef, (nuint)j);
                    vNewBestE.StoreUnsafe(ref bestERef, (nuint)j);
                }

                // 尾部标量处理（kSc 不是 16 的倍数时）
                for (int j = limit; j < kSc; j++) {
                    ushort d = distT[rowOff + j];
                    if (d == 0xFFFF) continue;
                    int total = ld + d;
                    if (total < bestD[j]) {
                        bestD[j] = (ushort)total;
                        bestE[j] = (ushort)e;
                    }
                }
            }
        }
        else if (Vector128.IsHardwareAccelerated && kSc >= Vector128<ushort>.Count) {
            // ARM NEON / SSE2 (每次处理 8 个 ushort)
            int vecCount = Vector128<ushort>.Count; // 8
            int limit = kSc - (kSc % vecCount);

            for (int e = 0; e < t1.K; e++) {
                int ld = localD[e];
                if (ld == int.MaxValue) continue;

                int rowOff = (l1Base + e) * kSc;
                var vLd = Vector128.Create((ushort)ld);
                var vE = Vector128.Create((ushort)e);

                ref ushort distTRef = ref distT[rowOff];
                ref ushort bestDRef = ref bestD[0];
                ref ushort bestERef = ref bestE[0];

                for (int j = 0; j < limit; j += vecCount) {
                    var vD = Vector128.LoadUnsafe(ref distTRef, (nuint)j);
                    var vSum = Vector128.AddSaturate(vD, vLd);
                    var vCurBestD = Vector128.LoadUnsafe(ref bestDRef, (nuint)j);

                    var mask = Vector128.LessThan(vSum, vCurBestD);
                    var vNewBestD = Vector128.Min(vCurBestD, vSum);
                    var vCurBestE = Vector128.LoadUnsafe(ref bestERef, (nuint)j);
                    var vNewBestE = Vector128.ConditionalSelect(mask, vE, vCurBestE);

                    vNewBestD.StoreUnsafe(ref bestDRef, (nuint)j);
                    vNewBestE.StoreUnsafe(ref bestERef, (nuint)j);
                }

                for (int j = limit; j < kSc; j++) {
                    ushort d = distT[rowOff + j];
                    if (d == 0xFFFF) continue;
                    int total = ld + d;
                    if (total < bestD[j]) {
                        bestD[j] = (ushort)total;
                        bestE[j] = (ushort)e;
                    }
                }
            }
        }
        else {
            // 标量降级路径
            for (int e = 0; e < t1.K; e++) {
                int ld = localD[e];
                if (ld == int.MaxValue) continue;
                int rowOff = (l1Base + e) * kSc;
                for (int j = 0; j < kSc; j++) {
                    ushort d = distT[rowOff + j];
                    if (d == 0xFFFF) continue;
                    int total = ld + d;
                    if (total < bestD[j]) {
                        bestD[j] = (ushort)total;
                        bestE[j] = (ushort)e;
                    }
                }
            }
        }

        // 收集最终可达的 L2 入口
        for (int j = 0; j < kSc; j++) {
            if (bestD[j] < 0xFFFF) {
                ins.EIdx[ins.ECount] = j;
                ins.Ed[ins.ECount] = bestD[j];
                ins.BestL1Ent[ins.ECount] = bestE[j];
                ins.ECount++;
            }
        }

        return ins.ECount > 0;
    }


    private int AbstractAStarL2Fast(
        int sx,
        int sy,
        int gx,
        int gy) {
        int tS = NC2 * 512;
        int tG = tS + 1;

        if (_absSearchId2 == int.MaxValue) {
            Array.Clear(_aGId2);
            Array.Clear(_aClosed2);
            _absSearchId2 = 0;
        }

        _absSearchId2++;
        _hCount = 0;

        // goal entrance -> real goal cost
        Span<int> goalCost =
            stackalloc int[L2SuperClusterTable.MaxK];

        goalCost.Fill(int.MaxValue);

        for (int e = 0; e < _insG2.ECount; e++)
            goalCost[_insG2.EIdx[e]] = _insG2.Ed[e];

        // virtual start
        _aG2[tS] = 0;
        _aGId2[tS] = _absSearchId2;
        _aCf2[tS] = -1;

        int h0 = Heuristic(sx, sy, gx, gy);

        HpPush(tS, h0, h0);

        while (_hCount > 0) {
            int u = HpPop(out _);

            if (_aClosed2[u] == _absSearchId2)
                continue;

            _aClosed2[u] = _absSearchId2;

            int gu = _aG2[u];

            // virtual goal 真正被 pop，搜索才结束
            if (u == tG) {
                int cnt = 0;

                for (int p = tG;
                     p != -1;
                     p = _aCf2[p]) {
                    _absPath2[cnt++] = p;
                }

                Array.Reverse(_absPath2, 0, cnt);

                return cnt;
            }

            // virtual start
            if (u == tS) {
                for (int e = 0; e < _insS2.ECount; e++) {
                    RelaxL2Fast(
                        u,
                        gu,
                        (_insS2.Cid << 9) | _insS2.EIdx[e],
                        _insS2.Ed[e],
                        gx,
                        gy);
                }

                continue;
            }

            int c = u >> 9;
            int i = u & 511;

            // 当前 entrance -> real goal
            if (c == _insG2.Cid) {
                int cost = goalCost[i];

                if (cost != int.MaxValue) {
                    RelaxL2Goal(
                        u,
                        gu,
                        tG,
                        cost);
                }
            }

            var sc = _h.L2Tables[c];

            // 同超簇前驱已按最短距离闭包松弛过全部入口；三角不等式保证再展开簇内边不会改善代价。
            int pred2 = _aCf2[u];
            if (pred2 < 0 || pred2 >= NC2 * 512 || (pred2 >> 9) != c) {
                int start = sc.AdjOffset[i];
                int end = sc.AdjOffset[i + 1];
                for (int idx = start; idx < end; idx++) {
                    int j = sc.AdjTarget[idx];
                    int cost = sc.AdjWeight[idx];
                    RelaxL2Fast(u, gu, (c << 9) | j, cost, gx, gy);
                }
            }

            // supercluster 边界
            long bp = _h.BoundaryPartner[u];

            int partner0 = (int)bp;

            if (partner0 >= 0) {
                RelaxL2Fast(
                    u,
                    gu,
                    partner0,
                    1,
                    gx,
                    gy);
            }

            int partner1 = (int)(bp >> 32);

            if (partner1 >= 0) {
                RelaxL2Fast(
                    u,
                    gu,
                    partner1,
                    1,
                    gx,
                    gy);
            }
        }
        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL2Fast(int u, int gu, int v, int cost, int gx, int gy) {
        if (_aClosed2[v] == _absSearchId2) return;
        int currentG = (_aGId2[v] == _absSearchId2) ? _aG2[v] : int.MaxValue;
        int ng = gu + cost;

        if (ng < currentG) {
            _aG2[v] = ng;
            _aGId2[v] = _absSearchId2;
            _aCf2[v] = u;

            int pos = _h.FlatPos2[v];
            int hv = Heuristic(pos >> 16, pos & 0xFFFF, gx, gy);
            HpPush(v, ng + hv, hv);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL2Goal(
        int u,
        int gu,
        int tG,
        int cost) {
        int currentG =
            (_aGId2[tG] == _absSearchId2)
                ? _aG2[tG]
                : int.MaxValue;

        int ng = gu + cost;

        if (ng >= currentG)
            return;

        _aG2[tG] = ng;
        _aGId2[tG] = _absSearchId2;
        _aCf2[tG] = u;

        // virtual goal 的 heuristic = 0
        HpPush(tG, ng, 0);
    }

    private int AbstractAStarL1Bounded(int c2, int sx, int sy, int gx, int gy) {
        var sc = _h.L2Tables[c2];
        int startC1X = sc.X0 / Cs1, endC1X = (sc.X1 - 1) / Cs1;
        int startC1Y = sc.Y0 / Cs1, endC1Y = (sc.Y1 - 1) / Cs1;
        _boundedStartC1X = startC1X;
        _boundedStartC1Y = startC1Y;
        _boundedWidthC1 = endC1X - startC1X + 1;
        for (int cy = startC1Y; cy <= endC1Y; cy++)
        for (int cx = startC1X; cx <= endC1X; cx++)
            _boundedCid[(cy - startC1Y) * _boundedWidthC1 + cx - startC1X] = cy * _h.Ncx1 + cx;

        int tS = 16 * L1ClusterTable.MaxK, tG = tS + 1;
        if (_absSearchId1 == int.MaxValue) {
            Array.Clear(_aGId1);
            Array.Clear(_aClosed1);
            _absSearchId1 = 0;
        }

        _absSearchId1++;
        _hCount = 0;

        _aG1[tS] = 0;
        _aGId1[tS] = _absSearchId1;
        _aCf1[tS] = -1;

        int c1S = _h.Cid1Of(sx, sy), c1G = _h.Cid1Of(gx, gy);
        var t1S = _h.L1Tables[c1S];
        var t1G = _h.L1Tables[c1G];
        int bwS = t1S.X1 - t1S.X0, areaS = bwS * (t1S.Y1 - t1S.Y0);
        int bwG = t1G.X1 - t1G.X0, areaG = bwG * (t1G.Y1 - t1G.Y0);
        int localS = (sy - t1S.Y0) * bwS + (sx - t1S.X0);
        int localG = (gy - t1G.Y0) * bwG + (gx - t1G.X0);

        int h0 = Heuristic(sx, sy, gx, gy);
        HpPush(tS, h0, h0);

        while (_hCount > 0) {
            int u = HpPop(out _);
            if (_aClosed1[u] == _absSearchId1) continue;
            _aClosed1[u] = _absSearchId1;

            int gu = _aG1[u];

            if (u == tS) {
                for (int e = 0; e < t1S.K; e++) {
                    ushort d =
                        t1S.FlowDist[e * areaS + localS];

                    if (d == ushort.MaxValue)
                        continue;

                    RelaxL1(
                        u,
                        gu,
                        BoundedNode(c1S, e),
                        d,
                        gx,
                        gy);
                }
            }
            else if (u == tG) {
                int cnt = 0;

                for (int p = tG; p != -1; p = _aCf1[p])
                    _absPath1[cnt++] = p;

                Array.Reverse(_absPath1, 0, cnt);

                return cnt;
            }
            else {
                int c = _boundedCid[u >> 7], i = u & 127;

                if (c == c1G) {
                    ushort goalDist =
                        t1G.FlowDist[i * areaG + localG];

                    if (goalDist != ushort.MaxValue) {
                        RelaxL1Goal(
                            u,
                            gu,
                            tG,
                            goalDist);
                    }
                }

                var t1 = _h.L1Tables[c];
                int pred1 = _aCf1[u];
                if (pred1 < 0 || pred1 >= 16 * L1ClusterTable.MaxK || (pred1 >> 7) != (u >> 7)) {
                    for (int j = 0; j < t1.K; j++) {
                        if (j == i) continue;
                        ushort d = t1.Dist[i * t1.K + j];
                        if (d != 0xFFFF) RelaxL1(u, gu, (u & ~127) | j, d, gx, gy);
                    }
                }

                // 角落入口的两条边逐条走，偏移按边现算
                int mask = t1.Sides[i];
                for (int sb = 0; sb < 4; sb++) {
                    if ((mask & (1 << sb)) == 0) continue;
                    int nc = _h.NeighborCid1(c, (Side)sb);
                    if (nc < 0) continue;
                    int ncx = nc % _h.Ncx1, ncy = nc / _h.Ncx1;
                    if (ncx < startC1X || ncx > endC1X || ncy < startC1Y || ncy > endC1Y) continue;
                    int oppSide = (sb + 2) & 3;
                    int off = (sb & 1) == 0 ? t1.Lx[i] : t1.Ly[i];
                    int m = _h.L1Tables[nc].Slot[oppSide * 32 + off];
                    if (m >= 0) RelaxL1(u, gu, BoundedNode(nc, m), 1, gx, gy);
                }
            }
        }

        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int BoundedNode(int c, int i) {
        int cx = c % _h.Ncx1, cy = c / _h.Ncx1;
        return (((cy - _boundedStartC1Y) * _boundedWidthC1 + cx - _boundedStartC1X) << 7) | i;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL1(int u, int gu, int v, int cost, int gx, int gy) {
        if (_aClosed1[v] == _absSearchId1) return;
        int currentG = (_aGId1[v] == _absSearchId1) ? _aG1[v] : int.MaxValue;
        int ng = gu + cost;

        if (ng >= currentG) return;
        _aG1[v] = ng;
        _aGId1[v] = _absSearchId1;
        _aCf1[v] = u;

        var t1 = _h.L1Tables[_boundedCid[v >> 7]];
        int i = v & 127;
        int vx = t1.Gx[i], vy = t1.Gy[i];
        int hv = Heuristic(vx, vy, gx, gy);
        HpPush(v, ng + hv, hv);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL1Goal(
        int u,
        int gu,
        int tG,
        int cost) {
        if (_aClosed1[tG] == _absSearchId1)
            return;

        int currentG =
            (_aGId1[tG] == _absSearchId1)
                ? _aG1[tG]
                : int.MaxValue;

        int ng = gu + cost;

        if (ng >= currentG)
            return;

        _aG1[tG] = ng;
        _aGId1[tG] = _absSearchId1;
        _aCf1[tG] = u;

        HpPush(tG, ng, 0);
    }

    private void StitchL2Path(int absN2, int sx, int sy, int gx, int gy) {
        PushCellFast(sy * W + sx);

        for (int k = 1; k < absN2; k++) {
            int cur2 = _absPath2[k], prev2 = _absPath2[k - 1];

            if (cur2 == NC2 * 512 + 1) {
                int lastL2Idx = prev2 & 511;
                var sc = _h.L2Tables[_insG2.Cid];
                int c1G = _h.Cid1Of(gx, gy);
                int bestE = -1;
                for (int e = 0; e < _insG2.ECount; e++)
                    if (_insG2.EIdx[e] == lastL2Idx) {
                        bestE = _insG2.BestL1Ent[e];
                        break;
                    }

                if (bestE >= 0) {
                    int totalL1 = sc.TotalL1Nodes;
                    int startC1X = sc.X0 / Cs1, startC1Y = sc.Y0 / Cs1;
                    int numC1X = (sc.X1 - 1) / Cs1 - startC1X + 1;
                    int c1X = c1G % _h.Ncx1, c1Y = c1G / _h.Ncx1;
                    int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
                    int targetFlat = sc.L1Offsets[localC1] + bestE;
                    int rootFlat = sc.L2EntToFlatL1[lastL2Idx];

                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length) {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[lastL2Idx * totalL1 + currFlat];
                    }

                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = hopLen - 1; h > 0; h--) {
                        int u = _hopChain[h], v = _hopChain[h - 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushCellFast(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }

                    AppendFlowPathReversed(_h.L1Tables[c1G], bestE, gx, gy);
                }
            }
            else if (prev2 == NC2 * 512) {
                int firstL2Idx = cur2 & 511;
                var sc = _h.L2Tables[_insS2.Cid];
                int c1S = _h.Cid1Of(sx, sy);
                int bestE = -1;
                for (int e = 0; e < _insS2.ECount; e++)
                    if (_insS2.EIdx[e] == firstL2Idx) {
                        bestE = _insS2.BestL1Ent[e];
                        break;
                    }

                if (bestE >= 0) {
                    AppendFlowPath(_h.L1Tables[c1S], bestE, sx, sy);

                    int totalL1 = sc.TotalL1Nodes;
                    int startC1X = sc.X0 / Cs1, startC1Y = sc.Y0 / Cs1;
                    int numC1X = (sc.X1 - 1) / Cs1 - startC1X + 1;
                    int c1X = c1S % _h.Ncx1, c1Y = c1S / _h.Ncx1;
                    int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
                    int targetFlat = sc.L1Offsets[localC1] + bestE;
                    int rootFlat = sc.L2EntToFlatL1[firstL2Idx];

                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length) {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[firstL2Idx * totalL1 + currFlat];
                    }

                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = 0; h < hopLen - 1; h++) {
                        int u = _hopChain[h], v = _hopChain[h + 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushCellFast(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }
                }
            }
            else {
                int c2A = prev2 >> 9, i2A = prev2 & 511;
                int c2B = cur2 >> 9, i2B = cur2 & 511;

                if (c2A == c2B) {
                    var sc = _h.L2Tables[c2A];
                    int totalL1 = sc.TotalL1Nodes;
                    int targetFlat = sc.L2EntToFlatL1[i2B];
                    int rootFlat = sc.L2EntToFlatL1[i2A];

                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length) {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[i2A * totalL1 + currFlat];
                    }

                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = hopLen - 1; h > 0; h--) {
                        int u = _hopChain[h], v = _hopChain[h - 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushCellFast(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }
                }
                else {
                    var scB = _h.L2Tables[c2B];
                    int c1B = scB.L1Cid[i2B], e1B = scB.L1EntIdx[i2B];
                    var t1B = _h.L1Tables[c1B];
                    PushCellFast(t1B.Gy[e1B] * W + t1B.Gx[e1B]);
                }
            }
        }
    }

    private void StitchL1Path(int absN1, int sx, int sy, int gx, int gy) {
        PushCellFast(sy * W + sx);

        for (int k = 1; k < absN1; k++) {
            int cur = _absPath1[k], prev = _absPath1[k - 1];

            if (cur == 16 * L1ClusterTable.MaxK + 1) {
                int lastEntIdx = prev & 127;
                int c1 = _boundedCid[prev >> 7];
                var t = _h.L1Tables[c1];
                AppendFlowPathReversed(t, lastEntIdx, gx, gy);
            }
            else if (prev == 16 * L1ClusterTable.MaxK) {
                int firstEntIdx = cur & 127;
                int c1 = _boundedCid[cur >> 7];
                var t = _h.L1Tables[c1];
                AppendFlowPath(t, firstEntIdx, sx, sy);
            }
            else {
                int cA = _boundedCid[prev >> 7], iA = prev & 127;
                int cB = _boundedCid[cur >> 7], iB = cur & 127;
                if (cA == cB) {
                    var t = _h.L1Tables[cA];
                    AppendFlowPath(t, iB, t.Gx[iA], t.Gy[iA]);
                }
                else {
                    var t = _h.L1Tables[cB];
                    PushCellFast(t.Gy[iB] * W + t.Gx[iB]);
                }
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void AppendFlowPath(L1ClusterTable t, int targetEntIdx, int startGx, int startGy) {
        int bw = t.X1 - t.X0;
        int area = bw * (t.Y1 - t.Y0);
        int targetLocal = t.Ly[targetEntIdx] * bw + t.Lx[targetEntIdx];
        int currX = startGx, currY = startGy;
        int currLocal = (currY - t.Y0) * bw + (currX - t.X0);

        int safety = 0;
        while (currLocal != targetLocal && safety++ < 4096) {
            if (!t.TryGetDirection(targetEntIdx, currLocal, area, out Dir d)) break;
            switch (d) {
                case Dir.Up: currY--; break;
                case Dir.Down: currY++; break;
                case Dir.Left: currX--; break;
                case Dir.Right: currX++; break;
            }

            PushCellFast(currY * W + currX);
            currLocal = (currY - t.Y0) * bw + (currX - t.X0);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void AppendFlowPathReversed(L1ClusterTable t, int entIdx, int targetGx, int targetGy) {
        int bw = t.X1 - t.X0;
        int area = bw * (t.Y1 - t.Y0);
        int entLocal = t.Ly[entIdx] * bw + t.Lx[entIdx];
        int currX = targetGx, currY = targetGy;
        int currLocal = (currY - t.Y0) * bw + (currX - t.X0);

        int count = 0;
        _chain[count++] = currY * W + currX;

        int safety = 0;
        while (currLocal != entLocal && safety++ < 4096) {
            if (!t.TryGetDirection(entIdx, currLocal, area, out Dir d)) break;
            switch (d) {
                case Dir.Up: currY--; break;
                case Dir.Down: currY++; break;
                case Dir.Left: currX--; break;
                case Dir.Right: currX++; break;
            }

            _chain[count++] = currY * W + currX;
            currLocal = (currY - t.Y0) * bw + (currX - t.X0);
        }

        for (int i = count - 1; i >= 0; i--) {
            PushCellFast(_chain[i]);
        }
    }

    // 局部A*：cluster内局部坐标索引（最大32×32=1024格），不再占用全图数组
    private int SearchLocal(int s, int g, int x0, int y0, int x1, int y1) {
        if (_walk[s] != 1 || _walk[g] != 1) return 0;
        int bw = x1 - x0, bh = y1 - y0;
        if (_localSearchId == int.MaxValue) {
            Array.Clear(_lGId);
            Array.Clear(_lClosed);
            _localSearchId = 0;
        }

        _localSearchId++;
        _hCount = 0;

        int lsx = s % W - x0, lsy = s / W - y0, lgx = g % W - x0, lgy = g / W - y0;
        int ls = lsy * bw + lsx, lg = lgy * bw + lgx;
        _lG[ls] = 0;
        _lGId[ls] = _localSearchId;
        _lParent[ls] = -2;

        int h0 = Heuristic(lsx, lsy, lgx, lgy);
        HpPush(ls, h0, h0);

        while (_hCount > 0) {
            int u = HpPop(out _);
            if (_lClosed[u] == _localSearchId) continue;
            _lClosed[u] = _localSearchId;

            if (u == lg) {
                int n = 0;
                for (int p = lg;; p = _lParent[p]) {
                    _pathB[n++] = (y0 + p / bw) * W + (x0 + p % bw);
                    if (p == ls) break;
                }

                Array.Reverse(_pathB, 0, n);
                return n;
            }

            int gu = _lG[u], ux = u % bw, uy = u / bw;
            TryLocalStep(u, gu, ux + 1, uy, x0, y0, bw, bh, lgx, lgy);
            TryLocalStep(u, gu, ux - 1, uy, x0, y0, bw, bh, lgx, lgy);
            TryLocalStep(u, gu, ux, uy + 1, x0, y0, bw, bh, lgx, lgy);
            TryLocalStep(u, gu, ux, uy - 1, x0, y0, bw, bh, lgx, lgy);
        }

        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void TryLocalStep(int u, int gu, int vx, int vy, int x0, int y0, int bw, int bh, int gx, int gy) {
        if (vx < 0 || vy < 0 || vx >= bw || vy >= bh) return;
        int v = vy * bw + vx;
        if (_walk[x0 + vx + (y0 + vy) * W] != 1 || _lClosed[v] == _localSearchId) return;
        int ng = gu + 1;
        int currentG = (_lGId[v] == _localSearchId) ? _lG[v] : int.MaxValue;
        if (ng < currentG) {
            _lG[v] = ng;
            _lGId[v] = _localSearchId;
            _lParent[v] = u;
            int hv = Heuristic(vx, vy, gx, gy);
            HpPush(v, ng + hv, hv);
        }
    }
}

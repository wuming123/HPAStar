//QueryContext2Level.cs
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;

namespace HPAStar;

public sealed partial class QueryContext2Level
{
    private const int Cs1 = HpaStar2Level.Cs1;

    private readonly HpaStar2Level _h;
    private readonly int W, H, NC2;
    private readonly byte[] _walk;
    private FlatAStarEngine? _fallbackFlatEngine;
    /// <summary>Use the spatially grouped L2 lower bound on mixed-cost maps.</summary>
    public bool UseLowerBoundHeuristic { get; set; } = Environment.GetEnvironmentVariable("HPA_LOWER_BOUND") != "0";
    /// <summary>Minimum Manhattan distance for the auxiliary search; 0 forces it on short
    /// cross-cluster queries too. Local queries keep their existing fast paths.</summary>
    public int LowerBoundMinimumDistance { get; set; } = HpaStar2Level.Cs2;
    private L2LowerBoundSearch? _lowerSearch;
    private L2LowerBoundGraph? _queryLowerGraph;
    private int _queryMinimumCost;
    private bool _useAdvancedHeuristic;
    internal long TicksLowerBound;
    internal int LowerBoundComputations => _lowerSearch?.Computations ?? 0;

    private int _absSearchId2, _absSearchId1, _localSearchId;
    private readonly int[] _lParent = new int[Cs1 * Cs1];
    private readonly int[] _lG = new int[Cs1 * Cs1];
    private readonly int[] _lGId = new int[Cs1 * Cs1];
    private readonly int[] _lClosed = new int[Cs1 * Cs1];
    private readonly int[] _pathB = new int[Cs1 * Cs1];

    private long[] _heap = Array.Empty<long>();
    private int _hCount;

    private int[] _aG2 = Array.Empty<int>(), _aCf2 = Array.Empty<int>(), _absPath2 = Array.Empty<int>();
    private int[] _heapIdx2 = Array.Empty<int>();
    private int[] _scStamp = Array.Empty<int>();

    private static int _heuristicWeightPercent = 105;
    /// <summary>查询侧加权 A* 的启发式倍数（百分比，最小 100）；100 为抽象图严格最优，105 = 1.05。</summary>
    public static int HeuristicWeightPercent
    {
        get => _heuristicWeightPercent;
        set
        {
            if (value < 100) throw new ArgumentOutOfRangeException(nameof(value), "HeuristicWeightPercent must be >= 100.");
            _heuristicWeightPercent = value;
        }
    }
    private readonly InsDataL2 _insS2 = new(), _insG2 = new();
    private int _cachedGoalCell = -1;
    private long _cachedGoalRevision;

    private int[] _aG1 = Array.Empty<int>(), _aGId1 = Array.Empty<int>(), _aCf1 = Array.Empty<int>(), _absPath1 = Array.Empty<int>();
    private int[] _aClosed1 = Array.Empty<int>();

    private readonly int[] _boundedCid = new int[16];
    private int _boundedStartC1X, _boundedStartC1Y, _boundedWidthC1;

    private int[] _rawPathBuffer = Array.Empty<int>();
    private int _rawPathLen;

    // 逐格记录转折点。_turnSeg[k] 是从第 k 个转折点到下一个的步数，_turnCost[k] 是起点到该转折点的累计代价。
    private int[] _turnBuf = Array.Empty<int>();
    private int[] _turnSeg = Array.Empty<int>();
    private int[] _turnCost = Array.Empty<int>();
    private int _turnCount;
    private int _turnLastCell;
    private int _turnLastDelta;
    private bool _turnHasDelta;
    private int _turnSegSteps;
    private int _turnCumCost;

    /// <summary>回归时记录原始路径，用于逐格校验拼接和平滑。</summary>
    internal static bool KeepRawForTest;

    private readonly List<int> _smoothTurns = new();
    public const bool SmoothPaths = true;

    private readonly int[] _hopChain = new int[2056];
    private readonly int[] _chain = new int[4100];

    public int FallbackCount { get; private set; }
    internal long TicksInsert, TicksComp, TicksAStarL2, TicksStitch, TicksSmooth;
    internal long L2PopsEntry, L2PopsExit, L2Pushes, L2InnerEdges;
    // 记录 L2 簇内松弛的耗时和工作量。
    internal static bool PerfTicks;
    internal long TicksL2Intra;
    internal long L2Searches;

    // 复现回退时输出 L2 抽象搜索状态。
    internal static bool DebugAbs;

    internal QueryContext2Level(HpaStar2Level h)
    {
        _h = h;
        W = h.W;
        H = h.H;
        NC2 = h.Nc2;
        _walk = h.Walk;
        Ensure();
    }

    private void Ensure()
    {
        int an2 = NC2 * 512 + 2;
        if (_aG2.Length < an2)
        {
            _aG2 = new int[an2];
            _aCf2 = new int[an2];
            _absPath2 = new int[an2];
            _heapIdx2 = new int[an2];
        }
        if (_scStamp.Length < NC2)
        {
            _scStamp = new int[NC2];
        }

        int an1 = 16 * L1ClusterTable.MaxK + 2;
        if (_aG1.Length < an1)
        {
            _aG1 = new int[an1];
            _aGId1 = new int[an1];
            _aCf1 = new int[an1];
            _aClosed1 = new int[an1];
            _absPath1 = new int[an1];
        }

        int maxHeap = 4 * Math.Max(an2, 4 * (16 * L1ClusterTable.MaxK + 2) + Cs1 * Cs1) + 4;
        if (_heap.Length < maxHeap)
            _heap = new long[maxHeap];

        // 拐点数组按需扩容，完整原始路径由回归模式记录。
        if (_turnBuf.Length == 0)
        {
            _turnBuf = new int[4096];
            _turnSeg = new int[4096];
            _turnCost = new int[4096];
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Heuristic(int ax, int ay, int bx, int by) => Math.Abs(ax - bx) + Math.Abs(ay - by);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int CostHeuristic(int ax, int ay, int bx, int by) => Heuristic(ax, ay, bx, by) * _h.MinimumCost;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int WeightedDistance(int distance) => HeuristicWeightPercent == 100
        ? distance : (int)((long)distance * HeuristicWeightPercent / 100);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int L2Heuristic(int node, int geometricDistance)
    {
        int distance = geometricDistance * _queryMinimumCost;
        if (_queryLowerGraph != null)
        {
            int bound = _lowerSearch!.Bound(_queryLowerGraph.NodeGroup[node]);
            if (bound != int.MaxValue && bound > distance) distance = bound;
        }
        return WeightedDistance(distance);
    }

    public bool TryFindPath(int sx, int sy, int gx, int gy, List<int> result)
    {
        int s = sy * W + sx, g = gy * W + gx;
        if (_walk[s] == 0 || _walk[g] == 0)
        {
            result.Clear();
            return false;
        }
        if (s == g)
        {
            CollectionsMarshal.SetCount(result, 1);
            CollectionsMarshal.AsSpan(result)[0] = s;
            return true;
        }

        int directOrder = _h.DirectLOrder(sx, sy, gx, gy);
        if (directOrder != 0)
        {
            int countX = Math.Abs(gx - sx);
            int countY = Math.Abs(gy - sy);
            CollectionsMarshal.SetCount(result, countX + countY + 1);
            ref int dst = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(result));
            dst = s;
            int cur = s;
            int idx = 1;
            if (directOrder == 1)
            {
                int stepX = gx >= sx ? 1 : -1;
                for (int i = 0; i < countX; i++) { cur += stepX; Unsafe.Add(ref dst, idx++) = cur; }
                int stepY = gy >= sy ? W : -W;
                for (int i = 0; i < countY; i++) { cur += stepY; Unsafe.Add(ref dst, idx++) = cur; }
            }
            else
            {
                int stepY = gy >= sy ? W : -W;
                for (int i = 0; i < countY; i++) { cur += stepY; Unsafe.Add(ref dst, idx++) = cur; }
                int stepX = gx >= sx ? 1 : -1;
                for (int i = 0; i < countX; i++) { cur += stepX; Unsafe.Add(ref dst, idx++) = cur; }
            }
            return true;
        }

        ResetTurns();
        var r = TryFindPathCore(sx, sy, gx, gy, s, g);
        if (r == PathResult.Found)
        {
            FinishTurns();
            int rawLen = TotalRawLen();
            if (SmoothPaths && rawLen > 3)
            {
                bool perf = PerfTicks;
                long ts = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                PathSmoother.SmoothTurns(_h, W, _turnBuf.AsSpan(0, _turnCount), _turnSeg.AsSpan(0, _turnCount), _turnCost.AsSpan(0, _turnCount), rawLen, result);
                if (perf) TicksSmooth += System.Diagnostics.Stopwatch.GetTimestamp() - ts;
            }
            else
            {
                PathSmoother.RebuildPath(W, _turnBuf.AsSpan(0, _turnCount), _turnSeg.AsSpan(0, _turnCount), rawLen, result);
            }

            if (KeepRawForTest) VerifyTurnFusion(sx, sy, gx, gy, result);
            return true;
        }
        if (r == PathResult.Unreachable)
        {
            result.Clear();
            return false;
        }
        FallbackCount++;
        _fallbackFlatEngine ??= new FlatAStarEngine(_walk, W, H);
        return _fallbackFlatEngine.TryFindPath(sx, sy, gx, gy, result);
    }

    private PathResult TryFindPathCore(int sx, int sy, int gx, int gy, int s, int g)
    {

        int c1S = _h.Cid1Of(sx, sy), c1G = _h.Cid1Of(gx, gy);
        int c2S = _h.Cid2Of(sx, sy), c2G = _h.Cid2Of(gx, gy);

        if (c1S == c1G)
        {
            var t1 = _h.L1Tables[c1S];
            int bw = t1.X1 - t1.X0;
            int localS = (sy - t1.Y0) * bw + (sx - t1.X0);
            int localG = (gy - t1.Y0) * bw + (gx - t1.X0);
            int k1 = t1.K;

            bool canReachInside = true;
            bool sHasEnt = false, gHasEnt = false;
            int minViaCost = int.MaxValue;
            int bestViaEnt = -1;
            int minStartExit = int.MaxValue;
            int minGoalExit = int.MaxValue;
            byte walkS = _walk[s];

            if (k1 > 0)
            {
                var startDistances = EntranceDistances(t1, localS);
                var goalDistances = EntranceDistances(t1, localG);
                var entDist = t1.Dist;

                for (int e = 0; e < k1; e++)
                {
                    ushort dS = startDistances[e];
                    ushort dG = goalDistances[e];
                    bool sOk = dS != ushort.MaxValue;
                    bool gOk = dG != ushort.MaxValue;
                    sHasEnt |= sOk;
                    gHasEnt |= gOk;
                    if (sOk != gOk)
                    {
                        canReachInside = false;
                    }
                    else if (sOk)
                    {
                        int costSE = dS - walkS + entDist[e * k1 + e];
                        if (costSE < minStartExit) minStartExit = costSE;
                        if (dG < minGoalExit) minGoalExit = dG;
                        int viaCost = costSE + dG;
                        if (viaCost < minViaCost)
                        {
                            minViaCost = viaCost;
                            bestViaEnt = e;
                        }
                    }
                }
            }

            if (canReachInside)
            {
                int hSG = Heuristic(sx, sy, gx, gy);
                int minGlobalCost = hSG * _h.MinimumCost;
                int outLowerBound = (sHasEnt && gHasEnt)
                    ? minStartExit + minGoalExit + 2 * _h.MinimumCost
                    : int.MaxValue;

                if (t1.IsOpenUniform)
                {
                    int localCost = hSG * t1.UniformCost;
                    if (localCost > outLowerBound)
                    {
                        int l1N = AbstractAStarL1Bounded(c2S, sx, sy, gx, gy, localCost);
                        if (l1N > 0)
                        {
                            StitchL1Path(l1N, sx, sy, gx, gy);
                            return PathResult.Found;
                        }
                    }
                    PushDirectL(s, sx, sy, gx, gy);
                    return PathResult.Found;
                }

                // 经入口的代价达到全局曼哈顿下界时，可直接拼接两段流场。
                if (bestViaEnt >= 0 && minViaCost == minGlobalCost)
                {
                    int ex = t1.Gx[bestViaEnt], ey = t1.Gy[bestViaEnt];
                    if (Heuristic(sx, sy, ex, ey) + Heuristic(ex, ey, gx, gy) == hSG)
                    {
                        PushPathCell(s);
                        AppendFlowPath(t1, bestViaEnt, sx, sy);
                        AppendFlowPathReversed(t1, bestViaEnt, gx, gy);
                        return PathResult.Found;
                    }
                }

                int n = SearchLocal(s, g, t1.X0, t1.Y0, t1.X1, t1.Y1, minViaCost, out int localCost2);
                if (n > 0)
                {
                    if (localCost2 > outLowerBound)
                    {
                        int l1N = AbstractAStarL1Bounded(c2S, sx, sy, gx, gy, localCost2);
                        if (l1N > 0)
                        {
                            StitchL1Path(l1N, sx, sy, gx, gy);
                            return PathResult.Found;
                        }
                    }
                    for (int i = 0; i < n; i++) PushPathCell(_pathB[i]);
                    return PathResult.Found;
                }
                if (!sHasEnt || !gHasEnt)
                    return PathResult.Unreachable;
            }
            else if (!sHasEnt || !gHasEnt)
            {
                return PathResult.Unreachable;
            }
        }

        if (c2S == c2G)
        {
            int l1N = AbstractAStarL1Bounded(c2S, sx, sy, gx, gy);
            if (l1N > 0)
            {
                StitchL1Path(l1N, sx, sy, gx, gy);
                return PathResult.Found;
            }
        }

        bool perf = PerfTicks;
        long ts0 = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
        if (!InsertL2RobustFast(_insS2, c2S, sx, sy, isStart: true) ||
            !InsertL2Goal(c2G, gx, gy, g))
        {
            if (perf) TicksInsert += System.Diagnostics.Stopwatch.GetTimestamp() - ts0;
            return PathResult.Unreachable;
        }
        long ts1 = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
        if (perf) TicksInsert += ts1 - ts0;

        var scS = _h.L2Tables[c2S];
        var scG = _h.L2Tables[c2G];

        FilterInsByComponents(_insS2, scS, _insG2, scG);
        if (_insS2.ECount == 0) return PathResult.Unreachable;

        long ts2 = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
        if (perf) TicksComp += ts2 - ts1;
        if (DebugAbs)
            Console.WriteLine($"    [stage] c1S={c1S} c1G={c1G} c2S={c2S} c2G={c2G} insS={_insS2.ECount} insG={_insG2.ECount}");

        int absN2 = AbstractAStarL2Fast(sx, sy, gx, gy);
        long ts3 = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
        if (perf) TicksAStarL2 += ts3 - ts2;
        if (absN2 == 0) return PathResult.Uncertain;

        StitchL2Path(absN2, sx, sy, gx, gy);
        if (perf) TicksStitch += System.Diagnostics.Stopwatch.GetTimestamp() - ts3;
        return PathResult.Found;
    }

    private static void FilterInsByComponents(
        InsDataL2 a, L2SuperClusterTable sa, InsDataL2 b, L2SuperClusterTable sb)
    {
        int write = 0;
        for (int i = 0; i < a.ECount; i++)
        {
            int ca = sa.CompId[a.EIdx[i]];
            if (ca == 0) continue;
            bool match = false;
            for (int j = 0; j < b.ECount; j++)
            {
                if (ca == sb.CompId[b.EIdx[j]])
                {
                    match = true;
                    break;
                }
            }
            if (!match) continue;
            a.EIdx[write] = a.EIdx[i];
            a.Ed[write] = a.Ed[i];
            a.BestL1Ent[write] = a.BestL1Ent[i];
            write++;
        }
        a.ECount = write;
    }

    private bool InsertL2Goal(int c2, int x, int y, int cell)
    {
        long revision = _h.NavigationRevision;
        if (_cachedGoalCell != cell || _cachedGoalRevision != revision)
        {
            InsertL2RobustFast(_insG2, c2, x, y, isStart: false);
            _cachedGoalCell = cell;
            _cachedGoalRevision = revision;
        }
        // Only the start's insertion is filtered by the query's components.
        return _insG2.ECount != 0;
    }

    private bool InsertL2RobustFast(InsDataL2 ins, int c2, int x, int y, bool isStart)
    {
        var sc = _h.L2Tables[c2];
        ins.ECount = 0;
        if (sc.K == 0) return false;
        ins.Cid = c2;

        int c1 = _h.Cid1Of(x, y);
        var t1 = _h.L1Tables[c1];
        if (t1.K == 0) return false;

        int startC1X = sc.X0 >> 5, startC1Y = sc.Y0 >> 5;
        int numC1X = ((sc.X1 - 1) >> 5) - startC1X + 1;
        int c1X = c1 % _h.Ncx1, c1Y = c1 / _h.Ncx1;
        int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
        int l1Base = sc.L1Offsets[localC1];

        int bw1 = t1.X1 - t1.X0;
        int localCell = (y - t1.Y0) * bw1 + (x - t1.X0);
        var endpointDistances = EntranceDistances(t1, localCell);

        int kSc = sc.K;
        Span<int> bestD = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> bestE = stackalloc int[L2SuperClusterTable.MaxK];
        bestD[..kSc].Fill(int.MaxValue);

        if (Vector256.IsHardwareAccelerated && kSc >= Vector256<int>.Count)
        {
            int vecCount = Vector256<int>.Count;
            int limit = kSc - (kSc % vecCount);
            for (int e = 0; e < t1.K; e++)
            {
                ushort ld = endpointDistances[e];
                if (ld == ushort.MaxValue) continue;
                int rowOff = (l1Base + e) * kSc;
                var vLd = Vector256.Create((int)ld);
                var vE = Vector256.Create(e);
                ref int bestDRef = ref bestD[0];
                ref int bestERef = ref bestE[0];

                for (int j = 0; j < limit; j += vecCount)
                {
                    var vD = sc.ReadDistances256(rowOff + j);
                    var unreachable = Vector256.Equals(vD, Vector256.Create(int.MaxValue));
                    var reachableD = Vector256.ConditionalSelect(unreachable, Vector256<int>.Zero, vD);
                    var vSum = Vector256.ConditionalSelect(unreachable, Vector256.Create(int.MaxValue), reachableD + vLd);
                    var vCurBestD = Vector256.LoadUnsafe(ref bestDRef, (nuint)j);
                    var mask = Vector256.LessThan(vSum, vCurBestD);
                    var vNewBestD = Vector256.Min(vCurBestD, vSum);
                    var vCurBestE = Vector256.LoadUnsafe(ref bestERef, (nuint)j);
                    var vNewBestE = Vector256.ConditionalSelect(mask, vE, vCurBestE);
                    vNewBestD.StoreUnsafe(ref bestDRef, (nuint)j);
                    vNewBestE.StoreUnsafe(ref bestERef, (nuint)j);
                }
                for (int j = limit; j < kSc; j++)
                {
                    int d = sc.ReadDistance(rowOff + j);
                    if (d == int.MaxValue) continue;
                    int total = ld + d;
                    if (total < bestD[j])
                    {
                        bestD[j] = total;
                        bestE[j] = e;
                    }
                }
            }
        }
        else if (Vector128.IsHardwareAccelerated && kSc >= Vector128<int>.Count)
        {
            int vecCount = Vector128<int>.Count;
            int limit = kSc - (kSc % vecCount);
            for (int e = 0; e < t1.K; e++)
            {
                ushort ld = endpointDistances[e];
                if (ld == ushort.MaxValue) continue;
                int rowOff = (l1Base + e) * kSc;
                var vLd = Vector128.Create((int)ld);
                var vE = Vector128.Create(e);
                ref int bestDRef = ref bestD[0];
                ref int bestERef = ref bestE[0];

                for (int j = 0; j < limit; j += vecCount)
                {
                    var vD = sc.ReadDistances128(rowOff + j);
                    var unreachable = Vector128.Equals(vD, Vector128.Create(int.MaxValue));
                    var reachableD = Vector128.ConditionalSelect(unreachable, Vector128<int>.Zero, vD);
                    var vSum = Vector128.ConditionalSelect(unreachable, Vector128.Create(int.MaxValue), reachableD + vLd);
                    var vCurBestD = Vector128.LoadUnsafe(ref bestDRef, (nuint)j);
                    var mask = Vector128.LessThan(vSum, vCurBestD);
                    var vNewBestD = Vector128.Min(vCurBestD, vSum);
                    var vCurBestE = Vector128.LoadUnsafe(ref bestERef, (nuint)j);
                    var vNewBestE = Vector128.ConditionalSelect(mask, vE, vCurBestE);
                    vNewBestD.StoreUnsafe(ref bestDRef, (nuint)j);
                    vNewBestE.StoreUnsafe(ref bestERef, (nuint)j);
                }
                for (int j = limit; j < kSc; j++)
                {
                    int d = sc.ReadDistance(rowOff + j);
                    if (d == int.MaxValue) continue;
                    int total = ld + d;
                    if (total < bestD[j])
                    {
                        bestD[j] = total;
                        bestE[j] = e;
                    }
                }
            }
        }
        else
        {
            for (int e = 0; e < t1.K; e++)
            {
                ushort ld = endpointDistances[e];
                if (ld == ushort.MaxValue) continue;
                int rowOff = (l1Base + e) * kSc;
                for (int j = 0; j < kSc; j++)
                {
                    int d = sc.ReadDistance(rowOff + j);
                    if (d == int.MaxValue) continue;
                    int total = ld + d;
                    if (total < bestD[j])
                    {
                        bestD[j] = total;
                        bestE[j] = e;
                    }
                }
            }
        }

        byte walkCell = _walk[y * W + x];
        for (int j = 0; j < kSc; j++)
        {
            if (bestD[j] != int.MaxValue)
            {
                int cost = bestD[j];
                if (isStart)
                {
                    byte walkJ = _walk[sc.Gy[j] * W + sc.Gx[j]];
                    cost = cost - walkCell + walkJ;
                }
                ins.EIdx[ins.ECount] = j;
                ins.Ed[ins.ECount] = cost;
                ins.BestL1Ent[ins.ECount] = bestE[j];
                ins.ECount++;
            }
        }
        return ins.ECount > 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int AbstractAStarL2Fast(int sx, int sy, int gx, int gy)
    {
        bool perf = PerfTicks;
        bool dbg = DebugAbs;
        _queryLowerGraph = null;
        _queryMinimumCost = _h.MinimumCost;
        if (UseLowerBoundHeuristic && _h.EnableLowerBoundHeuristic && _h.IsLowerBoundUseful &&
            Heuristic(sx, sy, gx, gy) >= LowerBoundMinimumDistance)
        {
            long lowerStart = perf ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
            var graph = _h.GetLowerBoundGraph();
            if (_lowerSearch == null || _lowerSearch.Distance.Length != graph.NodeCount)
                _lowerSearch = new L2LowerBoundSearch(graph.NodeCount);
            _lowerSearch.Prepare(graph, _insG2, gy * W + gx, graph.Revision, _insS2);
            _queryLowerGraph = graph;
            if (perf) TicksLowerBound += System.Diagnostics.Stopwatch.GetTimestamp() - lowerStart;
        }
        _useAdvancedHeuristic = _queryLowerGraph != null || _queryMinimumCost != 1;
        if (perf) L2Searches++;
        int dbgPops = 0, dbgGoalTouch = 0;
        int tS = NC2 * 512;
        int tG = tS + 1;
        if (_absSearchId2 == int.MaxValue)
        {
            Array.Clear(_scStamp);
            _absSearchId2 = 0;
        }
        int searchId = ++_absSearchId2;
        _hCount = 0;

        int cidS = _insS2.Cid;
        int cidG = _insG2.Cid;
        _scStamp[cidS] = searchId;
        _aG2.AsSpan(cidS << 9, _h.L2Tables[cidS].K).Fill(int.MaxValue);
        if (cidG != cidS)
        {
            _scStamp[cidG] = searchId;
            _aG2.AsSpan(cidG << 9, _h.L2Tables[cidG].K).Fill(int.MaxValue);
        }

        Span<int> goalCost = stackalloc int[L2SuperClusterTable.MaxK];
        goalCost.Slice(0, _h.L2Tables[cidG].K).Fill(int.MaxValue);
        for (int e = 0; e < _insG2.ECount; e++)
            goalCost[_insG2.EIdx[e]] = _insG2.Ed[e];

        int bestGoalG = int.MaxValue;
        _aCf2[tS] = -1;
        _aCf2[tG] = -1;

        int cBaseS = cidS << 9;
        for (int e = 0; e < _insS2.ECount; e++)
            RelaxL2Fast(tS, 0, cBaseS | _insS2.EIdx[e], _insS2.Ed[e], gx, gy, bestGoalG);

        ref int aG2Ref = ref MemoryMarshal.GetArrayDataReference(_aG2);
        ref int aCf2Ref = ref MemoryMarshal.GetArrayDataReference(_aCf2);
        ref int flatPos2Ref = ref MemoryMarshal.GetArrayDataReference(_h.FlatPos2);
        ref long bpRef = ref MemoryMarshal.GetArrayDataReference(_h.BoundaryPartner);
        ref byte walkRef = ref MemoryMarshal.GetArrayDataReference(_walk);
        ref int scStampRef = ref MemoryMarshal.GetArrayDataReference(_scStamp);
        var l2Tables = _h.L2Tables;

        while (_hCount > 0)
        {
            if ((int)(_heap[0] >> 30) >= bestGoalG) break;
            int u = HpPop2();
            if (dbg) dbgPops++;
            int gu = Unsafe.Add(ref aG2Ref, u);
            if (gu < 0) continue;
            Unsafe.Add(ref aG2Ref, u) = -1;

            int c = u >> 9;
            int i = u & 511;
            int pred2 = Unsafe.Add(ref aCf2Ref, u);
            if (pred2 == tS || (pred2 >> 9) == c)
            {
                if (perf) L2PopsExit++;
                if (c == cidG)
                {
                    if (dbg) dbgGoalTouch++;
                    int cost = goalCost[i];
                    if (cost != int.MaxValue)
                    {
                        int ng = gu + cost;
                        if (ng < bestGoalG)
                        {
                            bestGoalG = ng;
                            Unsafe.Add(ref aCf2Ref, tG) = u;
                        }
                    }
                }

                long bp = Unsafe.Add(ref bpRef, u);
                int partner0 = (int)bp;
                if (partner0 >= 0)
                {
                    int partner1 = (int)(bp >> 32);
                    int nc0 = partner0 >> 9;
                    if (Unsafe.Add(ref scStampRef, nc0) != searchId)
                    {
                        Unsafe.Add(ref scStampRef, nc0) = searchId;
                        _aG2.AsSpan(nc0 << 9, l2Tables[nc0].K).Fill(int.MaxValue);
                    }
                    int oldG0 = Unsafe.Add(ref aG2Ref, partner0);
                    if (gu < oldG0)
                    {
                        int pos0 = Unsafe.Add(ref flatPos2Ref, partner0);
                        int px0 = pos0 >> 16, py0 = pos0 & 0xFFFF;
                        int ng0 = gu + Unsafe.Add(ref walkRef, py0 * W + px0);
                        if (ng0 < oldG0)
                        {
                            if (oldG0 == int.MaxValue)
                            {
                                int tie0 = Heuristic(px0, py0, gx, gy);
                                int hv0 = (_useAdvancedHeuristic ? L2Heuristic(partner0, tie0) : WeightedDistance(tie0));
                                int f0 = ng0 + hv0;
                                if (f0 < bestGoalG)
                                {
                                    long val0 = PackPriority(partner0, f0, tie0);
                                    if (partner1 < 0 && (_hCount == 0 || val0 <= _heap[0]))
                                    {
                                        Unsafe.Add(ref aG2Ref, partner0) = -1;
                                        Unsafe.Add(ref aCf2Ref, partner0) = u;
                                        pred2 = u;
                                        u = partner0;
                                        gu = ng0;
                                        c = nc0;
                                        i = u & 511;
                                        goto ExpandEntryNode;
                                    }
                                    Unsafe.Add(ref aG2Ref, partner0) = ng0;
                                    Unsafe.Add(ref aCf2Ref, partner0) = u;
                                    if (PerfTicks) L2Pushes++;
                                    HpPush2(partner0, f0, tie0);
                                }
                            }
                            else
                            {
                                Unsafe.Add(ref aG2Ref, partner0) = ng0;
                                Unsafe.Add(ref aCf2Ref, partner0) = u;
                                HpDecreaseKey2(partner0, oldG0 - ng0);
                            }
                        }
                    }
                    if (partner1 >= 0)
                        RelaxCornerPartner(u, gu, partner1, searchId, gx, gy, bestGoalG);
                }
                continue;
            }

        ExpandEntryNode:
            if (perf) L2PopsEntry++;
            if (c == cidG)
            {
                if (dbg) dbgGoalTouch++;
                int cost = goalCost[i];
                if (cost != int.MaxValue)
                {
                    int ng = gu + cost;
                    if (ng < bestGoalG)
                    {
                        bestGoalG = ng;
                        Unsafe.Add(ref aCf2Ref, tG) = u;
                    }
                }
            }

            var sc = l2Tables[c];
            int start = sc.AdjOffset[i];
            int end = sc.AdjOffset[i + 1];
            if (perf) L2InnerEdges += end - start;
            int cBase = c << 9;
            long tloop0 = PerfTicks ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
            RelaxL2InternalRow(sc, i, u, gu, cBase, gx, gy, bestGoalG);
            if (PerfTicks) TicksL2Intra += System.Diagnostics.Stopwatch.GetTimestamp() - tloop0;

            long bpU = Unsafe.Add(ref bpRef, u);
            if ((int)(bpU >> 32) >= 0)
            {
                int p0 = (int)bpU;
                int p1 = (int)(bpU >> 32);
                if (p0 != pred2)
                    RelaxCornerPartner(u, gu, p0, searchId, gx, gy, bestGoalG);
                if (p1 != pred2)
                    RelaxCornerPartner(u, gu, p1, searchId, gx, gy, bestGoalG);
            }
        }

        if (DebugAbs)
        {
            var dbgS = l2Tables[cidS];
            var dbgG = l2Tables[cidG];
            Console.WriteLine(
                $"    [L2dbg] pops={dbgPops} goalTouch={dbgGoalTouch} " +
                $"bestGoalG={(bestGoalG == int.MaxValue ? "INF" : bestGoalG.ToString())} " +
                $"cidS={cidS} cidG={cidG} insS={_insS2.ECount} insG={_insG2.ECount} KS={dbgS.K} KG={dbgG.K}");
        }

        if (bestGoalG == int.MaxValue) return 0;
        int cnt = 0;
        for (int p = tG; p != -1; p = _aCf2[p])
            _absPath2[cnt++] = p;
        Array.Reverse(_absPath2, 0, cnt);
        return cnt;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL2Fast(int u, int gu, int v, int cost, int gx, int gy, int bestGoalG)
    {
        int ng = gu + cost;
        int oldG = _aG2[v];
        if (ng < oldG)
        {
            if (oldG == int.MaxValue)
            {
                int pos = _h.FlatPos2[v];
                int tie = Heuristic(pos >> 16, pos & 0xFFFF, gx, gy);
                int hv = (_useAdvancedHeuristic ? L2Heuristic(v, tie) : WeightedDistance(tie));
                int f = ng + hv;
                if (f >= bestGoalG) return;
                _aG2[v] = ng;
                _aCf2[v] = u;
                if (PerfTicks) L2Pushes++;
                HpPush2(v, f, tie);
            }
            else
            {
                _aG2[v] = ng;
                _aCf2[v] = u;
                HpDecreaseKey2(v, oldG - ng);
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxCornerPartner(int u, int gu, int partner, int searchId, int gx, int gy, int bestGoalG)
    {
        int nc = partner >> 9;
        if (_scStamp[nc] != searchId)
        {
            _scStamp[nc] = searchId;
            _aG2.AsSpan(nc << 9, _h.L2Tables[nc].K).Fill(int.MaxValue);
        }
        int oldG = _aG2[partner];
        if (gu >= oldG) return;
        int pos = _h.FlatPos2[partner];
        int px = pos >> 16, py = pos & 0xFFFF;
        int ng = gu + _walk[py * W + px];
        if (ng < oldG)
        {
            if (oldG == int.MaxValue)
            {
                int tie = Heuristic(px, py, gx, gy);
                int hv = (_useAdvancedHeuristic ? L2Heuristic(partner, tie) : WeightedDistance(tie));
                int f = ng + hv;
                if (f < bestGoalG)
                {
                    _aG2[partner] = ng;
                    _aCf2[partner] = u;
                    if (PerfTicks) L2Pushes++;
                    HpPush2(partner, f, tie);
                }
            }
            else
            {
                _aG2[partner] = ng;
                _aCf2[partner] = u;
                HpDecreaseKey2(partner, oldG - ng);
            }
        }
    }

    private void PushDirectL(int s, int sx, int sy, int gx, int gy)
    {
        PushPathCell(s);
        int cur = s;
        int stepX = gx >= sx ? 1 : -1;
        int countX = Math.Abs(gx - sx);
        for (int i = 0; i < countX; i++) { cur += stepX; PushPathCell(cur); }
        int stepY = gy >= sy ? W : -W;
        int countY = Math.Abs(gy - sy);
        for (int i = 0; i < countY; i++) { cur += stepY; PushPathCell(cur); }
    }

    private int AbstractAStarL1Bounded(int c2, int sx, int sy, int gx, int gy, int upperBound = int.MaxValue)
    {
        var sc = _h.L2Tables[c2];
        int startC1X = sc.X0 >> 5, endC1X = (sc.X1 - 1) >> 5;
        int startC1Y = sc.Y0 >> 5, endC1Y = (sc.Y1 - 1) >> 5;
        _boundedStartC1X = startC1X;
        _boundedStartC1Y = startC1Y;
        _boundedWidthC1 = endC1X - startC1X + 1;

        for (int cy = startC1Y; cy <= endC1Y; cy++)
            for (int cx = startC1X; cx <= endC1X; cx++)
                _boundedCid[(cy - startC1Y) * _boundedWidthC1 + cx - startC1X] = cy * _h.Ncx1 + cx;

        int tS = 16 * L1ClusterTable.MaxK, tG = tS + 1;
        if (_absSearchId1 == int.MaxValue)
        {
            Array.Clear(_aGId1);
            Array.Clear(_aClosed1);
            _absSearchId1 = 0;
        }
        _absSearchId1++;
        _hCount = 0;

        int bestGoalG = upperBound;
        _aG1[tS] = 0;
        _aGId1[tS] = _absSearchId1;
        _aCf1[tS] = -1;

        int c1S = _h.Cid1Of(sx, sy), c1G = _h.Cid1Of(gx, gy);
        var t1S = _h.L1Tables[c1S];
        var t1G = _h.L1Tables[c1G];
        int bwS = t1S.X1 - t1S.X0;
        int bwG = t1G.X1 - t1G.X0;
        int localS = (sy - t1S.Y0) * bwS + (sx - t1S.X0);
        int localG = (gy - t1G.Y0) * bwG + (gx - t1G.X0);
        var startDistances = EntranceDistances(t1S, localS);
        var goalDistances = EntranceDistances(t1G, localG);
        byte walkS = _walk[sy * W + sx];

        int h0 = CostHeuristic(sx, sy, gx, gy);
        HpPush(tS, h0, h0);

        while (_hCount > 0)
        {
            int u = HpPop(out int fu);
            if (fu > bestGoalG) break;
            if (_aClosed1[u] == _absSearchId1) continue;
            _aClosed1[u] = _absSearchId1;
            int gu = _aG1[u];

            if (u == tS)
            {
                for (int e = 0; e < t1S.K; e++)
                {
                    ushort d = startDistances[e];
                    if (d == ushort.MaxValue) continue;
                    int costSE = d - walkS + t1S.Dist[e * t1S.K + e];
                    RelaxL1(u, gu, BoundedNode(c1S, e), costSE, gx, gy, bestGoalG);
                }
            }
            else if (u == tG)
            {
                int cnt = 0;
                for (int p = tG; p != -1; p = _aCf1[p])
                    _absPath1[cnt++] = p;
                Array.Reverse(_absPath1, 0, cnt);
                return cnt;
            }
            else
            {
                int c = _boundedCid[u >> 7], i = u & 127;
                if (c == c1G)
                {
                    ushort goalDist = goalDistances[i];
                    if (goalDist != ushort.MaxValue)
                        RelaxL1Goal(u, gu, tG, goalDist, ref bestGoalG);
                }

                var t1 = _h.L1Tables[c];
                int pred1 = _aCf1[u];
                if ((uint)pred1 < (uint)tS && (pred1 >> 7) != (u >> 7))
                {
                    for (int j = 0; j < t1.K; j++)
                    {
                        if (j == i) continue;
                        ushort d = t1.Dist[i * t1.K + j];
                        if (d != 0xFFFF)
                            RelaxL1(u, gu, (u & ~127) | j, d, gx, gy, bestGoalG);
                    }
                }

                int mask = t1.Sides[i];
                for (int sb = 0; sb < 4; sb++)
                {
                    if ((mask & (1 << sb)) == 0) continue;
                    int nc = _h.NeighborCid1(c, (Side)sb);
                    if (nc < 0) continue;
                    int ncx = nc % _h.Ncx1, ncy = nc / _h.Ncx1;
                    if (ncx < startC1X || ncx > endC1X || ncy < startC1Y || ncy > endC1Y) continue;
                    int oppSide = (sb + 2) & 3;
                    int off = (sb & 1) == 0 ? t1.Lx[i] : t1.Ly[i];
                    var nt1 = _h.L1Tables[nc];
                    int m = nt1.Slot[oppSide * 32 + off];
                    if (m >= 0)
                    {
                        int partnerNode = BoundedNode(nc, m);
                        if (partnerNode != pred1)
                        {
                            int stepCost = nt1.Dist[m * nt1.K + m];
                            RelaxL1(u, gu, partnerNode, stepCost, gx, gy, bestGoalG);
                        }
                    }
                }
            }
        }
        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int BoundedNode(int c, int i)
    {
        int cx = c % _h.Ncx1, cy = c / _h.Ncx1;
        return (((cy - _boundedStartC1Y) * _boundedWidthC1 + cx - _boundedStartC1X) << 7) | i;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL1(int u, int gu, int v, int cost, int gx, int gy, int bestGoalG)
    {
        if (_aClosed1[v] == _absSearchId1) return;
        int currentG = (_aGId1[v] == _absSearchId1) ? _aG1[v] : int.MaxValue;
        int ng = gu + cost;
        if (ng >= currentG) return;
        var t1 = _h.L1Tables[_boundedCid[v >> 7]];
        int i = v & 127;
        int hv = CostHeuristic(t1.Gx[i], t1.Gy[i], gx, gy);
        int f = ng + hv;
        if (f >= bestGoalG) return;
        _aG1[v] = ng;
        _aGId1[v] = _absSearchId1;
        _aCf1[v] = u;
        HpPush(v, f, hv);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL1Goal(int u, int gu, int tG, int cost, ref int bestGoalG)
    {
        if (_aClosed1[tG] == _absSearchId1) return;
        int ng = gu + cost;
        if (ng >= bestGoalG) return;
        bestGoalG = ng;
        _aG1[tG] = ng;
        _aGId1[tG] = _absSearchId1;
        _aCf1[tG] = u;
        HpPush(tG, ng, 0);
    }

    private int SearchLocal(int s, int g, int x0, int y0, int x1, int y1, int upperBound, out int pathCost)
    {
        pathCost = int.MaxValue;
        if (_walk[s] == 0 || _walk[g] == 0) return 0;
        int bw = x1 - x0, bh = y1 - y0;
        if (_localSearchId == int.MaxValue)
        {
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
        int h0 = CostHeuristic(lsx, lsy, lgx, lgy);
        HpPush(ls, h0, h0);

        while (_hCount > 0)
        {
            int u = HpPop(out int fu);
            if (fu > upperBound) break;
            if (_lClosed[u] == _localSearchId) continue;
            _lClosed[u] = _localSearchId;
            if (u == lg)
            {
                pathCost = _lG[lg];
                int n = 0;
                for (int p = lg; ; p = _lParent[p])
                {
                    _pathB[n++] = (y0 + p / bw) * W + (x0 + p % bw);
                    if (p == ls) break;
                }
                Array.Reverse(_pathB, 0, n);
                return n;
            }
            int gu = _lG[u], ux = u % bw, uy = u / bw;
            TryLocalStep(u, gu, ux + 1, uy, x0, y0, bw, bh, lgx, lgy, upperBound);
            TryLocalStep(u, gu, ux - 1, uy, x0, y0, bw, bh, lgx, lgy, upperBound);
            TryLocalStep(u, gu, ux, uy + 1, x0, y0, bw, bh, lgx, lgy, upperBound);
            TryLocalStep(u, gu, ux, uy - 1, x0, y0, bw, bh, lgx, lgy, upperBound);
        }
        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void TryLocalStep(int u, int gu, int vx, int vy, int x0, int y0, int bw, int bh, int gx, int gy, int upperBound)
    {
        if ((uint)vx >= (uint)bw || (uint)vy >= (uint)bh) return;
        int v = vy * bw + vx;
        if (_lClosed[v] == _localSearchId) return;
        byte stepCost = _walk[x0 + vx + (y0 + vy) * W];
        if (stepCost == 0) return;
        int ng = gu + stepCost;
        int currentG = (_lGId[v] == _localSearchId) ? _lG[v] : int.MaxValue;
        if (ng < currentG)
        {
            int hv = CostHeuristic(vx, vy, gx, gy);
            int f = ng + hv;
            if (f > upperBound) return;
            _lG[v] = ng;
            _lGId[v] = _localSearchId;
            _lParent[v] = u;
            HpPush(v, f, hv);
        }
    }
}

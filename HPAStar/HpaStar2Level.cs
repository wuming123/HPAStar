//HpaStar2Level.cs
using System.Buffers;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    public const int Cs1 = 32;
    public const int Cs2 = 128;

    internal readonly int W, H;
    internal readonly int Ncx1, Ncy1, Nc1;
    internal readonly int Ncx2, Ncy2, Nc2;
    internal readonly byte[] Walk;

    internal L1ClusterTable[] L1Tables = null!;
    internal L2SuperClusterTable[] L2Tables = null!;
    internal int[] FlatPos2 = Array.Empty<int>();
    internal long[] BoundaryPartner = Array.Empty<long>();

    private readonly int _entranceSpacing;
    private readonly byte[]?[] _originalCosts;
    private readonly bool[] _originalRecorded;
    private readonly List<int> _editedClusters = new();

    // Lazily retain one small original-cost snapshot per edited L1 cluster. This coalesces
    // final values without a per-cell hash entry or a map-sized allocation on a small edit.
    private void RecordOriginalCosts(int x, int y)
    {
        int cid = Cid1Of(x, y);
        if (_originalRecorded[cid]) return;
        var (x0, y0, x1, y1) = ClusterBounds1(cid);
        int width = x1 - x0, area = width * (y1 - y0);
        byte[] original = _originalCosts[cid] ??= new byte[area];
        for (int row = y0; row < y1; row++)
            Walk.AsSpan(row * W + x0, width).CopyTo(original.AsSpan((row - y0) * width, width));
        _originalRecorded[cid] = true;
        _editedClusters.Add(cid);
    }
    private readonly int[] _costCounts = new int[32];
    private bool _costCountsValid;
    internal int MinimumCost { get; private set; } = 1;
    internal int MaximumCost { get; private set; } = 1;
    internal bool IsLowerBoundUseful { get; private set; }
    internal long NavigationRevision { get; private set; }
    private readonly object _lowerBoundLock = new();
    private L2LowerBoundGraph? _lowerBoundGraph;
    internal static int LowerBoundGroupShift = 2;
    internal L2LowerBoundGraph GetLowerBoundGraph()
    {
        var graph = Volatile.Read(ref _lowerBoundGraph);
        if (graph != null && graph.GroupShift == LowerBoundGroupShift && !graph.IsDirty)
            return graph;
        lock (_lowerBoundLock)
        {
            if (_lowerBoundGraph == null || _lowerBoundGraph.GroupShift != LowerBoundGroupShift)
                Volatile.Write(ref _lowerBoundGraph, new L2LowerBoundGraph(Nc2, LowerBoundGroupShift));
            _lowerBoundGraph.Ensure(this);
            return _lowerBoundGraph;
        }
    }

    private void RefreshCostRange()
    {
        MinimumCost = 1;
        MaximumCost = 1;
        for (int cost = 1; cost <= 31; cost++)
            if (_costCounts[cost] > 0) { MinimumCost = cost; break; }
        for (int cost = 31; cost > 0; cost--)
            if (_costCounts[cost] > 0) { MaximumCost = cost; break; }
        long sum = 0, walkable = 0;
        for (int cost = 1; cost <= 31; cost++)
        {
            walkable += _costCounts[cost];
            sum += (long)cost * _costCounts[cost];
        }
        // This is only a workload gate, never a multiplier in the admissible heuristic.
        // A few expensive outliers in an otherwise uniform map do not justify a coarse search.
        IsLowerBoundUseful = MaximumCost > MinimumCost && sum >= 2L * MinimumCost * walkable;
    }
    internal readonly long[] L1DistanceRevision;
    private readonly int[] _l1ChangedCellCount;
    // 0: clean, 1: interior edits only, 2: entrance boundary dependency changed.
    private readonly byte[] _dirtyL1;
    private readonly byte[] _dirtyL2;
    private readonly List<int> _dirtyL1List = new();
    private L1ClusterTable[] _updateL1Tables = Array.Empty<L1ClusterTable>();
    private readonly List<int> _dirtyL2List = new();

    // 相邻差异位图：_rowDiff[y, x] = (x > 0 && Walk[y, x] != Walk[y, x - 1])，
    // _colDiff[x, y] = (y > 0 && Walk[y, x] != Walk[y - 1, x])。
    // 用于 O(1) 判断任意水平/竖直区间是否同权，且 MinimumCost 变化时无需全图重刷。
    private readonly ulong[] _rowDiff, _colDiff;
    private readonly int _rowWords, _colWords;

    // 复用并查集与紧凑超簇边界摘要，消除全图散落表扫描与 GC 分配
    private int[] _ufParent;
    private int[] _ufRootComp;
    private readonly int[] _ufFirstGroup;
    private readonly ushort[] _l2GroupCount;
    private readonly ulong[] _l2BorderMaskLo;
    private readonly ulong[] _l2BorderMaskHi;
    private readonly ushort[] _l2BorderGroup;
    private readonly bool[] _l2CompValid;
    private readonly int[] _l2SingleComp;
    private readonly int[]?[] _l2MultiComp;
    private readonly L1ClusterTable[] _oldL1Scratch;

    // L1 表大数组（Dist/NibbleFlowField）按容量复用：构建先写入 scratch 表，
    // 比较后再与旧表交换对象，旧表（或未变更的 scratch）回池——消除每次更新的百 KB 级分配。
    private readonly Stack<L1ClusterTable> _l1TablePool = new();
    private readonly Stack<L1FlowCtx> _flowCtxPool = new();
    private readonly List<L1ClusterTable> _retiredL1 = new();
    private readonly Stack<L2BuildGraph> _l2GraphPool = new();
    private readonly Stack<L2RowBuffers> _l2RowBufferPool = new();
    private readonly List<L1FlowCtx> _flowWaveScratch = new();
    private readonly List<L1FlowCtx> _flowParScratch = new();
    private readonly List<L1FlowCtx> _flowSerScratch = new();
    private int[] _flowItemCtx = Array.Empty<int>(), _flowItemE = Array.Empty<int>();
    private readonly object _l2PoolLock = new();
    private const int ScratchPoolCap = 32;

    // ApplyUpdates 顶层临时数组池化（仅在该串行阶段使用；L2 行内并行不触碰这些字段）
    private bool[] _updateFastDirty = Array.Empty<bool>();
    private bool[] _updateInPlace = Array.Empty<bool>();
    private bool[] _updateInPlaceTopo = Array.Empty<bool>();
    private bool[] _updateInPlaceCompDirty = Array.Empty<bool>();
    private bool[] _updateInPlaceGraphChanged = Array.Empty<bool>();
    private L2SuperClusterTable?[] _updateNewScs = Array.Empty<L2SuperClusterTable?>();
    private bool[] _updateSliceDone = Array.Empty<bool>();

    // 注意：图/行缓冲的池会被"超簇级 Parallel.For"并发访问，必须加锁（租还频率低，锁开销可忽略）
    private L2BuildGraph RentL2Graph()
    {
        lock (_l2PoolLock)
        {
            return _l2GraphPool.Count > 0 ? _l2GraphPool.Pop() : new L2BuildGraph();
        }
    }

    private void ReturnL2Graph(L2BuildGraph g)
    {
        // Scratch graphs must not keep retired L1 tables alive after publication.
        Array.Clear(g.Tables);
        g.Previous = null;
        lock (_l2PoolLock)
        {
            if (_l2GraphPool.Count < ScratchPoolCap) _l2GraphPool.Push(g);
        }
    }

    private L2RowBuffers RentL2RowBuffers(int totalL1)
    {
        L2RowBuffers b;
        lock (_l2PoolLock)
        {
            b = _l2RowBufferPool.Count > 0 ? _l2RowBufferPool.Pop() : new L2RowBuffers();
        }
        b.Ensure(totalL1);
        return b;
    }

    private void ReturnL2RowBuffers(L2RowBuffers b)
    {
        lock (_l2PoolLock)
        {
            if (_l2RowBufferPool.Count < ScratchPoolCap) _l2RowBufferPool.Push(b);
        }
    }

    private L1ClusterTable RentL1Table() =>
        _l1TablePool.Count > 0 ? _l1TablePool.Pop() : new L1ClusterTable();

    // 被替换下来的旧表在本轮 ApplyUpdates 结束前仍被 _oldL1Scratch 引用（L2 变化检测需要其旧内容），
    // 因此只能延迟回池，不能立即复用。
    private void ReturnL1Table(L1ClusterTable t)
    {
        if (_l1TablePool.Count < ScratchPoolCap) _l1TablePool.Push(t);
    }

    /// <summary>Enable the auxiliary L2 heuristic and its local update maintenance.
    /// Disable for edit-dominated workloads; minimum-cost scaling remains enabled.</summary>
    public bool EnableLowerBoundHeuristic { get; set; } = true;

    public int MapVersion { get; private set; }
    public int DroppedBoundaryEdges { get; private set; }

    private IHpaParallelExecutor _parallelExecutor;

    /// <summary>Parallel execution backend used by Build and ApplyUpdates. Supplied by the caller.</summary>
    public IHpaParallelExecutor ParallelExecutor
    {
        get => _parallelExecutor;
        set => _parallelExecutor = value ?? throw new ArgumentNullException(nameof(value));
    }

    public HpaStar2Level(byte[] walk, int w, int h, int entranceSpacing = 0,
        EntranceCoverOptions? coverOptions = null, IHpaParallelExecutor? parallelExecutor = null)
        : this(walk, w, h, PathStorageOptions.Default, entranceSpacing, coverOptions, parallelExecutor) { }

    public HpaStar2Level(byte[] walk, int w, int h, PathStorageOptions storageOptions,
        int entranceSpacing = 0, EntranceCoverOptions? coverOptions = null,
        IHpaParallelExecutor? parallelExecutor = null)
    {
        StorageOptions = storageOptions ?? throw new ArgumentNullException(nameof(storageOptions));
        CoverOptions = coverOptions ?? new EntranceCoverOptions();
        _parallelExecutor = parallelExecutor ?? TaskSchedulerHpaParallelExecutor.Default;
        Walk = walk;
        W = w;
        H = h;
        _entranceSpacing = entranceSpacing;

        Ncx1 = (W + Cs1 - 1) >> 5;
        Ncy1 = (H + Cs1 - 1) >> 5;
        Nc1 = Ncx1 * Ncy1;

        Ncx2 = (W + Cs2 - 1) >> 7;
        Ncy2 = (H + Cs2 - 1) >> 7;
        Nc2 = Ncx2 * Ncy2;

        _originalCosts = new byte[Nc1][];
        _originalRecorded = new bool[Nc1];
        L1DistanceRevision = new long[Nc1];
        _l1ChangedCellCount = new int[Nc1];
        _dirtyL1 = new byte[Nc1];
        _dirtyL2 = new byte[Nc2];

        _rowWords = (W + 63) >> 6;
        _colWords = (H + 63) >> 6;
        _rowDiff = new ulong[H * _rowWords];
        _colDiff = new ulong[W * _colWords];

        int initialUf = Math.Max(256, Nc2 * 4);
        _ufParent = new int[initialUf];
        _ufRootComp = new int[initialUf];
        _ufFirstGroup = new int[Nc2];
        _l2GroupCount = new ushort[Nc2];
        _l2BorderMaskLo = new ulong[Nc2 * 4];
        _l2BorderMaskHi = new ulong[Nc2 * 4];
        _l2BorderGroup = new ushort[Nc2 * 512];
        _l2CompValid = new bool[Nc2];
        _l2SingleComp = new int[Nc2];
        _l2MultiComp = new int[]?[Nc2];
        _oldL1Scratch = new L1ClusterTable[Nc1];
    }

    public QueryContext2Level CreateContext() => new(this);

    private MapAccessGate? _pooledQueryGate;

    /// <summary>Creates an optional asynchronous query pool for this built engine.</summary>
    /// <remarks>
    /// Dispose the pool when it is no longer needed. Use the pool's exclusive operation for map
    /// changes during pooled use, or complete all searches before entering the engine's update phase.
    /// </remarks>
    public PathQueryPool CreateQueryPool(PathQueryPoolOptions? options = null)
    {
        if (L2Tables is null) throw new InvalidOperationException("Call Build() first.");
        // All pools for this map share the same read/write gate.
        var gate = LazyInitializer.EnsureInitialized(ref _pooledQueryGate);
        return new PathQueryPool(this, options ?? new PathQueryPoolOptions(), gate);
    }

    /// <summary>Precompute the optional lower-bound graph during loading, including for a
    /// currently uniform map that will later receive mixed terrain costs. Updates and queries
    /// must run in separate phases, as with Build/ApplyUpdates.</summary>
    public void PrepareLowerBoundHeuristic()
    {
        if (L2Tables is null) throw new InvalidOperationException("Call Build() first.");
        GetLowerBoundGraph();
    }

    public void Build()
    {
        bool bp = BuildProfile;
        long tAll = bp ? Stopwatch.GetTimestamp() : 0;
        long t0 = bp ? tAll : 0;

        foreach (int cid in _editedClusters) _originalRecorded[cid] = false;
        _editedClusters.Clear();
        Array.Clear(_costCounts);
        _costCountsValid = false;
        _lowerBoundGraph = null;
        Array.Clear(_dirtyL1);
        Array.Clear(_dirtyL2);
        _dirtyL1List.Clear();
        _dirtyL2List.Clear();
        _l2ComplexMap = false;

        for (int i = 0; i < Walk.Length; i++)
        {
            byte cost = Walk[i];
            if (cost > 31) throw new ArgumentOutOfRangeException(nameof(Walk), "Cell costs must be in 0..31.");
            _costCounts[cost]++;
            if (cost != 1) _l2ComplexMap = true;
        }
        _costCountsValid = true;
        RefreshCostRange();
        RebuildDiffBitsets();
        if (bp) t0 = Stopwatch.GetTimestamp();

        var l1 = new L1ClusterTable[Nc1];
        _parallelExecutor.ParallelFor(0, Nc1,
            () =>
            {
                lock (_flowCtxPool)
                    return _flowCtxPool.Count > 0 ? _flowCtxPool.Pop() : new L1FlowCtx();
            },
            (c, ctx) =>
            {
                l1[c] = BuildL1Entrances(c);
                BuildFlowDirect(l1[c], ctx);
                return ctx;
            },
            ctx =>
            {
                lock (_flowCtxPool)
                    if (_flowCtxPool.Count < ScratchPoolCap) _flowCtxPool.Push(ctx);
            });
        L1Tables = l1;
        for (int c = 0; c < Nc1; c++) L1DistanceRevision[c]++;
        Array.Copy(l1, _oldL1Scratch, Nc1);
        if (bp) { BpL1 = Stopwatch.GetTimestamp() - t0; t0 = Stopwatch.GetTimestamp(); }

        var l2 = new L2SuperClusterTable[Nc2];
        _parallelExecutor.ParallelFor(0, Nc2, c =>
        {
            var sc = BuildL2SuperCluster(c);
            l2[c] = sc;
            UpdateL2ComponentSummary(c, sc);
        });
        if (bp) { BpL2 = Stopwatch.GetTimestamp() - t0; t0 = Stopwatch.GetTimestamp(); }

        BuildL2AbstractComponents(l2);
        L2Tables = l2;
        if (bp) { BpComp = Stopwatch.GetTimestamp() - t0; t0 = Stopwatch.GetTimestamp(); }

        BuildFastLookups();
        if (EnableLowerBoundHeuristic && IsLowerBoundUseful) GetLowerBoundGraph();
        NavigationRevision++;
        if (bp) { BpLookup = Stopwatch.GetTimestamp() - t0; BpTotal = Stopwatch.GetTimestamp() - tAll; }
    }

    // 构建分段耗时（诊断用；BuildProfile=false 时只有几个分支判断）
    internal static bool BuildProfile;
    internal static long BpL1, BpL2, BpComp, BpLookup, BpTotal;
    internal static bool UseL2Simd = Environment.GetEnvironmentVariable("HPA_L2SIMD") != "0";
    // 全空地图的 L2 行 Dijkstra 改善很少，SIMD 的固定开销反而略亏；只在有障碍/权重的图上启用。
    private bool _l2ComplexMap;

    private void BuildFastLookups()
    {
        int totalNodes = Nc2 * 512;
        FlatPos2 = new int[totalNodes];
        BoundaryPartner = new long[totalNodes];
        Array.Fill(BoundaryPartner, -1L);
        DroppedBoundaryEdges = 0;

        for (int c = 0; c < Nc2; c++)
            BuildFastLookupsFor(c);
    }

    private void BuildFastLookupsFor(int c)
    {
        var sc = L2Tables[c];
        int nodeBase = c << 9;
        for (int i = 0; i < 512; i++)
        {
            BoundaryPartner[nodeBase | i] = -1L;
            FlatPos2[nodeBase | i] = 0;
        }

        for (int i = 0; i < sc.K; i++)
        {
            int node = nodeBase | i;
            FlatPos2[node] = (sc.Gx[i] << 16) | sc.Gy[i];
            int mask = sc.Sides[i];
            for (int sb = 0; sb < 4; sb++)
            {
                if ((mask & (1 << sb)) == 0) continue;
                int nc = NeighborCid2(c, (Side)sb);
                if (nc < 0) continue;
                int oppSide = (sb + 2) & 3;
                int off = (sb & 1) == 0 ? sc.Gx[i] - sc.X0 : sc.Gy[i] - sc.Y0;
                int m = L2Tables[nc].Slot[oppSide * 128 + off];
                if (m < 0) continue;
                int partner = (nc << 9) | m;
                long bp = BoundaryPartner[node];
                if ((int)bp < 0)
                    BoundaryPartner[node] = (bp & unchecked((long)0xFFFFFFFF00000000)) | (uint)partner;
                else if ((int)(bp >> 32) < 0)
                    BoundaryPartner[node] = (bp & 0xFFFFFFFF) | ((long)partner << 32);
                else
                    DroppedBoundaryEdges++;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Cid1Of(int x, int y) => (y >> 5) * Ncx1 + (x >> 5);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Cid2Of(int x, int y) => (y >> 7) * Ncx2 + (x >> 7);

    internal (int, int, int, int) ClusterBounds1(int c)
    {
        int cx = c % Ncx1, cy = c / Ncx1, x0 = cx << 5, y0 = cy << 5;
        return (x0, y0, Math.Min(x0 + Cs1, W), Math.Min(y0 + Cs1, H));
    }

    internal (int, int, int, int) ClusterBounds2(int c)
    {
        int cx = c % Ncx2, cy = c / Ncx2, x0 = cx << 7, y0 = cy << 7;
        return (x0, y0, Math.Min(x0 + Cs2, W), Math.Min(y0 + Cs2, H));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int NeighborCid1(int c, Side s)
    {
        int cx = c % Ncx1, cy = c / Ncx1;
        return s switch
        {
            Side.Top => cy > 0 ? c - Ncx1 : -1,
            Side.Bottom => cy < Ncy1 - 1 ? c + Ncx1 : -1,
            Side.Left => cx > 0 ? c - 1 : -1,
            _ => cx < Ncx1 - 1 ? c + 1 : -1,
        };
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int NeighborCid2(int c, Side s)
    {
        int cx = c % Ncx2, cy = c / Ncx2;
        return s switch
        {
            Side.Top => cy > 0 ? c - Ncx2 : -1,
            Side.Bottom => cy < Ncy2 - 1 ? c + Ncx2 : -1,
            Side.Left => cx > 0 ? c - 1 : -1,
            _ => cx < Ncx2 - 1 ? c + 1 : -1,
        };
    }

    private L2SuperClusterTable BuildL2SuperCluster(int c2, bool parallelInner = false, L2SuperClusterTable? oldSc = null, L1ClusterTable[]? oldL1 = null)
    {
        // 共享有预算的备用池优先匹配同超簇；发布后旧表回池。
        var sc = RentL2Table(c2);
        sc.ReserveUpdateCapacity = oldSc != null;
        sc.Cid = c2;
        sc.K = 0;
        Array.Clear(sc.L1Offsets);
        (sc.X0, sc.Y0, sc.X1, sc.Y1) = ClusterBounds2(c2);
        for (int i = 0; i < sc.Slot.Length; i++) sc.Slot[i] = -1;

        int startC1X = sc.X0 >> 5, endC1X = (sc.X1 - 1) >> 5;
        int startC1Y = sc.Y0 >> 5, endC1Y = (sc.Y1 - 1) >> 5;
        int numC1X = endC1X - startC1X + 1;

        Span<int> tmpGx = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpGy = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpL1Cid = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpL1EntIdx = stackalloc int[L2SuperClusterTable.MaxK];
        Span<byte> tmpSides = stackalloc byte[L2SuperClusterTable.MaxK];

        int totalL1 = 0;
        int locIdx = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++)
        {
            for (int c1X = startC1X; c1X <= endC1X; c1X++)
            {
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                sc.L1Offsets[locIdx++] = totalL1;
                totalL1 += t1.K;

                for (int e1 = 0; e1 < t1.K; e1++)
                {
                    int gx = t1.Gx[e1], gy = t1.Gy[e1];
                    int l2Mask = L2BoundaryMask(sc, gx, gy, t1.Sides[e1]);
                    if (l2Mask == 0) continue;
                    if (sc.K >= L2SuperClusterTable.MaxK) continue;

                    int idx = sc.K++;
                    tmpGx[idx] = gx;
                    tmpGy[idx] = gy;
                    tmpL1Cid[idx] = c1;
                    tmpL1EntIdx[idx] = e1;
                    tmpSides[idx] = (byte)l2Mask;

                    for (int sb = 0; sb < 4; sb++)
                    {
                        if ((l2Mask & (1 << sb)) == 0) continue;
                        int off = (sb & 1) == 0 ? gx - sc.X0 : gy - sc.Y0;
                        sc.Slot[sb * 128 + off] = (short)idx;
                    }
                }
            }
        }
        sc.L1Offsets[locIdx] = totalL1;
        sc.TotalL1Nodes = totalL1;

        int k = sc.K;
        sc.Gx = tmpGx[..k].ToArray();
        sc.Gy = tmpGy[..k].ToArray();
        sc.L1Cid = tmpL1Cid[..k].ToArray();
        sc.L1EntIdx = tmpL1EntIdx[..k].ToArray();
        sc.Sides = tmpSides[..k].ToArray();
        sc.CompId = new int[k];

        sc.L1NodeToGlobal = GC.AllocateUninitializedArray<int>(totalL1);
        int flatCursor = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++)
        {
            for (int c1X = startC1X; c1X <= endC1X; c1X++)
            {
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                for (int e1 = 0; e1 < t1.K; e1++)
                    sc.L1NodeToGlobal[flatCursor++] = (c1 << 7) | e1;
            }
        }

        sc.L2EntToFlatL1 = GC.AllocateUninitializedArray<int>(k);
        for (int i = 0; i < k; i++)
        {
            int c1 = sc.L1Cid[i];
            int c1X = c1 % Ncx1, c1Y = c1 / Ncx1;
            int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
            sc.L2EntToFlatL1[i] = sc.L1Offsets[localC1] + sc.L1EntIdx[i];
        }

        // 行计算完整覆盖逻辑区间，包括不可达项；复用容量时不读取旧尾部。
        sc.EnsureDistanceCapacity();
        sc.EnsureAdjacencyCapacity(0);
        sc.AdjOffset[0] = 0;
        sc.LocalGroup = new ushort[k];

        if (k > 0)
        {
            BuildL2IntraDistances(sc, startC1X, startC1Y, endC1X, endC1Y, parallelInner, oldSc, oldL1);

            LabelL2LocalGroups(sc);
        }
        else
        {
            sc.AdjTarget = Array.Empty<short>();
            sc.AdjWeight = Array.Empty<int>();
            sc.PackedAdjacency = Array.Empty<uint>();
        }
        return sc;
    }

    private sealed class L2BuildGraph
    {
        public L1ClusterTable[] Tables = Array.Empty<L1ClusterTable>();
        public int[] FlatBase = Array.Empty<int>(), Partners = Array.Empty<int>();
        public ushort[] PartnerCosts = Array.Empty<ushort>();
        public bool[] BucketExpandable = [];
        public readonly List<(int u, int v, int before, int after)> Changed = new();
        public readonly bool[] Needs = new bool[L2SuperClusterTable.MaxK];
        public L2SuperClusterTable? Previous;
        public int[] NewToOld = Array.Empty<int>(), OldToNew = Array.Empty<int>();
        public readonly int[] PreviousRows = new int[2048];
        public readonly Dictionary<int, int> StableIds = new();
        public readonly List<(int u, int v, int cost)> Decreased = new();
        public readonly List<int> RepairTargets = new();
        public readonly bool[] ChangedRows = new bool[L2SuperClusterTable.MaxK];

        public void Ensure(int nodeCount)
        {
            nodeCount = (nodeCount + 127) & ~127;
            if (Tables.Length < nodeCount)
            {
                Tables = new L1ClusterTable[nodeCount];
                FlatBase = new int[nodeCount];
            }

            if (Partners.Length < nodeCount * 4)
            {
                Partners = new int[nodeCount * 4];
                PartnerCosts = new ushort[nodeCount * 4];
            }
        }

    }

    private void BuildL2LocalGraph(L2SuperClusterTable sc, L1ClusterTable[] tables, int startC1X, int startC1Y, int endC1X, int endC1Y, L2BuildGraph graph)
    {
        int nodeCount = sc.TotalL1Nodes;
        graph.Ensure(nodeCount);
        var partners = graph.Partners;
        for (int i = 0; i < nodeCount * 4; i++) partners[i] = -1;
        int numC1X = endC1X - startC1X + 1;
        for (int u = 0; u < sc.TotalL1Nodes; u++)
        {
            int global = sc.L1NodeToGlobal[u];
            int uc = global >> 7, ui = global & 127;
            var table = tables[uc];
            int ucx = uc % Ncx1, ucy = uc / Ncx1;
            int localC1 = (ucy - startC1Y) * numC1X + ucx - startC1X;

            graph.Tables[u] = table;
            graph.FlatBase[u] = sc.L1Offsets[localC1];

            int mask = table.Sides[ui];
            for (int sb = 0; sb < 4; sb++)
            {
                if ((mask & (1 << sb)) == 0) continue;
                int nc = NeighborCid1(uc, (Side)sb);
                if (nc < 0) continue;
                int ncx = nc % Ncx1, ncy = nc / Ncx1;
                if (ncx < startC1X || ncx > endC1X || ncy < startC1Y || ncy > endC1Y) continue;
                int ncLocal = (ncy - startC1Y) * numC1X + ncx - startC1X;
                graph.Partners[u * 4 + sb] = FindLocalPartner(table, ui, sb, tables[nc], sc.L1Offsets[ncLocal], out ushort cost);
                graph.PartnerCosts[u * 4 + sb] = cost;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int FindLocalPartner(L1ClusterTable table, int entrance, int side, L1ClusterTable neighbor, int flatBase, out ushort cost)
    {
        cost = 0;
        if ((table.Sides[entrance] & (1 << side)) == 0) return -1;
        int off = (side & 1) == 0 ? table.Lx[entrance] : table.Ly[entrance];
        int match = neighbor.Slot[((side + 2) & 3) * 32 + off];
        if (match < 0) return -1;
        cost = neighbor.Dist[match * neighbor.K + match];
        return flatBase + match;
    }

    private bool[] SelectL2Rows(
        L2SuperClusterTable sc, L2SuperClusterTable oldSc, L2BuildGraph graph, L1ClusterTable[] oldL1,
        int startC1X, int startC1Y, int endC1X, int endC1Y)
    {
        var changed = graph.Changed;
        changed.Clear();
        int width = endC1X - startC1X + 1;
        int height = endC1Y - startC1Y + 1;
        Span<int> neighbors = stackalloc int[4];
        Span<int> neighborBases = stackalloc int[4];
        for (int y = 0; y < height; y++)
        for (int x = 0; x < width; x++)
        {
            int cid = (startC1Y + y) * Ncx1 + startC1X + x;
            var oldTable = oldL1[cid];
            var newTable = L1Tables[cid];
            bool clusterChanged = !ReferenceEquals(oldTable, newTable);
            int local = y * width + x, start = sc.L1Offsets[local];
            neighbors[0] = y > 0 ? cid - Ncx1 : -1;
            neighbors[1] = x + 1 < width ? cid + 1 : -1;
            neighbors[2] = y + 1 < height ? cid + Ncx1 : -1;
            neighbors[3] = x > 0 ? cid - 1 : -1;
            if (neighbors[0] >= 0) neighborBases[0] = sc.L1Offsets[local - width];
            if (neighbors[1] >= 0) neighborBases[1] = sc.L1Offsets[local + 1];
            if (neighbors[2] >= 0) neighborBases[2] = sc.L1Offsets[local + width];
            if (neighbors[3] >= 0) neighborBases[3] = sc.L1Offsets[local - 1];

            int dirtySides = 0;
            for (int side = 0; side < 4; side++)
            {
                int neighbor = neighbors[side];
                if (neighbor >= 0 && (clusterChanged || !ReferenceEquals(L1Tables[neighbor], oldL1[neighbor])))
                    dirtySides |= 1 << side;
            }
            if (!clusterChanged && dirtySides == 0) continue;

            for (int i = 0; i < newTable.K; i++)
            {
                int u = start + i;
                if (clusterChanged)
                {
                    for (int j = 0; j < newTable.K; j++)
                    {
                        if (i == j) continue;
                        int before = oldTable.Dist[i * oldTable.K + j];
                        int after = newTable.Dist[i * newTable.K + j];
                        if (before != after)
                            changed.Add((u, start + j, before == ushort.MaxValue ? int.MaxValue : before,
                                after == ushort.MaxValue ? int.MaxValue : after));
                    }
                }

                int sides = dirtySides & (oldTable.Sides[i] | newTable.Sides[i]);
                while (sides != 0)
                {
                    int side = BitOperations.TrailingZeroCount(sides);
                    sides &= sides - 1;
                    int neighbor = neighbors[side], flatBase = neighborBases[side];
                    int before = FindLocalPartner(oldTable, i, side, oldL1[neighbor], flatBase, out ushort beforeCost);
                    int after = FindLocalPartner(newTable, i, side, L1Tables[neighbor], flatBase, out ushort afterCost);
                    if (before == after)
                    {
                        if (before >= 0 && beforeCost != afterCost)
                            changed.Add((u, after, beforeCost, afterCost));
                        continue;
                    }
                    if (before >= 0) changed.Add((u, before, beforeCost, int.MaxValue));
                    if (after >= 0) changed.Add((u, after, int.MaxValue, afterCost));
                }
            }
        }

        var needs = graph.Needs;
        Array.Clear(needs, 0, sc.K);
        if (changed.Count > 2 * sc.TotalL1Nodes)
        {
            Array.Fill(needs, true, 0, sc.K);
            return needs;
        }

        SelectChangedRows(oldSc, CollectionsMarshal.AsSpan(changed), needs);
        return needs;
    }

    private void BuildL2IntraDistances(
        L2SuperClusterTable sc, int startC1X, int startC1Y, int endC1X, int endC1Y,
        bool parallelInner, L2SuperClusterTable? oldSc, L1ClusterTable[]? oldL1)
    {
        int kSc = sc.K;
        int totalL1 = sc.TotalL1Nodes;
        bool timing = UpdatePhaseStats.Enabled;
        long tf0 = timing ? Stopwatch.GetTimestamp() : 0;
        var graph = RentL2Graph();
        BuildL2LocalGraph(sc, L1Tables, startC1X, startC1Y, endC1X, endC1Y, graph);
        if (timing) Interlocked.Add(ref UpdatePhaseStats.L2GraphTicks, Stopwatch.GetTimestamp() - tf0);

        if (oldSc != null && oldL1 != null)
        {
            if (timing)
            {
                Interlocked.Increment(ref UpdatePhaseStats.L2IntraCalls);
                Interlocked.Increment(ref UpdatePhaseStats.L2LayoutMismatch);
                Interlocked.Add(ref UpdatePhaseStats.L2LayoutMismatchRows, kSc);
                Interlocked.Add(ref UpdatePhaseStats.L2ScKSum, kSc);
                Interlocked.Add(ref UpdatePhaseStats.L2RowsRebuilt, kSc);
            }
            PrepareL2Repair(sc, oldSc, graph, oldL1, startC1X, startC1Y, endC1X, endC1Y);
        }

        bool useBuckets = kSc >= 64 && totalL1 >= 512 &&
            L2EdgesFitBuckets(graph, totalL1);
        long trow0 = timing ? Stopwatch.GetTimestamp() : 0;
        RunL2Rows(sc, graph, parallelInner, null, kSc, useBuckets);
        if (timing) Interlocked.Add(ref UpdatePhaseStats.L2RowTicks, Stopwatch.GetTimestamp() - trow0);

        long tcsr0 = timing ? Stopwatch.GetTimestamp() : 0;
        BuildL2CsrCore(sc, parallelInner ? _parallelExecutor : null);
        if (timing) Interlocked.Add(ref UpdatePhaseStats.L2CsrTicks, Stopwatch.GetTimestamp() - tcsr0);
        ReturnL2Graph(graph);
    }

    /// <summary>
    /// 判断 c2 超簇在当前 L1 表下的布局（入口集合 / 偏移 / flat 映射）是否与原表完全一致；
    /// 一致即可走就地更新（省去整表分配、全表填充与未变更行拷贝）。
    /// 遍历顺序与 BuildL2SuperCluster 完全一致，逐项流式比对。
    /// </summary>
    private bool L2LayoutMatchesOld(L2SuperClusterTable old)
    {
        int startC1X = old.X0 >> 5, endC1X = (old.X1 - 1) >> 5;
        int startC1Y = old.Y0 >> 5, endC1Y = (old.Y1 - 1) >> 5;

        int totalL1 = 0, k = 0, locIdx = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++)
        {
            for (int c1X = startC1X; c1X <= endC1X; c1X++, locIdx++)
            {
                if (old.L1Offsets[locIdx] != totalL1) return false;
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                for (int e1 = 0; e1 < t1.K; e1++)
                {
                    int gx = t1.Gx[e1], gy = t1.Gy[e1];
                    int l2Mask = L2BoundaryMask(old, gx, gy, t1.Sides[e1]);
                    if (l2Mask == 0) continue;
                    if (k >= L2SuperClusterTable.MaxK) continue;
                    if (k >= old.K || old.Gx[k] != gx || old.Gy[k] != gy || old.Sides[k] != (byte)l2Mask
                        || old.L1Cid[k] != c1 || old.L1EntIdx[k] != e1) return false;
                    if (old.L2EntToFlatL1[k] != old.L1Offsets[locIdx] + e1) return false;
                    k++;
                }
                totalL1 += t1.K;
            }
        }
        if (old.L1Offsets[locIdx] != totalL1 || old.TotalL1Nodes != totalL1 || old.K != k) return false;

        // L1NodeToGlobal 覆盖全部 L1 入口（含非 L2 入口）
        int flat = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++)
        {
            for (int c1X = startC1X; c1X <= endC1X; c1X++)
            {
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                for (int e1 = 0; e1 < t1.K; e1++, flat++)
                    if (old.L1NodeToGlobal[flat] != ((c1 << 7) | e1)) return false;
            }
        }
        return true;
    }

    /// <summary>
    /// 布局未变时的 L2 就地更新：只重算 needs 行（就地整行覆盖）并就地重建 CSR，
    /// 复用全部数组；返回拓扑（可达目标集合）是否变化。
    /// </summary>
    private void UpdateL2InPlace(
        L2SuperClusterTable sc, bool parallelInner,
        out bool topoChanged, out bool compDirty, out bool graphChanged)
    {
        sc.ReserveUpdateCapacity = true;
        int kSc = sc.K;
        int totalL1 = sc.TotalL1Nodes;
        topoChanged = false;
        compDirty = false;
        graphChanged = false;
        if (kSc == 0 || totalL1 == 0) return;

        int startC1X = sc.X0 >> 5, startC1Y = sc.Y0 >> 5;
        int endC1X = (sc.X1 - 1) >> 5, endC1Y = (sc.Y1 - 1) >> 5;
        bool timing = UpdatePhaseStats.Enabled;

        var graph = RentL2Graph();
        long t1 = timing ? Stopwatch.GetTimestamp() : 0;
        bool[] needs = SelectL2Rows(sc, sc, graph, _oldL1Scratch, startC1X, startC1Y, endC1X, endC1Y);
        if (timing) Interlocked.Add(ref UpdatePhaseStats.L2SelectTicks, Stopwatch.GetTimestamp() - t1);

        int dirtyRows = 0;
        for (int i = 0; i < kSc; i++) if (needs[i]) dirtyRows++;

        if (timing)
        {
            Interlocked.Increment(ref UpdatePhaseStats.L2IntraCalls);
            Interlocked.Increment(ref UpdatePhaseStats.L2LayoutKept);
            Interlocked.Add(ref UpdatePhaseStats.L2ScKSum, kSc);
            Interlocked.Add(ref UpdatePhaseStats.L2RowsRebuilt, dirtyRows);
            Interlocked.Add(ref UpdatePhaseStats.L2RowsReused, kSc - dirtyRows);
            if (dirtyRows > 0) { Interlocked.Increment(ref UpdatePhaseStats.L2NeedsEval); Interlocked.Add(ref UpdatePhaseStats.L2NeedsRows, dirtyRows); }
        }

        if (dirtyRows > 0)
        {
            long graphStart = timing ? Stopwatch.GetTimestamp() : 0;
            BuildL2LocalGraph(sc, L1Tables, startC1X, startC1Y, endC1X, endC1Y, graph);
            if (timing) Interlocked.Add(ref UpdatePhaseStats.L2GraphTicks, Stopwatch.GetTimestamp() - graphStart);

            long t2 = timing ? Stopwatch.GetTimestamp() : 0;
            int[] dirtyList = ArrayPool<int>.Shared.Rent(dirtyRows);
            try
            {
                int dc = 0;
                for (int i = 0; i < kSc; i++) if (needs[i]) dirtyList[dc++] = i;

                PrepareL2Repair(sc, sc, graph, _oldL1Scratch, startC1X, startC1Y, endC1X, endC1Y, sameIndices: true);
                bool useBuckets = dirtyRows >= 64 && totalL1 >= 512 && L2EdgesFitBuckets(graph, totalL1);
                Array.Clear(graph.ChangedRows, 0, kSc);
                RunL2Rows(sc, graph, parallelInner, dirtyList, dirtyRows, useBuckets, graph.ChangedRows);
                if (timing) Interlocked.Add(ref UpdatePhaseStats.L2RowTicks, Stopwatch.GetTimestamp() - t2);

                int changedCount = 0;
                for (int idx = 0; idx < dirtyRows; idx++)
                {
                    int row = dirtyList[idx];
                    if (graph.ChangedRows[row]) dirtyList[changedCount++] = row;
                }
                long t3 = timing ? Stopwatch.GetTimestamp() : 0;
                if (changedCount > 0 && !TryPatchL2CsrInPlace(sc, dirtyList, changedCount, out graphChanged))
                    topoChanged = RebuildL2CsrInPlace(sc, parallelInner ? _parallelExecutor : null, out compDirty);
                if (timing) Interlocked.Add(ref UpdatePhaseStats.L2CsrTicks, Stopwatch.GetTimestamp() - t3);
            }
            finally
            {
                ArrayPool<int>.Shared.Return(dirtyList);
            }
        }

        ReturnL2Graph(graph);
    }

    /// <summary>
    /// 权重-only 更新：若 dirty 行的可达目标集合与顺序都没变，只改 AdjWeight，
    /// 避免对整个 K² 邻接矩阵做两遍扫描。拓扑一旦变化就返回 false，由调用方全量重建。
    /// </summary>
    private static bool TryPatchL2CsrInPlace(L2SuperClusterTable sc, int[] dirtyList, int nDirty, out bool graphChanged)
    {
        if (nDirty == 0)
        {
            graphChanged = false;
            return true;
        }
        // Keep graphChanged = true on early return false so Publish invalidates _lowerBoundGraph
        // after UpdateL2InPlace falls back to RebuildL2CsrInPlace.
        graphChanged = true;
        int k = sc.K;
        var entToFlat = sc.L2EntToFlatL1;
        var adjOffset = sc.AdjOffset;
        var compact = sc.CompactDistances;
        var wide = sc.L2ToL1DistT;
        var packed = sc.PackedAdjacency;
        var adjTarget = sc.AdjTarget;
        var adjWeight = sc.AdjWeight;
        bool useCompact = compact.Length != 0;
        bool changed = false;

        const int RowBlock = 16;
        Span<int> cursors = stackalloc int[RowBlock];
        Span<int> ends = stackalloc int[RowBlock];

        for (int first = 0; first < nDirty; first += RowBlock)
        {
            int tileLen = Math.Min(RowBlock, nDirty - first);
            for (int r = 0; r < tileLen; r++)
            {
                int row = dirtyList[first + r];
                cursors[r] = adjOffset[row];
                ends[r] = adjOffset[row + 1];
            }

            if (useCompact)
            {
                for (int j = 0; j < k; j++)
                {
                    int rowBase = entToFlat[j] * k;
                    for (int r = 0; r < tileLen; r++)
                    {
                        int i = dirtyList[first + r];
                        if (j == i) continue;
                        ushort d = compact[rowBase + i];
                        if (d == ushort.MaxValue) continue;
                        int cursor = cursors[r];
                        if (cursor >= ends[r]) return false;
                        if (packed.Length != 0)
                        {
                            uint edge = packed[cursor];
                            if ((int)(edge & L2SuperClusterTable.AdjTargetMask) != j) return false;
                            if ((int)(edge >> L2SuperClusterTable.AdjTargetBits) != d)
                            {
                                packed[cursor] = ((uint)d << L2SuperClusterTable.AdjTargetBits) | (uint)j;
                                changed = true;
                            }
                        }
                        else
                        {
                            if (adjTarget[cursor] != j) return false;
                            if (adjWeight[cursor] != d)
                            {
                                adjWeight[cursor] = d;
                                changed = true;
                            }
                        }
                        cursors[r] = cursor + 1;
                    }
                }
            }
            else
            {
                for (int j = 0; j < k; j++)
                {
                    int rowBase = entToFlat[j] * k;
                    for (int r = 0; r < tileLen; r++)
                    {
                        int i = dirtyList[first + r];
                        if (j == i) continue;
                        int d = wide[rowBase + i];
                        if (d == L2SuperClusterTable.Unreachable) continue;
                        int cursor = cursors[r];
                        if (cursor >= ends[r]) return false;
                        if (packed.Length != 0)
                        {
                            uint edge = packed[cursor];
                            if ((int)(edge & L2SuperClusterTable.AdjTargetMask) != j) return false;
                            if (d > L2SuperClusterTable.MaxPackedAdjWeight)
                            {
                                sc.PromoteAdjacency();
                                packed = sc.PackedAdjacency;
                                adjTarget = sc.AdjTarget;
                                adjWeight = sc.AdjWeight;
                                adjWeight[cursor] = d;
                                changed = true;
                            }
                            else if ((int)(edge >> L2SuperClusterTable.AdjTargetBits) != d)
                            {
                                packed[cursor] = ((uint)d << L2SuperClusterTable.AdjTargetBits) | (uint)j;
                                changed = true;
                            }
                        }
                        else
                        {
                            if (adjTarget[cursor] != j) return false;
                            if (adjWeight[cursor] != d)
                            {
                                adjWeight[cursor] = d;
                                changed = true;
                            }
                        }
                        cursors[r] = cursor + 1;
                    }
                }
            }

            for (int r = 0; r < tileLen; r++)
                if (cursors[r] != ends[r]) return false;
        }

        graphChanged = changed;
        return true;
    }

    /// <summary>
    /// 就地重建 CSR（复用数组），返回拓扑（目标集合/偏移）是否变化。
    /// compDirty 只在“删边，或新增边连接了两个不同旧连通分量”时为 true；
    /// 仅在同一旧分量内加边时，CompId 仍然有效，可跳过全局并查集重建。
    /// </summary>
    private static bool RebuildL2CsrInPlace(L2SuperClusterTable sc, IHpaParallelExecutor? executor, out bool compDirty)
    {
        compDirty = false;
        int kSc = sc.K;
        var entToFlat = sc.L2EntToFlatL1;
        if (sc.AdjOffset.Length <= kSc)
        {
            BuildL2CsrCore(sc, executor);
            compDirty = true;
            return true;
        }

        const int Words = (L2SuperClusterTable.MaxK + 63) >> 6;
        Span<int> newOffsets = stackalloc int[L2SuperClusterTable.MaxK + 1];
        Span<ulong> oldBits = stackalloc ulong[Words];
        Span<ulong> newBits = stackalloc ulong[Words];

        int totalEdges = 0, combinedWeights = 0;
        bool topoChanged = false;
        for (int i = 0; i < kSc; i++)
        {
            newOffsets[i] = totalEdges;
            oldBits.Clear();
            newBits.Clear();
            for (int idx = sc.AdjOffset[i]; idx < sc.AdjOffset[i + 1]; idx++)
            {
                int t = sc.ReadAdjacencyTarget(idx);
                oldBits[t >> 6] |= 1UL << (t & 63);
            }

            bool rowChanged = false;
            for (int j = 0; j < kSc; j++)
            {
                if (i == j) continue;
                int d = sc.ReadDistance(entToFlat[j] * kSc + i);
                if (d == L2SuperClusterTable.Unreachable) continue;
                totalEdges++;
                combinedWeights |= d;
                newBits[j >> 6] |= 1UL << (j & 63);
                if ((oldBits[j >> 6] & (1UL << (j & 63))) == 0)
                {
                    rowChanged = true;
                    if (sc.CompId[i] != sc.CompId[j]) compDirty = true;
                }
            }
            for (int w = 0; w < Words; w++)
            {
                if ((oldBits[w] & ~newBits[w]) != 0)
                {
                    rowChanged = true;
                    compDirty = true; // 删边可能拆分分量，保守重建
                }
            }
            if (rowChanged) topoChanged = true;
            if (sc.AdjOffset[i] != newOffsets[i]) topoChanged = true;
        }
        newOffsets[kSc] = totalEdges;
        if (sc.AdjOffset[kSc] != totalEdges) topoChanged = true;

        sc.EnsureAdjacencyCapacity(totalEdges, combinedWeights > L2SuperClusterTable.MaxPackedAdjWeight);
        newOffsets[..(kSc + 1)].CopyTo(sc.AdjOffset);
        FillL2Csr(sc, executor);
        return topoChanged;
    }

    private static void BuildL2Csr(L2SuperClusterTable sc) => BuildL2CsrCore(sc, null);

    private static void BuildL2CsrCore(L2SuperClusterTable sc, IHpaParallelExecutor? executor)
    {
        int k = sc.K;
        sc.EnsureAdjacencyCapacity(0);
        var offsets = sc.AdjOffset.AsSpan(0, k + 1);
        offsets.Clear();
        var compact = sc.CompactDistances;
        var wide = sc.L2ToL1DistT;
        int combinedWeights = 0;
        // Distance columns are contiguous by destination. Prefix sums restore CSR
        // rows without changing the ascending destination order in each row.
        for (int j = 0; j < k; j++)
        {
            int start = sc.L2EntToFlatL1[j] * k;
            if (compact.Length != 0)
            {
                for (int i = 0; i < k; i++)
                    if (i != j && compact[start + i] != ushort.MaxValue)
                        offsets[i + 1]++;
            }
            else
            {
                for (int i = 0; i < k; i++)
                {
                    if (i == j) continue;
                    int distance = wide[start + i];
                    if (distance == L2SuperClusterTable.Unreachable) continue;
                    offsets[i + 1]++;
                    combinedWeights |= distance;
                }
            }
        }
        for (int i = 1; i <= k; i++) offsets[i] += offsets[i - 1];
        sc.EnsureAdjacencyCapacity(offsets[k], combinedWeights > L2SuperClusterTable.MaxPackedAdjWeight);
        FillL2Csr(sc, executor);
    }

    private static void FillL2Csr(L2SuperClusterTable sc, IHpaParallelExecutor? executor)
    {
        int k = sc.K;
        if (k == 0) return;
        const int RowBlock = 16;
        int tiles = (k + RowBlock - 1) / RowBlock;
        if (executor != null && tiles >= 4 && executor.ConcurrencyLevel > 1)
            executor.ParallelFor(0, tiles, tile => FillL2CsrTile(sc, tile * RowBlock, Math.Min((tile + 1) * RowBlock, k)));
        else
            for (int first = 0; first < k; first += RowBlock)
                FillL2CsrTile(sc, first, Math.Min(first + RowBlock, k));
    }

    private static void FillL2CsrTile(L2SuperClusterTable sc, int first, int last)
    {
        int k = sc.K;
        int tileLen = last - first;
        Span<int> cursors = stackalloc int[tileLen];
        sc.AdjOffset.AsSpan(first, tileLen).CopyTo(cursors);
        var entToFlat = sc.L2EntToFlatL1;
        var compact = sc.CompactDistances;
        var packed = sc.PackedAdjacency;
        if (compact.Length != 0 && packed.Length != 0)
        {
            for (int j = 0; j < k; j++)
            {
                int start = entToFlat[j] * k + first;
                uint jBits = (uint)j;
                for (int r = 0; r < tileLen; r++)
                {
                    if (first + r == j) continue;
                    ushort distance = compact[start + r];
                    if (distance == ushort.MaxValue) continue;
                    packed[cursors[r]++] = ((uint)distance << L2SuperClusterTable.AdjTargetBits) | jBits;
                }
            }
            return;
        }
        if (compact.Length != 0)
        {
            var targets = sc.AdjTarget;
            var weights = sc.AdjWeight;
            for (int j = 0; j < k; j++)
            {
                int start = entToFlat[j] * k + first;
                for (int r = 0; r < tileLen; r++)
                {
                    if (first + r == j) continue;
                    ushort distance = compact[start + r];
                    if (distance == ushort.MaxValue) continue;
                    int edge = cursors[r]++;
                    targets[edge] = (short)j;
                    weights[edge] = distance;
                }
            }
            return;
        }
        var wide = sc.L2ToL1DistT;
        if (packed.Length != 0)
        {
            for (int j = 0; j < k; j++)
            {
                int start = entToFlat[j] * k + first;
                uint jBits = (uint)j;
                for (int r = 0; r < tileLen; r++)
                {
                    if (first + r == j) continue;
                    int distance = wide[start + r];
                    if (distance == L2SuperClusterTable.Unreachable) continue;
                    packed[cursors[r]++] = ((uint)distance << L2SuperClusterTable.AdjTargetBits) | jBits;
                }
            }
            return;
        }
        var wTargets = sc.AdjTarget;
        var wWeights = sc.AdjWeight;
        for (int j = 0; j < k; j++)
        {
            int start = entToFlat[j] * k + first;
            for (int r = 0; r < tileLen; r++)
            {
                if (first + r == j) continue;
                int distance = wide[start + r];
                if (distance == L2SuperClusterTable.Unreachable) continue;
                int edge = cursors[r]++;
                wTargets[edge] = (short)j;
                wWeights[edge] = distance;
            }
        }
    }

    private static void RecomputeLocalGroup(L2SuperClusterTable sc)
    {
        if (sc.LocalGroup.Length < sc.K) sc.LocalGroup = new ushort[sc.K];
        Array.Clear(sc.LocalGroup, 0, sc.K);
        LabelL2LocalGroups(sc);
    }

    // LocalGroup starts at zero for unlabelled entries.
    private static void LabelL2LocalGroups(L2SuperClusterTable sc)
    {
        int k = sc.K;
        var entToFlat = sc.L2EntToFlatL1;
        for (int i = 0; i < k; i++)
        {
            if (sc.LocalGroup[i] != 0) continue;
            ushort rep = (ushort)(i + 1);
            sc.LocalGroup[i] = rep;
            for (int j = i + 1; j < k; j++)
                if (sc.ReadDistance(entToFlat[j] * k + i) != L2SuperClusterTable.Unreachable)
                    sc.LocalGroup[j] = rep;
        }
    }

    private void UpdateL2ComponentSummary(int c, L2SuperClusterTable sc)
    {
        _l2CompValid[c] = false;
        int k = sc.K;
        int maskBase = c << 2;
        int groupBase = c << 9;
        _l2BorderMaskLo[maskBase] = 0; _l2BorderMaskHi[maskBase] = 0;
        _l2BorderMaskLo[maskBase + 1] = 0; _l2BorderMaskHi[maskBase + 1] = 0;
        _l2BorderMaskLo[maskBase + 2] = 0; _l2BorderMaskHi[maskBase + 2] = 0;
        _l2BorderMaskLo[maskBase + 3] = 0; _l2BorderMaskHi[maskBase + 3] = 0;
        if (k == 0)
        {
            _l2GroupCount[c] = 0;
            return;
        }

        // Map each entrance i to its dense 0-based LocalGroup index (ascending order of first appearance).
        Span<ushort> denseGroup = stackalloc ushort[k];
        var lg = sc.LocalGroup;
        ushort gCount = 0;
        for (int i = 0; i < k; i++)
        {
            int rep = lg[i] - 1;
            denseGroup[i] = rep == i ? gCount++ : denseGroup[rep];
        }
        _l2GroupCount[c] = gCount;

        var sides = sc.Sides;
        var gx = sc.Gx;
        var gy = sc.Gy;
        int x0 = sc.X0, y0 = sc.Y0;
        var borderGroup = _l2BorderGroup;
        for (int i = 0; i < k; i++)
        {
            int mask = sides[i];
            ushort g = denseGroup[i];
            if ((mask & (1 << (int)Side.Top)) != 0)
            {
                int off = gx[i] - x0;
                if (off < 64) _l2BorderMaskLo[maskBase + (int)Side.Top] |= 1UL << off;
                else _l2BorderMaskHi[maskBase + (int)Side.Top] |= 1UL << (off - 64);
                borderGroup[groupBase + (int)Side.Top * 128 + off] = g;
            }
            if ((mask & (1 << (int)Side.Right)) != 0)
            {
                int off = gy[i] - y0;
                if (off < 64) _l2BorderMaskLo[maskBase + (int)Side.Right] |= 1UL << off;
                else _l2BorderMaskHi[maskBase + (int)Side.Right] |= 1UL << (off - 64);
                borderGroup[groupBase + (int)Side.Right * 128 + off] = g;
            }
            if ((mask & (1 << (int)Side.Bottom)) != 0)
            {
                int off = gx[i] - x0;
                if (off < 64) _l2BorderMaskLo[maskBase + (int)Side.Bottom] |= 1UL << off;
                else _l2BorderMaskHi[maskBase + (int)Side.Bottom] |= 1UL << (off - 64);
                borderGroup[groupBase + (int)Side.Bottom * 128 + off] = g;
            }
            if ((mask & (1 << (int)Side.Left)) != 0)
            {
                int off = gy[i] - y0;
                if (off < 64) _l2BorderMaskLo[maskBase + (int)Side.Left] |= 1UL << off;
                else _l2BorderMaskHi[maskBase + (int)Side.Left] |= 1UL << (off - 64);
                borderGroup[groupBase + (int)Side.Left * 128 + off] = g;
            }
        }
    }

    private void BuildL2AbstractComponents(L2SuperClusterTable[] snap)
    {
        int[] firstGroup = _ufFirstGroup;
        ushort[] groupCounts = _l2GroupCount;

        // Pass 1: Assign contiguous Union-Find IDs from precomputed per-supercluster LocalGroup counts.
        int groupCount = 0;
        for (int c = 0; c < Nc2; c++)
        {
            firstGroup[c] = groupCount;
            groupCount += groupCounts[c];
        }
        if (_ufParent.Length < groupCount)
        {
            int newLen = Math.Max(groupCount, _ufParent.Length * 2);
            _ufParent = new int[newLen];
            _ufRootComp = new int[newLen];
        }
        int[] parent = _ufParent;
        for (int g = 0; g < groupCount; g++) parent[g] = g;

        // Pass 2: Union cross-supercluster border pairs via L1/L2-resident bitmasks and group arrays.
        var maskLo = _l2BorderMaskLo;
        var maskHi = _l2BorderMaskHi;
        var borderGroup = _l2BorderGroup;
        for (int cy = 0; cy < Ncy2; cy++)
        {
            int rowStart = cy * Ncx2;
            for (int cx = 0; cx < Ncx2; cx++)
            {
                int c = rowStart + cx;
                int gCount = groupCounts[c];
                if (gCount == 0) continue;
                int cFirst = firstGroup[c];
                int cMaskBase = c << 2;
                int cGroupBase = c << 9;

                if (cx + 1 < Ncx2)
                {
                    int nc = c + 1;
                    int nCount = groupCounts[nc];
                    if (nCount > 0)
                    {
                        int cSide = cMaskBase + (int)Side.Right;
                        int nSide = (nc << 2) + (int)Side.Left;
                        ulong lo = maskLo[cSide] & maskLo[nSide];
                        ulong hi = maskHi[cSide] & maskHi[nSide];
                        if ((lo | hi) != 0)
                        {
                            int nFirst = firstGroup[nc];
                            if (gCount == 1 && nCount == 1)
                                Union(parent, cFirst, nFirst);
                            else
                            {
                                int cOff = cGroupBase + (int)Side.Right * 128;
                                int nOff = (nc << 9) + (int)Side.Left * 128;
                                while (lo != 0)
                                {
                                    int bit = BitOperations.TrailingZeroCount(lo);
                                    lo &= lo - 1;
                                    Union(parent, cFirst + borderGroup[cOff + bit], nFirst + borderGroup[nOff + bit]);
                                }
                                while (hi != 0)
                                {
                                    int bit = 64 + BitOperations.TrailingZeroCount(hi);
                                    hi &= hi - 1;
                                    Union(parent, cFirst + borderGroup[cOff + bit], nFirst + borderGroup[nOff + bit]);
                                }
                            }
                        }
                    }
                }

                if (cy + 1 < Ncy2)
                {
                    int nc = c + Ncx2;
                    int nCount = groupCounts[nc];
                    if (nCount > 0)
                    {
                        int cSide = cMaskBase + (int)Side.Bottom;
                        int nSide = (nc << 2) + (int)Side.Top;
                        ulong lo = maskLo[cSide] & maskLo[nSide];
                        ulong hi = maskHi[cSide] & maskHi[nSide];
                        if ((lo | hi) != 0)
                        {
                            int nFirst = firstGroup[nc];
                            if (gCount == 1 && nCount == 1)
                                Union(parent, cFirst, nFirst);
                            else
                            {
                                int cOff = cGroupBase + (int)Side.Bottom * 128;
                                int nOff = (nc << 9) + (int)Side.Top * 128;
                                while (lo != 0)
                                {
                                    int bit = BitOperations.TrailingZeroCount(lo);
                                    lo &= lo - 1;
                                    Union(parent, cFirst + borderGroup[cOff + bit], nFirst + borderGroup[nOff + bit]);
                                }
                                while (hi != 0)
                                {
                                    int bit = 64 + BitOperations.TrailingZeroCount(hi);
                                    hi &= hi - 1;
                                    Union(parent, cFirst + borderGroup[cOff + bit], nFirst + borderGroup[nOff + bit]);
                                }
                            }
                        }
                    }
                }
            }
        }

        // Pass 3: Assign deterministic CompId in ascending (c, i) order, writing back only changed superclusters.
        int[] rootComp = _ufRootComp;
        Array.Clear(rootComp, 0, groupCount);
        bool[] compValid = _l2CompValid;
        int[] singleComp = _l2SingleComp;
        int[]?[] multiComp = _l2MultiComp;
        Span<int> repToComp = stackalloc int[L2SuperClusterTable.MaxK];
        int nextId = 1;

        for (int c = 0; c < Nc2; c++)
        {
            int gCount = groupCounts[c];
            if (gCount == 0) continue;
            int cFirst = firstGroup[c];
            if (gCount == 1)
            {
                int root = Find(parent, cFirst);
                int comp = rootComp[root];
                if (comp == 0) rootComp[root] = comp = nextId++;
                if (!compValid[c] || singleComp[c] != comp)
                {
                    var t = snap[c];
                    t.CompId.AsSpan(0, t.K).Fill(comp);
                    singleComp[c] = comp;
                    compValid[c] = true;
                }
            }
            else
            {
                var cached = multiComp[c];
                if (cached == null || cached.Length < gCount)
                {
                    cached = new int[gCount];
                    multiComp[c] = cached;
                    compValid[c] = false;
                }
                bool changed = !compValid[c];
                for (int g = 0; g < gCount; g++)
                {
                    int root = Find(parent, cFirst + g);
                    int comp = rootComp[root];
                    if (comp == 0) rootComp[root] = comp = nextId++;
                    if (cached[g] != comp)
                    {
                        cached[g] = comp;
                        changed = true;
                    }
                }
                if (changed)
                {
                    var t = snap[c];
                    int k = t.K;
                    var lg = t.LocalGroup;
                    var compIds = t.CompId;
                    int g = 0;
                    for (int i = 0; i < k; i++)
                    {
                        int rep = lg[i] - 1;
                        if (rep == i) repToComp[i] = cached[g++];
                        compIds[i] = repToComp[rep];
                    }
                    compValid[c] = true;
                }
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Find(int[] parent, int x)
    {
        while (parent[x] != x)
        {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Union(int[] parent, int a, int b)
    {
        a = Find(parent, a);
        b = Find(parent, b);
        if (a != b) parent[b] = a;
    }

    public void SetCell(int x, int y, bool walkable) =>
        SetCellCost(x, y, walkable ? (byte)1 : (byte)0);

    public void SetCellCost(int x, int y, byte cost)
    {
        int pos = y * W + x;
        if (cost > 31) throw new ArgumentOutOfRangeException(nameof(cost));
        byte before = Walk[pos];
        if (before == cost) return;
        RecordOriginalCosts(x, y);
        if (_costCountsValid) { _costCounts[before]--; _costCounts[cost]++; }
        Walk[pos] = cost;
        if (cost != 1) _l2ComplexMap = true;
        UpdateDiffBits(x, y);
        MarkCellDirty(x, y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void SetRowDiffBit(int x, int y, bool diff)
    {
        int ri = y * _rowWords + (x >> 6);
        ulong rx = 1UL << (x & 63);
        if (diff) _rowDiff[ri] |= rx;
        else _rowDiff[ri] &= ~rx;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void SetColDiffBit(int x, int y, bool diff)
    {
        int ci = x * _colWords + (y >> 6);
        ulong cy = 1UL << (y & 63);
        if (diff) _colDiff[ci] |= cy;
        else _colDiff[ci] &= ~cy;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void UpdateDiffBits(int x, int y)
    {
        int pos = y * W + x;
        byte c = Walk[pos];
        if (x > 0) SetRowDiffBit(x, y, c != Walk[pos - 1]);
        if (x + 1 < W) SetRowDiffBit(x + 1, y, Walk[pos + 1] != c);
        if (y > 0) SetColDiffBit(x, y, c != Walk[pos - W]);
        if (y + 1 < H) SetColDiffBit(x, y + 1, Walk[pos + W] != c);
    }

    private void RebuildDiffBitsets()
    {
        int w = W, h = H, rowWords = _rowWords, colWords = _colWords;
        var walk = Walk;
        var rowDiff = _rowDiff;
        var colDiff = _colDiff;

        void FillRowRange(int y0, int y1)
        {
            for (int y = y0; y < y1; y++)
            {
                int cellRow = y * w, dstRow = y * rowWords;
                for (int wi = 0; wi < rowWords; wi++)
                {
                    int xStart = wi << 6;
                    int xEnd = Math.Min(w, xStart + 64);
                    ulong bits = 0;
                    int x0 = xStart == 0 ? 1 : xStart;
                    for (int x = x0; x < xEnd; x++)
                        if (walk[cellRow + x] != walk[cellRow + x - 1]) bits |= 1UL << (x - xStart);
                    rowDiff[dstRow + wi] = bits;
                }
            }
        }

        void FillColRange(int x0, int x1)
        {
            for (int x = x0; x < x1; x++)
            {
                int dstCol = x * colWords;
                for (int wi = 0; wi < colWords; wi++)
                {
                    int yStart = wi << 6;
                    int yEnd = Math.Min(h, yStart + 64);
                    ulong bits = 0;
                    int y0 = yStart == 0 ? 1 : yStart;
                    for (int y = y0; y < yEnd; y++)
                        if (walk[y * w + x] != walk[(y - 1) * w + x]) bits |= 1UL << (y - yStart);
                    colDiff[dstCol + wi] = bits;
                }
            }
        }

        if (w * h >= 262144 && _parallelExecutor.ConcurrencyLevel > 1)
        {
            int rowChunks = Math.Min(h, Math.Max(2, _parallelExecutor.ConcurrencyLevel * 2));
            int rowStep = (h + rowChunks - 1) / rowChunks;
            _parallelExecutor.ParallelFor(0, rowChunks, c =>
            {
                int y0 = c * rowStep, y1 = Math.Min(h, y0 + rowStep);
                if (y0 < y1) FillRowRange(y0, y1);
            });
            int colChunks = Math.Min(w, Math.Max(2, _parallelExecutor.ConcurrencyLevel * 2));
            int colStep = (w + colChunks - 1) / colChunks;
            _parallelExecutor.ParallelFor(0, colChunks, c =>
            {
                int x0 = c * colStep, x1 = Math.Min(w, x0 + colStep);
                if (x0 < x1) FillColRange(x0, x1);
            });
        }
        else
        {
            FillRowRange(0, h);
            FillColRange(0, w);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsClear(ulong[] bits, int offset, int a, int b)
    {
        int lo = Math.Min(a, b), hi = Math.Max(a, b);
        int first = lo >> 6, last = hi >> 6;
        ref ulong baseRef = ref Unsafe.Add(ref System.Runtime.InteropServices.MemoryMarshal.GetArrayDataReference(bits), offset);
        ulong firstMask = ulong.MaxValue << (lo & 63);
        if (first == last)
            return (Unsafe.Add(ref baseRef, first) & firstMask & (ulong.MaxValue >> (63 - (hi & 63)))) == 0;
        if ((Unsafe.Add(ref baseRef, first) & firstMask) != 0)
            return false;
        for (int i = first + 1; i < last; i++)
            if (Unsafe.Add(ref baseRef, i) != 0)
                return false;
        return (Unsafe.Add(ref baseRef, last) & (ulong.MaxValue >> (63 - (hi & 63)))) == 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsRowUniform(int y, int x0, int x1)
    {
        if (x0 == x1) return true;
        int lo = x0 < x1 ? x0 : x1;
        int hi = x0 < x1 ? x1 : x0;
        return IsClear(_rowDiff, y * _rowWords, lo + 1, hi);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsColumnUniform(int x, int y0, int y1)
    {
        if (y0 == y1) return true;
        int lo = y0 < y1 ? y0 : y1;
        int hi = y0 < y1 ? y1 : y0;
        return IsClear(_colDiff, x * _colWords, lo + 1, hi);
    }

    // 返回从 pos 出发沿左/右（或上/下）两侧的最大匀权区间 [minPos, maxPos]：
    // 任意目标 b 满足 b == pos || IsUniform(pos + step, b) 当且仅当 b ∈ [minPos, maxPos]。
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void GetUniformRange(ulong[] bits, int offset, int limit, int pos, out int minPos, out int maxPos)
    {
        ref ulong baseRef = ref Unsafe.Add(ref System.Runtime.InteropServices.MemoryMarshal.GetArrayDataReference(bits), offset);

        int end = pos - 1;
        if (end <= 0)
        {
            minPos = 0;
        }
        else
        {
            int wi = end >> 6;
            ulong word = Unsafe.Add(ref baseRef, wi) & (ulong.MaxValue >> (63 - (end & 63)));
            if (word != 0)
            {
                minPos = (wi << 6) + (63 - System.Numerics.BitOperations.LeadingZeroCount(word));
            }
            else
            {
                minPos = 0;
                while (--wi >= 0)
                {
                    word = Unsafe.Add(ref baseRef, wi);
                    if (word != 0)
                    {
                        minPos = (wi << 6) + (63 - System.Numerics.BitOperations.LeadingZeroCount(word));
                        break;
                    }
                }
            }
        }

        int start = pos + 2;
        if (start >= limit)
        {
            maxPos = limit - 1;
        }
        else
        {
            int wi = start >> 6;
            int wordCount = (limit + 63) >> 6;
            ulong word = Unsafe.Add(ref baseRef, wi) & (ulong.MaxValue << (start & 63));
            if (word != 0)
            {
                int bit = (wi << 6) + System.Numerics.BitOperations.TrailingZeroCount(word);
                maxPos = (bit < limit ? bit : limit) - 1;
            }
            else
            {
                maxPos = limit - 1;
                while (++wi < wordCount)
                {
                    word = Unsafe.Add(ref baseRef, wi);
                    if (word != 0)
                    {
                        int bit = (wi << 6) + System.Numerics.BitOperations.TrailingZeroCount(word);
                        maxPos = (bit < limit ? bit : limit) - 1;
                        break;
                    }
                }
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void GetRowUniformRange(int y, int ax, out int minX, out int maxX) =>
        GetUniformRange(_rowDiff, y * _rowWords, W, ax, out minX, out maxX);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void GetColumnUniformRange(int x, int ay, out int minY, out int maxY) =>
        GetUniformRange(_colDiff, x * _colWords, H, ay, out minY, out maxY);

    // 起点格权不计入路径代价；只要进入的两段都匀权且等于全局 MinimumCost，即为严格全局最优。
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int DirectLOrder(int sx, int sy, int gx, int gy)
    {
        int minCost = MinimumCost;
        if (Walk[gy * W + gx] != minCost) return 0;
        int stepX = gx > sx ? 1 : -1;
        int stepY = gy > sy ? 1 : -1;

        bool h1 = gx == sx || (Walk[sy * W + gx] == minCost && IsRowUniform(sy, sx + stepX, gx));
        if (h1 && (gy == sy || IsColumnUniform(gx, sy + stepY, gy)))
            return 1;

        if (gx != sx && gy != sy)
        {
            if (Walk[gy * W + sx] == minCost &&
                IsColumnUniform(sx, sy + stepY, gy) &&
                IsRowUniform(gy, sx + stepX, gx))
                return 2;
        }
        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkCellDirty(int x, int y)
    {
        int cid = Cid1Of(x, y);
        if (_dirtyL1[cid] == 0) { _dirtyL1[cid] = 1; _dirtyL1List.Add(cid); }
        if ((x & 31) == 0 || (x & 31) == 31 || (y & 31) == 0 || (y & 31) == 31)
            _dirtyL1[Cid1Of(x, y)] = 2;
        if ((x & (Cs1 - 1)) == 0 && x > 0) MarkL1Dirty(Cid1Of(x - 1, y));
        if ((x & (Cs1 - 1)) == Cs1 - 1 && x + 1 < W) MarkL1Dirty(Cid1Of(x + 1, y));
        if ((y & (Cs1 - 1)) == 0 && y > 0) MarkL1Dirty(Cid1Of(x, y - 1));
        if ((y & (Cs1 - 1)) == Cs1 - 1 && y + 1 < H) MarkL1Dirty(Cid1Of(x, y + 1));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkL1Dirty(int c)
    {
        if (_dirtyL1[c] != 0) { _dirtyL1[c] = 2; return; }
        _dirtyL1[c] = 2;
        _dirtyL1List.Add(c);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkL2Dirty(int c)
    {
        if (_dirtyL2[c] != 0) return;
        _dirtyL2[c] = 1;
        _dirtyL2List.Add(c);
    }

    public void SetRegion(int x0, int y0, int x1, int y1, bool walkable) =>
        SetRegionCost(x0, y0, x1, y1, walkable ? (byte)1 : (byte)0);

    public void SetRegionCost(int x0, int y0, int x1, int y1, byte cost)
    {
        x0 = Math.Max(0, x0);
        y0 = Math.Max(0, y0);
        x1 = Math.Min(W, x1);
        y1 = Math.Min(H, y1);
        if (cost > 31) throw new ArgumentOutOfRangeException(nameof(cost));
        if (x0 >= x1 || y0 >= y1) return;
        if (cost != 1) _l2ComplexMap = true;

        for (int y = y0; y < y1; y++)
        {
            int row = y * W;
            for (int x = x0; x < x1; x++)
            {
                int pos = row + x;
                byte before = Walk[pos];
                if (before == cost) continue;
                RecordOriginalCosts(x, y);
                if (_costCountsValid) { _costCounts[before]--; _costCounts[cost]++; }
                Walk[pos] = cost;
                UpdateDiffBits(x, y);
                MarkCellDirty(x, y);
            }
        }
    }

    public (int l1Rebuilt, int l1Changed, int l2Rebuilt) ApplyUpdates()
    {
        if (L1Tables is null)
            throw new InvalidOperationException("Build()之后才能 ApplyUpdates()");

        // Reconstruct dirty clusters from net changes, including cells edited back to their original cost.
        foreach (int cid in _dirtyL1List) { _dirtyL1[cid] = 0; _l1ChangedCellCount[cid] = 0; }
        _dirtyL1List.Clear();
        foreach (int cid in _editedClusters)
        {
            var (x0, y0, x1, y1) = ClusterBounds1(cid);
            byte[] original = _originalCosts[cid]!;
            int local = 0;
            for (int y = y0; y < y1; y++)
                for (int x = x0; x < x1; x++, local++)
                    if (Walk[y * W + x] != original[local])
                    {
                        _l1ChangedCellCount[cid]++;
                        MarkCellDirty(x, y);
                    }
            _originalRecorded[cid] = false;
        }
        _editedClusters.Clear();
        RefreshCostRange();
        int dirtyCount = _dirtyL1List.Count;
        if (dirtyCount == 0) return (0, 0, 0);
        foreach (int cid in _dirtyL1List) L1DistanceRevision[cid]++;
        _retiredL1.Clear();

        bool timing = UpdatePhaseStats.Enabled;
        long ts = timing ? Stopwatch.GetTimestamp() : 0;
        long l1Start = ts;

        if (_updateL1Tables.Length < dirtyCount) _updateL1Tables = new L1ClusterTable[(dirtyCount + 7) & ~7];
        var newTables = _updateL1Tables;
        for (int i = 0; i < dirtyCount; i++)
            newTables[i] = RentL1Table();
        if (dirtyCount > 8)
        {
            _parallelExecutor.ParallelFor(0, dirtyCount, i => PrepareUpdatedL1(_dirtyL1List[i], newTables[i]));
        }
        else
        {
            for (int i = 0; i < dirtyCount; i++)
                PrepareUpdatedL1(_dirtyL1List[i], newTables[i]);
        }
        if (timing)
        {
            long t1 = Stopwatch.GetTimestamp();
            UpdatePhaseStats.L1EntTicks += t1 - ts;
            ts = t1;
        }

        BuildL1FlowFields(newTables, dirtyCount);

        if (timing)
        {
            long t2 = Stopwatch.GetTimestamp();
            UpdatePhaseStats.L1FlowTicks += t2 - ts;
            ts = t2;
        }

        long tCmp0 = timing ? Stopwatch.GetTimestamp() : 0;
        int changed = 0;
        for (int i = 0; i < dirtyCount; i++)
        {
            int c = _dirtyL1List[i];
            _dirtyL1[c] = 0;
            var t = newTables[i];
            var old = L1Tables[c];
            bool sameStructure = L1StructEqual(t, old);
            if (sameStructure &&
                t.NibbleSpan.SequenceEqual(old.NibbleSpan) &&
                t.LocalCostSpan.SequenceEqual(old.LocalCostSpan))
            {
                ReturnL1Table(t);
                continue;
            }
            L1Tables[c] = t;
            _retiredL1.Add(old);
            if (!sameStructure)
            {
                changed++;
                int cx = c % Ncx1, cy = c / Ncx1;
                MarkL2Dirty(Cid2Of(cx << 5, cy << 5));
            }
        }

        if (timing)
        {
            UpdatePhaseStats.L1CmpTicks += Stopwatch.GetTimestamp() - tCmp0;
            UpdatePhaseStats.L1Ticks += Stopwatch.GetTimestamp() - l1Start;
            ts = Stopwatch.GetTimestamp();
        }

        int l2Rebuilt = 0;
        if (changed > 0)
        {
            bool compDirtyL2 = false;
            if (_updateFastDirty.Length < Nc2) _updateFastDirty = new bool[Nc2];
            Array.Clear(_updateFastDirty, 0, Nc2);
            var fastDirty = _updateFastDirty;
            int l2Dirty = _dirtyL2List.Count;

            // 分区：布局未变 → 就地更新（多数情况，免分配/免拷贝/免全表填充）；布局变化 → 全量重建+比较交换
            if (_updateInPlace.Length < l2Dirty)
            {
                _updateInPlace = new bool[l2Dirty];
                _updateInPlaceTopo = new bool[l2Dirty];
                _updateInPlaceCompDirty = new bool[l2Dirty];
                _updateInPlaceGraphChanged = new bool[l2Dirty];
            }
            Array.Clear(_updateInPlace, 0, l2Dirty);
            Array.Clear(_updateInPlaceTopo, 0, l2Dirty);
            Array.Clear(_updateInPlaceCompDirty, 0, l2Dirty);
            Array.Clear(_updateInPlaceGraphChanged, 0, l2Dirty);
            if (_updateNewScs.Length < l2Dirty) _updateNewScs = new L2SuperClusterTable?[l2Dirty];
            Array.Clear(_updateNewScs, 0, l2Dirty);
            var inPlace = _updateInPlace;
            var inPlaceTopo = _updateInPlaceTopo;
            var inPlaceCompDirty = _updateInPlaceCompDirty;
            var inPlaceGraphChanged = _updateInPlaceGraphChanged;
            var newScs = _updateNewScs;
            int inPlaceCount = 0;
            for (int i = 0; i < l2Dirty; i++)
            {
                int c2 = _dirtyL2List[i];
                if (L2LayoutMatchesOld(L2Tables[c2]))
                {
                    inPlace[i] = true;
                    inPlaceCount++;
                }
            }

            if (inPlaceCount > 0)
            {
                if (inPlaceCount > 4)
                {
                    _parallelExecutor.ParallelFor(0, l2Dirty, i =>
                    {
                        if (!inPlace[i]) return;
                        UpdateL2InPlace(L2Tables[_dirtyL2List[i]], parallelInner: false,
                            out inPlaceTopo[i], out inPlaceCompDirty[i], out inPlaceGraphChanged[i]);
                    });
                }
                else
                {
                    for (int i = 0; i < l2Dirty; i++)
                    {
                        if (!inPlace[i]) continue;
                        UpdateL2InPlace(L2Tables[_dirtyL2List[i]], parallelInner: true,
                            out inPlaceTopo[i], out inPlaceCompDirty[i], out inPlaceGraphChanged[i]);
                    }
                }
            }

            void Publish(int i)
            {
                int c2 = _dirtyL2List[i];
                _dirtyL2[c2] = 0;
                l2Rebuilt++;

                if (inPlace[i])
                {
                    bool boundaryChanged = !L2BoundaryCostsUnchanged(L2Tables[c2]);
                    if (inPlaceGraphChanged[i] || boundaryChanged)
                        _lowerBoundGraph?.Invalidate(c2, internalChanged: inPlaceGraphChanged[i], boundaryChanged: boundaryChanged, entrancesChanged: false);
                    if (inPlaceTopo[i])
                    {
                        if (inPlaceCompDirty[i]) compDirtyL2 = true;
                        RecomputeLocalGroup(L2Tables[c2]);
                        UpdateL2ComponentSummary(c2, L2Tables[c2]);
                    }
                    return;
                }

                var nsc = newScs[i]!;
                newScs[i] = null;
                var oldSc = L2Tables[c2];
                bool entrancesChanged = !L2EntranceSetEqual(nsc, oldSc);
                bool topoEqual = !entrancesChanged && L2TopoEqual(nsc, oldSc);
                bool internalChanged = !topoEqual || !nsc.AdjacencyEqual(oldSc);
                bool boundaryChanged2 = !L2BoundaryCostsUnchanged(oldSc);
                if (internalChanged || boundaryChanged2)
                    _lowerBoundGraph?.Invalidate(c2, internalChanged, boundaryChanged2, entrancesChanged);
                if (entrancesChanged) fastDirty[c2] = true;
                if (topoEqual) oldSc.CompId.AsSpan().CopyTo(nsc.CompId);
                else { compDirtyL2 = true; UpdateL2ComponentSummary(c2, nsc); }
                L2Tables[c2] = nsc;
                ReturnL2Table(oldSc);
            }

            for (int i = 0; i < l2Dirty; i++) if (inPlace[i]) Publish(i);
            // Publish bounded waves so old large tables can be reused by the next wave.
            const int RebuildWave = 8;
            for (int first = 0; first < l2Dirty; first += RebuildWave)
            {
                int last = Math.Min(l2Dirty, first + RebuildWave), work = 0;
                for (int i = first; i < last; i++) if (!inPlace[i]) work++;
                if (work > 4)
                    _parallelExecutor.ParallelFor(first, last, i =>
                    {
                        if (inPlace[i]) return;
                        int c2 = _dirtyL2List[i];
                        newScs[i] = BuildL2SuperCluster(c2, oldSc: L2Tables[c2], oldL1: _oldL1Scratch);
                    });
                else
                    for (int i = first; i < last; i++)
                    {
                        if (inPlace[i]) continue;
                        int c2 = _dirtyL2List[i];
                        newScs[i] = BuildL2SuperCluster(c2, parallelInner: true, oldSc: L2Tables[c2], oldL1: _oldL1Scratch);
                    }
                for (int i = first; i < last; i++) if (!inPlace[i]) Publish(i);
            }
            // 释放本轮对新建表的额外引用（已交换进 L2Tables 的仍存活）
            Array.Clear(newScs, 0, l2Dirty);
            _dirtyL2List.Clear();

            if (timing)
            {
                UpdatePhaseStats.L2Ticks += Stopwatch.GetTimestamp() - ts;
                ts = Stopwatch.GetTimestamp();
            }

            if (_updateSliceDone.Length < Nc2) _updateSliceDone = new bool[Nc2];
            Array.Clear(_updateSliceDone, 0, Nc2);
            var sliceDone = _updateSliceDone;
            for (int c2 = 0; c2 < Nc2; c2++)
            {
                if (!fastDirty[c2]) continue;
                if (!sliceDone[c2])
                {
                    BuildFastLookupsFor(c2);
                    sliceDone[c2] = true;
                }
                for (int sb = 0; sb < 4; sb++)
                {
                    int nc = NeighborCid2(c2, (Side)sb);
                    if (nc >= 0 && !sliceDone[nc])
                    {
                        BuildFastLookupsFor(nc);
                        sliceDone[nc] = true;
                    }
                }
            }

            if (timing)
            {
                UpdatePhaseStats.FastLookupTicks += Stopwatch.GetTimestamp() - ts;
                ts = Stopwatch.GetTimestamp();
            }

            if (compDirtyL2)
            {
                BuildL2AbstractComponents(L2Tables);
                if (timing) UpdatePhaseStats.CompL2Runs++;
            }

            if (timing)
                UpdatePhaseStats.CompTicks += Stopwatch.GetTimestamp() - ts;
        }

        // 仅按本次脏簇索引增量同步 _oldL1Scratch，省去全图 Nc1 引用拷贝
        for (int i = 0; i < dirtyCount; i++)
        {
            int c = _dirtyL1List[i];
            _oldL1Scratch[c] = L1Tables[c];
        }

        // 被替换的旧表现在已不再被任何引用使用，回池复用其大数组
        for (int i = 0; i < _retiredL1.Count; i++) ReturnL1Table(_retiredL1[i]);
        _retiredL1.Clear();
        Array.Clear(newTables, 0, dirtyCount);
        _dirtyL1List.Clear();

        if (EnableLowerBoundHeuristic)
        {
            if (_lowerBoundGraph != null) _lowerBoundGraph.Ensure(this);
            else if (IsLowerBoundUseful) GetLowerBoundGraph();
        }
        MapVersion++;
        NavigationRevision++;
        return (dirtyCount, changed, l2Rebuilt);
    }

    private static bool L1StructEqual(L1ClusterTable a, L1ClusterTable b) =>
        a.K == b.K &&
        a.Gx.AsSpan(0, a.K).SequenceEqual(b.Gx.AsSpan(0, b.K)) &&
        a.Gy.AsSpan(0, a.K).SequenceEqual(b.Gy.AsSpan(0, b.K)) &&
        a.Sides.AsSpan(0, a.K).SequenceEqual(b.Sides.AsSpan(0, b.K)) &&
        a.DistSpan.SequenceEqual(b.DistSpan);

    private static bool L2EntranceSetEqual(L2SuperClusterTable a, L2SuperClusterTable b) =>
        a.K == b.K &&
        a.Gx.AsSpan().SequenceEqual(b.Gx) &&
        a.Gy.AsSpan().SequenceEqual(b.Gy) &&
        a.Sides.AsSpan().SequenceEqual(b.Sides);

    private static bool L2TopoEqual(L2SuperClusterTable a, L2SuperClusterTable b) =>
        L2EntranceSetEqual(a, b) &&
        a.AdjOffset.AsSpan(0, a.K + 1).SequenceEqual(b.AdjOffset.AsSpan(0, b.K + 1)) &&
        a.AdjacencyTargetsEqual(b);
}

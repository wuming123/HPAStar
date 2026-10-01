using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;

namespace HPAStar;

public sealed class HpaStar2Level {
    public const int Cs1 = 32;
    public const int Cs2 = 128;

    internal readonly int W, H;
    internal readonly int Ncx1, Ncy1, Nc1;
    internal readonly int Ncx2, Ncy2, Nc2;
    internal readonly byte[] Walk;

    internal L1ClusterTable[] L1Tables = null!;
    internal L2SuperClusterTable[] L2Tables = null!;

    // 打包坐标：x<<16 | y（W/H≤2048，位宽安全）。原 FlatGx2/FlatGy2 两张 int 表合并为一次加载，
    // 降低抽象 A* Relax 内层的 cache miss
    internal int[] FlatPos2 = Array.Empty<int>();

    // 角落入口最多有两个跨界配对（两条边各一个）。原 BoundaryPartnerA/B 两张 int 表打包为一张 long 表：
    // 低 32 位=A 配对，高 32 位=B 配对，各以 -1 为"无"哨兵（初始值 -1L 两半均为 -1）
    internal long[] BoundaryPartner = Array.Empty<long>();

    /// <summary>入口间距：0=长开口段只在两端放入口（原版行为）；&gt;0=长开口段每隔entranceSpacing格补一个内部入口（降低开阔地形绕路，代价是流场内存与构建时间同比增加）</summary>
    private readonly int _entranceSpacing;

    // 增量更新脏标记：SetCell/SetRegion 只写 Walk 与脏位，ApplyUpdates 统一冲刷重建
    private readonly byte[] _dirtyL1;
    private readonly byte[] _dirtyL2;
    private readonly List<int> _dirtyL1List = new();
    private readonly List<int> _dirtyL2List = new();
    private readonly ulong[] _blockedRows, _blockedCols;
    private readonly int _rowWords, _colWords;

    /// <summary>每次 ApplyUpdates 实际冲刷了脏数据时 +1，供外部做缓存失效判断</summary>
    public int MapVersion { get; private set; }

    /// <summary>
    /// Build/ApplyUpdates 期间因 L2 入口掩码超过 2 bit（仅超簇宽度≤2 的退化地图尺寸，如边长 mod 128 == 1）
    /// 而丢弃的跨界边累计数。正常地图恒为 0；非 0 时抽象搜索丢边会退化为 Uncertain 由扁平引擎兜住，
    /// 结果仍正确，仅性能受损——非 0 即应检查地图尺寸。
    /// </summary>
    public int DroppedBoundaryEdges { get; private set; }

    public HpaStar2Level(byte[] walk, int w, int h, int entranceSpacing = 0) {
        Walk = walk;
        W = w;
        H = h;
        _entranceSpacing = entranceSpacing;
        Ncx1 = (W + Cs1 - 1) / Cs1;
        Ncy1 = (H + Cs1 - 1) / Cs1;
        Nc1 = Ncx1 * Ncy1;
        Ncx2 = (W + Cs2 - 1) / Cs2;
        Ncy2 = (H + Cs2 - 1) / Cs2;
        Nc2 = Ncx2 * Ncy2;
        _dirtyL1 = new byte[Nc1];
        _dirtyL2 = new byte[Nc2];
        _rowWords = (W + 63) >> 6;
        _colWords = (H + 63) >> 6;
        _blockedRows = new ulong[H * _rowWords];
        _blockedCols = new ulong[W * _colWords];
    }

    public QueryContext2Level CreateContext() => new(this);

    public void Build() {
        Array.Clear(_dirtyL1);
        Array.Clear(_dirtyL2);
        _dirtyL1List.Clear();
        _dirtyL2List.Clear();
        Array.Clear(_blockedRows);
        Array.Clear(_blockedCols);
        for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            if (Walk[y * W + x] != 1) SetBlockedBit(x, y, true);

        var l1 = new L1ClusterTable[Nc1];
        Parallel.For(0, Nc1, c => {
            l1[c] = BuildL1Entrances(c);
            BuildL1FlowField(l1[c]);
        });
        L1Tables = l1;

        var l2 = new L2SuperClusterTable[Nc2];
        Parallel.For(0, Nc2, c => { l2[c] = BuildL2SuperCluster(c); });
        BuildL2AbstractComponents(l2);
        L2Tables = l2;

        BuildFastLookups();
    }

    private void BuildFastLookups() {
        int totalNodes = Nc2 * 512;
        FlatPos2 = new int[totalNodes];
        BoundaryPartner = new long[totalNodes];
        Array.Fill(BoundaryPartner, -1L);

        DroppedBoundaryEdges = 0;
        for (int c = 0; c < Nc2; c++) BuildFastLookupsFor(c);
    }

    // 单个超簇的切片重建：先清空本簇节点的配对（旧入口可能已消失或索引已变），再按当前 L2Tables 重算。
    // 配对是双向的——本簇入口变化会让邻居节点持有指向本簇旧索引的悬空配对，因此增量更新时
    // 脏超簇的 4 个邻居也必须各调一次本方法（由 ApplyUpdates 负责）。
    private void BuildFastLookupsFor(int c) {
        var sc = L2Tables[c];
        int nodeBase = c << 9;
        for (int i = 0; i < 512; i++) {
            BoundaryPartner[nodeBase | i] = -1L;
            // Flat 坐标一并清零：K 缩小时抹掉旧入口残留，保持增量结果与全量 Build 逐字节一致
            FlatPos2[nodeBase | i] = 0;
        }

        for (int i = 0; i < sc.K; i++) {
            int node = nodeBase | i;
            FlatPos2[node] = (sc.Gx[i] << 16) | sc.Gy[i];

            // 掩码逐边走：角落入口的两条跨界边都登记；偏移按边现算（Top/Bottom用x偏移，Left/Right用y偏移）
            int mask = sc.Sides[i];
            for (int sb = 0; sb < 4; sb++) {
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
                    // 高 32 位保持 -1 哨兵，只写低半
                    BoundaryPartner[node] = (bp & unchecked((long)0xFFFFFFFF00000000)) | (uint)partner;
                else if ((int)(bp >> 32) < 0)
                    BoundaryPartner[node] = (bp & 0xFFFFFFFF) | ((long)partner << 32);
                else DroppedBoundaryEdges++; // 掩码>2bit（退化地图尺寸）：丢弃并计数，正确性由Uncertain兜底
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Cid1Of(int x, int y) => (y / Cs1) * Ncx1 + (x / Cs1);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Cid2Of(int x, int y) => (y / Cs2) * Ncx2 + (x / Cs2);

    internal (int, int, int, int) ClusterBounds1(int c) {
        int cx = c % Ncx1, cy = c / Ncx1, x0 = cx * Cs1, y0 = cy * Cs1;
        return (x0, y0, Math.Min(x0 + Cs1, W), Math.Min(y0 + Cs1, H));
    }

    internal (int, int, int, int) ClusterBounds2(int c) {
        int cx = c % Ncx2, cy = c / Ncx2, x0 = cx * Cs2, y0 = cy * Cs2;
        return (x0, y0, Math.Min(x0 + Cs2, W), Math.Min(y0 + Cs2, H));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int NeighborCid1(int c, Side s) {
        int cx = c % Ncx1, cy = c / Ncx1;
        return s switch {
            Side.Top => cy > 0 ? c - Ncx1 : -1,
            Side.Bottom => cy < Ncy1 - 1 ? c + Ncx1 : -1,
            Side.Left => cx > 0 ? c - 1 : -1,
            _ => cx < Ncx1 - 1 ? c + 1 : -1,
        };
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int NeighborCid2(int c, Side s) {
        int cx = c % Ncx2, cy = c / Ncx2;
        return s switch {
            Side.Top => cy > 0 ? c - Ncx2 : -1,
            Side.Bottom => cy < Ncy2 - 1 ? c + Ncx2 : -1,
            Side.Left => cx > 0 ? c - 1 : -1,
            _ => cx < Ncx2 - 1 ? c + 1 : -1,
        };
    }

    private L1ClusterTable BuildL1Entrances(int c) {
        var t = new L1ClusterTable { Cid = c };
        (t.X0, t.Y0, t.X1, t.Y1) = ClusterBounds1(c);
        for (int i = 0; i < t.Slot.Length; i++) t.Slot[i] = -1;

        Span<byte> tmpLx = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpLy = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpSides = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpOffs = stackalloc byte[L1ClusterTable.MaxK];
        Span<int> tmpGx = stackalloc int[L1ClusterTable.MaxK];
        Span<int> tmpGy = stackalloc int[L1ClusterTable.MaxK];
        Span<bool> open = stackalloc bool[Cs1];

        if (t.Y0 > 0)
            ScanL1Side(t, Side.Top, FillRow(t.X0, t.X1, t.Y0, -1, open), open, t.X0, t.Y0, true, _entranceSpacing,
                tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.X1 < W)
            ScanL1Side(t, Side.Right, FillCol(t.X1 - 1, t.Y0, t.Y1, +1, open), open, t.X1 - 1, t.Y0, false,
                _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.Y1 < H)
            ScanL1Side(t, Side.Bottom, FillRow(t.X0, t.X1, t.Y1 - 1, +1, open), open, t.X0, t.Y1 - 1, true,
                _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.X0 > 0)
            ScanL1Side(t, Side.Left, FillCol(t.X0, t.Y0, t.Y1, -1, open), open, t.X0, t.Y0, false, _entranceSpacing,
                tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);

        int k = t.K;
        t.Lx = tmpLx[..k].ToArray();
        t.Ly = tmpLy[..k].ToArray();
        t.Sides = tmpSides[..k].ToArray();
        t.Offs = tmpOffs[..k].ToArray();
        t.Gx = tmpGx[..k].ToArray();
        t.Gy = tmpGy[..k].ToArray();
        t.Dist = new ushort[k * k];
        Array.Fill(t.Dist, (ushort)0xFFFF);
        return t;
    }

    private int FillRow(int x0, int x1, int y, int dy, Span<bool> open) {
        int n = x1 - x0;
        for (int i = 0; i < n; i++) open[i] = Walk[x0 + i + y * W] == 1 && Walk[x0 + i + (y + dy) * W] == 1;
        return n;
    }

    private int FillCol(int x, int y0, int y1, int dx, Span<bool> open) {
        int n = y1 - y0;
        for (int i = 0; i < n; i++) open[i] = Walk[x + (y0 + i) * W] == 1 && Walk[x + dx + (y0 + i) * W] == 1;
        return n;
    }

    // spacing>0 时，长开口段除两端外每隔 spacing 格补一个内部入口（治开阔地形绕路；0=与原版一致）。
    // 两侧cluster对同一条边的开口掩码一致、规则确定，所以入口偏移天然对齐，Slot配对不受影响。
    private static void ScanL1Side(L1ClusterTable t, Side s, int n, Span<bool> open, int bx, int by, bool horiz,
        int spacing,
        Span<byte> tmpLx, Span<byte> tmpLy, Span<byte> tmpSides, Span<byte> tmpOffs, Span<int> tmpGx, Span<int> tmpGy) {
        int i = 0;
        while (i < n && t.K < L1ClusterTable.MaxK) {
            if (open[i]) {
                int j = i;
                while (j + 1 < n && open[j + 1]) j++;
                int len = j - i + 1;
                if (len <= 5) PutL1(t, s, (i + j) / 2, bx, by, horiz, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
                else {
                    PutL1(t, s, i, bx, by, horiz, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
                    if (spacing > 0)
                        for (int o = i + spacing; o < j && t.K < L1ClusterTable.MaxK; o += spacing)
                            PutL1(t, s, o, bx, by, horiz, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
                    if (t.K < L1ClusterTable.MaxK)
                        PutL1(t, s, j, bx, by, horiz, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
                }

                i = j + 1;
            }
            else i++;
        }
    }

    private static void PutL1(L1ClusterTable t, Side s, int off, int bx, int by, bool horiz,
        Span<byte> tmpLx, Span<byte> tmpLy, Span<byte> tmpSides, Span<byte> tmpOffs, Span<int> tmpGx, Span<int> tmpGy) {
        int gx = horiz ? bx + off : bx, gy = horiz ? by : by + off;
        byte lx = (byte)(gx - t.X0), ly = (byte)(gy - t.Y0);
        // 角落格去重：必须把新边并进掩码，并补上该边的Slot反查——两条边的跨界边都保留
        for (int i = 0; i < t.K; i++)
            if (tmpLx[i] == lx && tmpLy[i] == ly) {
                tmpSides[i] |= (byte)(1 << (int)s);
                t.Slot[(int)s * 32 + off] = (sbyte)i;
                return;
            }

        if (t.K >= L1ClusterTable.MaxK) return;
        int idx = t.K++;
        tmpLx[idx] = lx;
        tmpLy[idx] = ly;
        tmpSides[idx] = (byte)(1 << (int)s);
        tmpOffs[idx] = (byte)off;
        tmpGx[idx] = gx;
        tmpGy[idx] = gy;
        t.Slot[(int)s * 32 + off] = (sbyte)idx;
    }

    // Dijkstra（Dial 桶环优先队列）：bucketCount = MaxEdgeWeight+1。最小边权≥1 保证待处理距离始终落在
    // 宽度 bucketCount 的滑动窗口内，slot = dist % bucketCount 无冲突；桶内 LIFO + 懒删除（decrease-key 旧拷贝
    // 弹出时按 stamp/dist 校验跳过）。当前均匀代价（权1，两桶）下与 BFS 同阶同常数；
    // Dial 队列可扩展到小整数边权；带权支持还需同步调整距离对称性、跨界代价和路径平滑。
    // 内存：dists 按 area 定界 + generation-stamp 免清零（旧实现 area*k，k 最大128时约256KB/cluster），
    // 流场首访直写 NibbleFlowField（旧实现经 area*k 临时 nibbles 二次压缩）。
    private const int MaxEdgeWeight = 1;
    internal bool UsesUnitWeights => MaxEdgeWeight == 1;

    private void BuildL1FlowField(L1ClusterTable t) {
        if (t.K == 0) return;
        int bw = t.X1 - t.X0, bh = t.Y1 - t.Y0;
        int area = bw * bh;
        int k = t.K;
        const int bucketCount = MaxEdgeWeight + 1;

        ushort[] dists = new ushort[area];
        int[] distStamp = new int[area];
        var buckets = new List<int>[bucketCount];
        for (int i = 0; i < bucketCount; i++) buckets[i] = new List<int>(area);

        int totalCells = area * k;
        t.NibbleFlowField = new byte[(totalCells + 1) >> 1];
        t.FlowDist = new ushort[totalCells];
        Array.Fill(t.FlowDist, ushort.MaxValue);

        for (int e = 0; e < k; e++) {
            int gen = e + 1;
            int eBase = e * area;
            int root = t.Ly[e] * bw + t.Lx[e];

            dists[root] = 0;
            distStamp[root] = gen;

            WriteNibble(t.NibbleFlowField, eBase + root, 5);
            t.FlowDist[eBase + root] = 0;

            buckets[0].Add(root);

            int d = 0, emptyRun = 0;
            while (emptyRun < bucketCount) {
                var b = buckets[d % bucketCount];
                if (b.Count == 0) {
                    d++;
                    emptyRun++;
                    continue;
                }

                emptyRun = 0;
                int u = b[^1];
                b.RemoveAt(b.Count - 1);
                if (distStamp[u] != gen || dists[u] != d) continue; // 懒删除：过期堆项

                int ux = u % bw, uy = u / bw;
                RelaxL1Flow(t, eBase, gen, d, ux + 1, uy, Dir.Left, bw, bh, dists, distStamp, buckets);
                RelaxL1Flow(t, eBase, gen, d, ux - 1, uy, Dir.Right, bw, bh, dists, distStamp, buckets);
                RelaxL1Flow(t, eBase, gen, d, ux, uy + 1, Dir.Up, bw, bh, dists, distStamp, buckets);
                RelaxL1Flow(t, eBase, gen, d, ux, uy - 1, Dir.Down, bw, bh, dists, distStamp, buckets);
            }

            for (int j = 0; j < k; j++) {
                int rootJ = t.Ly[j] * bw + t.Lx[j];
                if (distStamp[rootJ] == gen) {
                    ushort dj = dists[rootJ];
                    t.Dist[j * k + e] = dj;
                    t.Dist[e * k + j] = dj;
                }
            }

            for (int i = 0; i < bucketCount; i++) buckets[i].Clear();
        }

    }

    private void RelaxL1Flow(
        L1ClusterTable t,
        int eBase,
        int gen,
        int du,
        int vx,
        int vy,
        Dir stepToParent,
        int bw,
        int bh,
        ushort[] dists,
        int[] distStamp,
        List<int>[] buckets) {
        if (vx < 0 || vy < 0 || vx >= bw || vy >= bh)
            return;

        int v = vy * bw + vx;

        if (Walk[t.X0 + vx + (t.Y0 + vy) * W] != 1)
            return;

        int nd = du + MaxEdgeWeight;

        if (distStamp[v] == gen && dists[v] <= nd)
            return;

        dists[v] = (ushort)nd;
        distStamp[v] = gen;

        t.FlowDist[eBase + v] = (ushort)nd;

        WriteNibble(
            t.NibbleFlowField,
            eBase + v,
            (byte)((int)stepToParent + 1));

        buckets[nd % buckets.Length].Add(v);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void WriteNibble(byte[] field, int idx, byte val) {
        if ((idx & 1) == 0) field[idx >> 1] = (byte)((field[idx >> 1] & 0xF0) | val);
        else field[idx >> 1] = (byte)((field[idx >> 1] & 0x0F) | (byte)(val << 4));
    }

    private L2SuperClusterTable BuildL2SuperCluster(int c2, bool parallelInner = false,
        L2SuperClusterTable? oldSc = null, L1ClusterTable[]? oldL1 = null) {
        var sc = new L2SuperClusterTable { Cid = c2 };
        (sc.X0, sc.Y0, sc.X1, sc.Y1) = ClusterBounds2(c2);
        for (int i = 0; i < sc.Slot.Length; i++) sc.Slot[i] = -1;

        int startC1X = sc.X0 / Cs1, endC1X = (sc.X1 - 1) / Cs1;
        int startC1Y = sc.Y0 / Cs1, endC1Y = (sc.Y1 - 1) / Cs1;
        int numC1X = endC1X - startC1X + 1;

        Span<int> tmpGx = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpGy = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpL1Cid = stackalloc int[L2SuperClusterTable.MaxK];
        Span<int> tmpL1EntIdx = stackalloc int[L2SuperClusterTable.MaxK];
        Span<byte> tmpSides = stackalloc byte[L2SuperClusterTable.MaxK];
        Span<byte> tmpOffs = stackalloc byte[L2SuperClusterTable.MaxK];

        int totalL1 = 0;
        int locIdx = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++) {
            for (int c1X = startC1X; c1X <= endC1X; c1X++) {
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                sc.L1Offsets[locIdx++] = totalL1;
                totalL1 += t1.K;

                for (int e1 = 0; e1 < t1.K; e1++) {
                    int gx = t1.Gx[e1], gy = t1.Gy[e1];
                    int l1Mask = t1.Sides[e1];

                    // L2角落上的入口同时属于两条L2边：else-if只记一条会丢边，改为掩码并集
                    int l2Mask = 0;
                    if (gy == sc.Y0 && sc.Y0 > 0 && (l1Mask & (1 << (int)Side.Top)) != 0) l2Mask |= 1 << (int)Side.Top;
                    if (gx == sc.X1 - 1 && sc.X1 < W && (l1Mask & (1 << (int)Side.Right)) != 0)
                        l2Mask |= 1 << (int)Side.Right;
                    if (gy == sc.Y1 - 1 && sc.Y1 < H && (l1Mask & (1 << (int)Side.Bottom)) != 0)
                        l2Mask |= 1 << (int)Side.Bottom;
                    if (gx == sc.X0 && sc.X0 > 0 && (l1Mask & (1 << (int)Side.Left)) != 0)
                        l2Mask |= 1 << (int)Side.Left;
                    if (l2Mask == 0) continue;

                    // 外层每个 (c1,e1) 只访问一次，角落的两条边已合并进 l2Mask。
                    if (sc.K >= L2SuperClusterTable.MaxK) continue;
                    int idx = sc.K++;
                    tmpGx[idx] = gx;
                    tmpGy[idx] = gy;
                    tmpL1Cid[idx] = c1;
                    tmpL1EntIdx[idx] = e1;
                    tmpSides[idx] = (byte)l2Mask;
                    tmpOffs[idx] = 0; // 偏移随边而异，使用时按边现算，这里只作占位

                    for (int sb = 0; sb < 4; sb++) {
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
        sc.Offs = tmpOffs[..k].ToArray();
        sc.CompId = new int[k];

        sc.L1NodeToGlobal = new int[totalL1];
        int flatCursor = 0;
        for (int c1Y = startC1Y; c1Y <= endC1Y; c1Y++) {
            for (int c1X = startC1X; c1X <= endC1X; c1X++) {
                int c1 = c1Y * Ncx1 + c1X;
                var t1 = L1Tables[c1];
                for (int e1 = 0; e1 < t1.K; e1++)
                    sc.L1NodeToGlobal[flatCursor++] = (c1 << 7) | e1;
            }
        }

        sc.L2EntToFlatL1 = new int[k];
        for (int i = 0; i < k; i++) {
            int c1 = sc.L1Cid[i];
            int c1X = c1 % Ncx1, c1Y = c1 / Ncx1;
            int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
            sc.L2EntToFlatL1[i] = sc.L1Offsets[localC1] + sc.L1EntIdx[i];
        }

        sc.L2ToL1Dist = new ushort[k * totalL1];
        sc.L2ToL1Parent = new short[k * totalL1];
        Array.Fill(sc.L2ToL1Dist, (ushort)0xFFFF);
        Array.Fill(sc.L2ToL1Parent, (short)-1);

        if (k > 0) {
            BuildL2IntraDistances(sc, startC1X, startC1Y, endC1X, endC1Y, parallelInner, oldSc, oldL1);

            // 生成列式转置副本（查询插入用）：值集与行式表逐项对应，仅布局不同
            sc.L2ToL1DistT = new ushort[k * totalL1];
            for (int i = 0; i < k; i++) {
                int rowOff = i * totalL1;
                for (int flat = 0; flat < totalL1; flat++)
                    sc.L2ToL1DistT[flat * k + i] = sc.L2ToL1Dist[rowOff + flat];
            }
            sc.LocalGroup = new ushort[k];
            for (int i = 0; i < k; i++) {
                if (sc.LocalGroup[i] != 0) continue;
                ushort rep = (ushort)(i + 1);
                sc.LocalGroup[i] = rep;
                for (int j = i + 1; j < k; j++)
                    if (sc.L2ToL1DistT[sc.L2EntToFlatL1[j] * k + i] != 0xFFFF)
                        sc.LocalGroup[j] = rep;
            }
            sc.L2ToL1Dist = Array.Empty<ushort>();
        }

        return sc;
    }

    // Dijkstra 每入口一行的线程私有缓冲：并行模式下由 Parallel.For 的线程局部状态持有，
    // 各入口写不相交的表行（L2ToL1Dist/Parent 的第 i 行、adjTargets[i]），结果与串行逐字节一致。
    private sealed class L2RowBuffers {
        public readonly int[] Dist, DistStamp;
        public readonly short[] ParentFlat;
        public long[] Heap;
        public int HCount;

        public L2RowBuffers(int totalL1) {
            Dist = new int[totalL1];
            DistStamp = new int[totalL1];
            ParentFlat = new short[totalL1];
            // 打包二叉堆：距离占高32位、flat索引占低32位。supercluster 内任意最短路
            // 不超过其面积 128×128=16384（边权均为网格精确距离），远低于 2^31，符号安全。
            Heap = new long[Math.Max(16, 4 * totalL1)];
        }
    }

    private sealed class L2BuildGraph {
        public readonly L1ClusterTable[] Tables;
        public readonly int[] FlatBase, Partners;

        public L2BuildGraph(int nodeCount) {
            Tables = new L1ClusterTable[nodeCount];
            FlatBase = new int[nodeCount];
            Partners = new int[nodeCount * 4];
            Array.Fill(Partners, -1);
        }
    }

    private L2BuildGraph BuildL2LocalGraph(L2SuperClusterTable sc, L1ClusterTable[] tables,
        int startC1X, int startC1Y, int endC1X, int endC1Y) {
        var graph = new L2BuildGraph(sc.TotalL1Nodes);
        int numC1X = endC1X - startC1X + 1;
        for (int u = 0; u < sc.TotalL1Nodes; u++) {
            int global = sc.L1NodeToGlobal[u];
            int uc = global >> 7, ui = global & 127;
            var table = tables[uc];
            int ucx = uc % Ncx1, ucy = uc / Ncx1;
            int localC1 = (ucy - startC1Y) * numC1X + ucx - startC1X;
            graph.Tables[u] = table;
            graph.FlatBase[u] = sc.L1Offsets[localC1];

            int mask = table.Sides[ui];
            for (int sb = 0; sb < 4; sb++) {
                if ((mask & (1 << sb)) == 0) continue;
                int nc = NeighborCid1(uc, (Side)sb);
                if (nc < 0) continue;
                int ncx = nc % Ncx1, ncy = nc / Ncx1;
                if (ncx < startC1X || ncx > endC1X || ncy < startC1Y || ncy > endC1Y) continue;
                int off = (sb & 1) == 0 ? table.Lx[ui] : table.Ly[ui];
                int match = tables[nc].Slot[((sb + 2) & 3) * 32 + off];
                if (match < 0) continue;
                int ncLocal = (ncy - startC1Y) * numC1X + ncx - startC1X;
                graph.Partners[u * 4 + sb] = sc.L1Offsets[ncLocal] + match;
            }
        }
        return graph;
    }

    private static bool SameL2LocalLayout(L2SuperClusterTable a, L2SuperClusterTable b) =>
        L2EntranceSetEqual(a, b) && a.TotalL1Nodes == b.TotalL1Nodes &&
        a.L1Offsets.AsSpan().SequenceEqual(b.L1Offsets) &&
        a.L1NodeToGlobal.AsSpan().SequenceEqual(b.L1NodeToGlobal) &&
        a.L2EntToFlatL1.AsSpan().SequenceEqual(b.L2EntToFlatL1);

    private static bool[] SelectL2Rows(L2SuperClusterTable sc, L2SuperClusterTable oldSc,
        L2BuildGraph graph, L2BuildGraph oldGraph) {
        var changed = new List<(int u, int v, int before, int after)>();
        for (int u = 0; u < sc.TotalL1Nodes; u++) {
            int ui = sc.L1NodeToGlobal[u] & 127;
            var newTable = graph.Tables[u];
            var oldTable = oldGraph.Tables[u];
            int newBase = graph.FlatBase[u];
            for (int j = 0; j < newTable.K; j++) {
                if (j == ui) continue;
                int before = oldTable.Dist[ui * oldTable.K + j];
                int after = newTable.Dist[ui * newTable.K + j];
                if (before != after) changed.Add((u, newBase + j, before, after));
            }
            for (int side = 0; side < 4; side++) {
                int beforeV = oldGraph.Partners[u * 4 + side];
                int afterV = graph.Partners[u * 4 + side];
                if (beforeV == afterV) continue;
                if (beforeV >= 0) changed.Add((u, beforeV, 1, 0xFFFF));
                if (afterV >= 0) changed.Add((u, afterV, 0xFFFF, 1));
            }
        }

        var needs = new bool[sc.K];
        if (changed.Count > 2 * sc.TotalL1Nodes) {
            Array.Fill(needs, true);
            return needs;
        }
        int total = sc.TotalL1Nodes;
        for (int i = 0; i < sc.K; i++) {
            foreach (var edge in changed) {
                int du = oldSc.L2ToL1DistT[edge.u * sc.K + i];
                int dv = oldSc.L2ToL1DistT[edge.v * sc.K + i];
                int row = i * total;
                if (edge.after > edge.before && oldSc.L2ToL1Parent[row + edge.v] == edge.u) {
                    needs[i] = true;
                    break;
                }
                if (edge.after < edge.before && du != 0xFFFF && du + edge.after <= dv) {
                    needs[i] = true;
                    break;
                }
            }
        }
        return needs;
    }

    // Dijkstra（label-setting）：替代原 SPFA 队列松弛——每个节点 settle 一次，
    // 在迷宫等 Dist 权重差异大的地图上消除重复入队退化。
    // 节点键改用 flat 局部索引（0..TotalL1Nodes-1，≤16×128=2048），距离/父指针表按此定界，
    // 不再按 NC1*128 全图分配（2048² 地图旧实现每 supercluster 临时分配约2.5MB）；
    // generation-stamp 复用，逐根免清零。
    // parallelInner：各入口的 Dijkstra 互相独立，增量更新只脏 1~2 个超簇时外层并行用不上，
    // 由内层并行摊到多核（全量 Build 外层已并行，传 false 避免过度订阅）。
    private void BuildL2IntraDistances(L2SuperClusterTable sc, int startC1X, int startC1Y, int endC1X,
        int endC1Y, bool parallelInner, L2SuperClusterTable? oldSc, L1ClusterTable[]? oldL1) {
        int kSc = sc.K;
        int totalL1 = sc.TotalL1Nodes;
        var graph = BuildL2LocalGraph(sc, L1Tables, startC1X, startC1Y, endC1X, endC1Y);
        bool[]? needs = null;
        if (oldSc != null && oldL1 != null && SameL2LocalLayout(sc, oldSc)) {
            var oldGraph = BuildL2LocalGraph(oldSc, oldL1, startC1X, startC1Y, endC1X, endC1Y);
            needs = SelectL2Rows(sc, oldSc, graph, oldGraph);
            for (int i = 0; i < kSc; i++) {
                if (needs[i]) continue;
                int row = i * totalL1;
                for (int flat = 0; flat < totalL1; flat++)
                    sc.L2ToL1Dist[row + flat] = oldSc.L2ToL1DistT[flat * kSc + i];
                Array.Copy(oldSc.L2ToL1Parent, row, sc.L2ToL1Parent, row, totalL1);
            }
        }

        var adjTargets = new List<short>[kSc];
        var adjWeights = new List<ushort>[kSc];
        for (int i = 0; i < kSc; i++) {
            adjTargets[i] = new List<short>();
            adjWeights[i] = new List<ushort>();
        }

        int dirtyRows = 0;
        if (needs == null) dirtyRows = kSc;
        else for (int i = 0; i < kSc; i++) if (needs[i]) dirtyRows++;
        if (oldSc != null && UpdatePhaseStats.Enabled) {
            Interlocked.Add(ref UpdatePhaseStats.L2RowsRebuilt, dirtyRows);
            Interlocked.Add(ref UpdatePhaseStats.L2RowsReused, kSc - dirtyRows);
        }
        if (parallelInner && dirtyRows >= 16) {
            Parallel.For(0, kSc,
                () => new L2RowBuffers(totalL1),
                (i, _, buf) => {
                    if (needs == null || needs[i]) ComputeL2Row(sc, graph, i, buf);
                    return buf;
                },
                _ => { });
        }
        else {
            var buf = new L2RowBuffers(totalL1);
            for (int i = 0; i < kSc; i++)
                if (needs == null || needs[i]) ComputeL2Row(sc, graph, i, buf);
        }

        for (int i = 0; i < kSc; i++) CollectL2AdjRow(sc, i, adjTargets[i], adjWeights[i]);

        sc.AdjOffset = new int[kSc + 1];
        int totalEdges = 0;
        for (int i = 0; i < kSc; i++) {
            sc.AdjOffset[i] = totalEdges;
            totalEdges += adjTargets[i].Count;
        }

        sc.AdjOffset[kSc] = totalEdges;

        sc.AdjTarget = new short[totalEdges];
        sc.AdjWeight = new ushort[totalEdges];
        for (int i = 0; i < kSc; i++) {
            int off = sc.AdjOffset[i];
            for (int idx = 0; idx < adjTargets[i].Count; idx++) {
                sc.AdjTarget[off + idx] = adjTargets[i][idx];
                sc.AdjWeight[off + idx] = adjWeights[i][idx];
            }
        }
    }

    // 单个 L2 入口的 Dijkstra 行：写 sc.L2ToL1Dist/Parent 的第 i 行与 adjTargets[i]，
    // 不触碰其他入口的状态——串行与并行（每线程私有 buf）结果逐字节一致。
    private void ComputeL2Row(L2SuperClusterTable sc, L2BuildGraph graph, int i, L2RowBuffers buf) {
        int totalL1 = sc.TotalL1Nodes;
        int[] dist = buf.Dist, distStamp = buf.DistStamp;
        short[] parentFlat = buf.ParentFlat;

        int gen = i + 1;
        buf.HCount = 0;
        int startFlat = sc.L2EntToFlatL1[i];
        dist[startFlat] = 0;
        distStamp[startFlat] = gen;
        parentFlat[startFlat] = -2;
        HpPushL2(buf.Heap, ref buf.HCount, startFlat, 0);

        while (buf.HCount > 0) {
            int u = HpPopL2(buf.Heap, ref buf.HCount, out int du);
            if (distStamp[u] != gen || dist[u] < du) continue; // 懒删除：过期堆项

            int ui = sc.L1NodeToGlobal[u] & 127;
            var ut = graph.Tables[u];
            int uFlatBase = graph.FlatBase[u];

            // cluster内部边（精确Dist距离）
            for (int uj = 0; uj < ut.K; uj++) {
                if (uj == ui) continue;
                ushort w = ut.Dist[ui * ut.K + uj];
                if (w != 0xFFFF)
                    RelaxL2(dist, distStamp, parentFlat, ref buf.Heap, ref buf.HCount, gen, uFlatBase + uj, du + w, u);
            }

            // 跨界边：角落入口的两条边逐条走，偏移按边现算
            for (int sb = 0; sb < 4; sb++) {
                int partner = graph.Partners[u * 4 + sb];
                if (partner >= 0)
                    RelaxL2(dist, distStamp, parentFlat, ref buf.Heap, ref buf.HCount, gen, partner, du + 1, u);
            }
        }

        int rowOffset = i * totalL1;
        for (int flat = 0; flat < totalL1; flat++) {
            if (distStamp[flat] == gen) {
                sc.L2ToL1Dist[rowOffset + flat] = (ushort)Math.Min(0xFFFE, dist[flat]);
                sc.L2ToL1Parent[rowOffset + flat] = parentFlat[flat];
            }
        }

    }

    private static void CollectL2AdjRow(L2SuperClusterTable sc, int i,
        List<short> targets, List<ushort> weights) {
        int rowOffset = i * sc.TotalL1Nodes;
        for (int j = 0; j < sc.K; j++) {
            if (i == j) continue;
            int targetFlat = sc.L2EntToFlatL1[j];
            ushort d = sc.L2ToL1Dist[rowOffset + targetFlat];
            if (d != 0xFFFF) {
                targets.Add((short)j);
                weights.Add(d);
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RelaxL2(int[] dist, int[] distStamp, short[] parentFlat, ref long[] heap, ref int hCount,
        int gen, int v, int nd, int pFlat) {
        if (distStamp[v] == gen && dist[v] <= nd) return;
        dist[v] = nd;
        distStamp[v] = gen;
        parentFlat[v] = (short)pFlat;
        if (hCount == heap.Length) Array.Resize(ref heap, heap.Length * 2); // 惰性删除下堆项上界为松弛成功次数，兜底扩容
        HpPushL2(heap, ref hCount, v, nd);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpPushL2(long[] heap, ref int hCount, int id, int dist) {
        int i = hCount++;
        long val = ((long)dist << 32) | (uint)id;
        while (i > 0) {
            int p = (i - 1) >> 1;
            if (heap[p] <= val) break;
            heap[i] = heap[p];
            i = p;
        }

        heap[i] = val;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int HpPopL2(long[] heap, ref int hCount, out int dist) {
        long topVal = heap[0];
        int topId = (int)(topVal & 0xFFFFFFFF);
        dist = (int)(topVal >> 32);
        int n = --hCount;
        if (n == 0) return topId;

        long val = heap[n];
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
        return topId;
    }

    private void BuildL2AbstractComponents(L2SuperClusterTable[] snap) {
        int total = Nc2 * 512;
        int[] parent = new int[total];
        int[] rootComp = new int[total];
        for (int i = 0; i < total; i++) parent[i] = i;

        for (int c = 0; c < Nc2; c++) {
            var t = snap[c];
            for (int i = 0; i < t.K; i++) {
                int rep = t.LocalGroup[i] - 1;
                if (rep != i) Union(parent, (c << 9) | i, (c << 9) | rep);

                int mask = t.Sides[i];
                for (int sb = 0; sb < 4; sb++) {
                    if ((mask & (1 << sb)) == 0) continue;
                    int nc = NeighborCid2(c, (Side)sb);
                    if (nc < 0) continue;
                    int off = (sb & 1) == 0 ? t.Gx[i] - t.X0 : t.Gy[i] - t.Y0;
                    int match = snap[nc].Slot[((sb + 2) & 3) * 128 + off];
                    if (match >= 0) Union(parent, (c << 9) | i, (nc << 9) | match);
                }
            }
        }

        int nextId = 1;
        for (int c = 0; c < Nc2; c++) {
            var t = snap[c];
            for (int i = 0; i < t.K; i++) {
                int root = Find(parent, (c << 9) | i);
                if (rootComp[root] == 0) rootComp[root] = nextId++;
                t.CompId[i] = rootComp[root];
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Find(int[] parent, int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Union(int[] parent, int a, int b) {
        a = Find(parent, a);
        b = Find(parent, b);
        if (a != b) parent[b] = a;
    }

    // ==================== 增量障碍物更新 ====================
    // 传播半径严格有界：L1 簇的入口扫描只读本簇四边各 2 行（本侧+界外一行），
    // L2 超簇表只依赖内部 L1 表的入口集合/Sides/Dist（不依赖流场），
    // 因此单格变更通常只需重建 1 个簇；再用"重建结果与旧表逐字节比较"短路掉
    // 查询可见状态未变的情形，L2/CompId 只在抽象拓扑真正变化时才重算。
    //
    // 线程约束：SetCell/SetRegion 到 ApplyUpdates 完成的整个区间必须与查询互斥。
    // Walk、障碍位图和抽象表会分阶段更新，期间混读会导致路径不连续。QueryContext 无需重建——表全部经
    // L1Tables/L2Tables 实时索引，换表即生效。

    /// <summary>修改单格可行走性。只写 Walk 与脏位，O(1)；可连续调用任意多次后一次 ApplyUpdates 冲刷</summary>
    public void SetCell(int x, int y, bool walkable) {
        byte v = walkable ? (byte)1 : (byte)0;
        int pos = y * W + x;
        if (Walk[pos] == v) return;
        Walk[pos] = v;
        SetBlockedBit(x, y, !walkable);
        MarkCellDirty(x, y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void SetBlockedBit(int x, int y, bool blocked) {
        int ri = y * _rowWords + (x >> 6);
        int ci = x * _colWords + (y >> 6);
        ulong rx = 1UL << (x & 63), cy = 1UL << (y & 63);
        if (blocked) {
            _blockedRows[ri] |= rx;
            _blockedCols[ci] |= cy;
        }
        else {
            _blockedRows[ri] &= ~rx;
            _blockedCols[ci] &= ~cy;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsClear(ulong[] bits, int offset, int a, int b) {
        int lo = Math.Min(a, b), hi = Math.Max(a, b);
        int first = lo >> 6, last = hi >> 6;
        ulong firstMask = ulong.MaxValue << (lo & 63);
        if (first == last)
            return (bits[offset + first] & firstMask & (ulong.MaxValue >> (63 - (hi & 63)))) == 0;
        if ((bits[offset + first] & firstMask) != 0) return false;
        for (int i = first + 1; i < last; i++)
            if (bits[offset + i] != 0) return false;
        return (bits[offset + last] & (ulong.MaxValue >> (63 - (hi & 63)))) == 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsRowClear(int y, int x0, int x1) =>
        IsClear(_blockedRows, y * _rowWords, x0, x1);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsColumnClear(int x, int y0, int y1) =>
        IsClear(_blockedCols, x * _colWords, y0, y1);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int DirectLOrder(int sx, int sy, int gx, int gy) {
        if (!UsesUnitWeights) return 0;
        if (IsRowClear(sy, sx, gx) && IsColumnClear(gx, sy, gy)) return 1;
        if (IsColumnClear(sx, sy, gy) && IsRowClear(gy, sx, gx)) return 2;
        return 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkCellDirty(int x, int y) {
        MarkL1Dirty(Cid1Of(x, y));
        // 入口扫描会读界外一行/列：格子贴簇边时，跨过该边的相邻簇也受影响（对角簇不读此格，无需标记）
        if ((x & (Cs1 - 1)) == 0 && x > 0) MarkL1Dirty(Cid1Of(x - 1, y));
        if ((x & (Cs1 - 1)) == Cs1 - 1 && x + 1 < W) MarkL1Dirty(Cid1Of(x + 1, y));
        if ((y & (Cs1 - 1)) == 0 && y > 0) MarkL1Dirty(Cid1Of(x, y - 1));
        if ((y & (Cs1 - 1)) == Cs1 - 1 && y + 1 < H) MarkL1Dirty(Cid1Of(x, y + 1));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkL1Dirty(int c) {
        if (_dirtyL1[c] != 0) return;
        _dirtyL1[c] = 1;
        _dirtyL1List.Add(c);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkL2Dirty(int c) {
        if (_dirtyL2[c] != 0) return;
        _dirtyL2[c] = 1;
        _dirtyL2List.Add(c);
    }

    /// <summary>修改矩形区域 [x0,x1)×[y0,y1) 的可行走性。只写 Walk 与脏位，需 ApplyUpdates 冲刷后生效</summary>
    public void SetRegion(int x0, int y0, int x1, int y1, bool walkable) {
        x0 = Math.Max(0, x0);
        y0 = Math.Max(0, y0);
        x1 = Math.Min(W, x1);
        y1 = Math.Min(H, y1);
        if (x0 >= x1 || y0 >= y1) return;
        byte v = walkable ? (byte)1 : (byte)0;
        for (int y = y0; y < y1; y++) {
            int row = y * W;
            for (int x = x0; x < x1; x++) {
                int pos = row + x;
                if (Walk[pos] == v) continue;
                Walk[pos] = v;
                SetBlockedBit(x, y, !walkable);
                MarkCellDirty(x, y);
            }
        }
    }

    /// <summary>
    /// 冲刷所有未生效的修改：重建脏 L1 簇 → 结构比较短路 → 重建受影响 L2 超簇 →
    /// 重写边界配对切片 → 必要时重算 CompId。返回 (重建L1簇数, 结构变化簇数, 重建L2超簇数)。
    /// </summary>
    public (int l1Rebuilt, int l1Changed, int l2Rebuilt) ApplyUpdates() {
        if (L1Tables is null) throw new InvalidOperationException("Build() 之后才能 ApplyUpdates()");

        int dirtyCount = _dirtyL1List.Count;
        if (dirtyCount == 0) return (0, 0, 0);

        bool timing = UpdatePhaseStats.Enabled;
        long ts = timing ? Stopwatch.GetTimestamp() : 0;

        // 1. 重建脏 L1 簇（BuildL1Entrances/BuildL1FlowField 是无共享状态的纯函数，可直接复用）
        var newTables = new L1ClusterTable[dirtyCount];
        if (dirtyCount > 8) {
            Parallel.For(0, dirtyCount, i => {
                int c = _dirtyL1List[i];
                var t = BuildL1Entrances(c);
                BuildL1FlowField(t);
                newTables[i] = t;
            });
        }
        else {
            for (int i = 0; i < dirtyCount; i++) {
                int c = _dirtyL1List[i];
                var t = BuildL1Entrances(c);
                BuildL1FlowField(t);
                newTables[i] = t;
            }
        }

        // 2. 流场和结构都未变则丢弃新表；仅流场变化则不传导到 L2。
        //    结构变化时由 L2 表比较决定是否重算全局连通分量。
        var oldL1 = (L1ClusterTable[])L1Tables.Clone();
        int changed = 0;
        for (int i = 0; i < dirtyCount; i++) {
            int c = _dirtyL1List[i];
            _dirtyL1[c] = 0;
            var t = newTables[i];
            var old = L1Tables[c];
            bool sameStructure = L1StructEqual(t, old);
            if (sameStructure && t.NibbleFlowField.AsSpan().SequenceEqual(old.NibbleFlowField))
                continue;

            L1Tables[c] = t;
            if (!sameStructure) {
                // 仅精确结构（含 Dist 数值）变化才传导到 L2；流场-only 变化由换表直接生效
                changed++;
                int cx = c % Ncx1, cy = c / Ncx1;
                MarkL2Dirty(Cid2Of(cx * Cs1, cy * Cs1));
            }
        }
        _dirtyL1List.Clear();

        if (timing) {
            UpdatePhaseStats.L1Ticks += Stopwatch.GetTimestamp() - ts;
            ts = Stopwatch.GetTimestamp();
        }

        int l2Rebuilt = 0;
        if (changed > 0) {
            // 3. 重建受影响 L2 超簇（只读 L1Tables，天然支持局部重算），重建后再比较：
            //    距离扰动常传导不到 L2 层（变化的簇不含 L2 入口、最短路径未变）→ 整体丢弃；
            //    入口集合未变 → 边界配对不变，跳过切片重写；
            //    边存在性未变（权重变不算）→ CompId L2 不重算。
            bool compDirtyL2 = false;
            var fastDirty = new bool[Nc2];

            int l2Dirty = _dirtyL2List.Count;

            // BuildL2SuperCluster 只读 L1Tables + 自有局部状态，脏超簇多（区域/批量更新）时并行；
            // 脏超簇少（单格更新）时外层并行用不上，改为内层并行（parallelInner: true）
            var newScs = new L2SuperClusterTable[l2Dirty];
            if (l2Dirty > 4) {
                Parallel.For(0, l2Dirty, i => {
                    int c2 = _dirtyL2List[i];
                    newScs[i] = BuildL2SuperCluster(c2, oldSc: L2Tables[c2], oldL1: oldL1);
                });
            }
            else {
                for (int i = 0; i < l2Dirty; i++) {
                    int c2 = _dirtyL2List[i];
                    newScs[i] = BuildL2SuperCluster(c2, parallelInner: true,
                        oldSc: L2Tables[c2], oldL1: oldL1);
                }
            }

            for (int i = 0; i < l2Dirty; i++) {
                int c2 = _dirtyL2List[i];
                var nsc = newScs[i];
                _dirtyL2[c2] = 0;
                l2Rebuilt++;
                var oldSc = L2Tables[c2];
                if (L2FullyEqual(nsc, oldSc)) continue;
                if (!L2EntranceSetEqual(nsc, oldSc)) fastDirty[c2] = true;
                if (L2TopoEqual(nsc, oldSc))
                    nsc.CompId = oldSc.CompId; // 边存在性未变 ⇒ 标号沿用
                else
                    compDirtyL2 = true;
                L2Tables[c2] = nsc;
            }
            _dirtyL2List.Clear();

            if (timing) {
                UpdatePhaseStats.L2Ticks += Stopwatch.GetTimestamp() - ts;
                ts = Stopwatch.GetTimestamp();
            }

            // 4. 重写边界配对切片：入口集合变化的超簇 ∪ 其 4 邻居（配对双向，
            //    邻居可能持有指向本簇旧索引的悬空配对）
            var sliceDone = new bool[Nc2];
            for (int c2 = 0; c2 < Nc2; c2++) {
                if (!fastDirty[c2]) continue;
                if (!sliceDone[c2]) {
                    BuildFastLookupsFor(c2);
                    sliceDone[c2] = true;
                }

                for (int sb = 0; sb < 4; sb++) {
                    int nc = NeighborCid2(c2, (Side)sb);
                    if (nc >= 0 && !sliceDone[nc]) {
                        BuildFastLookupsFor(nc);
                        sliceDone[nc] = true;
                    }
                }
            }

            // 5. 连通模式真正变化的层才重算连通分量（抽象图 BFS）
            if (timing) {
                UpdatePhaseStats.FastLookupTicks += Stopwatch.GetTimestamp() - ts;
                ts = Stopwatch.GetTimestamp();
            }

            if (compDirtyL2) {
                BuildL2AbstractComponents(L2Tables);
                if (timing) UpdatePhaseStats.CompL2Runs++;
            }

            if (timing) UpdatePhaseStats.CompTicks += Stopwatch.GetTimestamp() - ts;
        }

        MapVersion++;
        return (dirtyCount, changed, l2Rebuilt);
    }

    // L2/CompId 相关的结构子集：入口集合、边掩码与簇内精确距离。流场不在其列——
    // L2 表与 L2ToL1Dist/Parent 全部由 Dist + 跨界边推导，流场仅查询期经 L1 表实时读取。
    private static bool L1StructEqual(L1ClusterTable a, L1ClusterTable b) =>
        a.K == b.K &&
        a.Gx.AsSpan().SequenceEqual(b.Gx) &&
        a.Gy.AsSpan().SequenceEqual(b.Gy) &&
        a.Sides.AsSpan().SequenceEqual(b.Sides) &&
        a.Dist.AsSpan().SequenceEqual(b.Dist);

    // L2 全量比较：任何查询可见字段不同都不算等（CompId 除外——由顶层按 topo 标志统一处理）
    private static bool L2FullyEqual(L2SuperClusterTable a, L2SuperClusterTable b) =>
        L2TopoEqual(a, b) &&
        a.Offs.AsSpan().SequenceEqual(b.Offs) &&
        a.AdjWeight.AsSpan().SequenceEqual(b.AdjWeight) &&
        a.TotalL1Nodes == b.TotalL1Nodes &&
        a.L1Offsets.AsSpan().SequenceEqual(b.L1Offsets) &&
        a.L1Cid.AsSpan().SequenceEqual(b.L1Cid) &&
        a.L1EntIdx.AsSpan().SequenceEqual(b.L1EntIdx) &&
        a.Slot.AsSpan().SequenceEqual(b.Slot) &&
        a.L1NodeToGlobal.AsSpan().SequenceEqual(b.L1NodeToGlobal) &&
        a.L2EntToFlatL1.AsSpan().SequenceEqual(b.L2EntToFlatL1) &&
        a.L2ToL1DistT.AsSpan().SequenceEqual(b.L2ToL1DistT) &&
        a.L2ToL1Parent.AsSpan().SequenceEqual(b.L2ToL1Parent);

    // 边界配对相关：入口集合与边掩码（Slot 由二者经确定性规则推导）
    private static bool L2EntranceSetEqual(L2SuperClusterTable a, L2SuperClusterTable b) =>
        a.K == b.K &&
        a.Gx.AsSpan().SequenceEqual(b.Gx) &&
        a.Gy.AsSpan().SequenceEqual(b.Gy) &&
        a.Sides.AsSpan().SequenceEqual(b.Sides);

    // CompId L2 相关：入口集合 + 邻接边存在性（AdjWeight 数值变化不影响连通性）
    private static bool L2TopoEqual(L2SuperClusterTable a, L2SuperClusterTable b) =>
        L2EntranceSetEqual(a, b) &&
        a.AdjOffset.AsSpan().SequenceEqual(b.AdjOffset) &&
        a.AdjTarget.AsSpan().SequenceEqual(b.AdjTarget);
}

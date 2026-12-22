using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    // 流场批量构建上下文：行主序 scratch（e*area + cell，每个入口一行），与 nibble 字段同基址。
    // 单入口距离留在复用 scratch；持久表仅保存入口距离与方向。
    // ctx 对象与缓冲池化复用（只增不减容量）。
    private sealed class L1FlowCtx
    {
        public L1ClusterTable T = null!;
        public byte[] ValidDirs = Array.Empty<byte>();
        public byte[] LocalWalk = Array.Empty<byte>();
        public ushort[] Scratch = Array.Empty<ushort>();
        public bool SingleRow;
        public int Bw, Bh, Area, K;
        public byte MaxW, MinW;
        public readonly bool[] ReuseRows = new bool[L1ClusterTable.MaxK];
    }

    // Full builds parallelize clusters, so one scratch row per worker is enough.
    private void BuildFlowDirect(L1ClusterTable t, L1FlowCtx ctx)
    {
        if (t.K == 0) return;
        PrepFlowCtx(t, ctx, singleRow: true);
        if (t.IsOpenUniform)
        {
            FinalizeFlow(ctx);
            return;
        }

        var scratch = ctx.Scratch;
        int width = ctx.Bw, scale = Math.Max(1, (int)t.UniformCost);
        Span<ushort> cells = stackalloc ushort[t.K];
        for (int j = 0; j < t.K; j++) cells[j] = (ushort)(t.Ly[j] * width + t.Lx[j]);
        for (int e = 0; e < t.K; e++)
        {
            if (ctx.ReuseRows[e]) continue;
            RunFlowRow(ctx, e);
            int row = e * t.K;
            for (int j = 0; j < t.K; j++)
            {
                ushort distance = scratch[cells[j]];
                if (distance != ushort.MaxValue) t.Dist[row + j] = (ushort)(distance * scale);
            }
            t.Dist[row + e] = ctx.LocalWalk[cells[e]];
        }
        ctx.T = null!;
    }

    /// <summary>
    /// 批量构建 L1 流场：分波处理（每波最多 32 簇，与 scratch 池上限一致），使流场上下文/scratch 严格复用，
    /// 避免为每个簇分配 128KB 级临时 LOH 数组。波内按 (簇, 入口) 工作项并行，各行写入行主序 scratch（无假共享），
    /// 单入口计算完成后提取入口间距离；格子到入口的距离由查询上下文计算并缓存。
    /// 例外：area 为奇数时相邻入口的 nibble 共享字节，这些簇内部退化为串行。
    /// </summary>
    private void BuildL1FlowFields(L1ClusterTable[] tables, int count)
    {
        if (count <= 0) return;
        const int WaveSize = 32;
        var wave = _flowWaveScratch;
        int next = 0;
        while (next < count)
        {
            bool timing = UpdatePhaseStats.Enabled;
            long tp0 = timing ? Stopwatch.GetTimestamp() : 0;
            wave.Clear();
            while (next < count && wave.Count < WaveSize)
            {
                var t = tables[next++];
                if (t.K > 0) wave.Add(PrepFlowCtx(t));
            }
            if (timing) UpdatePhaseStats.L1PrepTicks += Stopwatch.GetTimestamp() - tp0;
            if (wave.Count > 0) ProcessFlowWave(wave);
        }
    }

    private void ProcessFlowWave(List<L1FlowCtx> ctxs)
    {
        int n = ctxs.Count;
        bool timing = UpdatePhaseStats.Enabled;
        long t1 = timing ? Stopwatch.GetTimestamp() : 0;

        var parCtxs = _flowParScratch;
        var serCtxs = _flowSerScratch;
        parCtxs.Clear();
        serCtxs.Clear();
        for (int i = 0; i < n; i++)
        {
            if ((ctxs[i].Area & 1) != 0) serCtxs.Add(ctxs[i]);
            else parCtxs.Add(ctxs[i]);
        }

        if (serCtxs.Count == 1) RunFlowSerial(serCtxs[0]);
        else if (serCtxs.Count > 1) _parallelExecutor.ParallelFor(0, serCtxs.Count, i => RunFlowSerial(serCtxs[i]));

        int total = 0;
        foreach (var c in parCtxs)
            for (int e = 0; e < c.K; e++) if (!c.ReuseRows[e]) total++;
        if (total > 0)
        {
            if (_flowItemCtx.Length < total)
            {
                _flowItemCtx = new int[total];
                _flowItemE = new int[total];
            }
            var itemCtx = _flowItemCtx;
            var itemE = _flowItemE;
            int cur = 0;
            for (int i = 0; i < parCtxs.Count; i++)
                for (int e = 0; e < parCtxs[i].K; e++)
                    if (!parCtxs[i].ReuseRows[e]) { itemCtx[cur] = i; itemE[cur] = e; cur++; }

            int chunk = Math.Max(1, total / (Math.Max(1, _parallelExecutor.ConcurrencyLevel) * 8));
            int chunks = (total + chunk - 1) / chunk;
            if (chunks <= 1 || total < 8)   // 极小批量下单簇并行的启动开销不划算
            {
                for (int i = 0; i < total; i++) RunFlowRow(parCtxs[itemCtx[i]], itemE[i]);
            }
            else
            {
                _parallelExecutor.ParallelFor(0, chunks, ci =>
                {
                    int s = ci * chunk, eEnd = Math.Min(total, s + chunk);
                    for (int i = s; i < eEnd; i++) RunFlowRow(parCtxs[itemCtx[i]], itemE[i]);
                });
            }
        }

        long t1b = timing ? Stopwatch.GetTimestamp() : 0;
        if (n >= 4)
        {
            // 外层已按簇并行，禁止簇内再嵌套 Parallel.For，避免线程池过度订阅
            _parallelExecutor.ParallelFor(0, n, i => FinalizeFlow(ctxs[i]));
        }
        else
        {
            for (int i = 0; i < n; i++) FinalizeFlow(ctxs[i]);
        }
        // ctx 回池（Stack<T> 非线程安全，必须在并行段之后串行回收）
        for (int i = 0; i < n; i++)
            if (_flowCtxPool.Count < ScratchPoolCap) _flowCtxPool.Push(ctxs[i]);

        if (timing)
        {
            long t2 = Stopwatch.GetTimestamp();
            UpdatePhaseStats.L1BfsTicks += t1b - t1;
            UpdatePhaseStats.L1FinTicks += t2 - t1b;
            UpdatePhaseStats.L1FlowClusters += n;
            int items = 0;
            for (int i = 0; i < n; i++)
                for (int e = 0; e < ctxs[i].K; e++) if (!ctxs[i].ReuseRows[e]) items++;
            UpdatePhaseStats.L1FlowItems += items;
        }
    }

    private L1FlowCtx PrepFlowCtx(L1ClusterTable t, L1FlowCtx? reusable = null, bool singleRow = false)
    {
        var ctx = reusable ?? (_flowCtxPool.Count > 0 ? _flowCtxPool.Pop() : new L1FlowCtx());
        ctx.T = t;
        ctx.SingleRow = singleRow;
        ctx.Bw = t.X1 - t.X0;
        ctx.Bh = t.Y1 - t.Y0;
        ctx.K = t.K;
        Array.Clear(ctx.ReuseRows);
        int bw = ctx.Bw, bh = ctx.Bh, area = bw * bh;
        ctx.Area = area;

        t.EnsureLargeCapacity();

        if (ctx.LocalWalk.Length < area) ctx.LocalWalk = new byte[area];
        if (ctx.ValidDirs.Length < area) ctx.ValidDirs = new byte[area];
        var localWalk = ctx.LocalWalk;
        var validDirs = ctx.ValidDirs;
        byte maxW = 1, minW = 31;
        bool allWalkable = true;

        for (int ly = 0; ly < bh; ly++)
        {
            int srcRow = (t.Y0 + ly) * W + t.X0;
            int dstRow = ly * bw;
            for (int lx = 0; lx < bw; lx++)
            {
                byte w = Walk[srcRow + lx];
                localWalk[dstRow + lx] = w;
                allWalkable &= w != 0;
                if (w > maxW) maxW = w;
                if (w != 0 && w < minW) minW = w;
            }
        }

        // 预计算每个格子的四向有效邻居掩码，彻底消除内循环中的除法/取模、越界检查与障碍物判断
        for (int ly = 0; ly < bh; ly++)
        {
            int row = ly * bw;
            for (int lx = 0; lx < bw; lx++)
            {
                int u = row + lx;
                byte mask = 0;
                if (lx + 1 < bw && localWalk[u + 1] != 0) mask |= 1;
                if (lx - 1 >= 0 && localWalk[u - 1] != 0) mask |= 2;
                if (ly + 1 < bh && localWalk[u + bw] != 0) mask |= 4;
                if (ly - 1 >= 0 && localWalk[u - bw] != 0) mask |= 8;
                validDirs[u] = mask;
            }
        }

        ctx.MaxW = maxW;
        ctx.MinW = minW;
        t.UniformCost = maxW == minW ? maxW : (byte)0;
        t.IsOpenUniform = allWalkable && t.UniformCost != 0;
        if (t.IsOpenUniform)
        {
            t.NibbleFlowField = Array.Empty<byte>();
            Array.Fill(ctx.ReuseRows, true, 0, t.K);
        }
        else
        {
            int totalCells = area * t.K;
            int scratchCells = singleRow ? area : (totalCells + 16383) & ~16383;
            if (ctx.Scratch.Length < scratchCells) ctx.Scratch = new ushort[scratchCells];
            int nibbleCount = (totalCells + 1) >> 1;
            if (t.NibbleFlowField.Length < nibbleCount)
            {
                int capacityK = t.ReserveUpdateCapacity ? Math.Min(L1ClusterTable.MaxK, (t.K + 7) & ~7) : t.K;
                t.NibbleFlowField = GC.AllocateUninitializedArray<byte>((area * capacityK + 1) >> 1);
            }
            // Even-area rows are byte-aligned and cleared per recomputed row inside RunFlowRow
            // so reused rows avoid a redundant full-table clear before CopyTo.
            if ((area & 1) != 0) t.NibbleFlowField.AsSpan(0, nibbleCount).Clear();
        }
        if (t.LocalCosts.Length < area) t.LocalCosts = new byte[area];
        if (t.LocalDirections.Length < area) t.LocalDirections = new byte[area];
        localWalk.AsSpan(0, area).CopyTo(t.LocalCosts);
        validDirs.AsSpan(0, area).CopyTo(t.LocalDirections);
        if (_dirtyL1[t.Cid] != 0 && !t.IsOpenUniform) ReuseUnaffectedL1Rows(ctx, L1Tables[t.Cid]);
        return ctx;
    }

    internal static bool UseDialFlow = Environment.GetEnvironmentVariable("HPA_FLOW_HEAP") != "1";

    private static void RunFlowSerial(L1FlowCtx ctx)
    {
        for (int e = 0; e < ctx.K; e++) RunFlowRow(ctx, e);
    }

    private static void RunFlowRow(L1FlowCtx ctx, int e)
    {
        if (ctx.ReuseRows[e]) return;
        var t = ctx.T;
        int area = ctx.Area, bw = ctx.Bw;
        int eBase = e * area, scratchOffset = ctx.SingleRow ? 0 : eBase;
        var scratch = ctx.Scratch;
        var field = t.NibbleFlowField;
        var validDirs = ctx.ValidDirs;

        if ((area & 1) == 0) field.AsSpan(eBase >> 1, area >> 1).Clear();
        scratch.AsSpan(scratchOffset, area).Fill(ushort.MaxValue);
        ref ushort scratchBase = ref scratch[scratchOffset];
        int root = t.Ly[e] * bw + t.Lx[e];
        Unsafe.Add(ref scratchBase, root) = 0;
        WriteNibble(field, eBase + root, 5);

        if (ctx.MaxW == ctx.MinW)
        {
            RunUniformFlowBfs(ctx, eBase, root, scratchOffset);
            if (ctx.MaxW != 1 && !ctx.SingleRow)
            {
                int uniformCost = ctx.MaxW;
                for (int cell = 0; cell < area; cell++)
                    if (scratch[eBase + cell] != ushort.MaxValue)
                        scratch[eBase + cell] = (ushort)(scratch[eBase + cell] * uniformCost);
            }
        }
        else if (UseDialFlow)
        {
            RunFlowDial(ctx, eBase, root, scratchOffset);
        }
        else
        {
            Span<uint> heap = stackalloc uint[area * 4];
            var localWalk = ctx.LocalWalk;
            int hCount = 0;
            HpPushFlow(heap, ref hCount, root, 0);

            while (hCount > 0)
            {
                int u = HpPopFlow(heap, ref hCount, out int du);
                if (Unsafe.Add(ref scratchBase, u) < du) continue;
                byte mask = validDirs[u];
                if (mask == 0) continue;

                if ((mask & 1) != 0) RelaxWeightedFlowRow(scratch, field, localWalk, eBase, scratchOffset, du, u + 1, Dir.Left, heap, ref hCount);
                if ((mask & 2) != 0) RelaxWeightedFlowRow(scratch, field, localWalk, eBase, scratchOffset, du, u - 1, Dir.Right, heap, ref hCount);
                if ((mask & 4) != 0) RelaxWeightedFlowRow(scratch, field, localWalk, eBase, scratchOffset, du, u + bw, Dir.Up, heap, ref hCount);
                if ((mask & 8) != 0) RelaxWeightedFlowRow(scratch, field, localWalk, eBase, scratchOffset, du, u - bw, Dir.Down, heap, ref hCount);
            }
        }
    }

    // Keep the common uniform-cost BFS independent of the weighted queue code and scaling pass.
    private static void RunUniformFlowBfs(L1FlowCtx ctx, int eBase, int root, int scratchOffset)
    {
        int area = ctx.Area, bw = ctx.Bw;
        var validDirs = ctx.ValidDirs;
        var field = ctx.T.NibbleFlowField;
        ref ushort scratchBase = ref ctx.Scratch[scratchOffset];
        Span<ushort> queue = stackalloc ushort[area];
        ref ushort queueBase = ref System.Runtime.InteropServices.MemoryMarshal.GetReference(queue);
        int head = 0, tail = 0;
        Unsafe.Add(ref queueBase, tail++) = (ushort)root;
        while (head < tail)
        {
            int u = Unsafe.Add(ref queueBase, head++);
            byte mask = validDirs[u];
            if (mask == 0) continue;
            ushort nd = (ushort)(Unsafe.Add(ref scratchBase, u) + 1);

            if ((mask & 1) != 0)
            {
                int v = u + 1;
                if (Unsafe.Add(ref scratchBase, v) == ushort.MaxValue)
                {
                    Unsafe.Add(ref scratchBase, v) = nd;
                    WriteNibble(field, eBase + v, (byte)((int)Dir.Left + 1));
                    Unsafe.Add(ref queueBase, tail++) = (ushort)v;
                }
            }
            if ((mask & 2) != 0)
            {
                int v = u - 1;
                if (Unsafe.Add(ref scratchBase, v) == ushort.MaxValue)
                {
                    Unsafe.Add(ref scratchBase, v) = nd;
                    WriteNibble(field, eBase + v, (byte)((int)Dir.Right + 1));
                    Unsafe.Add(ref queueBase, tail++) = (ushort)v;
                }
            }
            if ((mask & 4) != 0)
            {
                int v = u + bw;
                if (Unsafe.Add(ref scratchBase, v) == ushort.MaxValue)
                {
                    Unsafe.Add(ref scratchBase, v) = nd;
                    WriteNibble(field, eBase + v, (byte)((int)Dir.Up + 1));
                    Unsafe.Add(ref queueBase, tail++) = (ushort)v;
                }
            }
            if ((mask & 8) != 0)
            {
                int v = u - bw;
                if (Unsafe.Add(ref scratchBase, v) == ushort.MaxValue)
                {
                    Unsafe.Add(ref scratchBase, v) = nd;
                    WriteNibble(field, eBase + v, (byte)((int)Dir.Down + 1));
                    Unsafe.Add(ref queueBase, tail++) = (ushort)v;
                }
            }
        }
    }

    private void FinalizeFlow(L1FlowCtx ctx)
    {
        var t = ctx.T;
        int area = ctx.Area, k = ctx.K, bw = ctx.Bw;

        if (t.IsOpenUniform)
        {
            for (int e = 0; e < k; e++)
                for (int j = 0; j < k; j++)
                    t.Dist[e * k + j] = (ushort)(e == j ? t.UniformCost :
                        t.UniformCost * (Math.Abs(t.Lx[e] - t.Lx[j]) + Math.Abs(t.Ly[e] - t.Ly[j])));
            ctx.T = null!;
            return;
        }

        // Dist 的逻辑区间已在 FillL1Entrances 里重置为 0xFFFF，这里只写有值的位置
        var dist = t.Dist;
        for (int e = 0; e < k; e++)
        {
            if (ctx.ReuseRows[e]) continue;
            int root = t.Ly[e] * bw + t.Lx[e];
            dist[e * k + e] = ctx.LocalWalk[root];
            for (int j = 0; j < k; j++)
            {
                if (j == e) continue;
                int rootJ = t.Ly[j] * bw + t.Lx[j];
                ushort dj = ctx.Scratch[e * area + rootJ];
                if (dj != ushort.MaxValue)
                {
                    dist[e * k + j] = dj;
                    if (ctx.ReuseRows[j] && dist[j * k + e] == ushort.MaxValue)
                        dist[j * k + e] = (ushort)(dj + ctx.LocalWalk[root] - ctx.LocalWalk[rootJ]);
                }
            }
        }

        ctx.T = null!;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RelaxWeightedFlowRow(
        ushort[] scratch, byte[] field, byte[] localWalk, int rowBase, int scratchOffset,
        int du, int v, Dir stepToParent, Span<uint> heap, ref int hCount)
    {
        int nd = Math.Min(0xFFFE, du + localWalk[v]);
        int idx = scratchOffset + v;
        if (scratch[idx] <= nd) return;
        scratch[idx] = (ushort)nd;
        WriteNibble(field, rowBase + v, (byte)((int)stepToParent + 1));
        HpPushFlow(heap, ref hCount, v, nd);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpPushFlow(Span<uint> heap, ref int hCount, int v, int dist)
    {
        int i = hCount++;
        uint val = ((uint)dist << 10) | (uint)v;
        while (i > 0)
        {
            int p = (i - 1) >> 1;
            if (heap[p] <= val) break;
            heap[i] = heap[p];
            i = p;
        }
        heap[i] = val;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int HpPopFlow(Span<uint> heap, ref int hCount, out int dist)
    {
        uint top = heap[0];
        int topV = (int)(top & 0x3FF);
        dist = (int)(top >> 10);
        int n = --hCount;
        if (n == 0) return topV;
        uint val = heap[n];
        int i = 0;
        while (true)
        {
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

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void WriteNibble(byte[] field, int idx, byte val)
    {
        if ((idx & 1) == 0)
            field[idx >> 1] = (byte)((field[idx >> 1] & 0xF0) | val);
        else
            field[idx >> 1] = (byte)((field[idx >> 1] & 0x0F) | (byte)(val << 4));
    }

    // 32 circular distance buckets. Each bucket is an ordered bitset of cell ids, preserving
    // the old heap's (distance, cell id) tie order and therefore the exact flow directions.
    private static void RunFlowDial(L1FlowCtx ctx, int rowBase, int root, int scratchOffset)
    {
        const int Words = 16; // 1024 cells
        Span<ulong> buckets = stackalloc ulong[32 * Words];
        Span<uint> wordMasks = stackalloc uint[32];
        buckets.Clear();
        wordMasks.Clear();
        buckets[root >> 6] = 1UL << (root & 63);
        wordMasks[0] = 1U << (root >> 6);
        uint slotMask = 1U;
        int count = 1, distance = 0;
        ref ushort distances = ref ctx.Scratch[scratchOffset];
        while (count != 0)
        {
            int slot = distance & 31;
            if (wordMasks[slot] == 0)
            {
                distance += BitOperations.TrailingZeroCount(BitOperations.RotateRight(slotMask, slot));
                slot = distance & 31;
            }
            int word = BitOperations.TrailingZeroCount(wordMasks[slot]);
            int offset = slot * Words + word;
            ulong bits = buckets[offset];
            int u = word * 64 + BitOperations.TrailingZeroCount(bits);
            bits &= bits - 1;
            buckets[offset] = bits;
            if (bits == 0)
            {
                uint wm = wordMasks[slot] & ~(1U << word);
                wordMasks[slot] = wm;
                if (wm == 0) slotMask &= ~(1U << slot);
            }
            count--;
            byte mask = ctx.ValidDirs[u];
            if ((mask & 1) != 0) RelaxDial(ctx, rowBase, distance, u + 1, Dir.Left, ref distances, buckets, wordMasks, ref slotMask, ref count);
            if ((mask & 2) != 0) RelaxDial(ctx, rowBase, distance, u - 1, Dir.Right, ref distances, buckets, wordMasks, ref slotMask, ref count);
            if ((mask & 4) != 0) RelaxDial(ctx, rowBase, distance, u + ctx.Bw, Dir.Up, ref distances, buckets, wordMasks, ref slotMask, ref count);
            if ((mask & 8) != 0) RelaxDial(ctx, rowBase, distance, u - ctx.Bw, Dir.Down, ref distances, buckets, wordMasks, ref slotMask, ref count);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RelaxDial(L1FlowCtx ctx, int rowBase, int du, int v, Dir direction,
        ref ushort distances, Span<ulong> buckets, Span<uint> wordMasks, ref uint slotMask, ref int count)
    {
        // All edges entering v pay the same cost. The first predecessor popped in
        // distance order already gives v its final distance and tie-breaking parent.
        ref ushort old = ref Unsafe.Add(ref distances, v);
        if (old != ushort.MaxValue) return;
        int next = du + ctx.LocalWalk[v];
        int word = v >> 6;
        ulong bit = 1UL << (v & 63);
        int newSlot = next & 31;
        buckets[newSlot * 16 + word] |= bit;
        wordMasks[newSlot] |= 1U << word;
        slotMask |= 1U << newSlot;
        count++;
        old = (ushort)next; // <= 1023 * 31 in a 32x32 cluster
        WriteNibble(ctx.T.NibbleFlowField, rowBase + v, (byte)((int)direction + 1));
    }
}

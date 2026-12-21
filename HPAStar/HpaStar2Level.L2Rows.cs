using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    private sealed class L2RowBuffers
    {
        public int[] Dist = Array.Empty<int>(), DistStamp = Array.Empty<int>();
        public int[] HeapIdx = Array.Empty<int>(), HeapStamp = Array.Empty<int>();
        public short[] ParentFlat = Array.Empty<short>();
        public long[] Heap = Array.Empty<long>();
        public int[] RepairHead = Array.Empty<int>(), RepairNext = Array.Empty<int>(), RepairQueue = Array.Empty<int>();
        public bool[] RepairInvalid = Array.Empty<bool>();
        public int[] Output = Array.Empty<int>();
        public readonly int[] OutputRows = new int[16];
        public int[] Input = Array.Empty<int>();
        public readonly int[] InputRows = new int[16];
        public readonly int[] InputOffsets = new int[16];
        public L2BucketQueue? Buckets;
        public int HCount;
        /// <summary>行代际：池化复用时保证每个行计算的标记唯一（不依赖行号）。</summary>
        public int Gen;

        public L2RowBuffers() { }

        public L2RowBuffers(int totalL1) => Ensure(totalL1);

        public void Ensure(int totalL1)
        {
            totalL1 = (totalL1 + 127) & ~127;
            if (Dist.Length < totalL1)
            {
                Dist = new int[totalL1];
                DistStamp = new int[totalL1];
                HeapIdx = new int[totalL1];
                HeapStamp = new int[totalL1];
                ParentFlat = new short[totalL1];
            }

            // decrease-key 保证每个节点最多占用一个堆槽。
            int heapLen = totalL1 + 16;
            if (Heap.Length < heapLen) Heap = new long[heapLen];
        }
    }

    private void RunL2Rows(L2SuperClusterTable sc, L2BuildGraph graph, bool parallel,
        bool[]? needs, int[]? rows, int count, bool useBuckets = false, bool[]? changedRows = null)
    {
        // Fast path for in-place repair batches on large supercluster matrices (>~192 KiB):
        // preload old distances via blocked-transpose scan and skip writeback on unchanged rows.
        if (ReferenceEquals(sc, graph.Previous) && count >= 4 &&
            sc.K * sc.TotalL1Nodes >= 96 * 1024 && graph.Decreased.Count <= 2 * sc.TotalL1Nodes)
        {
            RunL2RowsInPlaceRepair(sc, graph, parallel, needs, rows, count, useBuckets, changedRows);
            return;
        }

        // Wide matrices only need staging for large writes. Compact matrices stage
        // anyway to check for overflow, so batch columns when enough rows are available.
        bool compact = sc.CompactDistances.Length != 0;
        bool preloadRemapped = graph.Previous != null && !ReferenceEquals(sc, graph.Previous) &&
            count >= 4 && sc.K * sc.TotalL1Nodes >= 48 * 1024 && graph.Decreased.Count <= 2 * sc.TotalL1Nodes;
        bool blocked = sc.K * sc.TotalL1Nodes >= 256 * 1024 && (rows == null || count >= 8);
        int block = blocked || preloadRemapped ? 16 : 1;
        if (!blocked && !preloadRemapped && compact && count >= 16)
            block = 16;
        if (parallel && count >= 16 && block > 1)
        {
            int targetBlocks = Math.Min(count, Math.Max(2, Environment.ProcessorCount * 2));
            block = Math.Min(block, Math.Max(preloadRemapped ? 2 : 1, (count + targetBlocks - 1) / targetBlocks));
        }
        bool staged = compact || blocked;
        bool useParallel = parallel && count >= 16 && _parallelExecutor.ConcurrencyLevel > 1;
        int total = sc.TotalL1Nodes;
        int inputStride = (total & 31) == 0 ? total + 16 : total;
        int blocks = (count + block - 1) / block;
        List<int>? deferredWideRows = null;
        void Run(int b, L2RowBuffers buffer)
        {
            int startIdx = b * block;
            int end = Math.Min(count, startIdx + block), written = 0;
            if (staged && buffer.Output.Length < block * total)
                buffer.Output = new int[block * buffer.Dist.Length];
            int preloadCount = 0;
            if (preloadRemapped)
            {
                for (int index = startIdx; index < end; index++)
                {
                    int row = rows == null ? index : rows[index];
                    if (needs != null && !needs[row]) { buffer.InputOffsets[index - startIdx] = -1; continue; }
                    int oldRow = graph.PreviousRows[sc.L2EntToFlatL1[row]];
                    if (oldRow < 0) { buffer.InputOffsets[index - startIdx] = -1; continue; }
                    buffer.InputRows[preloadCount] = oldRow;
                    buffer.InputOffsets[index - startIdx] = preloadCount * inputStride;
                    preloadCount++;
                }
                if (preloadCount >= 2)
                {
                    int neededInput = preloadCount * inputStride;
                    if (buffer.Input.Length < neededInput)
                        buffer.Input = new int[block * (buffer.Dist.Length + 16)];
                    PreloadRemappedRepairBlock(graph.Previous!, graph.OldToNew, total, inputStride, preloadCount, buffer);
                }
                else
                    preloadCount = 0;
            }
            for (int index = startIdx; index < end; index++)
            {
                int row = rows == null ? index : rows[index];
                if (needs != null && !needs[row]) continue;
                int outputOffset = staged ? written * total : -1;
                int inputOffset = preloadCount > 0 ? buffer.InputOffsets[index - startIdx] : -1;
                if (!TryRepairL2RowCore(sc, graph, row, buffer, outputOffset, inputOffset, out bool unchanged))
                {
                    if (graph.Previous != null && UpdatePhaseStats.Enabled)
                        Interlocked.Increment(ref UpdatePhaseStats.L2RepairFallback);
                    if (useBuckets)
                        ComputeL2RowCore<BucketL2Distances>(sc, graph, row, buffer, outputOffset);
                    else
                        ComputeL2Row(sc, graph, row, buffer, outputOffset);
                    if (changedRows != null) changedRows[row] = true;
                    buffer.OutputRows[written++] = row;
                }
                else
                {
                    if (UpdatePhaseStats.Enabled) Interlocked.Increment(ref UpdatePhaseStats.L2RowsRepaired);
                    if (!unchanged)
                    {
                        if (changedRows != null) changedRows[row] = true;
                        buffer.OutputRows[written++] = row;
                    }
                }
            }
            if (!staged || written == 0) return;
            if (compact)
            {
                bool requiresWide = buffer.Output.AsSpan(0, written * total)
                    .IndexOfAnyInRange((int)ushort.MaxValue, int.MaxValue - 1) >= 0;
                if (useParallel)
                {
                    if (!requiresWide)
                    {
                        // Each parallel block owns strictly disjoint columns and promotion is deferred
                        // until after ParallelFor completes, so no lock is needed on the compact hot path.
                        StoreL2DistanceBlockCompact(sc.CompactDistances, total, sc.K, buffer, written);
                    }
                    else
                    {
                        lock (sc)
                        {
                            deferredWideRows ??= new List<int>();
                            for (int r = 0; r < written; r++) deferredWideRows.Add(buffer.OutputRows[r]);
                        }
                    }
                }
                else
                    StoreL2DistanceBlock(sc, buffer, written, requiresWide);
            }
            else
                StoreL2DistanceBlock(sc, buffer, written, false);
        }
        if (useParallel)
        {
            _parallelExecutor.ParallelFor(0, blocks, () => RentL2RowBuffers(sc.TotalL1Nodes),
                (b, buffer) => { Run(b, buffer); return buffer; }, ReturnL2RowBuffers);
            if (deferredWideRows != null)
            {
                sc.PromoteDistances();
                var buffer = RentL2RowBuffers(total);
                try
                {
                    foreach (int row in deferredWideRows)
                        ComputeL2Row(sc, graph, row, buffer, -1);
                }
                finally { ReturnL2RowBuffers(buffer); }
            }
        }
        else
        {
            var buffer = RentL2RowBuffers(sc.TotalL1Nodes);
            try { for (int b = 0; b < blocks; b++) Run(b, buffer); }
            finally { ReturnL2RowBuffers(buffer); }
        }
    }

    private void RunL2RowsInPlaceRepair(L2SuperClusterTable sc, L2BuildGraph graph, bool parallel,
        bool[]? needs, int[]? rows, int count, bool useBuckets, bool[]? changedRows = null)
    {
        bool compact = sc.CompactDistances.Length != 0;
        int block = 16;
        bool useParallel = parallel && count >= 16 && _parallelExecutor.ConcurrencyLevel > 1;
        if (useParallel)
        {
            int targetBlocks = Math.Min(count, Math.Max(2, Environment.ProcessorCount * 2));
            block = Math.Min(block, Math.Max(2, (count + targetBlocks - 1) / targetBlocks));
        }
        int total = sc.TotalL1Nodes;
        // Pad power-of-2 row strides to prevent 2K/4K L1d cache-set aliasing during transposed preload.
        int inputStride = (total & 31) == 0 ? total + 16 : total;
        int blocks = (count + block - 1) / block;
        List<int>? deferredWideRows = null;
        void Run(int b, L2RowBuffers buffer)
        {
            int startIdx = b * block;
            int end = Math.Min(count, startIdx + block), written = 0;
            if (buffer.Output.Length < block * total)
                buffer.Output = new int[block * buffer.Dist.Length];

            int preloadCount = 0;
            for (int index = startIdx; index < end; index++)
            {
                int row = rows == null ? index : rows[index];
                if (needs != null && !needs[row])
                {
                    buffer.InputOffsets[index - startIdx] = -1;
                    continue;
                }
                buffer.InputRows[preloadCount] = row;
                buffer.InputOffsets[index - startIdx] = preloadCount * inputStride;
                preloadCount++;
            }
            if (preloadCount >= 2)
            {
                int neededInput = preloadCount * inputStride;
                if (buffer.Input.Length < neededInput)
                    buffer.Input = new int[block * (buffer.Dist.Length + 16)];
                PreloadRepairBlock(sc, total, inputStride, preloadCount, buffer);
            }
            else
                preloadCount = 0;

            for (int index = startIdx; index < end; index++)
            {
                int row = rows == null ? index : rows[index];
                if (needs != null && !needs[row]) continue;
                int outputOffset = written * total;
                int inputOffset = preloadCount > 0 ? buffer.InputOffsets[index - startIdx] : -1;
                if (!TryRepairL2RowCore(sc, graph, row, buffer, outputOffset, inputOffset, out bool unchanged))
                {
                    if (UpdatePhaseStats.Enabled) Interlocked.Increment(ref UpdatePhaseStats.L2RepairFallback);
                    if (useBuckets)
                        ComputeL2RowCore<BucketL2Distances>(sc, graph, row, buffer, outputOffset);
                    else
                        ComputeL2Row(sc, graph, row, buffer, outputOffset);
                    if (changedRows != null) changedRows[row] = true;
                    buffer.OutputRows[written++] = row;
                }
                else
                {
                    if (UpdatePhaseStats.Enabled) Interlocked.Increment(ref UpdatePhaseStats.L2RowsRepaired);
                    if (!unchanged)
                    {
                        if (changedRows != null) changedRows[row] = true;
                        buffer.OutputRows[written++] = row;
                    }
                }
            }
            if (written == 0) return;
            if (compact)
            {
                bool requiresWide = buffer.Output.AsSpan(0, written * total)
                    .IndexOfAnyInRange((int)ushort.MaxValue, int.MaxValue - 1) >= 0;
                if (useParallel)
                {
                    if (!requiresWide)
                    {
                        StoreL2DistanceBlockCompact(sc.CompactDistances, total, sc.K, buffer, written);
                    }
                    else
                    {
                        lock (sc)
                        {
                            deferredWideRows ??= new List<int>();
                            for (int r = 0; r < written; r++) deferredWideRows.Add(buffer.OutputRows[r]);
                        }
                    }
                }
                else
                    StoreL2DistanceBlock(sc, buffer, written, requiresWide);
            }
            else
                StoreL2DistanceBlock(sc, buffer, written, false);
        }
        if (useParallel)
        {
            _parallelExecutor.ParallelFor(0, blocks, () => RentL2RowBuffers(total),
                (b, buffer) => { Run(b, buffer); return buffer; }, ReturnL2RowBuffers);
            if (deferredWideRows != null)
            {
                sc.PromoteDistances();
                var buffer = RentL2RowBuffers(total);
                try
                {
                    foreach (int row in deferredWideRows)
                        ComputeL2Row(sc, graph, row, buffer, -1);
                }
                finally { ReturnL2RowBuffers(buffer); }
            }
        }
        else
        {
            var buffer = RentL2RowBuffers(total);
            try { for (int b = 0; b < blocks; b++) Run(b, buffer); }
            finally { ReturnL2RowBuffers(buffer); }
        }
    }

    private static void PreloadRemappedRepairBlock(
        L2SuperClusterTable old, int[] oldToNew, int newTotal, int inputStride, int count, L2RowBuffers buffer)
    {
        int oldK = old.K, oldTotal = old.TotalL1Nodes;
        var input = buffer.Input;
        var oldRows = buffer.InputRows;
        input.AsSpan(0, count * inputStride).Fill(int.MaxValue);
        var oldCompact = Volatile.Read(ref old.CompactDistances);
        if (oldCompact.Length != 0)
        {
            for (int ov = 0, rowBase = 0; ov < oldTotal; ov++, rowBase += oldK)
            {
                int nv = oldToNew[ov];
                if (nv < 0) continue;
                for (int r = 0; r < count; r++)
                {
                    ushort val = oldCompact[rowBase + oldRows[r]];
                    input[r * inputStride + nv] = val == ushort.MaxValue ? int.MaxValue : val;
                }
            }
        }
        else
        {
            var oldWide = old.L2ToL1DistT;
            for (int ov = 0, rowBase = 0; ov < oldTotal; ov++, rowBase += oldK)
            {
                int nv = oldToNew[ov];
                if (nv < 0) continue;
                for (int r = 0; r < count; r++)
                    input[r * inputStride + nv] = oldWide[rowBase + oldRows[r]];
            }
        }
    }

    private static void PreloadRepairBlock(
        L2SuperClusterTable old, int total, int inputStride, int count, L2RowBuffers buffer)
    {
        int oldK = old.K;
        var input = buffer.Input;
        var inputRows = buffer.InputRows;
        var oldCompact = Volatile.Read(ref old.CompactDistances);
        bool contiguous = inputRows[count - 1] - inputRows[0] == count - 1;
        if (oldCompact.Length != 0)
        {
            if (contiguous)
            {
                int firstRow = inputRows[0];
                for (int v = 0, rowBase = firstRow; v < total; v++, rowBase += oldK)
                    for (int r = 0; r < count; r++)
                    {
                        ushort val = oldCompact[rowBase + r];
                        input[r * inputStride + v] = val == ushort.MaxValue ? int.MaxValue : val;
                    }
            }
            else
            {
                for (int v = 0, rowBase = 0; v < total; v++, rowBase += oldK)
                    for (int r = 0; r < count; r++)
                    {
                        ushort val = oldCompact[rowBase + inputRows[r]];
                        input[r * inputStride + v] = val == ushort.MaxValue ? int.MaxValue : val;
                    }
            }
        }
        else
        {
            var oldWide = old.L2ToL1DistT;
            if (contiguous)
            {
                int firstRow = inputRows[0];
                for (int v = 0, rowBase = firstRow; v < total; v++, rowBase += oldK)
                    for (int r = 0; r < count; r++)
                        input[r * inputStride + v] = oldWide[rowBase + r];
            }
            else
            {
                for (int v = 0, rowBase = 0; v < total; v++, rowBase += oldK)
                    for (int r = 0; r < count; r++)
                        input[r * inputStride + v] = oldWide[rowBase + inputRows[r]];
            }
        }
    }

    private static void StoreL2DistanceBlockCompact(ushort[] compact, int total, int k, L2RowBuffers buffer, int count)
    {
        var output = buffer.Output;
        var outputRows = buffer.OutputRows;
        bool contiguous = true;
        for (int r = 1; r < count; r++)
        {
            if (outputRows[r] != outputRows[r - 1] + 1)
            {
                contiguous = false;
                break;
            }
        }
        if (contiguous)
        {
            int firstRow = outputRows[0];
            for (int flat = 0, rowBase = firstRow; flat < total; flat++, rowBase += k)
                for (int r = 0; r < count; r++)
                    // Both the compact infinity sentinel and the low bits of int.MaxValue are 0xffff.
                    compact[rowBase + r] = unchecked((ushort)output[r * total + flat]);
        }
        else
        {
            for (int flat = 0, rowBase = 0; flat < total; flat++, rowBase += k)
                for (int r = 0; r < count; r++)
                    compact[rowBase + outputRows[r]] = unchecked((ushort)output[r * total + flat]);
        }
    }

    private static void StoreL2DistanceBlock(L2SuperClusterTable sc, L2RowBuffers buffer, int count, bool requiresWide)
    {
        if (requiresWide) sc.PromoteDistances();
        int total = sc.TotalL1Nodes, k = sc.K;
        var compact = sc.CompactDistances;
        if (compact.Length != 0)
        {
            StoreL2DistanceBlockCompact(compact, total, k, buffer, count);
        }
        else
        {
            var output = buffer.Output;
            var outputRows = buffer.OutputRows;
            var wide = sc.L2ToL1DistT;
            for (int flat = 0, rowBase = 0; flat < total; flat++, rowBase += k)
                for (int r = 0; r < count; r++)
                    wide[rowBase + outputRows[r]] = output[r * total + flat];
        }
    }

    private readonly struct StampedL2Distances;
    private readonly struct InitializedL2Distances;
    private readonly struct BucketL2Distances;

    // Large entry graphs amortize a single distance fill. Value-type specialization
    // keeps per-edge stamp reads out of that kernel and leaves sparse rows stamped.
    private const int DenseL2RowMinimumNodes = 960;

    private void ComputeL2Row(
        L2SuperClusterTable sc, L2BuildGraph graph, int i, L2RowBuffers buf, int outputOffset)
    {
        if (sc.TotalL1Nodes >= DenseL2RowMinimumNodes)
            ComputeL2RowCore<InitializedL2Distances>(sc, graph, i, buf, outputOffset);
        else
            ComputeL2RowCore<StampedL2Distances>(sc, graph, i, buf, outputOffset);
    }

    private void ComputeL2RowCore<TDistances>(
        L2SuperClusterTable sc, L2BuildGraph graph, int i, L2RowBuffers buf, int outputOffset)
        where TDistances : struct
    {
        bool stamped = typeof(TDistances) == typeof(StampedL2Distances);
        bool bucket = typeof(TDistances) == typeof(BucketL2Distances);
        int totalL1 = sc.TotalL1Nodes;
        int kSc = sc.K;
        int[] dist = buf.Dist, distStamp = buf.DistStamp;
        short[] parentFlat = buf.ParentFlat;
        // 池化复用时用滚动代际保证标记唯一（不依赖行号），溢出时清一次标记数组即可
        if (buf.Gen == int.MaxValue)
        {
            Array.Clear(distStamp);
            Array.Clear(buf.HeapStamp);
            buf.Gen = 0;
        }
        int gen = ++buf.Gen;
        buf.HCount = 0;

        int startFlat = sc.L2EntToFlatL1[i];
        if (!stamped) dist.AsSpan(0, totalL1).Fill(int.MaxValue);
        dist[startFlat] = 0;
        if (stamped) distStamp[startFlat] = gen;
        parentFlat[startFlat] = -2;
        L2BucketQueue? queue = null;
        if (bucket)
        {
            queue = buf.Buckets ??= new L2BucketQueue();
            queue.Reset(buf.Dist.Length, graph.BucketExpandable, startFlat);
        }
        else
            HpPushL2(buf.Heap, buf.HeapIdx, buf.HeapStamp, ref buf.HCount, startFlat, 0, gen);

        while ((bucket ? queue!.Count : buf.HCount) > 0)
        {
            int u = bucket ? queue!.Pop(out int du) : HpPopL2(buf.Heap, buf.HeapIdx, ref buf.HCount, out du);
            if ((stamped && distStamp[u] != gen) || dist[u] < du) continue;

            int ui = sc.L1NodeToGlobal[u] & 127;
            var ut = graph.Tables[u];
            int uFlatBase = graph.FlatBase[u];

            // 同簇二次展开剪枝：由三角不等式，若父节点已在该 L1 簇内，则其出堆时已做完全簇最优松弛
            int pFlat = parentFlat[u];
            if (pFlat < uFlatBase || pFlat >= uFlatBase + ut.K)
            {
                RelaxL2Cluster<TDistances>(dist, distStamp, parentFlat, ref buf.Heap, buf.HeapIdx, buf.HeapStamp, ref buf.HCount,
                    gen, u, du, uFlatBase, ut, ui, queue);
            }

            int pBase = u * 4;
            for (int sb = 0; sb < 4; sb++)
            {
                int partner = graph.Partners[pBase + sb];
                if (partner >= 0)
                {
                    int stepCost = graph.PartnerCosts[pBase + sb];
                    RelaxL2<TDistances>(dist, distStamp, parentFlat, ref buf.Heap, buf.HeapIdx, buf.HeapStamp,
                        ref buf.HCount, gen, partner, du + stepCost, u, queue);
                }
            }
        }

        int rowOffset = i * totalL1;
        for (int flat = 0; flat < totalL1; flat++)
        {
            bool reached = stamped ? distStamp[flat] == gen : dist[flat] != int.MaxValue;
            int cost = reached ? dist[flat] : L2SuperClusterTable.Unreachable;
            if (outputOffset >= 0) buf.Output[outputOffset + flat] = cost;
            else sc.L2ToL1DistT[flat * kSc + i] = cost;
            sc.L2ToL1Parent[rowOffset + flat] = reached ? parentFlat[flat] : (short)-1;
        }
    }

    private void RelaxL2Cluster<TDistances>(
        int[] dist, int[] distStamp, short[] parentFlat, ref long[] heap,
        int[] heapIdx, int[] heapStamp, ref int hCount,
        int gen, int u, int du, int uFlatBase, L1ClusterTable ut, int ui, L2BucketQueue? queue = null) where TDistances : struct
    {
        bool stamped = typeof(TDistances) == typeof(StampedL2Distances);
        bool bucket = typeof(TDistances) == typeof(BucketL2Distances);
        int k = ut.K;
        if (!UseL2Simd || !Avx2.IsSupported || !_l2ComplexMap || k < Vector256<int>.Count)
        {
            for (int uj = 0; uj < k; uj++)
            {
                ushort w = ut.Dist[ui * k + uj];
                if (w != 0xFFFF)
                    RelaxL2<TDistances>(dist, distStamp, parentFlat, ref heap, heapIdx, heapStamp, ref hCount,
                        gen, uFlatBase + uj, du + w, u, queue);
            }
            return;
        }

        ref ushort wBase = ref ut.Dist[ui * k];
        ref int distBase = ref dist[uFlatBase];
        ref int stampBase = ref (stamped ? ref distStamp[uFlatBase] : ref Unsafe.NullRef<int>());
        var vGen = Vector256.Create(gen);
        var vMax = Vector256.Create(int.MaxValue);
        var vUnreachable = Vector256.Create(0xFFFF);
        var vDu = Vector256.Create(du);
        int vec = Vector256<int>.Count;
        int limit = k - (k % vec);
        for (int uj = 0; uj < limit; uj += vec)
        {
            var w = Avx2.ConvertToVector256Int32(Vector128.LoadUnsafe(ref wBase, (nuint)uj));
            var oldDist = Vector256.LoadUnsafe(ref distBase, (nuint)uj);
            var effective = oldDist;
            var oldStamp = default(Vector256<int>);
            if (stamped)
            {
                oldStamp = Vector256.LoadUnsafe(ref stampBase, (nuint)uj);
                effective = Vector256.ConditionalSelect(Vector256.Equals(oldStamp, vGen), oldDist, vMax);
            }
            var valid = Vector256.LessThan(w, vUnreachable);
            var cand = Vector256.Add(w, vDu);
            var improved = valid & Vector256.LessThan(cand, effective);
            uint bits = (uint)improved.ExtractMostSignificantBits();
            if (bits == 0) continue;

            if (!bucket)
            {
                var newDist = Vector256.ConditionalSelect(improved, Vector256.Min(effective, cand), effective);
                Vector256.StoreUnsafe(newDist, ref distBase, (nuint)uj);
            }
            if (stamped)
                Vector256.StoreUnsafe(Vector256.ConditionalSelect(improved, vGen, oldStamp), ref stampBase, (nuint)uj);

            while (bits != 0)
            {
                int lane = BitOperations.TrailingZeroCount(bits);
                bits &= bits - 1;
                int ujLane = uj + lane;
                int v = uFlatBase + ujLane;
                parentFlat[v] = (short)u;
                int nd = du + Unsafe.Add(ref wBase, ujLane);
                if (bucket)
                {
                    queue!.Set(v, nd, dist[v]);
                    dist[v] = nd;
                }
                else if (heapStamp[v] == gen && heapIdx[v] >= 0)
                    HpDecreaseL2(heap, heapIdx, v, nd);
                else if (heapStamp[v] != gen)
                {
                    heapStamp[v] = gen;
                    HpPushL2(heap, heapIdx, heapStamp, ref hCount, v, nd, gen);
                }
            }
        }
        for (int uj = limit; uj < k; uj++)
        {
            ushort w = Unsafe.Add(ref wBase, uj);
            if (w != 0xFFFF)
                RelaxL2<TDistances>(dist, distStamp, parentFlat, ref heap, heapIdx, heapStamp, ref hCount,
                    gen, uFlatBase + uj, du + w, u, queue);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RelaxL2<TDistances>(
        int[] dist, int[] distStamp, short[] parentFlat, ref long[] heap,
        int[] heapIdx, int[] heapStamp, ref int hCount, int gen, int v, int nd, int pFlat,
        L2BucketQueue? queue = null) where TDistances : struct
    {
        bool stamped = typeof(TDistances) == typeof(StampedL2Distances);
        if ((!stamped || distStamp[v] == gen) && dist[v] <= nd) return;
        if (typeof(TDistances) == typeof(BucketL2Distances))
        {
            queue!.Set(v, nd, dist[v]);
            dist[v] = nd;
            parentFlat[v] = (short)pFlat;
            return;
        }
        dist[v] = nd;
        if (stamped) distStamp[v] = gen;
        parentFlat[v] = (short)pFlat;
        if (hCount == heap.Length) Array.Resize(ref heap, heap.Length * 2);
        if (heapStamp[v] == gen)
        {
            if (heapIdx[v] >= 0) HpDecreaseL2(heap, heapIdx, v, nd);
            // 已出堆的节点在非负权 Dijkstra 中不会再有更优值；保守跳过重复入堆。
        }
        else
        {
            heapStamp[v] = gen;
            HpPushL2(heap, heapIdx, heapStamp, ref hCount, v, nd, gen);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpPushL2(
        long[] heap, int[] heapIdx, int[] heapStamp, ref int hCount, int id, int dist, int gen)
    {
        int i = hCount++;
        long val = ((long)dist << 32) | (uint)id;
        while (i > 0)
        {
            int p = (i - 1) >> 2;
            long pv = heap[p];
            if (pv <= val) break;
            heap[i] = pv;
            heapIdx[(int)pv] = i;
            i = p;
        }
        heap[i] = val;
        heapIdx[id] = i;
        heapStamp[id] = gen;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpDecreaseL2(long[] heap, int[] heapIdx, int id, int dist)
    {
        int i = heapIdx[id];
        if (i < 0) return;
        long val = ((long)dist << 32) | (uint)id;
        while (i > 0)
        {
            int p = (i - 1) >> 2;
            long pv = heap[p];
            if (pv <= val) break;
            heap[i] = pv;
            heapIdx[(int)pv] = i;
            i = p;
        }
        heap[i] = val;
        heapIdx[id] = i;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int HpPopL2(long[] heap, int[] heapIdx, ref int hCount, out int dist)
    {
        long topVal = heap[0];
        int topId = (int)(topVal & 0xFFFFFFFF);
        dist = (int)(topVal >> 32);
        heapIdx[topId] = -1;
        int n = --hCount;
        if (n == 0) return topId;
        long val = heap[n];
        int i = 0;
        while (true)
        {
            int c = (i << 2) + 1;
            if (c >= n) break;
            int end = c + 4 < n ? c + 4 : n;
            long best = heap[c];
            int bestI = c;
            for (int k = c + 1; k < end; k++)
            {
                if (heap[k] < best) { best = heap[k]; bestI = k; }
            }
            if (best >= val) break;
            heap[i] = best;
            heapIdx[(int)best] = i;
            i = bestI;
        }
        heap[i] = val;
        heapIdx[(int)val] = i;
        return topId;
    }
}

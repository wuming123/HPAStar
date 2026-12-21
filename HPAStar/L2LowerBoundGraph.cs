using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
using System.Runtime.InteropServices;

namespace HPAStar;

// Directed quotient of the actual L2 graph. Contracting spatial groups can only lower costs.
// Updates rebuild only affected blocks, using reusable per-worker scratch per resolution.
internal sealed class L2LowerBoundGraph
{
    private readonly int _shift, _segments, _groups;
    private const byte DirtyInternal = 1;
    private const byte DirtySelfBoundary = 2;
    private const byte DirtyEntrances = 4;
    private const byte DirtyAll = DirtyInternal | DirtySelfBoundary | DirtyEntrances;
    private readonly byte[] _dirty;
    private readonly byte[] _workFlags;
    private readonly int[] _affectedBuffer;
    private bool _reverseDirty = true;
    private readonly BuildScratch _serialScratch;
    private readonly Stack<BuildScratch> _scratchPool = new();

    private sealed class BuildScratch
    {
        internal readonly int[] Matrix;
        internal readonly ushort[] NarrowMatrix;
        internal ushort[] WitnessScratch = [], WitnessTranspose = [];
        internal readonly EdgeBlock BoundaryScratch;

        internal BuildScratch(L2LowerBoundGraph graph)
        {
            Matrix = new int[graph._groups * graph._groups];
            NarrowMatrix = new ushort[graph._groups * graph._groups];
            BoundaryScratch = new EdgeBlock(graph._groups);
        }

        internal void EnsureWitnessCapacity(int words)
        {
            if (WitnessScratch.Length >= words) return;
            WitnessScratch = new ushort[words];
            WitnessTranspose = new ushort[words];
        }
    }

    internal sealed class EdgeBlock
    {
        internal const int InternalTargetBits = 7;
        internal const uint InternalTargetMask = (1u << InternalTargetBits) - 1;
        internal const int MaxPackedWeight = (int)(uint.MaxValue >> InternalTargetBits);

        internal readonly int[] Offset;
        // At most 32768 groups on the supported 2048x2048 maps. Costs stay int.
        internal ushort[] Target = Array.Empty<ushort>();
        internal int[] Weight = Array.Empty<int>();
        internal uint[] PackedInternal = Array.Empty<uint>();
        // Metric-closed dense internal matrix (groups x groups) enabling same-supercluster
        // pruning and contiguous AVX2 relaxation without gather instructions.
        internal ushort[] DenseInternal = Array.Empty<ushort>();
        internal int[] DenseInternalWide = Array.Empty<int>();
        internal ulong NonEmptyRowsLow, NonEmptyRowsHigh;
        internal EdgeBlock(int groups) => Offset = new int[groups + 1];

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal bool HasDenseRow(int local) =>
            local < 64 ? (NonEmptyRowsLow & (1UL << local)) != 0 : (NonEmptyRowsHigh & (1UL << (local - 64))) != 0;

        internal void ReadEdge(int index, int groupBase, out int target, out int weight)
        {
            if (PackedInternal.Length != 0)
            {
                uint edge = PackedInternal[index];
                target = groupBase | (int)(edge & InternalTargetMask);
                weight = (int)(edge >> InternalTargetBits);
            }
            else
            {
                target = Target[index];
                weight = Weight[index];
            }
        }
    }
    internal sealed class ClusterBlock
    {
        internal readonly EdgeBlock Internal, Boundary;
        // Fast path for non-corner groups with 0 or 1 boundary edge:
        // 0 = no edge, uint.MaxValue = multiple edges (use Boundary CSR), else ((uint)weight << 16) | target.
        internal readonly uint[] SingleBoundary;
        internal ClusterBlock(int groups)
        {
            Internal = new EdgeBlock(groups);
            Boundary = new EdgeBlock(groups);
            SingleBoundary = new uint[groups];
        }
    }
    internal readonly ClusterBlock[] Blocks;
    internal int GroupBits => 9 - _shift;
    internal int GroupMask => _groups - 1;
    internal readonly ushort[] NodeGroup;
    internal readonly int NodeCount;
    internal int GroupShift => _shift;
    internal long Revision { get; private set; }

    internal L2LowerBoundGraph(int clusterCount, int groupShift)
    {
        if (groupShift < 2 || groupShift > 7) throw new ArgumentOutOfRangeException(nameof(groupShift));
        _shift = groupShift;
        _segments = 128 >> groupShift;
        _groups = 4 * _segments;
        NodeCount = clusterCount * _groups;
        NodeGroup = new ushort[clusterCount * 512];
        Blocks = new ClusterBlock[clusterCount];
        for (int i = 0; i < clusterCount; i++) Blocks[i] = new ClusterBlock(_groups);
        _serialScratch = new BuildScratch(this);
        _dirty = new byte[clusterCount];
        _workFlags = new byte[clusterCount];
        _affectedBuffer = new int[clusterCount];
        Array.Fill(_dirty, DirtyAll);
    }

    internal bool IsDirty => Volatile.Read(ref _reverseDirty);

    internal void Invalidate(int cid) =>
        Invalidate(cid, internalChanged: true, boundaryChanged: true, entrancesChanged: true);

    internal void Invalidate(int cid, bool internalChanged, bool boundaryChanged, bool entrancesChanged)
    {
        byte flags = 0;
        if (internalChanged) flags |= DirtyInternal;
        if (boundaryChanged) flags |= DirtySelfBoundary;
        if (entrancesChanged) flags |= DirtyEntrances;
        if (flags == 0) return;
        Revision++;
        _dirty[cid] |= flags;
        Volatile.Write(ref _reverseDirty, true);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void Ensure(HpaStar2Level h)
    {
        if (!Volatile.Read(ref _reverseDirty)) return;
        EnsureSlow(h);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private void EnsureSlow(HpaStar2Level h)
    {
        int clusterCount = Blocks.Length;
        // Publish every changed mapping before rebuilding any incident boundary.
        for (int cid = 0; cid < clusterCount; cid++)
        {
            if ((_dirty[cid] & DirtyEntrances) == 0) continue;
            var sc = h.L2Tables[cid];
            int nodeBase = cid * 512, groupBase = cid * _groups;
            for (int e = 0; e < sc.K; e++)
            {
                int side = BitOperations.TrailingZeroCount((uint)sc.Sides[e]);
                int offset = (side & 1) == 0 ? sc.Gx[e] - sc.X0 : sc.Gy[e] - sc.Y0;
                NodeGroup[nodeBase + e] = checked((ushort)(groupBase + side * _segments + (offset >> _shift)));
            }
            _workFlags[cid] |= DirtySelfBoundary;
            for (int side = 0; side < 4; side++)
            {
                int neighbour = h.NeighborCid2(cid, (Side)side);
                if (neighbour >= 0) _workFlags[neighbour] |= DirtySelfBoundary;
            }
        }

        int affectedCount = 0;
        var affected = _affectedBuffer;
        for (int cid = 0; cid < clusterCount; cid++)
        {
            byte flags = (byte)(_dirty[cid] | _workFlags[cid]);
            _workFlags[cid] = flags;
            if ((flags & (DirtyInternal | DirtySelfBoundary)) != 0)
                affected[affectedCount++] = cid;
        }

        if (affectedCount >= 8 && h.ParallelExecutor.ConcurrencyLevel > 1)
            RebuildAffectedParallel(h, affectedCount);
        else
            for (int i = 0; i < affectedCount; i++)
                RebuildCluster(affected[i], h, _serialScratch);

        Array.Clear(_dirty);
        Array.Clear(_workFlags);
        Volatile.Write(ref _reverseDirty, false);
    }

    private void RebuildAffectedParallel(HpaStar2Level h, int affectedCount)
    {
        var affected = _affectedBuffer;
        h.ParallelExecutor.ParallelFor(0, affectedCount,
            () =>
            {
                lock (_scratchPool)
                    return _scratchPool.Count > 0 ? _scratchPool.Pop() : new BuildScratch(this);
            },
            (i, scratch) =>
            {
                RebuildCluster(affected[i], h, scratch);
                return scratch;
            },
            scratch =>
            {
                lock (_scratchPool)
                    if (_scratchPool.Count < 16) _scratchPool.Push(scratch);
            });
    }

    private void RebuildCluster(int cid, HpaStar2Level h, BuildScratch scratch)
    {
        byte flags = _workFlags[cid];
        if ((flags & DirtyInternal) != 0)
            RebuildInternalCluster(cid, h, scratch);
        if ((flags & DirtySelfBoundary) != 0)
            RebuildReverseBlock(cid, h, scratch.BoundaryScratch);
    }

    private void RebuildInternalCluster(int cid, HpaStar2Level h, BuildScratch scratch)
    {
        var narrow = scratch.NarrowMatrix;
        Array.Fill(narrow, ushort.MaxValue);
        Span<byte> present = stackalloc byte[_groups];
        present.Clear();
        var sc = h.L2Tables[cid];
        int nodeBase = cid * 512, groupBase = cid * _groups;
        bool fitsNarrow = true;
        for (int i = 0; i < sc.K && fitsNarrow; i++)
        {
            int a = NodeGroup[nodeBase + i] - groupBase;
            present[a] = 1;
            for (int edge = sc.AdjOffset[i]; edge < sc.AdjOffset[i + 1]; edge++)
            {
                sc.ReadAdjacencyEdge(edge, out int target, out int weight);
                if (weight >= ushort.MaxValue)
                {
                    fitsNarrow = false;
                    break;
                }
                int b = NodeGroup[nodeBase + target] - groupBase;
                if (a == b) continue;
                int index = b * _groups + a;
                if (weight < narrow[index]) narrow[index] = (ushort)weight;
            }
        }
        if (fitsNarrow && TryClosePresentNarrow(narrow, present))
        {
            PublishDenseNarrow(cid, narrow, present);
            return;
        }

        Array.Fill(scratch.Matrix, int.MaxValue);
        BuildMatrix(cid, h, scratch);
        RebuildInternalBlock(cid, scratch.Matrix);
    }

    private bool TryClosePresentNarrow(ushort[] matrix, ReadOnlySpan<byte> present)
    {
        Span<int> active = stackalloc int[_groups];
        int count = 0;
        for (int group = 0; group < _groups; group++)
            if (present[group] != 0) active[count++] = group;
        if (count < 3) return true;

        int n = _groups;
        ref ushort uRef = ref MemoryMarshal.GetArrayDataReference(matrix);
        for (int i = 0; i < n; i++) Unsafe.Add(ref uRef, i * n + i) = 0;

        bool useAvx2 = Avx2.IsSupported && n >= 16;
        var vInf = Vector256.Create(ushort.MaxValue);
        for (int ki = 0; ki < count; ki++)
        {
            int k = active[ki];
            int kRow = k * n;
            int maxKRow;
            if (useAvx2)
            {
                var vMax = Vector256<ushort>.Zero;
                for (int a = 0; a < n; a += 16)
                {
                    var v = Vector256.LoadUnsafe(ref uRef, (nuint)(kRow + a));
                    var finite = Vector256.AndNot(v, Vector256.Equals(v, vInf));
                    vMax = Avx2.Max(vMax, finite);
                }
                var m8 = Vector128.Max(vMax.GetLower(), vMax.GetUpper());
                m8 = Vector128.Max(m8, Sse2.ShiftRightLogical128BitLane(m8, 8));
                m8 = Vector128.Max(m8, Sse2.ShiftRightLogical128BitLane(m8, 4));
                m8 = Vector128.Max(m8, Sse2.ShiftRightLogical128BitLane(m8, 2));
                maxKRow = m8.ToScalar();
            }
            else
            {
                maxKRow = 0;
                for (int a = 0; a < n; a++)
                {
                    ushort val = Unsafe.Add(ref uRef, kRow + a);
                    if (val != ushort.MaxValue && val > maxKRow) maxKRow = val;
                }
            }

            for (int bi = 0; bi < count; bi++)
            {
                int b = active[bi];
                if (b == k) continue;
                int bRow = b * n;
                ushort dbk = Unsafe.Add(ref uRef, bRow + k);
                if (dbk == ushort.MaxValue) continue;
                if (dbk + maxKRow >= ushort.MaxValue) return false;
                if (useAvx2)
                {
                    var vDbk = Vector256.Create(dbk);
                    for (int a = 0; a < n; a += 16)
                    {
                        var vCur = Vector256.LoadUnsafe(ref uRef, (nuint)(bRow + a));
                        var vVia = Avx2.AddSaturate(vDbk, Vector256.LoadUnsafe(ref uRef, (nuint)(kRow + a)));
                        Vector256.StoreUnsafe(Avx2.Min(vCur, vVia), ref uRef, (nuint)(bRow + a));
                    }
                }
                else
                {
                    for (int a = 0; a < n; a++)
                    {
                        ushort dka = Unsafe.Add(ref uRef, kRow + a);
                        if (dka == ushort.MaxValue) continue;
                        ushort via = (ushort)(dbk + dka);
                        ref ushort cur = ref Unsafe.Add(ref uRef, bRow + a);
                        if (via < cur) cur = via;
                    }
                }
            }
        }

        for (int i = 0; i < n; i++) Unsafe.Add(ref uRef, i * n + i) = ushort.MaxValue;
        return true;
    }

    private void PublishDenseNarrow(int cid, ushort[] narrow, ReadOnlySpan<byte> present)
    {
        int n = _groups;
        ulong nonEmptyLow = 0, nonEmptyHigh = 0;
        ref ushort srcRef = ref MemoryMarshal.GetArrayDataReference(narrow);
        bool useVec = Vector256.IsHardwareAccelerated && n >= 16;
        var vInf = Vector256.Create(ushort.MaxValue);
        for (int b = 0; b < n; b++)
        {
            if (present[b] == 0) continue;
            int bRow = b * n;
            bool nonEmpty = false;
            if (useVec)
            {
                for (int a = 0; a < n; a += 16)
                {
                    if (Vector256.LoadUnsafe(ref srcRef, (nuint)(bRow + a)) != vInf)
                    {
                        nonEmpty = true;
                        break;
                    }
                }
            }
            else
            {
                for (int a = 0; a < n; a++)
                {
                    if (Unsafe.Add(ref srcRef, bRow + a) != ushort.MaxValue)
                    {
                        nonEmpty = true;
                        break;
                    }
                }
            }
            if (!nonEmpty) continue;
            if (b < 64) nonEmptyLow |= 1UL << b;
            else nonEmptyHigh |= 1UL << (b - 64);
        }

        var block = Blocks[cid].Internal;
        block.NonEmptyRowsLow = nonEmptyLow;
        block.NonEmptyRowsHigh = nonEmptyHigh;
        block.PackedInternal = Array.Empty<uint>();
        block.Target = Array.Empty<ushort>();
        block.Weight = Array.Empty<int>();
        Array.Clear(block.Offset);
        block.DenseInternalWide = Array.Empty<int>();

        if ((nonEmptyLow | nonEmptyHigh) == 0)
        {
            block.DenseInternal = Array.Empty<ushort>();
            return;
        }

        int total = n * n;
        if (block.DenseInternal.Length < total) block.DenseInternal = GC.AllocateUninitializedArray<ushort>(total);
        narrow.AsSpan(0, total).CopyTo(block.DenseInternal);
    }

    private void BuildMatrix(int cid, HpaStar2Level h, BuildScratch scratch)
    {
        var matrix = scratch.Matrix;
        Span<byte> present = stackalloc byte[_groups];
        present.Clear();
        var sc = h.L2Tables[cid];
        int nodeBase = cid * 512, groupBase = cid * _groups;
        for (int i = 0; i < sc.K; i++)
        {
            int a = NodeGroup[nodeBase + i] - groupBase;
            present[a] = 1;
            for (int edge = sc.AdjOffset[i]; edge < sc.AdjOffset[i + 1]; edge++)
            {
                sc.ReadAdjacencyEdge(edge, out int target, out int weight);
                int b = NodeGroup[nodeBase + target] - groupBase;
                if (a == b) continue;
                int index = a * _groups + b;
                if (weight < matrix[index]) matrix[index] = weight;
            }
        }
        ClosePresent(matrix, present);
    }

    // All-pairs metric closure inside one supercluster preserves every shortest-path
    // distance on the quotient graph while enabling same-supercluster pruning during search.
    private void ClosePresent(int[] matrix, ReadOnlySpan<byte> present)
    {
        Span<int> active = stackalloc int[_groups];
        int count = 0;
        for (int group = 0; group < _groups; group++)
            if (present[group] != 0) active[count++] = group;
        if (count < 3) return;

        const int Infinity = int.MaxValue / 4;
        int n = _groups;
        ref int matRef = ref MemoryMarshal.GetArrayDataReference(matrix);
        for (int i = 0; i < matrix.Length; i++)
            if (Unsafe.Add(ref matRef, i) == int.MaxValue) Unsafe.Add(ref matRef, i) = Infinity;
        for (int i = 0; i < n; i++) Unsafe.Add(ref matRef, i * n + i) = 0;

        bool useSimd = Vector256.IsHardwareAccelerated && n >= Vector256<int>.Count;
        for (int ki = 0; ki < count; ki++)
        {
            int k = active[ki];
            int kRow = k * n;
            for (int ai = 0; ai < count; ai++)
            {
                int a = active[ai];
                if (a == k) continue;
                int aRow = a * n;
                int dak = Unsafe.Add(ref matRef, aRow + k);
                if (dak >= Infinity) continue;
                if (useSimd)
                {
                    var vDak = Vector256.Create(dak);
                    for (int b = 0; b < n; b += 8)
                    {
                        var vCur = Vector256.LoadUnsafe(ref matRef, (nuint)(aRow + b));
                        var vVia = vDak + Vector256.LoadUnsafe(ref matRef, (nuint)(kRow + b));
                        Vector256.StoreUnsafe(Vector256.Min(vCur, vVia), ref matRef, (nuint)(aRow + b));
                    }
                }
                else
                {
                    for (int b = 0; b < n; b++)
                    {
                        int via = dak + Unsafe.Add(ref matRef, kRow + b);
                        ref int cur = ref Unsafe.Add(ref matRef, aRow + b);
                        if (via < cur) cur = via;
                    }
                }
            }
        }

        for (int i = 0; i < matrix.Length; i++)
            if (Unsafe.Add(ref matRef, i) >= Infinity) Unsafe.Add(ref matRef, i) = int.MaxValue;
        for (int i = 0; i < n; i++) Unsafe.Add(ref matRef, i * n + i) = int.MaxValue;
    }

    // Internal topology changes only in dirty clusters; neighbouring clusters
    // refresh their small boundary CSR without rescanning a dense local matrix.
    private void RebuildInternalBlock(int cid, int[] matrix)
    {
        var block = Blocks[cid].Internal;
        int n = _groups;
        int total = n * n;
        int maximumWeight = 0;
        ulong nonEmptyLow = 0, nonEmptyHigh = 0;
        ref int matRef = ref MemoryMarshal.GetArrayDataReference(matrix);
        for (int a = 0; a < n; a++)
        {
            int aRow = a * n;
            for (int b = 0; b < n; b++)
            {
                int weight = Unsafe.Add(ref matRef, aRow + b);
                if (weight == int.MaxValue) continue;
                if (weight > maximumWeight) maximumWeight = weight;
                if (b < 64) nonEmptyLow |= 1UL << b;
                else nonEmptyHigh |= 1UL << (b - 64);
            }
        }

        block.NonEmptyRowsLow = nonEmptyLow;
        block.NonEmptyRowsHigh = nonEmptyHigh;
        block.PackedInternal = Array.Empty<uint>();
        block.Target = Array.Empty<ushort>();
        block.Weight = Array.Empty<int>();
        Array.Clear(block.Offset);

        if ((nonEmptyLow | nonEmptyHigh) == 0)
        {
            block.DenseInternal = Array.Empty<ushort>();
            block.DenseInternalWide = Array.Empty<int>();
            return;
        }

        if (maximumWeight < ushort.MaxValue)
        {
            block.DenseInternalWide = Array.Empty<int>();
            if (block.DenseInternal.Length < total) block.DenseInternal = GC.AllocateUninitializedArray<ushort>(total);
            ref ushort dstRef = ref MemoryMarshal.GetArrayDataReference(block.DenseInternal);
            for (int a = 0; a < n; a++)
            {
                int aRow = a * n;
                for (int b = 0; b < n; b++)
                {
                    int w = Unsafe.Add(ref matRef, aRow + b);
                    Unsafe.Add(ref dstRef, b * n + a) = w == int.MaxValue ? ushort.MaxValue : (ushort)w;
                }
            }
        }
        else
        {
            block.DenseInternal = Array.Empty<ushort>();
            if (block.DenseInternalWide.Length < total) block.DenseInternalWide = GC.AllocateUninitializedArray<int>(total);
            ref int dstRef = ref MemoryMarshal.GetArrayDataReference(block.DenseInternalWide);
            for (int a = 0; a < n; a++)
            {
                int aRow = a * n;
                for (int b = 0; b < n; b++)
                    Unsafe.Add(ref dstRef, b * n + a) = Unsafe.Add(ref matRef, aRow + b);
            }
        }
    }

    private void RebuildReverseBlock(int cid, HpaStar2Level h, EdgeBlock block)
    {
        var offsets = block.Offset;
        Array.Clear(offsets);
        int groupBase = cid * _groups;
        // Count incoming boundary edges, using actual directed partners.
        for (int side = 0; side < 4; side++)
        {
            int neighbour = h.NeighborCid2(cid, (Side)side);
            if (neighbour < 0) continue;
            int nodeBase = neighbour * 512;
            for (int i = 0; i < h.L2Tables[neighbour].K; i++)
            {
                long partners = h.BoundaryPartner[nodeBase + i];
                int v0 = (int)partners, v1 = (int)(partners >> 32);
                if (v0 >= 0 && (v0 >> 9) == cid) offsets[NodeGroup[v0] - groupBase + 1]++;
                if (v1 >= 0 && (v1 >> 9) == cid) offsets[NodeGroup[v1] - groupBase + 1]++;
            }
        }
        for (int i = 1; i < offsets.Length; i++) offsets[i] += offsets[i - 1];
        int edges = offsets[_groups];
        if (block.Target.Length < edges) { block.Target = new ushort[edges]; block.Weight = new int[edges]; }
        for (int side = 0; side < 4; side++)
        {
            int neighbour = h.NeighborCid2(cid, (Side)side);
            if (neighbour < 0) continue;
            int nodeBase = neighbour * 512;
            for (int i = 0; i < h.L2Tables[neighbour].K; i++)
            {
                long partners = h.BoundaryPartner[nodeBase + i];
                AddBoundary((int)partners, NodeGroup[nodeBase + i], cid, h, block);
                AddBoundary((int)(partners >> 32), NodeGroup[nodeBase + i], cid, h, block);
            }
        }
        for (int i = _groups; i > 0; i--) offsets[i] = offsets[i - 1];
        offsets[0] = 0;
        CopyUniqueBoundaryRows(block, Blocks[cid].Boundary);
        PopulateSingleBoundary(Blocks[cid].Boundary, Blocks[cid].SingleBoundary);
    }

    private static void PopulateSingleBoundary(EdgeBlock boundary, uint[] single)
    {
        var offsets = boundary.Offset;
        var targets = boundary.Target;
        var weights = boundary.Weight;
        for (int row = 0; row < single.Length; row++)
        {
            int start = offsets[row], count = offsets[row + 1] - start;
            if (count == 0) single[row] = 0;
            else if (count == 1 && weights[start] <= 0xFFFE)
                single[row] = ((uint)weights[start] << 16) | targets[start];
            else single[row] = uint.MaxValue;
        }
    }

    private void AddBoundary(int target, int fromGroup, int cid, HpaStar2Level h, EdgeBlock block)
    {
        if (target < 0 || (target >> 9) != cid) return;
        int pos = h.FlatPos2[target];
        int index = block.Offset[NodeGroup[target] & GroupMask]++;
        block.Target[index] = checked((ushort)fromGroup);
        block.Weight[index] = h.Walk[(pos & 0xFFFF) * h.W + (pos >> 16)];
    }

    // Relaxing a row cannot pop a node. Each target's last successful decrease
    // lands at the first occurrence of its minimum edge, which fixes its order
    // relative to other targets in the radix queue.
    internal static void CopyUniqueBoundaryRows(EdgeBlock scratch, EdgeBlock destination)
    {
        var targets = scratch.Target;
        var weights = scratch.Weight;
        var offsets = scratch.Offset;
        int write = 0;
        destination.Offset[0] = 0;
        for (int row = 0; row < offsets.Length - 1; row++)
        {
            int rowStart = write;
            for (int edge = offsets[row]; edge < offsets[row + 1]; edge++)
            {
                ushort target = targets[edge];
                int weight = weights[edge], found = rowStart;
                while (found < write && targets[found] != target) found++;
                if (found < write)
                {
                    if (weights[found] <= weight) continue;
                    write--;
                    // This occurrence becomes the representative. Move it after
                    // all minima that were first seen earlier in the raw row.
                    for (int i = found; i < write; i++)
                    {
                        targets[i] = targets[i + 1];
                        weights[i] = weights[i + 1];
                    }
                }
                targets[write] = target;
                weights[write++] = weight;
            }
            destination.Offset[row + 1] = write;
        }

        if (destination.Target.Length < write)
        {
            destination.Target = new ushort[write];
            destination.Weight = new int[write];
        }
        targets.AsSpan(0, write).CopyTo(destination.Target);
        weights.AsSpan(0, write).CopyTo(destination.Weight);
    }

    // Remove only edges with a two-edge witness in the original matrix. Each
    // witness edge has strictly smaller positive cost, so simultaneous removal
    // preserves every shortest distance. No all-pairs metric closure is needed.
    internal void Sparsify(int[] matrix, ReadOnlySpan<int> active) => Sparsify(matrix, active, _serialScratch);

    private void Sparsify(int[] matrix, ReadOnlySpan<int> active, BuildScratch scratch)
    {
        if (Avx2.IsSupported && active.Length >= 32 &&
            !matrix.AsSpan().ContainsAnyInRange((int)ushort.MaxValue, int.MaxValue - 1))
            SparsifyNarrow(matrix, active, scratch);
        else
            SparsifyWide(matrix, active, scratch);
    }

    private void SparsifyNarrow(int[] matrix, ReadOnlySpan<int> active, BuildScratch scratch)
    {
        scratch.EnsureWitnessCapacity(matrix.Length);
        var distance = scratch.WitnessScratch;
        var transpose = scratch.WitnessTranspose;
        for (int a = 0; a < _groups; a++)
            for (int b = 0; b < _groups; b++)
            {
                ushort value = (ushort)Math.Min(matrix[a * _groups + b], ushort.MaxValue);
                distance[a * _groups + b] = value;
                transpose[b * _groups + a] = value;
            }

        ref ushort rows = ref MemoryMarshal.GetArrayDataReference(distance);
        ref ushort columns = ref MemoryMarshal.GetArrayDataReference(transpose);
        foreach (int a in active)
            foreach (int b in active)
            {
                int row = a * _groups, index = row + b, weight = matrix[index];
                if (weight == int.MaxValue) continue;
                int column = b * _groups;
                var limit = Vector256.Create((ushort)weight);
                for (int k = 0; k < _groups; k += Vector256<ushort>.Count)
                {
                    // 65535 remains greater than every finite comparison limit,
                    // including when a finite sum saturates at that value.
                    var via = Avx2.AddSaturate(Vector256.LoadUnsafe(ref rows, (nuint)(row + k)),
                        Vector256.LoadUnsafe(ref columns, (nuint)(column + k)));
                    if (Avx2.MoveMask(Vector256.Equals(Avx2.Min(via, limit), via).AsSByte()) == 0) continue;
                    matrix[index] = int.MaxValue;
                    break;
                }
            }
    }

    private void SparsifyWide(int[] matrix, ReadOnlySpan<int> active, BuildScratch scratch)
    {
        // An entire 128x128 cluster at cost 31 is far below this finite sentinel.
        const int Infinity = int.MaxValue / 4;
        // Share scratch with the narrow path. Grow once if this graph needs wide values.
        scratch.EnsureWitnessCapacity(matrix.Length * 2);
        var distance = MemoryMarshal.Cast<ushort, int>(scratch.WitnessScratch.AsSpan());
        var transpose = MemoryMarshal.Cast<ushort, int>(scratch.WitnessTranspose.AsSpan());
        for (int a = 0; a < _groups; a++)
            for (int b = 0; b < _groups; b++)
            {
                int value = matrix[a * _groups + b];
                value = value == int.MaxValue ? Infinity : value;
                distance[a * _groups + b] = value;
                transpose[b * _groups + a] = value;
            }
        ref int rows = ref MemoryMarshal.GetReference(distance);
        ref int columns = ref MemoryMarshal.GetReference(transpose);
        foreach (int a in active)
            foreach (int b in active)
            {
                int index = a * _groups + b, weight = matrix[index];
                if (weight == int.MaxValue) continue;
                if (Vector256.IsHardwareAccelerated && active.Length >= 32)
                {
                    var limit = Vector256.Create(weight);
                    for (int k = 0; k < _groups; k += 8)
                    {
                        var via = Vector256.LoadUnsafe(ref rows, (nuint)(a * _groups + k))
                            + Vector256.LoadUnsafe(ref columns, (nuint)(b * _groups + k));
                        if (Vector256.ExtractMostSignificantBits(Vector256.LessThanOrEqual(via, limit)) == 0) continue;
                        matrix[index] = int.MaxValue;
                        break;
                    }
                }
                else
                    foreach (int k in active)
                        if (distance[a * _groups + k] + transpose[b * _groups + k] <= weight)
                        {
                            matrix[index] = int.MaxValue;
                            break;
                        }
            }
    }
}

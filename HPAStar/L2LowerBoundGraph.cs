using System.Numerics;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
using System.Runtime.InteropServices;

namespace HPAStar;

// Directed quotient of the actual L2 graph. Contracting spatial groups can only lower costs.
// Updates rebuild only affected CSR blocks, using a single reusable matrix per resolution.
internal sealed class L2LowerBoundGraph
{
    private readonly int _shift, _segments, _groups;
    private readonly int[] _matrix;
    private readonly bool[] _dirty;
    private bool _reverseDirty = true;
    private ushort[] _witnessScratch = [], _witnessTranspose = [];
    private readonly EdgeBlock _boundaryScratch;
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
        internal EdgeBlock(int groups) => Offset = new int[groups + 1];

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
        internal ClusterBlock(int groups) { Internal = new EdgeBlock(groups); Boundary = new EdgeBlock(groups); }
    }
    internal readonly ClusterBlock[] Blocks;
    private readonly bool _forward;
    internal readonly L2LowerBoundGraph? Guide;
    internal int GroupBits => 9 - _shift;
    internal int GroupMask => _groups - 1;
    internal readonly ushort[] NodeGroup;
    internal readonly int NodeCount;
    internal int GroupShift => _shift;
    internal long Revision { get; private set; }

    internal L2LowerBoundGraph(int clusterCount, int groupShift, bool forward = false)
    {
        if (groupShift < 2 || groupShift > 5) throw new ArgumentOutOfRangeException(nameof(groupShift));
        _shift = groupShift;
        _segments = 128 >> groupShift;
        _groups = 4 * _segments;
        NodeCount = clusterCount * _groups;
        NodeGroup = new ushort[clusterCount * 512];
        _boundaryScratch = new EdgeBlock(_groups);
        _forward = forward;
        Blocks = new ClusterBlock[clusterCount];
        for (int i = 0; i < clusterCount; i++) Blocks[i] = new ClusterBlock(_groups);
        if (groupShift == 2) Guide = new L2LowerBoundGraph(clusterCount, 3, true);
        _matrix = new int[_groups * _groups];
        _dirty = new bool[clusterCount];
        Array.Fill(_dirty, true);
    }

    internal void Invalidate(int cid)
    {
        Revision++;
        _dirty[cid] = true; _reverseDirty = true; Guide?.Invalidate(cid);
    }

    internal void Ensure(HpaStar2Level h) => Ensure(h, null);

    private void Ensure(HpaStar2Level h, bool[]? projectedFromFine)
    {
        if (!_reverseDirty) return;
        // Publish every changed mapping before rebuilding any incident boundary.
        for (int cid = 0; cid < Blocks.Length; cid++)
        {
            if (!_dirty[cid]) continue;
            var sc = h.L2Tables[cid];
            int nodeBase = cid * 512, groupBase = cid * _groups;
            for (int e = 0; e < sc.K; e++)
            {
                int side = BitOperations.TrailingZeroCount((uint)sc.Sides[e]);
                int offset = (side & 1) == 0 ? sc.Gx[e] - sc.X0 : sc.Gy[e] - sc.Y0;
                NodeGroup[nodeBase + e] = checked((ushort)(groupBase + side * _segments + (offset >> _shift)));
            }
        }
        for (int cid = 0; cid < Blocks.Length; cid++)
        {
            bool changed = _dirty[cid];
            for (int side = 0; side < 4 && !changed; side++)
            {
                int neighbour = h.NeighborCid2(cid, (Side)side);
                if (neighbour >= 0 && _dirty[neighbour]) changed = true;
            }
            if (!changed) continue;
            if (_dirty[cid] && (projectedFromFine == null || !projectedFromFine[cid]))
            {
                Array.Fill(_matrix, int.MaxValue);
                BuildMatrix(cid, h);
                RebuildInternalBlock(cid);
            }
            if (_forward) RebuildForwardBlock(cid, h);
            else RebuildReverseBlock(cid, h);
        }
        Guide?.Ensure(h, _dirty);
        Array.Clear(_dirty);
        _reverseDirty = false;
    }

    private void BuildMatrix(int cid, HpaStar2Level h)
    {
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
                if (weight < _matrix[index]) _matrix[index] = weight;
            }
        }
        // Coarse groups are unions of adjacent fine groups. Project the raw
        // minima before sparsification so the guide gets the same directed edges.
        Guide?.ProjectFineMatrix(cid, _matrix, present);
        SparsifyPresent(present);
    }

    private void ProjectFineMatrix(int cid, int[] fineMatrix, ReadOnlySpan<byte> finePresent)
    {
        int fineGroups = finePresent.Length;
        Span<byte> present = stackalloc byte[_groups];
        for (int a = 0; a < _groups; a++)
        {
            int fineA = a << 1;
            present[a] = (byte)(finePresent[fineA] | finePresent[fineA + 1]);
            int top = fineA * fineGroups, bottom = top + fineGroups;
            int row = a * _groups;
            for (int b = 0; b < _groups; b++)
            {
                int fineB = b << 1;
                int upper = Math.Min(fineMatrix[top + fineB], fineMatrix[top + fineB + 1]);
                int lower = Math.Min(fineMatrix[bottom + fineB], fineMatrix[bottom + fineB + 1]);
                _matrix[row + b] = a == b ? int.MaxValue : Math.Min(upper, lower);
            }
        }
        SparsifyPresent(present);
        RebuildInternalBlock(cid);
    }

    private void SparsifyPresent(ReadOnlySpan<byte> present)
    {
        Span<int> active = stackalloc int[_groups];
        int count = 0;
        for (int group = 0; group < _groups; group++)
            if (present[group] != 0) active[count++] = group;
        Sparsify(_matrix, active[..count]);
    }

    // Internal topology changes only in dirty clusters; neighbouring clusters
    // refresh their small boundary CSR without rescanning a dense local matrix.
    private void RebuildInternalBlock(int cid)
    {
        var block = Blocks[cid].Internal;
        var offsets = block.Offset;
        Array.Clear(offsets);
        int maximumWeight = 0;
        for (int a = 0; a < _groups; a++)
            for (int b = 0; b < _groups; b++)
            {
                int weight = _matrix[a * _groups + b];
                if (weight == int.MaxValue) continue;
                maximumWeight = Math.Max(maximumWeight, weight);
                offsets[(_forward ? a : b) + 1]++;
            }
        for (int i = 1; i < offsets.Length; i++) offsets[i] += offsets[i - 1];
        int edges = offsets[_groups], groupBase = cid * _groups;
        bool packed = maximumWeight <= EdgeBlock.MaxPackedWeight;
        if (packed)
        {
            block.Target = Array.Empty<ushort>();
            block.Weight = Array.Empty<int>();
            if (block.PackedInternal.Length < edges) block.PackedInternal = new uint[edges];
        }
        else
        {
            block.PackedInternal = Array.Empty<uint>();
            if (block.Target.Length < edges) { block.Target = new ushort[edges]; block.Weight = new int[edges]; }
        }
        for (int a = 0; a < _groups; a++)
            for (int b = 0; b < _groups; b++)
            {
                int weight = _matrix[a * _groups + b];
                if (weight == int.MaxValue) continue;
                int index = offsets[_forward ? a : b]++;
                int target = _forward ? b : a;
                if (packed) block.PackedInternal[index] = ((uint)weight << EdgeBlock.InternalTargetBits) | (uint)target;
                else
                {
                    block.Target[index] = checked((ushort)(groupBase + target));
                    block.Weight[index] = weight;
                }
            }
        for (int i = _groups; i > 0; i--) offsets[i] = offsets[i - 1];
        offsets[0] = 0;
    }

    private void RebuildForwardBlock(int cid, HpaStar2Level h)
    {
        var block = _boundaryScratch;
        var offsets = block.Offset;
        Array.Clear(offsets);
        int groupBase = cid * _groups, nodeBase = cid * 512;
        for (int i = 0; i < h.L2Tables[cid].K; i++)
        {
            long partners = h.BoundaryPartner[nodeBase + i];
            int group = NodeGroup[nodeBase + i] - groupBase;
            if ((int)partners >= 0) offsets[group + 1]++;
            if ((int)(partners >> 32) >= 0) offsets[group + 1]++;
        }
        for (int i = 1; i < offsets.Length; i++) offsets[i] += offsets[i - 1];
        int edges = offsets[_groups];
        if (block.Target.Length < edges) { block.Target = new ushort[edges]; block.Weight = new int[edges]; }
        for (int i = 0; i < h.L2Tables[cid].K; i++)
        {
            long partners = h.BoundaryPartner[nodeBase + i];
            AddForwardBoundary((int)partners, NodeGroup[nodeBase + i] - groupBase, h, block);
            AddForwardBoundary((int)(partners >> 32), NodeGroup[nodeBase + i] - groupBase, h, block);
        }
        for (int i = _groups; i > 0; i--) offsets[i] = offsets[i - 1];
        offsets[0] = 0;
        CopyUniqueBoundaryRows(block, Blocks[cid].Boundary);
    }

    private void AddForwardBoundary(int target, int group, HpaStar2Level h, EdgeBlock block)
    {
        if (target < 0) return;
        int pos = h.FlatPos2[target], index = block.Offset[group]++;
        block.Target[index] = NodeGroup[target];
        block.Weight[index] = h.Walk[(pos & 0xFFFF) * h.W + (pos >> 16)];
    }

    private void RebuildReverseBlock(int cid, HpaStar2Level h)
    {
        var block = _boundaryScratch;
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
    internal void Sparsify(int[] matrix, ReadOnlySpan<int> active)
    {
        if (Avx2.IsSupported && active.Length >= 32 &&
            !matrix.AsSpan().ContainsAnyInRange((int)ushort.MaxValue, int.MaxValue - 1))
            SparsifyNarrow(matrix, active);
        else
            SparsifyWide(matrix, active);
    }

    private void EnsureWitnessCapacity(int words)
    {
        if (_witnessScratch.Length >= words) return;
        _witnessScratch = new ushort[words];
        _witnessTranspose = new ushort[words];
    }

    private void SparsifyNarrow(int[] matrix, ReadOnlySpan<int> active)
    {
        EnsureWitnessCapacity(matrix.Length);
        var distance = _witnessScratch;
        var transpose = _witnessTranspose;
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

    private void SparsifyWide(int[] matrix, ReadOnlySpan<int> active)
    {
        // An entire 128x128 cluster at cost 31 is far below this finite sentinel.
        const int Infinity = int.MaxValue / 4;
        // Share scratch with the narrow path. Grow once if this graph needs wide values.
        EnsureWitnessCapacity(matrix.Length * 2);
        var distance = MemoryMarshal.Cast<ushort, int>(_witnessScratch.AsSpan());
        var transpose = MemoryMarshal.Cast<ushort, int>(_witnessTranspose.AsSpan());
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

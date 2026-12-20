using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace HPAStar;

// Per-query-context storage: concurrent readers never share heaps or destination distances.
// Uses metric-closed dense AVX2 relaxation with same-supercluster pruning, 4-byte packed
// radix links (key == Distance[id], no separate Key array), and same-bucket decrease-key skip.
internal sealed class L2LowerBoundSearch
{
    [StructLayout(LayoutKind.Sequential, Size = 4)]
    private struct LinkNode
    {
        internal short Next;
        internal short Prev;
    }

    internal readonly int[] Distance;
    // -2: settled, -1: unqueued, 0..31: radix bucket index.
    private readonly sbyte[] _bucket;
    private readonly byte[] _isEntry;
    private readonly LinkNode[] _links;
    private readonly int[] _heads = new int[32];
    private uint _nonempty;
    private int _last;
    private int _frontierBound;
    private int _count;
    private long _revision = -1;
    private int _goal = -1;
    private int _goalEntryCount;
    private int[] _goalEntries = Array.Empty<int>(), _goalDistances = Array.Empty<int>();
    private L2LowerBoundGraph? _graph;
    private int[] _blockStamp = Array.Empty<int>();
    private int _generation, _groupBits, _groupSize;
    internal int Computations { get; private set; }
    internal long Visits, Edges;

    internal L2LowerBoundSearch(int nodeCount)
    {
        Distance = new int[nodeCount];
        _bucket = new sbyte[nodeCount];
        _isEntry = new byte[nodeCount];
        _links = new LinkNode[nodeCount];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Bound(int group) =>
        Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_blockStamp), group >> _groupBits) == _generation &&
        Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_bucket), group) == -2
            ? Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(Distance), group)
            : _frontierBound;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void EnsureBlock(int id)
    {
        int block = id >> _groupBits;
        if (Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_blockStamp), block) != _generation)
            InitBlock(block);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private void InitBlock(int block)
    {
        int first = block << _groupBits;
        Distance.AsSpan(first, _groupSize).Fill(int.MaxValue);
        _bucket.AsSpan(first, _groupSize).Fill(-1);
        _blockStamp[block] = _generation;
    }

    internal void Prepare(L2LowerBoundGraph graph, InsDataL2 goal, int goalCell, long revision, InsDataL2? start = null)
    {
        bool reset = _revision != revision || _goal != goalCell || !ReferenceEquals(graph, _graph) ||
            _goalEntryCount != goal.ECount ||
            !goal.EIdx.AsSpan(0, goal.ECount).SequenceEqual(_goalEntries.AsSpan(0, _goalEntryCount)) ||
            !goal.Ed.AsSpan(0, goal.ECount).SequenceEqual(_goalDistances.AsSpan(0, _goalEntryCount));
        if (reset)
        {
            if (_goalEntries.Length < goal.ECount)
            {
                int capacity = (goal.ECount + 7) & ~7;
                _goalEntries = new int[capacity]; _goalDistances = new int[capacity];
            }
            _goalEntryCount = goal.ECount;
            goal.EIdx.AsSpan(0, goal.ECount).CopyTo(_goalEntries);
            goal.Ed.AsSpan(0, goal.ECount).CopyTo(_goalDistances);
            _groupBits = graph.GroupBits;
            _groupSize = 1 << _groupBits;
            if (_blockStamp.Length != graph.Blocks.Length) _blockStamp = new int[graph.Blocks.Length];
            if (_generation == int.MaxValue) { Array.Clear(_blockStamp); _generation = 0; }
            _generation++;
            _count = 0;
            _last = 0; _nonempty = 0; Array.Fill(_heads, -1);
            for (int i = 0; i < goal.ECount; i++)
                Relax(graph.NodeGroup[goal.Cid * 512 + goal.EIdx[i]], goal.Ed[i]);
        }
        // Requested entries belong to one supercluster with at most 128 groups.
        ulong requestedLow = 0, requestedHigh = 0;
        int requestedCluster = start?.Cid ?? -1, remaining = 0;
        bool reached = false;
        if (start != null)
            for (int i = 0; i < start.ECount; i++)
            {
                int group = graph.NodeGroup[start.Cid * 512 + start.EIdx[i]];
                if (_blockStamp[group >> _groupBits] == _generation && _bucket[group] == -2) { reached = true; continue; }
                int local = group & graph.GroupMask;
                ulong bit = 1UL << (local & 63);
                if (local < 64)
                {
                    if ((requestedLow & bit) != 0) continue;
                    requestedLow |= bit;
                }
                else
                {
                    if ((requestedHigh & bit) != 0) continue;
                    requestedHigh |= bit;
                }
                remaining++;
            }
        // One settled start group is enough to obtain a useful, consistent capped
        // bound. Settling every remote side of the start cluster wastes work.
        if (start != null) remaining = reached ? 0 : Math.Min(remaining, 1);
        bool advanced = false;
        bool perf = QueryContext2Level.PerfTicks;
        int groupBits = _groupBits;
        int groupMask = graph.GroupMask;
        int groupSize = _groupSize;
        var blocks = graph.Blocks;
        ref int distRef = ref MemoryMarshal.GetArrayDataReference(Distance);
        ref byte isEntryRef = ref MemoryMarshal.GetArrayDataReference(_isEntry);

        while (_count != 0 && (start == null || remaining != 0))
        {
            int u = Pop();
            if (perf) Visits++;
            advanced = true;
            int clusterIndex = u >> groupBits;
            int local = u & groupMask;
            if (clusterIndex == requestedCluster)
            {
                ulong mask = local < 64 ? requestedLow : requestedHigh;
                if ((mask & (1UL << (local & 63))) != 0) remaining--;
            }
            int du = Unsafe.Add(ref distRef, u);
            var cluster = blocks[clusterIndex];
            var internalBlock = cluster.Internal;
            int groupBase = u - local;

            var dense = internalBlock.DenseInternal;
            if (dense.Length != 0)
            {
                // Metric closure inside the supercluster guarantees that any node reached
                // via an internal edge cannot further improve any vertex in this supercluster.
                if (Unsafe.Add(ref isEntryRef, u) != 0 && internalBlock.HasDenseRow(local))
                {
                    if (perf) Edges += groupSize;
                    RelaxDenseInternal(dense, groupBase, local * groupSize, groupSize, du);
                }
            }
            else if (internalBlock.DenseInternalWide.Length != 0)
            {
                if (Unsafe.Add(ref isEntryRef, u) != 0 && internalBlock.HasDenseRow(local))
                {
                    if (perf) Edges += groupSize;
                    RelaxDenseInternalWide(internalBlock.DenseInternalWide, groupBase, local * groupSize, groupSize, du);
                }
            }
            else
            {
                // Fallback for manually populated non-closed blocks (unit tests).
                int first = internalBlock.Offset[local], end = internalBlock.Offset[local + 1];
                if (perf) Edges += end - first;
                var packed = internalBlock.PackedInternal;
                if (packed.Length != 0)
                {
                    for (int edge = first; edge < end; edge++)
                    {
                        uint value = packed[edge];
                        int target = groupBase | (int)(value & L2LowerBoundGraph.EdgeBlock.InternalTargetMask);
                        RelaxInitialized(target, du + (int)(value >> L2LowerBoundGraph.EdgeBlock.InternalTargetBits), 1);
                    }
                }
                else
                    for (int edge = first; edge < end; edge++)
                        RelaxInitialized(internalBlock.Target[edge], du + internalBlock.Weight[edge], 1);
            }

            uint single = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(cluster.SingleBoundary), local);
            if (single != 0)
            {
                if (single != uint.MaxValue)
                {
                    if (perf) Edges++;
                    Relax((int)(single & 0xFFFF), du + (int)(single >> 16));
                }
                else
                {
                    var boundary = cluster.Boundary;
                    int bFirst = boundary.Offset[local], bEnd = boundary.Offset[local + 1];
                    if (perf) Edges += bEnd - bFirst;
                    ref ushort bTargets = ref MemoryMarshal.GetArrayDataReference(boundary.Target);
                    ref int bWeights = ref MemoryMarshal.GetArrayDataReference(boundary.Weight);
                    for (int edge = bFirst; edge < bEnd; edge++)
                        Relax(Unsafe.Add(ref bTargets, edge), du + Unsafe.Add(ref bWeights, edge));
                }
            }
        }
        _frontierBound = _count == 0 ? int.MaxValue : (_heads[0] >= 0 ? _last : PeekKey());
        _graph = graph;
        _revision = revision;
        _goal = goalCell;
        if (reset || advanced) Computations++;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxDenseInternal(ushort[] dense, int groupBase, int rowOffset, int groupSize, int du)
    {
        ref ushort wRef = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(dense), rowOffset);
        ref int dRef = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(Distance), groupBase);
        if (Avx2.IsSupported && groupSize >= Vector256<int>.Count)
        {
            var vDu = Vector256.Create(du);
            var vInf = Vector256.Create((int)ushort.MaxValue);
            ref byte isEntryBase = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_isEntry), groupBase);
            ref sbyte bucketBase = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_bucket), groupBase);
            int last = _last;

            for (int j = 0; j < groupSize; j += 8)
            {
                var w = Avx2.ConvertToVector256Int32(Vector128.LoadUnsafe(ref wRef, (nuint)j));
                var valid = Vector256.LessThan(w, vInf);
                var cand = w + vDu;
                var old = Vector256.LoadUnsafe(ref dRef, (nuint)j);
                var improved = valid & Vector256.LessThan(cand, old);
                uint mask = Vector256.ExtractMostSignificantBits(improved);
                if (mask == 0) continue;

                Vector256.StoreUnsafe(Vector256.ConditionalSelect(improved, cand, old), ref dRef, (nuint)j);
                while (mask != 0)
                {
                    int lane = BitOperations.TrailingZeroCount(mask);
                    mask &= mask - 1;
                    int targetLocal = j + lane;
                    int nd = du + Unsafe.Add(ref wRef, targetLocal);
                    Unsafe.Add(ref isEntryBase, targetLocal) = 0;
                    System.Diagnostics.Debug.Assert(nd >= last);
                    int newBucket = 32 - BitOperations.LeadingZeroCount((uint)(nd ^ last));
                    int oldBucket = Unsafe.Add(ref bucketBase, targetLocal);
                    System.Diagnostics.Debug.Assert(oldBucket != -2);
                    if (newBucket != oldBucket)
                    {
                        int id = groupBase | targetLocal;
                        if (oldBucket >= 0) Unlink(id, oldBucket);
                        else _count++;
                        Link(id, newBucket);
                    }
                }
            }
        }
        else
        {
            for (int j = 0; j < groupSize; j++)
            {
                ushort w = Unsafe.Add(ref wRef, j);
                if (w != ushort.MaxValue)
                    RelaxInitialized(groupBase | j, du + w, 0);
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxDenseInternalWide(int[] dense, int groupBase, int rowOffset, int groupSize, int du)
    {
        ref int wRef = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(dense), rowOffset);
        ref int dRef = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(Distance), groupBase);
        if (Vector256.IsHardwareAccelerated && groupSize >= Vector256<int>.Count)
        {
            var vDu = Vector256.Create(du);
            var vInf = Vector256.Create(int.MaxValue);
            for (int j = 0; j < groupSize; j += 8)
            {
                var w = Vector256.LoadUnsafe(ref wRef, (nuint)j);
                var valid = Vector256.LessThan(w, vInf);
                var cand = (w & valid) + vDu;
                var old = Vector256.LoadUnsafe(ref dRef, (nuint)j);
                uint mask = Vector256.ExtractMostSignificantBits(valid & Vector256.LessThan(cand, old));
                while (mask != 0)
                {
                    int lane = BitOperations.TrailingZeroCount(mask);
                    mask &= mask - 1;
                    int targetLocal = j + lane;
                    RelaxInitialized(groupBase | targetLocal, du + Unsafe.Add(ref wRef, targetLocal), 0);
                }
            }
        }
        else
        {
            for (int j = 0; j < groupSize; j++)
            {
                int w = Unsafe.Add(ref wRef, j);
                if (w != int.MaxValue)
                    RelaxInitialized(groupBase | j, du + w, 0);
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Relax(int id, int distance)
    {
        EnsureBlock(id);
        RelaxInitialized(id, distance, 1);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxInitialized(int id, int distance, byte isEntry)
    {
        ref int distSlot = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(Distance), id);
        if (distance >= distSlot) return;
        distSlot = distance;
        Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_isEntry), id) = isEntry;
        System.Diagnostics.Debug.Assert(distance >= _last);
        int newBucket = 32 - BitOperations.LeadingZeroCount((uint)(distance ^ _last));
        int oldBucket = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_bucket), id);
        System.Diagnostics.Debug.Assert(oldBucket != -2);
        if (newBucket != oldBucket)
        {
            if (oldBucket >= 0) Unlink(id, oldBucket);
            else _count++;
            Link(id, newBucket);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Link(int id, int bucket)
    {
        ref LinkNode linksRef = ref MemoryMarshal.GetArrayDataReference(_links);
        ref int headSlot = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_heads), bucket);
        int head = headSlot;
        ref LinkNode node = ref Unsafe.Add(ref linksRef, id);
        node.Prev = -1;
        node.Next = (short)head;
        if (head >= 0) Unsafe.Add(ref linksRef, head).Prev = (short)id;
        headSlot = id;
        Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_bucket), id) = (sbyte)bucket;
        _nonempty |= 1u << bucket;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Unlink(int id, int bucket)
    {
        ref LinkNode linksRef = ref MemoryMarshal.GetArrayDataReference(_links);
        ref LinkNode node = ref Unsafe.Add(ref linksRef, id);
        int previous = node.Prev, next = node.Next;
        if (previous < 0)
        {
            Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_heads), bucket) = next;
            if (next < 0) _nonempty &= ~(1u << bucket);
        }
        else Unsafe.Add(ref linksRef, previous).Next = (short)next;
        if (next >= 0) Unsafe.Add(ref linksRef, next).Prev = (short)previous;
    }

    private int PeekKey()
    {
        ref int headsRef = ref MemoryMarshal.GetArrayDataReference(_heads);
        if (headsRef >= 0) return _last;
        int bucket = BitOperations.TrailingZeroCount(_nonempty);
        ref int bucketHead = ref Unsafe.Add(ref headsRef, bucket);
        int head = bucketHead, minimum = int.MaxValue;
        ref LinkNode linksRef = ref MemoryMarshal.GetArrayDataReference(_links);
        ref int distRef = ref MemoryMarshal.GetArrayDataReference(Distance);
        for (int id = head; id >= 0;)
        {
            int d = Unsafe.Add(ref distRef, id);
            if (d < minimum) minimum = d;
            id = Unsafe.Add(ref linksRef, id).Next;
        }
        _last = minimum;
        bucketHead = -1; _nonempty &= ~(1u << bucket);
        ref sbyte bucketRef = ref MemoryMarshal.GetArrayDataReference(_bucket);
        while (head >= 0)
        {
            ref LinkNode n = ref Unsafe.Add(ref linksRef, head);
            int next = n.Next;
            int dst = 32 - BitOperations.LeadingZeroCount((uint)(Unsafe.Add(ref distRef, head) ^ minimum));
            ref int dstHeadSlot = ref Unsafe.Add(ref headsRef, dst);
            int dstHead = dstHeadSlot;
            n.Prev = -1;
            n.Next = (short)dstHead;
            if (dstHead >= 0) Unsafe.Add(ref linksRef, dstHead).Prev = (short)head;
            dstHeadSlot = head;
            Unsafe.Add(ref bucketRef, head) = (sbyte)dst;
            _nonempty |= 1u << dst;
            head = next;
        }
        return minimum;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int Pop()
    {
        int id = _heads[0];
        if (id < 0)
        {
            PeekKey();
            id = _heads[0];
        }
        Unlink(id, 0);
        Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_bucket), id) = -2;
        _count--;
        return id;
    }
}

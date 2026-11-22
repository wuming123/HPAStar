using System.Numerics;
using System.Runtime.CompilerServices;

namespace HPAStar;

// Per-query-context storage: concurrent readers never share heaps or destination distances.
internal sealed class L2LowerBoundSearch
{
    internal readonly int[] Distance;
    private readonly sbyte[] _bucket;
    // -1 sentinel and group ids 0..32767 fit signed 16-bit links.
    private readonly short[] _next, _previous;
    private readonly int[] _key;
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
    private L2LowerBoundSearch? _guideSearch;
    private L2LowerBoundSearch? _potentialGuide;
    private int _potentialCap, _potentialShift;
    private int[] _potentialCache = Array.Empty<int>(), _potentialStamp = Array.Empty<int>();
    private int[] _blockStamp = Array.Empty<int>();
    private int _generation, _groupBits, _groupSize;
    private int _maximumSettled;
    internal int Computations { get; private set; }
    internal long Visits, Edges;
    internal long GuideVisits => _guideSearch?.Visits ?? 0;

    internal L2LowerBoundSearch(int nodeCount)
    {
        Distance = new int[nodeCount];
        _bucket = new sbyte[nodeCount];
        _next = new short[nodeCount];
        _previous = new short[nodeCount];
        _key = new int[nodeCount];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int Bound(int group) => _blockStamp[group >> _groupBits] == _generation && _bucket[group] == -2
        ? Distance[group]
        : _frontierBound == int.MaxValue ? int.MaxValue
        : Math.Max(0, _frontierBound - Potential(group));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int Potential(int id)
    {
        if (_potentialGuide == null) return 0;
        int group = id >> _potentialShift;
        EnsurePotentialBlock(id >> _groupBits);
        return _potentialCache[group];
    }

    private void EnsurePotentialBlock(int block)
    {
        if (_potentialStamp[block] == _generation) return;
        int first = block << _potentialGuide!._groupBits;
        if (_potentialGuide._potentialGuide == null && _potentialGuide._blockStamp[block] != _potentialGuide._generation)
            _potentialCache.AsSpan(first, _potentialGuide._groupSize).Fill(_potentialCap);
        else
            for (int i = first; i < first + _potentialGuide._groupSize; i++)
                _potentialCache[i] = Math.Min(_potentialCap, _potentialGuide.Bound(i));
        _potentialStamp[block] = _generation;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void EnsureBlock(int id)
    {
        int block = id >> _groupBits;
        if (_blockStamp[block] == _generation) return;
        int first = block << _groupBits;
        Distance.AsSpan(first, _groupSize).Fill(int.MaxValue);
        _bucket.AsSpan(first, _groupSize).Fill(-1);
        _blockStamp[block] = _generation;
        if (_potentialGuide != null) EnsurePotentialBlock(block);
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
            if (graph.Guide != null && start != null)
            {
                var guide = graph.Guide;
                _guideSearch ??= new L2LowerBoundSearch(guide.NodeCount);
                // Distances FROM the start form a consistent potential for the
                // reverse search. All fine groups nest inside exactly one coarse group.
                _guideSearch._revision = -1;
                _guideSearch.Prepare(guide, start, goalCell, revision, goal);
                _potentialGuide = _guideSearch;
                if (_potentialCache.Length != guide.NodeCount)
                {
                    _potentialCache = new int[guide.NodeCount];
                    _potentialStamp = new int[guide.Blocks.Length];
                }
                _potentialShift = guide.GroupShift - graph.GroupShift;
                _potentialCap = _guideSearch._frontierBound == int.MaxValue
                    ? _guideSearch._maximumSettled : _guideSearch._frontierBound;
            }
            else _potentialGuide = null;
            _groupBits = graph.GroupBits;
            _groupSize = 1 << _groupBits;
            if (_blockStamp.Length != graph.Blocks.Length) _blockStamp = new int[graph.Blocks.Length];
            if (_generation == int.MaxValue) { Array.Clear(_blockStamp); Array.Clear(_potentialStamp); _generation = 0; }
            _generation++;
            _count = 0;
            _last = 0; _nonempty = 0; Array.Fill(_heads, -1);
            _maximumSettled = 0;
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
        while (_count != 0 && (start == null || remaining != 0))
        {
            int u = Pop();
            if (QueryContext2Level.PerfTicks) Visits++;
            advanced = true;
            int clusterIndex = u >> graph.GroupBits;
            if (clusterIndex == requestedCluster)
            {
                int group = u & graph.GroupMask;
                ulong mask = group < 64 ? requestedLow : requestedHigh;
                if ((mask & (1UL << (group & 63))) != 0) remaining--;
            }
            int du = Distance[u];
            _maximumSettled = Math.Max(_maximumSettled, du);
            var cluster = graph.Blocks[clusterIndex];
            var block = cluster.Internal;
            int local = u & graph.GroupMask;
            int first = block.Offset[local], end = block.Offset[local + 1];
            if (QueryContext2Level.PerfTicks) Edges += end - first;
            var packed = block.PackedInternal;
            if (packed.Length != 0)
            {
                int groupBase = u - local;
                for (int edge = first; edge < end; edge++)
                {
                    uint value = packed[edge];
                    int target = groupBase | (int)(value & L2LowerBoundGraph.EdgeBlock.InternalTargetMask);
                    RelaxInitialized(target, du + (int)(value >> L2LowerBoundGraph.EdgeBlock.InternalTargetBits));
                }
            }
            else
                for (int edge = first; edge < end; edge++)
                    RelaxInitialized(block.Target[edge], du + block.Weight[edge]);
            block = cluster.Boundary;
            if (QueryContext2Level.PerfTicks) Edges += block.Offset[local + 1] - block.Offset[local];
            for (int edge = block.Offset[local]; edge < block.Offset[local + 1]; edge++)
                Relax(block.Target[edge], du + block.Weight[edge]);
        }
        // With consistent potential p, heap keys are d + p. An unsettled node's
        // bound is max(0, minKey - p[node]); settled nodes retain exact d. This
        // remains admissible AND consistent, including across the settled frontier.
        _frontierBound = _count == 0 ? int.MaxValue : PeekKey();
        _graph = graph;
        _revision = revision;
        _goal = goalCell;
        if (reset || advanced) Computations++;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Relax(int id, int distance)
    {
        EnsureBlock(id);
        RelaxInitialized(id, distance);
    }

    // Internal CSR targets share the popped node's already initialized block.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxInitialized(int id, int distance)
    {
        if (distance >= Distance[id]) return;
        Distance[id] = distance;
        int bucket = _bucket[id];
        System.Diagnostics.Debug.Assert(bucket != -2);
        if (bucket >= 0) Unlink(id, bucket);
        else _count++;
        int key = distance + (_potentialGuide == null ? 0 : _potentialCache[id >> _potentialShift]);
        System.Diagnostics.Debug.Assert(key >= _last);
        _key[id] = key;
        Link(id, 32 - BitOperations.LeadingZeroCount((uint)(key ^ _last)));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Link(int id, int bucket)
    {
        int head = _heads[bucket];
        _previous[id] = -1; _next[id] = (short)head;
        if (head >= 0) _previous[head] = (short)id;
        _heads[bucket] = id; _bucket[id] = (sbyte)bucket;
        _nonempty |= 1u << bucket;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Unlink(int id, int bucket)
    {
        int previous = _previous[id], next = _next[id];
        if (previous < 0) _heads[bucket] = next;
        else _next[previous] = (short)next;
        if (next >= 0) _previous[next] = (short)previous;
        if (_heads[bucket] < 0) _nonempty &= ~(1u << bucket);
    }

    // Consistent potentials make keys monotone. An indexed radix queue needs
    // neither duplicate entries nor logarithmic sift operations on each decrease.
    private int PeekKey()
    {
        if (_heads[0] >= 0) return _last;
        int bucket = BitOperations.TrailingZeroCount(_nonempty);
        int head = _heads[bucket], minimum = int.MaxValue;
        for (int id = head; id >= 0; id = _next[id]) minimum = Math.Min(minimum, _key[id]);
        _last = minimum;
        _heads[bucket] = -1; _nonempty &= ~(1u << bucket);
        while (head >= 0)
        {
            int next = _next[head];
            Link(head, 32 - BitOperations.LeadingZeroCount((uint)(_key[head] ^ _last)));
            head = next;
        }
        return _last;
    }

    private int Pop()
    {
        PeekKey();
        int id = _heads[0];
        Unlink(id, 0); _bucket[id] = -2; _count--;
        return id;
    }
}

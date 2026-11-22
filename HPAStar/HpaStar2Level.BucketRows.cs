using System.Numerics;
using System.Runtime.CompilerServices;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    // A pending distance is at most MaxEdgeCost ahead of the last popped
    // distance. Store its bucket modulo Capacity and keep the exact (distance,
    // flat vertex) pop order of the general heap.
    private sealed class L2BucketQueue
    {
        private const int Capacity = 2048;
        internal const int MaxEdgeCost = Capacity - 1;
        private readonly short[] _heads = new short[Capacity];
        private readonly ulong[] _occupied = new ulong[Capacity / 64];
        private short[] _next = [], _previous = [];
        private bool[] _canExpand = [];
        private ulong _occupiedWords;
        private int _distance;
        internal int Count { get; private set; }

        internal void Reset(int nodeCapacity, bool[] canExpand, int root)
        {
            if (_next.Length < nodeCapacity)
            {
                _next = new short[nodeCapacity];
                _previous = new short[nodeCapacity];
            }
            Array.Fill(_heads, (short)-1);
            Array.Clear(_occupied);
            _occupiedWords = 0;
            _distance = 0;
            Count = 1;
            _canExpand = canExpand;
            Insert(root, 0);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal void Set(int vertex, int distance, int previousDistance)
        {
            // An entrance without a local boundary partner is only reached by
            // an intra-L1 edge. The same-L1 pruning already skips its expansion.
            if (!_canExpand[vertex]) return;
            if (previousDistance == int.MaxValue) Count++;
            else Remove(vertex, previousDistance & MaxEdgeCost);
            Insert(vertex, distance & MaxEdgeCost);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void Insert(int vertex, int slot)
        {
            int head = _heads[slot];
            _heads[slot] = (short)vertex;
            _previous[vertex] = -1;
            _next[vertex] = (short)head;
            if (head >= 0)
                _previous[head] = (short)vertex;
            else
            {
                _occupied[slot >> 6] |= 1UL << (slot & 63);
                _occupiedWords |= 1UL << (slot >> 6);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void Remove(int vertex, int slot)
        {
            int previous = _previous[vertex], next = _next[vertex];
            if (previous >= 0) _next[previous] = (short)next;
            else _heads[slot] = (short)next;
            if (next >= 0) _previous[next] = (short)previous;
            else if (previous < 0)
            {
                int word = slot >> 6;
                ulong remaining = _occupied[word] & ~(1UL << (slot & 63));
                _occupied[word] = remaining;
                if (remaining == 0) _occupiedWords &= ~(1UL << word);
            }
        }

        internal int Pop(out int distance)
        {
            int slot = _distance & MaxEdgeCost;
            int vertex = _heads[slot];
            if (vertex < 0)
            {
                int word = slot >> 6;
                ulong candidates = _occupied[word] & (ulong.MaxValue << (slot & 63));
                if (candidates == 0)
                {
                    ulong laterWords = _occupiedWords & (ulong.MaxValue << (word + 1));
                    word = BitOperations.TrailingZeroCount(laterWords != 0 ? laterWords : _occupiedWords);
                    candidates = _occupied[word];
                }
                int nextSlot = (word << 6) + BitOperations.TrailingZeroCount(candidates);
                _distance += (nextSlot - slot) & MaxEdgeCost;
                slot = nextSlot;
                vertex = _heads[slot];
            }
            for (int next = _next[vertex]; next >= 0; next = _next[next])
                vertex = Math.Min(vertex, next);
            Remove(vertex, slot);
            distance = _distance;
            Count--;
            return vertex;
        }
    }

    private static bool L2EdgesFitBuckets(L2BuildGraph graph, int totalL1)
    {
        // Boundary edges pay a single cell weight (at most 31).
        for (int first = 0; first < totalL1;)
        {
            var table = graph.Tables[first];
            if (table.Dist.AsSpan(0, table.K * table.K)
                .ContainsAnyInRange((ushort)(L2BucketQueue.MaxEdgeCost + 1), (ushort)(ushort.MaxValue - 1)))
                return false;
            first += table.K;
        }
        if (graph.BucketExpandable.Length < totalL1)
            graph.BucketExpandable = new bool[graph.Tables.Length];
        var partners = graph.Partners;
        for (int u = 0; u < totalL1; u++)
        {
            int p = u * 4;
            graph.BucketExpandable[u] = partners[p] >= 0 || partners[p + 1] >= 0 ||
                partners[p + 2] >= 0 || partners[p + 3] >= 0;
        }
        return true;
    }
}

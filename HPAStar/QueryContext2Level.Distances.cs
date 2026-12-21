using System.Numerics;

namespace HPAStar;

public sealed partial class QueryContext2Level
{
    private sealed class LocalDistanceCache
    {
        internal int Cid = -1, Cell;
        internal long Revision, Used;
        internal readonly ushort[] Values = new ushort[128];
    }
    private LocalDistanceCache[]? _localDistances;
    private long _localDistanceClock;

    internal ReadOnlySpan<ushort> EntranceDistances(L1ClusterTable table, int cell)
    {
        if (table.K == 0) return ReadOnlySpan<ushort>.Empty;
        if (_localDistances is null)
        {
            var rows = new LocalDistanceCache[8];
            for (int i = 0; i < rows.Length; i++) rows[i] = new LocalDistanceCache();
            _localDistances = rows;
        }
        long revision = _h.L1DistanceRevision[table.Cid];
        var victim = _localDistances[0];
        foreach (var row in _localDistances)
        {
            if (row.Cid == table.Cid && row.Cell == cell && row.Revision == revision)
            { row.Used = ++_localDistanceClock; return row.Values.AsSpan(0, table.K); }
            if (row.Used < victim.Used) victim = row;
        }
        FillLocalDistances(table, cell, victim.Values);
        victim.Cid = table.Cid; victim.Cell = cell; victim.Revision = revision;
        victim.Used = ++_localDistanceClock;
        return victim.Values.AsSpan(0, table.K);
    }

    // Positive integer costs <=31 permit a bounded ordered Dial queue. Storage is local
    // to this query and the endpoint cache stores only K distances, not a whole flow field.
    private void FillLocalDistances(L1ClusterTable table, int cell, Span<ushort> result)
    {
        int width = table.X1 - table.X0, height = table.Y1 - table.Y0, area = width * height;
        if (table.IsOpenUniform)
        {
            int x = cell % width, y = cell / width;
            for (int e = 0; e < table.K; e++)
                result[e] = (ushort)(table.UniformCost * (Math.Abs(x - table.Lx[e]) + Math.Abs(y - table.Ly[e])));
            return;
        }
        if (table.K <= 4 && TryReadSmallEntranceDistances(table, cell, width, area, result))
            return;

        Span<ushort> distance = stackalloc ushort[1024]; distance[..area].Fill(ushort.MaxValue);
        if (table.UniformCost != 0)
        {
            FillUniformLocalDistances(table, cell, width, distance);
            ExtractEntranceDistances(table, cell, width, distance, result);
            return;
        }
        Span<ulong> buckets = stackalloc ulong[512]; buckets.Clear();
        Span<uint> masks = stackalloc uint[32]; masks.Clear();
        distance[cell] = 0; buckets[cell >> 6] = 1UL << (cell & 63); masks[0] = 1u << (cell >> 6);
        uint slotMask = 1u;
        int pending = 1, current = 0;
        while (pending > 0)
        {
            int slot = current & 31;
            if (masks[slot] == 0)
            {
                current += BitOperations.TrailingZeroCount(BitOperations.RotateRight(slotMask, slot));
                slot = current & 31;
            }
            int word = BitOperations.TrailingZeroCount(masks[slot]), index = slot * 16 + word;
            ulong bits = buckets[index]; int u = word * 64 + BitOperations.TrailingZeroCount(bits);
            buckets[index] = bits & (bits - 1);
            if (buckets[index] == 0)
            {
                uint wm = masks[slot] & ~(1u << word);
                masks[slot] = wm;
                if (wm == 0) slotMask &= ~(1u << slot);
            }
            pending--;
            int directions = table.LocalDirections[u];
            if ((directions & 1) != 0) RelaxLocalDistance(table, u + 1, current, distance, buckets, masks, ref slotMask, ref pending);
            if ((directions & 2) != 0) RelaxLocalDistance(table, u - 1, current, distance, buckets, masks, ref slotMask, ref pending);
            if ((directions & 4) != 0) RelaxLocalDistance(table, u + width, current, distance, buckets, masks, ref slotMask, ref pending);
            if ((directions & 8) != 0) RelaxLocalDistance(table, u - width, current, distance, buckets, masks, ref slotMask, ref pending);
        }
        ExtractEntranceDistances(table, cell, width, distance, result);
    }

    private static bool TryReadSmallEntranceDistances(
        L1ClusterTable table, int cell, int width, int area, Span<ushort> result)
    {
        ReadOnlySpan<int> deltas = stackalloc int[4] { -width, 1, width, -1 };
        var flow = table.NibbleFlowField;
        var costs = table.LocalCosts;
        // Bound the combined chain walk before falling back to one local search.
        int budget = area / 4;
        for (int entrance = 0; entrance < table.K; entrance++)
        {
            int row = entrance * area;
            int current = cell, cost = 0;
            while (true)
            {
                int index = row + current;
                int nibble = (flow[index >> 1] >> ((index & 1) << 2)) & 15;
                if (nibble == 5) break;
                if (nibble == 0 && current == cell)
                {
                    cost = ushort.MaxValue;
                    break;
                }
                if ((uint)(nibble - 1) >= 4 || budget-- == 0) return false;
                // The stored parents lead back to the entrance. Charge each
                // visited cell except that entrance to get the forward cost.
                cost += costs[current];
                current += deltas[nibble - 1];
            }
            result[entrance] = (ushort)cost;
        }
        return true;
    }

    private static void ExtractEntranceDistances(L1ClusterTable table, int cell, int width,
        ReadOnlySpan<ushort> distance, Span<ushort> result)
    {
        int rootCost = table.LocalCosts[cell];
        for (int e = 0; e < table.K; e++)
        {
            int target = table.Ly[e] * width + table.Lx[e];
            int value = distance[target];
            // d(entry,cell) = d(cell,entry) + cost(cell) - cost(entry).
            result[e] = value == ushort.MaxValue ? ushort.MaxValue : (ushort)(value + rootCost - table.Dist[e * table.K + e]);
        }
    }

    private static void FillUniformLocalDistances(L1ClusterTable table, int cell, int width, Span<ushort> distance)
    {
        Span<ushort> queue = stackalloc ushort[1024];
        int head = 0, tail = 1;
        queue[0] = (ushort)cell; distance[cell] = 0;
        while (head < tail)
        {
            int u = queue[head++], mask = table.LocalDirections[u];
            ushort next = (ushort)(distance[u] + table.UniformCost);
            if ((mask & 1) != 0) VisitUniformLocal(u + 1, next, distance, queue, ref tail);
            if ((mask & 2) != 0) VisitUniformLocal(u - 1, next, distance, queue, ref tail);
            if ((mask & 4) != 0) VisitUniformLocal(u + width, next, distance, queue, ref tail);
            if ((mask & 8) != 0) VisitUniformLocal(u - width, next, distance, queue, ref tail);
        }
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    private static void VisitUniformLocal(int cell, ushort next, Span<ushort> distance, Span<ushort> queue, ref int tail)
    {
        if (distance[cell] != ushort.MaxValue) return;
        distance[cell] = next; queue[tail++] = (ushort)cell;
    }

    private static void RelaxLocalDistance(L1ClusterTable table, int cell, int current,
        Span<ushort> distance, Span<ulong> buckets, Span<uint> masks, ref uint slotMask, ref int pending)
    {
        // All edges entering a cell pay its cell cost, so the first popped
        // predecessor supplies the final distance.
        ref ushort old = ref distance[cell];
        if (old != ushort.MaxValue) return;
        int next = current + table.LocalCosts[cell];
        int word = cell >> 6; ulong bit = 1UL << (cell & 63);
        int newSlot = next & 31;
        buckets[newSlot * 16 + word] |= bit; masks[newSlot] |= 1u << word; slotMask |= 1u << newSlot;
        old = (ushort)next; pending++;
    }
}

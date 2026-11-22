namespace HPAStar;

public sealed partial class HpaStar2Level
{
    /// <summary>Table-array payload only; excludes object headers, scratch, query contexts and native memory.
    /// Call outside Build/ApplyUpdates, as with navigation queries.</summary>
    public TableStorageStatistics GetTableStorageStatistics()
    {
        long l1 = 0, l1Capacity = 0, l2 = 0, l2Capacity = 0, l1Spare = 0;
        if (L1Tables != null)
            foreach (var t in L1Tables)
            {
                long cells = (long)t.K * t.Area;
                l1 += 12L * t.K + 128 + 2L * t.K * t.K + (t.IsOpenUniform ? 0 : (cells + 1) / 2)
                    + (t.K > 0 ? 2L * t.Area : 0);
                l1Capacity += t.BufferBytes;
            }
        if (L2Tables != null)
            foreach (var t in L2Tables)
            {
                l2 += 31L * t.K + 1096 + 4L * t.TotalL1Nodes + (long)t.AdjacencyElementBytes * t.AdjOffset[t.K]
                    + (t.DistanceElementBytes + sizeof(short)) * (long)t.K * t.TotalL1Nodes;
                l2Capacity += t.BufferBytes;
            }
        foreach (var t in _l1TablePool) l1Spare += t.BufferBytes;
        return new(l1, l1Capacity, l2, l2Capacity, l1Spare, RetainedL2SpareBytes);
    }

    /// <summary>Repack logical table prefixes and release spare tables during a maintenance
    /// phase. This allocates copies; do not call every frame or concurrently with queries/updates.
    /// Does not force GC or release query contexts and computation scratch.</summary>
    public void TrimTableStorage()
    {
        static T[] Trim<T>(T[] data, int count) => data.Length == count ? data : data.AsSpan(0, count).ToArray();
        if (L1Tables != null)
            foreach (var t in L1Tables)
            {
                int cells = t.K * t.Area;
                t.Lx = Trim(t.Lx, t.K); t.Ly = Trim(t.Ly, t.K);
                t.Sides = Trim(t.Sides, t.K); t.Offs = Trim(t.Offs, t.K);
                t.Gx = Trim(t.Gx, t.K); t.Gy = Trim(t.Gy, t.K);
                t.Dist = Trim(t.Dist, t.K * t.K);
                t.NibbleFlowField = Trim(t.NibbleFlowField, t.IsOpenUniform ? 0 : (cells + 1) / 2);
                t.LocalCosts = Trim(t.LocalCosts, t.K == 0 ? 0 : t.Area);
                t.LocalDirections = Trim(t.LocalDirections, t.K == 0 ? 0 : t.Area);
            }
        if (L2Tables != null)
            foreach (var t in L2Tables)
            {
                if (t.CompactDistances.Length != 0)
                    t.CompactDistances = Trim(t.CompactDistances, t.K * t.TotalL1Nodes);
                else
                    t.L2ToL1DistT = Trim(t.L2ToL1DistT, t.K * t.TotalL1Nodes);
                t.L2ToL1Parent = Trim(t.L2ToL1Parent, t.K * t.TotalL1Nodes);
                int edges = t.AdjOffset[t.K];
                t.AdjOffset = Trim(t.AdjOffset, t.K + 1);
                if (t.PackedAdjacency.Length != 0)
                    t.PackedAdjacency = Trim(t.PackedAdjacency, edges);
                else
                {
                    t.AdjTarget = Trim(t.AdjTarget, edges);
                    t.AdjWeight = Trim(t.AdjWeight, edges);
                }
            }
        _l1TablePool.Clear();
        lock (_l2PoolLock) { _l2Spares.Clear(); _l2SpareBytes = 0; }
    }
    public PathStorageOptions StorageOptions { get; }
    private readonly List<L2SuperClusterTable> _l2Spares = new();
    private long _l2SpareBytes;
    public long RetainedL2SpareBytes { get { lock (_l2PoolLock) return _l2SpareBytes; } }

    private L2SuperClusterTable RentL2Table(int cid)
    {
        lock (_l2PoolLock)
        {
            if (_l2Spares.Count == 0) return new L2SuperClusterTable();
            int i = -1;
            for (int candidate = 0; candidate < _l2Spares.Count; candidate++)
                if (_l2Spares[candidate].Cid == cid) { i = candidate; break; }
            // Keep warm tables for their own clusters while there is room. Otherwise
            // taking the last unrelated table causes repeated growth on every edit.
            if (i < 0 && _l2SpareBytes < StorageOptions.L2SpareBudgetBytes / 4 * 3)
                return new L2SuperClusterTable();
            if (i < 0)
            {
                int required = EstimateL2DistanceCount(cid), bestCapacity = int.MaxValue, largest = 0;
                for (int candidate = 0; candidate < _l2Spares.Count; candidate++)
                {
                    int capacity = _l2Spares[candidate].DistanceCapacity;
                    if (capacity > _l2Spares[largest].DistanceCapacity) largest = candidate;
                    if (capacity >= required && capacity < bestCapacity)
                    { i = candidate; bestCapacity = capacity; }
                }
                if (i < 0) i = largest;
            }
            var table = _l2Spares[i];
            _l2Spares.RemoveAt(i);
            _l2SpareBytes -= table.BufferBytes;
            return table;
        }
    }

    private int EstimateL2DistanceCount(int cid)
    {
        var (x0, y0, x1, y1) = ClusterBounds2(cid);
        int total = 0, boundary = 0;
        for (int cy = y0 >> 5; cy <= (y1 - 1) >> 5; cy++)
            for (int cx = x0 >> 5; cx <= (x1 - 1) >> 5; cx++)
            {
                var t = L1Tables[cy * Ncx1 + cx]; total += t.K;
                for (int e = 0; e < t.K; e++)
                {
                    int sides = t.Sides[e], x = t.Gx[e], y = t.Gy[e];
                    if (((sides & 1) != 0 && y == y0 && y0 > 0)
                        || ((sides & 2) != 0 && x == x1 - 1 && x1 < W)
                        || ((sides & 4) != 0 && y == y1 - 1 && y1 < H)
                        || ((sides & 8) != 0 && x == x0 && x0 > 0)) boundary++;
                }
            }
        return total * boundary;
    }

    private void ReturnL2Table(L2SuperClusterTable table)
    {
        long bytes = table.BufferBytes, budget = StorageOptions.L2SpareBudgetBytes;
        if (bytes > budget) return;
        lock (_l2PoolLock)
        {
            while (_l2Spares.Count > 0 && _l2SpareBytes + bytes > budget)
            {
                int largest = 0;
                for (int i = 1; i < _l2Spares.Count; i++)
                    if (_l2Spares[i].BufferBytes > _l2Spares[largest].BufferBytes) largest = i;
                _l2SpareBytes -= _l2Spares[largest].BufferBytes;
                _l2Spares.RemoveAt(largest);
            }
            _l2Spares.Add(table);
            _l2SpareBytes += bytes;
        }
    }
}

public readonly record struct TableStorageStatistics(long L1ActiveBytes, long L1CapacityBytes,
    long L2ActiveBytes, long L2CapacityBytes, long L1SpareBytes, long L2SpareBytes);

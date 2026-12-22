using System.Numerics;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    // Stable identity is (L1 cluster, local cell), independent of compact entrance indices.
    // Only temporary maps use stable identities; persistent matrices remain compact.
    private void PrepareL2Repair(L2SuperClusterTable sc, L2SuperClusterTable previous,
        L2BuildGraph graph, L1ClusterTable[] oldTables, int x0, int y0, int x1, int y1, bool sameIndices = false)
    {
        // Allow multi-cluster remapped repair up to 5 changed L1 clusters; the per-row
        // repairLimit (total / 4) automatically falls back to full-row search when heavily disrupted.
        int changedLocalMask = 0, changedClusters = 0;
        int width = x1 - x0 + 1, numLocal = width * (y1 - y0 + 1);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
            {
                int cid = y * Ncx1 + x;
                if (ReferenceEquals(L1Tables[cid], oldTables[cid])) continue;
                changedLocalMask |= 1 << ((y - y0) * width + x - x0);
                if (++changedClusters > 5) return;
            }
        if (changedClusters == 0) return;
        graph.Previous = previous;
        if (sameIndices)
        {
            // Only a changed incoming edge can invalidate a parent in an existing row.
            // Keep targets in vertex order so repair seeds retain their tie order.
            Span<ulong> targets = stackalloc ulong[(sc.TotalL1Nodes + 63) >> 6];
            targets.Clear();
            graph.Decreased.Clear();
            foreach (var edge in graph.Changed)
            {
                if (edge.after < edge.before) graph.Decreased.Add((edge.u, edge.v, edge.after));
                else if (edge.after > edge.before) targets[edge.v >> 6] |= 1UL << (edge.v & 63);
            }
            graph.RepairTargets.Clear();
            for (int word = 0; word < targets.Length; word++)
                for (ulong bits = targets[word]; bits != 0; bits &= bits - 1)
                    graph.RepairTargets.Add((word << 6) + BitOperations.TrailingZeroCount(bits));
            return;
        }
        int capacity = Math.Max(sc.TotalL1Nodes, previous.TotalL1Nodes);
        if (graph.NewToOld.Length < capacity)
        { graph.NewToOld = new int[capacity]; graph.OldToNew = new int[capacity]; }

        Array.Fill(graph.OldToNew, -1, 0, previous.TotalL1Nodes);
        var ids = graph.StableIds; ids.Clear();
        for (int u = 0; u < previous.TotalL1Nodes; u++)
        {
            int global = previous.L1NodeToGlobal[u], cid = global >> 7, e = global & 127;
            var t = oldTables[cid];
            ids[(cid << 10) | (t.Ly[e] * 32 + t.Lx[e])] = u;
        }
        for (int u = 0; u < sc.TotalL1Nodes; u++)
        {
            int global = sc.L1NodeToGlobal[u], cid = global >> 7, e = global & 127;
            var t = graph.Tables[u];
            int old = ids.TryGetValue((cid << 10) | (t.Ly[e] * 32 + t.Lx[e]), out int found) ? found : -1;
            graph.NewToOld[u] = old;
            if (old >= 0) graph.OldToNew[old] = u;
        }
        Array.Fill(graph.PreviousRows, -1);
        for (int row = 0; row < previous.K; row++)
        {
            int current = graph.OldToNew[previous.L2EntToFlatL1[row]];
            if (current >= 0) graph.PreviousRows[current] = row;
        }
        graph.Decreased.Clear();
        var oldGraph = RentL2Graph();
        try
        {
            BuildL2LocalGraph(previous, oldTables, x0, y0, x1, y1, oldGraph);
            CollectRemappedRepairTargets(sc, previous, graph, oldGraph, changedLocalMask, numLocal);
            Span<byte> nodeChanged = stackalloc byte[sc.TotalL1Nodes];
            nodeChanged.Clear();
            for (int loc = 0; loc < numLocal; loc++)
                if ((changedLocalMask & (1 << loc)) != 0)
                    nodeChanged[sc.L1Offsets[loc]..sc.L1Offsets[loc + 1]].Fill(1);
            for (int u = 0; u < sc.TotalL1Nodes; u++)
            {
                int oldU = graph.NewToOld[u];
                if (oldU < 0) continue;
                bool uChanged = nodeChanged[u] != 0;
                if (uChanged)
                {
                    int start = graph.FlatBase[u];
                    var t = graph.Tables[u];
                    for (int j = 0; j < t.K; j++)
                    {
                        int v = start + j;
                        if (v == u) continue;
                        int oldV = graph.NewToOld[v];
                        if (oldV < 0) continue;
                        int weight = t.Dist[(u - start) * t.K + j];
                        if (weight != ushort.MaxValue && weight < RepairEdgeCost(oldGraph, oldU, oldV))
                            graph.Decreased.Add((u, v, weight));
                    }
                }
                for (int side = 0; side < 4; side++)
                {
                    int v = graph.Partners[u * 4 + side];
                    if (v < 0 || (!uChanged && nodeChanged[v] == 0)) continue;
                    int oldV = graph.NewToOld[v];
                    if (oldV < 0) continue;
                    int weight = graph.PartnerCosts[u * 4 + side];
                    if (weight < RepairEdgeCost(oldGraph, oldU, oldV))
                        graph.Decreased.Add((u, v, weight));
                }
            }
        }
        finally { ReturnL2Graph(oldGraph); }
    }

    private static void CollectRemappedRepairTargets(L2SuperClusterTable sc, L2SuperClusterTable previous,
        L2BuildGraph graph, L2BuildGraph oldGraph, int changedLocalMask, int numLocal)
    {
        var targets = graph.RepairTargets;
        targets.Clear();
        if (changedLocalMask == 0) return;

        // An old parent edge can change only inside a replaced L1 table or
        // among its incident boundary edges. Include the old recipients so a
        // removed edge or entrance still causes its surviving target to be checked.
        Span<bool> inspect = stackalloc bool[sc.TotalL1Nodes];
        inspect.Clear();
        for (int loc = 0; loc < numLocal; loc++)
        {
            if ((changedLocalMask & (1 << loc)) == 0) continue;
            int start = sc.L1Offsets[loc], end = sc.L1Offsets[loc + 1];
            inspect[start..end].Fill(true);
            for (int u = previous.L1Offsets[loc]; u < previous.L1Offsets[loc + 1]; u++)
            {
                int startPartner = u * 4;
                for (int side = 0; side < 4; side++)
                {
                    int oldPartner = oldGraph.Partners[startPartner + side];
                    if (oldPartner < 0) continue;
                    int partner = graph.OldToNew[oldPartner];
                    if (partner >= 0) inspect[partner] = true;
                }
            }
        }

        // Match the original invalidation queue order for equal-cost repairs.
        for (int v = 0; v < inspect.Length; v++)
            if (inspect[v]) targets.Add(v);
    }

    private static int RepairEdgeCost(L2BuildGraph graph, int u, int v)
    {
        if (u < 0 || v < 0) return int.MaxValue;
        int start = graph.FlatBase[u]; var t = graph.Tables[u];
        if (v >= start && v < start + t.K)
        {
            if (u == v) return int.MaxValue;
            int cost = t.Dist[(u - start) * t.K + v - start];
            return cost == ushort.MaxValue ? int.MaxValue : cost;
        }
        for (int s = 0; s < 4; s++)
            if (graph.Partners[u * 4 + s] == v) return graph.PartnerCosts[u * 4 + s];
        return int.MaxValue;
    }

    private bool TryRepairL2RowCore(L2SuperClusterTable sc, L2BuildGraph graph, int row,
        L2RowBuffers buffer, int outputOffset, int inputOffset, out bool unchanged)
    {
        unchanged = false;
        var old = graph.Previous;
        if (old == null || graph.Decreased.Count > 2 * sc.TotalL1Nodes) return false;
        bool inPlace = ReferenceEquals(sc, old);
        int root = sc.L2EntToFlatL1[row], oldRow = inPlace ? row : graph.PreviousRows[root], total = sc.TotalL1Nodes;
        if (oldRow < 0) return false;
        if (buffer.RepairHead.Length < total)
        {
            buffer.RepairHead = new int[total]; buffer.RepairNext = new int[total];
            buffer.RepairQueue = new int[total]; buffer.RepairInvalid = new bool[total];
        }
        Array.Clear(buffer.RepairInvalid, 0, total);
        if (buffer.Gen == int.MaxValue)
        { Array.Clear(buffer.DistStamp); Array.Clear(buffer.HeapStamp); buffer.Gen = 0; }
        int gen = ++buffer.Gen; buffer.HCount = 0;
        var dist = buffer.Dist; var parent = buffer.ParentFlat;
        int tail = 0, added = 0;
        if (inPlace)
        {
            old.L2ToL1Parent.AsSpan(row * total, total).CopyTo(parent);
            if (inputOffset >= 0)
            {
                buffer.Input.AsSpan(inputOffset, total).CopyTo(dist);
            }
            else
            {
                // A concurrent promotion may replace the matrix, but this row is still
                // unchanged. Read a single backing array for its entire original column.
                var compact = Volatile.Read(ref old.CompactDistances);
                if (compact.Length != 0)
                {
                    for (int v = 0, index = row; v < total; v++, index += old.K)
                    {
                        ushort value = compact[index];
                        dist[v] = value == ushort.MaxValue ? int.MaxValue : value;
                    }
                }
                else
                {
                    var wide = old.L2ToL1DistT;
                    for (int v = 0, index = row; v < total; v++, index += old.K)
                        dist[v] = wide[index];
                }
            }
            foreach (int v in graph.RepairTargets)
                MarkInvalidRepairParent(graph, buffer, root, v, ref tail);
        }
        else
        {
            int oldParentBase = oldRow * old.TotalL1Nodes;
            if (inputOffset >= 0)
            {
                buffer.Input.AsSpan(inputOffset, total).CopyTo(dist);
                for (int v = 0; v < total; v++)
                {
                    int ov = graph.NewToOld[v];
                    if (ov < 0) { buffer.RepairInvalid[v] = true; buffer.RepairQueue[tail++] = v; parent[v] = -1; }
                    else
                    {
                        int op = old.L2ToL1Parent[oldParentBase + ov];
                        parent[v] = (short)(op < 0 ? op : graph.OldToNew[op]);
                    }
                }
            }
            else
            {
                for (int v = 0; v < total; v++)
                {
                    int ov = graph.NewToOld[v];
                    if (ov < 0) { buffer.RepairInvalid[v] = true; buffer.RepairQueue[tail++] = v; }
                    dist[v] = ov < 0 ? int.MaxValue : old.ReadDistance(ov * old.K + oldRow);
                    int op = ov < 0 ? -1 : old.L2ToL1Parent[oldParentBase + ov];
                    parent[v] = (short)(op < 0 ? op : graph.OldToNew[op]);
                }
            }
            added = tail;
            foreach (int v in graph.RepairTargets)
                MarkInvalidRepairParent(graph, buffer, root, v, ref tail);
        }
        int repairLimit = total / 4;
        if (tail > repairLimit) return false;
        // New entrances cannot be parents in the remapped old tree.
        if (tail > added)
        {
            Array.Fill(buffer.RepairHead, -1, 0, total);
            for (int v = 0; v < total; v++)
            {
                int p = parent[v];
                if (p < 0) continue;
                buffer.RepairNext[v] = buffer.RepairHead[p];
                buffer.RepairHead[p] = v;
            }
            for (int head = 0; head < tail; head++)
                for (int child = buffer.RepairHead[buffer.RepairQueue[head]]; child >= 0; child = buffer.RepairNext[child])
                    if (!buffer.RepairInvalid[child])
                    {
                        buffer.RepairInvalid[child] = true;
                        buffer.RepairQueue[tail++] = child;
                        if (tail > repairLimit) return false;
                    }
        }
        for (int i = 0; i < tail; i++) { int v = buffer.RepairQueue[i]; dist[v] = int.MaxValue; parent[v] = -1; }
        for (int i = 0; i < tail; i++)
        {
            int v = buffer.RepairQueue[i];
            int start = graph.FlatBase[v], end = start + graph.Tables[v].K;
            for (int u = start; u < end; u++)
                SeedRepair(graph, buffer, gen, u, v);
            // Boundary partners are reciprocal; use the incoming edge cost, not its reverse weight.
            for (int s = 0; s < 4; s++)
            {
                int u = graph.Partners[v * 4 + s];
                if (u >= 0) SeedRepair(graph, buffer, gen, u, v);
            }
        }
        foreach (var edge in graph.Decreased)
            if (dist[edge.u] != int.MaxValue)
                RelaxL2<InitializedL2Distances>(dist, buffer.DistStamp, parent, ref buffer.Heap, buffer.HeapIdx, buffer.HeapStamp,
                    ref buffer.HCount, gen, edge.v, dist[edge.u] + edge.cost, edge.u);
        if (inPlace && tail == 0 && buffer.HCount == 0)
        {
            unchanged = true;
            return true;
        }
        while (buffer.HCount > 0)
        {
            int u = HpPopL2(buffer.Heap, buffer.HeapIdx, ref buffer.HCount, out int du);
            var t = graph.Tables[u]; int start = graph.FlatBase[u];
            // Repair can start from an interior vertex whose predecessor was never popped;
            // full-row same-cluster expansion pruning must not be applied here.
            RelaxL2Cluster<InitializedL2Distances>(dist, buffer.DistStamp, parent, ref buffer.Heap, buffer.HeapIdx, buffer.HeapStamp,
                ref buffer.HCount, gen, u, du, start, t, u - start);
            for (int s = 0; s < 4; s++)
            {
                int v = graph.Partners[u * 4 + s];
                if (v >= 0) RelaxL2<InitializedL2Distances>(dist, buffer.DistStamp, parent, ref buffer.Heap, buffer.HeapIdx, buffer.HeapStamp,
                    ref buffer.HCount, gen, v, du + graph.PartnerCosts[u * 4 + s], u);
            }
        }
        if (outputOffset >= 0)
            dist.AsSpan(0, total).CopyTo(buffer.Output.AsSpan(outputOffset));
        else
            for (int v = 0; v < total; v++) sc.L2ToL1DistT[v * sc.K + row] = dist[v];
        parent.AsSpan(0, total).CopyTo(sc.L2ToL1Parent.AsSpan(row * total));
        return true;
    }

    private static void MarkInvalidRepairParent(L2BuildGraph graph, L2RowBuffers buffer, int root, int v, ref int tail)
    {
        var dist = buffer.Dist;
        if (v == root || dist[v] == int.MaxValue) return;
        int parent = buffer.ParentFlat[v];
        int weight = RepairEdgeCost(graph, parent, v);
        if (weight == int.MaxValue || (long)dist[parent] + weight > dist[v])
        {
            buffer.RepairInvalid[v] = true;
            buffer.RepairQueue[tail++] = v;
        }
    }

    private static void SeedRepair(L2BuildGraph graph, L2RowBuffers buffer, int gen, int u, int v)
    {
        if (buffer.Dist[u] == int.MaxValue) return;
        int cost = RepairEdgeCost(graph, u, v);
        if (cost != int.MaxValue)
            RelaxL2<InitializedL2Distances>(buffer.Dist, buffer.DistStamp, buffer.ParentFlat, ref buffer.Heap, buffer.HeapIdx,
                buffer.HeapStamp, ref buffer.HCount, gen, v, buffer.Dist[u] + cost, u);
    }
}

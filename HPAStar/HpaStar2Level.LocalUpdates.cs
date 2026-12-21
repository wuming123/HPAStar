namespace HPAStar;

public sealed partial class HpaStar2Level
{
    private bool L2BoundaryCostsUnchanged(L2SuperClusterTable sc)
    {
        for (int e = 0; e < sc.K; e++)
        {
            var old = _oldL1Scratch[sc.L1Cid[e]];
            int entry = sc.L1EntIdx[e];
            if (old.Dist[entry * old.K + entry] != Walk[sc.Gy[e] * W + sc.Gx[e]]) return false;
        }
        return true;
    }

    private void PrepareUpdatedL1(int cid, L1ClusterTable table)
    {
        if (_dirtyL1[cid] != 1) { FillL1Entrances(cid, table); return; }
        if (UpdatePhaseStats.Enabled) Interlocked.Increment(ref UpdatePhaseStats.L1EntrancesReused);
        // Only net interior edits: neither side of any entrance pair changed.
        var old = L1Tables[cid];
        table.Cid = cid; table.X0 = old.X0; table.Y0 = old.Y0;
        table.X1 = old.X1; table.Y1 = old.Y1; table.K = old.K;
        table.ReserveUpdateCapacity = true;
        table.EnsureEntranceCapacity();
        int k = old.K;
        old.Lx.AsSpan(0, k).CopyTo(table.Lx); old.Ly.AsSpan(0, k).CopyTo(table.Ly);
        old.Sides.AsSpan(0, k).CopyTo(table.Sides); old.Offs.AsSpan(0, k).CopyTo(table.Offs);
        old.Gx.AsSpan(0, k).CopyTo(table.Gx); old.Gy.AsSpan(0, k).CopyTo(table.Gy);
        old.Slot.CopyTo(table.Slot, 0);
        table.EnsureLargeCapacity();
        table.Dist.AsSpan(0, k * k).Fill(ushort.MaxValue);
    }

    private void ReuseUnaffectedL1Rows(L1FlowCtx ctx, L1ClusterTable old)
    {
        int area = ctx.Area, count = _l1ChangedCellCount[old.Cid];
        // Changing uniform/weighted tie order would change otherwise equal flow fields.
        if (old.IsOpenUniform || count > 8 || (area & 1) != 0 || old.UniformCost != ctx.T.UniformCost) return;

        // Case A: zero interior cell edits (neighbor cluster whose entrance set shifted).
        // Reuse every surviving entrance's flow row and pairwise distances; newly added
        // entrance rows are computed normally and fill reverse entries symmetrically in FinalizeFlow.
        if (count == 0)
        {
            if (old.K == 0 || ctx.K == 0) return;
            Span<sbyte> oldAtCell = stackalloc sbyte[area];
            oldAtCell.Fill(-1);
            int bw = ctx.Bw;
            for (int oe = 0; oe < old.K; oe++)
                oldAtCell[old.Ly[oe] * bw + old.Lx[oe]] = (sbyte)oe;

            Span<sbyte> newToOld = stackalloc sbyte[ctx.K];
            int reusedA = 0;
            int rowBytes = area >> 1;
            for (int e = 0; e < ctx.K; e++)
            {
                int oe = oldAtCell[ctx.T.Ly[e] * bw + ctx.T.Lx[e]];
                newToOld[e] = (sbyte)oe;
                if (oe < 0) continue;
                ctx.ReuseRows[e] = true;
                reusedA++;
                old.NibbleFlowField.AsSpan((oe * area) >> 1, rowBytes)
                    .CopyTo(ctx.T.NibbleFlowField.AsSpan((e * area) >> 1));
            }
            if (reusedA > 0)
            {
                for (int e = 0; e < ctx.K; e++)
                {
                    int oe = newToOld[e];
                    if (oe < 0) continue;
                    int dstRow = e * ctx.K, srcRow = oe * old.K;
                    for (int j = 0; j < ctx.K; j++)
                    {
                        int oj = newToOld[j];
                        if (oj >= 0) ctx.T.Dist[dstRow + j] = old.Dist[srcRow + oj];
                    }
                }
                if (UpdatePhaseStats.Enabled) Interlocked.Add(ref UpdatePhaseStats.L1RowsReused, reusedA);
            }
            return;
        }

        // Case B: 1..8 changed cells (interior or border) with identical entrance coordinates.
        if (old.K != ctx.K ||
            !old.Lx.AsSpan(0, old.K).SequenceEqual(ctx.T.Lx.AsSpan(0, ctx.K)) ||
            !old.Ly.AsSpan(0, old.K).SequenceEqual(ctx.T.Ly.AsSpan(0, ctx.K))) return;

        Span<int> changed = stackalloc int[8];
        int n = 0;
        bool hasDecrease = false, hasBlocked = false, touchesBorder = false;
        int ctxBw = ctx.Bw, ctxBh = ctx.Bh;
        for (int c = 0; c < area; c++)
        {
            byte before = old.LocalCosts[c], after = ctx.LocalWalk[c];
            if (before == after) continue;
            if (n == 8) return;
            int x = c % ctxBw, y = c / ctxBw;
            if (x == 0 || x == ctxBw - 1 || y == 0 || y == ctxBh - 1) touchesBorder = true;
            if (before == 0 || (after != 0 && after < before)) hasDecrease = true;
            else if (after == 0) hasBlocked = true;
            changed[n++] = c;
        }

        Span<byte> isEntrance = touchesBorder ? stackalloc byte[area] : default;
        if (touchesBorder)
        {
            isEntrance.Clear();
            for (int e = 0; e < ctx.K; e++)
                isEntrance[ctx.T.Ly[e] * ctxBw + ctx.T.Lx[e]] = (byte)(e + 1);
        }

        int reused = 0;
        for (int e = 0; e < ctx.K; e++)
        {
            int row = e * area;
            bool affected = false;
            if (hasDecrease)
            {
                // When any cell decreased in cost or opened from a wall, a flow row is unchanged
                // if every changed cell and its in-bounds 4 neighbors were unreachable from this entrance.
                for (int i = 0; i < n; i++)
                {
                    int c = changed[i];
                    int x = c % ctxBw, y = c / ctxBw;
                    if (ReadFlowNibble(old.NibbleFlowField, row + c) != 0 ||
                        (x > 0 && ReadFlowNibble(old.NibbleFlowField, row + c - 1) != 0) ||
                        (x + 1 < ctxBw && ReadFlowNibble(old.NibbleFlowField, row + c + 1) != 0) ||
                        (y > 0 && ReadFlowNibble(old.NibbleFlowField, row + c - ctxBw) != 0) ||
                        (y + 1 < ctxBh && ReadFlowNibble(old.NibbleFlowField, row + c + ctxBw) != 0))
                    { affected = true; break; }
                }
            }
            else
            {
                for (int i = 0; i < n; i++)
                {
                    int c = changed[i];
                    if (touchesBorder)
                    {
                        byte ent = isEntrance[c];
                        if (ent != 0 && ent != e + 1 && ReadFlowNibble(old.NibbleFlowField, row + c) != 0)
                        { affected = true; break; }
                    }
                    int x = c % ctxBw, y = c / ctxBw;
                    if ((x > 0 && ReadFlowNibble(old.NibbleFlowField, row + c - 1) == (int)Dir.Right + 1) ||
                        (x + 1 < ctxBw && ReadFlowNibble(old.NibbleFlowField, row + c + 1) == (int)Dir.Left + 1) ||
                        (y > 0 && ReadFlowNibble(old.NibbleFlowField, row + c - ctxBw) == (int)Dir.Down + 1) ||
                        (y + 1 < ctxBh && ReadFlowNibble(old.NibbleFlowField, row + c + ctxBw) == (int)Dir.Up + 1))
                    { affected = true; break; }
                }
            }
            if (affected) continue;
            ctx.ReuseRows[e] = true;
            reused++;
            old.NibbleFlowField.AsSpan(row >> 1, area >> 1).CopyTo(ctx.T.NibbleFlowField.AsSpan(row >> 1));
            if (hasBlocked && !hasDecrease)
            {
                for (int i = 0; i < n; i++)
                {
                    int c = changed[i];
                    if (ctx.LocalWalk[c] == 0)
                        WriteNibble(ctx.T.NibbleFlowField, row + c, 0);
                }
            }
            old.Dist.AsSpan(e * old.K, old.K).CopyTo(ctx.T.Dist.AsSpan(e * ctx.K));
            ctx.T.Dist[e * ctx.K + e] = ctx.LocalWalk[ctx.T.Ly[e] * ctxBw + ctx.T.Lx[e]];
        }
        if (UpdatePhaseStats.Enabled) Interlocked.Add(ref UpdatePhaseStats.L1RowsReused, reused);
    }

    private static int ReadFlowNibble(byte[] field, int index) =>
        (field[index >> 1] >> ((index & 1) * 4)) & 15;
}

//PathSmoother.cs
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace HPAStar;

internal static class PathSmoother
{
    private const int MaxFailures = 8;

    public static void SmoothSpan(HpaStar2Level map, int w, ReadOnlySpan<int> rawPath, List<int> result, List<int> turns)
    {
        int n = rawPath.Length;
        if (n <= 3)
        {
            CollectionsMarshal.SetCount(result, n);
            rawPath.CopyTo(CollectionsMarshal.AsSpan(result));
            return;
        }

        ref int rawRef = ref MemoryMarshal.GetReference(rawPath);
        turns.Clear();
        if (turns.Capacity < n) turns.Capacity = n;

        // turns 存放拐点在 rawPath 中的下标
        turns.Add(0);
        int curCell = Unsafe.Add(ref rawRef, 1);
        int prevDiff = curCell - rawRef;
        for (int i = 1; i < n - 1; i++)
        {
            int nextCell = Unsafe.Add(ref rawRef, i + 1);
            int diff = nextCell - curCell;
            if (diff != prevDiff)
            {
                turns.Add(i);
                prevDiff = diff;
            }
            curCell = nextCell;
        }
        turns.Add(n - 1);

        int turnCount = turns.Count;
        if (turnCount <= 2)
        {
            CollectionsMarshal.SetCount(result, n);
            rawPath.CopyTo(CollectionsMarshal.AsSpan(result));
            return;
        }

        Span<int> turnSpan = CollectionsMarshal.AsSpan(turns);
        ref int turnIdxRef = ref MemoryMarshal.GetReference(turnSpan);

        // 预计算每个拐点的 (x << 16) | y 及从起点到该拐点的累计真实代价
        int[]? rentedCoords = null;
        int[]? rentedCosts = null;
        Span<int> turnCoords = turnCount <= 1024
            ? stackalloc int[1024]
            : (rentedCoords = System.Buffers.ArrayPool<int>.Shared.Rent(turnCount));
        Span<int> turnCosts = turnCount <= 1024
            ? stackalloc int[1024]
            : (rentedCosts = System.Buffers.ArrayPool<int>.Shared.Rent(turnCount));
        ref int coordRef = ref MemoryMarshal.GetReference(turnCoords);
        ref int costRef = ref MemoryMarshal.GetReference(turnCosts);
        byte[] walk = map.Walk;
        int cumCost = 0, rawCursor = 0;
        if (System.Numerics.BitOperations.IsPow2(w))
        {
            int shift = System.Numerics.BitOperations.TrailingZeroCount(w);
            int mask = w - 1;
            for (int i = 0; i < turnCount; i++)
            {
                int idx = Unsafe.Add(ref turnIdxRef, i);
                while (rawCursor < idx)
                    cumCost += walk[Unsafe.Add(ref rawRef, ++rawCursor)];
                int cell = Unsafe.Add(ref rawRef, idx);
                Unsafe.Add(ref coordRef, i) = ((cell & mask) << 16) | (cell >> shift);
                Unsafe.Add(ref costRef, i) = cumCost;
            }
        }
        else
        {
            for (int i = 0; i < turnCount; i++)
            {
                int idx = Unsafe.Add(ref turnIdxRef, i);
                while (rawCursor < idx)
                    cumCost += walk[Unsafe.Add(ref rawRef, ++rawCursor)];
                int cell = Unsafe.Add(ref rawRef, idx);
                int y = Math.DivRem(cell, w, out int x);
                Unsafe.Add(ref coordRef, i) = (x << 16) | y;
                Unsafe.Add(ref costRef, i) = cumCost;
            }
        }

        CollectionsMarshal.SetCount(result, n);
        Span<int> outSpan = CollectionsMarshal.AsSpan(result);
        ref int outRef = ref MemoryMarshal.GetReference(outSpan);
        outRef = rawRef;
        int outLen = 1;

        int t = 0;
        while (t < turnCount - 1)
        {
            int coordA = Unsafe.Add(ref coordRef, t);
            int ax = coordA >> 16, ay = coordA & 0xFFFF;
            int costA = Unsafe.Add(ref costRef, t);
            int best = t + 1;
            int bestOrder = 0;
            int failures = 0;

            map.GetRowUniformRange(ay, ax, out int minX, out int maxX);
            map.GetColumnUniformRange(ax, ay, out int minY, out int maxY);
            uint rowRange = (uint)(maxX - minX);
            uint colRange = (uint)(maxY - minY);

            for (int u = t + 2; u < turnCount && failures < MaxFailures; u++)
            {
                int coordB = Unsafe.Add(ref coordRef, u);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                bool rowOk = (uint)(bx - minX) <= rowRange;
                bool colOk = (uint)(by - minY) <= colRange;
                if (rowOk | colOk)
                {
                    int rawCost = Unsafe.Add(ref costRef, u) - costA;
                    int order = CanLWalkBounded(map, walk, w, ax, ay, bx, by, rawCost, rowOk, colOk);
                    if (order != 0)
                    {
                        best = u;
                        bestOrder = order;
                        continue;
                    }
                }
                failures++;
            }

            if (bestOrder == 0)
            {
                int startIdx = Unsafe.Add(ref turnIdxRef, t) + 1;
                int len = Unsafe.Add(ref turnIdxRef, best) - startIdx + 1;
                rawPath.Slice(startIdx, len).CopyTo(outSpan.Slice(outLen, len));
                outLen += len;
            }
            else
            {
                int coordB = Unsafe.Add(ref coordRef, best);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                outLen = AppendLWalkFast(ref outRef, outLen, w, ax, ay, bx, by, bestOrder == 1);
            }
            t = best;
        }

        CollectionsMarshal.SetCount(result, outLen);
        if (rentedCoords != null)
            System.Buffers.ArrayPool<int>.Shared.Return(rentedCoords);
        if (rentedCosts != null)
            System.Buffers.ArrayPool<int>.Shared.Return(rentedCosts);
    }

    /// <summary>
    /// 融合版平滑：直接消费缝合阶段增量产出的"拐点 + 段步数 + 前缀代价"，
    /// 支持任意同权或双地形 L 拐弯平滑（lCost &lt;= rawCost），输出与 SmoothSpan 逐点一致。
    /// </summary>
    public static void SmoothTurns(
        HpaStar2Level map, int w, ReadOnlySpan<int> turns, ReadOnlySpan<int> seg, ReadOnlySpan<int> turnCosts, int rawLen, List<int> result)
    {
        int turnCount = turns.Length;
        if (turnCount == 0)
        {
            CollectionsMarshal.SetCount(result, 0);
            return;
        }
        if (turnCount <= 2 || rawLen <= 3)
        {
            CollectionsMarshal.SetCount(result, rawLen);
            RebuildRaw(w, turns, seg, CollectionsMarshal.AsSpan(result));
            return;
        }

        // 预计算每个拐点的 (x << 16) | y
        int[]? rentedCoords = null;
        Span<int> turnCoords = turnCount <= 1024
            ? stackalloc int[1024]
            : (rentedCoords = System.Buffers.ArrayPool<int>.Shared.Rent(turnCount));
        ref int coordRef = ref MemoryMarshal.GetReference(turnCoords);
        ref int turnRef = ref MemoryMarshal.GetReference(turns);
        ref int costRef = ref MemoryMarshal.GetReference(turnCosts);
        if (System.Numerics.BitOperations.IsPow2(w))
        {
            int shift = System.Numerics.BitOperations.TrailingZeroCount(w);
            int mask = w - 1;
            for (int i = 0; i < turnCount; i++)
            {
                int cell = Unsafe.Add(ref turnRef, i);
                Unsafe.Add(ref coordRef, i) = ((cell & mask) << 16) | (cell >> shift);
            }
        }
        else
        {
            for (int i = 0; i < turnCount; i++)
            {
                int cell = Unsafe.Add(ref turnRef, i);
                int y = Math.DivRem(cell, w, out int x);
                Unsafe.Add(ref coordRef, i) = (x << 16) | y;
            }
        }

        CollectionsMarshal.SetCount(result, rawLen);
        Span<int> outSpan = CollectionsMarshal.AsSpan(result);
        ref int outRef = ref MemoryMarshal.GetReference(outSpan);
        outRef = turnRef;
        int outLen = 1;
        byte[] walk = map.Walk;

        int t = 0;
        while (t < turnCount - 1)
        {
            int coordA = Unsafe.Add(ref coordRef, t);
            int ax = coordA >> 16, ay = coordA & 0xFFFF;
            int costA = Unsafe.Add(ref costRef, t);
            int best = t + 1;
            int bestOrder = 0;
            int failures = 0;

            map.GetRowUniformRange(ay, ax, out int minX, out int maxX);
            map.GetColumnUniformRange(ax, ay, out int minY, out int maxY);
            uint rowRange = (uint)(maxX - minX);
            uint colRange = (uint)(maxY - minY);

            for (int u = t + 2; u < turnCount && failures < MaxFailures; u++)
            {
                int coordB = Unsafe.Add(ref coordRef, u);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                bool rowOk = (uint)(bx - minX) <= rowRange;
                bool colOk = (uint)(by - minY) <= colRange;
                if (rowOk | colOk)
                {
                    int rawCost = Unsafe.Add(ref costRef, u) - costA;
                    int order = CanLWalkBounded(map, walk, w, ax, ay, bx, by, rawCost, rowOk, colOk);
                    if (order != 0)
                    {
                        best = u;
                        bestOrder = order;
                        continue;
                    }
                }
                failures++;
            }

            if (bestOrder == 0)
            {
                outLen = EmitSegment(w, ref outRef, outLen, ref turnRef, seg, t + 1);
            }
            else
            {
                int coordB = Unsafe.Add(ref coordRef, best);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                outLen = AppendLWalkFast(ref outRef, outLen, w, ax, ay, bx, by, bestOrder == 1);
            }
            t = best;
        }

        CollectionsMarshal.SetCount(result, outLen);
        if (rentedCoords != null)
            System.Buffers.ArrayPool<int>.Shared.Return(rentedCoords);
    }

    /// <summary>把"拐点 + 段步数"展开成完整格子序列（不启用平滑时的直出路径）。</summary>
    public static void RebuildPath(int w, ReadOnlySpan<int> turns, ReadOnlySpan<int> seg, int rawLen, List<int> result)
    {
        CollectionsMarshal.SetCount(result, rawLen);
        if (turns.Length == 0) return;
        RebuildRaw(w, turns, seg, CollectionsMarshal.AsSpan(result));
    }

    private static void RebuildRaw(int w, ReadOnlySpan<int> turns, ReadOnlySpan<int> seg, Span<int> dst)
    {
        int n = turns.Length;
        int len = 0;
        int cur = turns[0];
        dst[len++] = cur;
        for (int k = 0; k < n - 1; k++)
        {
            int steps = seg[k];
            if (steps <= 0) continue;
            int stepDelta = SegmentStep(turns[k + 1] - cur, steps, w);
            for (int s = 0; s < steps; s++)
            {
                cur += stepDelta;
                dst[len++] = cur;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int EmitSegment(int w, ref int outRef, int outLen, ref int turnRef, ReadOnlySpan<int> seg, int k)
    {
        int cur = Unsafe.Add(ref turnRef, k - 1);
        int steps = seg[k - 1];
        if (steps <= 0) return outLen;
        int stepDelta = SegmentStep(Unsafe.Add(ref turnRef, k) - cur, steps, w);
        for (int s = 0; s < steps; s++)
        {
            cur += stepDelta;
            Unsafe.Add(ref outRef, outLen++) = cur;
        }
        return outLen;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int SegmentStep(int delta, int steps, int w)
    {
        int stride = Math.Abs(delta) == steps ? 1 : w;
        return delta < 0 ? -stride : stride;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CanLWalkBounded(
        HpaStar2Level map, byte[] walk, int w, int ax, int ay, int bx, int by, int maxCost, bool rowOk, bool colOk)
    {
        if (ax == bx)
        {
            if (!colOk || ay == by) return 0;
            byte destCost = walk[by * w + bx];
            return destCost != 0 && Math.Abs(by - ay) * destCost <= maxCost ? 1 : 0;
        }
        if (ay == by)
        {
            if (!rowOk) return 0;
            byte destCost = walk[by * w + bx];
            return destCost != 0 && Math.Abs(bx - ax) * destCost <= maxCost ? 1 : 0;
        }

        byte endCost = walk[by * w + bx];
        if (endCost == 0) return 0;
        int dx = Math.Abs(bx - ax), dy = Math.Abs(by - ay);

        int cost1 = int.MaxValue;
        if (rowOk)
        {
            byte h1Cost = walk[ay * w + bx];
            if (h1Cost != 0)
            {
                int est1 = dx * h1Cost + dy * endCost;
                if (est1 <= maxCost && map.IsColumnUniform(bx, ay + (by > ay ? 1 : -1), by))
                    cost1 = est1;
            }
        }

        if (colOk)
        {
            byte v2Cost = walk[by * w + ax];
            if (v2Cost != 0)
            {
                int est2 = dy * v2Cost + dx * endCost;
                int limit2 = cost1 <= maxCost ? cost1 - 1 : maxCost;
                if (est2 <= limit2 && map.IsRowUniform(by, ax + (bx > ax ? 1 : -1), bx))
                    return 2;
            }
        }

        return cost1 <= maxCost ? 1 : 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AppendLWalkFast(ref int outRef, int outLen, int w, int cx, int cy, int bx, int by, bool horizontalFirst)
    {
        int cur = cy * w + cx;
        if (horizontalFirst)
        {
            int countX = Math.Abs(bx - cx);
            int stepX = bx >= cx ? 1 : -1;
            for (int i = 0; i < countX; i++)
            {
                cur += stepX;
                Unsafe.Add(ref outRef, outLen++) = cur;
            }
            int countY = Math.Abs(by - cy);
            int stepY = by >= cy ? w : -w;
            for (int i = 0; i < countY; i++)
            {
                cur += stepY;
                Unsafe.Add(ref outRef, outLen++) = cur;
            }
        }
        else
        {
            int countY = Math.Abs(by - cy);
            int stepY = by >= cy ? w : -w;
            for (int i = 0; i < countY; i++)
            {
                cur += stepY;
                Unsafe.Add(ref outRef, outLen++) = cur;
            }
            int countX = Math.Abs(bx - cx);
            int stepX = bx >= cx ? 1 : -1;
            for (int i = 0; i < countX; i++)
            {
                cur += stepX;
                Unsafe.Add(ref outRef, outLen++) = cur;
            }
        }
        return outLen;
    }
}

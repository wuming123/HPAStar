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

        // 预计算每个拐点的 (x << 16) | y，彻底消除内层循环中的重复整数除法/取模
        int[]? rentedCoords = null;
        Span<int> turnCoords = turnCount <= 1024
            ? stackalloc int[1024]
            : (rentedCoords = System.Buffers.ArrayPool<int>.Shared.Rent(turnCount));
        ref int coordRef = ref MemoryMarshal.GetReference(turnCoords);
        for (int i = 0; i < turnCount; i++)
        {
            int cell = Unsafe.Add(ref rawRef, Unsafe.Add(ref turnIdxRef, i));
            int y = Math.DivRem(cell, w, out int x);
            Unsafe.Add(ref coordRef, i) = (x << 16) | y;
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
            int best = t + 1;
            int bestOrder = 0;
            int failures = map.Walk[Unsafe.Add(ref rawRef, Unsafe.Add(ref turnIdxRef, t))] == 1 ? 0 : MaxFailures;

            for (int u = t + 2; u < turnCount && failures < MaxFailures; u++)
            {
                int coordB = Unsafe.Add(ref coordRef, u);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                int order = CanLWalk(map, ax, ay, bx, by);
                if (order != 0)
                {
                    best = u;
                    bestOrder = order;
                }
                else
                {
                    failures++;
                }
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
    }

    /// <summary>
    /// 融合版平滑：直接消费缝合阶段增量产出的"拐点 + 段步数"，输出与
    /// 对完整 raw path 调用 SmoothSpan 逐点一致。
    /// turns[k] 为拐点格；seg[k] 为 turns[k] → turns[k+1] 的步数（末段无意义，传 0）。
    /// rawLen = 1 + Σ seg[0..n-2]，作为与旧版一致的结果缓冲上界。
    /// </summary>
    public static void SmoothTurns(
        HpaStar2Level map, int w, ReadOnlySpan<int> turns, ReadOnlySpan<int> seg, int rawLen, List<int> result)
    {
        int turnCount = turns.Length;
        if (turnCount == 0)
        {
            CollectionsMarshal.SetCount(result, 0);
            return;
        }
        int firstCandidate = 0;
        byte[] walk = map.Walk;
        // A smoothing candidate needs a unit-cost start and at least two turns after it.
        while (firstCandidate + 2 < turnCount && walk[turns[firstCandidate]] != 1)
            firstCandidate++;
        if (firstCandidate + 2 >= turnCount || rawLen <= 3)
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
        for (int i = firstCandidate; i < turnCount; i++)
        {
            int cell = Unsafe.Add(ref turnRef, i);
            int y = Math.DivRem(cell, w, out int x);
            Unsafe.Add(ref coordRef, i) = (x << 16) | y;
        }

        CollectionsMarshal.SetCount(result, rawLen);
        Span<int> outSpan = CollectionsMarshal.AsSpan(result);
        ref int outRef = ref MemoryMarshal.GetReference(outSpan);
        outRef = turnRef;
        int outLen = 1;
        for (int i = 1; i <= firstCandidate; i++)
            outLen = EmitSegment(w, ref outRef, outLen, ref turnRef, seg, i);

        int t = firstCandidate;
        while (t < turnCount - 1)
        {
            int coordA = Unsafe.Add(ref coordRef, t);
            int ax = coordA >> 16, ay = coordA & 0xFFFF;
            int best = t + 1;
            int bestOrder = 0;
            // CanLWalk includes the starting cell in every bitmap test.
            int failures = walk[Unsafe.Add(ref turnRef, t)] == 1 ? 0 : MaxFailures;

            for (int u = t + 2; u < turnCount && failures < MaxFailures; u++)
            {
                int coordB = Unsafe.Add(ref coordRef, u);
                int bx = coordB >> 16, by = coordB & 0xFFFF;
                int order = CanLWalk(map, ax, ay, bx, by);
                if (order != 0)
                {
                    best = u;
                    bestOrder = order;
                }
                else
                {
                    failures++;
                }
            }

            if (bestOrder == 0)
            {
                // 与旧版"回拷 raw 段"等价：沿该段固定步差依次输出 seg[t] 个格子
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
    private static int CanLWalk(HpaStar2Level map, int ax, int ay, int bx, int by)
    {
        if (map.IsRowClear(ay, ax, bx) && map.IsColumnClear(bx, ay, by)) return 1;
        if (map.IsColumnClear(ax, ay, by) && map.IsRowClear(by, ax, bx)) return 2;
        return 0;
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

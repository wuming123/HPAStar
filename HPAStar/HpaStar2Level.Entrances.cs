using System.Numerics;
using System.Runtime.CompilerServices;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    public EntranceCoverOptions CoverOptions { get; }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int L2BoundaryMask(L2SuperClusterTable sc, int x, int y, int l1Mask)
    {
        int mask = 0;
        if (y == sc.Y0 && sc.Y0 > 0 && (l1Mask & (1 << (int)Side.Top)) != 0) mask |= 1 << (int)Side.Top;
        if (x == sc.X1 - 1 && sc.X1 < W && (l1Mask & (1 << (int)Side.Right)) != 0) mask |= 1 << (int)Side.Right;
        if (y == sc.Y1 - 1 && sc.Y1 < H && (l1Mask & (1 << (int)Side.Bottom)) != 0) mask |= 1 << (int)Side.Bottom;
        if (x == sc.X0 && sc.X0 > 0 && (l1Mask & (1 << (int)Side.Left)) != 0) mask |= 1 << (int)Side.Left;
        return mask;
    }

    // pair keys have a canonical side ordering supplied by FillRow/FillCol. Swapping
    // the two costs also produces the same mask. Bits always follow world x/y order.
    internal static uint SelectEntranceCover(ReadOnlySpan<int> pairs, int spacing,
        EntranceCoverOptions options)
    {
        if (pairs.Length > 32) throw new ArgumentOutOfRangeException(nameof(pairs));
        Span<int> weight = stackalloc int[32];
        Span<int> cheapDistance = stackalloc int[32];
        for (int i = 0; i < pairs.Length; i++)
        {
            int a = pairs[i] >> 8, b = pairs[i] & 255;
            weight[i] = a + b;
            cheapDistance[i] = i == 0 ? 0 : cheapDistance[i - 1]
                + Math.Min(pairs[i - 1] >> 8, pairs[i - 1] & 255) + Math.Min(a, b);
        }
        uint selected = 0;
        for (int left = 0; left < pairs.Length;)
        {
            if (pairs[left] == 0) { left++; continue; }
            int right = left;
            bool homogeneous = true;
            while (right + 1 < pairs.Length && pairs[right + 1] != 0)
            {
                right++;
                homogeneous &= pairs[right] == pairs[left];
            }
            if (homogeneous)
            {
                if (right - left < 5) selected |= 1u << ((left + right) >> 1);
                else
                {
                    selected |= (1u << left) | (1u << right);
                    if (spacing > 0)
                        for (int i = left + spacing; i < right; i += spacing) selected |= 1u << i;
                }
            }
            else
            {
                uint uncovered = right - left == 31 ? uint.MaxValue : ((1u << (right - left + 1)) - 1) << left;
                while (uncovered != 0)
                {
                    int entry = -1, best = int.MaxValue, centre = int.MaxValue;
                    for (uint bits = uncovered; bits != 0; bits &= bits - 1)
                    {
                        int i = BitOperations.TrailingZeroCount(bits), c = Math.Abs(2 * i - left - right);
                        if (weight[i] < best || (weight[i] == best && c < centre))
                        { entry = i; best = weight[i]; centre = c; }
                    }
                    selected |= 1u << entry;
                    int begin = Math.Max(left, entry - options.Radius), end = Math.Min(right, entry + options.Radius);
                    for (int i = begin; i <= end; i++)
                    {
                        bool covered = weight[entry] + Math.Abs(cheapDistance[i] - cheapDistance[entry])
                            <= weight[i] + options.Budget(weight[i]);
                        if (covered) uncovered &= ~(1u << i);
                    }
                }
                // Protect a cheap crossing in either direction even when its sum is expensive.
                for (int shift = 0; shift <= 8; shift += 8)
                {
                    int best = int.MaxValue, centre = int.MaxValue, entry = left;
                    for (int i = left; i <= right; i++)
                    {
                        int cost = (pairs[i] >> shift) & 255, c = Math.Abs(2 * i - left - right);
                        if (cost < best || (cost == best && c < centre))
                        { best = cost; centre = c; entry = i; }
                    }
                    selected |= 1u << entry;
                }
            }
            left = right + 1;
        }
        return selected;
    }

    // Selects a canonical subset of L1 entrances for L2 outer boundaries.
    // Guarantees selected ⊆ l1Mask, identical decisions from both adjacent superclusters,
    // and at least one surviving entrance per contiguous walkable run that has any L1 entrance.
    internal static uint SelectL2EntranceSubset(ReadOnlySpan<int> pairs, uint l1Mask, EntranceCoverOptions options)
    {
        if (pairs.Length > 32) throw new ArgumentOutOfRangeException(nameof(pairs));
        Span<int> weight = stackalloc int[32];
        Span<int> cheapDistance = stackalloc int[32];
        for (int i = 0; i < pairs.Length; i++)
        {
            int a = pairs[i] >> 8, b = pairs[i] & 255;
            weight[i] = a + b;
            cheapDistance[i] = i == 0 ? 0 : cheapDistance[i - 1]
                + Math.Min(pairs[i - 1] >> 8, pairs[i - 1] & 255) + Math.Min(a, b);
        }
        int radius = options.L2Radius > 0 ? options.L2Radius : options.Radius;
        uint selected = 0;
        for (int left = 0; left < pairs.Length;)
        {
            if (pairs[left] == 0) { left++; continue; }
            int right = left;
            bool homogeneous = true;
            while (right + 1 < pairs.Length && pairs[right + 1] != 0)
            {
                right++;
                homogeneous &= pairs[right] == pairs[left];
            }
            uint runMask = right - left == 31 ? uint.MaxValue : ((1u << (right - left + 1)) - 1u) << left;
            uint runL1 = l1Mask & runMask;
            if (BitOperations.PopCount(runL1) <= 1)
            {
                selected |= runL1;
            }
            else if (homogeneous)
            {
                int first = BitOperations.TrailingZeroCount(runL1);
                int last = 31 - BitOperations.LeadingZeroCount(runL1);
                selected |= (1u << first) | (1u << last);
                if (options.L2Spacing > 0)
                {
                    int prev = first;
                    for (uint bits = runL1 & ~(1u << first) & ~(1u << last); bits != 0; bits &= bits - 1)
                    {
                        int i = BitOperations.TrailingZeroCount(bits);
                        if (i - prev >= options.L2Spacing)
                        {
                            selected |= 1u << i;
                            prev = i;
                        }
                    }
                }
            }
            else
            {
                uint uncovered = runL1;
                while (uncovered != 0)
                {
                    int entry = -1, best = int.MaxValue, centre = int.MaxValue;
                    for (uint bits = uncovered; bits != 0; bits &= bits - 1)
                    {
                        int i = BitOperations.TrailingZeroCount(bits), c = Math.Abs(2 * i - left - right);
                        if (weight[i] < best || (weight[i] == best && c < centre))
                        { entry = i; best = weight[i]; centre = c; }
                    }
                    selected |= 1u << entry;
                    uncovered &= ~(1u << entry);
                    int begin = Math.Max(left, entry - radius), end = Math.Min(right, entry + radius);
                    int wEntry = weight[entry], cdEntry = cheapDistance[entry];
                    for (uint bits = uncovered; bits != 0; bits &= bits - 1)
                    {
                        int i = BitOperations.TrailingZeroCount(bits);
                        if (i < begin || i > end) continue;
                        if (wEntry + Math.Abs(cheapDistance[i] - cdEntry) <= weight[i] + options.L2Budget(weight[i]))
                            uncovered &= ~(1u << i);
                    }
                }
                for (int shift = 0; shift <= 8; shift += 8)
                {
                    int best = int.MaxValue, centre = int.MaxValue, entry = -1;
                    for (uint bits = runL1; bits != 0; bits &= bits - 1)
                    {
                        int i = BitOperations.TrailingZeroCount(bits);
                        int cost = (pairs[i] >> shift) & 255, c = Math.Abs(2 * i - left - right);
                        if (cost < best || (cost == best && c < centre))
                        { best = cost; centre = c; entry = i; }
                    }
                    if (entry >= 0) selected |= 1u << entry;
                }
            }
            left = right + 1;
        }
        return selected;
    }

    private uint ComputeL2SideKeepMask(L1ClusterTable t1, Side side)
    {
        Span<int> pairKey = stackalloc int[Cs1];
        int n = side switch
        {
            Side.Top => FillRow(t1.X0, t1.X1, t1.Y0, -1, pairKey),
            Side.Right => FillCol(t1.X1 - 1, t1.Y0, t1.Y1, +1, pairKey),
            Side.Bottom => FillRow(t1.X0, t1.X1, t1.Y1 - 1, +1, pairKey),
            _ => FillCol(t1.X0, t1.Y0, t1.Y1, -1, pairKey)
        };
        int slotBase = (int)side * 32;
        uint l1Mask = 0;
        for (int off = 0; off < n; off++)
            if (t1.Slot[slotBase + off] >= 0)
                l1Mask |= 1u << off;
        return SelectL2EntranceSubset(pairKey[..n], l1Mask, CoverOptions);
    }

    private void ComputeL2KeepMasks(int x0, int y0, int x1, int y1, L1ClusterTable t1,
        out uint topMask, out uint rightMask, out uint bottomMask, out uint leftMask)
    {
        topMask = t1.Y0 == y0 && y0 > 0 ? ComputeL2SideKeepMask(t1, Side.Top) : 0;
        rightMask = t1.X1 == x1 && x1 < W ? ComputeL2SideKeepMask(t1, Side.Right) : 0;
        bottomMask = t1.Y1 == y1 && y1 < H ? ComputeL2SideKeepMask(t1, Side.Bottom) : 0;
        leftMask = t1.X0 == x0 && x0 > 0 ? ComputeL2SideKeepMask(t1, Side.Left) : 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int FilterL2BoundaryMask(int l2Mask, int lx, int ly,
        uint topMask, uint rightMask, uint bottomMask, uint leftMask)
    {
        if ((l2Mask & (1 << (int)Side.Top)) != 0 && ((topMask >> lx) & 1u) == 0) l2Mask &= ~(1 << (int)Side.Top);
        if ((l2Mask & (1 << (int)Side.Right)) != 0 && ((rightMask >> ly) & 1u) == 0) l2Mask &= ~(1 << (int)Side.Right);
        if ((l2Mask & (1 << (int)Side.Bottom)) != 0 && ((bottomMask >> lx) & 1u) == 0) l2Mask &= ~(1 << (int)Side.Bottom);
        if ((l2Mask & (1 << (int)Side.Left)) != 0 && ((leftMask >> ly) & 1u) == 0) l2Mask &= ~(1 << (int)Side.Left);
        return l2Mask;
    }

    private L1ClusterTable BuildL1Entrances(int c)
    {
        var t = new L1ClusterTable();
        FillL1Entrances(c, t, reserveCapacity: false);
        return t;
    }

    /// <summary>把簇 c 的入口结构写入 t（t 可为池化复用的 scratch，内部大数组按容量复用）。</summary>
    private void FillL1Entrances(int c, L1ClusterTable t, bool reserveCapacity = true)
    {
        t.Cid = c;
        (t.X0, t.Y0, t.X1, t.Y1) = ClusterBounds1(c);
        t.ReserveUpdateCapacity = reserveCapacity;
        t.K = 0;   // 复用表时入口计数必须复位
        for (int i = 0; i < t.Slot.Length; i++) t.Slot[i] = -1;

        Span<byte> tmpLx = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpLy = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpSides = stackalloc byte[L1ClusterTable.MaxK];
        Span<byte> tmpOffs = stackalloc byte[L1ClusterTable.MaxK];
        Span<int> tmpGx = stackalloc int[L1ClusterTable.MaxK];
        Span<int> tmpGy = stackalloc int[L1ClusterTable.MaxK];
        Span<int> pairKey = stackalloc int[Cs1];

        if (t.Y0 > 0)
            ScanL1Side(t, Side.Top, FillRow(t.X0, t.X1, t.Y0, -1, pairKey), pairKey, t.X0, t.Y0, true, _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.X1 < W)
            ScanL1Side(t, Side.Right, FillCol(t.X1 - 1, t.Y0, t.Y1, +1, pairKey), pairKey, t.X1 - 1, t.Y0, false, _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.Y1 < H)
            ScanL1Side(t, Side.Bottom, FillRow(t.X0, t.X1, t.Y1 - 1, +1, pairKey), pairKey, t.X0, t.Y1 - 1, true, _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
        if (t.X0 > 0)
            ScanL1Side(t, Side.Left, FillCol(t.X0, t.Y0, t.Y1, -1, pairKey), pairKey, t.X0, t.Y0, false, _entranceSpacing, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);

        int k = t.K;
        t.EnsureEntranceCapacity();
        tmpLx[..k].CopyTo(t.Lx);
        tmpLy[..k].CopyTo(t.Ly);
        tmpSides[..k].CopyTo(t.Sides);
        tmpOffs[..k].CopyTo(t.Offs);
        tmpGx[..k].CopyTo(t.Gx);
        tmpGy[..k].CopyTo(t.Gy);
        t.EnsureLargeCapacity();
        t.Dist.AsSpan(0, k * k).Fill((ushort)0xFFFF);
    }

    private int FillRow(int x0, int x1, int y, int dy, Span<int> pairKey)
    {
        int n = x1 - x0;
        int rowA = y * W + x0;
        int rowB = (y + dy) * W + x0;
        for (int i = 0; i < n; i++)
        {
            byte a = Walk[rowA + i];
            byte b = Walk[rowB + i];
            pairKey[i] = (a != 0 && b != 0) ? (dy > 0 ? ((a << 8) | b) : ((b << 8) | a)) : 0;
        }
        return n;
    }

    private int FillCol(int x, int y0, int y1, int dx, Span<int> pairKey)
    {
        int n = y1 - y0;
        for (int i = 0; i < n; i++)
        {
            int row = (y0 + i) * W;
            byte a = Walk[row + x];
            byte b = Walk[row + x + dx];
            pairKey[i] = (a != 0 && b != 0) ? (dx > 0 ? ((a << 8) | b) : ((b << 8) | a)) : 0;
        }
        return n;
    }

    private void ScanL1Side(
        L1ClusterTable t, Side s, int n, Span<int> pairKey, int bx, int by, bool horiz, int spacing,
        Span<byte> tmpLx, Span<byte> tmpLy, Span<byte> tmpSides, Span<byte> tmpOffs, Span<int> tmpGx, Span<int> tmpGy)
    {
        uint mask = SelectEntranceCover(pairKey[..n], spacing, CoverOptions);
        for (int off = 0; off < n; off++)
            if ((mask & (1u << off)) != 0)
                PutL1(t, s, off, bx, by, horiz, tmpLx, tmpLy, tmpSides, tmpOffs, tmpGx, tmpGy);
    }

    private static void PutL1(
        L1ClusterTable t, Side s, int off, int bx, int by, bool horiz,
        Span<byte> tmpLx, Span<byte> tmpLy, Span<byte> tmpSides, Span<byte> tmpOffs, Span<int> tmpGx, Span<int> tmpGy)
    {
        int gx = horiz ? bx + off : bx;
        int gy = horiz ? by : by + off;
        byte lx = (byte)(gx - t.X0), ly = (byte)(gy - t.Y0);
        for (int i = 0; i < t.K; i++)
        {
            if (tmpLx[i] == lx && tmpLy[i] == ly)
            {
                tmpSides[i] |= (byte)(1 << (int)s);
                t.Slot[(int)s * 32 + off] = (sbyte)i;
                return;
            }
        }
        if (t.K >= L1ClusterTable.MaxK) return;
        int idx = t.K++;
        tmpLx[idx] = lx;
        tmpLy[idx] = ly;
        tmpSides[idx] = (byte)(1 << (int)s);
        tmpOffs[idx] = (byte)off;
        tmpGx[idx] = gx;
        tmpGy[idx] = gy;
        t.Slot[(int)s * 32 + off] = (sbyte)idx;
    }
}

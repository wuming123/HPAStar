//L1ClusterTable.cs
using System.Runtime.CompilerServices;

namespace HPAStar;

internal sealed class L1ClusterTable
{
    public const int MaxK = 128;
    public int Cid, X0, Y0, X1, Y1, K;
    public byte[] Lx = Array.Empty<byte>(), Ly = Array.Empty<byte>(), Sides = Array.Empty<byte>(), Offs = Array.Empty<byte>();
    public int[] Gx = Array.Empty<int>(), Gy = Array.Empty<int>();
    public readonly sbyte[] Slot = new sbyte[128];
    public ushort[] Dist = Array.Empty<ushort>();
    public byte[] NibbleFlowField = Array.Empty<byte>();
    internal bool ReserveUpdateCapacity;
    internal byte[] LocalCosts = Array.Empty<byte>(), LocalDirections = Array.Empty<byte>();
    internal byte UniformCost;
    // Every cell is walkable and has UniformCost. Distances and BFS parents are analytic.
    internal bool IsOpenUniform;

    internal void EnsureEntranceCapacity()
    {
        if (Lx.Length >= K) return;
        int capacity = ReserveUpdateCapacity ? Math.Min(MaxK, (K + 7) & ~7) : K;
        Lx = new byte[capacity]; Ly = new byte[capacity];
        Sides = new byte[capacity]; Offs = new byte[capacity];
        Gx = new int[capacity]; Gy = new int[capacity];
    }
    internal long BufferBytes => Lx.Length + Ly.Length + Sides.Length + Offs.Length + Slot.Length
        + 4L * (Gx.Length + Gy.Length) + 2L * Dist.Length
        + NibbleFlowField.Length + LocalCosts.Length + LocalDirections.Length;
    internal ReadOnlySpan<byte> LocalCostSpan => K == 0
        ? ReadOnlySpan<byte>.Empty : LocalCosts.AsSpan(0, Area);

    /// <summary>簇内格子数。所有大数组都以它为逻辑边界做容量复用（数组实际长度可能更大）。</summary>
    public int Area => (X1 - X0) * (Y1 - Y0);

    /// <summary>Dist 的逻辑视图（K×K）。容量复用时数组尾部可能含陈旧数据，比较/序列化一律走这里。</summary>
    public ReadOnlySpan<ushort> DistSpan => Dist.AsSpan(0, K * K);
    /// <summary>NibbleFlowField 的逻辑视图。</summary>
    public ReadOnlySpan<byte> NibbleSpan => NibbleFlowField.AsSpan(0, IsOpenUniform ? 0 : (K * Area + 1) >> 1);
    /// <summary>Grow entry distances; flow preparation allocates direction fields only for general clusters.</summary>
    public void EnsureLargeCapacity()
    {
        if (K == 0)
        {
            Dist = Array.Empty<ushort>();
            NibbleFlowField = LocalCosts = LocalDirections = Array.Empty<byte>();
            return;
        }
        int capacityK = ReserveUpdateCapacity ? Math.Min(MaxK, (K + 7) & ~7) : K;
        int d = capacityK * capacityK;
        if (Dist.Length < K * K) Dist = GC.AllocateUninitializedArray<ushort>(d);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsReachable(int entIdx, int localCell, int area)
    {
        if ((uint)localCell >= (uint)area || (uint)entIdx >= (uint)K) return false;
        if (IsOpenUniform) return true;
        int idx = entIdx * area + localCell;
        byte val = (byte)((NibbleFlowField[idx >> 1] >> ((idx & 1) << 2)) & 0x0F);
        return val != 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetDirection(int entIdx, int localCell, int area, out Dir dir)
    {
        if ((uint)localCell >= (uint)area || (uint)entIdx >= (uint)K)
        {
            dir = Dir.Up;
            return false;
        }
        if (IsOpenUniform)
        {
            int width = X1 - X0, x = localCell % width, y = localCell / width;
            if (x == Lx[entIdx] && y == Ly[entIdx]) { dir = Dir.Up; return true; }
            // Reverse parents of right/left/down/up BFS consume vertical displacement first.
            dir = y < Ly[entIdx] ? Dir.Down : y > Ly[entIdx] ? Dir.Up :
                x < Lx[entIdx] ? Dir.Right : Dir.Left;
            return true;
        }
        int idx = entIdx * area + localCell;
        byte val = (byte)((NibbleFlowField[idx >> 1] >> ((idx & 1) << 2)) & 0x0F);
        if (val == 0 || val == 5)
        {
            dir = Dir.Up;
            return val == 5;
        }
        dir = (Dir)(val - 1);
        return true;
    }
}

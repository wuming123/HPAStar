using System;
using System.Runtime.CompilerServices;

namespace HPAStar;

internal sealed class L1ClusterTable {
    public const int MaxK = 128;
    public int Cid, X0, Y0, X1, Y1, K;

    public byte[] Lx = Array.Empty<byte>(),
        Ly = Array.Empty<byte>(),
        Sides = Array.Empty<byte>(),
        Offs = Array.Empty<byte>();

    // 注意：Sides 是位掩码（1<<Side）。角落格同时属于两条边，去重时两条边都会置位——
    // 只记一条边会让抽象图丢一条有向跨界边，连通性等价性在角落格上不成立。
    // Offs 只记录首次创建时的偏移；跨边查找请按边现算：Top/Bottom→Lx，Left/Right→Ly。
    public int[] Gx = Array.Empty<int>(), Gy = Array.Empty<int>();
    public readonly sbyte[] Slot = new sbyte[128];
    public ushort[] Dist = Array.Empty<ushort>();
    public byte[] NibbleFlowField = Array.Empty<byte>();
    public ushort[] FlowDist = Array.Empty<ushort>();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsReachable(int entIdx, int localCell, int area) {
        if (localCell < 0 || localCell >= area || entIdx >= K) return false;
        int idx = entIdx * area + localCell;
        byte val = (byte)((NibbleFlowField[idx >> 1] >> ((idx & 1) << 2)) & 0x0F);
        return val != 0;
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public ushort GetFlowDistance(int entIdx, int localCell, int area)
    {
        if ((uint)localCell >= (uint)area || (uint)entIdx >= (uint)K)
            return ushort.MaxValue;

        return FlowDist[entIdx * area + localCell];
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetDirection(int entIdx, int localCell, int area, out Dir dir) {
        if (localCell < 0 || localCell >= area || entIdx >= K) {
            dir = Dir.Up;
            return false;
        }

        int idx = entIdx * area + localCell;
        byte val = (byte)((NibbleFlowField[idx >> 1] >> ((idx & 1) << 2)) & 0x0F);
        if (val == 0 || val == 5) {
            dir = Dir.Up;
            return val == 5;
        }

        dir = (Dir)(val - 1);
        return true;
    }
}

using System;

namespace HPAStar;

internal sealed class L2SuperClusterTable {
    public const int MaxK = 512;
    public int Cid, X0, Y0, X1, Y1, K;
    public int[] Gx = Array.Empty<int>(), Gy = Array.Empty<int>();
    public readonly short[] Slot = new short[512];
    public int[] CompId = Array.Empty<int>();
    public ushort[] LocalGroup = Array.Empty<ushort>();
    public int[] L1Cid = Array.Empty<int>(), L1EntIdx = Array.Empty<int>();
    public byte[] Sides = Array.Empty<byte>();
    public byte[] Offs = Array.Empty<byte>();
    public int[] AdjOffset = Array.Empty<int>();
    public short[] AdjTarget = Array.Empty<short>();
    public ushort[] AdjWeight = Array.Empty<ushort>();
    public readonly int[] L1Offsets = new int[17];
    public int TotalL1Nodes;
    public int[] L1NodeToGlobal = Array.Empty<int>();
    public int[] L2EntToFlatL1 = Array.Empty<int>();
    // 行式距离只在建表时使用，转置完成后释放。
    public ushort[] L2ToL1Dist = Array.Empty<ushort>();
    
    public ushort[] L2ToL1DistT = Array.Empty<ushort>();
    public short[] L2ToL1Parent = Array.Empty<short>();
}

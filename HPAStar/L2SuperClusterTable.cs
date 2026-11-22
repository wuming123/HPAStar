using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;

namespace HPAStar;

internal sealed class L2SuperClusterTable {
    public const int MaxK = 512;
    public const int Unreachable = int.MaxValue;
    internal const int AdjTargetBits = 9;
    internal const uint AdjTargetMask = MaxK - 1;
    internal const int MaxPackedAdjWeight = (int)(uint.MaxValue >> AdjTargetBits);
    public int Cid, X0, Y0, X1, Y1, K;
    public int[] Gx = Array.Empty<int>(), Gy = Array.Empty<int>();
    public readonly short[] Slot = new short[512];
    public int[] CompId = Array.Empty<int>();
    public ushort[] LocalGroup = Array.Empty<ushort>();
    public int[] L1Cid = Array.Empty<int>(), L1EntIdx = Array.Empty<int>();
    public byte[] Sides = Array.Empty<byte>();
    public int[] AdjOffset = Array.Empty<int>();
    public short[] AdjTarget = Array.Empty<short>();
    public int[] AdjWeight = Array.Empty<int>();
    internal uint[] PackedAdjacency = Array.Empty<uint>();
    public readonly int[] L1Offsets = new int[17];
    public int TotalL1Nodes;
    public int[] L1NodeToGlobal = Array.Empty<int>();
    public int[] L2EntToFlatL1 = Array.Empty<int>();
    // L1 距离最多 1023 * 31；L2 可跨越整个 128×128 超簇，必须保留 int 精度。
    public int[] L2ToL1DistT = Array.Empty<int>();
    internal ushort[] CompactDistances = Array.Empty<ushort>();
    public short[] L2ToL1Parent = Array.Empty<short>();
    internal bool ReserveUpdateCapacity;

    internal long BufferBytes => 4L * (Gx.Length + Gy.Length + CompId.Length + L1Cid.Length
        + L1EntIdx.Length + AdjOffset.Length + AdjWeight.Length + PackedAdjacency.Length + L1Offsets.Length
        + L1NodeToGlobal.Length + L2EntToFlatL1.Length + L2ToL1DistT.Length)
        + 2L * (Slot.Length + LocalGroup.Length + AdjTarget.Length + L2ToL1Parent.Length + CompactDistances.Length)
        + Sides.Length;

    internal int DistanceCapacity => CompactDistances.Length + L2ToL1DistT.Length;
    internal int DistanceElementBytes => CompactDistances.Length == 0 ? sizeof(int) : sizeof(ushort);
    internal int AdjacencyElementBytes => AdjWeight.Length != 0 ? sizeof(short) + sizeof(int) : sizeof(uint);
    public ReadOnlySpan<short> ParentSpan => L2ToL1Parent.AsSpan(0, K * TotalL1Nodes);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int ReadDistance(int index)
    {
        var compact = Volatile.Read(ref CompactDistances);
        if (compact.Length == 0) return L2ToL1DistT[index];
        int value = compact[index];
        return value == ushort.MaxValue ? Unreachable : value;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector256<int> ReadDistances256(int index)
    {
        var compact = CompactDistances;
        if (compact.Length == 0)
            return Vector256.LoadUnsafe(ref MemoryMarshal.GetArrayDataReference(L2ToL1DistT), (nuint)index);
        var bits = Vector128.LoadUnsafe(ref MemoryMarshal.GetArrayDataReference(compact), (nuint)index);
        var values = Vector256.WidenLower(bits.ToVector256Unsafe()).AsInt32();
        return Vector256.ConditionalSelect(Vector256.Equals(values, Vector256.Create((int)ushort.MaxValue)),
            Vector256.Create(Unreachable), values);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector128<int> ReadDistances128(int index)
    {
        var compact = CompactDistances;
        if (compact.Length == 0)
            return Vector128.LoadUnsafe(ref MemoryMarshal.GetArrayDataReference(L2ToL1DistT), (nuint)index);
        var bits = Vector64.LoadUnsafe(ref MemoryMarshal.GetArrayDataReference(compact), (nuint)index);
        var values = Vector128.WidenLower(bits.ToVector128Unsafe()).AsInt32();
        return Vector128.ConditionalSelect(Vector128.Equals(values, Vector128.Create((int)ushort.MaxValue)),
            Vector128.Create(Unreachable), values);
    }

    internal bool DistancesEqual(L2SuperClusterTable other)
    {
        int count = K * TotalL1Nodes;
        if (count != other.K * other.TotalL1Nodes) return false;
        if (CompactDistances.Length != 0 && other.CompactDistances.Length != 0)
            return CompactDistances.AsSpan(0, count).SequenceEqual(other.CompactDistances.AsSpan(0, count));
        if (L2ToL1DistT.Length != 0 && other.L2ToL1DistT.Length != 0)
            return L2ToL1DistT.AsSpan(0, count).SequenceEqual(other.L2ToL1DistT.AsSpan(0, count));
        for (int i = 0; i < count; i++)
            if (ReadDistance(i) != other.ReadDistance(i)) return false;
        return true;
    }

    internal void PromoteDistances()
    {
        var compact = CompactDistances;
        if (compact.Length == 0) return;
        var wide = GC.AllocateUninitializedArray<int>(compact.Length);
        int count = K * TotalL1Nodes;
        for (int i = 0; i < count; i++)
            wide[i] = compact[i] == ushort.MaxValue ? Unreachable : compact[i];
        L2ToL1DistT = wide;
        Volatile.Write(ref CompactDistances, Array.Empty<ushort>());
    }

    public void EnsureDistanceCapacity()
    {
        int count = K * TotalL1Nodes;
        if (count == 0)
        {
            L2ToL1DistT = Array.Empty<int>(); CompactDistances = Array.Empty<ushort>(); L2ToL1Parent = Array.Empty<short>();
            return;
        }
        int capacity = ReserveUpdateCapacity ? GrowthCapacity(count) : count;
        if (L2ToL1DistT.Length != 0)
        {
            if (L2ToL1DistT.Length < count) L2ToL1DistT = GC.AllocateUninitializedArray<int>(capacity);
        }
        else if (CompactDistances.Length < count)
            CompactDistances = GC.AllocateUninitializedArray<ushort>(capacity);
        if (L2ToL1Parent.Length < count) L2ToL1Parent = GC.AllocateUninitializedArray<short>(capacity);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal int ReadAdjacencyTarget(int index)
    {
        var packed = PackedAdjacency;
        return packed.Length != 0 ? (int)(packed[index] & AdjTargetMask) : AdjTarget[index];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ReadAdjacencyEdge(int index, out int target, out int weight)
    {
        var packed = PackedAdjacency;
        if (packed.Length != 0)
        {
            uint edge = packed[index];
            target = (int)(edge & AdjTargetMask);
            weight = (int)(edge >> AdjTargetBits);
        }
        else
        {
            target = AdjTarget[index];
            weight = AdjWeight[index];
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void WriteAdjacencyEdge(int index, int target, int weight)
    {
        var packed = PackedAdjacency;
        if (packed.Length != 0)
            packed[index] = ((uint)weight << AdjTargetBits) | (uint)target;
        else
        {
            AdjTarget[index] = (short)target;
            AdjWeight[index] = weight;
        }
    }

    internal bool AdjacencyEqual(L2SuperClusterTable other)
    {
        int count = AdjOffset[K];
        if (count != other.AdjOffset[other.K]) return false;
        if (count == 0) return true;
        if (PackedAdjacency.Length != 0 && other.PackedAdjacency.Length != 0)
            return PackedAdjacency.AsSpan(0, count).SequenceEqual(other.PackedAdjacency.AsSpan(0, count));
        if (AdjWeight.Length != 0 && other.AdjWeight.Length != 0)
            return AdjTarget.AsSpan(0, count).SequenceEqual(other.AdjTarget.AsSpan(0, count))
                && AdjWeight.AsSpan(0, count).SequenceEqual(other.AdjWeight.AsSpan(0, count));
        for (int i = 0; i < count; i++)
        {
            ReadAdjacencyEdge(i, out int target, out int weight);
            other.ReadAdjacencyEdge(i, out int otherTarget, out int otherWeight);
            if (target != otherTarget || weight != otherWeight) return false;
        }
        return true;
    }

    internal bool AdjacencyTargetsEqual(L2SuperClusterTable other)
    {
        int count = AdjOffset[K];
        if (count != other.AdjOffset[other.K]) return false;
        if (AdjTarget.Length != 0 && other.AdjTarget.Length != 0)
            return AdjTarget.AsSpan(0, count).SequenceEqual(other.AdjTarget.AsSpan(0, count));
        int i = 0;
        if (Vector256.IsHardwareAccelerated && PackedAdjacency.Length != 0 && other.PackedAdjacency.Length != 0)
        {
            ref uint a = ref MemoryMarshal.GetArrayDataReference(PackedAdjacency);
            ref uint b = ref MemoryMarshal.GetArrayDataReference(other.PackedAdjacency);
            var mask = Vector256.Create(AdjTargetMask);
            for (; i + Vector256<uint>.Count <= count; i += Vector256<uint>.Count)
                if (((Vector256.LoadUnsafe(ref a, (nuint)i) ^ Vector256.LoadUnsafe(ref b, (nuint)i)) & mask) != Vector256<uint>.Zero)
                    return false;
        }
        for (; i < count; i++)
            if (ReadAdjacencyTarget(i) != other.ReadAdjacencyTarget(i)) return false;
        return true;
    }

    internal void PromoteAdjacency()
    {
        var packed = PackedAdjacency;
        if (packed.Length == 0) return;
        int count = AdjOffset[K];
        EnsureAdjacencyCapacity(count, requiresWide: true);
        for (int i = 0; i < count; i++)
        {
            AdjTarget[i] = (short)(packed[i] & AdjTargetMask);
            AdjWeight[i] = (int)(packed[i] >> AdjTargetBits);
        }
    }

    public void EnsureAdjacencyCapacity(int count, bool requiresWide = false)
    {
        if (AdjOffset.Length < K + 1) AdjOffset = GC.AllocateUninitializedArray<int>(K + 1);
        if (count == 0) return;
        int capacity = ReserveUpdateCapacity ? GrowthCapacity(count) : count;
        if (requiresWide || AdjWeight.Length != 0)
        {
            PackedAdjacency = Array.Empty<uint>();
            if (AdjTarget.Length < count) AdjTarget = GC.AllocateUninitializedArray<short>(capacity);
            if (AdjWeight.Length < count) AdjWeight = GC.AllocateUninitializedArray<int>(capacity);
        }
        else if (PackedAdjacency.Length < count)
            PackedAdjacency = GC.AllocateUninitializedArray<uint>(capacity);
    }

    // Modest slack and 4096-entry size classes amortize changes in entrance counts;
    // unlike power-of-two growth this stays close to logical table size.
    private static int GrowthCapacity(int count) => count == 0 ? 0 : (count + count / 8 + 4095) & ~4095;
}

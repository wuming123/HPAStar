using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace HPAStar;

public sealed partial class QueryContext2Level
{
    internal static bool UseL2QuerySimd = Environment.GetEnvironmentVariable("HPA_QUERY_SIMD") != "0";

    private unsafe void RelaxL2InternalRow(L2SuperClusterTable sc, int row, int u, int gu,
        int cBase, int gx, int gy, int bestGoalG)
    {
        int index = sc.AdjOffset[row], end = sc.AdjOffset[row + 1];
        if (sc.PackedAdjacency.Length != 0)
        {
            RelaxPackedL2InternalRow(sc.PackedAdjacency, index, end, u, gu, cBase, gx, gy, bestGoalG);
            return;
        }
        if (UseL2QuerySimd && Avx2.IsSupported && end - index >= 32)
        {
            ref short targets = ref MemoryMarshal.GetArrayDataReference(sc.AdjTarget);
            ref int weights = ref MemoryMarshal.GetArrayDataReference(sc.AdjWeight);
            var addition = Vector256.Create(gu);
            fixed (int* current = &_aG2[cBase])
            {
                for (; index + 8 <= end; index += 8)
                {
                    var ids = Avx2.ConvertToVector256Int32(Vector128.LoadUnsafe(ref targets, (nuint)index));
                    var old = Avx2.GatherVector256(current, ids, 4);
                    var next = Vector256.LoadUnsafe(ref weights, (nuint)index) + addition;
                    uint mask = Vector256.ExtractMostSignificantBits(Vector256.LessThan(next, old));
                    while (mask != 0)
                    {
                        int lane = BitOperations.TrailingZeroCount(mask); mask &= mask - 1;
                        RelaxL2InternalCandidate(u, gu, cBase, sc.AdjTarget[index + lane], sc.AdjWeight[index + lane], gx, gy, bestGoalG);
                    }
                }
            }
        }
        for (; index < end; index++)
            RelaxL2InternalCandidate(u, gu, cBase, sc.AdjTarget[index], sc.AdjWeight[index], gx, gy, bestGoalG);
    }

    private unsafe void RelaxPackedL2InternalRow(uint[] packed, int index, int end,
        int u, int gu, int cBase, int gx, int gy, int bestGoalG)
    {
        if (UseL2QuerySimd && Avx2.IsSupported && end - index >= 32)
        {
            ref uint edges = ref MemoryMarshal.GetArrayDataReference(packed);
            var targetMask = Vector256.Create(L2SuperClusterTable.AdjTargetMask);
            var addition = Vector256.Create(gu);
            fixed (int* current = &_aG2[cBase])
            {
                for (; index + 8 <= end; index += 8)
                {
                    var values = Vector256.LoadUnsafe(ref edges, (nuint)index);
                    var ids = (values & targetMask).AsInt32();
                    var old = Avx2.GatherVector256(current, ids, 4);
                    var next = Avx2.ShiftRightLogical(values, L2SuperClusterTable.AdjTargetBits).AsInt32() + addition;
                    uint mask = Vector256.ExtractMostSignificantBits(Vector256.LessThan(next, old));
                    while (mask != 0)
                    {
                        int lane = BitOperations.TrailingZeroCount(mask);
                        mask &= mask - 1;
                        uint edge = packed[index + lane];
                        RelaxL2InternalCandidate(u, gu, cBase, (int)(edge & L2SuperClusterTable.AdjTargetMask),
                            (int)(edge >> L2SuperClusterTable.AdjTargetBits), gx, gy, bestGoalG);
                    }
                }
            }
        }
        for (; index < end; index++)
        {
            uint edge = packed[index];
            RelaxL2InternalCandidate(u, gu, cBase, (int)(edge & L2SuperClusterTable.AdjTargetMask),
                (int)(edge >> L2SuperClusterTable.AdjTargetBits), gx, gy, bestGoalG);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RelaxL2InternalCandidate(int u, int gu, int cBase, int j, int weight, int gx, int gy, int bestGoalG)
    {
        int ng = gu + weight, v = cBase | j;
        ref int oldG = ref Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_aG2), v);
        if (ng >= oldG) return;
        if (oldG == int.MaxValue)
        {
            int pos = Unsafe.Add(ref MemoryMarshal.GetArrayDataReference(_h.FlatPos2), v);
            int tie = Heuristic(pos >> 16, pos & 0xFFFF, gx, gy);
            int hv = _useAdvancedHeuristic ? L2Heuristic(v, tie) : WeightedDistance(tie);
            int f = ng + hv;
            if (f >= bestGoalG) return;
            oldG = ng; _aCf2[v] = u;
            if (PerfTicks) L2Pushes++;
            HpPush2(v, f, tie);
        }
        else
        {
            int delta = oldG - ng;
            oldG = ng; _aCf2[v] = u;
            HpDecreaseKey2(v, delta);
        }
    }
}

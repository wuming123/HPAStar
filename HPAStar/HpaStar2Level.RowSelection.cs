using System.Numerics;
using System.Runtime.Intrinsics;

namespace HPAStar;

public sealed partial class HpaStar2Level
{
    // Caller clears needs. Only layout-compatible old rows enter this routine.
    internal static void SelectChangedRows(L2SuperClusterTable old,
        ReadOnlySpan<(int u, int v, int before, int after)> changed, bool[] needs)
    {
        int k = old.K, remaining = k;
        Span<byte> pending = stackalloc byte[(k + 7) / 8];
        pending.Fill(255);
        if ((k & 7) != 0) pending[^1] = (byte)((1 << (k & 7)) - 1);
        var infinity = Vector256.Create(int.MaxValue);
        foreach (var edge in changed)
        {
            bool increase = edge.after > edge.before;
            if (edge.after == edge.before) continue;
            int cost = increase ? edge.before : edge.after;
            int uBase = edge.u * k, vBase = edge.v * k;
            for (int i = 0; i < k; i += 8)
            {
                uint active = pending[i >> 3];
                if (active == 0) continue;
                uint candidates = 0;
                if (Vector256.IsHardwareAccelerated && i + 8 <= k)
                {
                    var du = old.ReadDistances256(uBase + i);
                    var dv = old.ReadDistances256(vBase + i);
                    var finite = ~Vector256.Equals(du, infinity);
                    // Mask unreachable lanes before addition, never add to MaxValue.
                    var sum = (du & finite) + Vector256.Create(cost);
                    var match = increase ? Vector256.Equals(sum, dv) : Vector256.LessThanOrEqual(sum, dv);
                    candidates = Vector256.ExtractMostSignificantBits(match & finite) & active;
                }
                else
                {
                    uint bits = active;
                    while (bits != 0)
                    {
                        int lane = BitOperations.TrailingZeroCount(bits); bits &= bits - 1;
                        int du = old.ReadDistance(uBase + i + lane);
                        if (du == int.MaxValue) continue;
                        int dv = old.ReadDistance(vBase + i + lane);
                        if (increase ? du + cost == dv : du + cost <= dv) candidates |= 1u << lane;
                    }
                }
                while (candidates != 0)
                {
                    int lane = BitOperations.TrailingZeroCount(candidates); candidates &= candidates - 1;
                    int row = i + lane;
                    // Tightness is necessary, not sufficient: retain the actual parent check.
                    if (increase && old.L2ToL1Parent[row * old.TotalL1Nodes + edge.v] != edge.u) continue;
                    needs[row] = true;
                    pending[i >> 3] &= (byte)~(1 << lane);
                    if (--remaining == 0) return;
                }
            }
        }
    }
}

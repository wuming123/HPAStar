using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace HPAStar;

public sealed partial class QueryContext2Level
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static long PackPriority(int id, int f, int h) =>
        // 加权启发式可能超过 4095；只截平 tie-break，f 保留完整加权值。
        ((long)f << 30) | ((long)Math.Min(h, 0xFFF) << 18) | (uint)(id & 0x3FFFF);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void HpPush(int id, int f, int h)
    {
        int i = _hCount++;
        if (i >= _heap.Length)
        {
            _hCount--;
            return;
        }
        long val = PackPriority(id, f, h);
        while (i > 0)
        {
            int p = (i - 1) >> 2;
            if (_heap[p] <= val) break;
            _heap[i] = _heap[p];
            i = p;
        }
        _heap[i] = val;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int HpPop(out int f)
    {
        long topVal = _heap[0];
        int topId = (int)(topVal & 0x3FFFF);
        f = (int)(topVal >> 30);
        int n = --_hCount;
        if (n == 0) return topId;
        long val = _heap[n];
        int i = 0;
        while (true)
        {
            int c = (i << 2) + 1;
            if (c >= n) break;
            int end = c + 4 < n ? c + 4 : n;
            long best = _heap[c];
            int bestI = c;
            for (int k = c + 1; k < end; k++)
            {
                if (_heap[k] < best)
                {
                    best = _heap[k];
                    bestI = k;
                }
            }
            if (best >= val) break;
            _heap[i] = best;
            i = bestI;
        }
        _heap[i] = val;
        return topId;
    }

    // L2 四叉堆通过下标索引执行 decrease-key。
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void HpPush2(int id, int f, int h) => HpPush2In(_heap, _heapIdx2, ref _hCount, id, f, h);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void HpDecreaseKey2(int id, int deltaG) => HpDecreaseKey2In(_heap, _heapIdx2, id, deltaG);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int HpPop2() => HpPop2In(_heap, _heapIdx2, ref _hCount);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpPush2In(long[] heap, int[] heapIdx, ref int hCount, int id, int f, int h)
    {
        ref long heapRef = ref MemoryMarshal.GetArrayDataReference(heap);
        ref int heapIdxRef = ref MemoryMarshal.GetArrayDataReference(heapIdx);
        int i = hCount++;
        long val = PackPriority(id, f, h);
        while (i > 0)
        {
            int p = (i - 1) >> 2;
            long pv = Unsafe.Add(ref heapRef, p);
            if (pv <= val) break;
            Unsafe.Add(ref heapRef, i) = pv;
            Unsafe.Add(ref heapIdxRef, (int)pv & 0x3FFFF) = i;
            i = p;
        }
        Unsafe.Add(ref heapRef, i) = val;
        Unsafe.Add(ref heapIdxRef, id) = i;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void HpDecreaseKey2In(long[] heap, int[] heapIdx, int id, int deltaG)
    {
        ref long heapRef = ref MemoryMarshal.GetArrayDataReference(heap);
        ref int heapIdxRef = ref MemoryMarshal.GetArrayDataReference(heapIdx);
        int i = Unsafe.Add(ref heapIdxRef, id);
        long val = Unsafe.Add(ref heapRef, i) - ((long)deltaG << 30);
        if (i > 0)
        {
            int p = (i - 1) >> 2;
            long pv = Unsafe.Add(ref heapRef, p);
            if (pv > val)
            {
                do
                {
                    Unsafe.Add(ref heapRef, i) = pv;
                    Unsafe.Add(ref heapIdxRef, (int)pv & 0x3FFFF) = i;
                    i = p;
                    if (i == 0) break;
                    p = (i - 1) >> 2;
                    pv = Unsafe.Add(ref heapRef, p);
                } while (pv > val);
                Unsafe.Add(ref heapRef, i) = val;
                Unsafe.Add(ref heapIdxRef, id) = i;
                return;
            }
        }
        Unsafe.Add(ref heapRef, i) = val;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int HpPop2In(long[] heap, int[] heapIdx, ref int hCount)
    {
        ref long heapRef = ref MemoryMarshal.GetArrayDataReference(heap);
        ref int heapIdxRef = ref MemoryMarshal.GetArrayDataReference(heapIdx);
        long topVal = heapRef;
        int topId = (int)topVal & 0x3FFFF;
        int n = --hCount;
        if (n == 0) return topId;
        long val = Unsafe.Add(ref heapRef, n);
        int i = 0;
        while (true)
        {
            int c = (i << 2) + 1;
            if (c + 3 < n)
            {
                long v0 = Unsafe.Add(ref heapRef, c);
                long v1 = Unsafe.Add(ref heapRef, c + 1);
                long v2 = Unsafe.Add(ref heapRef, c + 2);
                long v3 = Unsafe.Add(ref heapRef, c + 3);
                int i01 = v1 < v0 ? c + 1 : c;
                long b01 = v1 < v0 ? v1 : v0;
                int i23 = v3 < v2 ? c + 3 : c + 2;
                long b23 = v3 < v2 ? v3 : v2;
                int bestI = b23 < b01 ? i23 : i01;
                long best = b23 < b01 ? b23 : b01;
                if (best >= val) break;
                Unsafe.Add(ref heapRef, i) = best;
                Unsafe.Add(ref heapIdxRef, (int)best & 0x3FFFF) = i;
                i = bestI;
            }
            else
            {
                if (c >= n) break;
                long best = Unsafe.Add(ref heapRef, c);
                int bestI = c;
                if (c + 1 < n)
                {
                    long v1 = Unsafe.Add(ref heapRef, c + 1);
                    if (v1 < best) { best = v1; bestI = c + 1; }
                    if (c + 2 < n)
                    {
                        long v2 = Unsafe.Add(ref heapRef, c + 2);
                        if (v2 < best) { best = v2; bestI = c + 2; }
                    }
                }
                if (best >= val) break;
                Unsafe.Add(ref heapRef, i) = best;
                Unsafe.Add(ref heapIdxRef, (int)best & 0x3FFFF) = i;
                i = bestI;
                break;
            }
        }
        Unsafe.Add(ref heapRef, i) = val;
        Unsafe.Add(ref heapIdxRef, (int)val & 0x3FFFF) = i;
        return topId;
    }
}

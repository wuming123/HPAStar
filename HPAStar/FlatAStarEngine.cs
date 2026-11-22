//FlatAStarEngine.cs
using System.Runtime.CompilerServices;

namespace HPAStar;

public sealed class FlatAStarEngine
{
    private readonly int _w, _h;
    private readonly byte[] _walk;
    private int _searchId;
    private readonly int[] _parent, _g, _gId, _closed, _path;
    private readonly long[] _heap;
    private int _hCount;

    public FlatAStarEngine(byte[] walk, int w, int h)
    {
        _w = w;
        _h = h;
        _walk = walk;
        int n = w * h;
        _parent = new int[n];
        _g = new int[n];
        _gId = new int[n];
        _closed = new int[n];
        _path = new int[n];
        _heap = new long[n + 2];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static long PackPriority(int id, int f, int h) =>
        // 2048² 格子占 22 bit，曼哈顿距离占 12 bit，f 有 29 bit 正数空间。
        ((long)f << 34) | ((long)(h & 0xFFF) << 22) | (uint)(id & 0x3FFFFF);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void HpPush(int id, int f, int h)
    {
        int i = _hCount++;
        long val = PackPriority(id, f, h);
        while (i > 0)
        {
            int p = (i - 1) >> 1;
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
        int topId = (int)(topVal & 0x3FFFFF);
        f = (int)(topVal >> 34);
        int n = --_hCount;
        if (n == 0) return topId;
        long val = _heap[n];
        int i = 0;
        while (true)
        {
            int l = (i << 1) + 1;
            if (l >= n) break;
            int r = l + 1;
            int best = (r < n && _heap[r] < _heap[l]) ? r : l;
            if (_heap[best] >= val) break;
            _heap[i] = _heap[best];
            i = best;
        }
        _heap[i] = val;
        return topId;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Heuristic(int ax, int ay, int bx, int by) => Math.Abs(ax - bx) + Math.Abs(ay - by);

    public bool TryFindPath(int sx, int sy, int gx, int gy, List<int> result)
    {
        result.Clear();
        int s = sy * _w + sx, g = gy * _w + gx;
        if (_walk[s] == 0 || _walk[g] == 0) return false;
        if (_searchId == int.MaxValue)
        {
            Array.Clear(_gId);
            Array.Clear(_closed);
            _searchId = 0;
        }
        _searchId++;
        _hCount = 0;
        _g[s] = 0;
        _gId[s] = _searchId;
        _parent[s] = -2;
        int h0 = Heuristic(sx, sy, gx, gy);
        HpPush(s, h0, h0);

        while (_hCount > 0)
        {
            int u = HpPop(out _);
            if (_closed[u] == _searchId) continue;
            _closed[u] = _searchId;
            if (u == g)
            {
                int n = 0;
                for (int p = g; ; p = _parent[p])
                {
                    _path[n++] = p;
                    if (p == s) break;
                }
                for (int i = n - 1; i >= 0; i--) result.Add(_path[i]);
                return true;
            }
            int gu = _g[u], ux = u % _w, uy = u / _w;
            TryStep(u, gu, ux + 1, uy, gx, gy);
            TryStep(u, gu, ux - 1, uy, gx, gy);
            TryStep(u, gu, ux, uy + 1, gx, gy);
            TryStep(u, gu, ux, uy - 1, gx, gy);
        }
        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void TryStep(int u, int gu, int vx, int vy, int gx, int gy)
    {
        if ((uint)vx >= (uint)_w || (uint)vy >= (uint)_h) return;
        int v = vy * _w + vx;
        if (_closed[v] == _searchId) return;
        byte w = _walk[v];
        if (w == 0) return;
        int ng = gu + w;
        int currentG = (_gId[v] == _searchId) ? _g[v] : int.MaxValue;
        if (ng < currentG)
        {
            _g[v] = ng;
            _gId[v] = _searchId;
            _parent[v] = u;
            int hv = Heuristic(vx, vy, gx, gy);
            HpPush(v, ng + hv, hv);
        }
    }
}

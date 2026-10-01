using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace HPAStar;

/// <summary>
/// 把 HPA* 交出来的路径折直。
///
/// 为什么需要这一步：HPA* 的跨界只能走「入口格」，而入口是**按边预先切好**的
/// （长开口段只在两端放入口，见 HpaStar2Level.ScanL1Side）。于是明明可以直着走过去的地方，
/// 路径也会先沿边界拐到入口、跨过去、再拐回来——实测在开阔地形上最差多绕 28 格，
/// 300 次随机查询里有 43 次多绕 5 格以上。玩家看到的就是「明明能直接走，却绕了一圈」。
///
/// 为什么不靠加密入口来解决：入口密度直接决定内存与建表时间（入口数 × 簇内格数 的流场）。
/// 实测 1024×1024 开阔图上，入口间距 4 要 58MB / 276ms，间距 8 要 23MB / 186ms，
/// 而默认（只在两端）只要 12MB / 70ms；代价换来的是「最差多绕 2~4 格」。
/// 折直这一步是纯后处理：零额外内存、每次查询几十微秒，就能把开阔地形上的多余拐弯全部去掉。
///
/// 折直的方式：只在**转折点**之间尝试走 L 形（先横后竖 / 先竖后横）。
/// 路径本身是一串直段，多余的绕路表现为直段之间多拐了几个弯，所以只要能把
/// 相隔较远的两个转折点直接连起来，绕路就消失了。L 形保证结果依旧是四邻接的合法路径，
/// 且每一格都按引擎的规矩重新判过可走性（<c>== 1</c>），不会折出穿墙的捷径。
///
/// 代价的上界是「只会变短」：L 形的长度是两点的曼哈顿距离，不会超过原来那一段的长度。
/// </summary>
internal static class PathSmoother {
    /// <summary>每个起点累计失败次数的上限，避免长路径上退化成平方复杂度。</summary>
    private const int MaxFailures = 8;

    /// <summary>
    /// 原地折直 <paramref name="path"/>。scratch / turns / via 都是调用方持有的复用缓冲，
    /// 这样每次查询零分配（路径查询在模拟线程上，按一下鼠标就可能来一次）。
    /// </summary>
    public static void Smooth(HpaStar2Level map, int w, List<int> path,
                              List<int> scratch, List<int> turns, List<int> via) {
        int n = path.Count;
        if (n <= 3)
            return; // 两个格子的路径没得折；三个格子最多拐一个弯，折出来也一样长

        // 转折点：方向改变的地方。首尾也算，这样扫描时不必为边界写特例。
        turns.Clear();
        turns.Add(0);
        for (int i = 1; i < n - 1; i++) {
            if (path[i] - path[i - 1] != path[i + 1] - path[i])
                turns.Add(i);
        }
        turns.Add(n - 1);
        if (turns.Count <= 2)
            return; // 一条直线，没有可折的

        scratch.Clear();
        scratch.Add(path[0]);

        int t = 0;
        while (t < turns.Count - 1) {
            // 尽量连到最远的那个转折点；连不过去就往前退一格再试。
            // 每个起点累计失败次数有界，避免转折点很多时退化成平方级。
            int best = t + 1;
            int bestOrder = 0;
            int failures = 0;
            for (int u = t + 2; u < turns.Count && failures < MaxFailures; u++) {
                int order = CanLWalk(map, w, path[turns[t]], path[turns[u]]);
                if (order != 0) {
                    best = u;
                    bestOrder = order;
                }
                else
                    failures++;
            }

            if (bestOrder == 0)
                bestOrder = CanLWalk(map, w, path[turns[t]], path[turns[best]]);
            if (bestOrder == 0) {
                // 连相邻的转折点都折不动（那一段本身就不是 L 形）：原样搬过来
                for (int k = turns[t] + 1; k <= turns[best]; k++)
                    scratch.Add(path[k]);
            }
            else {
                AppendLWalk(w, path[turns[t]], path[turns[best]], bestOrder == 1, via);
                scratch.AddRange(via);
            }
            t = best;
        }

        path.Clear();
        path.AddRange(scratch);
    }

    /// <summary>
    /// 返回可走的 L 形顺序：1=先横后竖，2=先竖后横，0=不可走。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CanLWalk(HpaStar2Level map, int w, int a, int b) {
        int ax = a % w, ay = a / w, bx = b % w, by = b / w;
        if (map.IsRowClear(ay, ax, bx) && map.IsColumnClear(bx, ay, by)) return 1;
        if (map.IsColumnClear(ax, ay, by) && map.IsRowClear(by, ax, bx)) return 2;
        return 0;
    }

    private static void AppendLWalk(int w, int a, int b, bool horizontalFirst, List<int> via) {
        via.Clear();
        int cx = a % w, cy = a / w;
        int bx = b % w, by = b / w;

        if (horizontalFirst) {
            AppendX(w, ref cx, cy, bx, via);
            AppendY(w, cx, ref cy, by, via);
        }
        else {
            AppendY(w, cx, ref cy, by, via);
            AppendX(w, ref cx, cy, bx, via);
        }
    }

    /// <summary>
    /// 候选路径检查通过后，将 x 轴格子写入结果。
    /// </summary>
    private static void AppendX(int w, ref int cx, int cy, int target, List<int> via) {
        int step = Math.Sign(target - cx);
        while (cx != target) {
            cx += step;
            via.Add(cy * w + cx);
        }
    }

    /// <summary>候选路径检查通过后，将 y 轴格子写入结果。</summary>
    private static void AppendY(int w, int cx, ref int cy, int target, List<int> via) {
        int step = Math.Sign(target - cy);
        while (cy != target) {
            cy += step;
            via.Add(cy * w + cx);
        }
    }
}

namespace HPAStar;

/// <summary>ApplyUpdates 分阶段耗时统计（诊断用，Enabled=false 时只剩几次分支判断的开销）</summary>
internal static class UpdatePhaseStats {
    public static bool Enabled = false;
    public static long L1Ticks, L2Ticks, FastLookupTicks, CompTicks;
    public static int CompL2Runs;
    public static int L2RowsRebuilt, L2RowsReused;

    public static void Reset() {
        L1Ticks = L2Ticks = FastLookupTicks = CompTicks = 0;
        CompL2Runs = 0;
        L2RowsRebuilt = L2RowsReused = 0;
    }
}

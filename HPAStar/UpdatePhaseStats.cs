namespace HPAStar;

/// <summary>ApplyUpdates 分阶段耗时统计（诊断用，Enabled=false 时只剩几次分支判断的开销）</summary>
internal static class UpdatePhaseStats {
    public static bool Enabled = false;
    public static long L1Ticks, L2Ticks, FastLookupTicks, CompTicks;
    public static int CompL2Runs;
    public static int L2RowsRebuilt, L2RowsReused;
    public static int L2RowsRepaired, L2RepairFallback;

    // 细粒度拆分（诊断用）
    public static long L1EntTicks, L1FlowTicks, L1CmpTicks;
    public static long L1PrepTicks, L1BfsTicks, L1FinTicks;
    public static int L1FlowClusters, L1FlowItems;
    public static int L1RowsReused, L1EntrancesReused;
    public static long L2GraphTicks, L2SelectTicks, L2RowTicks, L2CsrTicks, L2CmpTicks;
    public static int L2IntraCalls, L2LayoutKept, L2LayoutMismatch, L2LayoutMismatchRows, L2NeedsEval, L2NeedsRows, L2ScKSum;

    public static void Reset() {
        L1Ticks = L2Ticks = FastLookupTicks = CompTicks = 0;
        CompL2Runs = 0;
        L2RowsRebuilt = L2RowsReused = 0;
        L2RowsRepaired = L2RepairFallback = 0;
        L1EntTicks = L1FlowTicks = L1CmpTicks = 0;
        L1PrepTicks = L1BfsTicks = L1FinTicks = 0;
        L1FlowClusters = L1FlowItems = 0;
        L1RowsReused = L1EntrancesReused = 0;
        L2GraphTicks = L2SelectTicks = L2RowTicks = L2CsrTicks = L2CmpTicks = 0;
        L2IntraCalls = L2LayoutKept = L2LayoutMismatch = L2LayoutMismatchRows = L2NeedsEval = L2NeedsRows = L2ScKSum = 0;
    }
}

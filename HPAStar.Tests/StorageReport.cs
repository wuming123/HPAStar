using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text.Json;

namespace HPAStar;

internal static class StorageReport
{
    internal static void Run(int size, string filter = "")
    {
        foreach (MapKind kind in Enum.GetValues<MapKind>())
        {
            if (filter.Length > 0 && filter != kind.ToString()) continue;
            var map = BenchmarkScenario.CreateMap(kind, WeightMode.Mixed1To31, size);
            GC.Collect(); GC.WaitForPendingFinalizers();
            Measure(size, kind, map);
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Measure(int size, MapKind kind, byte[] source)
    {

        long allocated = GC.GetTotalAllocatedBytes(true), start = Stopwatch.GetTimestamp();
        var engine = new HpaStar2Level((byte[])source.Clone(), size, size, new PathStorageOptions(), 2);
        engine.Build();
        double buildMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        long allocation = GC.GetTotalAllocatedBytes(true) - allocated;

        var tableStats = engine.GetTableStorageStatistics();
        long activeBytes = tableStats.L1ActiveBytes + tableStats.L2ActiveBytes;
        long capacityBytes = tableStats.L1CapacityBytes + tableStats.L2CapacityBytes;
        var queries = BenchmarkScenario.CreateQueries(source, size, 100);
        var ctx = engine.CreateContext(); var path = new List<int>(65536);
        for (int i = 0; i < queries.Length; i++)
        {
            var q = queries[i]; bool found = ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path);
            if (found) EntranceCoverTests.Cost(source, size, q, path);
        }
        void Batch() { foreach (var q in queries) ctx.TryFindPath(q.sx, q.sy, q.gx, q.gy, path); }
        for (int i = 0; i < 2; i++) Batch();
        var times = new double[3]; for (int i = 0; i < 3; i++) { start = Stopwatch.GetTimestamp(); Batch(); times[i] = Stopwatch.GetElapsedTime(start).TotalMicroseconds / 100; }
        Array.Sort(times);
        var random = new Random(777);
        var edits = Enumerable.Range(0, 32).Select(_ => (x: random.Next(size - 33), y: random.Next(size - 33))).ToArray();
        var terrain = BenchmarkScenario.CreateCosts(size * size, WeightMode.Mixed1To31);
        var updates = new List<double>(); long updateAllocation = GC.GetTotalAllocatedBytes(true);
        for (int i = 0; i < 128; i++)
        {
            var p = edits[i & 31]; bool open = engine.Walk[p.y * size + p.x] == 0; start = Stopwatch.GetTimestamp();
            for (int y = p.y; y < p.y + 32; y++) for (int x = p.x; x < p.x + 32; x++) engine.SetCellCost(x, y, open ? terrain[y * size + x] : (byte)0);
            engine.ApplyUpdates();
            if (i == 63) { updateAllocation = GC.GetTotalAllocatedBytes(true); UpdatePhaseStats.Enabled = true; UpdatePhaseStats.Reset(); }
            if (i >= 64) updates.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds);
            if (engine.RetainedL2SpareBytes > engine.StorageOptions.L2SpareBudgetBytes) throw new InvalidOperationException("Pool budget");
        }
        updateAllocation = GC.GetTotalAllocatedBytes(true) - updateAllocation; updates.Sort(); UpdatePhaseStats.Enabled = false;
        int regionRepaired = UpdatePhaseStats.L2RowsRepaired, regionFallback = UpdatePhaseStats.L2RepairFallback;
        var singleTimes = new List<double>(); UpdatePhaseStats.Reset(); UpdatePhaseStats.Enabled = true;
        var points = Enumerable.Range(0, 32).Select(_ => { int cell; do { cell = random.Next(engine.Walk.Length); } while (engine.Walk[cell] == 0); return cell; }).ToArray();
        for (int i = 0; i < 128; i++)
        {
            int cell = points[i & 31]; start = Stopwatch.GetTimestamp();
            engine.SetCellCost(cell % size, cell / size, engine.Walk[cell] == 31 ? (byte)1 : (byte)31); engine.ApplyUpdates();
            if (i == 63) UpdatePhaseStats.Reset();
            if (i >= 64) singleTimes.Add(Stopwatch.GetElapsedTime(start).TotalMicroseconds);
        }
        singleTimes.Sort(); UpdatePhaseStats.Enabled = false;
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            size,
            map = kind.ToString(),
            buildMs,
            allocatedMiB = allocation / 1048576.0,
            activeTablesMiB = activeBytes / 1048576.0,
            tableCapacityMiB = capacityBytes / 1048576.0,
            queryUs = times[1],
            regionMedianUs = updates[32],
            regionP95Us = updates[60],
            updateKiB = updateAllocation / 64.0 / 1024,
            spareMiB = engine.RetainedL2SpareBytes / 1048576.0,
            repairedRows = regionRepaired,
            repairFallbackRows = regionFallback,
            singleMedianUs = singleTimes[32],
            singleP95Us = singleTimes[60],
            singleRepairedRows = UpdatePhaseStats.L2RowsRepaired,
            singleFallbackRows = UpdatePhaseStats.L2RepairFallback,
            fallback = ctx.FallbackCount
        }));
    }
}

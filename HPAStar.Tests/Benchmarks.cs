using System.Diagnostics;
using BenchmarkDotNet.Attributes;

namespace HPAStar;

[MemoryDiagnoser]
[Config(typeof(PathQualityConfig))]
public class PathfindingBenchmark
{
    internal const int QueryBatchSize = 32;
    private const int Repeats = 4;
    public IEnumerable<QueryCase> Cases => BenchmarkCases.Queries;
    [ParamsSource(nameof(Cases))] public QueryCase Scenario { get; set; } = BenchmarkCases.Queries[0];
    private QueryContext2Level _context = null!;
    private FlatAStarEngine _flat = null!;
    private (int sx, int sy, int gx, int gy)[] _queries = [];
    private readonly List<int> _path = new(65536);
    private byte[] SetupQueries()
    {
        var map = Scenario.Terrain.CreateMap();
        _queries = Scenario.CreateQueries(map, QueryBatchSize);
        return map;
    }
    [GlobalSetup(Target = nameof(RunHpa2LevelBatch))]
    public void SetupHpa()
    {
        var map = SetupQueries();
        var engine = new HpaStar2Level(map, Scenario.Terrain.Size, Scenario.Terrain.Size, 2);
        engine.Build(); _context = engine.CreateContext();
        long warm = Stopwatch.GetTimestamp();
        do { RunHpa2LevelBatch(); } while (Stopwatch.GetElapsedTime(warm).TotalMilliseconds < 250);
    }
    [GlobalSetup(Target = nameof(RunFlatAStarBatch))]
    public void SetupFlat()
    {
        var map = SetupQueries();
        _flat = new FlatAStarEngine(map, Scenario.Terrain.Size, Scenario.Terrain.Size);
        long warm = Stopwatch.GetTimestamp();
        do { RunFlatAStarBatch(); } while (Stopwatch.GetElapsedTime(warm).TotalMilliseconds < 250);
    }
    // Flat is much slower on weighted long routes; one traversal retains the same
    // query distribution while OperationsPerInvoke normalizes both methods per query.
    [Benchmark(Baseline = true, OperationsPerInvoke = QueryBatchSize, Description = "Flat A* query")]
    public int RunFlatAStarBatch()
    {
        int count = 0;
        foreach (var q in _queries)
            if (_flat.TryFindPath(q.sx, q.sy, q.gx, q.gy, _path)) count += _path.Count;
        return count;
    }
    [Benchmark(OperationsPerInvoke = QueryBatchSize * Repeats, Description = "HPA query")]
    public int RunHpa2LevelBatch()
    {
        int count = 0;
        for (int repeat = 0; repeat < Repeats; repeat++) foreach (var q in _queries)
            if (_context.TryFindPath(q.sx, q.sy, q.gx, q.gy, _path)) count += _path.Count;
        return count;
    }
}

[MemoryDiagnoser]
public class BuildBenchmark
{
    public IEnumerable<TerrainCase> Cases => BenchmarkCases.Builds;
    [ParamsSource(nameof(Cases))] public TerrainCase Scenario { get; set; } = BenchmarkCases.Builds[0];
    private byte[] _map = [];
    [GlobalSetup] public void Setup() => _map = Scenario.CreateMap();
    [Benchmark(Description = "HPA build")]
    public HpaStar2Level BuildHpa()
    {
        var engine = new HpaStar2Level(_map, Scenario.Size, Scenario.Size, 2);
        engine.Build(); return engine;
    }
}

[MemoryDiagnoser]
[Config(typeof(UpdateLatencyConfig))]
public class UpdateBenchmark
{
    public IEnumerable<UpdateCase> Cases => BenchmarkCases.Updates;
    [ParamsSource(nameof(Cases))] public UpdateCase Scenario { get; set; } = BenchmarkCases.Updates[0];
    private const int Positions = 4;
    internal const int BatchSize = Positions * 2;
    private HpaStar2Level _hpa = null!;
    private byte[] _original = [];
    private (int x, int y)[] _points = [];
    internal byte[] CurrentMap => _hpa.Walk;
    internal HpaStar2Level Engine => _hpa;
    [GlobalSetup]
    public void Setup()
    {
        int size = Scenario.Terrain.Size;
        _original = Scenario.Terrain.CreateMap();
        _hpa = new HpaStar2Level((byte[])_original.Clone(), size, size, 2); _hpa.Build();
        var rng = new Random(777); var used = new HashSet<int>();
        _points = new (int, int)[Positions];
        for (int i = 0; i < Positions; i++)
        {
            int x, y, cid;
            do { x = rng.Next(size / 32) * 32 + rng.Next(4, 24); y = rng.Next(size / 32) * 32 + rng.Next(4, 24); cid = (y / 32) * (size / 32) + x / 32; }
            while (_original[y * size + x] == 0 || !used.Add(cid));
            _points[i] = Scenario.Edit == EditKind.Topology32 ? (x / 32 * 32, y / 32 * 32) : (x, y);
        }
        // Warm both edit directions and reusable table capacity; every batch restores the map.
        for (int i = 0; i < 4; i++) ApplyBatch();
    }
    [Benchmark(OperationsPerInvoke = BatchSize, Description = "Edit batch + ApplyUpdates")]
    public int ApplyBatch()
    {
        int total = 0;
        for (int phase = 0; phase < 2; phase++) foreach (var p in _points)
            total += ApplyEdit(p, phase == 1);
        return total;
    }

    private int ApplyEdit((int x, int y) p, bool restore)
    {
        int size = Scenario.Terrain.Size;
        int length = Scenario.Edit == EditKind.SingleCost ? 1 : Scenario.Edit == EditKind.Costs8 ? 8 : 32;
        for (int dy = 0; dy < length; dy++) for (int dx = 0; dx < length; dx++)
        {
            byte original = _original[(p.y + dy) * size + p.x + dx];
            byte cost = restore ? original : Scenario.Edit == EditKind.Topology32 ? (byte)0 : original == 0 ? (byte)0 : original == 31 ? (byte)1 : (byte)31;
            _hpa.SetCellCost(p.x + dx, p.y + dy, cost);
        }
        var (l1, changed, l2) = _hpa.ApplyUpdates();
        return l1 + changed + l2;
    }

    // Separate diagnostic pass: stopwatch covers each edit+commit, never the timed BDN loop.
    internal double[] MeasureSingleCommitLatencies(int cycles)
    {
        var samples = new double[cycles * BatchSize];
        int index = 0;
        for (int cycle = 0; cycle < cycles; cycle++)
            for (int phase = 0; phase < 2; phase++) foreach (var p in _points)
            {
                long start = Stopwatch.GetTimestamp();
                ApplyEdit(p, phase == 1);
                samples[index++] = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
            }
        return samples;
    }
}

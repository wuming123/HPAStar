# HPAStar

[English](README.md) | [简体中文](README.zh-CN.md)

High-performance **2-level Hierarchical Pathfinding A\*** engine in pure C# for large 2D rectangular weighted grids up to **2048×2048** with cell costs **0..31**, built with **zero external dependencies**, **AVX2 SIMD acceleration**, **0 B steady-state query allocation**, **local incremental updates**, and an **async multi-threaded query pool**.

- **Zero dependencies & NativeAOT-ready**: pure .NET with `IsAotCompatible=true`
- **25× – 316× faster than optimized Flat A\*** on 2048×2048 maps, with **0.18% – 0.64% average cost excess** on mixed weights
- **0 B / query** steady-state heap allocation on synchronous queries via `QueryContext2Level`
- **Local incremental updates**: repairs only affected L1 clusters, L2 rows, and connectivity components, remaining byte-for-byte consistent with full `Build()`
- **High-throughput async `PathQueryPool`**: dynamic goal-based routing, work stealing, striped lock-free-read gate, and `ArrayPool`-backed `FindPathPooledAsync`

---

## Use Cases, Constraints & Algorithm Comparison

### When to Use HPAStar
- **Best fit**: Large 2D grids from **512×512 to 2048×2048** with **non-uniform terrain weights**, **frequent runtime map edits**, and **multi-unit concurrent queries**.
- **When NOT to use**:
  - Small maps up to `256×256`: the built-in `FlatAStarEngine` is simpler, uses less memory, and needs no hierarchical overhead.
  - Strictly uniform-cost static grids: **JPS / JPS+** achieves ultra-low memory with exact optimality.
  - Thousands of units moving toward a single fixed target: a **Flow Field** is more natural.
  - Continuous non-grid 3D/2D polygons: use a **NavMesh**.

### Constraints
- **Grid dimensions**: Arbitrary rectangular grids with `width` and `height` independently in **`1..2048`**, including non-square and non-aligned shapes such as `32×128`, `255×1024`, `513×1023`, and `32×2048`; multiples of `32` are recommended for full edge-cluster flow-row reuse.
- **Cell weights**: `byte` values in **`0..31`**, where `0` is an impassable obstacle and `1..31` is a positive traversal cost.
- **Movement model**: 4-directional orthogonal grid movement with cost-preserving L-shaped smoothing across uniform and dual-terrain segments backed by adjacent-difference bitsets.

### Comparison with Common Pathfinding Algorithms

| Algorithm | Weighted Grids `1..31` | Large-Map Cold Query 2048² | Dynamic Incremental Updates | Multi-Goal Concurrency | Typical Sweet Spot |
|---|---|---|---|---|---|
| **Flat A\*** | Yes, exact | Slow | Instant | Good | Small maps ≤ `256×256` |
| **JPS / JPS+** | **No** | Very fast | Fast / Slow | Good | Uniform-cost open grids |
| **Flow Field** | Yes | Fast once built | Re-bake per goal | Poor | 1,000+ units → 1 target |
| **CH / CCH / ALT** | Yes, exact | Very fast | Heavy | Excellent | Static or rarely edited maps |
| **NavMesh / Polyanya** | Region-based | Very fast | Moderate | Excellent | Arbitrary continuous geometry |
| **HPAStar** | **Yes** | **Fast** | **Fast** | **Excellent** | **Large dynamic weighted grids** |

---

## Features

- **Weighted 4-Way 2D Grids**: `0` = impassable obstacle, `1..31` = traversal cost; automatically adapts between unit-cost BFS, uniform-cost scaling, and weighted Dial bucket queues.
- **2-Level Hierarchy**: `32×32` L1 clusters aggregated into `128×128` L2 superclusters.
  - **L1**: Compact 4-bit nibble flow fields, open-uniform fast paths, same-L1 out-of-cluster detour checks with exact lower-bound pruning, 32-bit `slotMask` O(1) empty-bucket skipping in Dial queues, and expanded unaffected flow-row reuse covering unaffected neighbor clusters and small border-touching edits when entrance coordinates stay unchanged.
  - **L2**: Packed 32-bit CSR adjacency, compact `ushort` distance tables with lock-free parallel column writebacks and deferred `int` promotion beyond `65535`, AVX2 SIMD relaxation with gather-free contiguous full-row paths, multi-cluster remapped incremental Dijkstra row repair (up to 5 changed L1 clusters) with blocked-transpose prefetching, and tiled single-pass in-place CSR patching limited to actually-changed rows.
- **Adjacent-Difference Bitsets & Multi-Terrain L-Smoothing**: 1-bit/cell `_rowDiff / _colDiff` bitsets maintained in O(1) per cell edit (never rebuilt when `MinimumCost` changes), unlocking O(1) exact `DirectLOrder` on arbitrary minimum-cost plains and cost-preserving L-smoothing across uniform and dual-terrain bends with prefix-cost guards.
- **Admissible Quotient Lower-Bound Heuristic**: Automatically activates on wide mixed-weight terrains where Manhattan × `minCost` underestimates heavily—cutting 2048×2048 mixed-weight queries by **2.5× – 3×** without ALT landmarks. Uses 16-lane AVX2 `ushort` narrow transitive closure (`ClosePresent`) with exact wide overflow fallback and 3-way dirty invalidation flags (separating internal, boundary, and entrance changes), retaining 128 groups per supercluster (`LowerBoundGroupShift = 2`).
- **Compressed Global Connectivity**: `LocalGroup`-level Union-Find with bitmask border summaries and dirty-only writeback proves unreachability in O(1) without searching.
- **Pluggable Parallelism & Async Pool**:
  - `IHpaParallelExecutor` supports custom schedulers, Unity/Godot job systems, `TaskScheduler`, or `SerialHpaParallelExecutor`.
  - `PathQueryPool` provides per-worker `QueryContext2Level`, dynamic goal-based routing, local goal-grouped draining, pooled `IValueTaskSource` submission, `FindPathPooledAsync`, and `RunExclusive` for safe live map edits.

---

## Benchmarks

Measured with **BenchmarkDotNet v0.16** on:
- **CPU**: 11th Gen Intel Core i5-11260H @ 2.60 GHz, 6 physical / 12 logical cores, AVX2
- **Runtime**: .NET 11.0.0, X64 RyuJIT x86-64-v4, Windows 11
- **Config**: `entranceSpacing = 2`, `HeuristicWeightPercent = 105`, 2048×2048 grids

### 1. Single-Thread Query Performance — `PathfindingBenchmark`, 2048×2048

| Map | Weights | Route | Flat A* Mean | **HPA\* Mean** | Speedup | CostAvg% | CostMax% | Allocated |
|---|---|---|---:|---:|---:|---:|---:|---:|
| Random 20% Obs | Uniform `31` | Random Long | 168,298.5 µs | **264.1 µs** | **637×** | 1.166% | 2.859% | **0 B** |
| Random 20% Obs | Uniform `1` | Random Long | 7,845.0 µs | **256.8 µs** | **30.5×** | 1.220% | 2.859% | **0 B** |
| Random 20% Obs | Mixed `1..31` | Short 128 | 2,974.1 µs | **120.3 µs** | **24.7×** | 0.573% | 3.370% | **0 B** |
| Random 20% Obs | Mixed `1..31` | Medium 512 | 24,779.0 µs | **373.9 µs** | **66.3×** | 0.611% | 1.615% | **0 B** |
| Random 20% Obs | Mixed `1..31` | Same Goal, Warm | 192,658.6 µs | **608.9 µs** | **316×** | 0.637% | 1.615% | **0 B** |
| Maze | Mixed `1..31` | Random Long | 108,965.5 µs | **1,303.1 µs** | **83.6×** | 0.180% | 0.771% | **0 B** |
| Random 20% Obs | Mixed `1..31` | Random Long | 197,753.2 µs | **2,360.7 µs** | **83.8×** | 0.466% | 1.227% | **0 B** |
| Empty | Mixed `1..31` | Random Long | 248,323.6 µs | **3,040.0 µs** | **81.7×** | 0.499% | 1.017% | **0 B** |

> **About the Flat A\* baseline**: `FlatAStarEngine` is **not** a naive textbook implementation—it is a highly optimized, **0 B/query** flat-array A\* using preallocated primitive buffers, generation-stamped O(1) resets, and a bit-packed 64-bit binary heap without `Dictionary`, `HashSet`, or boxing.
>
> **Note on the Uniform `31` row**: `FlatAStarEngine` uses unscaled Manhattan distance rather than `minCost`-scaled Manhattan, so its `Uniform 31` time reflects unscaled A\*. Against a `minCost`-scaled Flat A\* comparable to the `Uniform 1` row at ~7.85 ms, HPA\*'s effective speedup on `Uniform 31` is roughly **~30×**.
>
> `CostAvg%` and `CostMax%` measure percentage path-cost excess compared to the exact cost-optimal Flat A\* path, with `32/32` reachability agreement across all cases.

### 2. Incremental Map Updates — `UpdateBenchmark`, 2048×2048 Mixed `1..31`

| Map | Operation | Mean | Single P50 | Single P95 | Allocated |
|---|---|---:|---:|---:|---:|
| Random 20% Obs | 1×1 cell cost edit / restore | **384.6 µs** | 333.5 µs | 933.0 µs | 4.27 KB |
| Empty | 1×1 cell cost edit / restore | **452.1 µs** | 701.5 µs | 2,013.5 µs | 6.40 KB |
| Random 20% Obs | 8×8 region cost edit / restore | **1,036.2 µs** | 1,050.5 µs | 1,757.7 µs | 9.16 KB |
| Maze | 32×32 cluster block / restore | **890.5 µs** | 1,035.0 µs | 1,861.8 µs | 42.97 KB |
| Random 20% Obs | 32×32 cluster block / restore | **2,270.7 µs** | 2,391.5 µs | 4,059.4 µs | 51.45 KB |

### 3. Full Map Build — `BuildBenchmark`, Mixed `1..31`, `spacing = 2`

| Map | Size | Mean | Median | Allocated |
|---|---|---:|---:|---:|
| Random 20% Obs | 1024×1024 | **241.4 ms** | 241.5 ms | 90.48 MB |
| Maze | 2048×2048 | **262.4 ms** | 261.3 ms | 186.81 MB |
| Random 20% Obs | 2048×2048 | **999.3 ms** | 994.8 ms | 374.70 MB |
| Empty | 2048×2048 | **1,015.1 ms** | 1,013.7 ms | 369.29 MB |

### 4. Concurrent `PathQueryPool` Throughput — 2048×2048 Random Mixed `1..31`, Shuffled Arrival (Median of 7)

| Workload | Mode | Wall Time | Throughput | Speedup | Alloc / Query* |
|---|---|---:|---:|---:|---:|
| 4 Workers · 4 Squad Goals · 128 queries | Round-Robin + `FindPathAsync` | 121.6 ms | 1,052 q/s | 1.00× | 5,776 B |
| 4 Workers · 4 Squad Goals · 128 queries | **Goal Routing + `FindPathPooledAsync`** | **32.6 ms** | **3,928 q/s** | **3.73×** | **230 B** |
| 4 Workers · 8 Interleaved Goals · 192 queries | Round-Robin + `FindPathAsync` | 117.3 ms | 1,636 q/s | 1.00× | 6,903 B |
| 4 Workers · 8 Interleaved Goals · 192 queries | **Goal Routing + `FindPathPooledAsync`** | **80.1 ms** | **2,397 q/s** | **1.47×** | **195 B** |
| 8 Workers · 8 Squad Goals · 256 queries | Round-Robin + `FindPathAsync` | 86.4 ms | 2,962 q/s | 1.00× | 6,564 B |
| 8 Workers · 8 Squad Goals · 256 queries | **Goal Routing + `FindPathPooledAsync`** | **39.4 ms** | **6,505 q/s** | **2.20×** | **202 B** |

<sub>*Includes `Task[]` wrapper overhead in the harness; `FindPathPooledAsync` rents path buffers from `ArrayPool&lt;int&gt;.Shared` and reuses pooled `IValueTaskSource` nodes.</sub>

---

## Quick Start

### 1. Build & Synchronous Zero-Allocation Queries

```csharp
using HPAStar;

const int width = 1024;
const int height = 1024;

// Row-major grid: 0 = obstacle, 1..31 = traversal cost
var walk = new byte[width * height];
Array.Fill(walk, (byte)1);

var engine = new HpaStar2Level(walk, width, height, entranceSpacing: 2);
engine.Build();

// Reuse one QueryContext2Level and result List<int> per thread for 0 B/query steady-state allocation
QueryContext2Level ctx = engine.CreateContext();
var path = new List<int>(4096);

if (ctx.TryFindPath(sx: 10, sy: 10, gx: 900, gy: 900, path))
{
    foreach (int cell in path)
    {
        int x = cell % width;
        int y = cell / width;
    }
}
```

### 2. Dynamic Incremental Map Updates

Batch multiple edits and commit them once via `ApplyUpdates()`:

```csharp
engine.SetCell(120, 120, walkable: false);
engine.SetCellCost(121, 120, cost: 25);
engine.SetRegionCost(x0: 256, y0: 256, x1: 288, y1: 288, cost: 0);

engine.ApplyUpdates();
```

> **Threading rule**: `Build()` and `ApplyUpdates()` run in an exclusive write phase without concurrent `TryFindPath` on raw `QueryContext2Level`. Multiple `QueryContext2Level` instances can query concurrently in read phases, or use `PathQueryPool.RunExclusive` to coordinate automatically.

### 3. Asynchronous Multi-Threaded `PathQueryPool`

```csharp
await using PathQueryPool pool = engine.CreateQueryPool(new PathQueryPoolOptions(
    workerCount: 4,
    queueCapacity: 256,
    enableGoalAffinity: true));

PathQueryResult owned = await pool.FindPathAsync(10, 10, 900, 900);

using PooledPathQueryResult pooled = await pool.FindPathPooledAsync(10, 10, 900, 900);
if (pooled.Found)
{
    ReadOnlySpan<int> cells = pooled.Span;
}

pool.RunExclusive(map =>
{
    map.SetRegionCost(400, 400, 432, 432, 0);
    map.ApplyUpdates();
});
```

### 4. Custom Parallel Executor

Plug in your own scheduler such as single-threaded deterministic execution or a custom game job system:

```csharp
var engine = new HpaStar2Level(
    walk, width, height,
    entranceSpacing: 2,
    parallelExecutor: SerialHpaParallelExecutor.Instance);
```

---

## Architecture Overview

```text
  walk[0..31] — 4-way 2D grid, up to 2048×2048
       │
       ├──► L1 Clusters — 32×32
       │      • Entrance cover & 4-bit nibble flow fields: Dial (slotMask) / BFS / Open-Uniform
       │      • Expanded row-level reuse across neighbor clusters & unchanged-entrance edits
       │
       ├──► L2 Superclusters — 128×128 = 4×4 L1
       │      • Packed 32-bit CSR + lock-free compact ushort/int distance matrices
       │      • Multi-cluster remapped row repair + tiled changed-row CSR patching
       │      • LocalGroup-compressed Union-Find with bitmask border summary
       │
       ├──► Quotient Lower-Bound Graph — mixed weights only
       │      • 16-lane AVX2 ushort ClosePresent with exact fallback, 128 groups/sc (shift=2)
       │      • 3-way dirty flags (internal / boundary / entrances) + radix-heap reverse search
       │
       └──► Query & Concurrency Layer
              • QueryContext2Level: 0 B/query sync search + fused turn-based L-smoothing
              • PathQueryPool: dynamic goal-based routing + work stealing + MapAccessGate
```

---

## Tuning Knobs

| Knob | Default | Effect |
|---|---|---|
| `entranceSpacing` | `0` or `2` | Larger spacing like `4` or `8` cuts memory and build/update time by 2×–4× at a small cost to optimality. |
| `QueryContext2Level.HeuristicWeightPercent` | `105` | `100` is strictly admissible; `105–115` trades a tiny optimality margin for faster mixed-weight searches. |
| `HpaStar2Level.EnableLowerBoundHeuristic` | `true` | Disable on edit-heavy near-uniform maps to skip lower-bound maintenance. |
| `PathStorageOptions.L2SpareBudgetBytes` | `64 MiB` | Caps pooled spare L2 tables retained for zero-GC table swaps during updates; call `TrimTableStorage()` to free spares. |
| `PathQueryPoolOptions.EnableGoalAffinity` | `true` | Enables goal-based routing so queries sharing a goal reuse warmed worker caches with idle work-stealing; set `false` for purely random unique goals or strict FIFO order. |

---

## Building, Testing & Benchmarking

Requires **.NET 11 SDK**, or update `<TargetFramework>` in [HPAStar.csproj](HPAStar/HPAStar.csproj) to `.NET 8+` / `.NET 9` / `.NET 10` if targeting an earlier SDK.

```bash
# Build Release
dotnet build HPAStar.slnx -c Release

# Run correctness suites
dotnet run --project HPAStar.Tests -c Release --no-build -- updatetest
dotnet run --project HPAStar.Tests -c Release --no-build -- repairtest
dotnet run --project HPAStar.Tests -c Release --no-build -- heuristictest
dotnet run --project HPAStar.Tests -c Release --no-build -- incrementalopttest
dotnet run --project HPAStar.Tests -c Release --no-build -- storagetest
dotnet run --project HPAStar.Tests -c Release --no-build -- asyncpooltest
dotnet run --project HPAStar.Tests -c Release --no-build -- covertest
dotnet run --project HPAStar.Tests -c Release --no-build -- localopttest
dotnet run --project HPAStar.Tests -c Release --no-build -- regression
dotnet run --project HPAStar.Tests -c Release --no-build -- flowxref

# Run BenchmarkDotNet suites
dotnet run --project HPAStar.Tests -c Release --no-build -- pathbench
dotnet run --project HPAStar.Tests -c Release --no-build -- updatebench
dotnet run --project HPAStar.Tests -c Release --no-build -- buildbench
```

---

## Acknowledgments

This algorithm and its optimizations were developed with heavy involvement from GPT, Claude, and Gemini.

---

## License

This project is licensed under the [MIT License](LICENSE).

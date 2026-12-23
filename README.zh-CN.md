# HPAStar

[English](README.md) | [简体中文](README.zh-CN.md)

基于纯 C# 实现的高性能**两层分层寻路引擎**，面向最大 **2048×2048**、格子权重 **0..31** 的二维不均匀权重矩形网格，具备**零外部依赖**、**AVX2 SIMD 加速**、**稳态查询 0 字节分配**、**局部增量更新**与**多线程异步查询池**。

- **零第三方依赖 & 兼容 NativeAOT**：纯 .NET 实现，启用 `IsAotCompatible=true`
- **比高度优化的 Flat A\* 快 25× – 316×**：2048×2048 混合权重下平均路径代价误差仅 **0.18% – 0.64%**
- **稳态同步查询 0 B/query 堆分配**：通过 `QueryContext2Level` 复用全部查询状态
- **局部增量更新**：仅修复受影响的 L1 簇、L2 行与连通分量，与全量 `Build()` 逐字节等价
- **高吞吐异步查询池 `PathQueryPool`**：动态目标路由 + 工作窃取 + 分片无锁读门控 + `ArrayPool` 零分配结果 `FindPathPooledAsync`

---

## 适用场景、约束与常见算法对比

### 适用场景
- **最适合**：中大型 2D 网格 **512×512 – 2048×2048**、存在**不均匀地形权重**、需要**高频实时地图修改**且存在**多单位并发寻路**的场景。
- **不建议选用**：
  - `256×256` 及以下的小地图：直接用仓库自带的零分配 `FlatAStarEngine` 更简单、更省内存。
  - 纯均匀权重静态大图：**JPS / JPS+** 内存更低且严格最优。
  - 成千上万单位只追同一个目标：**Flow Field** 更直接。
  - 非网格的连续多边形空间：使用 **NavMesh**。

### 约束条件
- **地图尺寸**：支持任意矩形网格，宽高可**独立设置**在 **`1..2048`** 范围内，已实测通过 `32×128`、`255×1024`、`513×1023`、`32×2048` 等非正方形与非对齐尺寸；推荐为 `32` 的倍数以获得边缘簇完整并行与流场行复用。
- **格子权重**：`byte` 类型，范围 **`0..31`**，`0` 表示不可通行障碍，`1..31` 表示正整数通行代价。
- **移动模型**：四向正交网格移动，基于相邻差异位图对任意同权段及双地形拐弯自动做代价不增的 L 型路径平滑。

### 与常见寻路算法定位对比

| 算法 | 不均匀权重 `1..31` | 2048² 冷查询延迟 | 动态增量更新 | 多目标高并发 | 典型甜点场景 |
|---|---|---|---|---|---|
| **Flat A\*** | 支持，严格最优 | 慢 | 即时 | 好 | 小地图 ≤ `256×256` |
| **JPS / JPS+** | **不支持** | 极快 | 快 / 慢 | 好 | 均匀权重开放大图 |
| **Flow Field** | 支持 | 建场后极快 | 按目标重算 | 弱 | 千人同追单一目标 |
| **CH / CCH / ALT** | 支持，严格最优 | 极快 | 重 | 极佳 | 静态或低频修改大图 |
| **NavMesh / Polyanya** | 区域权重 | 极快 | 中 | 极佳 | 连续任意多边形世界 |
| **HPAStar** | **支持** | **快** | **快** | **极佳** | **大型动态不均匀权重网格** |

---

## 核心特性

- **不均匀权重四向网格**：`0` 表示障碍，`1..31` 表示通行代价；内部自动在单位代价 BFS、均匀权缩放与加权 Dial 桶队列之间切换。
- **两层层次抽象**：`32×32` L1 簇聚合为 `128×128` L2 超簇。
  - **L1**：4-bit nibble 紧凑流场、开放均匀簇解析快路径、同 L1 簇精确下界剪枝的出簇绕行检查、Dial 桶队列 32-bit `slotMask` O(1) 跳过空桶，以及扩展的未受影响流场行复用（覆盖未受影响邻居簇及入口坐标未变的小范围边界编辑）。
  - **L2**：32-bit 压缩 CSR 邻接表、紧凑 `ushort` 距离矩阵（并行热路径无锁直写 disjoint 列，超过 `65535` 时延后至屏障后统一无损升宽为 `int`）、AVX2 向量化松弛含满连通超簇行无 `vpgatherdd` 连续加载路径、支持最多 5 个变更 L1 簇的多簇重映射增量行修复（含分块转置预取），以及仅扫描实际变更行的分块单遍原地 CSR 修补。
- **相邻差异位图 & 多地形 L 型平滑**：以 1-bit/格 `_rowDiff / _colDiff` 维护任意权重匀权区间（单格修改 O(1) 维护、无 `MinimumCost` 变更重建开销），支持任意最低权地形 O(1) 直连，以及带前缀代价校验的任意同权与双地形 L 拐弯平滑（数学上保证绝不增加代价）。
- **可采纳商图下界启发式**：在 `1..31` 宽跨度混合权重下自动启用，无需维护难以增量更新的 ALT 地标即可将 2048×2048 长距离查询提速 **2.5× – 3×**。采用 16 路 AVX2 `ushort` 窄矩阵传递闭包（`ClosePresent`，溢出时精确回退宽矩阵）与三路分离脏标记（内部/边界/入口），保留每超簇 128 组（`LowerBoundGroupShift = 2`）及跨查询同目标缓存复用。
- **局部组压缩全局连通分量**：以超簇 `LocalGroup` 粒度构建并查集，配合连续边界位图摘要与脏超簇按需回写，实现 O(1) 不可达秒拒与极速拓扑更新。
- **可插拔并行执行与异步查询池**：
  - `IHpaParallelExecutor` 可无缝接入自定义线程池、Unity/Godot Job System 或 `SerialHpaParallelExecutor`。
  - `PathQueryPool` 为每个 Worker 维护独立 `QueryContext2Level`，支持动态目标路由、本地按目标分组排空、池化 `IValueTaskSource` 提交流水线、`FindPathPooledAsync` 以及安全的在线地图修改屏障 `RunExclusive`。

---

## 性能基准测试

基于 **BenchmarkDotNet v0.16** 实测环境：
- **CPU**：11th Gen Intel Core i5-11260H @ 2.60 GHz，6 核 12 线程，支持 AVX2
- **运行时**：.NET 11.0.0，X64 RyuJIT x86-64-v4，Windows 11
- **参数**：`entranceSpacing = 2`，`HeuristicWeightPercent = 105`，2048×2048 网格

### 1. 单线程查询性能 — `PathfindingBenchmark`，2048×2048

| 地图 | 权重 | 场景 | Flat A\* 均值 | **HPA\* 均值** | 加速比 | 平均代价偏差 | 最大代价偏差 | 堆分配 |
|---|---|---|---:|---:|---:|---:|---:|---:|
| 随机障碍 20% | 全部 `31` | 随机长距离 | 168,298.5 µs | **264.1 µs** | **637×** | 1.166% | 2.859% | **0 B** |
| 随机障碍 20% | 全部 `1` | 随机长距离 | 7,845.0 µs | **256.8 µs** | **30.5×** | 1.220% | 2.859% | **0 B** |
| 随机障碍 20% | 随机 `1..31` | 短距离 128 | 2,974.1 µs | **120.3 µs** | **24.7×** | 0.573% | 3.370% | **0 B** |
| 随机障碍 20% | 随机 `1..31` | 中距离 512 | 24,779.0 µs | **373.9 µs** | **66.3×** | 0.611% | 1.615% | **0 B** |
| 随机障碍 20% | 随机 `1..31` | 固定终点已预热 | 192,658.6 µs | **608.9 µs** | **316×** | 0.637% | 1.615% | **0 B** |
| 迷宫 | 随机 `1..31` | 随机长距离 | 108,965.5 µs | **1,303.1 µs** | **83.6×** | 0.180% | 0.771% | **0 B** |
| 随机障碍 20% | 随机 `1..31` | 随机长距离 | 197,753.2 µs | **2,360.7 µs** | **83.8×** | 0.466% | 1.227% | **0 B** |
| 空地图 | 随机 `1..31` | 随机长距离 | 248,323.6 µs | **3,040.0 µs** | **81.7×** | 0.499% | 1.017% | **0 B** |

> **关于对比基准 Flat A\***：项目内置的 `FlatAStarEngine` 本身也是一个**高度优化的 0 分配标准 A\* 实现**——全扁平原始数组预分配、代际时间戳 O(1) 重置、以及位打包 64-bit 二叉堆，无 `Dictionary`、`HashSet` 或装箱，稳态同样为 `0 B/query`。
>
> **关于「全部 31」行的加速比说明**：`FlatAStarEngine` 使用的是未按最小权重缩放的曼哈顿启发式，未乘以 31，因此该行 637× 属于未缩放 A\* 退化的结果；若与乘以最小权重缩放的标准 A\*（参考「全部 1」行 ~7.85 ms）对比，实际加速比约为 **~30×**。
>
> 代价偏差相对精确最优的 Flat A\* 路径计算；全部场景可达校验均为 `32/32` 零分歧。

### 2. 增量更新性能 — `UpdateBenchmark`，2048×2048 混合权重 `1..31`

| 地图 | 编辑操作 | 均值 | 单次 P50 | 单次 P95 | 堆分配 |
|---|---|---:|---:|---:|---:|
| 随机障碍 20% | 1×1 单格权重修改/恢复 | **384.6 µs** | 333.5 µs | 933.0 µs | 4.27 KB |
| 空地图 | 1×1 单格权重修改/恢复 | **452.1 µs** | 701.5 µs | 2,013.5 µs | 6.40 KB |
| 随机障碍 20% | 8×8 区域权重修改/恢复 | **1,036.2 µs** | 1,050.5 µs | 1,757.7 µs | 9.16 KB |
| 迷宫 | 32×32 按簇对齐封闭/恢复 | **890.5 µs** | 1,035.0 µs | 1,861.8 µs | 42.97 KB |
| 随机障碍 20% | 32×32 按簇对齐封闭/恢复 | **2,270.7 µs** | 2,391.5 µs | 4,059.4 µs | 51.45 KB |

### 3. 全量构建耗时与内存 — `BuildBenchmark`，混合权重 `1..31`，`spacing = 2`

| 地图 | 尺寸 | 均值 | 中位数 | 分配总量 |
|---|---|---:|---:|---:|
| 随机障碍 20% | 1024×1024 | **241.4 ms** | 241.5 ms | 90.48 MB |
| 迷宫 | 2048×2048 | **262.4 ms** | 261.3 ms | 186.81 MB |
| 随机障碍 20% | 2048×2048 | **999.3 ms** | 994.8 ms | 374.70 MB |
| 空地图 | 2048×2048 | **1,015.1 ms** | 1,013.7 ms | 369.29 MB |

### 4. `PathQueryPool` 多线程并发吞吐 — 2048×2048 随机混合权重 `1..31`，随机乱序到达（7 轮中位数）

| 并发场景 | 调度与结果模式 | 总耗时 | 吞吐 | 加速比 | 每查询分配* |
|---|---|---:|---:|---:|---:|
| 4 Worker · 4 目标群组 · 128 条 | 轮询 + `FindPathAsync` | 121.6 ms | 1,052 q/s | 1.00× | 5,776 B |
| 4 Worker · 4 目标群组 · 128 条 | **目标路由 + `FindPathPooledAsync`** | **32.6 ms** | **3,928 q/s** | **3.73×** | **230 B** |
| 4 Worker · 8 目标交错 · 192 条 | 轮询 + `FindPathAsync` | 117.3 ms | 1,636 q/s | 1.00× | 6,903 B |
| 4 Worker · 8 目标交错 · 192 条 | **目标路由 + `FindPathPooledAsync`** | **80.1 ms** | **2,397 q/s** | **1.47×** | **195 B** |
| 8 Worker · 8 目标群组 · 256 条 | 轮询 + `FindPathAsync` | 86.4 ms | 2,962 q/s | 1.00× | 6,564 B |
| 8 Worker · 8 目标群组 · 256 条 | **目标路由 + `FindPathPooledAsync`** | **39.4 ms** | **6,505 q/s** | **2.20×** | **202 B** |

<sub>*含测试脚本中 `Task[]` 包装开销；`FindPathPooledAsync` 内部复用 `IValueTaskSource` 节点并从 `ArrayPool&lt;int&gt;.Shared` 租借路径缓冲。</sub>

---

## 快速上手

### 1. 构建与同步零分配查询

```csharp
using HPAStar;

const int width = 1024;
const int height = 1024;

// 行主序网格：0 = 障碍物，1..31 = 通行权重
var walk = new byte[width * height];
Array.Fill(walk, (byte)1);

var engine = new HpaStar2Level(walk, width, height, entranceSpacing: 2);
engine.Build();

// 每线程复用一个 QueryContext2Level 与结果 List<int>，稳态查询 0 B 分配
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

### 2. 动态增量更新

批量写入地图变更后调用一次 `ApplyUpdates()` 即可局部重建：

```csharp
engine.SetCell(120, 120, walkable: false);
engine.SetCellCost(121, 120, cost: 25);
engine.SetRegionCost(x0: 256, y0: 256, x1: 288, y1: 288, cost: 0);

engine.ApplyUpdates();
```

> **并发约定**：`Build()` / `ApplyUpdates()` 为独占写阶段，不能与裸 `QueryContext2Level.TryFindPath` 并行；读阶段可由多个 `QueryContext2Level` 并发查询，或直接通过 `PathQueryPool.RunExclusive` 自动完成读写隔离。

### 3. 多线程异步查询池 — `PathQueryPool`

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

### 4. 自定义并行执行器

```csharp
var engine = new HpaStar2Level(
    walk, width, height,
    entranceSpacing: 2,
    parallelExecutor: SerialHpaParallelExecutor.Instance);
```

---

## 架构总览

```text
  walk[0..31] — 四向 2D 权重网格，最高 2048×2048
       │
       ├──► L1 簇 — 32×32
       │      • 边界入口覆盖 + 4-bit nibble 紧凑流场：Dial (slotMask) / BFS / 开放均匀快路径
       │      • 扩展流场行复用：覆盖邻居簇与入口坐标未变的边界编辑
       │
       ├──► L2 超簇 — 128×128 = 4×4 L1
       │      • 32-bit 压缩 CSR + 无锁紧凑 ushort / 延后升宽 int 距离矩阵
       │      • 多簇重映射增量行修复 + 分块单遍变更行 CSR 修补
       │      • LocalGroup 压缩并查集 + 连续边界位图摘要
       │
       ├──► 商图下界启发式 — 仅混合权重自动启用
       │      • 16 路 AVX2 ushort ClosePresent（精确溢出回退），每超簇 128 组 (shift=2)
       │      • 三路分离脏标记（内部/边界/入口）+ 基数堆反向搜索
       │
       └──► 查询与并发层
              • QueryContext2Level：稳态 0 B/query + 融合拐点 L 型平滑
              • PathQueryPool：动态目标路由 + 工作窃取 + 缓存行隔离读写门控
```

---

## 常用调优参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `entranceSpacing` | `0` 或 `2` | 调大到 `4` 或 `8` 可将内存与构建/更新耗时降为 1/2~1/4，代价是路径误差略增。 |
| `QueryContext2Level.HeuristicWeightPercent` | `105` | `100` 为严格可采纳；`105–115` 可用极小最优度换取更快的混合权重搜索。 |
| `HpaStar2Level.EnableLowerBoundHeuristic` | `true` | 若业务以高频编辑为主且权差不大，可关闭以跳过下界图维护。 |
| `PathStorageOptions.L2SpareBudgetBytes` | `64 MiB` | 控制增量更新池化保留的备用 L2 表内存上限，可随时调用 `TrimTableStorage()` 释放。 |
| `PathQueryPoolOptions.EnableGoalAffinity` | `true` | 开启目标路由，将同终点请求派发到已预热 Worker 以复用下界缓存；若查询终点几乎全随机且要求严格 FIFO，可设为 `false`。 |

---

## 编译、测试与跑分

需要 **.NET 11 SDK**；若使用 .NET 8/9/10，可直接调整 [HPAStar.csproj](HPAStar/HPAStar.csproj) 的 `<TargetFramework>`。

```bash
# Release 编译
dotnet build HPAStar.slnx -c Release

# 运行全套正确性验证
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

# 运行 BenchmarkDotNet 基准
dotnet run --project HPAStar.Tests -c Release --no-build -- pathbench
dotnet run --project HPAStar.Tests -c Release --no-build -- updatebench
dotnet run --project HPAStar.Tests -c Release --no-build -- buildbench
```

---

## 说明

本算法由 GPT、Claude、Gemini 高度参与设计与优化。

---

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。

namespace HPAStar;

internal static class StorageTests
{
    internal static void Run()
    {
        Console.WriteLine($"Storage capabilities: Vector256={System.Runtime.Intrinsics.Vector256.IsHardwareAccelerated}, AVX2={System.Runtime.Intrinsics.X86.Avx2.IsSupported}");
        if (Environment.GetEnvironmentVariable("DOTNET_EnableHWIntrinsic") == "0")
            Require(!System.Runtime.Intrinsics.X86.Avx2.IsSupported, "Runtime ignored hardware-intrinsic disable flag");
        var random = new Random(7531);
        int distances = 0, queries = 0, batches = 0;
        foreach (var shape in new[] { (33, 129), (96, 160), (256, 256) })
            foreach (MapKind kind in Enum.GetValues<MapKind>())
            {
                int w = shape.Item1, h = shape.Item2;
                var map = kind switch
                {
                    MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h),
                    MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, .2, 42),
                    _ => MapGenerators.GenerateBraidMaze(w, h, .2, 42)
                };
                for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)random.Next(1, 32);
                var scalar = new HpaStar2Level((byte[])map.Clone(), w, h, new PathStorageOptions(128 << 10), 2);
                var simd = new HpaStar2Level((byte[])map.Clone(), w, h, new PathStorageOptions(128 << 10), 2);
                scalar.Build(); simd.Build();
                var a = scalar.CreateContext(); var b = simd.CreateContext();
                var pa = new List<int>(); var pb = new List<int>();
                for (int batch = 0; batch < 10; batch++)
                {
                    DifferentialUpdateTest.CompareAll(scalar, simd, "Storage replay", false);
                    foreach (var table in simd.L1Tables)
                    {
                        for (int j = 0; j < 3; j++)
                        {
                            int cell = random.Next(table.Area), bw = table.X1 - table.X0;
                            if (simd.Walk[(table.Y0 + cell / bw) * w + table.X0 + cell % bw] == 0) continue;
                            var actual = b.EntranceDistances(table, cell);
                            var expected = ReferenceDistances(scalar, table, cell);
                            Require(actual.SequenceEqual(expected), $"Distance row mismatch {table.Cid}/{cell}"); distances += table.K;
                        }
                    }
                    for (int i = 0; i < 80; i++)
                    {
                        int sx = random.Next(w), sy = random.Next(h), gx = random.Next(w), gy = random.Next(h);
                        QueryContext2Level.UseL2QuerySimd = false;
                        bool fa = a.TryFindPath(sx, sy, gx, gy, pa);
                        QueryContext2Level.UseL2QuerySimd = true;
                        bool fb = b.TryFindPath(sx, sy, gx, gy, pb);
                        Require(fa == fb && pa.SequenceEqual(pb), "Storage changed path"); queries++;
                    }
                    for (int i = 0; i < 32; i++)
                    {
                        int x = random.Next(w), y = random.Next(h); byte cost = (byte)random.Next(batch % 2 == 0 ? 1 : 0, 32);
                        scalar.SetCellCost(x, y, cost); simd.SetCellCost(x, y, cost);
                    }
                    // Force topology/layout changes, including splits and reconnections.
                    int rx = random.Next(w - 17), ry = random.Next(h - 17); byte value = (byte)(batch % 2 == 0 ? 0 : 31);
                    scalar.SetRegionCost(rx, ry, rx + 16, ry + 16, value); simd.SetRegionCost(rx, ry, rx + 16, ry + 16, value);
                    scalar.ApplyUpdates(); simd.ApplyUpdates();
                    if (batch == 5)
                    {
                        scalar.TrimTableStorage(); simd.TrimTableStorage();
                        Require(scalar.RetainedL2SpareBytes == 0 && simd.RetainedL2SpareBytes == 0, "Trim retained spares");
                        var stats = simd.GetTableStorageStatistics();
                        Require(stats.L1CapacityBytes == stats.L1ActiveBytes && stats.L2CapacityBytes == stats.L2ActiveBytes, "Trim did not match logical payload");
                    }
                    Require(scalar.RetainedL2SpareBytes <= 128 << 10 && simd.RetainedL2SpareBytes <= 128 << 10, "Spare budget exceeded");
                    var rebuilt = new HpaStar2Level((byte[])simd.Walk.Clone(), w, h, new PathStorageOptions(), 2); rebuilt.Build();
                    DifferentialUpdateTest.CompareAll(simd, rebuilt, "Storage incremental/rebuild"); batches++;
                }
                // Reusing a context across Build must invalidate local endpoint caches too.
                scalar.Build(); simd.Build();
                for (int i = 0; i < 80; i++)
                {
                    int sx = random.Next(w), sy = random.Next(h), gx = random.Next(w), gy = random.Next(h);
                    Require(a.TryFindPath(sx, sy, gx, gy, pa) == b.TryFindPath(sx, sy, gx, gy, pb) && pa.SequenceEqual(pb), "Build cache stale");
                }
                Require(a.FallbackCount == 0 && b.FallbackCount == 0, "Storage fallback");
            }
        Console.WriteLine($"STORAGE PASS: {distances} entrance distances, {queries} identical paths, {batches} update/rebuild batches, bounded spares");
    }
    private static ushort[] ReferenceDistances(HpaStar2Level h, L1ClusterTable t, int cell)
    {
        int width = t.X1 - t.X0, area = t.Area; var d = new int[area]; Array.Fill(d, int.MaxValue); d[cell] = 0;
        var queue = new PriorityQueue<int, int>(); queue.Enqueue(cell, 0);
        while (queue.TryDequeue(out int u, out int cost))
        {
            if (cost != d[u]) continue; int x = u % width, y = u / width;
            void Step(int v) { int w = h.Walk[(t.Y0 + v / width) * h.W + t.X0 + v % width]; if (w == 0 || cost + w >= d[v]) return; d[v] = cost + w; queue.Enqueue(v, d[v]); }
            if (x > 0) Step(u - 1); if (x + 1 < width) Step(u + 1); if (y > 0) Step(u - width); if (y + 1 < t.Y1 - t.Y0) Step(u + width);
        }
        int root = h.Walk[(t.Y0 + cell / width) * h.W + t.X0 + cell % width];
        return Enumerable.Range(0, t.K).Select(e => d[t.Ly[e] * width + t.Lx[e]] == int.MaxValue ? ushort.MaxValue : (ushort)(d[t.Ly[e] * width + t.Lx[e]] + root - t.Dist[e * t.K + e])).ToArray();
    }
    private static void Require(bool value, string message) { if (!value) throw new InvalidOperationException(message); }
}

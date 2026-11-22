namespace HPAStar;

internal static class EntranceCoverTests
{
    internal static void Run()
    {
        var options = new EntranceCoverOptions();
        var random = new Random(9127);
        for (int length = 1; length <= 32; length++)
            foreach (int spacing in new[] { 0, 2, 4 })
            {
                var pairs = Enumerable.Repeat(7 * 256 + 13, length).ToArray();
                uint expected = length <= 5 ? 1u << ((length - 1) / 2) : 1u | (1u << (length - 1));
                if (length > 5 && spacing > 0) for (int i = spacing; i < length - 1; i += spacing) expected |= 1u << i;
                Require(HpaStar2Level.SelectEntranceCover(pairs, spacing, options) == expected, "Homogeneous sampling changed");
            }
        Require(HpaStar2Level.SelectEntranceCover(new[] { 31 * 256 + 1, 256 + 30 }, 2, options) == 3, "Directional cheap crossing lost");
        for (int sample = 0; sample < 3000; sample++)
        {
            int[] pairs = Enumerable.Range(0, random.Next(1, 33)).Select(_ => random.Next(5) == 0 ? 0 : random.Next(1, 32) * 256 + random.Next(1, 32)).ToArray();
            uint mask = HpaStar2Level.SelectEntranceCover(pairs, 2, options);
            var swapped = pairs.Select(p => ((p & 255) << 8) | (p >> 8)).ToArray();
            Require(mask == HpaStar2Level.SelectEntranceCover(swapped, 2, options), "Side mismatch");
            for (int left = 0; left < pairs.Length;)
            {
                if (pairs[left] == 0) { Require((mask & (1u << left)) == 0, "Blocked entrance"); left++; continue; }
                int right = left;
                while (right + 1 < pairs.Length && pairs[right + 1] != 0) right++;
                bool homogeneous = Enumerable.Range(left, right - left + 1).All(i => pairs[i] == pairs[left]);
                Require(Enumerable.Range(left, right - left + 1).Any(i => (mask & (1u << i)) != 0), "Disconnected run");
                int minA = Enumerable.Range(left, right - left + 1).Min(i => pairs[i] >> 8);
                int minB = Enumerable.Range(left, right - left + 1).Min(i => pairs[i] & 255);
                if (!homogeneous)
                {
                    Require(Enumerable.Range(left, right - left + 1).Any(i => (mask & (1u << i)) != 0 && (pairs[i] >> 8) == minA), "Cheapest A crossing lost");
                    Require(Enumerable.Range(left, right - left + 1).Any(i => (mask & (1u << i)) != 0 && (pairs[i] & 255) == minB), "Cheapest B crossing lost");
                }
                left = right + 1;
            }
        }
        foreach (MapKind kind in Enum.GetValues<MapKind>())
        {
            foreach (var shape in new[] { (96, 160), (256, 256) })
            {
                int w = shape.Item1, h = shape.Item2;
                var map = kind switch
                {
                    MapKind.Empty => MapGenerators.GenerateEmptyMap(w, h),
                    MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(w, h, .2, 42),
                    _ => MapGenerators.GenerateBraidMaze(w, h, .2, 42)
                };
                for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = (byte)random.Next(1, 32);
                var engine = new HpaStar2Level(map, w, h, 2); engine.Build();
                var context = engine.CreateContext(); var path = new List<int>();
                for (int batch = 0; batch < 8; batch++)
                {
                    // Both pure cost edits and topology changes, including cluster corners.
                    for (int j = 0; j < 16; j++)
                    {
                        int x = j < 4 ? Math.Min(w - 1, 31 + j) : random.Next(w), y = random.Next(h);
                        engine.SetCellCost(x, y, (byte)random.Next(batch % 2 == 0 ? 1 : 0, 32));
                    }
                    engine.ApplyUpdates();
                    var rebuilt = new HpaStar2Level((byte[])map.Clone(), w, h, 2); rebuilt.Build();
                    DifferentialUpdateTest.CompareAll(engine, rebuilt, $"Cover update {kind}/{w}x{h}/{batch}");
                    var flat = new FlatAStarEngine(map, w, h);
                    for (int j = 0; j < 20; j++)
                    {
                        var q = (random.Next(w), random.Next(h), random.Next(w), random.Next(h));
                        var reference = new List<int>();
                        bool a = flat.TryFindPath(q.Item1, q.Item2, q.Item3, q.Item4, reference);
                        bool b = context.TryFindPath(q.Item1, q.Item2, q.Item3, q.Item4, path);
                        Require(a == b, "Updated reachability mismatch");
                        if (b) Cost(map, w, q, path);
                    }
                    Require(context.FallbackCount == 0, "Unexpected fallback");
                }
            }
        }

        Console.WriteLine("ENTRANCE COVER PASS: 3000 masks, directional anchors, 48 rectangular/topology/cost batches, 960 updated queries");
    }

    internal static long Cost(byte[] map, int w, (int sx, int sy, int gx, int gy) q, List<int> path)
    {
        Require(path.Count > 0 && path[0] == q.sy * w + q.sx && path[^1] == q.gy * w + q.gx, "Path endpoints");
        long cost = 0;
        for (int i = 1; i < path.Count; i++)
        {
            int a = path[i - 1], b = path[i];
            Require((uint)b < (uint)map.Length && map[b] != 0 && Math.Abs(a % w - b % w) + Math.Abs(a / w - b / w) == 1, "Illegal path");
            cost += map[b];
        }
        return cost;
    }
    private static void Require(bool ok, string text) { if (!ok) throw new InvalidOperationException(text); }
}

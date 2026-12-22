namespace HPAStar;

internal static class OpenUniformTests
{
    internal static void Run()
    {
        int directions = 0;
        foreach (var shape in new[] { (96, 160), (33, 129) })
        {
            var (width, height) = shape;
            var map = new byte[width * height];
            Array.Fill(map, (byte)31);
            var engine = new HpaStar2Level(map, width, height, 2);
            engine.Build();
            foreach (var table in engine.L1Tables.Where(t => t.K > 0))
            {
                Require(table.IsOpenUniform && table.NibbleFlowField.Length == 0, "Open field retained storage");
                directions += CheckDirections(table);
            }
            var context = engine.CreateContext();
            var path = new List<int>();
            var referencePath = new List<int>();
            var random = new Random(4181);
            foreach (var edit in new[] { (15, 15, 0), (15, 15, 7), (15, 15, 31),
                (31, 31, 0), (31, 31, 31), (0, 0, 1), (0, 0, 31) })
            {
                engine.SetCellCost(edit.Item1, edit.Item2, (byte)edit.Item3);
                engine.ApplyUpdates();
                var fresh = new HpaStar2Level((byte[])map.Clone(), width, height, 2);
                fresh.Build();
                DifferentialUpdateTest.CompareAll(engine, fresh, "Open uniform transition");
                var reference = fresh.CreateContext();
                for (int i = 0; i < 50; i++)
                {
                    int sx = random.Next(width), sy = random.Next(height);
                    int gx = random.Next(width), gy = random.Next(height);
                    bool found = context.TryFindPath(sx, sy, gx, gy, path);
                    bool expected = reference.TryFindPath(sx, sy, gx, gy, referencePath);
                    Require(found == expected, "Transition changed reachability");
                    if (found)
                        Require(EntranceCoverTests.Cost(map, width, (sx, sy, gx, gy), path) ==
                                EntranceCoverTests.Cost(map, width, (sx, sy, gx, gy), referencePath),
                            "Transition changed route cost");
                }
                engine.TrimTableStorage();
                var storage = engine.GetTableStorageStatistics();
                Require(storage.L1ActiveBytes == storage.L1CapacityBytes, "Trim payload differs");
            }
            Require(engine.L1Tables.Where(t => t.K > 0).All(t => t.IsOpenUniform && t.NibbleFlowField.Length == 0),
                "Restored open clusters retained fields");
        }
        Console.WriteLine($"OPEN UNIFORM PASS: {directions} BFS parent directions, 14 edit/rebuild/trim transitions, 700 queries");
    }

    private static int CheckDirections(L1ClusterTable table)
    {
        int width = table.X1 - table.X0, height = table.Y1 - table.Y0, area = table.Area;
        var parents = new int[area];
        var queue = new int[area];
        int checkedCount = 0;
        for (int e = 0; e < table.K; e++)
        {
            Array.Fill(parents, -1);
            int root = table.Ly[e] * width + table.Lx[e], head = 0, tail = 1;
            parents[root] = root;
            queue[0] = root;
            while (head < tail)
            {
                int u = queue[head++], x = u % width, y = u / width;
                if (x + 1 < width) Visit(u, u + 1);
                if (x > 0) Visit(u, u - 1);
                if (y + 1 < height) Visit(u, u + width);
                if (y > 0) Visit(u, u - width);
            }
            for (int cell = 0; cell < area; cell++)
            {
                Require(table.TryGetDirection(e, cell, area, out var direction), "Open cell unreachable");
                if (cell == root) continue;
                int step = direction switch { Dir.Up => -width, Dir.Right => 1, Dir.Down => width, _ => -1 };
                Require(cell + step == parents[cell], "Formula differs from BFS tie order");
                checkedCount++;
            }
            void Visit(int parent, int cell)
            {
                if (parents[cell] != -1) return;
                parents[cell] = parent;
                queue[tail++] = cell;
            }
        }
        return checkedCount;
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }
}

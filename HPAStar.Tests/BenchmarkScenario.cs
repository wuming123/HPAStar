namespace HPAStar;

public enum WeightMode { Uniform1, Mixed1To31, Uniform31 }

internal static class BenchmarkScenario
{
    internal static byte[] CreateCosts(int count, WeightMode mode)
    {
        var costs = new byte[count];
        var random = new Random(1928);
        for (int i = 0; i < count; i++) costs[i] = mode == WeightMode.Uniform1 ? (byte)1 : mode == WeightMode.Uniform31 ? (byte)31 : (byte)random.Next(1, 32);
        return costs;
    }

    internal static byte[] CreateMap(MapKind kind, WeightMode mode, int size)
    {
        byte[] map = kind switch
        {
            MapKind.Empty => MapGenerators.GenerateEmptyMap(size, size),
            MapKind.RandomObstacles => MapGenerators.GenerateRandomObstacleMap(size, size, 0.20, 42),
            MapKind.Maze => MapGenerators.GenerateBraidMaze(size, size, 0.20, 42),
            _ => throw new ArgumentOutOfRangeException(nameof(kind))
        };
        byte[] costs = CreateCosts(map.Length, mode);
        for (int i = 0; i < map.Length; i++) if (map[i] != 0) map[i] = costs[i];
        return map;
    }

    internal static (int sx, int sy, int gx, int gy)[] CreateQueries(byte[] map, int size, int count)
    {
        var random = new Random(1042);
        var queries = new (int, int, int, int)[count];
        for (int i = 0; i < count; i++)
        {
            int sx, sy, gx, gy;
            do { sx = random.Next(size); sy = random.Next(size); } while (map[sy * size + sx] == 0);
            do { gx = random.Next(size); gy = random.Next(size); }
            while (map[gy * size + gx] == 0 || (sx == gx && sy == gy));
            queries[i] = (sx, sy, gx, gy);
        }
        return queries;
    }
}

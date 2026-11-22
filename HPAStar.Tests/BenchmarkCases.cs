namespace HPAStar;

public sealed record TerrainCase(string Name, int Size, MapKind Map, WeightMode Weights)
{
    public override string ToString() => Name;
    internal byte[] CreateMap() => BenchmarkScenario.CreateMap(Map, Weights, Size);
}
public enum QueryRoute { Short128, Medium512, Long, SameGoal }
public sealed record QueryCase(TerrainCase Terrain, QueryRoute Route)
{
    public override string ToString() => $"{Terrain}_{Route}";
    internal (int sx, int sy, int gx, int gy)[] CreateQueries(byte[] map, int count)
    {
        int size = Terrain.Size;
        var queries = BenchmarkScenario.CreateQueries(map, size, count);
        if (Route == QueryRoute.SameGoal)
            for (int i = 1; i < count; i++) queries[i] = (queries[i].sx, queries[i].sy, queries[0].gx, queries[0].gy);
        else if (Route != QueryRoute.Long)
        {
            var rng = new Random(1042);
            int dx = Route == QueryRoute.Short128 ? 128 : 256, dy = Route == QueryRoute.Short128 ? 0 : 256;
            for (int i = 0; i < count; i++)
            {
                int sx, sy, gx, gy;
                do { sx = rng.Next(size); sy = rng.Next(size); gx = sx + (sx + dx < size ? dx : -dx); gy = sy + (sy + dy < size ? dy : -dy); }
                while (map[sy * size + sx] == 0 || map[gy * size + gx] == 0);
                queries[i] = (sx, sy, gx, gy);
            }
        }
        return queries;
    }
}
public enum EditKind { SingleCost, Costs8, Topology32 }
public sealed record UpdateCase(TerrainCase Terrain, EditKind Edit)
{
    public override string ToString() => $"{Terrain}_{Edit}";
}
internal static class BenchmarkCases
{
    internal static readonly TerrainCase RandomMixed = new("RandomMixed2048", 2048, MapKind.RandomObstacles, WeightMode.Mixed1To31);
    internal static readonly TerrainCase EmptyMixed = new("EmptyMixed2048", 2048, MapKind.Empty, WeightMode.Mixed1To31);
    internal static readonly TerrainCase MazeMixed = new("MazeMixed2048", 2048, MapKind.Maze, WeightMode.Mixed1To31);
    internal static readonly QueryCase[] Queries = [
        new(new("RandomUnit2048",2048,MapKind.RandomObstacles,WeightMode.Uniform1),QueryRoute.Long),
        new(new("RandomHigh2048",2048,MapKind.RandomObstacles,WeightMode.Uniform31),QueryRoute.Long),
        new(RandomMixed,QueryRoute.Short128),new(RandomMixed,QueryRoute.Medium512),
        new(RandomMixed,QueryRoute.Long),new(RandomMixed,QueryRoute.SameGoal),
        new(EmptyMixed,QueryRoute.Long),new(MazeMixed,QueryRoute.Long)];
    internal static readonly TerrainCase[] Builds = [new("RandomMixed1024", 1024, MapKind.RandomObstacles, WeightMode.Mixed1To31), RandomMixed, EmptyMixed, MazeMixed];
    internal static readonly UpdateCase[] Updates = [new(RandomMixed, EditKind.SingleCost), new(RandomMixed, EditKind.Costs8), new(RandomMixed, EditKind.Topology32), new(EmptyMixed, EditKind.SingleCost), new(MazeMixed, EditKind.Topology32)];
}

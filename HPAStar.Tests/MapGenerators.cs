namespace HPAStar;

public enum MapKind {
    Empty,
    RandomObstacles,
    Maze
}


public static class MapGenerators {
    public static byte[] GenerateEmptyMap(int w, int h) {
        byte[] map = new byte[w * h];
        Array.Fill(map, (byte)1);
        return map;
    }

    public static byte[] GenerateRandomObstacleMap(int w, int h, double obstacleDensity = 0.20, int seed = 42) {
        byte[] map = new byte[w * h];
        var rng = new Random(seed);
        for (int i = 0; i < map.Length; i++) {
            map[i] = (byte)(rng.NextDouble() >= obstacleDensity ? 1 : 0);
        }

        return map;
    }

    public static byte[] GenerateBraidMaze(int w, int h, double loopProbability = 0.20, int seed = 42) {
        byte[] map = new byte[w * h];
        var rng = new Random(seed);
        int[] stack = new int[(w / 2) * (h / 2) + 10];
        int top = 0;

        map[1 * w + 1] = 1;
        stack[top++] = (1 << 16) | 1;

        int[] dirs = { 0, 1, 2, 3 };
        int[] dx = { 0, 2, 0, -2 };
        int[] dy = { -2, 0, 2, 0 };

        while (top > 0) {
            int cur = stack[top - 1];
            int cx = cur >> 16, cy = cur & 0xFFFF;

            for (int i = 0; i < 4; i++) {
                int r = rng.Next(i, 4);
                (dirs[i], dirs[r]) = (dirs[r], dirs[i]);
            }

            bool moved = false;
            for (int i = 0; i < 4; i++) {
                int d = dirs[i];
                int nx = cx + dx[d], ny = cy + dy[d];

                if (nx > 0 && nx < w - 1 && ny > 0 && ny < h - 1 && map[ny * w + nx] == 0) {
                    map[(cy + dy[d] / 2) * w + (cx + dx[d] / 2)] = 1;
                    map[ny * w + nx] = 1;
                    stack[top++] = (nx << 16) | ny;
                    moved = true;
                    break;
                }
            }

            if (!moved) top--;
        }

        for (int y = 1; y < h - 1; y += 2) {
            for (int x = 1; x < w - 1; x += 2) {
                if (map[y * w + x] == 1 && rng.NextDouble() < loopProbability) {
                    int d = rng.Next(4);
                    int nx = x + dx[d] / 2, ny = y + dy[d] / 2;
                    if (nx > 0 && nx < w - 1 && ny > 0 && ny < h - 1)
                        map[ny * w + nx] = 1;
                }
            }
        }

        return map;
    }
}

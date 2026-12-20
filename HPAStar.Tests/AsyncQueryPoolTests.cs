namespace HPAStar;

internal static class AsyncQueryPoolTests
{
    internal static async Task RunAsync()
    {
        CheckThrows<ArgumentOutOfRangeException>(() => _ = new PathQueryPoolOptions(workerCount: 0));
        CheckThrows<ArgumentOutOfRangeException>(() => _ = new PathQueryPoolOptions(queueCapacity: 0));
        CheckThrows<ArgumentOutOfRangeException>(() => _ = new PathQueryPoolOptions(lowerBoundMinimumDistance: -1));
        await CheckConcurrentQueriesAsync();
        await CheckExclusiveEditsAsync();
        await CheckCancellationAndDisposalAsync();
        Console.WriteLine("ASYNC POOL PASS: options, concurrent queries, shared edit boundaries, cancellation and disposal");
    }

    private static async Task CheckConcurrentQueriesAsync()
    {
        const int width = 288, height = 160;
        var random = new Random(1051);
        var map = new byte[width * height];
        for (int i = 0; i < map.Length; i++)
            map[i] = random.Next(5) == 0 ? (byte)0 : (byte)random.Next(1, 32);
        var engine = new HpaStar2Level(map, width, height, 2);
        CheckThrows<InvalidOperationException>(() => _ = engine.CreateQueryPool());
        engine.Build();

        await using (var defaultPool = engine.CreateQueryPool())
            Require(defaultPool.Options.WorkerCount == 4, "Expected four workers by default");

        var options = new PathQueryPoolOptions(workerCount: 3, queueCapacity: 2,
            useLowerBoundHeuristic: true, lowerBoundMinimumDistance: 64);
        await using var pool = engine.CreateQueryPool(options);
        Require(pool.Options.WorkerCount == 3, "Explicit worker count was not applied");
        var sync = engine.CreateContext();
        sync.UseLowerBoundHeuristic = true;
        sync.LowerBoundMinimumDistance = 64;
        var goals = Enumerable.Range(0, map.Length).ToArray();
        random.Shuffle(goals);

        var expected = new (bool Found, int[] Path)[240];
        var queries = new (int Sx, int Sy, int Gx, int Gy)[expected.Length];
        var path = new List<int>();
        for (int i = 0; i < expected.Length; i++)
        {
            int start = random.Next(map.Length), goal = goals[i];
            int sx = start % width, sy = start / width, gx = goal % width, gy = goal / width;
            bool found = sync.TryFindPath(sx, sy, gx, gy, path);
            expected[i] = (found, path.ToArray());
            queries[i] = (sx, sy, gx, gy);
        }

        var pending = queries.Select(q => pool.FindPathAsync(q.Sx, q.Sy, q.Gx, q.Gy).AsTask());
        PathQueryResult[] results = await Task.WhenAll(pending);
        for (int i = 0; i < results.Length; i++)
        {
            Require(results[i].Found == expected[i].Found, "Pooled reachability differs");
            Require(results[i].Path.Span.SequenceEqual(expected[i].Path), "Pooled path differs or was overwritten");
        }
        await ExpectAsync<ArgumentOutOfRangeException>(pool.FindPathAsync(-1, 0, 0, 0).AsTask());
        Require((await pool.FindPathAsync(32, 32, 32, 32)).Found == (map[32 * width + 32] != 0),
            "Pool could not process a request after rejecting invalid coordinates");

        // Verify FindPathPooledAsync (ArrayPool-backed zero-alloc path delivery) and goal affinity.
        var pooledPending = queries.Select(q => pool.FindPathPooledAsync(q.Sx, q.Sy, q.Gx, q.Gy).AsTask()).ToArray();
        PooledPathQueryResult[] pooledResults = await Task.WhenAll(pooledPending);
        for (int i = 0; i < pooledResults.Length; i++)
        {
            using var res = pooledResults[i];
            Require(res.Found == expected[i].Found, "Pooled-buffer reachability differs");
            Require(res.Span.SequenceEqual(expected[i].Path), "Pooled-buffer path differs");
        }
        await ExpectAsync<ArgumentOutOfRangeException>(pool.FindPathPooledAsync(0, -1, 0, 0).AsTask());
    }

    private static async Task CheckExclusiveEditsAsync()
    {
        const int size = 160;
        var engine = new HpaStar2Level(Enumerable.Repeat((byte)1, size * size).ToArray(), size, size, 2);
        engine.Build();
        var options = new PathQueryPoolOptions(workerCount: 1, queueCapacity: 1, useLowerBoundHeuristic: false);
        await using var first = engine.CreateQueryPool(options);
        await using var second = engine.CreateQueryPool(options);
        var before = await first.FindPathAsync(30, 80, 130, 80);
        Require(before.Found && before.Path.Length == 101, "Edit fixture must have a direct path");

        Task<PathQueryResult> pending = null!;
        first.RunExclusive(map =>
        {
            // If the second pool reads an unpublished edit, the old direct path is still cached in the map.
            pending = second.FindPathAsync(30, 80, 130, 80).AsTask();
            Require(!pending.IsCompleted, "A second pool ran during an exclusive operation");
            map.SetRegionCost(63, 0, 64, size, 0);
            map.ApplyUpdates();
        });
        var blocked = await pending;
        Require(!blocked.Found && blocked.Path.IsEmpty, "Pool did not observe the published topology");
        Require(before.Path.Length == 101 && before.Path.Span[50] == 80 * size + 80,
            "Completed paths must retain their own storage after updates");

        CheckThrows<InvalidOperationException>(() => first.RunExclusive(_ => throw new InvalidOperationException()));
        second.RunExclusive(map =>
        {
            map.SetRegionCost(63, 0, 64, size, 1);
            map.Build();
        });
        var restored = await first.FindPathAsync(30, 80, 130, 80);
        Require(restored.Found && restored.Path.Span.SequenceEqual(before.Path.Span),
            "Pool did not observe a rebuilt map or failed to recover after an exclusive operation threw");
    }

    private static async Task CheckCancellationAndDisposalAsync()
    {
        const int size = 64;
        var engine = new HpaStar2Level(Enumerable.Repeat((byte)1, size * size).ToArray(), size, size, 2);
        engine.Build();
        var options = new PathQueryPoolOptions(workerCount: 1, queueCapacity: 1);
        await using var pool = engine.CreateQueryPool(options);

        using var alreadyCanceled = new CancellationTokenSource();
        alreadyCanceled.Cancel();
        await ExpectAsync<OperationCanceledException>(
            pool.FindPathAsync(0, 0, 63, 63, alreadyCanceled.Token).AsTask());

        using var queuedCancellation = new CancellationTokenSource();
        Task<PathQueryResult> accepted = null!, rejected = null!;
        Task<PathQueryResult>[] saturated = null!;
        Task canceled = null!, disposal = null!;
        pool.RunExclusive(_ =>
        {
            accepted = pool.FindPathAsync(0, 0, 63, 63).AsTask();
            // With one worker and one queue slot, one of these additional writers must wait for room.
            canceled = Task.WhenAll(
                pool.FindPathAsync(0, 0, 60, 60, queuedCancellation.Token).AsTask(),
                pool.FindPathAsync(0, 0, 61, 61, queuedCancellation.Token).AsTask());
            queuedCancellation.Cancel();
            saturated =
            [
                pool.FindPathAsync(0, 0, 60, 61).AsTask(),
                pool.FindPathAsync(0, 0, 61, 60).AsTask()
            ];
            disposal = pool.DisposeAsync().AsTask();
            Require(!disposal.IsCompleted, "Disposal did not wait for an accepted query");
            rejected = pool.FindPathAsync(0, 0, 62, 62).AsTask();
        });
        await ExpectAsync<OperationCanceledException>(canceled);
        await ExpectAsync<ObjectDisposedException>(rejected);
        var completed = await accepted;
        Require(completed.Found && completed.Path.Length == 127, "Disposal discarded an accepted query");
        int rejectedWriters = 0;
        foreach (var writer in saturated)
        {
            try { Require((await writer).Found, "A buffered query was not processed"); }
            catch (ObjectDisposedException) { rejectedWriters++; }
        }
        Require(rejectedWriters > 0, "Disposal did not close submissions waiting for room");
        await disposal;
        await pool.DisposeAsync();
        CheckThrows<ObjectDisposedException>(() => pool.RunExclusive(_ => { }));
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private static void CheckThrows<T>(Action action) where T : Exception
    {
        try { action(); }
        catch (T) { return; }
        throw new InvalidOperationException($"Expected {typeof(T).Name}");
    }

    private static async Task ExpectAsync<T>(Task action) where T : Exception
    {
        try { await action; }
        catch (T) { return; }
        throw new InvalidOperationException($"Expected {typeof(T).Name}");
    }
}

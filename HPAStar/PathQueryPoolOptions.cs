namespace HPAStar;

/// <summary>Settings captured when an asynchronous query pool is created.</summary>
public sealed class PathQueryPoolOptions
{
    /// <summary>Maximum number of searches running in parallel in this pool. Defaults to 4.</summary>
    public int WorkerCount { get; }

    /// <summary>Maximum number of buffered requests. Further submissions await space.</summary>
    public int QueueCapacity { get; }

    /// <summary>Override for worker contexts. Null uses the ordinary context default.</summary>
    public bool? UseLowerBoundHeuristic { get; }

    /// <summary>Minimum Manhattan distance for the auxiliary search in worker contexts.</summary>
    public int LowerBoundMinimumDistance { get; }

    public PathQueryPoolOptions(int? workerCount = null, int queueCapacity = 128,
        bool? useLowerBoundHeuristic = null, int lowerBoundMinimumDistance = HpaStar2Level.Cs2)
    {
        int workers = workerCount ?? 4;
        if (workers < 1) throw new ArgumentOutOfRangeException(nameof(workerCount));
        ArgumentOutOfRangeException.ThrowIfLessThan(queueCapacity, 1);
        ArgumentOutOfRangeException.ThrowIfNegative(lowerBoundMinimumDistance);

        WorkerCount = workers;
        QueueCapacity = queueCapacity;
        UseLowerBoundHeuristic = useLowerBoundHeuristic;
        LowerBoundMinimumDistance = lowerBoundMinimumDistance;
    }
}

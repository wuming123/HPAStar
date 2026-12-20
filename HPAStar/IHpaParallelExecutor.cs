namespace HPAStar;

/// <summary>
/// Caller-provided thread pool / parallel execution backend for HPA* build and incremental update loops.
/// </summary>
public interface IHpaParallelExecutor
{
    /// <summary>Number of worker threads backing this executor (1 runs serially on the caller thread).</summary>
    int ConcurrencyLevel { get; }

    /// <summary>Executes [fromInclusive, toExclusive) and waits until all iterations complete.</summary>
    void ParallelFor(int fromInclusive, int toExclusive, Action<int> body);

    /// <summary>Executes [fromInclusive, toExclusive) with per-worker local state and waits until completion.</summary>
    void ParallelFor<TLocal>(int fromInclusive, int toExclusive, Func<TLocal> localInit,
        Func<int, TLocal, TLocal> body, Action<TLocal> localFinally);
}

/// <summary>Inline single-threaded executor that creates no threads and uses no thread pool.</summary>
public sealed class SerialHpaParallelExecutor : IHpaParallelExecutor
{
    public static SerialHpaParallelExecutor Instance { get; } = new();

    private SerialHpaParallelExecutor() { }

    public int ConcurrencyLevel => 1;

    public void ParallelFor(int fromInclusive, int toExclusive, Action<int> body)
    {
        ArgumentNullException.ThrowIfNull(body);
        for (int i = fromInclusive; i < toExclusive; i++)
            body(i);
    }

    public void ParallelFor<TLocal>(int fromInclusive, int toExclusive, Func<TLocal> localInit,
        Func<int, TLocal, TLocal> body, Action<TLocal> localFinally)
    {
        ArgumentNullException.ThrowIfNull(localInit);
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(localFinally);
        if (fromInclusive >= toExclusive) return;
        TLocal local = localInit();
        try
        {
            for (int i = fromInclusive; i < toExclusive; i++)
                local = body(i, local);
        }
        finally
        {
            localFinally(local);
        }
    }
}

/// <summary>Adapts a caller-provided <see cref="TaskScheduler"/> for HPA* parallel loops.</summary>
public sealed class TaskSchedulerHpaParallelExecutor : IHpaParallelExecutor
{
    private readonly ParallelOptions _options;

    public static TaskSchedulerHpaParallelExecutor Default { get; } = new(TaskScheduler.Default);

    public TaskSchedulerHpaParallelExecutor(TaskScheduler scheduler, int maxDegreeOfParallelism = -1)
    {
        ArgumentNullException.ThrowIfNull(scheduler);
        if (maxDegreeOfParallelism == 0 || maxDegreeOfParallelism < -1)
            throw new ArgumentOutOfRangeException(nameof(maxDegreeOfParallelism));
        Scheduler = scheduler;
        ConcurrencyLevel = maxDegreeOfParallelism > 0
            ? maxDegreeOfParallelism
            : Math.Max(1, scheduler.MaximumConcurrencyLevel == int.MaxValue
                ? Environment.ProcessorCount
                : scheduler.MaximumConcurrencyLevel);
        _options = new ParallelOptions
        {
            TaskScheduler = scheduler,
            MaxDegreeOfParallelism = maxDegreeOfParallelism
        };
    }

    public TaskScheduler Scheduler { get; }
    public int ConcurrencyLevel { get; }

    public void ParallelFor(int fromInclusive, int toExclusive, Action<int> body)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (fromInclusive >= toExclusive) return;
        if (ConcurrencyLevel <= 1 || toExclusive - fromInclusive <= 1)
        {
            for (int i = fromInclusive; i < toExclusive; i++)
                body(i);
            return;
        }
        Parallel.For(fromInclusive, toExclusive, _options, body);
    }

    public void ParallelFor<TLocal>(int fromInclusive, int toExclusive, Func<TLocal> localInit,
        Func<int, TLocal, TLocal> body, Action<TLocal> localFinally)
    {
        ArgumentNullException.ThrowIfNull(localInit);
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(localFinally);
        if (fromInclusive >= toExclusive) return;
        if (ConcurrencyLevel <= 1 || toExclusive - fromInclusive <= 1)
        {
            SerialHpaParallelExecutor.Instance.ParallelFor(fromInclusive, toExclusive, localInit, body, localFinally);
            return;
        }
        Parallel.For(fromInclusive, toExclusive, _options, localInit,
            (i, _, local) => body(i, local), localFinally);
    }
}

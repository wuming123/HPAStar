using System.Threading.Channels;

namespace HPAStar;

/// <summary>The outcome of a pooled search. Path cells are row-major indices including both endpoints.</summary>
public readonly record struct PathQueryResult(bool Found, ReadOnlyMemory<int> Path);

/// <summary>
/// Runs asynchronous searches on the .NET thread pool. Each worker owns its query context.
/// Use <see cref="RunExclusive"/> to publish map changes while pooled queries are active.
/// </summary>
public sealed class PathQueryPool : IAsyncDisposable
{
    private readonly HpaStar2Level _engine;
    private readonly ReaderWriterLockSlim _mapGate;
    private readonly Channel<Request> _requests;
    private readonly Task _workers;
    private int _disposed;

    public PathQueryPoolOptions Options { get; }

    internal PathQueryPool(HpaStar2Level engine, PathQueryPoolOptions options, ReaderWriterLockSlim mapGate)
    {
        _engine = engine;
        _mapGate = mapGate;
        Options = options;
        _requests = Channel.CreateBounded<Request>(new BoundedChannelOptions(options.QueueCapacity)
        {
            FullMode = BoundedChannelFullMode.Wait,
            SingleReader = options.WorkerCount == 1
        });
        var workers = new Task[options.WorkerCount];
        for (int i = 0; i < workers.Length; i++)
            workers[i] = Task.Run(WorkAsync);
        _workers = Task.WhenAll(workers);
    }

    /// <summary>Queues a search. Unreachable requests return an empty path.</summary>
    /// <remarks>
    /// Cancellation stops the wait and skips any request that has not started.
    /// A search already running can finish on its worker. Results own their storage.
    /// </remarks>
    public async ValueTask<PathQueryResult> FindPathAsync(int sx, int sy, int gx, int gy,
        CancellationToken cancellationToken = default)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)sx >= (uint)_engine.W) throw new ArgumentOutOfRangeException(nameof(sx));
        if ((uint)sy >= (uint)_engine.H) throw new ArgumentOutOfRangeException(nameof(sy));
        if ((uint)gx >= (uint)_engine.W) throw new ArgumentOutOfRangeException(nameof(gx));
        if ((uint)gy >= (uint)_engine.H) throw new ArgumentOutOfRangeException(nameof(gy));

        var request = new Request(sx, sy, gx, gy);
        using var cancellation = cancellationToken.UnsafeRegister(static (state, token) =>
            ((Request)state!).Completion.TrySetCanceled(token), request);
        try
        {
            await _requests.Writer.WriteAsync(request, cancellationToken).ConfigureAwait(false);
        }
        catch (ChannelClosedException)
        {
            throw new ObjectDisposedException(nameof(PathQueryPool));
        }
        return await request.Completion.Task.ConfigureAwait(false);
    }

    /// <summary>
    /// Waits for active pooled searches on this engine and runs a synchronous map operation exclusively.
    /// Group cell edits and their ApplyUpdates call in the same operation.
    /// </summary>
    /// <remarks>
    /// Pending searches may run on the new map. Direct engine operations and synchronous query
    /// contexts still follow the caller's existing phase synchronization. Finish the operation
    /// before waiting for pooled queries or pool disposal.
    /// </remarks>
    public void RunExclusive(Action<HpaStar2Level> operation)
    {
        ArgumentNullException.ThrowIfNull(operation);
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
        _mapGate.EnterWriteLock();
        try { operation(_engine); }
        finally { _mapGate.ExitWriteLock(); }
    }

    /// <summary>Closes submission and waits for accepted requests and workers to finish.</summary>
    public ValueTask DisposeAsync()
    {
        Interlocked.Exchange(ref _disposed, 1);
        _requests.Writer.TryComplete();
        return new ValueTask(_workers);
    }

    private async Task WorkAsync()
    {
        QueryContext2Level? context = null;
        var path = new List<int>();
        await foreach (var request in _requests.Reader.ReadAllAsync().ConfigureAwait(false))
        {
            if (request.Completion.Task.IsCompleted) continue;
            try
            {
                bool found;
                _mapGate.EnterReadLock();
                try
                {
                    if (request.Completion.Task.IsCompleted) continue;
                    if (context is null)
                    {
                        context = _engine.CreateContext();
                        context.LowerBoundMinimumDistance = Options.LowerBoundMinimumDistance;
                        if (Options.UseLowerBoundHeuristic is bool enabled)
                            context.UseLowerBoundHeuristic = enabled;
                    }
                    found = context.TryFindPath(request.Sx, request.Sy, request.Gx, request.Gy, path);
                }
                finally { _mapGate.ExitReadLock(); }

                if (!request.Completion.Task.IsCompleted)
                    request.Completion.TrySetResult(found ? new PathQueryResult(true, path.ToArray()) : default);
            }
            catch (Exception exception)
            {
                request.Completion.TrySetException(exception);
            }
        }
    }

    private sealed class Request(int sx, int sy, int gx, int gy)
    {
        internal readonly int Sx = sx, Sy = sy, Gx = gx, Gy = gy;
        internal readonly TaskCompletionSource<PathQueryResult> Completion =
            new(TaskCreationOptions.RunContinuationsAsynchronously);
    }
}

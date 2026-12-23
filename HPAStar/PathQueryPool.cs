using System.Buffers;
using System.Collections.Concurrent;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading.Tasks.Sources;

namespace HPAStar;

/// <summary>The outcome of a pooled search. Path cells are row-major indices including both endpoints.</summary>
public readonly record struct PathQueryResult(bool Found, ReadOnlyMemory<int> Path);

/// <summary>
/// A zero-allocation pooled search result backed by <see cref="ArrayPool{T}.Shared"/>.
/// Dispose after consuming <see cref="Path"/> or <see cref="Span"/> to return the buffer.
/// </summary>
public readonly struct PooledPathQueryResult : IDisposable
{
    private readonly int[]? _buffer;
    public bool Found { get; }
    public int Length { get; }
    public ReadOnlyMemory<int> Path => _buffer is null ? ReadOnlyMemory<int>.Empty : _buffer.AsMemory(0, Length);
    public ReadOnlySpan<int> Span => _buffer is null ? ReadOnlySpan<int>.Empty : _buffer.AsSpan(0, Length);

    internal PooledPathQueryResult(bool found, int[]? buffer, int length)
    {
        Found = found;
        _buffer = buffer;
        Length = length;
    }

    public void Dispose()
    {
        if (_buffer is not null)
            ArrayPool<int>.Shared.Return(_buffer);
    }
}

/// <summary>
/// Striped reader / exclusive writer gate shared across all <see cref="PathQueryPool"/> instances
/// bound to the same <see cref="HpaStar2Level"/>. Eliminates cross-core cache-line bouncing on
/// concurrent read entry while guaranteeing strict mutual exclusion for <see cref="PathQueryPool.RunExclusive"/>.
/// </summary>
internal sealed class MapAccessGate
{
    [StructLayout(LayoutKind.Explicit, Size = 64)]
    private struct ReaderSlot
    {
        [FieldOffset(0)]
        public int Count;
    }

    private const int SlotCount = 64;
    private readonly ReaderSlot[] _slots = new ReaderSlot[SlotCount];
    private readonly object _writeLock = new();
    private readonly object _drainLock = new();
    private readonly ManualResetEventSlim _writerDone = new(initialState: true);
    private int _nextSlot;
    private int _writerActive;
    private int _writerWaiting;

    internal int AllocateSlot() => (Interlocked.Increment(ref _nextSlot) - 1) & (SlotCount - 1);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void EnterRead(int slot)
    {
        while (true)
        {
            Interlocked.Increment(ref _slots[slot].Count);
            if (Volatile.Read(ref _writerActive) == 0)
                return;
            if (Interlocked.Decrement(ref _slots[slot].Count) == 0 && Volatile.Read(ref _writerWaiting) != 0)
                SignalDrained();
            _writerDone.Wait();
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ExitRead(int slot)
    {
        if (Interlocked.Decrement(ref _slots[slot].Count) == 0 && Volatile.Read(ref _writerWaiting) != 0)
            SignalDrained();
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private void SignalDrained()
    {
        lock (_drainLock)
            Monitor.PulseAll(_drainLock);
    }

    private bool HasActiveReaders()
    {
        for (int i = 0; i < SlotCount; i++)
            if (Volatile.Read(ref _slots[i].Count) > 0)
                return true;
        return false;
    }

    internal void EnterWrite()
    {
        Monitor.Enter(_writeLock);
        _writerDone.Reset();
        Interlocked.Exchange(ref _writerActive, 1);
        if (HasActiveReaders())
        {
            Interlocked.Exchange(ref _writerWaiting, 1);
            try
            {
                var spinner = default(SpinWait);
                for (int i = 0; i < 16 && HasActiveReaders(); i++) spinner.SpinOnce();
                if (HasActiveReaders())
                {
                    lock (_drainLock)
                    {
                        while (HasActiveReaders())
                            Monitor.Wait(_drainLock);
                    }
                }
            }
            catch
            {
                Volatile.Write(ref _writerWaiting, 0);
                Interlocked.Exchange(ref _writerActive, 0);
                _writerDone.Set();
                Monitor.Exit(_writeLock);
                throw;
            }
            Volatile.Write(ref _writerWaiting, 0);
        }
    }

    internal void ExitWrite()
    {
        Interlocked.Exchange(ref _writerActive, 0);
        _writerDone.Set();
        Monitor.Exit(_writeLock);
    }
}

/// <summary>
/// Runs asynchronous searches on the configured <see cref="TaskScheduler"/>. Each worker owns its
/// <see cref="QueryContext2Level"/> and affine queue; queries targeting the same goal are routed to
/// the same worker to reuse warmed lower-bound and goal-insertion caches, with work-stealing under skew.
/// Use <see cref="RunExclusive"/> to publish map changes while pooled queries are active.
/// </summary>
public sealed class PathQueryPool : IAsyncDisposable
{
    private readonly HpaStar2Level _engine;
    private readonly MapAccessGate _mapGate;
    private readonly int _workerCount;
    private readonly bool _useGoalAffinity;
    private readonly ConcurrentQueue<RequestNode>[] _queues;
    private readonly int[] _queueCounts;
    private readonly SemaphoreSlim[] _workerWake;
    private readonly int[] _workerSleeping;
    private readonly int[] _workerGoal;
    private readonly SemaphoreSlim _queueSlots;
    private readonly ConcurrentStack<RequestNode> _nodePool = new();
    private readonly int _nodePoolCap;
    private int _nodePoolCount;
    private readonly CancellationTokenSource _disposeCts = new();
    private readonly Task _workers;
    private int _disposed;
    private int _workersShutdown;
    private int _pendingSubmissions;
    private int _rrCounter;

    public PathQueryPoolOptions Options { get; }

    internal PathQueryPool(HpaStar2Level engine, PathQueryPoolOptions options, MapAccessGate mapGate)
    {
        _engine = engine;
        _mapGate = mapGate;
        Options = options;
        _workerCount = options.WorkerCount;
        _useGoalAffinity = options.EnableGoalAffinity;
        _queues = new ConcurrentQueue<RequestNode>[_workerCount];
        _queueCounts = new int[_workerCount];
        _workerWake = new SemaphoreSlim[_workerCount];
        _workerSleeping = new int[_workerCount];
        _workerGoal = new int[_workerCount];
        Array.Fill(_workerGoal, -1);
        _queueSlots = new SemaphoreSlim(options.QueueCapacity, options.QueueCapacity);
        _nodePoolCap = Math.Max(256, options.QueueCapacity * 2);

        var workers = new Task[_workerCount];
        for (int i = 0; i < _workerCount; i++)
        {
            _queues[i] = new ConcurrentQueue<RequestNode>();
            _workerWake[i] = new SemaphoreSlim(0);
            int workerId = i;
            workers[i] = Task.Factory.StartNew(
                () => WorkAsync(workerId), CancellationToken.None, TaskCreationOptions.DenyChildAttach, options.TaskScheduler).Unwrap();
        }
        _workers = Task.WhenAll(workers);
    }

    /// <summary>Queues a search. Unreachable requests return an empty path.</summary>
    /// <remarks>
    /// Cancellation stops the wait and skips any request that has not started.
    /// A search already running can finish on its worker. Results own their storage.
    /// </remarks>
    public ValueTask<PathQueryResult> FindPathAsync(int sx, int sy, int gx, int gy,
        CancellationToken cancellationToken = default)
    {
        if (TryValidateFailure(sx, sy, gx, gy, cancellationToken, out var error))
            return error is OperationCanceledException
                ? ValueTask.FromCanceled<PathQueryResult>(cancellationToken)
                : ValueTask.FromException<PathQueryResult>(error);

        if (_queueSlots.Wait(0))
        {
            var node = TryEnqueueWithSlot(sx, sy, gx, gy, pooledResult: false, cancellationToken);
            return node is null
                ? ValueTask.FromException<PathQueryResult>(new ObjectDisposedException(nameof(PathQueryPool)))
                : new ValueTask<PathQueryResult>(node, node.Token);
        }
        return FindPathSlowAsync(sx, sy, gx, gy, cancellationToken);
    }

    /// <summary>
    /// Queues a search whose path buffer is rented from <see cref="ArrayPool{T}.Shared"/>,
    /// avoiding per-query array and task allocations in steady state. Dispose the returned
    /// <see cref="PooledPathQueryResult"/> once the path has been consumed.
    /// </summary>
    public ValueTask<PooledPathQueryResult> FindPathPooledAsync(int sx, int sy, int gx, int gy,
        CancellationToken cancellationToken = default)
    {
        if (TryValidateFailure(sx, sy, gx, gy, cancellationToken, out var error))
            return error is OperationCanceledException
                ? ValueTask.FromCanceled<PooledPathQueryResult>(cancellationToken)
                : ValueTask.FromException<PooledPathQueryResult>(error);

        if (_queueSlots.Wait(0))
        {
            var node = TryEnqueueWithSlot(sx, sy, gx, gy, pooledResult: true, cancellationToken);
            return node is null
                ? ValueTask.FromException<PooledPathQueryResult>(new ObjectDisposedException(nameof(PathQueryPool)))
                : new ValueTask<PooledPathQueryResult>(node, node.Token);
        }
        return FindPathPooledSlowAsync(sx, sy, gx, gy, cancellationToken);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool TryValidateFailure(int sx, int sy, int gx, int gy, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Exception? error)
    {
        if (Volatile.Read(ref _disposed) != 0)
        {
            error = new ObjectDisposedException(nameof(PathQueryPool));
            return true;
        }
        if (cancellationToken.IsCancellationRequested)
        {
            error = new OperationCanceledException(cancellationToken);
            return true;
        }
        if ((uint)sx >= (uint)_engine.W) { error = new ArgumentOutOfRangeException(nameof(sx)); return true; }
        if ((uint)sy >= (uint)_engine.H) { error = new ArgumentOutOfRangeException(nameof(sy)); return true; }
        if ((uint)gx >= (uint)_engine.W) { error = new ArgumentOutOfRangeException(nameof(gx)); return true; }
        if ((uint)gy >= (uint)_engine.H) { error = new ArgumentOutOfRangeException(nameof(gy)); return true; }
        error = null;
        return false;
    }

    private RequestNode? TryEnqueueWithSlot(int sx, int sy, int gx, int gy, bool pooledResult, CancellationToken cancellationToken)
    {
        Interlocked.Increment(ref _pendingSubmissions);
        try
        {
            if (Volatile.Read(ref _disposed) != 0)
            {
                _queueSlots.Release();
                return null;
            }
            var node = RentNode(sx, sy, gx, gy, pooledResult, cancellationToken);
            int shard = SelectShard(gx, gy);
            _queues[shard].Enqueue(node);
            Interlocked.Increment(ref _queueCounts[shard]);
            WakeWorker(shard);
            return node;
        }
        finally
        {
            Interlocked.Decrement(ref _pendingSubmissions);
        }
    }

    private async ValueTask<PathQueryResult> FindPathSlowAsync(int sx, int sy, int gx, int gy,
        CancellationToken cancellationToken)
    {
        await WaitForQueueSlotAsync(cancellationToken).ConfigureAwait(false);
        var node = TryEnqueueWithSlot(sx, sy, gx, gy, pooledResult: false, cancellationToken)
            ?? throw new ObjectDisposedException(nameof(PathQueryPool));
        return await new ValueTask<PathQueryResult>(node, node.Token).ConfigureAwait(false);
    }

    private async ValueTask<PooledPathQueryResult> FindPathPooledSlowAsync(int sx, int sy, int gx, int gy,
        CancellationToken cancellationToken)
    {
        await WaitForQueueSlotAsync(cancellationToken).ConfigureAwait(false);
        var node = TryEnqueueWithSlot(sx, sy, gx, gy, pooledResult: true, cancellationToken)
            ?? throw new ObjectDisposedException(nameof(PathQueryPool));
        return await new ValueTask<PooledPathQueryResult>(node, node.Token).ConfigureAwait(false);
    }

    private async Task WaitForQueueSlotAsync(CancellationToken cancellationToken)
    {
        if (cancellationToken.CanBeCanceled)
        {
            using var linked = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken, _disposeCts.Token);
            try
            {
                await _queueSlots.WaitAsync(linked.Token).ConfigureAwait(false);
            }
            catch (OperationCanceledException) when (!cancellationToken.IsCancellationRequested)
            {
                throw new ObjectDisposedException(nameof(PathQueryPool));
            }
        }
        else
        {
            try
            {
                await _queueSlots.WaitAsync(_disposeCts.Token).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                throw new ObjectDisposedException(nameof(PathQueryPool));
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int SelectShard(int gx, int gy)
    {
        if (_workerCount == 1) return 0;
        if (!_useGoalAffinity)
            return (int)((uint)Interlocked.Increment(ref _rrCounter) % (uint)_workerCount);

        int goalCell = gy * _engine.W + gx;
        // 1. Dynamic sticky match: route to a worker already warmed for this exact goal
        //    (avoiding static hash collisions when multiple active goals map to the same modulo).
        int bestExisting = -1, bestExistingLoad = int.MaxValue;
        int bestIdle = -1, bestLeast = 0, bestLeastLoad = int.MaxValue;
        for (int w = 0; w < _workerCount; w++)
        {
            int load = Volatile.Read(ref _queueCounts[w]);
            if (Volatile.Read(ref _workerGoal[w]) == goalCell && load < bestExistingLoad)
            {
                bestExisting = w;
                bestExistingLoad = load;
            }
            if (load == 0 && Volatile.Read(ref _workerSleeping[w]) == 1 && bestIdle < 0)
                bestIdle = w;
            if (load < bestLeastLoad)
            {
                bestLeastLoad = load;
                bestLeast = w;
            }
        }
        // Always route to the already-assigned worker; idle workers help via work-stealing
        // without hijacking another active goal's slot during burst submission.
        if (bestExisting >= 0)
            return bestExisting;

        // 2. Claim an idle (or least-loaded) worker for this new goal.
        int target = bestIdle >= 0 ? bestIdle : bestLeast;
        Volatile.Write(ref _workerGoal[target], goalCell);
        return target;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void WakeWorker(int shard)
    {
        if (Interlocked.Exchange(ref _workerSleeping[shard], 0) == 1)
        {
            _workerWake[shard].Release();
            return;
        }
        // Preferred worker is busy; if backlog builds up, wake an idle helper so it can steal.
        if (_workerCount > 1 && Volatile.Read(ref _queueCounts[shard]) >= 2)
        {
            for (int i = 1; i < _workerCount; i++)
            {
                int other = (shard + i) % _workerCount;
                if (Interlocked.Exchange(ref _workerSleeping[other], 0) == 1)
                {
                    _workerWake[other].Release();
                    return;
                }
            }
        }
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
        _mapGate.EnterWrite();
        try { operation(_engine); }
        finally { _mapGate.ExitWrite(); }
    }

    /// <summary>Closes submission and waits for accepted requests and workers to finish.</summary>
    public ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) == 0)
        {
            // Wait for any concurrent fast-path TryEnqueueWithSlot to finish pushing into _queues.
            var spinner = default(SpinWait);
            while (Volatile.Read(ref _pendingSubmissions) > 0) spinner.SpinOnce();
            Volatile.Write(ref _workersShutdown, 1);
            _disposeCts.Cancel();
        }
        return new ValueTask(_workers);
    }

    private bool TryDequeueWork(int workerId, bool shuttingDown, out RequestNode? node, out bool stolen)
    {
        if (_queues[workerId].TryDequeue(out node))
        {
            Interlocked.Decrement(ref _queueCounts[workerId]);
            stolen = false;
            return true;
        }
        if (_workerCount > 1)
        {
            for (int offset = 1; offset < _workerCount; offset++)
            {
                int other = (workerId + offset) % _workerCount;
                int pending = Volatile.Read(ref _queueCounts[other]);
                if (pending == 0) continue;
                // Steal when shutting down, when backlog >= 2, or when the affine owner is busy.
                if (shuttingDown || pending >= 2 || Volatile.Read(ref _workerSleeping[other]) == 0)
                {
                    if (_queues[other].TryDequeue(out node))
                    {
                        Interlocked.Decrement(ref _queueCounts[other]);
                        stolen = true;
                        return true;
                    }
                }
            }
        }
        node = null;
        stolen = false;
        return false;
    }

    private bool HasSleepingWorker(int exceptWorkerId)
    {
        for (int w = 0; w < _workerCount; w++)
            if (w != exceptWorkerId && Volatile.Read(ref _workerSleeping[w]) != 0)
                return true;
        return false;
    }

    private async Task WorkAsync(int workerId)
    {
        int gateSlot = _mapGate.AllocateSlot();
        QueryContext2Level? context = null;
        var path = new List<int>();
        var ownQueue = _queues[workerId];
        var wake = _workerWake[workerId];
        var localBuffer = _useGoalAffinity ? new List<RequestNode>(16) : null;
        int lastGoalCell = -1;
        int mapW = _engine.W;

        while (true)
        {
            bool shuttingDown = Volatile.Read(ref _workersShutdown) != 0;
            RequestNode? request = null;
            bool stolen = false;

            if (localBuffer != null)
            {
                // Drain affine requests into localBuffer when other workers are busy so same-goal
                // requests execute consecutively even when #goals > #workers. When another worker
                // is sleeping, pull at most 1 item so excess backlog remains stealable in ownQueue.
                int cap = _workerCount > 1 && HasSleepingWorker(workerId) ? 1 : 16;
                while (localBuffer.Count < cap && ownQueue.TryDequeue(out var pulled))
                    localBuffer.Add(pulled);
                if (localBuffer.Count > 0)
                {
                    int pick = 0;
                    if (lastGoalCell >= 0)
                    {
                        for (int i = 0; i < localBuffer.Count; i++)
                        {
                            var cand = localBuffer[i];
                            if (cand.Gy * mapW + cand.Gx == lastGoalCell) { pick = i; break; }
                        }
                    }
                    request = localBuffer[pick];
                    int last = localBuffer.Count - 1;
                    localBuffer[pick] = localBuffer[last];
                    localBuffer.RemoveAt(last);
                    Interlocked.Decrement(ref _queueCounts[workerId]);
                }
            }

            if (request is null && !TryDequeueWork(workerId, shuttingDown, out request, out stolen))
            {
                if (shuttingDown)
                {
                    // Final drain check after shutdown fence.
                    if (!TryDequeueWork(workerId, shuttingDown: true, out request, out stolen))
                        break;
                }
                else
                {
                    Interlocked.Exchange(ref _workerSleeping[workerId], 1);
                    if (!ownQueue.IsEmpty || Volatile.Read(ref _workersShutdown) != 0)
                    {
                        Interlocked.Exchange(ref _workerSleeping[workerId], 0);
                        continue;
                    }
                    try
                    {
                        await wake.WaitAsync(_disposeCts.Token).ConfigureAwait(false);
                    }
                    catch (OperationCanceledException)
                    {
                    }
                    Interlocked.Exchange(ref _workerSleeping[workerId], 0);
                    continue;
                }
            }

            _queueSlots.Release();
            try
            {
                if (request!.IsCompleted) continue;
                int goalCell = request.Gy * mapW + request.Gx;
                lastGoalCell = goalCell;
                if (!stolen) Volatile.Write(ref _workerGoal[workerId], goalCell);
                bool found;
                _mapGate.EnterRead(gateSlot);
                try
                {
                    if (request.IsCompleted) continue;
                    if (context is null)
                    {
                        context = _engine.CreateContext();
                        context.LowerBoundMinimumDistance = Options.LowerBoundMinimumDistance;
                        if (Options.UseLowerBoundHeuristic is bool enabled)
                            context.UseLowerBoundHeuristic = enabled;
                    }
                    found = context.TryFindPath(request.Sx, request.Sy, request.Gx, request.Gy, path);
                }
                finally
                {
                    _mapGate.ExitRead(gateSlot);
                }

                if (!request.IsCompleted)
                {
                    PooledPathQueryResult result;
                    if (!found)
                    {
                        result = default;
                    }
                    else if (request.PooledResult)
                    {
                        int count = path.Count;
                        int[] rented = ArrayPool<int>.Shared.Rent(count);
                        CollectionsMarshal.AsSpan(path).CopyTo(rented);
                        result = new PooledPathQueryResult(true, rented, count);
                    }
                    else
                    {
                        int[] owned = path.ToArray();
                        result = new PooledPathQueryResult(true, owned, owned.Length);
                    }

                    if (!request.TrySetResult(result) && request.PooledResult)
                        result.Dispose();
                }
            }
            catch (Exception exception)
            {
                request!.TrySetException(exception);
            }
            finally
            {
                request!.ReleaseOwner();
            }
        }
    }

    private RequestNode RentNode(int sx, int sy, int gx, int gy, bool pooledResult, CancellationToken cancellationToken)
    {
        if (_nodePool.TryPop(out var node))
            Interlocked.Decrement(ref _nodePoolCount);
        else
            node = new RequestNode(this);
        node.Initialize(sx, sy, gx, gy, pooledResult, cancellationToken);
        return node;
    }

    private void ReturnNode(RequestNode node)
    {
        if (Interlocked.Increment(ref _nodePoolCount) <= _nodePoolCap)
            _nodePool.Push(node);
        else
            Interlocked.Decrement(ref _nodePoolCount);
    }

    private sealed class RequestNode : IValueTaskSource<PathQueryResult>, IValueTaskSource<PooledPathQueryResult>
    {
        private readonly PathQueryPool _pool;
        private ManualResetValueTaskSourceCore<PooledPathQueryResult> _core;
        private CancellationTokenRegistration _registration;
        private int _completed;
        private int _owners;

        internal int Sx, Sy, Gx, Gy;
        internal bool PooledResult;
        internal short Token => _core.Version;
        internal bool IsCompleted => Volatile.Read(ref _completed) != 0;

        internal RequestNode(PathQueryPool pool)
        {
            _pool = pool;
            _core.RunContinuationsAsynchronously = true;
        }

        internal void Initialize(int sx, int sy, int gx, int gy, bool pooledResult, CancellationToken cancellationToken)
        {
            Sx = sx; Sy = sy; Gx = gx; Gy = gy;
            PooledResult = pooledResult;
            Volatile.Write(ref _completed, 0);
            Volatile.Write(ref _owners, 2);
            _registration = cancellationToken.CanBeCanceled
                ? cancellationToken.UnsafeRegister(static (state, token) => ((RequestNode)state!).TryCancel(token), this)
                : default;
        }

        internal bool TrySetResult(PooledPathQueryResult result)
        {
            if (Interlocked.Exchange(ref _completed, 1) != 0) return false;
            _core.SetResult(result);
            return true;
        }

        internal void TrySetException(Exception exception)
        {
            if (Interlocked.Exchange(ref _completed, 1) == 0)
                _core.SetException(exception);
        }

        private void TryCancel(CancellationToken token)
        {
            if (Interlocked.Exchange(ref _completed, 1) == 0)
                _core.SetException(new OperationCanceledException(token));
        }

        internal void ReleaseOwner()
        {
            if (Interlocked.Decrement(ref _owners) == 0)
            {
                _registration.Dispose();
                _registration = default;
                _core.Reset();
                _pool.ReturnNode(this);
            }
        }

        PathQueryResult IValueTaskSource<PathQueryResult>.GetResult(short token)
        {
            try
            {
                var result = _core.GetResult(token);
                return result.Found ? new PathQueryResult(true, result.Path) : default;
            }
            finally
            {
                ReleaseOwner();
            }
        }

        PooledPathQueryResult IValueTaskSource<PooledPathQueryResult>.GetResult(short token)
        {
            try
            {
                return _core.GetResult(token);
            }
            finally
            {
                ReleaseOwner();
            }
        }

        ValueTaskSourceStatus IValueTaskSource<PathQueryResult>.GetStatus(short token) => _core.GetStatus(token);
        ValueTaskSourceStatus IValueTaskSource<PooledPathQueryResult>.GetStatus(short token) => _core.GetStatus(token);

        void IValueTaskSource<PathQueryResult>.OnCompleted(Action<object?> continuation, object? state, short token, ValueTaskSourceOnCompletedFlags flags) =>
            _core.OnCompleted(continuation, state, token, flags);

        void IValueTaskSource<PooledPathQueryResult>.OnCompleted(Action<object?> continuation, object? state, short token, ValueTaskSourceOnCompletedFlags flags) =>
            _core.OnCompleted(continuation, state, token, flags);
    }
}

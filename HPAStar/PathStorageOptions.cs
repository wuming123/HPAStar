namespace HPAStar;

/// <summary>Immutable storage settings. Rebuild in a new engine to change them.</summary>
public sealed class PathStorageOptions
{
    internal static readonly PathStorageOptions Default = new();
    public long L2SpareBudgetBytes { get; }

    public PathStorageOptions(long l2SpareBudgetBytes = 64L << 20)
    {
        if (l2SpareBudgetBytes < 0) throw new ArgumentOutOfRangeException(nameof(l2SpareBudgetBytes));
        L2SpareBudgetBytes = l2SpareBudgetBytes;
    }
}

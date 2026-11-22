namespace HPAStar;

/// <summary>Immutable entrance-cover settings captured by an engine.</summary>
public sealed class EntranceCoverOptions
{
    public int Radius { get; }
    public int AbsoluteTolerance { get; }
    public int RelativeTolerancePercent { get; }

    public EntranceCoverOptions(int radius = 2, int absoluteTolerance = 4, int relativeTolerancePercent = 50)
    {
        if (radius < 1 || radius > 31) throw new ArgumentOutOfRangeException(nameof(radius));
        if (absoluteTolerance < 0 || absoluteTolerance > 1024) throw new ArgumentOutOfRangeException(nameof(absoluteTolerance));
        if (relativeTolerancePercent < 0 || relativeTolerancePercent > 100) throw new ArgumentOutOfRangeException(nameof(relativeTolerancePercent));
        Radius = radius;
        AbsoluteTolerance = absoluteTolerance;
        RelativeTolerancePercent = relativeTolerancePercent;
    }

    internal int Budget(int cost) => Math.Max(AbsoluteTolerance, cost * RelativeTolerancePercent / 100);
}

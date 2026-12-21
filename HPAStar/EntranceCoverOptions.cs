namespace HPAStar;

/// <summary>Immutable entrance-cover settings captured by an engine.</summary>
public sealed class EntranceCoverOptions
{
    public static EntranceCoverOptions SparseL2 { get; } = new(
        radius: 2, absoluteTolerance: 4, relativeTolerancePercent: 50,
        l2Spacing: 4, l2Radius: 4, l2AbsoluteTolerance: 8, l2RelativeTolerancePercent: 75);

    public int Radius { get; }
    public int AbsoluteTolerance { get; }
    public int RelativeTolerancePercent { get; }
    public int L2Spacing { get; }
    public int L2Radius { get; }
    public int L2AbsoluteTolerance { get; }
    public int L2RelativeTolerancePercent { get; }
    internal bool HasL2Thinning => L2Spacing > 0 || L2Radius > 0;

    public EntranceCoverOptions(int radius = 2, int absoluteTolerance = 4, int relativeTolerancePercent = 50,
        int l2Spacing = 0, int l2Radius = 0, int l2AbsoluteTolerance = 0, int l2RelativeTolerancePercent = 0)
    {
        if (radius < 1 || radius > 31) throw new ArgumentOutOfRangeException(nameof(radius));
        if (absoluteTolerance < 0 || absoluteTolerance > 1024) throw new ArgumentOutOfRangeException(nameof(absoluteTolerance));
        if (relativeTolerancePercent < 0 || relativeTolerancePercent > 100) throw new ArgumentOutOfRangeException(nameof(relativeTolerancePercent));
        if (l2Spacing < 0) throw new ArgumentOutOfRangeException(nameof(l2Spacing));
        if (l2Radius < 0 || l2Radius > 31) throw new ArgumentOutOfRangeException(nameof(l2Radius));
        if (l2AbsoluteTolerance < 0 || l2AbsoluteTolerance > 1024) throw new ArgumentOutOfRangeException(nameof(l2AbsoluteTolerance));
        if (l2RelativeTolerancePercent < 0 || l2RelativeTolerancePercent > 100) throw new ArgumentOutOfRangeException(nameof(l2RelativeTolerancePercent));
        Radius = radius;
        AbsoluteTolerance = absoluteTolerance;
        RelativeTolerancePercent = relativeTolerancePercent;
        L2Spacing = l2Spacing;
        L2Radius = l2Radius;
        L2AbsoluteTolerance = l2AbsoluteTolerance;
        L2RelativeTolerancePercent = l2RelativeTolerancePercent;
    }

    internal int Budget(int cost) => Math.Max(AbsoluteTolerance, cost * RelativeTolerancePercent / 100);
    internal int L2Budget(int cost) => Math.Max(L2AbsoluteTolerance, cost * L2RelativeTolerancePercent / 100);
}

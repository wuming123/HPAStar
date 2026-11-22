namespace HPAStar;

internal sealed class InsDataL2
{
    public int Cid, ECount;
    public readonly int[] EIdx = new int[L2SuperClusterTable.MaxK];
    public readonly int[] Ed = new int[L2SuperClusterTable.MaxK];
    public readonly int[] BestL1Ent = new int[L2SuperClusterTable.MaxK];
}

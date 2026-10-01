namespace HPAStar;

public enum Side : byte {
    Top = 0,
    Right = 1,
    Bottom = 2,
    Left = 3
}

public enum Dir : byte {
    Up = 0,
    Right = 1,
    Down = 2,
    Left = 3
}

/// <summary>
/// 查询三态：Found=找到路径；Unreachable=不可达已被抽象图连通性证明（零搜索直接返回）；
/// Uncertain=理论上不发生（抽象搜索在连通性确认后仍未收敛），回退扁平引擎兜住完备性下限。
/// </summary>
public enum PathResult : byte {
    Found = 0,
    Unreachable = 1,
    Uncertain = 2
}

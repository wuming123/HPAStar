using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace HPAStar;

public sealed partial class QueryContext2Level
{
    /// <summary>
    /// 步差改变时记录拐点，供后续平滑和全路径展开。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PushPathCell(int cell)
    {
        if (_turnCount == 0)
        {
            EmitTurnCell(cell);
            _turnLastCell = cell;
            _turnHasDelta = false;
            _turnSegSteps = 0;
        }
        else if (cell != _turnLastCell)
        {
            int delta = cell - _turnLastCell;
            if (!_turnHasDelta)
            {
                _turnHasDelta = true;
                _turnLastDelta = delta;
                _turnSegSteps = 1;
            }
            else if (delta != _turnLastDelta)
            {
                EmitTurnCell(_turnLastCell);
                _turnLastDelta = delta;
                _turnSegSteps = 1;
            }
            else
            {
                _turnSegSteps++;
            }
            _turnCumCost += _walk[cell];
            _turnLastCell = cell;
        }

        if (KeepRawForTest) PushRawCell(cell);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void EmitTurnCell(int cell)
    {
        if (_turnCount >= _turnBuf.Length)
        {
            int newLen = Math.Max(4096, _turnBuf.Length * 2);
            Array.Resize(ref _turnBuf, newLen);
            Array.Resize(ref _turnSeg, newLen);
            Array.Resize(ref _turnCost, newLen);
        }
        if (_turnCount > 0) _turnSeg[_turnCount - 1] = _turnSegSteps;
        _turnBuf[_turnCount] = cell;
        _turnSeg[_turnCount] = 0;
        _turnCost[_turnCount] = _turnCumCost;
        _turnCount++;
    }

    private void ResetTurns()
    {
        _turnCount = 0;
        _turnHasDelta = false;
        _turnSegSteps = 0;
        _turnLastDelta = 0;
        _turnCumCost = 0;
        if (KeepRawForTest) _rawPathLen = 0;
    }

    private void FinishTurns()
    {
        if (_turnCount == 0) return;
        if (_turnLastCell != _turnBuf[_turnCount - 1])
            EmitTurnCell(_turnLastCell);
    }

    private int TotalRawLen()
    {
        if (_turnCount == 0) return 0;
        int len = 1;
        for (int k = 0; k < _turnCount - 1; k++) len += _turnSeg[k];
        return len;
    }

    private void PushRawCell(int cell)
    {
        if (_rawPathLen > 0 && _rawPathBuffer[_rawPathLen - 1] == cell) return;
        if (_rawPathLen >= _rawPathBuffer.Length)
            Array.Resize(ref _rawPathBuffer, Math.Max(4096, _rawPathBuffer.Length * 2));
        _rawPathBuffer[_rawPathLen++] = cell;
    }

    /// <summary>核对拐点展开的路径，以及与参考实现平滑后的结果。</summary>
    private void VerifyTurnFusion(int sx, int sy, int gx, int gy, List<int> result)
    {
        // 展开的路径应当逐格等于记录的原路径。
        int rawLen = TotalRawLen();
        var rebuilt = new List<int>(rawLen + 1);
        PathSmoother.RebuildPath(W, _turnBuf.AsSpan(0, _turnCount), _turnSeg.AsSpan(0, _turnCount), rawLen, rebuilt);
        bool reconstructOk = rebuilt.Count == _rawPathLen;
        if (reconstructOk)
        {
            for (int i = 0; i < rebuilt.Count; i++)
            {
                if (rebuilt[i] != _rawPathBuffer[i])
                {
                    reconstructOk = false;
                    break;
                }
            }
        }
        if (!reconstructOk)
        {
            int at = -1;
            for (int i = 0; i < Math.Min(rebuilt.Count, _rawPathLen); i++)
                if (rebuilt[i] != _rawPathBuffer[i]) { at = i; break; }
            var sb = new System.Text.StringBuilder();
            sb.Append($"turn-reconstruct mismatch ({sx},{sy})->({gx},{gy}): turns={_turnCount} rebuiltLen={rebuilt.Count} rawLen={_rawPathLen} firstDiffAt={at}\n");
            sb.Append("raw[0..14]=");
            for (int i = 0; i < Math.Min(14, _rawPathLen); i++) sb.Append(_rawPathBuffer[i]).Append(' ');
            sb.Append("\nrebuilt[0..14]=");
            for (int i = 0; i < Math.Min(14, rebuilt.Count); i++) sb.Append(rebuilt[i]).Append(' ');
            sb.Append("\nturns(cell,seg)=");
            for (int k = 0; k < Math.Min(_turnCount, 6); k++) sb.Append(_turnBuf[k]).Append('/').Append(_turnSeg[k]).Append(' ');
            throw new InvalidOperationException(sb.ToString());
        }

        // 参考平滑直接读取记录的原路径。
        var rawSpan = new ReadOnlySpan<int>(_rawPathBuffer, 0, _rawPathLen);
        var reference = new List<int>(Math.Max(4, _rawPathLen));
        if (SmoothPaths && _rawPathLen > 3)
            PathSmoother.SmoothSpan(_h, W, rawSpan, reference, _smoothTurns);
        else
        {
            CollectionsMarshal.SetCount(reference, _rawPathLen);
            rawSpan.CopyTo(CollectionsMarshal.AsSpan(reference));
        }

        var got = CollectionsMarshal.AsSpan(result);
        bool same = got.Length == reference.Count;
        int firstDiff = -1;
        if (same)
            for (int i = 0; i < got.Length; i++)
                if (got[i] != reference[i]) { same = false; firstDiff = i; break; }
        if (!same)
            throw new InvalidOperationException(
                $"turn-fusion mismatch ({sx},{sy})->({gx},{gy}): fused={got.Length} ref={reference.Count} firstDiffAt={firstDiff}");
    }

    // Diagnostic hook: after a successful nontrivial Core query, retain the actual
    // stitched route for cost checks independently of the smoothing postprocess.
    internal void CopyRawPathForTest(List<int> result) => PathSmoother.RebuildPath(
        W, _turnBuf.AsSpan(0, _turnCount), _turnSeg.AsSpan(0, _turnCount), TotalRawLen(), result);

    private void StitchL2Path(int absN2, int sx, int sy, int gx, int gy)
    {
        PushPathCell(sy * W + sx);
        for (int k = 1; k < absN2; k++)
        {
            int cur2 = _absPath2[k], prev2 = _absPath2[k - 1];
            if (cur2 == NC2 * 512 + 1)
            {
                int lastL2Idx = prev2 & 511;
                var sc = _h.L2Tables[_insG2.Cid];
                int c1G = _h.Cid1Of(gx, gy);
                int bestE = -1;
                for (int e = 0; e < _insG2.ECount; e++)
                {
                    if (_insG2.EIdx[e] == lastL2Idx)
                    {
                        bestE = _insG2.BestL1Ent[e];
                        break;
                    }
                }
                if (bestE >= 0)
                {
                    int totalL1 = sc.TotalL1Nodes;
                    int startC1X = sc.X0 >> 5, startC1Y = sc.Y0 >> 5;
                    int numC1X = ((sc.X1 - 1) >> 5) - startC1X + 1;
                    int c1X = c1G % _h.Ncx1, c1Y = c1G / _h.Ncx1;
                    int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
                    int targetFlat = sc.L1Offsets[localC1] + bestE;
                    int rootFlat = sc.L2EntToFlatL1[lastL2Idx];
                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length)
                    {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[lastL2Idx * totalL1 + currFlat];
                    }
                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = hopLen - 1; h > 0; h--)
                    {
                        int u = _hopChain[h], v = _hopChain[h - 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushPathCell(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }
                    AppendFlowPathReversed(_h.L1Tables[c1G], bestE, gx, gy);
                }
            }
            else if (prev2 == NC2 * 512)
            {
                int firstL2Idx = cur2 & 511;
                var sc = _h.L2Tables[_insS2.Cid];
                int c1S = _h.Cid1Of(sx, sy);
                int bestE = -1;
                for (int e = 0; e < _insS2.ECount; e++)
                {
                    if (_insS2.EIdx[e] == firstL2Idx)
                    {
                        bestE = _insS2.BestL1Ent[e];
                        break;
                    }
                }
                if (bestE >= 0)
                {
                    AppendFlowPath(_h.L1Tables[c1S], bestE, sx, sy);
                    int totalL1 = sc.TotalL1Nodes;
                    int startC1X = sc.X0 >> 5, startC1Y = sc.Y0 >> 5;
                    int numC1X = ((sc.X1 - 1) >> 5) - startC1X + 1;
                    int c1X = c1S % _h.Ncx1, c1Y = c1S / _h.Ncx1;
                    int localC1 = (c1Y - startC1Y) * numC1X + (c1X - startC1X);
                    int targetFlat = sc.L1Offsets[localC1] + bestE;
                    int rootFlat = sc.L2EntToFlatL1[firstL2Idx];
                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length)
                    {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[firstL2Idx * totalL1 + currFlat];
                    }
                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = 0; h < hopLen - 1; h++)
                    {
                        int u = _hopChain[h], v = _hopChain[h + 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushPathCell(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }
                }
            }
            else
            {
                int c2A = prev2 >> 9, i2A = prev2 & 511;
                int c2B = cur2 >> 9, i2B = cur2 & 511;
                if (c2A == c2B)
                {
                    var sc = _h.L2Tables[c2A];
                    int totalL1 = sc.TotalL1Nodes;
                    int targetFlat = sc.L2EntToFlatL1[i2B];
                    int rootFlat = sc.L2EntToFlatL1[i2A];
                    int hopLen = 0;
                    int currFlat = targetFlat;
                    while (currFlat != rootFlat && currFlat >= 0 && hopLen < _hopChain.Length)
                    {
                        _hopChain[hopLen++] = sc.L1NodeToGlobal[currFlat];
                        currFlat = sc.L2ToL1Parent[i2A * totalL1 + currFlat];
                    }
                    _hopChain[hopLen++] = sc.L1NodeToGlobal[rootFlat];

                    for (int h = hopLen - 1; h > 0; h--)
                    {
                        int u = _hopChain[h], v = _hopChain[h - 1];
                        int uc = u >> 7, ui = u & 127;
                        int vc = v >> 7, vi = v & 127;
                        if (uc == vc)
                            AppendFlowPath(_h.L1Tables[uc], vi, _h.L1Tables[uc].Gx[ui], _h.L1Tables[uc].Gy[ui]);
                        else
                            PushPathCell(_h.L1Tables[vc].Gy[vi] * W + _h.L1Tables[vc].Gx[vi]);
                    }
                }
                else
                {
                    var scB = _h.L2Tables[c2B];
                    int c1B = scB.L1Cid[i2B], e1B = scB.L1EntIdx[i2B];
                    var t1B = _h.L1Tables[c1B];
                    PushPathCell(t1B.Gy[e1B] * W + t1B.Gx[e1B]);
                }
            }
        }
    }

    private void StitchL1Path(int absN1, int sx, int sy, int gx, int gy)
    {
        PushPathCell(sy * W + sx);
        for (int k = 1; k < absN1; k++)
        {
            int cur = _absPath1[k], prev = _absPath1[k - 1];
            if (cur == 16 * L1ClusterTable.MaxK + 1)
            {
                int lastEntIdx = prev & 127;
                int c1 = _boundedCid[prev >> 7];
                var t = _h.L1Tables[c1];
                AppendFlowPathReversed(t, lastEntIdx, gx, gy);
            }
            else if (prev == 16 * L1ClusterTable.MaxK)
            {
                int firstEntIdx = cur & 127;
                int c1 = _boundedCid[cur >> 7];
                var t = _h.L1Tables[c1];
                AppendFlowPath(t, firstEntIdx, sx, sy);
            }
            else
            {
                int cA = _boundedCid[prev >> 7], iA = prev & 127;
                int cB = _boundedCid[cur >> 7], iB = cur & 127;
                if (cA == cB)
                {
                    var t = _h.L1Tables[cA];
                    AppendFlowPath(t, iB, t.Gx[iA], t.Gy[iA]);
                }
                else
                {
                    var t = _h.L1Tables[cB];
                    PushPathCell(t.Gy[iB] * W + t.Gx[iB]);
                }
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void AppendFlowPath(L1ClusterTable t, int targetEntIdx, int startGx, int startGy)
    {
        int bw = t.X1 - t.X0;
        int area = bw * (t.Y1 - t.Y0);
        int targetLocal = t.Ly[targetEntIdx] * bw + t.Lx[targetEntIdx];
        int currLocal = (startGy - t.Y0) * bw + (startGx - t.X0);
        int currGlobal = startGy * W + startGx;
        int eBase = targetEntIdx * area;
        byte[] field = t.NibbleFlowField;

        Span<int> dLocal = stackalloc int[4] { -bw, 1, bw, -1 };
        Span<int> dGlobal = stackalloc int[4] { -W, 1, W, -1 };

        int safety = 0;
        while (currLocal != targetLocal && safety++ < 4096)
        {
            int idx = eBase + currLocal;
            int val;
            if (t.IsOpenUniform)
            {
                t.TryGetDirection(targetEntIdx, currLocal, area, out var direction);
                val = (int)direction + 1;
            }
            else val = (field[idx >> 1] >> ((idx & 1) << 2)) & 0x0F;
            if ((uint)(val - 1) >= 4u) break;
            int dir = val - 1;
            currLocal += dLocal[dir];
            currGlobal += dGlobal[dir];
            PushPathCell(currGlobal);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void AppendFlowPathReversed(L1ClusterTable t, int entIdx, int targetGx, int targetGy)
    {
        int bw = t.X1 - t.X0;
        int area = bw * (t.Y1 - t.Y0);
        int entLocal = t.Ly[entIdx] * bw + t.Lx[entIdx];
        int currLocal = (targetGy - t.Y0) * bw + (targetGx - t.X0);
        int currGlobal = targetGy * W + targetGx;
        int eBase = entIdx * area;
        byte[] field = t.NibbleFlowField;

        Span<int> dLocal = stackalloc int[4] { -bw, 1, bw, -1 };
        Span<int> dGlobal = stackalloc int[4] { -W, 1, W, -1 };

        int count = 0;
        _chain[count++] = currGlobal;
        int safety = 0;
        while (currLocal != entLocal && safety++ < 4096)
        {
            int idx = eBase + currLocal;
            int val;
            if (t.IsOpenUniform)
            {
                t.TryGetDirection(entIdx, currLocal, area, out var direction);
                val = (int)direction + 1;
            }
            else val = (field[idx >> 1] >> ((idx & 1) << 2)) & 0x0F;
            if ((uint)(val - 1) >= 4u) break;
            int dir = val - 1;
            currLocal += dLocal[dir];
            currGlobal += dGlobal[dir];
            _chain[count++] = currGlobal;
        }
        for (int i = count - 1; i >= 0; i--)
            PushPathCell(_chain[i]);
    }
}

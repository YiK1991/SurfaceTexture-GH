using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Rim chain fitting, projection and tangent-turn smoothing.</summary>
internal static class FeatureRefinerRimChains
{
    internal static int FitAndProjectRimChains(
        List<ulong> kindEdges,
        int[] kindDeg,
        int[] otherKindDeg,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<bool> placed,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double nativeTexelPitch,
        double documentTolerance,
        double[] vertSamples,
        int[] vTriOffsets,
        int[] vTriFlat,
        bool[] vEligible)
    {
        if (kindEdges.Count == 0)
        {
            return 0;
        }

        int vertCount = pos.Count;
        var adj = new Dictionary<int, List<int>>(kindEdges.Count);
        for (int i = 0; i < kindEdges.Count; i++)
        {
            ulong k = kindEdges[i];
            int u = (int)(k & 0xFFFFFFFF);
            int w = (int)(k >> 32);
            if (!adj.TryGetValue(u, out List<int>? listU))
            {
                listU = new List<int>(2);
                adj[u] = listU;
            }

            listU.Add(w);
            if (!adj.TryGetValue(w, out List<int>? listW))
            {
                listW = new List<int>(2);
                adj[w] = listW;
            }

            listW.Add(u);
        }

        bool IsChainInterior(int v) =>
            v < vertCount && vEligible[v] && kindDeg[v] == 2 && otherKindDeg[v] == 0;

        var visitedEdges = new HashSet<ulong>(kindEdges.Count, EdgeKeyComparer.Instance);
        var chains = new List<(List<int> Verts, bool IsClosed)>();

        // Trace open chains starting from non-interior endpoints / corners / boundaries.
        foreach (KeyValuePair<int, List<int>> kv in adj)
        {
            int start = kv.Key;
            if (IsChainInterior(start))
            {
                continue;
            }

            List<int> nbrs = kv.Value;
            for (int ni = 0; ni < nbrs.Count; ni++)
            {
                int firstNext = nbrs[ni];
                ulong startKey = FeatureRefinerMeshBuilder.CanonicalKey(start, firstNext);
                if (!visitedEdges.Add(startKey))
                {
                    continue;
                }

                var chain = new List<int> { start, firstNext };
                int prev = start;
                int cur = firstNext;
                while (IsChainInterior(cur))
                {
                    List<int> curNbrs = adj[cur];
                    int nxt = curNbrs[0] == prev ? curNbrs[1] : curNbrs[0];
                    ulong ek = FeatureRefinerMeshBuilder.CanonicalKey(cur, nxt);
                    if (!visitedEdges.Add(ek))
                    {
                        break;
                    }

                    chain.Add(nxt);
                    prev = cur;
                    cur = nxt;
                    if (cur == start)
                    {
                        break;
                    }
                }

                chains.Add((chain, chain.Count >= 4 && chain[0] == chain[^1]));
            }
        }

        // Trace any remaining closed loops composed entirely of interior chain vertices.
        foreach (KeyValuePair<int, List<int>> kv in adj)
        {
            int start = kv.Key;
            if (!IsChainInterior(start))
            {
                continue;
            }

            List<int> nbrs = kv.Value;
            for (int ni = 0; ni < nbrs.Count; ni++)
            {
                int firstNext = nbrs[ni];
                if (!visitedEdges.Add(FeatureRefinerMeshBuilder.CanonicalKey(start, firstNext)))
                {
                    continue;
                }

                var chain = new List<int> { start, firstNext };
                int prev = start;
                int cur = firstNext;
                while (IsChainInterior(cur))
                {
                    List<int> curNbrs = adj[cur];
                    int nxt = curNbrs[0] == prev ? curNbrs[1] : curNbrs[0];
                    if (nxt == start)
                    {
                        visitedEdges.Add(FeatureRefinerMeshBuilder.CanonicalKey(cur, nxt));
                        chain.Add(start);
                        break;
                    }

                    if (!visitedEdges.Add(FeatureRefinerMeshBuilder.CanonicalKey(cur, nxt)))
                    {
                        break;
                    }

                    chain.Add(nxt);
                    prev = cur;
                    cur = nxt;
                }

                chains.Add((chain, chain.Count >= 4 && chain[0] == chain[^1]));
            }
        }

        int moved = 0;
        double minMoveSq = documentTolerance * documentTolerance * 0.25;

        for (int ci = 0; ci < chains.Count; ci++)
        {
            (List<int> rawChain, bool isClosed) = chains[ci];
            int count = isClosed ? rawChain.Count - 1 : rawChain.Count;
            if (count < 3)
            {
                continue;
            }

            // Detect sharp macroscopic corners (> ~22 deg) using local 1-step and macro 3-step chords.
            var isCorner = new bool[count];
            if (!isClosed)
            {
                isCorner[0] = true;
                isCorner[count - 1] = true;
            }

            int macroK = count >= 9 ? 3 : 1;
            for (int i = 0; i < count; i++)
            {
                int v = rawChain[i];
                if (!IsChainInterior(v))
                {
                    isCorner[i] = true;
                    continue;
                }

                if (!isClosed && (i == 0 || i == count - 1))
                {
                    isCorner[i] = true;
                    continue;
                }

                int iPrev = isClosed ? (i - 1 + count) % count : i - 1;
                int iNext = isClosed ? (i + 1) % count : i + 1;
                int iMacroPrev = isClosed ? (i - macroK + count) % count : Math.Max(0, i - macroK);
                int iMacroNext = isClosed ? (i + macroK) % count : Math.Min(count - 1, i + macroK);

                Vector3d nRef = norm[v];
                if (ComputeTangentTurnCos(pos[rawChain[iPrev]], pos[v], pos[rawChain[iNext]], nRef, documentTolerance, out double cosLocal) &&
                    cosLocal < 0.927)
                {
                    isCorner[i] = true;
                    continue;
                }

                if (iMacroPrev != i && iMacroNext != i &&
                    ComputeTangentTurnCos(pos[rawChain[iMacroPrev]], pos[v], pos[rawChain[iMacroNext]], nRef, documentTolerance, out double cosMacro) &&
                    cosMacro < 0.927)
                {
                    isCorner[i] = true;
                }
            }

            // Lock sharp corners first with 2D Dual-Tangent QEF.
            for (int i = 0; i < count; i++)
            {
                if (!isCorner[i])
                {
                    continue;
                }

                int v = rawChain[i];
                if (!IsChainInterior(v))
                {
                    continue;
                }

                int vPrev = rawChain[isClosed ? (i - 1 + count) % count : i - 1];
                int vNext = rawChain[isClosed ? (i + 1) % count : i + 1];
                double sRef = 0.5 * (vertSamples[vPrev] + vertSamples[vNext]);
                if (Math.Abs(vertSamples[v] - sRef) > FeatureAwareAdaptiveRefiner.IsoTargetAdmissionBand)
                {
                    continue;
                }

                Vector3d nRef = norm[v];
                double segLen = Math.Min(pos[v].DistanceTo(pos[vPrev]), pos[v].DistanceTo(pos[vNext]));
                if (segLen <= documentTolerance)
                {
                    continue;
                }

                if (FeatureRefinerHalfEdgeQef.TryComputeCornerQefCandidate(pos[v], pos[vPrev], pos[vNext], nRef, sRef, segLen, documentTolerance, placement, processedField, out Point3d pCorner) &&
                    pCorner.DistanceToSquared(pos[v]) > minMoveSq &&
                    FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pCorner, nRef, out double sCorner) &&
                    Math.Abs(sCorner - sRef) <= FeatureAwareAdaptiveRefiner.IsoTargetAdmissionBand &&
                    FeatureRefinerStarCommit.TryCommitVertexMoveOnStar(v, pCorner, placement, processedField, sourceProbe, tris, pos, norm, uv, placed, vTriOffsets, vTriFlat, out double committedSample, sRef))
                {
                    vertSamples[v] = committedSample;
                    moved++;
                }
            }

            // Collect smooth segments between corners (or single closed loop when no corners exist).
            var cornerIndices = new List<int>();
            for (int i = 0; i < count; i++)
            {
                if (isCorner[i])
                {
                    cornerIndices.Add(i);
                }
            }

            if (cornerIndices.Count == 0 && isClosed)
            {
                var loop = new int[count];
                for (int i = 0; i < count; i++)
                {
                    loop[i] = rawChain[i];
                }

                moved += SmoothAndSnapChainSegment(
                    loop,
                    closedLoop: true,
                    tris,
                    pos,
                    norm,
                    uv,
                    placed,
                    sourceProbe,
                    placement,
                    processedField,
                    nativeTexelPitch,
                    documentTolerance,
                    minMoveSq,
                    vertSamples,
                    vTriOffsets,
                    vTriFlat,
                    IsChainInterior);
                continue;
            }

            int segPairs = isClosed ? cornerIndices.Count : Math.Max(0, cornerIndices.Count - 1);
            for (int sIdx = 0; sIdx < segPairs; sIdx++)
            {
                int a = cornerIndices[sIdx];
                int b = cornerIndices[(sIdx + 1) % cornerIndices.Count];
                var seg = new List<int>();
                int curIdx = a;
                seg.Add(rawChain[curIdx]);
                while (curIdx != b)
                {
                    curIdx = (curIdx + 1) % count;
                    seg.Add(rawChain[curIdx]);
                    if (seg.Count > count + 1)
                    {
                        break;
                    }
                }

                if (seg.Count >= 3)
                {
                    moved += SmoothAndSnapChainSegment(
                        seg.ToArray(),
                        closedLoop: false,
                        tris,
                        pos,
                        norm,
                        uv,
                        placed,
                        sourceProbe,
                        placement,
                        processedField,
                        nativeTexelPitch,
                        documentTolerance,
                        minMoveSq,
                        vertSamples,
                        vTriOffsets,
                        vTriFlat,
                        IsChainInterior);
                }
            }
        }

        return moved;
    }

    internal static bool ComputeTangentTurnCos(
        Point3d pPrev,
        Point3d pMid,
        Point3d pNext,
        Vector3d nRef,
        double documentTolerance,
        out double cosTurn)
    {
        cosTurn = 1.0;
        Vector3d eIn = pMid - pPrev;
        Vector3d eOut = pNext - pMid;
        eIn -= nRef * (eIn * nRef);
        eOut -= nRef * (eOut * nRef);
        double lenA = eIn.Length;
        double lenB = eOut.Length;
        if (lenA <= documentTolerance || lenB <= documentTolerance)
        {
            return false;
        }

        cosTurn = Math.Clamp(Vector3d.Multiply(eIn / lenA, eOut / lenB), -1.0, 1.0);
        return true;
    }

    internal static int SmoothAndSnapChainSegment(
        int[] segVerts,
        bool closedLoop,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<bool> placed,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double nativeTexelPitch,
        double documentTolerance,
        double minMoveSq,
        double[] vertSamples,
        int[] vTriOffsets,
        int[] vTriFlat,
        Func<int, bool> isInteriorEligible)
    {
        int n = segVerts.Length;
        if (n < 3)
        {
            return 0;
        }

        // Compute median plateau rim height across the segment so all rim vertices lock onto one uniform height.
        var sampleList = new List<double>(n);
        for (int i = 0; i < n; i++)
        {
            sampleList.Add(vertSamples[segVerts[i]]);
        }

        sampleList.Sort();
        double sTarget = sampleList[sampleList.Count / 2];

        var work = new Point3d[n];
        for (int i = 0; i < n; i++)
        {
            work[i] = pos[segVerts[i]];
        }

        bool isStraight = false;
        Point3d pStart = work[0];
        Point3d pEnd = work[n - 1];
        Vector3d chord = pEnd - pStart;
        double chordLen = chord.Length;

        if (!closedLoop && chordLen > Math.Max(documentTolerance * 10.0, 3.0 * nativeTexelPitch) && (norm[segVerts[0]] * norm[segVerts[n - 1]]) >= 0.999)
        {
            Vector3d chordDir = chord / chordLen;
            double maxChordDev = 0.0;
            for (int i = 1; i < n - 1; i++)
            {
                Vector3d rel = work[i] - pStart;
                double along = Vector3d.Multiply(rel, chordDir);
                Vector3d perp = rel - (chordDir * along);
                double dev = perp.Length;
                if (dev > maxChordDev)
                {
                    maxChordDev = dev;
                }
            }

            if (maxChordDev <= 1.5 * nativeTexelPitch)
            {
                isStraight = true;
                for (int i = 1; i < n - 1; i++)
                {
                    double t = Math.Clamp(Vector3d.Multiply(work[i] - pStart, chordDir) / chordLen, 0.02, 0.98);
                    Point3d pLine = pStart + (chord * t);
                    work[i] = (0.20 * work[i]) + (0.80 * pLine);
                }
            }
        }

        if (!isStraight)
        {
            // Zero-shrinkage Taubin curve fairing (10 alternating shrink/inflate sweeps).
            var nextWork = new Point3d[n];
            Array.Copy(work, nextWork, n);
            for (int pass = 0; pass < 10; pass++)
            {
                double weight = (pass & 1) == 0 ? 0.45 : -0.47;
                int startI = closedLoop ? 0 : 1;
                int endI = closedLoop ? n : n - 1;
                for (int i = startI; i < endI; i++)
                {
                    int v = segVerts[i];
                    if (!isInteriorEligible(v))
                    {
                        nextWork[i] = work[i];
                        continue;
                    }

                    int iPrev = (i - 1 + n) % n;
                    int iNext = (i + 1) % n;
                    Point3d avg = 0.5 * (work[iPrev] + work[iNext]);
                    Vector3d delta = (avg - work[i]) * weight;
                    Vector3d nRef = norm[v];
                    delta -= nRef * (delta * nRef);
                    nextWork[i] = work[i] + delta;
                }

                Array.Copy(nextWork, work, n);
            }
        }

        int committed = 0;
        int iFirst = closedLoop ? 0 : 1;
        int iLast = closedLoop ? n : n - 1;
        double maxNewtonOffset = Math.Max(documentTolerance * 4.0, 0.45 * nativeTexelPitch);

        for (int i = iFirst; i < iLast; i++)
        {
            int v = segVerts[i];
            if (!isInteriorEligible(v))
            {
                continue;
            }

            int iPrevSeg = (i - 1 + n) % n;
            int iNextSeg = (i + 1) % n;
            double localMinSeg = Math.Min(pos[v].DistanceTo(pos[segVerts[iPrevSeg]]), pos[v].DistanceTo(pos[segVerts[iNextSeg]]));
            double localMaxShift = Math.Min(maxNewtonOffset, Math.Max(documentTolerance * 2.0, 0.25 * localMinSeg));

            Point3d pCand = work[i];
            Vector3d nRef = norm[v];

            // Lock onto target iso-value sTarget along local tangent texture gradient (damped Newton projection).
            Vector3d seed = Math.Abs(nRef.X) < 0.9 ? Vector3d.XAxis : Vector3d.YAxis;
            Vector3d tU = Vector3d.CrossProduct(seed, nRef);
            if (FeatureRefinerStarCommit.TryUnitize(ref tU))
            {
                Vector3d tV = Vector3d.CrossProduct(nRef, tU);
                double hStep = Math.Max(documentTolerance * 2.0, 0.25 * nativeTexelPitch);
                for (int it = 0; it < 2; it++)
                {
                    if (!FeatureRefinerHalfEdgeQef.TrySampleTangentGradient(pCand, nRef, tU, tV, hStep, placement, processedField, out double sHere, out double nu, out double nv, out double gMag))
                    {
                        break;
                    }

                    double diff = sTarget - sHere;
                    if (Math.Abs(diff) <= 0.004 || Math.Abs(diff) > 0.16 || gMag <= 1e-4)
                    {
                        break;
                    }

                    double stepLen = Math.Clamp(diff / gMag, -localMaxShift, localMaxShift);
                    Vector3d shift = ((tU * nu) + (tV * nv)) * stepLen;
                    Point3d pTrial = pCand + shift;
                    if (pTrial.DistanceTo(work[i]) > localMaxShift * 1.5)
                    {
                        break;
                    }

                    pCand = pTrial;
                }
            }

            if (pCand.DistanceToSquared(pos[v]) <= minMoveSq)
            {
                continue;
            }

            if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pCand, nRef, out double sCand) ||
                Math.Abs(sCand - sTarget) > FeatureAwareAdaptiveRefiner.IsoTargetAdmissionBand)
            {
                continue;
            }

            if (FeatureRefinerStarCommit.TryCommitVertexMoveOnStar(v, pCand, placement, processedField, sourceProbe, tris, pos, norm, uv, placed, vTriOffsets, vTriFlat, out double committedSample, sTarget))
            {
                vertSamples[v] = committedSample;
                committed++;
            }
        }

        return committed;
    }
}

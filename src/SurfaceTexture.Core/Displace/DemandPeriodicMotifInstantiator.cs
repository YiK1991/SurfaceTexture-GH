using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Periodic motif instantiation, clipping and bounded coarse domain fallback.</summary>
internal static class DemandPeriodicMotifInstantiator
{
    internal static List<TextureDemandRegion> AnalyzeAndMergeSingleDomain(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double globalBaseAllow,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats,
        out int initialCellCount,
        out TimeSpan mergeDuration)
    {
        List<TextureDemandRegion> leaves = DemandRegionAnalyzer.AnalyzeRegionsProgressive(
            index, uMin, uMax, vMin, vMax, height, globalBaseAllow, options, scratch, ref stats);
        initialCellCount = leaves.Count;

        var mergeWatch = Stopwatch.StartNew();
        List<TextureDemandRegion> merged = leaves.Count <= 1
            ? leaves
            : DemandRegionMergerAndMesher.MergeCertifiedRegions(index, leaves, height, globalBaseAllow, options, scratch, ref stats);
        mergeWatch.Stop();
        mergeDuration = mergeWatch.Elapsed;
        return merged;
    }

    internal static DemandMeshResult BuildBoundedCoarseDomainMesh(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double globalBaseAllow,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DemandConstructionOptions options,
        int extraEvaluations = 0,
        double analysisElapsedMs = 0.0,
        double mergeElapsedMs = 0.0)
    {
        var watch = Stopwatch.StartNew();
        var stats = new TextureGeometryDemand.AnalysisStats { TextureSampleEvaluations = extraEvaluations };
        var scratch = new TextureGeometryDemand.HaloScanScratch();
        DemandMeshResult res = BuildBoundedCoarseDomainMesh(
            index, placement, neutral, height, globalBaseAllow,
            uMin, uMax, vMin, vMax, options, scratch, ref stats,
            analysisElapsedMs, mergeElapsedMs, 0.0);
        watch.Stop();
        return new(res.Regions, res.Vertices, res.Triangles, res.Metrics with { TotalElapsedMs = analysisElapsedMs + mergeElapsedMs + watch.Elapsed.TotalMilliseconds });
    }

    internal static DemandMeshResult BuildBoundedCoarseDomainMesh(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double globalBaseAllow,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats,
        double analysisElapsedMs,
        double mergeElapsedMs,
        double totalElapsedMs)
    {
        var buildWatch = Stopwatch.StartNew();
        long maxCells = Math.Max(1L, Math.Min(65536L, options.MaxOutputTriangles / 2L));
        double spanU = uMax - uMin;
        double spanV = vMax - vMin;
        double aspect = spanV > 1e-15 ? Math.Clamp(spanU / spanV, 1e-3, 1e3) : 1.0;
        int nx = (int)Math.Clamp(Math.Floor(Math.Sqrt(maxCells * aspect)), 1.0, maxCells);
        int ny = (int)Math.Clamp(maxCells / nx, 1L, maxCells);

        var vertices = new List<DemandMeshVertex>((nx + 1) * (ny + 1));
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        for (int iy = 0; iy <= ny; iy++)
        {
            double v = iy == ny ? vMax : vMin + (spanV * iy / ny);
            for (int ix = 0; ix <= nx; ix++)
            {
                double u = ix == nx ? uMax : uMin + (spanU * ix / nx);
                (double px, double py) = TextureGeometryMapping.TileToPhysical(placement, u, v);
                double pz = 0.0;
                if (height != 0.0)
                {
                    (double eu, double ev) = TextureGeometryMapping.PhysicalToTile(placement, px, py);
                    pz = height * (index.Field.SampleRepeatSmooth(eu, ev) - neutralShift);
                    stats.TextureSampleEvaluations++;
                }
                vertices.Add(new DemandMeshVertex(px, py, pz, u, v));
            }
        }

        double absHeight = Math.Abs(height);
        var regions = new List<TextureDemandRegion>(nx * ny);
        var triangles = new List<DemandMeshTriangle>(2 * nx * ny);
        int stride = nx + 1;

        for (int iy = 0; iy < ny; iy++)
        {
            double cv0 = iy == 0 ? vMin : vMin + (spanV * iy / ny);
            double cv1 = iy + 1 == ny ? vMax : vMin + (spanV * (iy + 1) / ny);
            for (int ix = 0; ix < nx; ix++)
            {
                double cu0 = ix == 0 ? uMin : uMin + (spanU * ix / nx);
                double cu1 = ix + 1 == nx ? uMax : uMin + (spanU * (ix + 1) / nx);

                int i00 = (iy * stride) + ix;
                int i10 = i00 + 1;
                int i01 = i00 + stride;
                int i11 = i01 + 1;
                triangles.Add(new DemandMeshTriangle(i00, i10, i11));
                triangles.Add(new DemandMeshTriangle(i00, i11, i01));

                double localAllow = DemandRegionAnalyzer.ComputeLocalEffectiveAllowance(index, cu0, cu1, cv0, cv1, absHeight, globalBaseAllow, options);
                if (DemandRegionAnalyzer.TryCertifyConstant(index, cu0, cu1, cv0, cv1, absHeight, localAllow, ref stats, out TextureDemandRegion cReg, out double rangeMm))
                {
                    regions.Add(cReg);
                }
                else if (DemandRegionAnalyzer.TryEvalAffineForSubdivision(
                    index, cu0, cu1, cv0, cv1, height, localAllow, scratch, ref stats,
                    out TextureDemandRegion aReg, out double obsMm, out double affBoundMm, out _, out _))
                {
                    regions.Add(aReg);
                }
                else
                {
                    double unresMm = Math.Max(1e-12, Math.Max(obsMm, Math.Min(affBoundMm, rangeMm)));
                    regions.Add(new TextureDemandRegion(cu0, cu1, cv0, cv1, TextureDemandKind.Uncertified, double.NaN, obsMm, unresMm));
                }
            }
        }

        buildWatch.Stop();
        double finalTotal = totalElapsedMs > 0.0 ? totalElapsedMs : analysisElapsedMs + mergeElapsedMs + buildWatch.Elapsed.TotalMilliseconds;
        return TextureGeometryDemand.CreateResult(
            regions,
            vertices,
            triangles,
            interiorCertifiedSites: 0,
            stats,
            analysisElapsedMs,
            mergeElapsedMs,
            buildWatch.Elapsed.TotalMilliseconds,
            finalTotal);
    }

    internal static void InstantiatePeriodicMotifAndClip(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        IReadOnlyList<TextureDemandRegion> canonicalRegions,
        IReadOnlyList<DemandMeshVertex> canonicalVertices,
        IReadOnlyList<DemandMeshTriangle> canonicalTriangles,
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        ref int evalCount)
    {
        long kuStart = (long)Math.Floor(uMin + 1e-12);
        long kuEnd = (long)Math.Ceiling(uMax - 1e-12) - 1L;
        long kvStart = (long)Math.Floor(vMin + 1e-12);
        long kvEnd = (long)Math.Ceiling(vMax - 1e-12) - 1L;
        long tileCount = Math.Max(1L, (kuEnd - kuStart + 1L) * (kvEnd - kvStart + 1L));

        const double bndEps = 1e-12;
        const double seamMatchTol = 1e-9;
        var leftSeam = new List<(int Idx, double V)>();
        var rightSeam = new List<(int Idx, double V)>();
        var bottomSeam = new List<(int Idx, double U)>();
        var topSeam = new List<(int Idx, double U)>();
        var seamKinds = new byte[canonicalVertices.Count]; // 0=Interior, 1=Corner, 2=VSeam(u=0/1), 3=USeam(v=0/1)
        var seamOffA = new int[canonicalVertices.Count];
        var seamOffB = new int[canonicalVertices.Count];
        var seamSlots = new int[canonicalVertices.Count];

        for (int i = 0; i < canonicalVertices.Count; i++)
        {
            DemandMeshVertex cv = canonicalVertices[i];
            bool onLeft = Math.Abs(cv.U) <= bndEps;
            bool onRight = Math.Abs(cv.U - 1.0) <= bndEps;
            bool onBottom = Math.Abs(cv.V) <= bndEps;
            bool onTop = Math.Abs(cv.V - 1.0) <= bndEps;

            if ((onLeft || onRight) && (onBottom || onTop))
            {
                seamKinds[i] = 1;
                seamOffA[i] = onRight ? 1 : 0;
                seamOffB[i] = onTop ? 1 : 0;
            }
            else if (onLeft) leftSeam.Add((i, cv.V));
            else if (onRight) rightSeam.Add((i, cv.V));
            else if (onBottom) bottomSeam.Add((i, cv.U));
            else if (onTop) topSeam.Add((i, cv.U));
            else seamSlots[i] = i;
        }

        leftSeam.Sort(static (x, y) => x.V.CompareTo(y.V));
        rightSeam.Sort(static (x, y) => x.V.CompareTo(y.V));
        bottomSeam.Sort(static (x, y) => x.U.CompareTo(y.U));
        topSeam.Sort(static (x, y) => x.U.CompareTo(y.U));

        var vSeamCoords = AssignMatchedSeamSlots(leftSeam, rightSeam, seamMatchTol, seamKinds, seamOffA, seamSlots, kind: 2, isUSeam: false);
        var uSeamCoords = AssignMatchedSeamSlots(bottomSeam, topSeam, seamMatchTol, seamKinds, seamOffB, seamSlots, kind: 3, isUSeam: true);

        int initVertCap = (int)Math.Min(1_048_576L, canonicalVertices.Count * Math.Min(16L, tileCount));
        int initTriCap = (int)Math.Min(2_097_152L, canonicalTriangles.Count * tileCount);
        int initRegCap = (int)Math.Min(1_048_576L, canonicalRegions.Count * tileCount);

        var outVerts = new List<DemandMeshVertex>(initVertCap);
        var outTris = new List<DemandMeshTriangle>(initTriCap);
        regions = new List<TextureDemandRegion>(initRegCap);

        double spanU = uMax - uMin;
        double spanV = vMax - vMin;
        double snapEpsU = Math.Min(1e-5 * spanU, 1e-11 * Math.Max(1.0, spanU));
        double snapEpsV = Math.Min(1e-5 * spanV, 1e-11 * Math.Max(1.0, spanV));
        double clearU = Math.Max(1e-12, 2.0 * snapEpsU);
        double clearV = Math.Max(1e-12, 2.0 * snapEpsV);
        bool hasLeftClip = kuStart < uMin - 1e-12;
        bool hasRightClip = (kuEnd + 1.0) > uMax + 1e-12;
        bool hasBottomClip = kvStart < vMin - 1e-12;
        bool hasTopClip = (kvEnd + 1.0) > vMax + 1e-12;

        bool IsInteriorTile(long ku, long kv)
        {
            bool uOk = (!hasLeftClip || ku >= uMin + clearU) && (!hasRightClip || (ku + 1.0) <= uMax - clearU);
            bool vOk = (!hasBottomClip || kv >= vMin + clearV) && (!hasTopClip || (kv + 1.0) <= vMax - clearV);
            return uOk && vOk;
        }

        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        int localEvalCount = evalCount;

        int AppendFinalVertex(double rawU, double rawV)
        {
            double pu = Math.Clamp(rawU, uMin, uMax);
            double pv = Math.Clamp(rawV, vMin, vMax);
            (double px, double py) = TextureGeometryMapping.TileToPhysical(placement, pu, pv);
            double pz = 0.0;
            if (height != 0.0)
            {
                (double eu, double ev) = TextureGeometryMapping.PhysicalToTile(placement, px, py);
                pz = height * (field.SampleRepeatSmooth(eu, ev) - neutralShift);
                localEvalCount++;
            }

            int idx = outVerts.Count;
            outVerts.Add(new DemandMeshVertex(px, py, pz, pu, pv));
            return idx;
        }

        (double U, double V) ResolveSeamUv(int ci, long ku, long kv)
        {
            byte kind = seamKinds[ci];
            double uCoord = kind switch
            {
                1 => seamOffA[ci] + ku,
                2 => seamOffA[ci] + ku,
                _ => uSeamCoords[seamSlots[ci]] + ku,
            };
            double vCoord = kind switch
            {
                1 => seamOffB[ci] + kv,
                2 => vSeamCoords[seamSlots[ci]] + kv,
                _ => seamOffB[ci] + kv,
            };
            return (uCoord, vCoord);
        }

        var seamFinalMap = new Dictionary<(byte Kind, long Ku, long Kv, int Slot), int>();
        var localVertIndices = new int[canonicalVertices.Count];
        bool hasBoundaryTiles = false;

        for (long kv = kvStart; kv <= kvEnd; kv++)
        {
            for (long ku = kuStart; ku <= kuEnd; ku++)
            {
                for (int rIdx = 0; rIdx < canonicalRegions.Count; rIdx++)
                {
                    TextureDemandRegion r = canonicalRegions[rIdx];
                    double cu0 = Math.Max(uMin, r.UMin + ku);
                    double cu1 = Math.Min(uMax, r.UMax + ku);
                    double cv0 = Math.Max(vMin, r.VMin + kv);
                    double cv1 = Math.Min(vMax, r.VMax + kv);
                    if (cu1 - cu0 > 1e-13 && cv1 - cv0 > 1e-13)
                    {
                        regions.Add(r with { UMin = cu0, UMax = cu1, VMin = cv0, VMax = cv1 });
                    }
                }

                if (!IsInteriorTile(ku, kv))
                {
                    hasBoundaryTiles = true;
                    continue;
                }

                for (int ci = 0; ci < canonicalVertices.Count; ci++)
                {
                    byte kind = seamKinds[ci];
                    if (kind == 0)
                    {
                        DemandMeshVertex cv = canonicalVertices[ci];
                        localVertIndices[ci] = AppendFinalVertex(cv.U + ku, cv.V + kv);
                        continue;
                    }

                    long skU = ku + seamOffA[ci];
                    long skV = kv + seamOffB[ci];
                    int slot = seamSlots[ci];
                    var key = (kind, skU, skV, slot);
                    if (!seamFinalMap.TryGetValue(key, out int sharedIdx))
                    {
                        (double uCoord, double vCoord) = ResolveSeamUv(ci, ku, kv);
                        sharedIdx = AppendFinalVertex(uCoord, vCoord);
                        seamFinalMap.Add(key, sharedIdx);
                    }

                    localVertIndices[ci] = sharedIdx;
                }

                for (int tIdx = 0; tIdx < canonicalTriangles.Count; tIdx++)
                {
                    DemandMeshTriangle tri = canonicalTriangles[tIdx];
                    int ia = localVertIndices[tri.A];
                    int ib = localVertIndices[tri.B];
                    int ic = localVertIndices[tri.C];
                    if (ia != ib && ib != ic && ic != ia)
                    {
                        outTris.Add(new DemandMeshTriangle(ia, ib, ic));
                    }
                }
            }
        }

        if (hasBoundaryTiles)
        {
            var boundaryCoords = new List<(double A, double B)>();
            var boundarySeedOutIdx = new List<int>();
            var boundaryTris = new List<DemandMeshTriangle>();
            var boundarySeamLocalMap = new Dictionary<(byte Kind, long Ku, long Kv, int Slot), int>();

            double cullMinU = uMin - clearU;
            double cullMaxU = uMax + clearU;
            double cullMinV = vMin - clearV;
            double cullMaxV = vMax + clearV;

            for (long kv = kvStart; kv <= kvEnd; kv++)
            {
                for (long ku = kuStart; ku <= kuEnd; ku++)
                {
                    if (IsInteriorTile(ku, kv))
                    {
                        continue;
                    }

                    Array.Fill(localVertIndices, -1);
                    double tileMinU = cullMinU - ku;
                    double tileMaxU = cullMaxU - ku;
                    double tileMinV = cullMinV - kv;
                    double tileMaxV = cullMaxV - kv;

                    int GetBoundaryVert(int ci)
                    {
                        int cached = localVertIndices[ci];
                        if (cached >= 0)
                        {
                            return cached;
                        }

                        byte kind = seamKinds[ci];
                        if (kind == 0)
                        {
                            DemandMeshVertex cv = canonicalVertices[ci];
                            int idx = boundaryCoords.Count;
                            boundaryCoords.Add((cv.U + ku, cv.V + kv));
                            boundarySeedOutIdx.Add(-1);
                            localVertIndices[ci] = idx;
                            return idx;
                        }

                        long skU = ku + seamOffA[ci];
                        long skV = kv + seamOffB[ci];
                        int slot = seamSlots[ci];
                        var key = (kind, skU, skV, slot);
                        if (!boundarySeamLocalMap.TryGetValue(key, out int sharedIdx))
                        {
                            (double uCoord, double vCoord) = ResolveSeamUv(ci, ku, kv);
                            int existingOut = seamFinalMap.TryGetValue(key, out int outIdx) ? outIdx : -1;
                            sharedIdx = boundaryCoords.Count;
                            boundaryCoords.Add((uCoord, vCoord));
                            boundarySeedOutIdx.Add(existingOut);
                            boundarySeamLocalMap.Add(key, sharedIdx);
                        }

                        localVertIndices[ci] = sharedIdx;
                        return sharedIdx;
                    }

                    for (int tIdx = 0; tIdx < canonicalTriangles.Count; tIdx++)
                    {
                        DemandMeshTriangle tri = canonicalTriangles[tIdx];
                        DemandMeshVertex va = canonicalVertices[tri.A];
                        DemandMeshVertex vb = canonicalVertices[tri.B];
                        DemandMeshVertex vc = canonicalVertices[tri.C];

                        double triUMax = Math.Max(va.U, Math.Max(vb.U, vc.U));
                        if (triUMax < tileMinU) continue;
                        double triUMin = Math.Min(va.U, Math.Min(vb.U, vc.U));
                        if (triUMin > tileMaxU) continue;
                        double triVMax = Math.Max(va.V, Math.Max(vb.V, vc.V));
                        if (triVMax < tileMinV) continue;
                        double triVMin = Math.Min(va.V, Math.Min(vb.V, vc.V));
                        if (triVMin > tileMaxV) continue;

                        boundaryTris.Add(new DemandMeshTriangle(
                            GetBoundaryVert(tri.A),
                            GetBoundaryVert(tri.B),
                            GetBoundaryVert(tri.C)));
                    }
                }
            }

            if (boundaryTris.Count > 0)
            {
                DemandIndexedTriangleClipper.ClipIndexedTrianglesToRect(
                    field,
                    placement,
                    neutral,
                    height,
                    coordsArePhysical: false,
                    boundaryCoords,
                    sourceOriginalVertices: null,
                    boundaryTris,
                    uMin,
                    uMax,
                    vMin,
                    vMax,
                    out _,
                    out _,
                    ref localEvalCount,
                    appendToVertices: outVerts,
                    appendToTriangles: outTris,
                    seedOutVertexIndices: boundarySeedOutIdx);
            }
        }

        vertices = outVerts;
        triangles = outTris;
        evalCount = localEvalCount;
    }

    internal static List<double> AssignMatchedSeamSlots(
        List<(int Idx, double Coord)> minSeam,
        List<(int Idx, double Coord)> maxSeam,
        double tol,
        byte[] seamKinds,
        int[] seamOff,
        int[] seamSlots,
        byte kind,
        bool isUSeam)
    {
        var coords = new List<double>(minSeam.Count + maxSeam.Count);
        int i = 0;
        int j = 0;
        while (i < minSeam.Count && j < maxSeam.Count)
        {
            double cMin = minSeam[i].Coord;
            double cMax = maxSeam[j].Coord;
            if (Math.Abs(cMin - cMax) <= tol)
            {
                int slot = coords.Count;
                coords.Add(cMin);
                seamKinds[minSeam[i].Idx] = kind;
                seamOff[minSeam[i].Idx] = 0;
                seamSlots[minSeam[i].Idx] = slot;
                seamKinds[maxSeam[j].Idx] = kind;
                seamOff[maxSeam[j].Idx] = 1;
                seamSlots[maxSeam[j].Idx] = slot;
                i++;
                j++;
            }
            else if (cMin < cMax)
            {
                int slot = coords.Count;
                coords.Add(cMin);
                seamKinds[minSeam[i].Idx] = kind;
                seamOff[minSeam[i].Idx] = 0;
                seamSlots[minSeam[i].Idx] = slot;
                i++;
            }
            else
            {
                int slot = coords.Count;
                coords.Add(cMax);
                seamKinds[maxSeam[j].Idx] = kind;
                seamOff[maxSeam[j].Idx] = 1;
                seamSlots[maxSeam[j].Idx] = slot;
                j++;
            }
        }

        while (i < minSeam.Count)
        {
            int slot = coords.Count;
            coords.Add(minSeam[i].Coord);
            seamKinds[minSeam[i].Idx] = kind;
            seamOff[minSeam[i].Idx] = 0;
            seamSlots[minSeam[i].Idx] = slot;
            i++;
        }

        while (j < maxSeam.Count)
        {
            int slot = coords.Count;
            coords.Add(maxSeam[j].Coord);
            seamKinds[maxSeam[j].Idx] = kind;
            seamOff[maxSeam[j].Idx] = 1;
            seamSlots[maxSeam[j].Idx] = slot;
            j++;
        }

        _ = isUSeam;
        return coords;
    }
}

using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Clips demand meshes to physical box bounds and reverifies affected region certificates.</summary>
internal static class RegionPhysicalBoxClipper
{
    internal static void ClipToPhysicalBoxConforming(
        TextureField field, SpatialProjectionPlacement placement, TextureNeutral neutral, double height,
        double xMin, double xMax, double yMin, double yMax,
        IReadOnlyList<DemandMeshVertex> sourceVertices, IReadOnlyList<DemandMeshTriangle> sourceTriangles,
        out List<DemandMeshVertex> vertices, out List<DemandMeshTriangle> triangles,
        out List<bool> vertexClippedOrShifted, out List<int> clippedTriangleSourceIndices, ref int evalCount)
    {
        var sourceCoords = new (double X, double Y)[sourceVertices.Count];
        for (int i = 0; i < sourceVertices.Count; i++) sourceCoords[i] = (sourceVertices[i].X, sourceVertices[i].Y);
        var sourceTris = new (int A, int B, int C)[sourceTriangles.Count];
        for (int i = 0; i < sourceTriangles.Count; i++) { DemandMeshTriangle tri = sourceTriangles[i]; sourceTris[i] = (tri.A, tri.B, tri.C); }
        clippedTriangleSourceIndices = new List<int>(sourceTriangles.Count);

        if (!BoxClipper2D.ClipTrianglesToBox2D(sourceCoords, sourceTris, xMin, xMax, yMin, yMax,
                out List<(double X, double Y)> workingCoords, out List<int> workingToSingleUnmovedOrig,
                out List<(int A, int B, int C)> rawTriangles, clippedTriangleSourceIndices))
        {
            vertices = new List<DemandMeshVertex>(); triangles = new List<DemandMeshTriangle>(); vertexClippedOrShifted = new List<bool>();
            return;
        }

        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        var compactMap = new int[workingCoords.Count];
        Array.Fill(compactMap, -1);
        int initCap = Math.Min(workingCoords.Count, (rawTriangles.Count / 2) + 4);
        var outVerts = new List<DemandMeshVertex>(initCap);
        var outMod = new List<bool>(initCap);
        int localEvalCount = evalCount;

        int RemapVertex(int idx)
        {
            int mapped = compactMap[idx];
            if (mapped >= 0) return mapped;
            (double rawX, double rawY) = workingCoords[idx];
            double cx = Math.Clamp(rawX, xMin, xMax), cy = Math.Clamp(rawY, yMin, yMax);
            int unmovedOrig = workingToSingleUnmovedOrig[idx];
            bool geomUnmoved = unmovedOrig >= 0 && cx == rawX && cy == rawY;
            double pu, pv, pz;
            bool shifted;
            if (geomUnmoved && (placement.RotationRadians == 0.0 || height == 0.0))
            {
                DemandMeshVertex orig = sourceVertices[unmovedOrig];
                pu = orig.U; pv = orig.V; pz = orig.Z; shifted = false;
            }
            else
            {
                (pu, pv) = TextureGeometryMapping.PhysicalToTile(placement, cx, cy);
                pz = height != 0.0 ? height * (field.SampleRepeatSmooth(pu, pv) - neutralShift) : 0.0;
                if (height != 0.0) localEvalCount++;
                shifted = !geomUnmoved || Math.Abs(pz - sourceVertices[unmovedOrig].Z) > 1e-12;
            }
            mapped = outVerts.Count;
            compactMap[idx] = mapped;
            outVerts.Add(new DemandMeshVertex(cx, cy, pz, pu, pv));
            outMod.Add(shifted);
            return mapped;
        }

        var outTris = new List<DemandMeshTriangle>(rawTriangles.Count);
        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int ia, int ib, int ic) = rawTriangles[i];
            outTris.Add(new DemandMeshTriangle(RemapVertex(ia), RemapVertex(ib), RemapVertex(ic)));
        }
        evalCount = localEvalCount; vertices = outVerts; triangles = outTris; vertexClippedOrShifted = outMod;
    }

    internal static void ReverifyClippedBoxRegions(
        TextureField field, TextureNeutral neutral, double height, double globalBaseAllow, double? relFrac,
        IReadOnlyList<DemandMeshVertex> sourceVertices, IReadOnlyList<DemandMeshTriangle> sourceTriangles,
        IReadOnlyList<DemandMeshVertex> vertices, IReadOnlyList<DemandMeshTriangle> triangles,
        IReadOnlyList<bool> vertexMod, IReadOnlyList<int> triSourceIndices, List<TextureDemandRegion> regions,
        ref int evalCount, DemandFieldIndex? precomputedIndex)
    {
        double absHeight = Math.Abs(height), neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        // A flat field has no local feature scale: ComputeLocalEffectiveAllowance would return
        // globalBaseAllow for every region, so the index is neither needed nor built.
        var demandIndex = relFrac is not null && field.GlobalAmplitude != 0.0
            ? precomputedIndex ?? new DemandFieldIndex(field)
            : null;
        const int GridN = 32;
        double uLo = double.PositiveInfinity, uHi = double.NegativeInfinity, vLo = double.PositiveInfinity, vHi = double.NegativeInfinity;
        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            if (r.UMin < uLo) uLo = r.UMin;
            if (r.UMax > uHi) uHi = r.UMax;
            if (r.VMin < vLo) vLo = r.VMin;
            if (r.VMax > vHi) vHi = r.VMax;
        }
        double invU = uHi > uLo + 1e-15 ? GridN / (uHi - uLo) : 0.0, invV = vHi > vLo + 1e-15 ? GridN / (vHi - vLo) : 0.0;
        var buckets = new List<int>?[GridN * GridN];
        for (int ri = 0; ri < regions.Count; ri++)
        {
            TextureDemandRegion r = regions[ri];
            int bx0 = Math.Clamp((int)((r.UMin - uLo) * invU), 0, GridN - 1), bx1 = Math.Clamp((int)((r.UMax - uLo) * invU), 0, GridN - 1);
            int by0 = Math.Clamp((int)((r.VMin - vLo) * invV), 0, GridN - 1), by1 = Math.Clamp((int)((r.VMax - vLo) * invV), 0, GridN - 1);
            for (int by = by0; by <= by1; by++)
                for (int bx = bx0; bx <= bx1; bx++)
                    (buckets[(by * GridN) + bx] ??= new List<int>(4)).Add(ri);
        }

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            DemandMeshTriangle tri = triangles[ti];
            if (!vertexMod[tri.A] && !vertexMod[tri.B] && !vertexMod[tri.C]) continue;
            DemandMeshVertex va = vertices[tri.A], vb = vertices[tri.B], vc = vertices[tri.C];
            double cu = (va.U + vb.U + vc.U) / 3.0, cv = (va.V + vb.V + vc.V) / 3.0;
            int owner = -1;
            List<int>? cand = buckets[(Math.Clamp((int)((cv - vLo) * invV), 0, GridN - 1) * GridN) + Math.Clamp((int)((cu - uLo) * invU), 0, GridN - 1)];
            if (cand is not null)
                for (int k = 0; k < cand.Count; k++)
                {
                    TextureDemandRegion r = regions[cand[k]];
                    if (cu >= r.UMin - 1e-9 && cu <= r.UMax + 1e-9 && cv >= r.VMin - 1e-9 && cv <= r.VMax + 1e-9) { owner = cand[k]; break; }
                }
            if (owner < 0)
            {
                double bestDist = double.PositiveInfinity;
                for (int ri = 0; ri < regions.Count; ri++)
                {
                    TextureDemandRegion r = regions[ri];
                    double du = cu < r.UMin ? r.UMin - cu : (cu > r.UMax ? cu - r.UMax : 0.0);
                    double dv = cv < r.VMin ? r.VMin - cv : (cv > r.VMax ? cv - r.VMax : 0.0);
                    double d2 = (du * du) + (dv * dv);
                    if (d2 < bestDist) { bestDist = d2; owner = ri; if (d2 == 0.0) break; }
                }
            }
            if (owner < 0) continue;

            DemandMeshTriangle srcTri = sourceTriangles[triSourceIndices[ti]];
            DemandMeshVertex sa = sourceVertices[srcTri.A], sb = sourceVertices[srcTri.B], sc = sourceVertices[srcTri.C];
            double srcUMin = Math.Min(sa.U, Math.Min(sb.U, sc.U)), srcUMax = Math.Max(sa.U, Math.Max(sb.U, sc.U));
            double srcVMin = Math.Min(sa.V, Math.Min(sb.V, sc.V)), srcVMax = Math.Max(sa.V, Math.Max(sb.V, sc.V));
            double ownerAllow = demandIndex is not null
                ? demandIndex.ComputeLocalEffectiveAllowance(srcUMin, srcUMax, srcVMin, srcVMax, absHeight, globalBaseAllow, relFrac)
                : globalBaseAllow;
            double triObs = Exact1DStripBuilder.MeasureTriangleBarycentricErrorMm(field, height, neutralShift, vertices, tri, ref evalCount);
            double triCert = double.NaN;
            bool certOk = double.IsFinite(triObs) &&
                CellBernsteinTriangleBound.TryEvaluateTriangleBoundMm(
                    field, absHeight, ownerAllow, va.U, va.V, vb.U, vb.V, vc.U, vc.V, out triCert) &&
                triCert <= ownerAllow && triObs <= triCert + 1e-12;
            TextureDemandRegion reg = regions[owner];
            double safeObs = double.IsFinite(triObs) ? triObs : 0.0;
            double newObs = Math.Max(reg.ObservedResidualMm, safeObs);
            if (!certOk || safeObs > ownerAllow)
            {
                double unres = Math.Max(reg.UnresolvedDemandMm, Math.Max(1e-12, Math.Max(safeObs, double.IsFinite(triCert) ? triCert : absHeight)));
                regions[owner] = reg with { Kind = TextureDemandKind.Uncertified, CertifiedBoundMm = double.NaN, ObservedResidualMm = newObs, UnresolvedDemandMm = unres };
            }
            else if (reg.Kind == TextureDemandKind.Uncertified)
            {
                regions[owner] = reg with { ObservedResidualMm = newObs, UnresolvedDemandMm = Math.Max(reg.UnresolvedDemandMm, Math.Max(1e-12, safeObs)) };
            }
            else
            {
                double newCert = Math.Max(reg.CertifiedBoundMm, Math.Max(triCert, newObs));
                TextureDemandKind newKind = reg.Kind == TextureDemandKind.Constant && newCert > 1e-12 ? TextureDemandKind.LocalPolynomial : reg.Kind;
                regions[owner] = reg with { Kind = newKind, CertifiedBoundMm = newCert, ObservedResidualMm = newObs };
            }
        }
    }

    internal static List<TextureDemandRegion> FilterRegionsTouchingPhysicalBox(
        IReadOnlyList<TextureDemandRegion> regions,
        SpatialProjectionPlacement placement,
        double xMin,
        double xMax,
        double yMin,
        double yMax)
    {
        double tolX = 1e-9 * Math.Max(1.0, xMax - xMin);
        double tolY = 1e-9 * Math.Max(1.0, yMax - yMin);
        var kept = new List<TextureDemandRegion>(regions.Count);

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            (double p00x, double p00y) = TextureGeometryMapping.TileToPhysical(placement, r.UMin, r.VMin);
            (double p10x, double p10y) = TextureGeometryMapping.TileToPhysical(placement, r.UMax, r.VMin);
            (double p01x, double p01y) = TextureGeometryMapping.TileToPhysical(placement, r.UMin, r.VMax);
            (double p11x, double p11y) = TextureGeometryMapping.TileToPhysical(placement, r.UMax, r.VMax);

            double rxMin = Math.Min(Math.Min(p00x, p10x), Math.Min(p01x, p11x));
            double rxMax = Math.Max(Math.Max(p00x, p10x), Math.Max(p01x, p11x));
            double ryMin = Math.Min(Math.Min(p00y, p10y), Math.Min(p01y, p11y));
            double ryMax = Math.Max(Math.Max(p00y, p10y), Math.Max(p01y, p11y));

            if (rxMax >= xMin - tolX && rxMin <= xMax + tolX &&
                ryMax >= yMin - tolY && ryMin <= yMax + tolY)
            {
                kept.Add(r);
            }
        }

        if (kept.Count == 0 && regions.Count > 0)
        {
            kept.AddRange(regions);
        }

        return kept;
    }
}

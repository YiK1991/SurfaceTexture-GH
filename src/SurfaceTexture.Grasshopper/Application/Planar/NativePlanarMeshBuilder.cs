using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Budget initialization, float32 collision sanitization and clipped mesh lifting for native planar demand pilots.</summary>
internal static class NativePlanarMeshBuilder
{
    internal static bool BuildDisplacedMeshFromPoints(
        in SpatialProjectionPlacement placement, in FrozenPlanarDomain domain,
        (double X, double Y)[] finalChartPts, (int A, int B, int C)[] finalTris, double[] finalDisplacements,
        out Mesh? displaced, out Point2d[]? sourceUvByVertex)
    {
        displaced = null; sourceUvByVertex = null;

        var candidate = new Mesh();
        try
        {
            candidate.Vertices.UseDoublePrecisionVertices = true;
            var basePoints = new Point3d[finalChartPts.Length];
            var uvs = new Point2d[finalChartPts.Length];

            for (int i = 0; i < finalChartPts.Length; i++)
            {
                (double a, double b) = finalChartPts[i];
                double dz = finalDisplacements[i];
                Point3d p0 = domain.WorldFromChart(placement, a, b);
                Point2d uv = domain.PlaneUvFromChart(placement, a, b);
                Point3d p = p0 + (domain.Normal * dz);
                if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z) ||
                    !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                {
                    return false;
                }

                basePoints[i] = p0;
                uvs[i] = uv;
            }

            if (domain.IsExactRectangle)
            {
                SanitizeExactRectangleFloat32Collisions(
                    in domain, ref basePoints, ref uvs, ref finalDisplacements, ref finalTris);
            }

            for (int i = 0; i < basePoints.Length; i++)
            {
                Point3d p = basePoints[i] + (domain.Normal * finalDisplacements[i]);
                candidate.Vertices.Add(p.X, p.Y, p.Z);
            }

            for (int i = 0; i < finalTris.Length; i++)
            {
                (int va, int vb, int vc) = finalTris[i];
                if ((uint)va >= (uint)basePoints.Length ||
                    (uint)vb >= (uint)basePoints.Length ||
                    (uint)vc >= (uint)basePoints.Length ||
                    va == vb || vb == vc || vc == va)
                {
                    return false;
                }

                Vector3d baseCross = Vector3d.CrossProduct(
                    basePoints[vb] - basePoints[va],
                    basePoints[vc] - basePoints[va]);
                double dot = Vector3d.Multiply(baseCross, domain.Normal);
                if (!double.IsFinite(dot) || Math.Abs(dot) <= 1e-18)
                {
                    return false;
                }

                if (dot >= 0.0)
                {
                    candidate.Faces.AddFace(va, vb, vc);
                }
                else
                {
                    candidate.Faces.AddFace(va, vc, vb);
                }
            }

            candidate.FaceNormals.ComputeFaceNormals();
            candidate.Normals.ComputeNormals();
            bool manifold = candidate.IsManifold(true, out bool oriented, out _);
            if (candidate.Vertices.Count != uvs.Length ||
                candidate.Faces.Count != finalTris.Length ||
                !candidate.IsValid ||
                candidate.IsClosed ||
                !manifold ||
                !oriented)
            {
                return false;
            }

            sourceUvByVertex = uvs;
            displaced = candidate;
            candidate = null!;
            return true;
        }
        finally
        {
            candidate?.Dispose();
        }
    }

    internal static void SanitizeExactRectangleFloat32Collisions(
        in FrozenPlanarDomain domain,
        ref Point3d[] basePoints,
        ref Point2d[] uvs,
        ref double[] displacements,
        ref (int A, int B, int C)[] triangles)
    {
        if (basePoints.Length < 3 || triangles.Length == 0)
        {
            return;
        }

        double sMin = double.PositiveInfinity;
        double sMax = double.NegativeInfinity;
        double tMin = double.PositiveInfinity;
        double tMax = double.NegativeInfinity;
        var collapseVerts = new List<(Point3d P0, Point2d SurfaceUv)>(basePoints.Length);
        for (int i = 0; i < basePoints.Length; i++)
        {
            Point2d uv = uvs[i];
            if (uv.X < sMin) sMin = uv.X;
            if (uv.X > sMax) sMax = uv.X;
            if (uv.Y < tMin) tMin = uv.Y;
            if (uv.Y > tMax) tMax = uv.Y;
            collapseVerts.Add((basePoints[i], uv));
        }

        double spanS = sMax - sMin;
        double spanT = tMax - tMin;
        if (!(spanS > 0.0) || !(spanT > 0.0))
        {
            return;
        }

        var collapseTris = new List<(int A, int B, int C)>(triangles.Length);
        for (int i = 0; i < triangles.Length; i++)
        {
            collapseTris.Add(triangles[i]);
        }

        var syntheticDomain = new UntrimmedPlanarSourceDomain(
            new Interval(sMin, sMax),
            new Interval(tMin, tMax),
            GeometrySourceSide.Surface,
            sMin,
            tMin,
            domain.Origin,
            domain.AxisU,
            domain.AxisV,
            domain.Normal);
        double snapEpsS = BoxClipper2D.ComputeSnapEpsilon2D(sMin, sMax);
        double snapEpsT = BoxClipper2D.ComputeSnapEpsilon2D(tMin, tMax);

        int beforeCount = collapseTris.Count;
        Float32CoincidentEdgeCollapser.CollapseFloat32CoincidentEdges(
            collapseVerts, collapseTris, in syntheticDomain, sMin, sMax, tMin, tMax, snapEpsS, snapEpsT);
        if (collapseTris.Count == beforeCount)
        {
            return;
        }

        var remap = new int[basePoints.Length];
        Array.Fill(remap, -1);
        var newBase = new List<Point3d>(basePoints.Length);
        var newUvs = new List<Point2d>(basePoints.Length);
        var newDisp = new List<double>(basePoints.Length);
        var newTris = new (int A, int B, int C)[collapseTris.Count];

        double[] srcDisplacements = displacements;
        int MapVert(int idx)
        {
            int mapped = remap[idx];
            if (mapped >= 0)
            {
                return mapped;
            }

            mapped = newBase.Count;
            remap[idx] = mapped;
            newBase.Add(collapseVerts[idx].P0);
            newUvs.Add(collapseVerts[idx].SurfaceUv);
            newDisp.Add(srcDisplacements[idx]);
            return mapped;
        }

        for (int i = 0; i < collapseTris.Count; i++)
        {
            (int a, int b, int c) = collapseTris[i];
            newTris[i] = (MapVert(a), MapVert(b), MapVert(c));
        }

        basePoints = newBase.ToArray();
        uvs = newUvs.ToArray();
        displacements = newDisp.ToArray();
        triangles = newTris;
    }


    internal static bool TryInitializeMultiPlanarBudget(
        in PeriodicDensityProbeSpec probeSpec,
        FrozenMultiPlanarAssembly assembly,
        out WholeItemTriangleBudget? budget,
        out string? failureDetail)
    {
        if (!WholeItemTriangleBudget.TryCreate(
                assembly.Patches.Length, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out budget, out failureDetail) ||
            budget is null)
        {
            return false;
        }

        for (int pid = 0; pid < assembly.Patches.Length; pid++)
        {
            FrozenPlanarDomain dom = assembly.Patches[pid].Domain;
            if (!budget.TryRegisterFaceTileBounds(
                    probeSpec.Placement, (dom.AMin, dom.AMax, dom.BMin, dom.BMax), out failureDetail))
            {
                return false;
            }
        }

        return budget.TryConfigurePeriodicTileDensity(in probeSpec, out _, out failureDetail);
    }

    internal static bool TryFinalizeClippedPatchTriangles(
        bool clippedOk, int clippedTriangleCount, int patchIndex,
        int remainingPatchesAfter, WholeItemTriangleBudget budget, out string? failureDetail)
    {
        budget.ReleaseFaceRawWorkspace(patchIndex);
        if (!clippedOk)
        {
            failureDetail = FormattableString.Invariant($"Native multi-patch exact-planar G2 demand construction failed on patch {patchIndex}.");
            return false;
        }

        if (!budget.TryCommitFaceTriangles(clippedTriangleCount, remainingPatchesAfter, out string? commitErr))
        {
            failureDetail = commitErr ?? FormattableString.Invariant($"Native multi-patch whole-item triangle budget commit failed on patch {patchIndex}.");
            return false;
        }

        failureDetail = null;
        return true;
    }


    internal static bool PrepareMultiPlanarClipInputs(
        in SpatialProjectionPlacement placement, FrozenMultiPlanarPatch patch, FrozenMultiPlanarEdgeChain[] edgeChains,
        DemandMeshResult demand, out (double X, double Y)[] srcChartPts, out (int A, int B, int C)[] srcTris,
        out CanonicalClipLoop outerLoop, out List<CanonicalClipLoop> holeLoops,
        out Func<int, double, (double X, double Y, double U, double V)> evaluateEdge)
    {
        srcChartPts = Array.Empty<(double, double)>(); srcTris = Array.Empty<(int, int, int)>();
        outerLoop = default; holeLoops = new List<CanonicalClipLoop>(); evaluateEdge = null!;
        if (demand.Vertices.Count < 3 || demand.Triangles.Count == 0)
        {
            return false;
        }

        srcChartPts = new (double X, double Y)[demand.Vertices.Count];
        for (int i = 0; i < demand.Vertices.Count; i++)
        {
            DemandMeshVertex dv = demand.Vertices[i];
            if (!double.IsFinite(dv.U) || !double.IsFinite(dv.V))
            {
                return false;
            }

            srcChartPts[i] = TextureGeometryMapping.TileToPhysical(placement, dv.U, dv.V);
            if (!double.IsFinite(srcChartPts[i].X) || !double.IsFinite(srcChartPts[i].Y))
            {
                return false;
            }
        }

        srcTris = new (int A, int B, int C)[demand.Triangles.Count];
        for (int i = 0; i < demand.Triangles.Count; i++)
        {
            DemandMeshTriangle tri = demand.Triangles[i];
            srcTris[i] = (tri.A, tri.B, tri.C);
        }

        SpatialProjectionPlacement placementCopy = placement;
        CanonicalClipLoop BuildChainLoop(FrozenMultiPlanarChainRef[] chainRefs)
        {
            var pts = new CanonicalClipLoopPoint[chainRefs.Length];
            var segs = new CanonicalClipLoopSegment[chainRefs.Length];
            for (int i = 0; i < chainRefs.Length; i++)
            {
                FrozenMultiPlanarChainRef r = chainRefs[i];
                FrozenMultiPlanarEdgeChain ch = edgeChains[r.ChainId];
                int fromCorner = r.Reversed ? ch.EndTopoVertId : ch.StartTopoVertId;
                Point3d fromWp = r.Reversed ? ch.EndWorld : ch.StartWorld;
                (double a, double b) = patch.Domain.ChartFromWorld(placementCopy, fromWp);
                pts[i] = new CanonicalClipLoopPoint(a, b, a, b, IsPinned: true, Tag: fromCorner);
                segs[i] = new CanonicalClipLoopSegment(r.ChainId, r.Reversed ? 1.0 : 0.0, r.Reversed ? 0.0 : 1.0);
            }

            return new CanonicalClipLoop(pts, segs);
        }

        outerLoop = BuildChainLoop(patch.OuterChains);
        holeLoops = new List<CanonicalClipLoop>(patch.HoleChains.Length);
        for (int hi = 0; hi < patch.HoleChains.Length; hi++)
        {
            holeLoops.Add(BuildChainLoop(patch.HoleChains[hi]));
        }

        (double X, double Y, double U, double V) EvaluateChainInChart(int chainId, double s)
        {
            FrozenMultiPlanarEdgeChain ch = edgeChains[chainId];
            Point3d wp = ch.StartWorld + (s * (ch.EndWorld - ch.StartWorld));
            (double a, double b) = patch.Domain.ChartFromWorld(placementCopy, wp);
            return (a, b, a, b);
        }

        evaluateEdge = EvaluateChainInChart;
        return true;
    }

    internal static void ExtractMultiPlanarClipOutput(
        ConformalPolygonClip2DResult clipRes,
        List<(double X, double Y)> chartVerts, List<(int A, int B, int C)> tris,
        List<int> cornerTags, List<(int EdgeIndex, double S)?> vertStations,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> canonicalSegs)
    {
        chartVerts.AddRange(clipRes.Vertices);
        tris.AddRange(clipRes.Triangles);
        if (clipRes.SourceLoopVertexTags.Length == clipRes.Vertices.Length)
        {
            cornerTags.AddRange(clipRes.SourceLoopVertexTags);
        }
        else
        {
            for (int i = 0; i < clipRes.Vertices.Length; i++) cornerTags.Add(-1);
        }

        if (clipRes.CanonicalVertexStations.Length == clipRes.Vertices.Length)
        {
            vertStations.AddRange(clipRes.CanonicalVertexStations);
        }
        else
        {
            for (int i = 0; i < clipRes.Vertices.Length; i++) vertStations.Add(null);
        }

        foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in clipRes.CanonicalSegments)
        {
            canonicalSegs[kvp.Key] = kvp.Value;
        }

    }
}

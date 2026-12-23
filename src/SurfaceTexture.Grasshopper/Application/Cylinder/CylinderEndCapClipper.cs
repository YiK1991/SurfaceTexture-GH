using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>End-cap 2D clipping and circular-arc boundary uplift helpers for capped cylinders.</summary>
internal static class CylinderEndCapClipper
{
    internal static bool TryBuildClipAndUpliftCap(
        CylinderMappingFrame frame,
        double rimAxialMm,
        double clipRadius,
        in UntrimmedPlanarSourceDomain capDomain,
        in AlignedPlaneMapping capMapping,
        in SpatialProjectionPlacement placement,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        double absTol,
        double rimMergeTolS,
        DemandConstructionOptions demandOptions,
        double thetaStart,
        double sMin,
        double sMax,
        List<double> seedRimStationsS,
        int remainingWholeItemTriangles,
        out CappedCylinderQualifier.CapMeshingData capData,
        out string? failureDetail,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
    {
        capData = new CappedCylinderQualifier.CapMeshingData();
        failureDetail = null;
        int capRawBudget = Math.Min(demandOptions.MaxOutputTriangles, Math.Max(0, remainingWholeItemTriangles));
        if (capRawBudget < WholeItemTriangleBudget.MinTrianglesPerFace)
        {
            failureDetail = $"Remaining whole-item triangle budget ({remainingWholeItemTriangles:N0}) cannot construct planar end cap.";
            return false;
        }

        int maxRimStations = Math.Max(
            CylinderRimArcBuilder.MinUniformRimStations,
            Math.Min(CylinderRimArcBuilder.MaxConstructibleRimStations, capRawBudget / 2));
        if (seedRimStationsS.Count > maxRimStations)
        {
            failureDetail = $"Merged circular rim station count ({seedRimStationsS.Count}) exceeds constructible budget ceiling ({maxRimStations}).";
            return false;
        }

        if (seedRimStationsS.Count < 3 ||
            !AlignedPlaneMapping.TryComputeOrthonormalBasis(capDomain, out Vector3d e1, out Vector3d e2))
        {
            failureDetail = "Planar end-cap orthonormal basis failed.";
            return false;
        }

        UntrimmedPlanarSourceDomain domainCopy = capDomain;
        AlignedPlaneMapping mappingCopy = capMapping;
        double radius = frame.Radius;

        Point3d rimCenter = new Point3d(frame.CenterX, frame.CenterY, frame.CenterZ) +
                            ((rimAxialMm + frame.AxialOriginZ) * new Vector3d(frame.AxisX, frame.AxisY, frame.AxisZ));
        Vector3d dCenter = rimCenter - capDomain.Origin;
        double cx2 = Vector3d.Multiply(dCenter, e1);
        double cy2 = Vector3d.Multiply(dCenter, e2);

        var xc3 = new Vector3d(frame.XcX, frame.XcY, frame.XcZ);
        var yc3 = new Vector3d(frame.YcX, frame.YcY, frame.YcZ);
        double exX = Vector3d.Multiply(xc3, e1);
        double exY = Vector3d.Multiply(xc3, e2);
        double eyX = Vector3d.Multiply(yc3, e1);
        double eyY = Vector3d.Multiply(yc3, e2);
        double basisDet = (exX * eyY) - (exY * eyX);
        if (!double.IsFinite(basisDet) || Math.Abs(basisDet) < 0.5)
        {
            failureDetail = "Planar end-cap 2D rim basis is not orthonormal.";
            return false;
        }

        bool increasingThetaInCcw = basisDet > 0.0;

        (double X, double Y, double U, double V) EvalRim2DFromTheta(double theta)
        {
            Point3d wp = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, theta, rimAxialMm, clipRadius);
            Vector3d d = wp - domainCopy.Origin;
            Point2d uv = mappingCopy.WorldToSurfaceUv(domainCopy, wp);
            return (Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2), uv.X, uv.Y);
        }

        // Build cap bounding box directly from rim sample projection in placement frame + pad.
        double aMin = double.PositiveInfinity, aMax = double.NegativeInfinity;
        double bMin = double.PositiveInfinity, bMax = double.NegativeInfinity;
        for (int i = 0; i < seedRimStationsS.Count; i++)
        {
            Point3d wp = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, seedRimStationsS[i] / radius, rimAxialMm);
            (double pa, double pb) = mappingCopy.WorldToProjectionPlane(placement, wp);
            if (pa < aMin) aMin = pa;
            if (pa > aMax) aMax = pa;
            if (pb < bMin) bMin = pb;
            if (pb > bMax) bMax = pb;
        }

        double padA = Math.Max(absTol, 1e-4 * (aMax - aMin));
        double padB = Math.Max(absTol, 1e-4 * (bMax - bMin));
        DemandConstructionOptions scopedCapOptions = capRawBudget < demandOptions.MaxOutputTriangles
            ? demandOptions with { MaxOutputTriangles = capRawBudget }
            : demandOptions;
        ReconciledDemandResult reconciled = RegionMeshReconciler.ConstructPlanarBox(
            field.ProcessedTexture,
            placement,
            neutral,
            height,
            allowanceModelUnits,
            aMin - padA,
            aMax + padA,
            bMin - padB,
            bMax + padB,
            options: scopedCapOptions,
            precomputedIndex: precomputedIndex,
            canonicalMotifCache: canonicalMotifCache);

        if (!AlignedPlaneMapping.TryProjectDemandMeshToSurfaceUv(
                placement, capDomain, capMapping,
                reconciled.Mesh.Vertices, reconciled.Mesh.Triangles,
                out (double X, double Y)[] sourceUvCoords,
                out (int A, int B, int C)[] sourceTris))
        {
            failureDetail = "End-cap demand projection onto Surface UV failed.";
            return false;
        }

        var sourcePhys = new (double X, double Y)[sourceUvCoords.Length];
        for (int i = 0; i < sourceUvCoords.Length; i++)
        {
            Point3d wp = AlignedPlaneMapping.SurfaceUvToWorld(
                capDomain, new Point2d(sourceUvCoords[i].X, sourceUvCoords[i].Y));
            Vector3d d = wp - capDomain.Origin;
            sourcePhys[i] = (Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2));
        }

        int nSeed = seedRimStationsS.Count;
        var loopPts = new CanonicalClipLoopPoint[nSeed];
        var loopSegs = new CanonicalClipLoopSegment[nSeed];
        for (int i = 0; i < nSeed; i++)
        {
            int srcIdx = increasingThetaInCcw ? i : (i == 0 ? 0 : nSeed - i);
            int nextSrcIdx = increasingThetaInCcw ? (i + 1) % nSeed : ((srcIdx - 1 + nSeed) % nSeed);
            double s0 = seedRimStationsS[srcIdx];
            double s1 = seedRimStationsS[nextSrcIdx];
            if (increasingThetaInCcw && i == nSeed - 1)
            {
                s1 = sMax;
            }
            else if (!increasingThetaInCcw && i == 0)
            {
                s0 = sMax;
            }

            (double x, double y, double u, double v) = EvalRim2DFromTheta(s0 / radius);
            loopPts[i] = new CanonicalClipLoopPoint(x, y, u, v, IsPinned: true, Tag: i);
            loopSegs[i] = new CanonicalClipLoopSegment(EdgeIndex: 0, StartS: s0, EndS: s1);
        }

        if (!ConformalPolygonClip2D.TryClipCanonical(
                sourcePhys,
                sourceTris,
                new CanonicalClipLoop(loopPts, loopSegs),
                Array.Empty<CanonicalClipLoop>(),
                out ConformalPolygonClip2DResult? clipResult,
                sourceAuxCoords: sourceUvCoords,
                evaluateCanonicalEdge: null,
                preserveAllLoopStations: true) ||
            clipResult is null)
        {
            failureDetail = "ConformalPolygonClip2D failed to clip end cap against circular rim polygon.";
            return false;
        }

        var capVerts = new List<(double X, double Y)>(clipResult.Vertices);
        var capUvs = new List<Point2d>(clipResult.AuxCoords.Length);
        for (int i = 0; i < clipResult.AuxCoords.Length; i++)
        {
            capUvs.Add(new Point2d(clipResult.AuxCoords[i].U, clipResult.AuxCoords[i].V));
        }

        var capTris = new List<(int A, int B, int C)>(clipResult.Triangles);
        if (capTris.Count > remainingWholeItemTriangles)
        {
            failureDetail = $"Clipped end-cap mesh ({capTris.Count:N0} triangles) exceeds remaining whole-item budget ({remainingWholeItemTriangles:N0}).";
            return false;
        }

        double secAmp = AlignedPlaneMapping.ComputeSecondaryAmplitudeMm(capMapping, field.ProcessedTexture, height);
        if (secAmp > AlignedPlaneMapping.SecondaryNegligibleAmplitudeMm)
        {
            var worldVerts = new List<(Point3d P0, Point2d SurfaceUv)>(capVerts.Count);
            for (int i = 0; i < capVerts.Count; i++)
            {
                Point3d p0 = AlignedPlaneMapping.SurfaceUvToWorld(capDomain, capUvs[i]);
                worldVerts.Add((p0, capUvs[i]));
            }

            int tiltedCapBudget = Math.Min(100_000, remainingWholeItemTriangles);
            if (!TiltedPlanarMeshRefiner.TryRefineTiltedMeshToBlendedAllowance(
                    placement, capDomain, field, neutral, height, allowanceModelUnits, absTol,
                    worldVerts, capTris, tiltedCapBudget, out _))
            {
                failureDetail = "Tilted end-cap blended allowance refinement failed.";
                return false;
            }
            if (capTris.Count > remainingWholeItemTriangles)
            {
                failureDetail = $"Tilted end-cap refinement ({capTris.Count:N0} triangles) exceeded remaining whole-item budget ({remainingWholeItemTriangles:N0}).";
                return false;
            }

            capVerts.Clear();
            capUvs.Clear();
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3d d = worldVerts[i].P0 - capDomain.Origin;
                capVerts.Add((Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2)));
                capUvs.Add(worldVerts[i].SurfaceUv);
            }
        }

        capData.Verts2D = capVerts;
        capData.Tris2D = capTris;
        capData.SurfaceUvs = capUvs;
        capData.CenterX = cx2;
        capData.CenterY = cy2;
        capData.ExX = exX;
        capData.ExY = exY;
        capData.EyX = eyX;
        capData.EyY = eyY;
        capData.IncreasingThetaInCcw = increasingThetaInCcw;

        return TryUpliftCapChordBoundaryToCircleArcAndVerify(
            frame, rimAxialMm, clipRadius, capDomain, capMapping, e1, e2, thetaStart, rimMergeTolS, capData, out failureDetail);
    }

    internal static bool TryUpliftCapChordBoundaryToCircleArcAndVerify(
        CylinderMappingFrame frame,
        double rimAxialMm,
        double clipRadius,
        in UntrimmedPlanarSourceDomain capDomain,
        in AlignedPlaneMapping capMapping,
        in Vector3d e1,
        in Vector3d e2,
        double thetaStart,
        double rimMergeTolS,
        CappedCylinderQualifier.CapMeshingData cap,
        out string? failureDetail)
    {
        failureDetail = null;
        double radius = frame.Radius;
        // Separate cap triangle 2D signed twice-area into three disjoint geometric classes:
        //   1. Negative (< -zeroTwiceAreaEps): inverted orientation — must be repaired via interior crescent
        //      removal or interior diagonal flip, otherwise fail closed;
        //   2. Collinear degenerate (|2A| <= zeroTwiceAreaEps): zero-area degeneracy — same interior-only repair
        //      or fail closed;
        //   3. Valid positive CCW (> zeroTwiceAreaEps, including fine-pitch micro-triangles with
        //      zeroTwiceAreaEps < 2A <= 1e-12 * R^2): geometrically valid — preserved without collapsing any
        //      shared circular boundary station.
        double zeroTwiceAreaEps = Math.Max(double.Epsilon, 1e-15 * clipRadius * clipRadius);
        Point3d capOrigin = capDomain.Origin;
        Vector3d capBasisE1 = e1;
        Vector3d capBasisE2 = e2;
        Vector3d basisCross = Vector3d.CrossProduct(capBasisE1, capBasisE2);
        basisCross.Unitize();
        var basisNormalTuple = (basisCross.X, basisCross.Y, basisCross.Z);
        (double X, double Y, double Z) ToCapWorldTuple((double X, double Y) uv2)
        {
            Point3d wp = capOrigin + (uv2.X * capBasisE1) + (uv2.Y * capBasisE2);
            return (wp.X, wp.Y, wp.Z);
        }

        if (!CylinderCapPolygonRepair.TryExtractSingleCcwBoundaryLoop(cap.Tris2D, out List<int> loop, out bool[] isBoundary))
        {
            failureDetail = "End-cap clipped mesh does not form a single clean boundary loop.";
            return false;
        }

        var boundaryThetas = new double[loop.Count];
        double seamSnapAng = Math.Max(1e-10, 0.5 * rimMergeTolS / Math.Max(1e-9, radius));
        int seamLoopPos = -1;
        double bestSeamDist = double.PositiveInfinity;

        for (int li = 0; li < loop.Count; li++)
        {
            int vi = loop[li];
            (double x, double y) = cap.Verts2D[vi];
            double rx = x - cap.CenterX;
            double ry = y - cap.CenterY;
            double lx = (rx * cap.ExX) + (ry * cap.ExY);
            double ly = (rx * cap.EyX) + (ry * cap.EyY);
            if (!double.IsFinite(lx) || !double.IsFinite(ly) || ((lx * lx) + (ly * ly)) <= 1e-16)
            {
                failureDetail = "End-cap boundary vertex collapsed onto cylinder axis.";
                return false;
            }

            double theta = CylinderRimArcBuilder.WrapThetaIntoHalfOpen(Math.Atan2(ly, lx), thetaStart);
            double seamDist = Math.Min(Math.Abs(theta - thetaStart), Math.Abs(theta - (thetaStart + CylinderDemandWholePilot.TwoPi)));
            if (seamDist <= seamSnapAng && seamDist < bestSeamDist)
            {
                bestSeamDist = seamDist;
                seamLoopPos = li;
            }

            boundaryThetas[li] = theta;
        }

        if (seamLoopPos < 0)
        {
            failureDetail = "End-cap boundary loop lost mandatory periodic seam vertex at thetaStart.";
            return false;
        }

        boundaryThetas[seamLoopPos] = thetaStart;

        for (int li = 0; li < loop.Count; li++)
        {
            int vi = loop[li];
            Point3d wp = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, boundaryThetas[li], rimAxialMm, clipRadius);
            Vector3d d = wp - capDomain.Origin;
            cap.Verts2D[vi] = (Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2));
            cap.SurfaceUvs[vi] = capMapping.WorldToSurfaceUv(capDomain, wp);
        }

        // Repair only genuinely inverted (< -zeroTwiceAreaEps) or collinear (<= zeroTwiceAreaEps) triangles
        // using strictly interior operations (interior vertex ear-clipping or interior-edge diagonal flip),
        // collapsing only Point3f-coincident boundary micro-edges (< 1 float32 ULP) when chord-to-arc uplift
        // creates a zero-length float32 boundary ear.
        int seamVertex = loop[seamLoopPos];
        bool IsValidCapTriangle(int a, int b, int c) =>
            CylinderRimArcBuilder.ClassifyClippedCapTriangle(cap.Verts2D[a], cap.Verts2D[b], cap.Verts2D[c], clipRadius) == CapTriangleOrientation.PositiveValid &&
            CylinderRimArcBuilder.ClassifyFloat32QuantizedCapTriangle(cap.Verts2D[a], cap.Verts2D[b], cap.Verts2D[c]) == CapTriangleOrientation.PositiveValid &&
            CylinderRimArcBuilder.ClassifyWorldFloat32CapTriangle(ToCapWorldTuple(cap.Verts2D[a]), ToCapWorldTuple(cap.Verts2D[b]), ToCapWorldTuple(cap.Verts2D[c]), in basisNormalTuple) == CapTriangleOrientation.PositiveValid;

        bool AreFloat32Coincident(int u, int v)
        {
            (double ux, double uy) = cap.Verts2D[u];
            (double vx, double vy) = cap.Verts2D[v];
            if ((float)ux == (float)vx && (float)uy == (float)vy)
            {
                return true;
            }

            double dx = ux - vx;
            double dy = uy - vy;
            if ((dx * dx) + (dy * dy) <= (rimMergeTolS * rimMergeTolS))
            {
                return true;
            }

            (double wx0, double wy0, double wz0) = ToCapWorldTuple(cap.Verts2D[u]);
            (double wx1, double wy1, double wz1) = ToCapWorldTuple(cap.Verts2D[v]);
            return (float)wx0 == (float)wx1 && (float)wy0 == (float)wy1 && (float)wz0 == (float)wz1;
        }

        // Collapse every sub-rimMergeTolS (or float32-coincident) boundary edge up front so no surviving
        // cap edge can violate RimCollar's angMergeTol or flip under Point3f rounding at R or clipRadius.
        for (int prePass = 0; prePass < cap.Verts2D.Count; prePass++)
        {
            bool collapsedAny = false;
            for (int ti = 0; ti < cap.Tris2D.Count; ti++)
            {
                (int a, int b, int c) = cap.Tris2D[ti];
                bool nearBnd =
                    (a < isBoundary.Length && b < isBoundary.Length && isBoundary[a] && isBoundary[b] && AreFloat32Coincident(a, b)) ||
                    (b < isBoundary.Length && c < isBoundary.Length && isBoundary[b] && isBoundary[c] && AreFloat32Coincident(b, c)) ||
                    (c < isBoundary.Length && a < isBoundary.Length && isBoundary[c] && isBoundary[a] && AreFloat32Coincident(c, a));
                if (nearBnd && CylinderCapPolygonRepair.TryCollapseFloat32CoincidentBoundaryEdge(cap.Tris2D, isBoundary, seamVertex, ti, AreFloat32Coincident))
                {
                    collapsedAny = true;
                    break;
                }
            }

            if (!collapsedAny)
            {
                break;
            }
        }

        int maxFixes = cap.Verts2D.Count;
        for (int pass = 0; pass < maxFixes; pass++)
        {
            int badTriIdx = -1;
            for (int ti = 0; ti < cap.Tris2D.Count; ti++)
            {
                (int a, int b, int c) = cap.Tris2D[ti];
                if (!IsValidCapTriangle(a, b, c))
                {
                    badTriIdx = ti;
                    break;
                }
            }

            if (badTriIdx < 0)
            {
                break;
            }

            (int ba, int bb, int bc) = cap.Tris2D[badTriIdx];
            if (CylinderCapPolygonRepair.TryCollapseFloat32CoincidentBoundaryEdge(cap.Tris2D, isBoundary, seamVertex, badTriIdx, AreFloat32Coincident))
            {
                continue;
            }

            bool repairedByEarClip = false;
            Span<int> interiorCands = stackalloc int[3];
            int candCount = CollectCrescentInteriorVerticesOrdered(cap, isBoundary, ba, bb, bc, interiorCands);
            for (int ci = 0; ci < candCount; ci++)
            {
                if (CylinderCapPolygonRepair.TryRemoveInteriorVertexByEarClipping(cap.Verts2D, cap.Tris2D, interiorCands[ci], zeroTwiceAreaEps, IsValidCapTriangle))
                {
                    repairedByEarClip = true;
                    break;
                }
            }

            if (repairedByEarClip)
            {
                continue;
            }

            if (CylinderCapPolygonRepair.TryFlipBoundaryTriangleDiagonal(cap.Verts2D, cap.Tris2D, badTriIdx, zeroTwiceAreaEps, IsValidCapTriangle))
            {
                continue;
            }

            failureDetail = "Local boundary band re-triangulation failed after chord-to-arc projection.";
            return false;
        }

        for (int ti = 0; ti < cap.Tris2D.Count; ti++)
        {
            (int a, int b, int c) = cap.Tris2D[ti];
            CapTriangleOrientation cls = CylinderRimArcBuilder.ClassifyClippedCapTriangle(cap.Verts2D[a], cap.Verts2D[b], cap.Verts2D[c], clipRadius);
            if (cls == CapTriangleOrientation.NegativeInverted)
            {
                failureDetail = "End-cap retained negatively inverted triangle after circular boundary projection.";
                return false;
            }

            if (cls == CapTriangleOrientation.CollinearDegenerate)
            {
                failureDetail = "End-cap retained collinear zero-area triangle after circular boundary projection.";
                return false;
            }

            CapTriangleOrientation cls32 = CylinderRimArcBuilder.ClassifyFloat32QuantizedCapTriangle(cap.Verts2D[a], cap.Verts2D[b], cap.Verts2D[c]);
            if (cls32 == CapTriangleOrientation.PositiveValid)
            {
                cls32 = CylinderRimArcBuilder.ClassifyWorldFloat32CapTriangle(
                    ToCapWorldTuple(cap.Verts2D[a]), ToCapWorldTuple(cap.Verts2D[b]), ToCapWorldTuple(cap.Verts2D[c]), in basisNormalTuple);
            }

            if (cls32 != CapTriangleOrientation.PositiveValid)
            {
                failureDetail = cls32 == CapTriangleOrientation.CollinearDegenerate
                    ? "End-cap micro-triangle collapsed to zero area under world-space Point3f quantization after circular boundary projection."
                    : "End-cap micro-triangle inverted under world-space Point3f quantization after circular boundary projection.";
                return false;
            }
        }

        if (!CylinderCapPolygonRepair.TryExtractSingleCcwBoundaryLoop(cap.Tris2D, out loop, out _) || loop.Count < 3)
        {
            failureDetail = "End-cap boundary loop verification failed after local boundary re-triangulation.";
            return false;
        }

        // Recompute ordered boundary thetas matching final compacted boundary loop and verify monotonicity.
        boundaryThetas = new double[loop.Count];
        var rimSByVertex = new Dictionary<int, double>(loop.Count * 2);
        seamLoopPos = -1;
        double finalBestSeamDist = double.PositiveInfinity;
        for (int li = 0; li < loop.Count; li++)
        {
            int vi = loop[li];
            (double x, double y) = cap.Verts2D[vi];
            double rx = x - cap.CenterX;
            double ry = y - cap.CenterY;
            double lx = (rx * cap.ExX) + (ry * cap.ExY);
            double ly = (rx * cap.EyX) + (ry * cap.EyY);
            double theta = CylinderRimArcBuilder.WrapThetaIntoHalfOpen(Math.Atan2(ly, lx), thetaStart);
            double seamDist = Math.Min(Math.Abs(theta - thetaStart), Math.Abs(theta - (thetaStart + CylinderDemandWholePilot.TwoPi)));
            if (seamDist <= seamSnapAng && seamDist < finalBestSeamDist)
            {
                finalBestSeamDist = seamDist;
                seamLoopPos = li;
            }

            boundaryThetas[li] = theta;
            rimSByVertex[vi] = radius * theta;
        }

        if (seamLoopPos < 0)
        {
            failureDetail = "End-cap lost seam vertex after local re-triangulation.";
            return false;
        }

        boundaryThetas[seamLoopPos] = thetaStart;
        rimSByVertex[loop[seamLoopPos]] = radius * thetaStart;

        cap.BoundaryLoop = loop;
        cap.BoundaryThetas = boundaryThetas;
        cap.RimSByVertex = rimSByVertex;
        cap.SeamVertexIndex = loop[seamLoopPos];
        return true;

        static int CollectCrescentInteriorVerticesOrdered(
            CappedCylinderQualifier.CapMeshingData cap, bool[] isBoundary, int a, int b, int c, Span<int> dest)
        {
            Span<int> cand = stackalloc int[] { a, b, c };
            Span<double> dists = stackalloc double[3];
            int count = 0;
            for (int i = 0; i < 3; i++)
            {
                int v = cand[i];
                if (v < isBoundary.Length && isBoundary[v])
                {
                    continue;
                }

                double dx = cap.Verts2D[v].X - cap.CenterX;
                double dy = cap.Verts2D[v].Y - cap.CenterY;
                double d2 = (dx * dx) + (dy * dy);
                int pos = count++;
                while (pos > 0 && d2 > dists[pos - 1])
                {
                    dest[pos] = dest[pos - 1];
                    dists[pos] = dists[pos - 1];
                    pos--;
                }

                dest[pos] = v;
                dists[pos] = d2;
            }

            return count;
        }
    }

}

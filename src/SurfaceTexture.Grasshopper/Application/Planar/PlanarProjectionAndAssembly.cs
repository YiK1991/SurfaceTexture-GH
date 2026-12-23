using System;
using System.Collections.Generic;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Shared projection bounds, multi-face undisplaced mesh assembly/validation, and decision summaries
/// for planar whole-item demand solves.
/// </summary>
internal static class PlanarProjectionAndAssembly
{
    internal static bool TryComputeTileBoundingBox(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        out double uMin,
        out double uMax,
        out double vMin,
        out double vMax) =>
        TryComputeDomainProjectionBounds(
            placement, domain, mapping,
            out _, out _, out _, out _,
            out uMin, out uMax, out vMin, out vMax);

    internal static bool TryComputePlanarDomainProjectionBounds(
        in SpatialProjectionPlacement placement,
        in PlanarSourceDomain planarDomain,
        in AlignedPlaneMapping mapping,
        out double aMin,
        out double aMax,
        out double bMin,
        out double bMax,
        out double uMin,
        out double uMax,
        out double vMin,
        out double vMax)
    {
        if (!planarDomain.IsTrimmed || planarDomain.OuterLoopUv is not { Length: >= 3 })
        {
            return TryComputeDomainProjectionBounds(
                placement, planarDomain.BaseDomain, mapping,
                out aMin, out aMax, out bMin, out bMax,
                out uMin, out uMax, out vMin, out vMax);
        }

        aMin = double.PositiveInfinity;
        aMax = double.NegativeInfinity;
        bMin = double.PositiveInfinity;
        bMax = double.NegativeInfinity;
        uMin = double.PositiveInfinity;
        uMax = double.NegativeInfinity;
        vMin = double.PositiveInfinity;
        vMax = double.NegativeInfinity;

        UntrimmedPlanarSourceDomain domain = planarDomain.BaseDomain;
        SpatialProjectionPlacement localPlacement = placement;
        AlignedPlaneMapping localMapping = mapping;
        bool AccumulateUv(Point2d uv, ref double a0, ref double a1, ref double b0, ref double b1,
            ref double u0, ref double u1, ref double v0, ref double v1)
        {
            Point3d worldPt = AlignedPlaneMapping.SurfaceUvToWorld(domain, uv);
            (double a, double b) = localMapping.WorldToProjectionPlane(localPlacement, worldPt);
            (double u, double v) = TextureGeometryMapping.PhysicalToTile(localPlacement, a, b);
            if (!double.IsFinite(a) || !double.IsFinite(b) ||
                !double.IsFinite(u) || !double.IsFinite(v))
            {
                return false;
            }

            if (a < a0) a0 = a;
            if (a > a1) a1 = a;
            if (b < b0) b0 = b;
            if (b > b1) b1 = b;
            if (u < u0) u0 = u;
            if (u > u1) u1 = u;
            if (v < v0) v0 = v;
            if (v > v1) v1 = v;
            return true;
        }

        Point2d[] outer = planarDomain.OuterLoopUv;
        for (int i = 0; i < outer.Length; i++)
        {
            if (!AccumulateUv(outer[i], ref aMin, ref aMax, ref bMin, ref bMax,
                    ref uMin, ref uMax, ref vMin, ref vMax))
            {
                return false;
            }
        }

        Point2d[][]? holes = planarDomain.HoleLoopsUv;
        if (holes is not null)
        {
            for (int hi = 0; hi < holes.Length; hi++)
            {
                Point2d[] hole = holes[hi];
                for (int i = 0; i < hole.Length; i++)
                {
                    if (!AccumulateUv(hole[i], ref aMin, ref aMax, ref bMin, ref bMax,
                            ref uMin, ref uMax, ref vMin, ref vMax))
                    {
                        return false;
                    }
                }
            }
        }

        return double.IsFinite(aMin) && double.IsFinite(aMax) && aMax > aMin &&
               double.IsFinite(bMin) && double.IsFinite(bMax) && bMax > bMin &&
               double.IsFinite(uMin) && double.IsFinite(uMax) && uMax > uMin &&
               double.IsFinite(vMin) && double.IsFinite(vMax) && vMax > vMin;
    }

    internal static bool TryComputeDomainProjectionBounds(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        out double aMin,
        out double aMax,
        out double bMin,
        out double bMax,
        out double uMin,
        out double uMax,
        out double vMin,
        out double vMax)
    {
        aMin = double.PositiveInfinity;
        aMax = double.NegativeInfinity;
        bMin = double.PositiveInfinity;
        bMax = double.NegativeInfinity;
        uMin = double.PositiveInfinity;
        uMax = double.NegativeInfinity;
        vMin = double.PositiveInfinity;
        vMax = double.NegativeInfinity;

        double s0 = domain.DomainU.Min;
        double s1 = domain.DomainU.Max;
        double t0 = domain.DomainV.Min;
        double t1 = domain.DomainV.Max;
        if (!double.IsFinite(s0) || !double.IsFinite(s1) || !(s1 > s0) ||
            !double.IsFinite(t0) || !double.IsFinite(t1) || !(t1 > t0))
        {
            return false;
        }

        Span<Point2d> corners = stackalloc Point2d[]
        {
            new Point2d(s0, t0),
            new Point2d(s1, t0),
            new Point2d(s0, t1),
            new Point2d(s1, t1),
        };

        for (int i = 0; i < corners.Length; i++)
        {
            Point3d worldCorner = AlignedPlaneMapping.SurfaceUvToWorld(domain, corners[i]);
            (double a, double b) = mapping.WorldToProjectionPlane(placement, worldCorner);
            (double u, double v) = TextureGeometryMapping.PhysicalToTile(placement, a, b);
            if (!double.IsFinite(a) || !double.IsFinite(b) ||
                !double.IsFinite(u) || !double.IsFinite(v))
            {
                return false;
            }

            if (a < aMin) aMin = a;
            if (a > aMax) aMax = a;
            if (b < bMin) bMin = b;
            if (b > bMax) bMax = b;
            if (u < uMin) uMin = u;
            if (u > uMax) uMax = u;
            if (v < vMin) vMin = v;
            if (v > vMax) vMax = v;
        }

        return double.IsFinite(aMin) && double.IsFinite(aMax) && aMax > aMin &&
               double.IsFinite(bMin) && double.IsFinite(bMax) && bMax > bMin &&
               double.IsFinite(uMin) && double.IsFinite(uMax) && uMax > uMin &&
               double.IsFinite(vMin) && double.IsFinite(vMax) && vMax > vMin;
    }

    internal static string DescribePlanarDemandDecision(
        ReconciledDemandResult reconciled,
        double engineeringAllowanceMm,
        double allowanceModelUnits,
        in AlignedPlaneMapping mapping,
        int vertexCount,
        int faceCount,
        string modelUnits,
        string? contentIdentity,
        SourceTargetCoverage sourceCoverage,
        SourceTargetBasePointOffset basePointOffset,
        double requestedHeight,
        BlendedRefinementSummary? blendedSummary = null,
        bool isTrimmed = false,
        double? manualRequestedEdge = null,
        double? actualFinalMaxEdge = null,
        bool manualBudgetClamped = false,
        bool isExplicitAllowance = false)
    {
        DemandMeshResult demand = reconciled.Mesh;
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string identity = string.IsNullOrWhiteSpace(contentIdentity) ? "unavailable" : contentIdentity;
        string Number(double value) => value.ToString("R", CultureInfo.InvariantCulture);
        string Int(int value) => value.ToString(CultureInfo.InvariantCulture);

        DemandMeshMetrics m = demand.Metrics;
        ReconciledFamilyBreakdown b = reconciled.Breakdown;
        string familyText = reconciled.PrimaryFamily == DemandRegionFamily.Mixed
            ? FormattableString.Invariant(
                $"Mixed(iso={b.IsotropicPatchCount},dir={b.DirectionalPatchCount},2d={b.Structured2DPatchCount},seamSplits={b.StitchedSeamSplitCount})")
            : reconciled.PrimaryFamily.ToString();

        string planeOrientation = mapping.IsAxisAligned
            ? mapping.Axis.ToString()
            : FormattableString.Invariant($"tilted (dominant {mapping.Axis})");

        string domainKind = isTrimmed ? "trimmed" : "untrimmed";
        string decisionPrefix = DescribePlanarTargetModePrefix(manualRequestedEdge, units);
        string allowanceLabel = isExplicitAllowance ? "explicit" : "candidate";
        string decision = decisionPrefix + " routed single " + domainKind + " planar " + planeOrientation +
            " source through G2 unified demand reconciliation [" + familyText + "] (" + allowanceLabel + " " + Number(engineeringAllowanceMm) +
            " mm converted to " + Number(allowanceModelUnits) + " " + units + "; image identity " + identity +
            "): " + Int(m.MergedRegionCount) + " merged regions (" + Int(m.ConstantRegionCount) +
            " constant, " + Int(m.AffineRegionCount) + " affine, " + Int(m.LocalPolynomialRegionCount) +
            " local-polynomial, " + Int(m.UncertifiedRegionCount) + " uncertified), " +
            Int(m.InteriorTextureSitesOnCertifiedRegions) + " interior sites on certified regions, " +
            Int(m.TotalHaloTexelsScanned) + " halo texels scanned, clipped mesh " +
            Int(vertexCount) + " vertices / " + Int(faceCount) + " triangles" +
            (double.IsFinite(m.MaxCertifiedBoundMm) ? ", max certified bound " + Number(m.MaxCertifiedBoundMm) + " " + units : "") +
            ", G2 demand timing " + Number(m.TotalElapsedMs) + " ms.";

        if (blendedSummary is { } summary)
        {
            decision += FormattableString.Invariant(
                $" Tilted 3-chart blended refinement: {summary.InitialTriangleCount} -> {summary.FinalTriangleCount} triangles in {summary.PassesExecuted} pass(es) ({summary.CertifiedTriangleCount} certified, {summary.UncertifiedTriangleCount} uncertified, max observed residual {summary.MaxObservedResidualMm:R} {units}).");
        }

        return AppendPlanarDecisionSuffix(
            decision, manualRequestedEdge, actualFinalMaxEdge, manualBudgetClamped,
            sourceCoverage, basePointOffset, requestedHeight, units);
    }

    private static string DescribePlanarTargetModePrefix(double? manualRequestedEdge, string units) =>
        manualRequestedEdge is double req
            ? FormattableString.Invariant($"Manual Target Edge ({req:R} {units})")
            : "Auto Target Edge";

    internal static string AppendPlanarDecisionSuffix(
        string decision,
        double? manualRequestedEdge,
        double? actualFinalMaxEdge,
        bool manualBudgetClamped,
        SourceTargetCoverage sourceCoverage,
        SourceTargetBasePointOffset basePointOffset,
        double requestedHeight,
        string units)
    {
        if (manualRequestedEdge is double reqEdge)
        {
            string actualText = actualFinalMaxEdge is double a && double.IsFinite(a)
                ? FormattableString.Invariant($"{a:R} {units}")
                : "unavailable";
            string statusText = manualBudgetClamped ? "budget-clamped" : "honoured";
            decision += FormattableString.Invariant(
                $" Manual Target Edge {statusText}: requested {reqEdge:R} {units}, achieved final max edge {actualText}.");
        }

        if (DisplaceWholeCompute.DescribeSourceTargetCoverage(sourceCoverage) is { } coverageText)
        {
            decision += " " + coverageText;
        }

        if (DisplaceWholeCompute.DescribeSourceTargetBasePointOffset(basePointOffset, requestedHeight, units) is { } offsetText)
        {
            decision += " " + offsetText;
        }

        return decision;
    }

    internal static bool TryCombineMultiFaceUndisplacedMesh(
        PlanarBrepTopology topology,
        List<(Point3d P0, Point2d SurfaceUv)>[] vertsByFace,
        List<(int A, int B, int C)>[] trisByFace,
        out Mesh? mesh,
        out int[]? sourceFaces,
        out GeometrySourceSide[]? sourceSides,
        out Point2d[]? uvArray)
    {
        mesh = null;
        sourceFaces = null;
        sourceSides = null;
        uvArray = null;

        int totalVerts = 0;
        int totalTris = 0;
        for (int fi = 0; fi < topology.Faces.Length; fi++)
        {
            if (vertsByFace[fi].Count < 3 || trisByFace[fi].Count == 0 ||
                !HasValidPerFaceFloat32VerticesAndManifoldEdges(vertsByFace[fi], trisByFace[fi]))
            {
                return false;
            }

            totalVerts += vertsByFace[fi].Count;
            totalTris += trisByFace[fi].Count;
        }

        if (topology.Faces.Length == 0 || totalVerts < 3 || totalTris == 0) return false;
        Mesh candidate = new Mesh();
        try
        {
            candidate.Vertices.UseDoublePrecisionVertices = true;
            candidate.Vertices.Capacity = totalVerts;
            candidate.Faces.Capacity = totalTris;
            var uvs = new Point2d[totalVerts];
            var faceIndices = new int[totalTris];
            var sideArray = new GeometrySourceSide[totalTris];
            int vertWrite = 0, triWrite = 0;

            for (int fi = 0; fi < topology.Faces.Length; fi++)
            {
                int vertOffset = vertWrite;
                List<(Point3d P0, Point2d SurfaceUv)> fVerts = vertsByFace[fi];
                for (int vi = 0; vi < fVerts.Count; vi++)
                {
                    (Point3d p0, Point2d uv) = fVerts[vi];
                    if (!p0.IsValid || !double.IsFinite(p0.X) || !double.IsFinite(p0.Y) || !double.IsFinite(p0.Z) ||
                        !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                        return false;
                    candidate.Vertices.Add(p0.X, p0.Y, p0.Z);
                    uvs[vertWrite++] = uv;
                }

                List<(int A, int B, int C)> fTris = trisByFace[fi];
                PlanarBrepFaceTopology faceTopo = topology.Faces[fi];
                for (int ti = 0; ti < fTris.Count; ti++)
                {
                    (int a, int b, int c) = fTris[ti];
                    candidate.Faces.AddFace(a + vertOffset, b + vertOffset, c + vertOffset);
                    faceIndices[triWrite] = faceTopo.NativeFaceIndex;
                    sideArray[triWrite++] = faceTopo.Domain.ActualSide;
                }
            }

            candidate.FaceNormals.ComputeFaceNormals();
            candidate.Normals.ComputeNormals();
            if (candidate.Vertices.Count != totalVerts || candidate.Faces.Count != totalTris ||
                !candidate.IsValid || candidate.IsClosed != topology.IsClosed ||
                (topology.IsClosed && candidate.SolidOrientation() != 1) ||
                !(candidate.IsManifold() && candidate.IsOriented))
                return false;

            uvArray = uvs;
            sourceFaces = faceIndices;
            sourceSides = sideArray;
            mesh = candidate;
            candidate = null!;
            return true;
        }
        finally { candidate?.Dispose(); }
    }

    internal static bool HasValidPerFaceFloat32VerticesAndManifoldEdges(
        IReadOnlyList<(Point3d P0, Point2d SurfaceUv)> vertices,
        IReadOnlyList<(int A, int B, int C)> triangles)
    {
        if (vertices.Count < 3 || triangles.Count == 0 ||
            !PlanarManualSubdivider.AreAllVerticesReferenced(vertices.Count, triangles))
        {
            return false;
        }

        var seenFloat32 = new HashSet<(float X, float Y, float Z)>(vertices.Count);
        for (int vi = 0; vi < vertices.Count; vi++)
        {
            Point3d p = vertices[vi].P0;
            if (!seenFloat32.Add(((float)p.X, (float)p.Y, (float)p.Z)))
            {
                return false;
            }
        }

        var directedEdges = new HashSet<(int U, int V)>(triangles.Count * 3);
        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            if (!directedEdges.Add((a, b)) ||
                !directedEdges.Add((b, c)) ||
                !directedEdges.Add((c, a)))
            {
                return false;
            }
        }

        return true;
    }

    internal static string DescribeMultiFacePlanarDemandDecision(
        ReconciledDemandResult[] reconciledByFace,
        double engineeringAllowanceMm,
        double allowanceModelUnits,
        AlignedPlaneMapping[] mappings,
        int vertexCount,
        int faceCount,
        string modelUnits,
        string? contentIdentity,
        SourceTargetCoverage sourceCoverage,
        SourceTargetBasePointOffset basePointOffset,
        double requestedHeight,
        BlendedRefinementSummary?[] blendedByFace,
        bool isClosed,
        double? manualRequestedEdge = null,
        double? actualFinalMaxEdge = null,
        bool manualBudgetClamped = false,
        bool isExplicitAllowance = false)
    {
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string identity = string.IsNullOrWhiteSpace(contentIdentity) ? "unavailable" : contentIdentity;
        string Number(double value) => value.ToString("R", CultureInfo.InvariantCulture);
        string Int(int value) => value.ToString(CultureInfo.InvariantCulture);

        int totalMerged = 0, totalConst = 0, totalAff = 0, totalLocal = 0, totalUncert = 0;
        int totalSites = 0, totalHalo = 0, tiltedFaces = 0;
        double maxCert = 0.0, sumMs = 0.0;
        bool hasCert = false;
        bool allAxisAligned = true;

        for (int fi = 0; fi < reconciledByFace.Length; fi++)
        {
            if (!mappings[fi].IsAxisAligned)
            {
                allAxisAligned = false;
            }

            if (blendedByFace[fi] is not null)
            {
                tiltedFaces++;
            }

            DemandMeshMetrics m = reconciledByFace[fi].Mesh.Metrics;
            totalMerged += m.MergedRegionCount;
            totalConst += m.ConstantRegionCount;
            totalAff += m.AffineRegionCount;
            totalLocal += m.LocalPolynomialRegionCount;
            totalUncert += m.UncertifiedRegionCount;
            totalSites += m.InteriorTextureSitesOnCertifiedRegions;
            totalHalo += m.TotalHaloTexelsScanned;
            sumMs += m.TotalElapsedMs;
            if (double.IsFinite(m.MaxCertifiedBoundMm))
            {
                hasCert = true;
                if (m.MaxCertifiedBoundMm > maxCert) maxCert = m.MaxCertifiedBoundMm;
            }
        }

        string closureLabel = isClosed ? "closed" : "open";
        string orientationLabel = allAxisAligned ? "axis-aligned" : "tilted/arbitrary";
        string decisionPrefix = DescribePlanarTargetModePrefix(manualRequestedEdge, units);
        string allowanceLabel = isExplicitAllowance ? "explicit" : "candidate";
        string decision = decisionPrefix + " routed multi-face (" + Int(reconciledByFace.Length) + " faces) " +
            closureLabel + " planar " + orientationLabel +
            " source through G2 unified demand reconciliation (" + allowanceLabel + " " + Number(engineeringAllowanceMm) +
            " mm converted to " + Number(allowanceModelUnits) + " " + units + "; image identity " + identity +
            "): " + Int(totalMerged) + " merged regions (" + Int(totalConst) +
            " constant, " + Int(totalAff) + " affine, " + Int(totalLocal) +
            " local-polynomial, " + Int(totalUncert) + " uncertified), " +
            Int(totalSites) + " interior sites on certified regions, " +
            Int(totalHalo) + " halo texels scanned, clipped mesh " +
            Int(vertexCount) + " vertices / " + Int(faceCount) + " triangles" +
            (hasCert ? ", max certified bound " + Number(maxCert) + " " + units : "") +
            (tiltedFaces > 0 ? ", tilted blended faces " + Int(tiltedFaces) : "") +
            ", G2 demand timing " + Number(sumMs) + " ms.";

        return AppendPlanarDecisionSuffix(
            decision, manualRequestedEdge, actualFinalMaxEdge, manualBudgetClamped,
            sourceCoverage, basePointOffset, requestedHeight, units);
    }
}

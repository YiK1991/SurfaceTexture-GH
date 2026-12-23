using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Tilted-plane 3-chart blended error refinement using conformal Rivara longest-edge bisection.
/// </summary>
internal static class TiltedPlanarMeshRefiner
{
    internal const int MaxTiltedBisectionPasses = 24;

    internal static bool TryRefineTiltedMeshToBlendedAllowance(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        double absoluteTolerance,
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        int maxTriangles,
        out BlendedRefinementSummary summary,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>? canonicalSegments = null,
        AlignedPlaneMapping? canonicalMapping = null,
        PlanarBrepEdgeInfo[]? canonicalEdges = null,
        double[][]? canonicalEdgeCumS = null) =>
        TryRefineTiltedMeshToBlendedAllowanceCore(
            placement, domain, field, neutral, height, allowanceModelUnits, absoluteTolerance,
            vertices, triangles, maxTriangles, out summary, out _, null,
            canonicalSegments, canonicalMapping, canonicalEdges, canonicalEdgeCumS);

    internal static bool TryRefineTiltedMeshToBlendedAllowanceCore(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        double absoluteTolerance,
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        int maxTriangles,
        out BlendedRefinementSummary summary,
        out List<TiltedTriangleAssessment> assessments,
        List<bool>? preservedFlags = null,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>? canonicalSegments = null,
        AlignedPlaneMapping? canonicalMapping = null,
        PlanarBrepEdgeInfo[]? canonicalEdges = null,
        double[][]? canonicalEdgeCumS = null,
        DemandFieldIndex? precomputedIndex = null)
    {
        summary = default;
        assessments = new List<TiltedTriangleAssessment>();
        if (vertices.Count < 3 || triangles.Count == 0 || maxTriangles < 1)
        {
            return false;
        }

        int initialTriangles = triangles.Count;
        TextureField tex = field.ProcessedTexture;
        DemandFieldIndex fieldIndex = precomputedIndex ?? new DemandFieldIndex(tex);
        double minEdgeLength = ConformalPlanarEdgeBisector.ComputeSafeMinEdgeLength(vertices, absoluteTolerance);

        var vertSamples = new List<(SpatialProjectionCoordinates Coords, double TotalDisp)>(vertices.Count);
        for (int i = 0; i < vertices.Count; i++)
        {
            if (!PlanarTriangleErrorBounds.TrySampleBlendedAtPoint(placement, domain.UnitNormal, field, neutral, height, vertices[i].P0,
                    out SpatialProjectionCoordinates coords, out double disp))
            {
                return false;
            }

            vertSamples.Add((coords, disp));
        }

        assessments = new List<TiltedTriangleAssessment>(triangles.Count);
        for (int i = 0; i < triangles.Count; i++)
        {
            assessments.Add(default);
        }

        string? stopReason = null;
        int passesExecuted = 0;

        for (int pass = 0; pass < MaxTiltedBisectionPasses; pass++)
        {
            var uncertifiedSplittable = new List<(int TriIdx, (int Lo, int Hi) LongestEdge, double PriorityError)>();
            bool anyBlockedByMinEdge = false;
            var triLongestEdges = new (int Lo, int Hi)[triangles.Count];

            for (int ti = 0; ti < triangles.Count; ti++)
            {
                ((int Lo, int Hi) longestEdge, double longestLenSq) =
                    ConformalPlanarEdgeBisector.FindCanonicalLongestEdge(vertices, triangles[ti]);
                triLongestEdges[ti] = longestEdge;

                TiltedTriangleAssessment a = assessments[ti];
                if (!a.Assessed)
                {
                    if (!PlanarTriangleErrorBounds.TryAssessTiltedTriangleBlendedError(
                            placement, domain.UnitNormal, field, fieldIndex, neutral, height, allowanceModelUnits,
                            vertices, vertSamples, triangles[ti], computeBoundIfObservedPasses: true, out a))
                    {
                        return false;
                    }

                    assessments[ti] = a;
                }

                if (!a.Certified)
                {
                    if (longestLenSq > minEdgeLength * minEdgeLength)
                    {
                        double priority = double.IsFinite(a.BoundMm) ? Math.Max(a.ObservedMm, a.BoundMm) : Math.Max(a.ObservedMm, allowanceModelUnits);
                        uncertifiedSplittable.Add((ti, longestEdge, priority));
                    }
                    else
                    {
                        anyBlockedByMinEdge = true;
                    }
                }
            }

            if (uncertifiedSplittable.Count == 0)
            {
                if (anyBlockedByMinEdge)
                {
                    stopReason = "minimum edge tolerance reached";
                }

                break;
            }

            if (triangles.Count >= maxTriangles)
            {
                stopReason = "triangle budget reached";
                break;
            }

            var seedEdges = new List<(int Lo, int Hi)>(uncertifiedSplittable.Count);
            if (triangles.Count + uncertifiedSplittable.Count <= maxTriangles)
            {
                for (int i = 0; i < uncertifiedSplittable.Count; i++)
                {
                    seedEdges.Add(uncertifiedSplittable[i].LongestEdge);
                }
            }
            else
            {
                uncertifiedSplittable.Sort(static (x, y) => y.PriorityError.CompareTo(x.PriorityError));
                int capSeeds = Math.Max(1, (maxTriangles - triangles.Count) / 2);
                for (int i = 0; i < Math.Min(capSeeds, uncertifiedSplittable.Count); i++)
                {
                    seedEdges.Add(uncertifiedSplittable[i].LongestEdge);
                }
            }

            if (!ConformalPlanarEdgeBisector.TrySplitSelectedEdgesConformal(
                    domain, vertices, triangles, triLongestEdges, seedEdges, maxTriangles,
                    preservedFlags, assessments, canonicalSegments, canonicalMapping, canonicalEdges, canonicalEdgeCumS,
                    out int firstNewVert, out bool stoppedByBudget))
            {
                return false;
            }

            if (stoppedByBudget)
            {
                stopReason = "triangle budget reached";
                break;
            }

            for (int vi = firstNewVert; vi < vertices.Count; vi++)
            {
                if (!PlanarTriangleErrorBounds.TrySampleBlendedAtPoint(placement, domain.UnitNormal, field, neutral, height, vertices[vi].P0,
                        out SpatialProjectionCoordinates midCoords, out double midDisp))
                {
                    return false;
                }

                vertSamples.Add((midCoords, midDisp));
            }

            passesExecuted++;
        }

        int certifiedCount = 0;
        int uncertifiedCount = 0;
        int aboveThresholdCount = 0;
        double maxObservedMm = 0.0;
        double maxCertifiedBoundMm = 0.0;
        double maxErrorOrBoundMm = 0.0;

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            TiltedTriangleAssessment a = assessments[ti];
            if (!a.Assessed)
            {
                if (!PlanarTriangleErrorBounds.TryAssessTiltedTriangleBlendedError(
                        placement, domain.UnitNormal, field, fieldIndex, neutral, height, allowanceModelUnits,
                        vertices, vertSamples, triangles[ti], computeBoundIfObservedPasses: true, out a))
                {
                    return false;
                }

                assessments[ti] = a;
            }

            if (a.ObservedMm > maxObservedMm)
            {
                maxObservedMm = a.ObservedMm;
            }

            if (a.Certified)
            {
                certifiedCount++;
                if (a.BoundMm > maxCertifiedBoundMm)
                {
                    maxCertifiedBoundMm = a.BoundMm;
                }

                if (a.BoundMm > maxErrorOrBoundMm)
                {
                    maxErrorOrBoundMm = a.BoundMm;
                }
            }
            else
            {
                uncertifiedCount++;
                if (a.ObservedMm > allowanceModelUnits || (double.IsFinite(a.BoundMm) && a.BoundMm > allowanceModelUnits))
                {
                    aboveThresholdCount++;
                }

                double triErr = double.IsFinite(a.BoundMm) ? Math.Max(a.ObservedMm, a.BoundMm) : a.ObservedMm;
                if (triErr > maxErrorOrBoundMm)
                {
                    maxErrorOrBoundMm = triErr;
                }
            }
        }

        if (uncertifiedCount > 0 && stopReason is null)
        {
            stopReason = passesExecuted >= MaxTiltedBisectionPasses
                ? "maximum bisection passes reached"
                : "refinement budget reached";
        }

        summary = new BlendedRefinementSummary(
            InitialTriangleCount: initialTriangles,
            FinalTriangleCount: triangles.Count,
            PassesExecuted: passesExecuted,
            CertifiedTriangleCount: certifiedCount,
            UncertifiedTriangleCount: uncertifiedCount,
            AboveThresholdTriangleCount: aboveThresholdCount,
            MaxObservedResidualMm: maxObservedMm,
            MaxCertifiedBoundMm: certifiedCount > 0 ? maxCertifiedBoundMm : null,
            MaxErrorOrBoundMm: maxErrorOrBoundMm,
            StopReason: stopReason);
        return true;
    }
}

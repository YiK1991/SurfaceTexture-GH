using System;
using System.Collections.Generic;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Root probe initialization and sign-branch region splitting for barycentric coverage.</summary>
internal static class DisplaceTriangleBoundRunner
{
    internal static bool Run(DisplaceTriangleBoundSolver.BoundState s, out DisplaceSpatialFeatureResult.CoverageRow? row)
    {
        row = null;
        s.MaximumObservedResidual = -1.0;
        s.MaximumWitness = null;
        var root = new DisplaceQuality.CoveragePoint[3];
        if (!DisplaceTriangleBoundSolver.TryMake(s, 1.0, 0.0, 0.0, default(SpatialProjectionBranchSigns), out root[0]) ||
            !DisplaceTriangleBoundSolver.TryMake(s, 0.0, 1.0, 0.0, default(SpatialProjectionBranchSigns), out root[1]) ||
            !DisplaceTriangleBoundSolver.TryMake(s, 0.0, 0.0, 1.0, default(SpatialProjectionBranchSigns), out root[2]))
        {
            s.LocalFailure = "BarycentricProjectionFailed";
            return false;
        }

        (double A, double B, double C, string Name)[] rootProbes =
        {
            (1.0, 0.0, 0.0, "A"), (0.0, 1.0, 0.0, "B"), (0.0, 0.0, 1.0, "C"),
            (0.5, 0.5, 0.0, "AB"), (0.0, 0.5, 0.5, "BC"),
            (0.5, 0.0, 0.5, "CA"), (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, "Centroid")
        };
        foreach (var probe in rootProbes)
        {
            if (!DisplaceTriangleBoundSolver.TryMake(s, probe.A, probe.B, probe.C, default(SpatialProjectionBranchSigns),
                    out DisplaceQuality.CoveragePoint point) ||
                !DisplaceTriangleBoundVisit.Observe(s, point, "Root" + probe.Name))
            {
                s.LocalFailure ??= "BarycentricRootWitnessFailed";
                return false;
            }
        }
        var regions = new List<(DisplaceQuality.CoveragePoint[] Points, int Count, SpatialProjectionBranchSigns Branch)>
        {
            (root, 3, default(SpatialProjectionBranchSigns))
        };
        for (int component = 0; component < 3; component++)
        {
            var split = new List<(DisplaceQuality.CoveragePoint[] Points, int Count, SpatialProjectionBranchSigns Branch)>();
            foreach (var region in regions)
            {
                double minimum = double.PositiveInfinity;
                double maximum = double.NegativeInfinity;
                for (int index = 0; index < region.Count; index++)
                {
                    double value = DisplaceTriangleBoundSolver.ClipCoordinateValue(region.Points[index], component);
                    minimum = Math.Min(minimum, value);
                    maximum = Math.Max(maximum, value);
                }

                if (minimum < 0.0 && maximum > 0.0)
                {
                    var positiveBranch = DisplaceTriangleBoundSolver.BranchAt(region.Branch, component, 1);
                    var negativeBranch = DisplaceTriangleBoundSolver.BranchAt(region.Branch, component, -1);
                    var positive = new DisplaceQuality.CoveragePoint[32];
                    var negative = new DisplaceQuality.CoveragePoint[32];
                    if (!DisplaceTriangleBoundClip.Clip(s, region.Points, region.Count, positive, component, 0.0, true, positiveBranch,
                            out int positiveCount) ||
                        !DisplaceTriangleBoundClip.Clip(s, region.Points, region.Count, negative, component, 0.0, false, negativeBranch,
                            out int negativeCount))
                    {
                        return false;
                    }

                    s.PositiveClippedPolygonVertexCount = Math.Max(
                        s.PositiveClippedPolygonVertexCount, positiveCount);
                    s.NegativeClippedPolygonVertexCount = Math.Max(
                        s.NegativeClippedPolygonVertexCount, negativeCount);

                    // A side clipped down to fewer than three vertices encloses no area: it can carry no coverage
                    // and needs no bound, so it is dropped instead of aborting the other side. Aborting here
                    // withheld refinement for every covered facet, which the publish-plus-report policy forbids:
                    // a local gap in one facet must not decide the whole pass.
                    // A side holding a non-finite coordinate is a broken projection, not a sliver: it must fail
                    // the pass rather than be dropped as if it simply carried no area.
                    if (!DisplacePartitionMath.PartitionSideIsFinite(positive, positiveCount) ||
                        !DisplacePartitionMath.PartitionSideIsFinite(negative, negativeCount))
                    {
                        s.LocalFailure = "BarycentricPartitionNonFinite";
                        return false;
                    }

                    string? positiveFailure = positiveCount < 3
                        ? "PartitionSideWithoutArea"
                        : DisplacePartitionMath.BarycentricPartitionAreaFailure(positive, positiveCount);
                    string? negativeFailure = negativeCount < 3
                        ? "PartitionSideWithoutArea"
                        : DisplacePartitionMath.BarycentricPartitionAreaFailure(negative, negativeCount);

                    if (positiveFailure is not null && negativeFailure is not null)
                    {
                        // Both sides carry no area, so the region itself is degenerate: that is a real
                        // failure and the detail names which side and why.
                        s.LocalFailure = DisplacePartitionMath.BarycentricPartitionAreaFailure(region.Points, region.Count) is null
                            ? "MixedSignPartitionClipUnrepresentable"
                            : DisplaceTriangleBoundSolver.PartitionFailureDetail(s, positiveFailure, "positive", positive, positiveCount,
                                region.Points, region.Count, component);
                        return false;
                    }

                    if (positiveFailure is null)
                    {
                        split.Add((positive, positiveCount, positiveBranch));
                    }

                    if (negativeFailure is null)
                    {
                        split.Add((negative, negativeCount, negativeBranch));
                    }
                }
                else
                {
                    // The axis never strictly crosses zero, so every vertex reaches it from one side only and
                    // the region takes that side's mirror as a fixed branch. Leaving it unpartitioned would
                    // mirror the zero-normal vertices positively while the negative vertices mirror negatively,
                    // so the chart would still jump inside the region (the reviewed n_y = (-0.7071, 0, 0) case).
                    // An all-zero axis is sign-free: it takes the deterministic positive branch and contributes
                    // zero blend weight, so its chart equals the production chart for every vertex.
                    SpatialProjectionBranchSigns stableBranch =
                        region.Branch.WithStableAxis(component, minimum, maximum);

                    // The region's stored points were projected against the branch they entered with, so an
                    // axis fixed only now leaves them on the old per-point chart. Re-project them onto the
                    // fixed branch, because the first cell clip and the V row range below read these stored
                    // coordinates: with a rotated placement Place's V depends on the mirrored first argument,
                    // so an un-re-projected zero-touching vertex would feed its per-point V and under-cover.
                    for (int index = 0; index < region.Count; index++)
                    {
                        DisplaceQuality.CoveragePoint point = region.Points[index];
                        double normalLength = point.RawNormal.Length;
                        if (!double.IsFinite(normalLength) || normalLength <= 0.0 ||
                            !DisplacePartitionMath.TrySelectRegionChart(
                                s.Spatial.Placement,
                                point.MappingPoint.X, point.MappingPoint.Y, point.MappingPoint.Z,
                                point.RawNormal.X / normalLength,
                                point.RawNormal.Y / normalLength,
                                point.RawNormal.Z / normalLength,
                                point.CoverageCoordinates,
                                stableBranch,
                                out SpatialProjectionCoordinates coverage))
                        {
                            s.LocalFailure = "CoverageBranchProjectionFailed";
                            return false;
                        }

                        region.Points[index] = point.WithCoverageCoordinates(coverage);
                    }

                    split.Add((region.Points, region.Count, stableBranch));
                }
            }

            regions = split;
        }

        long initialCellsVisited = s.TotalCellsVisited;
        long initialCandidateCells = s.TotalCandidateCells;
        return DisplaceTriangleBoundVisit.RunVisit(s, regions, out row);
    }
}

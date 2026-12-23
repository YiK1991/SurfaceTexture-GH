using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Witness mark insertion and connected-facet propagation for W5 planning.</summary>
internal static class DisplaceNextPassMarks
{
    internal static bool TryAddWitnessMark(DisplaceNextPassPlanner.PlanState s, 
            W5FacetKey facetKey,
            Point3d q,
            bool supportMark,
            int distinctCandidateWitnessCount = 1,
            double[]? knownParentLambda = null)
        {
            if (!s.FaceVertices.TryGetValue(facetKey, out W5PlanVertex[]? parent) ||
                parent is null || !s.RowsByFacet.TryGetValue(facetKey, out var parentRow))
            {
                s.PlanningFailure = W5PlanningFailure.FeatureCoverageMissing;
                return false;
            }

            double la;
            double lb;
            double lc;
            if (knownParentLambda is { Length: 3 } knownLambda &&
                knownLambda.All(double.IsFinite))
            {
                la = knownLambda[0];
                lb = knownLambda[1];
                lc = knownLambda[2];
            }
            else if (knownParentLambda is not null ||
                !DisplaceFacetTrial.TryBarycentric(parent[0].World, parent[1].World, parent[2].World, q,
                    out la, out lb, out lc))
            {
                s.PlanningFailure = W5PlanningFailure.UnqualifiedProjection;
                return false;
            }

            double lambdaScale = 1.0 + Math.Abs(la) + Math.Abs(lb) + Math.Abs(lc);
            double lambdaTolerance = 256.0 * 1.1102230246251565e-16 * lambdaScale;
            var parentLambda = new[] { la, lb, lc };
            s.Diagnostic.SetContext(FormattableString.Invariant(
                $"witness facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; q=({q.X:R},{q.Y:R},{q.Z:R}); lambda=[{la:R},{lb:R},{lc:R}]; lambdaTolerance={lambdaTolerance:R}; supportMark={supportMark}; distinctCandidateWitnessCount={distinctCandidateWitnessCount}"));
            if (!DisplaceSourceEdgeValidation.TrySnapNearZeroSourceEdgeLambda(s.CurrentUndisplacedMesh, facetKey.FaceIndex,
                    facetKey.FacetIdentity,
                    parentLambda, lambdaTolerance, out _, s.Diagnostic))
            {
                s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                return false;
            }

            if (Math.Abs(parentLambda.Sum() - 1.0) > lambdaTolerance * 4.0)
            {
                s.PlanningFailure = W5PlanningFailure.UnqualifiedProjection;
                return false;
            }

            int zeroCount = parentLambda.Count(value => value == 0.0);
            int zero = zeroCount == 1 ? Array.FindIndex(parentLambda, value => value == 0.0) : -1;
            int firstCorner = zeroCount == 1 ? (zero + 1) % 3 : -1;
            int secondCorner = zeroCount == 1 ? (zero + 2) % 3 : -1;
            double edgeParameter = double.NaN;
            if (zeroCount == 1)
            {
                double edgeWeight = parentLambda[firstCorner] + parentLambda[secondCorner];
                edgeParameter = parentLambda[secondCorner] / edgeWeight;
                if (!double.IsFinite(edgeParameter) || edgeParameter <= 0.0 || edgeParameter >= 1.0)
                {
                    s.Diagnostic.Record(FormattableString.Invariant(
                        $"TryAddWitnessMark edge-parameter predicate failed: finite(t) && 0 < t < 1; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeCorners=[{firstCorner},{secondCorner}]; edgeLambdas=[{parentLambda[firstCorner]:R},{parentLambda[secondCorner]:R}]; edgeWeight={edgeWeight:R}; t={edgeParameter:R}; threshold=(0,1)"));
                    s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                    return false;
                }

                parentLambda[zero] = 0.0;
                parentLambda[firstCorner] = 1.0 - edgeParameter;
                parentLambda[secondCorner] = edgeParameter;
            }

            if (zeroCount == 3 || (zeroCount == 2 && !supportMark))
            {
                s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                return false;
            }

            if (!DisplaceSourceEdgeValidation.TryComposeOriginalLambda(parentLambda, parent, out double[] originalLambda) ||
                !DisplaceNextPassPlanner.TryProvenance(s, facetKey, parentLambda, out int? sourceFaceIndex, out Point2d? sourceUv))
            {
                s.PlanningFailure = W5PlanningFailure.InvalidSource;
                return false;
            }

            if (zeroCount == 1)
            {
                q = new Point3d(
                    (parent[0].World.X * parentLambda[0]) +
                    (parent[1].World.X * parentLambda[1]) +
                    (parent[2].World.X * parentLambda[2]),
                    (parent[0].World.Y * parentLambda[0]) +
                    (parent[1].World.Y * parentLambda[1]) +
                    (parent[2].World.Y * parentLambda[2]),
                    (parent[0].World.Z * parentLambda[0]) +
                    (parent[1].World.Z * parentLambda[1]) +
                    (parent[2].World.Z * parentLambda[2]));
                if (!DisplaceFacetMetrics.IsFinite(q))
                {
                    s.PlanningFailure = W5PlanningFailure.InvalidSource;
                    return false;
                }
            }

            if (zeroCount == 0)
            {
                double interiorWorldScale = Math.Max(
                    parent[0].World.DistanceTo(parent[1].World),
                    Math.Max(parent[1].World.DistanceTo(parent[2].World),
                        parent[2].World.DistanceTo(parent[0].World)));
                double interiorDuplicateTolerance = lambdaTolerance * interiorWorldScale;
                if (s.InteriorMarks.Any(mark => mark.ParentCurrentFace == facetKey.FaceIndex &&
                        mark.W7FacetIdentity == facetKey.FacetIdentity &&
                        mark.SourceMaterialPoint.DistanceTo(q) <= interiorDuplicateTolerance) ||
                    s.EdgeMarks.Any(mark => mark.SourceMaterialPoint.DistanceTo(q) <= interiorDuplicateTolerance))
                {
                    s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                    return false;
                }

                s.InteriorMarks.Add(new W5InteriorMark(
                    facetKey.FaceIndex, s.OriginalFaceByCurrent[facetKey.FaceIndex], facetKey.FacetIdentity,
                    q, originalLambda, parentLambda, sourceFaceIndex, sourceUv));
                List<W5PlanTriangle>? candidateChildren = BuildChildren(s, facetKey);
                if (candidateChildren is null)
                {
                    s.InteriorMarks.RemoveAt(s.InteriorMarks.Count - 1);
                    return false;
                }

                Point3d facetA = parent[0].World;
                Point3d facetB = parent[1].World;
                Point3d facetC = parent[2].World;
                if (!DisplaceFacetTrial.TryGetChildDomainCoordinateTolerance(facetA, facetB, facetC,
                        s.NumericalMargin, out double coordinateTolerance))
                {
                    s.InteriorMarks.RemoveAt(s.InteriorMarks.Count - 1);
                    s.Diagnostic.Record(FormattableString.Invariant(
                        $"TryAddWitnessMark child-area tolerance predicate failed: finite(coordinateTolerance); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; witnessLambda=[{la:R},{lb:R},{lc:R}]; numericalMargin={s.NumericalMargin:R}"));
                    s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                    return false;
                }

                double minimumChildArea = double.PositiveInfinity;
                int minimumChildIndex = -1;
                for (int childIndex = 0; childIndex < candidateChildren.Count; childIndex++)
                {
                    W5PlanTriangle child = candidateChildren[childIndex];
                    double[] first = child.Vertices[0].ParentLambda;
                    double[] second = child.Vertices[1].ParentLambda;
                    double[] third = child.Vertices[2].ParentLambda;
                    if (first.Length != 3 || second.Length != 3 || third.Length != 3)
                    {
                        s.InteriorMarks.RemoveAt(s.InteriorMarks.Count - 1);
                        s.PlanningFailure = W5PlanningFailure.UnqualifiedProjection;
                        return false;
                    }

                    double area = ((second[1] - first[1]) * (third[2] - first[2])) -
                        ((second[2] - first[2]) * (third[1] - first[1]));
                    if (!double.IsFinite(area) || area <= 0.0)
                    {
                        s.InteriorMarks.RemoveAt(s.InteriorMarks.Count - 1);
                        s.Diagnostic.SetContext(FormattableString.Invariant(
                            $"witness facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; child={childIndex}; childArea={area:R}; coordinateTolerance={coordinateTolerance:R}"));
                        s.Diagnostic.Record("TryAddWitnessMark child-area orientation predicate failed: finite(area) && area > 0");
                        s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                        return false;
                    }

                    if (area < minimumChildArea)
                    {
                        minimumChildArea = area;
                        minimumChildIndex = childIndex;
                    }
                }

                if (minimumChildArea <= coordinateTolerance)
                {
                    s.InteriorMarks.RemoveAt(s.InteriorMarks.Count - 1);
                    s.Diagnostic.SetContext(FormattableString.Invariant(
                        $"witness facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; q=({q.X:R},{q.Y:R},{q.Z:R}); lambda=[{la:R},{lb:R},{lc:R}]; lambdaTolerance={lambdaTolerance:R}; supportMark={supportMark}; distinctCandidateWitnessCount={distinctCandidateWitnessCount}"));
                    s.Diagnostic.Record(FormattableString.Invariant(
                        $"TryAddWitnessMark child-area candidate predicate failed: finite(area) && area > coordinateTolerance; candidate is skipped before trial selection; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; minimumChildIndex={minimumChildIndex}; minimumChildArea={minimumChildArea:R}; coordinateTolerance={coordinateTolerance:R}; witnessLambda=[{la:R},{lb:R},{lc:R}]; threshold=same as TryProveChildDomainCoverage"));
                    s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                    return false;
                }

                if (!DisplaceNextPassPlanner.AddAffectedFaceFacets(s, facetKey.FaceIndex))
                {
                    s.PlanningFailure = W5PlanningFailure.FeatureCoverageMissing;
                    return false;
                }

                s.PlanningFailure = W5PlanningFailure.None;
                return true;
            }

            bool facetAlreadyMarked =
                s.EdgeMarks.Any(mark => mark.ParentCurrentFace == facetKey.FaceIndex &&
                    mark.W7FacetIdentity == facetKey.FacetIdentity) ||
                s.InteriorMarks.Any(mark => mark.ParentCurrentFace == facetKey.FaceIndex &&
                    mark.W7FacetIdentity == facetKey.FacetIdentity);
            double parentWorldScale = Math.Max(
                parent[0].World.DistanceTo(parent[1].World),
                Math.Max(parent[1].World.DistanceTo(parent[2].World),
                    parent[2].World.DistanceTo(parent[0].World)));
            double duplicateTolerance = lambdaTolerance * parentWorldScale;
            if (supportMark || facetAlreadyMarked ||
                s.EdgeMarks.Any(mark => mark.SourceMaterialPoint.DistanceTo(q) <= duplicateTolerance))
            {
                s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                return false;
            }

            int[] actualCorners = parent.Select(vertex => vertex.VertexToken).ToArray();
            int vertexA = actualCorners[firstCorner];
            int vertexB = actualCorners[secondCorner];
            double t = edgeParameter;
            s.Diagnostic.SetContext(FormattableString.Invariant(
                $"edge-witness facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeCornerIndices=[{firstCorner},{secondCorner}]; edgeMeshVertexIndices=[{vertexA},{vertexB}]; edgeTopologyIndices=[{s.CurrentUndisplacedMesh.TopologyVertices.TopologyVertexIndex(vertexA)},{s.CurrentUndisplacedMesh.TopologyVertices.TopologyVertexIndex(vertexB)}]; t={t:R}; threshold=(0,1)"));
            if (!double.IsFinite(t) || t <= 0.0 || t >= 1.0)
            {
                s.Diagnostic.Record(FormattableString.Invariant(
                    $"TryAddWitnessMark shared-edge parameter predicate failed: finite(t) && 0 < t < 1; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeCornerIndices=[{firstCorner},{secondCorner}]; edgeMeshVertexIndices=[{vertexA},{vertexB}]; t={t:R}; threshold=(0,1)"));
                s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                return false;
            }

            int edgeVertexLow = Math.Min(vertexA, vertexB);
            int edgeVertexHigh = Math.Max(vertexA, vertexB);
            if (s.EdgeMarks.Any(mark => Math.Min(mark.VertexA, mark.VertexB) == edgeVertexLow &&
                    Math.Max(mark.VertexA, mark.VertexB) == edgeVertexHigh))
            {
                s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                return false;
            }

            if (!DisplaceSourceEdgeValidation.TryValidateFacetEdgeIncidence(s.CurrentUndisplacedMesh, facetKey, vertexA, vertexB,
                    out W5FacetKey[] connectedFacets, s.Diagnostic))
            {
                s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                return false;
            }

            s.EdgeMarks.Add(new W5EdgeMark(
                facetKey.FaceIndex, vertexA, vertexB, t, q, s.OriginalFaceByCurrent[facetKey.FaceIndex],
                facetKey.FacetIdentity, originalLambda, parentLambda, sourceFaceIndex, sourceUv));
            foreach (W5FacetKey connectedFacet in connectedFacets)
            {
                if (!DisplaceNextPassPlanner.AddAffectedFaceFacets(s, connectedFacet.FaceIndex))
                {
                    s.PlanningFailure = W5PlanningFailure.FeatureCoverageMissing;
                    return false;
                }
            }

            s.PlanningFailure = W5PlanningFailure.None;
            return true;
        }

    internal static List<W5PlanTriangle>? BuildChildren(DisplaceNextPassPlanner.PlanState s, W5FacetKey facetKey)
        {
            W5PlanVertex[] parent = s.FaceVertices[facetKey];
            var leaves = new List<W5PlanTriangle>();
            var facetTokens = parent.Select(vertex => vertex.VertexToken).ToArray();
            var matchingEdge = s.EdgeMarks.FirstOrDefault(mark => facetTokens.Contains(mark.VertexA) &&
                facetTokens.Contains(mark.VertexB));
            if (matchingEdge is null)
            {
                leaves.Add(new W5PlanTriangle(parent[0], parent[1], parent[2], "root"));
            }
            else
            {
                int edgeA = Array.FindIndex(parent, vertex => vertex.VertexToken == matchingEdge.VertexA);
                int edgeB = Array.FindIndex(parent, vertex => vertex.VertexToken == matchingEdge.VertexB);
                if (edgeA < 0 || edgeB < 0)
                {
                    s.Diagnostic.Record($"BuildChildren edge endpoint predicate failed: edgeA >= 0 && edgeB >= 0; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; adjacentFacet={matchingEdge.ParentCurrentFace}/{matchingEdge.W7FacetIdentity}; edgeVertexTokens=[{matchingEdge.VertexA},{matchingEdge.VertexB}]; localEdgeIndices=[{edgeA},{edgeB}]");
                    s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                    return null;
                }

                int expectedOpposite = 3 - edgeA - edgeB;
                double[] localLambda = new double[3];
                double edgeParameter = matchingEdge.T;
                if (expectedOpposite < 0 || expectedOpposite > 2 ||
                    !double.IsFinite(edgeParameter) || edgeParameter <= 0.0 || edgeParameter >= 1.0)
                {
                    s.Diagnostic.Record(FormattableString.Invariant(
                        $"BuildChildren split-edge predicate failed: 0 <= expectedOpposite <= 2 && finite(t) && 0 < t < 1; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeLocalIndices=[{edgeA},{edgeB}]; expectedOpposite={expectedOpposite}; edgeVertexTokens=[{matchingEdge.VertexA},{matchingEdge.VertexB}]; t={edgeParameter:R}; threshold=local index 0..2 and t in (0,1)"));
                    s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                    return null;
                }

                localLambda[edgeA] = 1.0 - edgeParameter;
                localLambda[edgeB] = edgeParameter;

                if (!DisplaceSourceEdgeValidation.TryComposeOriginalLambda(localLambda, parent, out double[] originalLambda) ||
                    !DisplaceNextPassPlanner.TryProvenance(s, facetKey, localLambda, out int? markSourceFace, out Point2d? markUv))
                {
                    s.PlanningFailure = W5PlanningFailure.InvalidSource;
                    return null;
                }

                var markVertex = new W5PlanVertex(
                    matchingEdge.SourceMaterialPoint, localLambda, originalLambda, markUv,
                    s.CurrentUndisplacedMesh.Vertices.Count + s.EdgeMarks.IndexOf(matchingEdge));
                int opposite = 3 - edgeA - edgeB;
                if (opposite < 0 || opposite > 2)
                {
                    s.Diagnostic.Record($"BuildChildren opposite-corner predicate failed: 0 <= opposite <= 2; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeLocalIndices=[{edgeA},{edgeB}]; opposite={opposite}; edgeVertexTokens=[{matchingEdge.VertexA},{matchingEdge.VertexB}]; threshold=0..2");
                    s.PlanningFailure = W5PlanningFailure.UnsafeAdjacency;
                    return null;
                }

                // Keep the child winding of the original +Z facet for each of its three possible split edges.
                if ((edgeA == 0 && edgeB == 1) || (edgeA == 1 && edgeB == 0))
                {
                    leaves.Add(new W5PlanTriangle(parent[0], markVertex, parent[2], "edge-0-a"));
                    leaves.Add(new W5PlanTriangle(markVertex, parent[1], parent[2], "edge-0-b"));
                }
                else if ((edgeA == 1 && edgeB == 2) || (edgeA == 2 && edgeB == 1))
                {
                    leaves.Add(new W5PlanTriangle(parent[1], markVertex, parent[0], "edge-1-a"));
                    leaves.Add(new W5PlanTriangle(markVertex, parent[2], parent[0], "edge-1-b"));
                }
                else
                {
                    leaves.Add(new W5PlanTriangle(parent[2], markVertex, parent[1], "edge-2-a"));
                    leaves.Add(new W5PlanTriangle(markVertex, parent[0], parent[1], "edge-2-b"));
                }
            }

            foreach (W5InteriorMark mark in s.InteriorMarks.Where(item =>
                         item.ParentCurrentFace == facetKey.FaceIndex && item.W7FacetIdentity == facetKey.FacetIdentity))
            {
                var next = new List<W5PlanTriangle>(leaves.Count + 2);
                bool inserted = false;
                foreach (W5PlanTriangle leaf in leaves)
                {
                    if (!DisplaceFacetTrial.TryBarycentric(leaf.Vertices[0].World, leaf.Vertices[1].World,
                            leaf.Vertices[2].World, mark.SourceMaterialPoint,
                            out double la, out double lb, out double lc))
                    {
                        s.PlanningFailure = W5PlanningFailure.UnqualifiedProjection;
                        return null;
                    }

                    double lambdaScale = 1.0 + Math.Abs(la) + Math.Abs(lb) + Math.Abs(lc);
                    double lambdaTolerance = 256.0 * 1.1102230246251565e-16 * lambdaScale;
                    bool nearLeaf = la >= -lambdaTolerance && lb >= -lambdaTolerance &&
                        lc >= -lambdaTolerance;
                    if (nearLeaf && (la <= lambdaTolerance || lb <= lambdaTolerance ||
                            lc <= lambdaTolerance))
                    {
                        s.Diagnostic.Record(FormattableString.Invariant(
                            $"BuildChildren interior-mark leaf-boundary predicate failed: point is inside/on leaf and any barycentric component <= lambdaTolerance; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; leaf={leaf.Path}; mark={string.Join(",", mark.ParentLambda.Select(value => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture)))}; leafLambda=[{la:R},{lb:R},{lc:R}]; lambdaTolerance={lambdaTolerance:R}; threshold=all leaf 位 >= -tol and each must be > tol"));
                        s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                        return null;
                    }

                    if (la > lambdaTolerance && lb > lambdaTolerance && lc > lambdaTolerance)
                    {
                        var point = new W5PlanVertex(mark.SourceMaterialPoint, mark.ParentLambda.ToArray(),
                            mark.OriginalLambda.ToArray(), mark.SourceUv, s.CurrentUndisplacedMesh.Vertices.Count +
                            s.EdgeMarks.Count + s.InteriorMarks.IndexOf(mark));
                        next.Add(new W5PlanTriangle(leaf.Vertices[0], leaf.Vertices[1], point,
                            leaf.Path + "/a"));
                        next.Add(new W5PlanTriangle(leaf.Vertices[1], leaf.Vertices[2], point,
                            leaf.Path + "/b"));
                        next.Add(new W5PlanTriangle(leaf.Vertices[2], leaf.Vertices[0], point,
                            leaf.Path + "/c"));
                        inserted = true;
                    }
                    else
                    {
                        next.Add(leaf);
                    }
                }

                if (!inserted)
                {
                    s.PlanningFailure = W5PlanningFailure.NoGeometricProgress;
                    return null;
                }

                leaves = next;
            }

            return leaves;
        }
}

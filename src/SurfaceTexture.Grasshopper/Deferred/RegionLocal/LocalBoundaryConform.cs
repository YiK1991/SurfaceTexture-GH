using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Text.Json;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using SurfaceTexture.Grasshopper.Application;

namespace SurfaceTexture.Grasshopper.Host;

internal enum BoundaryConformRoute
{
    NotQualified,
    NoChange,
    C1,
    C2
}

/// <summary>One solve-local source-t certificate and the Rhino-native C1 route decision.</summary>
internal static class LocalBoundaryConform
{
    private const int MaxSubdivisionDepth = 28;
    private const int MaxCertifiedChildren = 500000;

    internal static bool TryPrepareCertifiedSegments(
        GeometryItemResult prepared,
        Mesh currentMesh,
        RegionDefinition definition,
        ResolvedRegion region,
        out CertifiedInterval[] segments,
        out string failure)
    {
        segments = Array.Empty<CertifiedInterval>();
        failure = string.Empty;
        if (prepared is null || currentMesh is null || !currentMesh.IsValid ||
            region.FaceMembership.Count != currentMesh.Faces.Count)
        {
            failure = "mode=unknown,constraint=-1,step/loop=-1,hit=membership-or-mesh-invalid";
            return false;
        }

        var output = new List<CertifiedInterval>();
        var faceHits = new HashSet<int>();
        var sharedEvents = new List<SharedSourceEvent>();
        var childCount = 0;
        try
        {
            var hasCrossed = false;
            var hasFaceInterior = false;
            var hasNativeAnchor = false;
            var hasUnsupportedHit = false;
            foreach (var membership in region.FaceMembership)
            {
                hasCrossed |= membership == RegionMembership.Crossed;
            }

            foreach (var component in region.BoundaryComponents)
            {
                foreach (var hit in component.Hits)
                {
                    hasFaceInterior |= hit.Kind == RegionBoundaryHitKind.FaceInterior;
                    hasNativeAnchor |= hit.Kind == RegionBoundaryHitKind.ExistingVertex ||
                                       hit.Kind == RegionBoundaryHitKind.TopologyEdgeInterior;
                    hasUnsupportedHit |= hit.Kind != RegionBoundaryHitKind.FaceInterior &&
                                         hit.Kind != RegionBoundaryHitKind.ExistingVertex &&
                                         hit.Kind != RegionBoundaryHitKind.TopologyEdgeInterior;
                }
            }

            if (!hasCrossed && !hasFaceInterior && !hasUnsupportedHit &&
                (hasNativeAnchor || region.BoundaryComponents.Count == 0))
            {
                // W7's native edge/vertex anchors already lie on current topology: this is H0.
                return true;
            }

            if (prepared.DocumentSettings is not { } settings ||
                !double.IsFinite(settings.AbsoluteTolerance) || settings.AbsoluteTolerance <= 0.0 ||
                prepared.SourceEvaluationMap is not { } sourceMap ||
                sourceMap.SourceFaceIndexByMeshFace.Count != currentMesh.Faces.Count ||
                sourceMap.SurfaceParameterByMeshVertex.Count != currentMesh.Vertices.Count)
            {
                failure = Location(definition.Mode, -1, -1, -1,
                    "missing-source-chart-or-owning-tolerance");
                return false;
            }

            foreach (var component in region.BoundaryComponents)
            {
                foreach (var hit in component.Hits)
                {
                    if (hit.Kind == RegionBoundaryHitKind.FaceInterior)
                    {
                        continue;
                    }

                    if (!TryValidateCertifiedAnchor(definition, prepared, currentMesh, region,
                            component, hit, out var anchorEvent, out failure) ||
                        !MergeSharedEvent(definition.Mode, sharedEvents, anchorEvent,
                            settings.AbsoluteTolerance, out failure))
                    {
                        DisposeIntervals(output);
                        return false;
                    }
                }
            }

            foreach (var component in region.BoundaryComponents)
            {
                foreach (var hit in component.Hits)
                {
                    if (hit.Kind != RegionBoundaryHitKind.FaceInterior)
                    {
                        continue;
                    }

                    Curve sourceCurve = null!;
                    var constraintIndex = hit.SourceStepIndex;
                    var sourceFaceIndex = -1;
                    var expectedEntry = hit.EntryPoint;
                    var expectedExit = hit.ExitPoint;
                    var ownsCurve = false;
                    if (definition.Mode == RegionDefinitionMode.Area)
                    {
                        ownsCurve = true;
                        if (!TryReadAreaSource(
                                definition, prepared, currentMesh, hit, out sourceCurve,
                                out constraintIndex, out sourceFaceIndex,
                                out expectedEntry, out expectedExit, out failure))
                        {
                            DisposeIntervals(output);
                            return false;
                        }
                    }
                    else if (definition.Mode == RegionDefinitionMode.Boundary)
                    {
                        if (!TryReadBoundarySource(
                                definition, prepared, currentMesh, hit, out sourceCurve,
                                out constraintIndex, out sourceFaceIndex,
                                out expectedEntry, out expectedExit, out failure))
                        {
                            DisposeIntervals(output);
                            return false;
                        }
                    }
                    else
                    {
                        DisposeIntervals(output);
                        failure = Location(definition.Mode, -1, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "source-mode-is-unknown");
                        return false;
                    }

                    try
                    {
                        if (sourceCurve is null || hit.FaceIndex < 0 || hit.FaceIndex >= currentMesh.Faces.Count ||
                            !double.IsFinite(hit.EntryParameter) || !double.IsFinite(hit.ExitParameter) ||
                            !sourceCurve.Domain.IncludesParameter(hit.EntryParameter) ||
                            !sourceCurve.Domain.IncludesParameter(hit.ExitParameter) ||
                            !TryReadChart(currentMesh, sourceMap, definition.Mode, hit.FaceIndex,
                                sourceFaceIndex, sourceCurve, hit.EntryParameter,
                                hit.ExitParameter,
                                out var chart, out failure))
                        {
                            DisposeIntervals(output);
                            if (string.IsNullOrEmpty(failure))
                            {
                                failure = Location(definition.Mode, constraintIndex,
                                    hit.SourceStepIndex, hit.SourceSpanIndex, "invalid-source-domain-or-face");
                            }

                            return false;
                        }

                        if (!TryPointOnParent(sourceCurve, chart, definition.Mode, hit.EntryParameter,
                                settings.AbsoluteTolerance,
                                out var entry, out _) ||
                            !TryPointOnParent(sourceCurve, chart, definition.Mode, hit.ExitParameter,
                                settings.AbsoluteTolerance,
                                out var exit, out _) ||
                            entry.DistanceTo(expectedEntry) > settings.AbsoluteTolerance ||
                            exit.DistanceTo(expectedExit) > settings.AbsoluteTolerance)
                        {
                            DisposeIntervals(output);
                            failure = Location(definition.Mode, constraintIndex,
                                hit.SourceStepIndex, hit.SourceSpanIndex,
                                "source-endpoint-does-not-match-W7-chart; t0=" + hit.EntryParameter +
                                ",t1=" + hit.ExitParameter + ",expectedEntry=" + expectedEntry +
                                ",expectedExit=" + expectedExit);
                            return false;
                        }

                        if (!TryAppendInterval(
                                definition.Mode, constraintIndex, hit.SourceStepIndex, hit.SourceSpanIndex,
                                sourceFaceIndex, hit.FaceIndex, sourceCurve, chart,
                                hit.EntryParameter, hit.ExitParameter,
                                settings.AbsoluteTolerance,
                                ref childCount,
                                sharedEvents,
                                output, out failure))
                        {
                            DisposeIntervals(output);
                            return false;
                        }

                        faceHits.Add(hit.FaceIndex);
                    }
                    finally
                    {
                        if (ownsCurve)
                        {
                            sourceCurve.Dispose();
                        }
                    }
                }
            }

            for (var faceIndex = 0; faceIndex < region.FaceMembership.Count; faceIndex++)
            {
                if (region.FaceMembership[faceIndex] == RegionMembership.Crossed && !faceHits.Contains(faceIndex))
                {
                    DisposeIntervals(output);
                    failure = Location(definition.Mode, -1, -1, -1,
                        "Crossed-face-has-no-source-backed-FaceInterior:" + faceIndex);
                    return false;
                }
            }

            segments = output.ToArray();
            return true;
        }
        catch (Exception error)
        {
            DisposeIntervals(output);
            segments = Array.Empty<CertifiedInterval>();
            failure = "mode=" + definition.Mode + ",constraint=-1,step/loop=-1,hit=exception:" + error.GetType().Name;
            return false;
        }
    }

    internal static BoundaryConformRoute TryQualifyC1(
        Mesh currentPrivateMesh,
        IReadOnlyList<CertifiedInterval> certifiedSegments,
        double absoluteTolerance,
        out Mesh[] pieces,
        out string failure)
    {
        pieces = Array.Empty<Mesh>();
        failure = string.Empty;
        if (currentPrivateMesh is null || certifiedSegments is null ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            failure = "C1 input contract invalid";
            return BoundaryConformRoute.NotQualified;
        }

        try
        {
            var curves = new PolylineCurve[certifiedSegments.Count];
            for (var index = 0; index < curves.Length; index++)
            {
                curves[index] = certifiedSegments[index].Polyline;
            }

            var split = currentPrivateMesh.SplitWithProjectedPolylines(curves, absoluteTolerance);
            if (split is null)
            {
                failure = "C1_NATIVE_FAIL: returned null Mesh[]";
                return BoundaryConformRoute.C2;
            }

            pieces = split;
            var hasInvalidPiece = split.Length == 0;
            foreach (var piece in split)
            {
                hasInvalidPiece |= piece is null || !piece.IsValid ||
                                   piece.Vertices.Count == 0 || piece.Faces.Count == 0;
            }

            if (hasInvalidPiece)
            {
                failure = "C1_NATIVE_FAIL: Mesh[] is empty or contains an invalid/empty piece";
                return BoundaryConformRoute.C2;
            }

            // Mesh[] is only a geometry observation. Rhino does not expose the explicit birth relation
            // required to promote any returned piece to a source-qualified C1 result.
            failure = "C1_GEOMETRY_OBSERVED; C1_NATIVE_FAIL: no explicit birth";
            return BoundaryConformRoute.C2;
        }
        catch (Exception error)
        {
            failure = "C1 native call failed:" + error.GetType().Name;
            return BoundaryConformRoute.C2;
        }
    }

    /// <summary>
    /// Builds one detached C2 candidate from W1's source/facet certificates. The input and its
    /// sidecar are read-only; a failed operation disposes the whole private candidate.
    /// </summary>
    internal static bool TryMaterializeC2(
        Mesh source,
        BrepSourceEvaluationMap sourceMap,
        IReadOnlyList<CertifiedInterval> certifiedIntervals,
        IReadOnlyList<RegionBoundaryComponent>? boundaryComponents,
        RegionBoundaryDefinition? boundary,
        double absoluteTolerance,
        out Mesh? conformed,
        out BrepSourceEvaluationMap? conformedSourceMap,
        out C2IntervalFact[] intervalFacts,
        out string failure)
    {
        conformed = null;
        conformedSourceMap = null;
        intervalFacts = Array.Empty<C2IntervalFact>();
        failure = string.Empty;
        if (source is null || sourceMap is null || certifiedIntervals is null || certifiedIntervals.Count == 0 ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0 || !source.IsValid ||
            sourceMap.SourceFaceIndexByMeshFace.Count != source.Faces.Count ||
            sourceMap.SurfaceParameterByMeshVertex.Count != source.Vertices.Count)
        {
            failure = "C2 input mesh, source map, intervals, or owning tolerance are invalid";
            return false;
        }

        uint sourceCrc;
        try
        {
            sourceCrc = source.DataCRC(0);
        }
        catch (Exception error)
        {
            failure = "C2 input DataCRC failed:" + error.GetType().Name;
            return false;
        }

        var candidate = source.DuplicateMesh();
        if (candidate is null || ReferenceEquals(candidate, source))
        {
            candidate?.Dispose();
            failure = "C2 could not create one detached private candidate";
            return false;
        }

        var sourceFaces = sourceMap.SourceFaceIndexByMeshFace.ToList();
        var parentFacets = new List<int>(source.Faces.Count);
        for (var faceIndex = 0; faceIndex < source.Faces.Count; faceIndex++)
        {
            var face = source.Faces.GetFace(faceIndex);
            parentFacets.Add(face.IsTriangle ? faceIndex * 2 : -1);
        }

        var vertexUvs = sourceMap.SurfaceParameterByMeshVertex.ToList();
        var originalCharts = new Dictionary<int, FaceChart>();
        var originalFacetVertices = new Dictionary<int, int[]>();
        var factsByInterval = new C2IntervalFact[certifiedIntervals.Count];
        var hasFactByInterval = new bool[certifiedIntervals.Count];
        var endpointVertices = new Dictionary<string, int>(StringComparer.Ordinal);
        var endpointFacts = new Dictionary<string, (Point3d World, Point2d Uv, FaceChart Chart,
            double WorldBound)>(StringComparer.Ordinal);
        var originalEdgeEvents = new Dictionary<int, List<C2EdgeEvent>>();
        try
        {
            // Freeze the exact original parent-facet chart before any private topology mutation.
            foreach (var interval in certifiedIntervals)
            {
                if (!TryBuildOriginalFacetChart(source, sourceMap, interval.ParentFacet,
                        out var chart, out var vertices, out failure))
                {
                    throw new C2AbortException(failure);
                }

                originalCharts[interval.ParentFacet] = chart;
                originalFacetVertices[interval.ParentFacet] = vertices;
            }

            // Keep immutable original charts available for every face SplitEdge can rebind,
            // including the other incident parent facet of a shared native edge.
            for (var faceIndex = 0; faceIndex < source.Faces.Count; faceIndex++)
            {
                var face = source.Faces.GetFace(faceIndex);
                var facets = face.IsQuad ? new[] { 0, 1 } : new[] { 0 };
                foreach (var facet in facets)
                {
                    var parentFacet = faceIndex * 2 + facet;
                    if (originalCharts.ContainsKey(parentFacet) ||
                        !TryBuildOriginalFacetChart(source, sourceMap, parentFacet,
                            out var chart, out _, out _))
                    {
                        continue;
                    }

                    originalCharts[parentFacet] = chart;
                }
            }

            // A raw Rhino SplitEdge mutates both incident sides. Materialize only the selected
            // Quads and the one-hop Quad neighbors proven by the original W7 edge-anchor facts.
            if (!TryBuildC2QuadMaterializationSet(source, sourceMap, certifiedIntervals,
                    boundaryComponents, originalCharts, absoluteTolerance,
                    out var quadFacesToMaterialize, out failure))
            {
                throw new C2AbortException(failure);
            }

            // A W7-selected Quad diagonal, and only a certified one-hop incident Quad diagonal,
            // becomes real topology before any edge or corridor work.
            foreach (var parentFace in quadFacesToMaterialize)
            {
                var face = candidate.Faces.GetFace(parentFace);
                if (!face.IsQuad)
                {
                    continue;
                }

                var ac = candidate.Vertices.Point3dAt(face.A).DistanceTo(candidate.Vertices.Point3dAt(face.C));
                var bd = candidate.Vertices.Point3dAt(face.B).DistanceTo(candidate.Vertices.Point3dAt(face.D));
                if (!double.IsFinite(ac) || !double.IsFinite(bd) || ac <= 0.0 || bd <= 0.0)
                {
                    throw new C2AbortException("C2 cannot materialize an invalid source Quad diagonal");
                }

                var first = ac <= bd
                    ? new MeshFace(face.A, face.B, face.C)
                    : new MeshFace(face.B, face.C, face.D);
                var second = ac <= bd
                    ? new MeshFace(face.A, face.C, face.D)
                    : new MeshFace(face.B, face.D, face.A);
                var firstFacet = parentFace * 2;
                var secondFacet = parentFace * 2 + 1;
                if (!originalCharts.TryGetValue(firstFacet, out var firstChart) || !firstChart.IsValid ||
                    !originalCharts.TryGetValue(secondFacet, out var secondChart) || !secondChart.IsValid ||
                    firstChart.SourceFace != sourceFaces[parentFace] ||
                    secondChart.SourceFace != sourceFaces[parentFace])
                {
                    throw new C2AbortException(
                        "C2 required original W7 Quad facet charts are invalid or have different SourceFace owners");
                }

                if (!candidate.Faces.SetFace(parentFace, first))
                {
                    throw new C2AbortException("C2 Rhino Faces.SetFace failed while materializing the W7 Quad diagonal");
                }

                var secondIndex = candidate.Faces.AddFace(second);
                if (secondIndex < 0)
                {
                    throw new C2AbortException("C2 Rhino Faces.AddFace failed while materializing the W7 Quad diagonal");
                }

                var sourceFace = sourceFaces[parentFace];
                sourceFaces.Add(sourceFace);
                parentFacets[parentFace] = parentFace * 2;
                parentFacets.Add(parentFace * 2 + 1);
                if (secondIndex != sourceFaces.Count - 1 || secondIndex != parentFacets.Count - 1)
                {
                    throw new C2AbortException("C2 Quad face ancestry did not append as one native descendant");
                }
            }

            // Choose a stable chord mutation order from each immutable parent facet's barycentric
            // endpoints. Source t remains attached to its own Step/Span and is never compared
            // across those domains; original-edge events are separately ordered by finite e below.
            var intervalMutationOrder = Enumerable.Range(0, certifiedIntervals.Count)
                .Select(index =>
                {
                    var interval = certifiedIntervals[index];
                    var chart = originalCharts[interval.ParentFacet];
                    if (interval.Polyline is null || interval.Polyline.PointCount != 2 ||
                        !chart.TryBarycentricWorldWithinTolerance(interval.Polyline.Point(0), absoluteTolerance,
                            out var startBarycentric, out _, out _, out _) ||
                        !chart.TryBarycentricWorldWithinTolerance(
                            interval.Polyline.Point(interval.Polyline.PointCount - 1), absoluteTolerance,
                            out var endBarycentric, out _, out _, out _))
                    {
                        throw new C2AbortException(
                            "C2 original facet chord endpoints cannot be deterministically ordered in parent barycentric space");
                    }

                    var startFirst = startBarycentric.X < endBarycentric.X ||
                        (startBarycentric.X == endBarycentric.X && startBarycentric.Y <= endBarycentric.Y);
                    var first = startFirst ? startBarycentric : endBarycentric;
                    var second = startFirst ? endBarycentric : startBarycentric;
                    return (Index: index, ParentFacet: interval.ParentFacet,
                        MinU: first.X, MinV: first.Y, MaxU: second.X, MaxV: second.Y,
                        interval.Constraint, interval.Step, interval.Span, interval.SourceFace);
                })
                .OrderBy(item => item.ParentFacet)
                .ThenBy(item => item.MinU).ThenBy(item => item.MinV)
                .ThenBy(item => item.MaxU).ThenBy(item => item.MaxV)
                .ThenBy(item => item.Constraint).ThenBy(item => item.Step)
                .ThenBy(item => item.Span).ThenBy(item => item.SourceFace)
                .ToArray();

            foreach (var orderedInterval in intervalMutationOrder)
            {
                var intervalIndex = orderedInterval.Index;
                var interval = certifiedIntervals[intervalIndex];
                var polyline = interval.Polyline;
                if (polyline is null || polyline.PointCount != 2 || !double.IsFinite(interval.Start) ||
                    !double.IsFinite(interval.End) || interval.Start == interval.End ||
                    !double.IsFinite(interval.WorldBound) || interval.WorldBound < 0.0 ||
                    interval.WorldBound > absoluteTolerance || !interval.SourceUvStart.IsValid ||
                    !interval.SourceUvEnd.IsValid || interval.SourceFace < 0 ||
                    interval.ParentFacet / 2 < 0 || interval.ParentFacet / 2 >= source.Faces.Count)
                {
                    throw new C2AbortException("C2 W1 interval identity, finite chord, UV, or WorldBound is invalid");
                }

                foreach (var isStart in new[] { true, false })
                {
                    var parameter = isStart ? interval.Start : interval.End;
                    var world = polyline.Point(isStart ? 0 : polyline.PointCount - 1);
                    var uv = isStart ? interval.SourceUvStart : interval.SourceUvEnd;
                    var sourceVisitKey = C2SourceVisitKey(interval, parameter);
                    var key = C2EventKey(interval, parameter);
                    if (endpointFacts.TryGetValue(sourceVisitKey, out var prior))
                    {
                        var priorWorldDelta = prior.World.DistanceTo(world);
                        if (!double.IsFinite(priorWorldDelta) || priorWorldDelta > absoluteTolerance ||
                            !prior.Chart.TrySourceUvAtWorld(prior.Uv, world, prior.WorldBound,
                                prior.World, priorWorldDelta, absoluteTolerance, out _) ||
                            !originalCharts[interval.ParentFacet].TrySourceUvAtWorld(uv, world,
                                interval.WorldBound, world, 0.0, absoluteTolerance, out _))
                        {
                            throw new C2AbortException("C2 exact Step/Span/raw-t event has non-equivalent source World locus or UV birth");
                        }

                        continue;
                    }

                    endpointFacts.Add(sourceVisitKey,
                        (world, uv, originalCharts[interval.ParentFacet], interval.WorldBound));
                    if (TryFindOriginalNativeEdge(source, interval.ParentFacet / 2, world,
                            absoluteTolerance, out var edgeIndex, out var edgeParameter, out failure))
                    {
                        if (!originalEdgeEvents.TryGetValue(edgeIndex, out var edgeEvents))
                        {
                            edgeEvents = new List<C2EdgeEvent>();
                            originalEdgeEvents.Add(edgeIndex, edgeEvents);
                        }

                        edgeEvents.Add(new C2EdgeEvent(key, interval.Constraint, interval.ParentFacet, interval.SourceFace,
                            interval.Step, interval.Span, parameter, world, uv, interval.WorldBound, edgeParameter));
                    }
                    else if (!string.IsNullOrEmpty(failure))
                    {
                        throw new C2AbortException(failure);
                    }
                }
            }

            foreach (var edgeGroup in originalEdgeEvents.OrderBy(pair => pair.Key))
            {
                var ordered = edgeGroup.Value.OrderBy(item => item.OriginalEdgeParameter).ToArray();
                for (var index = 1; index < ordered.Length; index++)
                {
                    if (ordered[index - 1].OriginalEdgeParameter == ordered[index].OriginalEdgeParameter &&
                        ordered[index - 1].EventKey != ordered[index].EventKey &&
                        !(ordered[index - 1].Constraint == ordered[index].Constraint &&
                          ordered[index - 1].Step == ordered[index].Step &&
                          ordered[index - 1].Span == ordered[index].Span &&
                          ordered[index - 1].Parameter == ordered[index].Parameter &&
                          ordered[index - 1].World.DistanceTo(ordered[index].World) <= absoluteTolerance) &&
                        !IsCertifiedAdjacentSourceStepJunction(boundary, ordered[index - 1], ordered[index],
                            ordered.Length, absoluteTolerance) &&
                        !(boundary is null && IsCertifiedC2SameSourceOneUlpFacetEvent(source, sourceMap,
                            originalCharts, ordered[index - 1], ordered[index], edgeGroup.Key, ordered,
                            absoluteTolerance)))
                    {
                        throw new C2AbortException("C2 distinct source events coincide on one original native edge; " +
                            "first=" + ordered[index - 1].EventKey + ",e=" + ordered[index - 1].OriginalEdgeParameter +
                            ",second=" + ordered[index].EventKey + ",e=" + ordered[index].OriginalEdgeParameter);
                    }
                }

                foreach (var edgeEvent in ordered)
                {
                    if (!endpointVertices.TryGetValue(edgeEvent.EventKey, out _) &&
                        !TryEnsureC2Vertex(candidate, sourceFaces, parentFacets, vertexUvs,
                            edgeEvent.ParentFacet, edgeEvent.SourceFace, originalCharts[edgeEvent.ParentFacet],
                            originalCharts,
                            edgeEvent.World, edgeEvent.SourceUv,
                            edgeEvent.WorldBound, absoluteTolerance, endpointVertices, null, edgeEvent.EventKey, out failure))
                    {
                        throw new C2AbortException(failure);
                    }
                }
            }

            foreach (var orderedInterval in intervalMutationOrder)
            {
                var intervalIndex = orderedInterval.Index;
                var interval = certifiedIntervals[intervalIndex];
                var key0 = C2EventKey(interval, interval.Start);
                var key1 = C2EventKey(interval, interval.End);
                if (!endpointVertices.ContainsKey(key0) &&
                    !TryEnsureC2Vertex(candidate, sourceFaces, parentFacets, vertexUvs,
                        interval.ParentFacet, interval.SourceFace, originalCharts[interval.ParentFacet],
                        originalCharts,
                        interval.Polyline.Point(0),
                        interval.SourceUvStart, interval.WorldBound, absoluteTolerance, endpointVertices,
                        new C2SourcePathWitness(interval.Polyline.Point(0),
                            interval.Polyline.Point(interval.Polyline.PointCount - 1), interval.WorldBound),
                        key0, out failure))
                {
                    throw new C2AbortException(failure);
                }

                if (!endpointVertices.ContainsKey(key1) &&
                    !TryEnsureC2Vertex(candidate, sourceFaces, parentFacets, vertexUvs,
                        interval.ParentFacet, interval.SourceFace, originalCharts[interval.ParentFacet],
                        originalCharts,
                        interval.Polyline.Point(interval.Polyline.PointCount - 1), interval.SourceUvEnd,
                        interval.WorldBound, absoluteTolerance, endpointVertices,
                        new C2SourcePathWitness(interval.Polyline.Point(0),
                            interval.Polyline.Point(interval.Polyline.PointCount - 1), interval.WorldBound),
                        key1, out failure))
                {
                    throw new C2AbortException(failure);
                }

                var startVertex = endpointVertices[key0];
                var endVertex = endpointVertices[key1];
                if (startVertex == endVertex)
                {
                    throw new C2AbortException("C2 original W1 interval collapses to one current Mesh vertex");
                }

                var rejectedNativePathBound = double.NaN;
                if (TryFindCompleteNativeEdgePath(candidate, parentFacets, interval.ParentFacet,
                        startVertex, endVertex, interval.Polyline.Point(0),
                        interval.Polyline.Point(interval.Polyline.PointCount - 1), absoluteTolerance,
                        out var existingPath, out failure))
                {
                    var existingWorldBound = interval.WorldBound + existingPath.MaxWorldDeviation;
                    if (double.IsFinite(existingWorldBound) && existingWorldBound <= absoluteTolerance)
                    {
                        factsByInterval[intervalIndex] = new C2IntervalFact(interval.Step, interval.Span,
                            interval.Start, interval.End, interval.ParentFacet, existingWorldBound,
                            existingPath.EdgeCount, existingPath.EdgeIncidence, true, true, true,
                            "H0 existing complete native edge path");
                        hasFactByInterval[intervalIndex] = true;
                        continue;
                    }

                    // A topologically complete path is NO_CHANGE only when the actual current
                    // vertices also satisfy the full certified facet-chord bound. Otherwise H2
                    // may replace that local corridor with the exact certified chord.
                    rejectedNativePathBound = existingWorldBound;
                }

                if (!string.IsNullOrEmpty(failure))
                {
                    throw new C2AbortException(failure);
                }

                if (!TryInsertC2Chord(candidate, sourceFaces, parentFacets, vertexUvs,
                        originalCharts[interval.ParentFacet], interval.ParentFacet,
                        startVertex, endVertex, interval.Polyline.Point(0),
                        interval.Polyline.Point(interval.Polyline.PointCount - 1),
                        absoluteTolerance, out var nativePath, out failure))
                {
                    if (double.IsFinite(rejectedNativePathBound))
                    {
                        failure = "C2 H0 native path exceeds the combined facet-chord WorldBound=" +
                            rejectedNativePathBound + "; H2 local chord failed: " + failure;
                    }

                    throw new C2AbortException(failure);
                }

                var combinedWorldBound = interval.WorldBound + nativePath.MaxWorldDeviation;
                if (!double.IsFinite(combinedWorldBound) || combinedWorldBound > absoluteTolerance ||
                    nativePath.EdgeCount <= 0 || nativePath.EdgeIncidence != 2)
                {
                    throw new C2AbortException("C2 final facet-chord WorldBound or native edge incidence failed; " +
                        (double.IsFinite(rejectedNativePathBound)
                            ? "priorH0Bound=" + rejectedNativePathBound + "," : string.Empty) +
                        "w1=" + interval.WorldBound + ",pathDelta=" + nativePath.MaxWorldDeviation +
                        ",combined=" + combinedWorldBound + ",tolerance=" + absoluteTolerance +
                        ",edges=" + nativePath.EdgeCount + ",incidence=" + nativePath.EdgeIncidence);
                }

                factsByInterval[intervalIndex] = new C2IntervalFact(interval.Step, interval.Span,
                    interval.Start, interval.End, interval.ParentFacet, combinedWorldBound,
                    nativePath.EdgeCount, nativePath.EdgeIncidence, true, true, true,
                    "H2 local two-bank triangulation");
                hasFactByInterval[intervalIndex] = true;
            }

            if (hasFactByInterval.Any(hasFact => !hasFact))
            {
                throw new C2AbortException("C2 did not produce one final interval fact for every original W1 certificate");
            }

            if (!TryValidateAllC2IntervalsFinal(candidate, sourceFaces, parentFacets, vertexUvs,
                    certifiedIntervals, originalCharts, endpointVertices, absoluteTolerance,
                    factsByInterval, out failure))
            {
                throw new C2AbortException(failure);
            }

            var endpointWorldBounds = new Dictionary<int, double>();
            foreach (var interval in certifiedIntervals)
            {
                foreach (var (parameter, key) in new[]
                         {
                             (interval.Start, C2EventKey(interval, interval.Start)),
                             (interval.End, C2EventKey(interval, interval.End)),
                         })
                {
                    if (!double.IsFinite(parameter) || !double.IsFinite(interval.WorldBound) ||
                        interval.WorldBound < 0.0 || !endpointVertices.TryGetValue(key, out var vertex))
                    {
                        throw new C2AbortException("C2 facet-coverage endpoint is missing its certified W1 WorldBound birth");
                    }

                    if (!endpointWorldBounds.TryGetValue(vertex, out var priorBound) ||
                        interval.WorldBound > priorBound)
                    {
                        endpointWorldBounds[vertex] = interval.WorldBound;
                    }
                }
            }

            if (!TryValidateC2OriginalFacetCoverageFinal(source, sourceMap, candidate,
                    sourceFaces, parentFacets, vertexUvs, endpointWorldBounds,
                    originalCharts, absoluteTolerance, out failure))
            {
                throw new C2AbortException("C2 original physical-facet coverage: " + failure);
            }

            if (candidate.Faces.Count < source.Faces.Count || vertexUvs.Count != candidate.Vertices.Count ||
                sourceFaces.Count != candidate.Faces.Count || parentFacets.Count != candidate.Faces.Count)
            {
                throw new C2AbortException("C2 candidate lost source faces, shells, or source-UV birth alignment");
            }

            uint sourceCrcAfter;
            try
            {
                sourceCrcAfter = source.DataCRC(0);
            }
            catch (Exception error)
            {
                throw new C2AbortException("C2 input DataCRC recheck failed:" + error.GetType().Name);
            }

            if (sourceCrcAfter != sourceCrc)
            {
                throw new C2AbortException("C2 original input Mesh changed during detached candidate construction");
            }

            // W2-V V1-S read-only publication gate: the coverage proof above may class a child under a
            // sibling facet in its own local grouping; the published CandidateBirth must instead carry the
            // written ParentFacet the child's own actual SourceUV/World corners embed in. Reject here, before
            // any C2CandidateBirthSnapshot publication, so CP0/CP1 never receive a label the immutable
            // original chart does not prove.
            if (!TryValidateC2ParentFacetPublication(source, sourceMap, candidate, sourceFaces,
                    parentFacets, vertexUvs, originalCharts, out failure))
            {
                throw new C2AbortException(failure);
            }

            var candidateBirth = new C2CandidateBirthSnapshot(candidate, sourceFaces, parentFacets, vertexUvs);
            for (var index = 0; index < factsByInterval.Length; index++)
            {
                if (factsByInterval[index].NativePath.Count != factsByInterval[index].EdgeCount)
                {
                    throw new C2AbortException("C2 CP0 handoff is missing the final verified directed native edge path");
                }

                factsByInterval[index] = factsByInterval[index].WithCandidateBirth(candidateBirth);
            }

            var finalMap = new BrepSourceEvaluationMap(sourceFaces.ToArray(), vertexUvs.ToArray());
            foreach (var fact in factsByInterval)
            {
                if (!fact.CompleteCandidate || fact.WorldBound > absoluteTolerance || fact.EdgeIncidence != 2)
                {
                    throw new C2AbortException("C2 final interval facts are incomplete or exceed owning tolerance");
                }
            }

            conformed = candidate;
            conformedSourceMap = finalMap;
            intervalFacts = factsByInterval;
            return true;
        }
        catch (C2AbortException error)
        {
            candidate.Dispose();
            failure = error.Message;
            return false;
        }
        catch (Exception error)
        {
            candidate.Dispose();
            failure = "C2 candidate construction exception:" + error.GetType().Name;
            return false;
        }
    }

    internal readonly struct C2IntervalFact
    {
        internal C2IntervalFact(int step, int span, double start, double end, int parentFacet,
            double worldBound, int edgeCount, int edgeIncidence, bool sourceUvBirth,
            bool allPiecesAndShellsRetained, bool completeCandidate, string outcome)
        {
            Step = step;
            Span = span;
            Start = start;
            End = end;
            ParentFacet = parentFacet;
            WorldBound = worldBound;
            EdgeCount = edgeCount;
            EdgeIncidence = edgeIncidence;
            SourceUvBirth = sourceUvBirth;
            AllPiecesAndShellsRetained = allPiecesAndShellsRetained;
            CompleteCandidate = completeCandidate;
            Outcome = outcome;
            Constraint = -1;
            Mode = RegionDefinitionMode.Area;
            SourceFace = -1;
            SourceUvStart = SourceUvEnd = Point2d.Unset;
            WorldStart = WorldEnd = Point3d.Unset;
            StartActualVertex = EndActualVertex = -1;
            OriginalWorldBound = double.NaN;
            FinalNativeDelta = double.NaN;
            NativePath = Array.Empty<C2NativeEdge>();
            CandidateBirth = null;
        }

        internal C2IntervalFact(CertifiedInterval interval, double worldBound, C2NativePath path,
            int startActualVertex, int endActualVertex)
            : this(interval.Step, interval.Span, interval.Start, interval.End, interval.ParentFacet,
                worldBound, path.EdgeCount, path.EdgeIncidence, true, true, true,
                "Final H0/H1/H2 native edge path reverified on current topology")
        {
            Constraint = interval.Constraint;
            Mode = interval.Mode;
            SourceFace = interval.SourceFace;
            SourceUvStart = interval.SourceUvStart;
            SourceUvEnd = interval.SourceUvEnd;
            WorldStart = interval.Polyline.Point(0);
            WorldEnd = interval.Polyline.Point(interval.Polyline.PointCount - 1);
            OriginalWorldBound = interval.WorldBound;
            FinalNativeDelta = path.MaxWorldDeviation;
            NativePath = Array.AsReadOnly(path.Edges.ToArray());
            StartActualVertex = startActualVertex;
            EndActualVertex = endActualVertex;
        }

        private C2IntervalFact(C2IntervalFact source, C2CandidateBirthSnapshot candidateBirth)
            : this(source.Step, source.Span, source.Start, source.End, source.ParentFacet,
                source.WorldBound, source.EdgeCount, source.EdgeIncidence, source.SourceUvBirth,
                source.AllPiecesAndShellsRetained, source.CompleteCandidate, source.Outcome)
        {
            Constraint = source.Constraint;
            Mode = source.Mode;
            SourceFace = source.SourceFace;
            SourceUvStart = source.SourceUvStart;
            SourceUvEnd = source.SourceUvEnd;
            WorldStart = source.WorldStart;
            WorldEnd = source.WorldEnd;
            OriginalWorldBound = source.OriginalWorldBound;
            FinalNativeDelta = source.FinalNativeDelta;
            NativePath = source.NativePath;
            StartActualVertex = source.StartActualVertex;
            EndActualVertex = source.EndActualVertex;
            CandidateBirth = candidateBirth;
        }

        internal C2IntervalFact WithCandidateBirth(C2CandidateBirthSnapshot candidateBirth) =>
            new(this, candidateBirth);

        internal int Constraint { get; }
        internal RegionDefinitionMode Mode { get; }
        internal int Step { get; }
        internal int Span { get; }
        internal int SourceFace { get; }
        internal double Start { get; }
        internal double End { get; }
        internal int ParentFacet { get; }
        internal double WorldBound { get; }
        internal double OriginalWorldBound { get; }
        internal double FinalNativeDelta { get; }
        internal Point2d SourceUvStart { get; }
        internal Point2d SourceUvEnd { get; }
        internal Point3d WorldStart { get; }
        internal Point3d WorldEnd { get; }
        internal int StartActualVertex { get; }
        internal int EndActualVertex { get; }
        internal IReadOnlyList<C2NativeEdge> NativePath { get; }
        internal C2CandidateBirthSnapshot? CandidateBirth { get; }
        internal int EdgeCount { get; }
        internal int EdgeIncidence { get; }
        internal bool SourceUvBirth { get; }
        internal bool AllPiecesAndShellsRetained { get; }
        internal bool CompleteCandidate { get; }
        internal string Outcome { get; }
    }

    private readonly struct C2EdgeEvent
    {
        internal C2EdgeEvent(string eventKey, int constraint, int parentFacet, int sourceFace, int step, int span,
            double parameter, Point3d world, Point2d sourceUv, double worldBound, double originalEdgeParameter)
        {
            EventKey = eventKey;
            Constraint = constraint;
            ParentFacet = parentFacet;
            SourceFace = sourceFace;
            Step = step;
            Span = span;
            Parameter = parameter;
            World = world;
            SourceUv = sourceUv;
            WorldBound = worldBound;
            OriginalEdgeParameter = originalEdgeParameter;
        }

        internal string EventKey { get; }
        internal int Constraint { get; }
        internal int ParentFacet { get; }
        internal int SourceFace { get; }
        internal int Step { get; }
        internal int Span { get; }
        internal double Parameter { get; }
        internal Point3d World { get; }
        internal Point2d SourceUv { get; }
        internal double WorldBound { get; }
        internal double OriginalEdgeParameter { get; }
    }

    internal readonly struct C2NativePath
    {
        internal C2NativePath(int edgeCount, int edgeIncidence, double maxWorldDeviation,
            IReadOnlyList<C2NativeEdge> edges)
        {
            EdgeCount = edgeCount;
            EdgeIncidence = edgeIncidence;
            MaxWorldDeviation = maxWorldDeviation;
            Edges = Array.AsReadOnly(edges.ToArray());
        }

        internal int EdgeCount { get; }
        internal int EdgeIncidence { get; }
        internal double MaxWorldDeviation { get; }
        internal IReadOnlyList<C2NativeEdge> Edges { get; }
    }

    internal readonly struct C2NativePathSide
    {
        internal C2NativePathSide(int faceSlot, int localEdgeOrdinal, int actualFrom, int actualTo,
            int topologyFrom, int topologyTo)
        {
            FaceSlot = faceSlot;
            LocalEdgeOrdinal = localEdgeOrdinal;
            ActualFrom = actualFrom;
            ActualTo = actualTo;
            TopologyFrom = topologyFrom;
            TopologyTo = topologyTo;
        }

        internal int FaceSlot { get; }
        internal int LocalEdgeOrdinal { get; }
        internal int ActualFrom { get; }
        internal int ActualTo { get; }
        internal int TopologyFrom { get; }
        internal int TopologyTo { get; }
    }

    internal readonly struct C2NativeEdge
    {
        internal C2NativeEdge(int edgeIndex, int fromTopology, int toTopology,
            double s0, double s1, int incidence, double maxWorldDeviation,
            IReadOnlyList<C2NativePathSide> sides)
        {
            EdgeIndex = edgeIndex;
            FromTopology = fromTopology;
            ToTopology = toTopology;
            S0 = s0;
            S1 = s1;
            Incidence = incidence;
            MaxWorldDeviation = maxWorldDeviation;
            Sides = Array.AsReadOnly(sides.ToArray());
        }

        internal int EdgeIndex { get; }
        internal int FromTopology { get; }
        internal int ToTopology { get; }
        internal double S0 { get; }
        internal double S1 { get; }
        internal int Incidence { get; }
        internal double MaxWorldDeviation { get; }
        internal IReadOnlyList<C2NativePathSide> Sides { get; }
    }

    internal sealed class C2CandidateBirthSnapshot
    {
        internal C2CandidateBirthSnapshot(Mesh mesh, IReadOnlyList<int> sourceFaces,
            IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs)
        {
            SourceFaces = Array.AsReadOnly(sourceFaces.ToArray());
            ParentFacets = Array.AsReadOnly(parentFacets.ToArray());
            VertexUvs = Array.AsReadOnly(vertexUvs.ToArray());
            var faceBirths = new C2CurrentFaceBirth[mesh.Faces.Count];
            for (var faceIndex = 0; faceIndex < faceBirths.Length; faceIndex++)
            {
                var corners = FaceVertices(mesh.Faces.GetFace(faceIndex));
                var topologyVertices = corners.Select(actual => mesh.TopologyVertices.TopologyVertexIndex(actual)).ToArray();
                faceBirths[faceIndex] = new C2CurrentFaceBirth(faceIndex, sourceFaces[faceIndex],
                    parentFacets[faceIndex], corners, topologyVertices);
            }

            Faces = Array.AsReadOnly(faceBirths);
        }

        internal IReadOnlyList<int> SourceFaces { get; }
        internal IReadOnlyList<int> ParentFacets { get; }
        internal IReadOnlyList<Point2d> VertexUvs { get; }
        internal IReadOnlyList<C2CurrentFaceBirth> Faces { get; }
    }

    internal sealed class C2CurrentFaceBirth
    {
        internal C2CurrentFaceBirth(int faceSlot, int sourceFace, int parentFacet,
            IReadOnlyList<int> actualCorners, IReadOnlyList<int> topologyCorners)
        {
            FaceSlot = faceSlot;
            SourceFace = sourceFace;
            ParentFacet = parentFacet;
            ActualCorners = Array.AsReadOnly(actualCorners.ToArray());
            TopologyCorners = Array.AsReadOnly(topologyCorners.ToArray());
        }

        internal int FaceSlot { get; }
        internal int SourceFace { get; }
        internal int ParentFacet { get; }
        internal IReadOnlyList<int> ActualCorners { get; }
        internal IReadOnlyList<int> TopologyCorners { get; }
    }

    private sealed class C2AbortException : Exception
    {
        internal C2AbortException(string message) : base(message) { }
    }

    private sealed class C2FaceSnapshot
    {
        internal C2FaceSnapshot(MeshFace face, int sourceFace, int parentFacet)
        {
            Face = face;
            SourceFace = sourceFace;
            ParentFacet = parentFacet;
            Vertices = FaceVertices(face);
        }

        internal MeshFace Face { get; }
        internal int SourceFace { get; }
        internal int ParentFacet { get; }
        internal int[] Vertices { get; }
        internal Point3d[]? WorldVertices { get; set; }
    }

    private static string C2SourceVisitKey(CertifiedInterval interval, double parameter) =>
        interval.Constraint.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
        interval.Step.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
        interval.Span.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
        interval.SourceFace.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
        parameter.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

    private static string C2EventKey(CertifiedInterval interval, double parameter) =>
        C2SourceVisitKey(interval, parameter) + ":" +
        interval.ParentFacet.ToString(System.Globalization.CultureInfo.InvariantCulture);

    /// <summary>
    /// One borrowed-original-W6 adjacency admission. Two distinct C2 source visits on the same original
    /// native edge at exactly equal finite e are one legitimate frozen-cycle last/next Step junction only
    /// when each Step's own original Domain endpoint and accepted relation SourceFace/Span hold. This mirrors
    /// the W7 IsCertifiedAdjacentSourceStepJunction semantics and creates no second coordinate authority.
    /// </summary>
    private static bool IsCertifiedAdjacentSourceStepJunction(
        RegionBoundaryDefinition? boundary,
        C2EdgeEvent first,
        C2EdgeEvent second,
        int edgeEventCount,
        double absoluteTolerance)
    {
        if (boundary is not { } definition || definition.TargetSource is not Brep target || !target.IsValid ||
            edgeEventCount != 2 || first.Step == second.Step || first.Span != second.Span ||
            !double.IsFinite(first.OriginalEdgeParameter) || !double.IsFinite(second.OriginalEdgeParameter) ||
            first.OriginalEdgeParameter != second.OriginalEdgeParameter ||
            first.World.DistanceTo(second.World) > absoluteTolerance)
        {
            return false;
        }

        var steps = definition.ClosedSourceConstraint.Steps;
        if (steps.Count < 2 || first.Step < 0 || first.Step >= steps.Count ||
            second.Step < 0 || second.Step >= steps.Count)
        {
            return false;
        }

        var firstStep = steps[first.Step];
        var secondStep = steps[second.Step];
        if (!IsCertifiedC2EventSource(firstStep, first, target) ||
            !IsCertifiedC2EventSource(secondStep, second, target))
        {
            return false;
        }

        return ((first.Step + 1) % steps.Count == second.Step &&
                IsSourceStepEndpoint(firstStep, first.Parameter, atStart: false) &&
                IsSourceStepEndpoint(secondStep, second.Parameter, atStart: true)) ||
               ((second.Step + 1) % steps.Count == first.Step &&
                IsSourceStepEndpoint(secondStep, second.Parameter, atStart: false) &&
                IsSourceStepEndpoint(firstStep, first.Parameter, atStart: true));
    }

    /// <summary>
    /// One case-local admission for the proven R9b legal R1 Area pair: two distinct W1 source visits of the
    /// same Constraint/Step/Span/SourceFace on one original native TopologyEdge, whose raw SourceT differ by
    /// exactly one binary64 ULP, whose ParentFacets are the two original incident native faces, and whose own
    /// original facet charts forward-certify their World/UV inside their own single W1 budget. Both events were
    /// published from real certified W1 intervals before this point. This admits the observed one-ULP source
    /// representation difference only: it folds no identity, keeps both EventKeys/intervals and the real
    /// per-facet copies, and creates no second matcher or tolerance. Every other coincidence still fails closed.
    /// </summary>
    private static bool IsCertifiedC2SameSourceOneUlpFacetEvent(
        Mesh source,
        BrepSourceEvaluationMap sourceMap,
        IReadOnlyDictionary<int, FaceChart> originalCharts,
        C2EdgeEvent first,
        C2EdgeEvent second,
        int edgeIndex,
        IReadOnlyList<C2EdgeEvent> edgeEvents,
        double absoluteTolerance)
    {
        if (edgeIndex < 0 || edgeIndex >= source.TopologyEdges.Count ||
            first.Constraint != second.Constraint || first.Step != second.Step ||
            first.Span != second.Span || first.SourceFace != second.SourceFace ||
            first.ParentFacet == second.ParentFacet ||
            !double.IsFinite(first.OriginalEdgeParameter) ||
            !double.IsFinite(second.OriginalEdgeParameter) ||
            first.OriginalEdgeParameter != second.OriginalEdgeParameter ||
            first.OriginalEdgeParameter <= 0.0 || first.OriginalEdgeParameter >= 1.0)
        {
            return false;
        }

        var collisionCount = 0;
        for (var index = 0; index < edgeEvents.Count; index++)
        {
            if (edgeEvents[index].OriginalEdgeParameter == first.OriginalEdgeParameter)
            {
                collisionCount++;
            }
        }

        if (collisionCount != 2)
        {
            return false;
        }

        var minParameter = Math.Min(first.Parameter, second.Parameter);
        var maxParameter = Math.Max(first.Parameter, second.Parameter);
        if (!double.IsFinite(minParameter) || !double.IsFinite(maxParameter) ||
            minParameter == maxParameter || Math.BitIncrement(minParameter) != maxParameter)
        {
            return false;
        }

        var firstFace = first.ParentFacet / 2;
        var secondFace = second.ParentFacet / 2;
        var connected = source.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (connected is null || connected.Length != 2 || firstFace == secondFace ||
            !connected.Contains(firstFace) || !connected.Contains(secondFace) ||
            firstFace < 0 || firstFace >= sourceMap.SourceFaceIndexByMeshFace.Count ||
            secondFace < 0 || secondFace >= sourceMap.SourceFaceIndexByMeshFace.Count ||
            sourceMap.SourceFaceIndexByMeshFace[firstFace] != first.SourceFace ||
            sourceMap.SourceFaceIndexByMeshFace[secondFace] != second.SourceFace ||
            !originalCharts.TryGetValue(first.ParentFacet, out var firstChart) ||
            !originalCharts.TryGetValue(second.ParentFacet, out var secondChart) ||
            !firstChart.IsValid || !secondChart.IsValid ||
            firstChart.SourceFace != first.SourceFace || secondChart.SourceFace != second.SourceFace)
        {
            return false;
        }

        if (!first.World.IsValid || !second.World.IsValid ||
            !first.SourceUv.IsValid || !second.SourceUv.IsValid ||
            !double.IsFinite(first.WorldBound) || first.WorldBound < 0.0 ||
            first.WorldBound > absoluteTolerance ||
            !double.IsFinite(second.WorldBound) || second.WorldBound < 0.0 ||
            second.WorldBound > absoluteTolerance)
        {
            return false;
        }

        if (!firstChart.TrySourceUvAtWorld(first.SourceUv, first.World, first.WorldBound,
                first.World, 0.0, absoluteTolerance, out _) ||
            !secondChart.TrySourceUvAtWorld(second.SourceUv, second.World, second.WorldBound,
                second.World, 0.0, absoluteTolerance, out _))
        {
            return false;
        }

        var edgeLine = source.TopologyEdges.EdgeLine(edgeIndex);
        return edgeLine.PointAt(first.OriginalEdgeParameter).DistanceTo(first.World) <= first.WorldBound &&
            edgeLine.PointAt(second.OriginalEdgeParameter).DistanceTo(second.World) <= second.WorldBound;
    }

    private static bool IsCertifiedC2EventSource(
        RegionBoundarySourceStep step, C2EdgeEvent edgeEvent, Brep target)
    {
        var relation = step.Relation;
        if (!ReferenceEquals(relation.Source, target) || edgeEvent.SourceFace < 0 ||
            edgeEvent.SourceFace >= target.Faces.Count)
        {
            return false;
        }

        switch (relation.Kind)
        {
            case RegionAcceptedRelationKind.BrepFace:
                return edgeEvent.Span == -1 && relation.SourceIndex == edgeEvent.SourceFace;
            case RegionAcceptedRelationKind.BrepFaceChain:
                if (edgeEvent.Span < 0 || edgeEvent.Span >= relation.SpanAnchors.Count)
                {
                    return false;
                }

                var anchor = relation.SpanAnchors[edgeEvent.Span];
                return anchor.SourceIndex == edgeEvent.SourceFace &&
                    edgeEvent.Parameter >= anchor.Start && edgeEvent.Parameter <= anchor.End;
            default:
                return false;
        }
    }

    // Design §2.4.2 rows 3/4/6: one consistent, error-source-derived envelope per physical quantity
    // on the R9b chain. Fixed absolute epsilons and exact double equalities are not used here.
    private const double ConformEnvelopeUnitRoundoff = 1.1102230246251565e-16;

    // Row 3: relative finite-operation envelope of one 1D parameter Domain.
    private static double ParameterDomainEnvelope(double domainLength)
    {
        var envelope = 64.0 * ConformEnvelopeUnitRoundoff * Math.Abs(domainLength);
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    // Rows 3/6: the unit [0,1] chord / native-edge / clip-fraction parameter envelope.
    private static double UnitParameterEnvelope() => 64.0 * ConformEnvelopeUnitRoundoff;

    // Row 4: conditioning-covariant dimensionless cross/area/determinant envelope of one chart-scaled quantity.
    private static double DimensionlessEnvelope(double scale)
    {
        var envelope = 64.0 * ConformEnvelopeUnitRoundoff * Math.Abs(scale);
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    // Design §2.4.2 dimensionless lambda/oriented-cross row: unique composite envelope
    // E = c·u·scale + G·δ_storage. Conditioning reuses DimensionlessEnvelope; the storage term is the
    // quantity's own gradient/condition number G times the stored World point's float32 half-ULP
    // δ_storage (0 for double storage), the same §2c-i source as T_k.
    private static double CompositeDimensionlessEnvelope(double scale, double gradient, double storageDelta)
    {
        var envelope = DimensionlessEnvelope(scale) + (gradient * storageDelta);
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    // s_X for one stored World point: sqrt of the squared per-axis float32 half-ULP.
    private static double FloatStorageHalfUlp(Point3d point)
    {
        var x = FloatMeshCoordinateRoundingBound(point.X);
        var y = FloatMeshCoordinateRoundingBound(point.Y);
        var z = FloatMeshCoordinateRoundingBound(point.Z);
        var magnitude = Math.Sqrt((x * x) + (y * y) + (z * z));
        return double.IsFinite(magnitude) ? magnitude : double.NaN;
    }

    // The float32 storage half-ULP of one World coordinate, or NaN for a non-finite coordinate.
    internal static double FloatMeshCoordinateRoundingBound(double coordinate)
    {
        var stored = (float)coordinate;
        if (!float.IsFinite(stored))
        {
            return double.NaN;
        }

        var lower = MathF.BitDecrement(stored);
        var upper = MathF.BitIncrement(stored);
        var lowerSpacing = float.IsFinite(lower) ? Math.Abs((double)stored - lower) : 0.0;
        var upperSpacing = float.IsFinite(upper) ? Math.Abs((double)upper - stored) : 0.0;
        var spacing = Math.Max(lowerSpacing, upperSpacing);
        return double.IsFinite(spacing) ? RoundUp(0.5 * spacing) : double.NaN;
    }

    private static bool IsSourceStepEndpoint(RegionBoundarySourceStep step, double sourceT, bool atStart)
    {
        // Each original W6 step carries its own native domain; W7 uses the same proportional endpoint rule.
        var domain = step.Segment.Domain;
        var epsilon = ParameterDomainEnvelope(domain.Length);
        var endpoint = atStart == step.Reversed ? domain.T1 : domain.T0;
        return Math.Abs(sourceT - endpoint) <= epsilon;
    }

    private static int[] FaceVertices(MeshFace face) => face.IsQuad
        ? new[] { face.A, face.B, face.C, face.D }
        : new[] { face.A, face.B, face.C };

    private static (int Count, int A, int B, int C, int D) C2UnorientedCornerKey(
        IReadOnlyList<int> vertices)
    {
        if (vertices.Count is not (3 or 4))
        {
            return default;
        }

        var sorted = vertices.OrderBy(index => index).ToArray();
        return (sorted.Length, sorted[0], sorted[1], sorted[2], sorted.Length == 4 ? sorted[3] : -1);
    }

    private static string C2OrientedWorldCycleKey(IReadOnlyList<Point3d> points)
    {
        if (points is null || points.Count is not (3 or 4) || points.Any(point => !point.IsValid))
        {
            return string.Empty;
        }

        static string PointKey(Point3d point) =>
            (point.X == 0.0 ? 0.0 : point.X).ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
            (point.Y == 0.0 ? 0.0 : point.Y).ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
            (point.Z == 0.0 ? 0.0 : point.Z).ToString("R", System.Globalization.CultureInfo.InvariantCulture);

        var best = string.Empty;
        for (var shift = 0; shift < points.Count; shift++)
        {
            var cycle = string.Join(";", Enumerable.Range(0, points.Count)
                .Select(index => PointKey(points[(index + shift) % points.Count])));
            if (best.Length == 0 || string.CompareOrdinal(cycle, best) < 0)
            {
                best = cycle;
            }
        }

        return points.Count.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" + best;
    }

    private static bool HasSameC2OrientedWorldCycle(IReadOnlyList<Point3d> post,
        IReadOnlyList<Point3d> original) => post is not null && original is not null &&
        post.Count == original.Count && post.Count is 3 or 4 &&
        string.Equals(C2OrientedWorldCycleKey(post), C2OrientedWorldCycleKey(original), StringComparison.Ordinal);

    private static bool HasSameC2OrientedCycle(IReadOnlyList<int> post, IReadOnlyList<int> original)
    {
        if (post is null || original is null || post.Count != original.Count || post.Count is not (3 or 4))
        {
            return false;
        }

        for (var shift = 0; shift < original.Count; shift++)
        {
            var matches = true;
            for (var index = 0; index < original.Count; index++)
            {
                if (post[(index + shift) % post.Count] != original[index])
                {
                    matches = false;
                    break;
                }
            }

            if (matches)
            {
                return true;
            }
        }

        return false;
    }

    private static bool HasPositiveC2FacetTriangle(Point2d a, Point2d b, Point2d c,
        double aError, double bError, double cError)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        var p = (b.X - a.X) * (c.Y - a.Y);
        var q = (b.Y - a.Y) * (c.X - a.X);
        var determinant = p - q;
        // DL-13 (design §2.4.2 dimensionless lambda/oriented-cross row): the caller already holds the
        // certified storage-aware vertexBarycentric[...].Error for the same corners, so the
        // orientation-sign bound is edge-scaled by those errors instead of a second conditioning-only bound.
        var ab = b - a;
        var ac = c - a;
        var propagated = Math.Sqrt(2.0) * (aError + bError) * ac.Length +
            Math.Sqrt(2.0) * (aError + cError) * ab.Length +
            2.0 * (aError + bError) * (aError + cError);
        var errorBound = RoundUp(propagated + (3.0 + 16.0 * unitRoundoff) * unitRoundoff *
            (Math.Abs(p) + Math.Abs(q)));
        return a.IsValid && b.IsValid && c.IsValid && double.IsFinite(p) && double.IsFinite(q) &&
            double.IsFinite(determinant) && double.IsFinite(errorBound) && determinant > errorBound;
    }

    private static bool TryBuildOriginalFacetChart(Mesh mesh, BrepSourceEvaluationMap sourceMap,
        int parentFacet, out FaceChart chart, out int[] vertices, out string failure)
    {
        chart = default;
        vertices = Array.Empty<int>();
        failure = string.Empty;
        var parentFace = parentFacet / 2;
        var facet = parentFacet % 2;
        if (parentFacet < 0 || parentFace < 0 || parentFace >= mesh.Faces.Count ||
            parentFace >= sourceMap.SourceFaceIndexByMeshFace.Count)
        {
            failure = "C2 ParentFacet does not decode against the immutable original Mesh";
            return false;
        }

        var sourceFace = sourceMap.SourceFaceIndexByMeshFace[parentFace];
        var face = mesh.Faces.GetFace(parentFace);
        if (face.IsTriangle)
        {
            if (facet != 0)
            {
                failure = "C2 triangle parent requires facet zero";
                return false;
            }

            vertices = new[] { face.A, face.B, face.C };
            chart = new FaceChart(mesh, sourceMap, face.A, face.B, face.C, sourceFace);
            if (!chart.IsValid)
            {
                failure = "C2 original triangle source chart is invalid";
                return false;
            }

            return true;
        }

        if (!face.IsQuad || facet is < 0 or > 1)
        {
            failure = "C2 original ParentFacet is neither a triangle nor a W7 Quad child";
            return false;
        }

        var ac = mesh.Vertices.Point3dAt(face.A).DistanceTo(mesh.Vertices.Point3dAt(face.C));
        var bd = mesh.Vertices.Point3dAt(face.B).DistanceTo(mesh.Vertices.Point3dAt(face.D));
        if (!double.IsFinite(ac) || !double.IsFinite(bd) || ac <= 0.0 || bd <= 0.0)
        {
            failure = "C2 original Quad has an invalid finite W7 diagonal";
            return false;
        }

        var useAc = ac <= bd;
        var first = useAc
            ? new FaceChart(mesh, sourceMap, face.A, face.B, face.C, sourceFace, 0, true,
                face.A, face.C, face.A, face.C, face.D)
            : new FaceChart(mesh, sourceMap, face.B, face.C, face.D, sourceFace, 0, true,
                face.B, face.D, face.B, face.D, face.A);
        var second = useAc
            ? new FaceChart(mesh, sourceMap, face.A, face.C, face.D, sourceFace, 1, true,
                face.A, face.C, face.A, face.B, face.C)
            : new FaceChart(mesh, sourceMap, face.B, face.D, face.A, sourceFace, 1, true,
                face.B, face.D, face.B, face.C, face.D);
        if (!first.IsValid || !second.IsValid)
        {
            failure = "C2 both W7-selected Quad source charts must be valid";
            return false;
        }

        chart = facet == 0 ? first : second;
        vertices = facet == 0
            ? useAc ? new[] { face.A, face.B, face.C } : new[] { face.B, face.C, face.D }
            : useAc ? new[] { face.A, face.C, face.D } : new[] { face.B, face.D, face.A };
        return true;
    }

    private static bool TryBuildC2QuadMaterializationSet(
        Mesh source,
        BrepSourceEvaluationMap sourceMap,
        IReadOnlyList<CertifiedInterval> certifiedIntervals,
        IReadOnlyList<RegionBoundaryComponent>? boundaryComponents,
        IReadOnlyDictionary<int, FaceChart> originalCharts,
        double tolerance,
        out int[] quadFaces,
        out string failure)
    {
        quadFaces = Array.Empty<int>();
        failure = string.Empty;
        var closure = new HashSet<int>();
        foreach (var interval in certifiedIntervals)
        {
            var parentFace = interval.ParentFacet / 2;
            if (interval.Polyline is null || interval.Polyline.PointCount != 2 ||
                !double.IsFinite(interval.WorldBound) || interval.WorldBound < 0.0 ||
                parentFace < 0 || parentFace >= source.Faces.Count ||
                sourceMap.SourceFaceIndexByMeshFace[parentFace] != interval.SourceFace)
            {
                failure = "C2 selected original ParentFacet has no matching source-face owner";
                return false;
            }

            if (source.Faces.GetFace(parentFace).IsQuad)
            {
                closure.Add(parentFace);
            }
        }

        foreach (var quadFace in closure)
        {
            if (source.Ngons.NgonIndexFromFaceIndex(quadFace) >= 0)
            {
                failure = "C2 selected or one-hop incident Quad belongs to an original Ngon without a proven ownership rebind";
                return false;
            }
        }

        foreach (var interval in certifiedIntervals)
        {
            var parentFace = interval.ParentFacet / 2;
            var endpoints = new[]
            {
                (Parameter: interval.Start, Point: interval.Polyline.Point(0)),
                (Parameter: interval.End, Point: interval.Polyline.Point(interval.Polyline.PointCount - 1)),
            };
            foreach (var endpoint in endpoints)
            {
                if (!TryFindOriginalNativeEdge(source, parentFace, endpoint.Point, tolerance,
                        out var edgeIndex, out _, out var edgeFailure))
                {
                    if (!string.IsNullOrEmpty(edgeFailure))
                    {
                        failure = edgeFailure;
                        return false;
                    }

                    continue;
                }

                var connected = source.TopologyEdges.GetConnectedFaces(edgeIndex);
                var incidentFaces = connected?.Distinct().ToArray() ?? Array.Empty<int>();
                if (incidentFaces.Length is < 1 or > 2 || connected is null ||
                    connected.Length != incidentFaces.Length ||
                    incidentFaces.Any(index => index < 0 || index >= source.Faces.Count) ||
                    !incidentFaces.Contains(parentFace) ||
                    !C2OriginalEdgeIncidentFacesHaveOppositeWinding(source, edgeIndex, incidentFaces))
                {
                    failure = "C2 certified original source edge has invalid, non-manifold, or inconsistently wound incident faces";
                    return false;
                }

                var incidentQuads = incidentFaces.Where(index => source.Faces.GetFace(index).IsQuad).ToArray();
                if (incidentQuads.Length == 0)
                {
                    continue;
                }

                // A geometric edge match is only a locator. Closure requires the exact W7
                // TopologyEdgeInterior hit and its directed FaceInterior endpoint in one component.
                if (boundaryComponents is null)
                {
                    failure = "C2 W7 original edge-anchor facts are unavailable for incident Quad closure";
                    return false;
                }

                var matchingComponents = new List<(RegionBoundaryHit Anchor, Point3d FacePoint)>();
                foreach (var component in boundaryComponents)
                {
                    RegionBoundaryHit? anchor = null;
                    Point3d facePoint = Point3d.Unset;
                    var faceEndpointFound = false;
                    foreach (var hit in component.Hits)
                    {
                        if (hit.SourceStepIndex != interval.Step || hit.SourceSpanIndex != interval.Span)
                        {
                            continue;
                        }

                        if (hit.Kind == RegionBoundaryHitKind.TopologyEdgeInterior)
                        {
                            if (hit.EntryParameter != endpoint.Parameter ||
                                hit.ExitParameter != endpoint.Parameter)
                            {
                                continue;
                            }

                            if (hit.TopologyEdgeIndex != edgeIndex)
                            {
                                if (hit.EdgePoint.IsValid && hit.EdgePoint.DistanceTo(endpoint.Point) <= tolerance)
                                {
                                    failure = "C2 W7 source edge anchor disagrees with the original native EdgeLine identity";
                                    return false;
                                }

                                continue;
                            }

                            if (anchor.HasValue)
                            {
                                failure = "C2 original W7 source event has multiple matching native edge anchors";
                                return false;
                            }

                            anchor = hit;
                        }
                        else if (hit.Kind == RegionBoundaryHitKind.FaceInterior && hit.FaceIndex == parentFace)
                        {
                            var entryMatch = hit.EntryParameter == endpoint.Parameter;
                            var exitMatch = hit.ExitParameter == endpoint.Parameter;
                            if (!entryMatch && !exitMatch)
                            {
                                continue;
                            }

                            if (entryMatch == exitMatch || faceEndpointFound)
                            {
                                failure = "C2 W7 directed FaceInterior endpoint is ambiguous for source edge closure";
                                return false;
                            }

                            facePoint = entryMatch ? hit.EntryPoint : hit.ExitPoint;
                            faceEndpointFound = true;
                        }
                    }

                    if (anchor.HasValue && facePoint.IsValid)
                    {
                        matchingComponents.Add((anchor.Value, facePoint));
                    }
                }

                if (matchingComponents.Count != 1)
                {
                    failure = "C2 incident Quad closure lacks one exact same-component W7 edge/FaceInterior source event";
                    return false;
                }

                var matched = matchingComponents[0];
                var w7Anchor = matched.Anchor;
                var line = source.TopologyEdges.EdgeLine(edgeIndex);
                if (!double.IsFinite(w7Anchor.EdgeParameter) || w7Anchor.EdgeParameter <= 0.0 ||
                    w7Anchor.EdgeParameter >= 1.0 || !line.From.IsValid || !line.To.IsValid ||
                    !w7Anchor.EdgePoint.IsValid || !matched.FacePoint.IsValid)
                {
                    failure = "C2 W7 source edge anchor has invalid finite-edge parameters or points";
                    return false;
                }

                var nativeAnchorPoint = line.PointAt(w7Anchor.EdgeParameter);
                var sourceEventDelta = Math.Max(endpoint.Point.DistanceTo(w7Anchor.EdgePoint),
                    Math.Max(w7Anchor.EdgePoint.DistanceTo(nativeAnchorPoint),
                        matched.FacePoint.DistanceTo(w7Anchor.EdgePoint)));
                if (!double.IsFinite(sourceEventDelta) ||
                    interval.WorldBound + sourceEventDelta > tolerance)
                {
                    failure = "C2 W7 source edge/FaceInterior event exceeds the single certified WorldBound budget";
                    return false;
                }

                foreach (var incidentFace in incidentFaces)
                {
                    if (sourceMap.SourceFaceIndexByMeshFace[incidentFace] < 0)
                    {
                        failure = "C2 source edge closure has an incident face without original SourceFace ownership";
                        return false;
                    }

                    if (source.Ngons.NgonIndexFromFaceIndex(incidentFace) >= 0)
                    {
                        failure = "C2 certified source edge closure intersects an original Ngon without a proven ownership rebind";
                        return false;
                    }

                    var incidentFaceGeometry = source.Faces.GetFace(incidentFace);
                    var facetCount = incidentFaceGeometry.IsQuad ? 2 : 1;
                    var incidentSourceFace = sourceMap.SourceFaceIndexByMeshFace[incidentFace];
                    for (var facet = 0; facet < facetCount; facet++)
                    {
                        var parentFacet = incidentFace * 2 + facet;
                        if (!originalCharts.TryGetValue(parentFacet, out var chart) || !chart.IsValid ||
                            chart.SourceFace != incidentSourceFace)
                        {
                            failure = "C2 certified source edge closure has an invalid required incident ParentFacet chart";
                            return false;
                        }
                    }

                    if (incidentFaceGeometry.IsQuad)
                    {
                        closure.Add(incidentFace);
                    }
                }
            }
        }

        quadFaces = closure.OrderBy(index => index).ToArray();
        return true;
    }

    private static bool C2OriginalEdgeIncidentFacesHaveOppositeWinding(
        Mesh mesh, int edgeIndex, IReadOnlyList<int> incidentFaces)
    {
        if (incidentFaces.Count is < 1 or > 2)
        {
            return false;
        }

        var topologyEnds = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var directions = new List<int>(incidentFaces.Count);
        foreach (var faceIndex in incidentFaces)
        {
            var corners = FaceVertices(mesh.Faces.GetFace(faceIndex));
            var direction = 0;
            for (var index = 0; index < corners.Length; index++)
            {
                var first = mesh.TopologyVertices.TopologyVertexIndex(corners[index]);
                var second = mesh.TopologyVertices.TopologyVertexIndex(corners[(index + 1) % corners.Length]);
                if (first == topologyEnds.I && second == topologyEnds.J)
                {
                    if (direction != 0) return false;
                    direction = 1;
                }
                else if (first == topologyEnds.J && second == topologyEnds.I)
                {
                    if (direction != 0) return false;
                    direction = -1;
                }
            }

            if (direction == 0 || directions.Contains(direction))
            {
                return false;
            }

            directions.Add(direction);
        }

        return incidentFaces.Count == 1 || directions[0] == -directions[1];
    }

    private static bool TryFindOriginalNativeEdge(Mesh mesh, int parentFace, Point3d point,
        double tolerance, out int edgeIndex, out double edgeParameter, out string failure)
    {
        edgeIndex = -1;
        edgeParameter = 0.0;
        failure = string.Empty;
        var matches = new List<(int Edge, double Parameter)>();
        for (var index = 0; index < mesh.TopologyEdges.Count; index++)
        {
            var incident = mesh.TopologyEdges.GetConnectedFaces(index);
            if (incident is null || !incident.Contains(parentFace))
            {
                continue;
            }

            var line = mesh.TopologyEdges.EdgeLine(index);
            var direction = line.To - line.From;
            var lengthSquared = direction.SquareLength;
            if (!line.From.IsValid || !line.To.IsValid || !double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
            {
                failure = "C2 original native EdgeLine is invalid";
                return false;
            }

            var parameter = ((point - line.From) * direction) / lengthSquared;
            if (!double.IsFinite(parameter))
            {
                failure = "C2 original native edge parameter is non-finite";
                return false;
            }

            if (parameter <= 0.0 || parameter >= 1.0)
            {
                continue;
            }

            var residual = point.DistanceTo(line.PointAt(parameter));
            if (double.IsFinite(residual) && residual <= tolerance)
            {
                matches.Add((index, parameter));
            }
        }

        if (matches.Count > 1)
        {
            failure = "C2 source event lies on more than one original native edge";
            return false;
        }

        if (matches.Count == 1)
        {
            edgeIndex = matches[0].Edge;
            edgeParameter = matches[0].Parameter;
            return true;
        }

        return false;
    }

    private const int C2MultiEdgeDiagnosticBudget = 8192;

    /// <summary>
    /// U0 diagnostics only (IP-07 section W2-Ud U0): serialize the live failure facts for the existing
    /// edgeMatches.Count&gt;1 rejection. It changes no selection, returns no decision and picks no edge; it only
    /// appends the current private candidate's real native-edge spectrum to the caller-visible failure string.
    /// </summary>
    private static string DescribeC2MultipleNativeEdges(Mesh mesh, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs,
        int parentFacet, int sourceFace, Point3d point, Point2d expectedUv,
        double worldBound, double tolerance, string eventKey, HashSet<int> existing,
        List<(int Edge, double Parameter)> edgeMatches)
    {
        var liveVertexUvs = vertexUvs ?? Array.Empty<Point2d>();
        static string DoubleText(double value) =>
            value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        static string BitsText(double value) =>
            BitConverter.DoubleToInt64Bits(value).ToString("X16", System.Globalization.CultureInfo.InvariantCulture);
        static string PointText(Point3d value) => value.IsValid
            ? DoubleText(value.X) + "," + DoubleText(value.Y) + "," + DoubleText(value.Z)
            : "invalid";
        static string UvText(Point2d value) => value.IsValid
            ? DoubleText(value.X) + "," + DoubleText(value.Y)
            : "invalid";

        var root = new Dictionary<string, object>(StringComparer.Ordinal)
        {
            ["originalFailure"] = "C2 endpoint lies on multiple current native edges",
            ["eventKey"] = eventKey,
            ["parentFacet"] = parentFacet,
            ["sourceFace"] = sourceFace,
            ["point"] = PointText(point),
            ["expectedUv"] = UvText(expectedUv),
            ["worldBound"] = DoubleText(worldBound),
            ["worldBoundBits"] = BitsText(worldBound),
            ["tolerance"] = DoubleText(tolerance),
            ["existingCount"] = existing.Count,
            ["existingActuals"] = existing.OrderBy(index => index).Select(index => (object)index).ToList(),
            ["faceCount"] = mesh.Faces.Count,
            ["vertexCount"] = mesh.Vertices.Count,
            ["topologyEdgeCount"] = mesh.TopologyEdges.Count,
            ["edgeMatchCount"] = edgeMatches.Count,
        };

        var edgeDetails = new List<object>(edgeMatches.Count);
        foreach (var match in edgeMatches)
        {
            var edgeIndex = match.Edge;
            var ends = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            var copiesI = mesh.TopologyVertices.MeshVertexIndices(ends.I);
            var copiesJ = mesh.TopologyVertices.MeshVertexIndices(ends.J);
            var direction = line.To - line.From;
            var projectedParameter = ((point - line.From) * direction) / direction.SquareLength;
            var residual = double.IsFinite(projectedParameter)
                ? point.DistanceTo(line.PointAt(projectedParameter))
                : double.NaN;

            var endpoints = new List<object>(2)
            {
                new Dictionary<string, object>(StringComparer.Ordinal)
                {
                    ["topologyVertex"] = ends.I,
                    ["actualCopies"] = (copiesI ?? Array.Empty<int>()).Select(index => (object)index).ToList(),
                    ["actualWorlds"] = (copiesI ?? Array.Empty<int>())
                        .Select(index => (object)PointText(mesh.Vertices.Point3dAt(index))).ToList(),
                    ["actualUvs"] = (copiesI ?? Array.Empty<int>())
                        .Select(index => (object)(index >= 0 && index < liveVertexUvs.Count
                            ? UvText(liveVertexUvs[index]) : "invalid")).ToList(),
                },
                new Dictionary<string, object>(StringComparer.Ordinal)
                {
                    ["topologyVertex"] = ends.J,
                    ["actualCopies"] = (copiesJ ?? Array.Empty<int>()).Select(index => (object)index).ToList(),
                    ["actualWorlds"] = (copiesJ ?? Array.Empty<int>())
                        .Select(index => (object)PointText(mesh.Vertices.Point3dAt(index))).ToList(),
                    ["actualUvs"] = (copiesJ ?? Array.Empty<int>())
                        .Select(index => (object)(index >= 0 && index < liveVertexUvs.Count
                            ? UvText(liveVertexUvs[index]) : "invalid")).ToList(),
                },
            };

            var slots = new List<object>();
            if (connected is not null)
            {
                foreach (var faceIndex in connected)
                {
                    if (faceIndex < 0 || faceIndex >= mesh.Faces.Count || faceIndex >= parentFacets.Count ||
                        faceIndex >= sourceFaces.Count)
                    {
                        slots.Add(new Dictionary<string, object>(StringComparer.Ordinal)
                        {
                            ["face"] = faceIndex,
                            ["sourceFace"] = -1,
                            ["parentFacet"] = -1,
                            ["corners"] = new List<object>(),
                            ["directedCorner"] = -1,
                            ["direction"] = "unresolved",
                            ["note"] = "face slot is outside the sidecar range",
                        });
                        continue;
                    }

                    var face = mesh.Faces.GetFace(faceIndex);
                    var corners = FaceVertices(face);
                    var directedCorner = -1;
                    var cornerDirection = "none";
                    for (var corner = 0; corner < corners.Length; corner++)
                    {
                        var first = mesh.TopologyVertices.TopologyVertexIndex(corners[corner]);
                        var second = mesh.TopologyVertices.TopologyVertexIndex(corners[(corner + 1) % corners.Length]);
                        if (first == ends.I && second == ends.J)
                        {
                            directedCorner = corner;
                            cornerDirection = "I->J";
                            break;
                        }

                        if (first == ends.J && second == ends.I)
                        {
                            directedCorner = corner;
                            cornerDirection = "J->I";
                            break;
                        }
                    }

                    slots.Add(new Dictionary<string, object>(StringComparer.Ordinal)
                    {
                        ["face"] = faceIndex,
                        ["sourceFace"] = sourceFaces[faceIndex],
                        ["parentFacet"] = parentFacets[faceIndex],
                        ["corners"] = corners.Select(value => (object)value).ToList(),
                        ["cornerUvs"] = corners.Select(value =>
                            (object)(value >= 0 && value < liveVertexUvs.Count
                                ? UvText(liveVertexUvs[value]) : "invalid")).ToList(),
                        ["directedCorner"] = directedCorner,
                        ["direction"] = cornerDirection,
                    });
                }
            }

            edgeDetails.Add(new Dictionary<string, object>(StringComparer.Ordinal)
            {
                ["edge"] = edgeIndex,
                ["parameter"] = DoubleText(match.Parameter),
                ["parameterBits"] = BitsText(match.Parameter),
                ["endpoints"] = endpoints,
                ["edgeLineFrom"] = PointText(line.From),
                ["edgeLineTo"] = PointText(line.To),
                ["projectedParameter"] = DoubleText(projectedParameter),
                ["projectedParameterBits"] = BitsText(projectedParameter),
                ["residual"] = DoubleText(residual),
                ["worldBoundPlusResidual"] = DoubleText(worldBound + residual),
                ["connectedFaces"] = connected is null
                    ? new List<object>()
                    : connected.Select(value => (object)value).ToList(),
                ["faceSlots"] = slots,
            });
        }
        root["edgeMatches"] = edgeDetails;

        var ownerIndex = new Dictionary<(int ParentFacet, int SourceFace), SortedSet<int>>();
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var key = (parentFacets[faceIndex], sourceFaces[faceIndex]);
            if (!ownerIndex.TryGetValue(key, out var vertices))
            {
                vertices = new SortedSet<int>();
                ownerIndex.Add(key, vertices);
            }

            foreach (var vertex in FaceVertices(mesh.Faces.GetFace(faceIndex)))
            {
                vertices.Add(vertex);
            }
        }

        var ownerGroups = new List<object>(ownerIndex.Count);
        foreach (var pair in ownerIndex.OrderBy(entry => entry.Key.ParentFacet).ThenBy(entry => entry.Key.SourceFace))
        {
            ownerGroups.Add(new Dictionary<string, object>(StringComparer.Ordinal)
            {
                ["parentFacet"] = pair.Key.ParentFacet,
                ["sourceFace"] = pair.Key.SourceFace,
                ["actuals"] = pair.Value.Select(value => (object)value).ToList(),
            });
        }
        root["ownerActualsByParentFacet"] = ownerGroups;

        var json = JsonSerializer.Serialize(root);
        if (json.Length <= C2MultiEdgeDiagnosticBudget)
        {
            return " | diagnostic=" + json;
        }

        // The candidate spectrum exceeded the bounded context: drop the heaviest owner detail, mark the
        // truncation explicitly and forbid concluding uniqueness from the shortened payload.
        root["diagnosticTruncated"] = true;
        root["ownerActualsByParentFacet"] = new List<object>();
        json = JsonSerializer.Serialize(root);
        if (json.Length <= C2MultiEdgeDiagnosticBudget)
        {
            return " | diagnostic=" + json + " DIAGNOSTIC_TRUNCATED";
        }

        root["edgeMatches"] = edgeDetails.Take(16).ToList();
        json = JsonSerializer.Serialize(root);
        return " | diagnostic=" + json + " DIAGNOSTIC_TRUNCATED";
    }

    /// <summary>
    /// Minimal private caller witness for one W1 source-path node: the two certified source-chord World
    /// endpoints of the immutable W1 interval whose endpoint is this event, plus that interval's certified
    /// WorldBound. It carries no decision and changes no public surface.
    /// </summary>
    private readonly struct C2SourcePathWitness
    {
        internal C2SourcePathWitness(Point3d firstWorld, Point3d secondWorld, double worldBound)
        {
            FirstWorld = firstWorld;
            SecondWorld = secondWorld;
            WorldBound = worldBound;
        }

        internal Point3d FirstWorld { get; }
        internal Point3d SecondWorld { get; }
        internal double WorldBound { get; }
    }

    private enum C2SourcePathTargetKind
    {
        None = 0,
        Vertex = 1,
        Edge = 2,
        Interior = 3,
        Ambiguous = 4,
    }

    // 2^-53: the exact binary64 unit of the reviewed U1-P projection envelope.
    private const double C2SourcePathBinary64Unit = 1.0 / 9007199254740992.0;

    private static double C2SourcePathGamma8() =>
        8.0 * C2SourcePathBinary64Unit / (1.0 - 8.0 * C2SourcePathBinary64Unit);

    private static double C2Binary64ProjectionEnvelope(Point3d first, Point3d second, Point3d point)
    {
        var gamma8 = C2SourcePathGamma8();
        var scale = Math.Abs(first.X) + Math.Abs(first.Y) + Math.Abs(first.Z) +
            Math.Abs(second.X) + Math.Abs(second.Y) + Math.Abs(second.Z) +
            Math.Abs(point.X) + Math.Abs(point.Y) + Math.Abs(point.Z) +
            Math.Abs(second.X - first.X) + Math.Abs(second.Y - first.Y) + Math.Abs(second.Z - first.Z);
        var envelope = 2.0 * gamma8 * scale;
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    private static double C2Binary64PointEnvelope(Point3d first, Point3d second)
    {
        var gamma8 = C2SourcePathGamma8();
        var scale = Math.Abs(first.X) + Math.Abs(first.Y) + Math.Abs(first.Z) +
            Math.Abs(second.X) + Math.Abs(second.Y) + Math.Abs(second.Z);
        var envelope = 2.0 * gamma8 * scale;
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    private static double C2UvEventBudget(Point2d uvFrom, Point2d uvTo, Point2d eventUv,
        double storageBudget)
    {
        var unit = C2SourcePathBinary64Unit;
        var gamma8 = 8.0 * unit / (1.0 - 8.0 * unit);
        var sourceGamma = gamma8 * (Math.Abs(uvFrom.X) + Math.Abs(uvFrom.Y) +
            Math.Abs(uvTo.X) + Math.Abs(uvTo.Y) + Math.Abs(eventUv.X) + Math.Abs(eventUv.Y));
        var interpolation = (2.0 * unit / (1.0 - 2.0 * unit)) *
            (Math.Abs(uvFrom.X) + Math.Abs(uvFrom.Y) + Math.Abs(uvTo.X) + Math.Abs(uvTo.Y));
        return storageBudget + sourceGamma + interpolation;
    }

    // T_doc SHORTLIST only: collect the current native edges whose certified parent facet is nearby.
    private static bool TryShortlistC2SourcePathEdges(Mesh mesh, IReadOnlyList<int> parentFacets,
        int parentFacet, Point3d point, double worldBound, double tolerance,
        out List<(int Edge, double Parameter)> edgeMatches, out string failure)
    {
        edgeMatches = new List<(int Edge, double Parameter)>();
        failure = string.Empty;
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connectedFaces is null || !connectedFaces.Any(index => parentFacets[index] == parentFacet))
            {
                continue;
            }

            var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
            var direction = line.To - line.From;
            var lengthSquared = direction.SquareLength;
            if (!line.From.IsValid || !line.To.IsValid || !double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
            {
                failure = "C2 current native EdgeLine is invalid";
                return false;
            }

            var parameter = ((point - line.From) * direction) / lengthSquared;
            if (!double.IsFinite(parameter) || parameter <= 0.0 || parameter >= 1.0)
            {
                continue;
            }

            var residual = point.DistanceTo(line.PointAt(parameter));
            if (double.IsFinite(residual) && double.IsFinite(worldBound) && worldBound >= 0.0 &&
                worldBound + residual <= tolerance)
            {
                edgeMatches.Add((edgeIndex, parameter));
            }
        }

        return true;
    }

    // The reviewed event-local source-visit/UV proof: for each incident directed FaceSlot read the two real
    // actual corner UVs, interpolate at the certified event parameter and compare with the frozen W1 event UV
    // under the separately derived UV/conditioning/storage budget (never T_doc, never pooled topology UV).
    private static bool TryEvaluateC2SourcePathEdgeUv(Mesh mesh, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs, int edgeIndex,
        int parentFacet, int sourceFace, double eventParameter, Point2d expectedUv,
        bool requireCycle, bool requireAllSlotsMatch, out string failure)
    {
        failure = string.Empty;
        var ends = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
        var direction = line.To - line.From;
        var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (connected is null || connected.Length == 0)
        {
            failure = "C2 source-path candidate edge has no incident face";
            return false;
        }

        var directions = new List<int>();
        foreach (var faceIndex in connected)
        {
            if (faceIndex < 0 || faceIndex >= mesh.Faces.Count || faceIndex >= parentFacets.Count ||
                faceIndex >= sourceFaces.Count)
            {
                failure = "C2 source-path candidate edge incident face is outside the sidecar range";
                return false;
            }

            if (parentFacets[faceIndex] != parentFacet || sourceFaces[faceIndex] != sourceFace)
            {
                if (requireAllSlotsMatch)
                {
                    failure = "C2 source-path candidate edge slot is not the certified source parent facet";
                    return false;
                }

                continue;
            }

            var corners = FaceVertices(mesh.Faces.GetFace(faceIndex));
            var directedCorner = -1;
            var directionSign = 0;
            for (var corner = 0; corner < corners.Length; corner++)
            {
                var first = mesh.TopologyVertices.TopologyVertexIndex(corners[corner]);
                var second = mesh.TopologyVertices.TopologyVertexIndex(corners[(corner + 1) % corners.Length]);
                if (first == ends.I && second == ends.J)
                {
                    directedCorner = corner;
                    directionSign = 1;
                    break;
                }

                if (first == ends.J && second == ends.I)
                {
                    directedCorner = corner;
                    directionSign = -1;
                    break;
                }
            }

            if (directedCorner < 0)
            {
                failure = "C2 source-path candidate edge has no directed incident corner";
                return false;
            }

            var fromActual = corners[directedCorner];
            var toActual = corners[(directedCorner + 1) % corners.Length];
            if (fromActual < 0 || fromActual >= vertexUvs.Count ||
                toActual < 0 || toActual >= vertexUvs.Count)
            {
                failure = "C2 source-path candidate edge actual corner is outside the UV sidecar";
                return false;
            }

            var uvFrom = vertexUvs[fromActual];
            var uvTo = vertexUvs[toActual];
            var worldFrom = mesh.Vertices.Point3dAt(fromActual);
            var worldTo = mesh.Vertices.Point3dAt(toActual);
            if (!uvFrom.IsValid || !uvTo.IsValid || !worldFrom.IsValid || !worldTo.IsValid)
            {
                failure = "C2 source-path candidate edge actual corner UV or World is invalid";
                return false;
            }

            if (((worldTo - worldFrom) * direction) < 0.0)
            {
                (uvFrom, uvTo) = (uvTo, uvFrom);
                (worldFrom, worldTo) = (worldTo, worldFrom);
            }

            var observedUv = new Point2d(uvFrom.X + (eventParameter * (uvTo.X - uvFrom.X)),
                uvFrom.Y + (eventParameter * (uvTo.Y - uvFrom.Y)));
            var uvDelta = observedUv.DistanceTo(expectedUv);
            var directedWorldLength = worldFrom.DistanceTo(worldTo);
            var directedUvLength = uvFrom.DistanceTo(uvTo);
            var gradient = directedWorldLength > 0.0
                ? directedUvLength / directedWorldLength
                : double.PositiveInfinity;
            var storageBudget = gradient * (FloatStorageHalfUlp(worldFrom) + FloatStorageHalfUlp(worldTo));
            var uvBudget = C2UvEventBudget(uvFrom, uvTo, expectedUv, storageBudget);
            if (!double.IsFinite(uvDelta) || !double.IsFinite(uvBudget) || uvBudget <= 0.0 ||
                uvDelta > uvBudget)
            {
                failure = "C2 source-path event-local actual UV does not match the certified W1 event UV";
                return false;
            }

            directions.Add(directionSign);
        }

        if (directions.Count == 0)
        {
            failure = "C2 source-path candidate edge has no certified source parent-facet slot";
            return false;
        }

        if (!requireCycle || directions.Count == 1 ||
            (directions.Count == 2 && directions[0] != directions[1]))
        {
            return true;
        }

        failure = "C2 source-path candidate edge incident FaceCycle orientation is inconsistent";
        return false;
    }

    // The reviewed U1-P discriminator: the two certified W1 source-chord endpoints projected onto the candidate
    // edge inside the WorldBound-once + Float32-storage + binary64 envelope kept separate from T_doc, with the
    // dimensionless coverage bound, local positive overlap, strict event 0<e<1 and the source-visit/UV proof.
    private static bool TryCertifyC2SourcePathEdge(Mesh mesh, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs, int edgeIndex,
        int parentFacet, int sourceFace, Point3d point, Point2d expectedUv,
        C2SourcePathWitness witness, out string failure)
    {
        failure = string.Empty;
        if (!point.IsValid || !expectedUv.IsValid || !double.IsFinite(witness.WorldBound) ||
            witness.WorldBound < 0.0 || !witness.FirstWorld.IsValid || !witness.SecondWorld.IsValid)
        {
            failure = "C2 source-path witness or event is invalid";
            return false;
        }

        var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
        var direction = line.To - line.From;
        var lengthSquared = direction.SquareLength;
        var length = Math.Sqrt(lengthSquared);
        if (!line.From.IsValid || !line.To.IsValid || !double.IsFinite(lengthSquared) ||
            lengthSquared <= 0.0 || !double.IsFinite(length))
        {
            failure = "C2 source-path candidate edge line is invalid";
            return false;
        }

        var eventParameter = ((point - line.From) * direction) / lengthSquared;
        if (!double.IsFinite(eventParameter) || eventParameter <= 0.0 || eventParameter >= 1.0)
        {
            failure = "C2 source-path event is not strictly interior to the candidate edge";
            return false;
        }

        var storage = FloatStorageHalfUlp(line.From) + FloatStorageHalfUlp(line.To);
        if (!double.IsFinite(storage))
        {
            failure = "C2 source-path candidate edge storage envelope is not finite";
            return false;
        }

        // Local support: the certified EVENT locus itself must lie on the candidate edge inside the
        // WorldBound-once + Float32-storage + binary64 envelope kept separate from T_doc. The two certified
        // W1 source-chord endpoints supply the local overlap span and may lie beyond a kink/corner; requiring
        // full-chord collinearity would reject a legal corner.
        var eventEnvelope = witness.WorldBound + storage +
            C2Binary64ProjectionEnvelope(line.From, line.To, point);
        var eventResidual = point.DistanceTo(line.PointAt(eventParameter));
        if (!double.IsFinite(eventEnvelope) || !double.IsFinite(eventResidual) ||
            eventResidual > eventEnvelope)
        {
            failure = "C2 source-path event locus is not transversely supported by the candidate edge" +
                " [eventResidual=" + eventResidual.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                ",eventEnvelope=" + eventEnvelope.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "]";
            return false;
        }

        var envelopeMax = eventEnvelope;
        var minParameter = double.PositiveInfinity;
        var maxParameter = double.NegativeInfinity;
        foreach (var sourcePoint in new[] { witness.FirstWorld, witness.SecondWorld })
        {
            var parameter = ((sourcePoint - line.From) * direction) / lengthSquared;
            if (!double.IsFinite(parameter))
            {
                failure = "C2 source-path certified W1 source chord projection is not finite";
                return false;
            }

            var envelope = witness.WorldBound + storage +
                C2Binary64ProjectionEnvelope(line.From, line.To, sourcePoint);
            envelopeMax = Math.Max(envelopeMax, double.IsFinite(envelope) ? envelope : 0.0);
            minParameter = Math.Min(minParameter, parameter);
            maxParameter = Math.Max(maxParameter, parameter);
        }

        var coverageBound = envelopeMax / length;
        var eventMargin = Math.Min(eventParameter, 1.0 - eventParameter);
        if (!double.IsFinite(coverageBound) || eventMargin <= coverageBound)
        {
            failure = "C2 source-path event is not strictly interior beyond the projected coverage bound";
            return false;
        }

        var overlapLow = Math.Max(minParameter, 0.0);
        var overlapHigh = Math.Min(maxParameter, 1.0);
        if (!(overlapHigh - overlapLow > 0.0))
        {
            failure = "C2 source-path certified W1 source chord has no local positive overlap with the candidate edge";
            return false;
        }

        return TryEvaluateC2SourcePathEdgeUv(mesh, sourceFaces, parentFacets, vertexUvs, edgeIndex,
            parentFacet, sourceFace, eventParameter, expectedUv, true, false, out failure);
    }

    // Existing actual vertex admission: only the certified event locus whose own actual UV matches the frozen
    // W1 event UV under the storage/conditioning budget may be reused.
    private static bool TryCertifyC2SourcePathVertex(Mesh mesh, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs, int vertex,
        int parentFacet, int sourceFace, Point3d point, Point2d expectedUv,
        C2SourcePathWitness witness, out string failure)
    {
        failure = string.Empty;
        if (vertex < 0 || vertex >= mesh.Vertices.Count || vertex >= vertexUvs.Count)
        {
            failure = "C2 source-path existing vertex is outside the current Mesh or UV sidecar";
            return false;
        }

        var world = mesh.Vertices.Point3dAt(vertex);
        var uv = vertexUvs[vertex];
        if (!world.IsValid || !uv.IsValid || !point.IsValid || !expectedUv.IsValid ||
            !double.IsFinite(witness.WorldBound) || witness.WorldBound < 0.0)
        {
            failure = "C2 source-path existing vertex World or UV is invalid";
            return false;
        }

        var envelope = witness.WorldBound + FloatStorageHalfUlp(world) + FloatStorageHalfUlp(point) +
            C2Binary64PointEnvelope(point, world);
        if (!double.IsFinite(envelope) || world.DistanceTo(point) > envelope)
        {
            failure = "C2 source-path existing vertex is not the certified event locus";
            return false;
        }

        var incidentEdge = -1;
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connected is null || !connected.Any(faceIndex => faceIndex >= 0 &&
                    faceIndex < parentFacets.Count && faceIndex < sourceFaces.Count &&
                    parentFacets[faceIndex] == parentFacet && sourceFaces[faceIndex] == sourceFace))
            {
                continue;
            }

            var ends = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            var copiesI = mesh.TopologyVertices.MeshVertexIndices(ends.I);
            var copiesJ = mesh.TopologyVertices.MeshVertexIndices(ends.J);
            if ((copiesI is not null && copiesI.Contains(vertex)) ||
                (copiesJ is not null && copiesJ.Contains(vertex)))
            {
                incidentEdge = edgeIndex;
                break;
            }
        }

        if (incidentEdge < 0)
        {
            failure = "C2 source-path existing vertex has no certified source parent-facet incident edge";
            return false;
        }

        var incidentLine = mesh.TopologyEdges.EdgeLine(incidentEdge);
        var incidentDirection = incidentLine.To - incidentLine.From;
        var incidentLengthSquared = incidentDirection.SquareLength;
        var incidentParameter = ((point - incidentLine.From) * incidentDirection) / incidentLengthSquared;
        if (!double.IsFinite(incidentParameter))
        {
            failure = "C2 source-path existing vertex incident edge parameter is not finite";
            return false;
        }

        return TryEvaluateC2SourcePathEdgeUv(mesh, sourceFaces, parentFacets, vertexUvs, incidentEdge,
            parentFacet, sourceFace, incidentParameter, expectedUv, false, false, out failure);
    }

    // Exactly ONE source-certified target across the three search entry points, or fail closed. T_doc only
    // shortlists; a genuinely ambiguous double-certified case never tie-breaks.
    private static C2SourcePathTargetKind ClassifyC2SourcePathTarget(Mesh mesh,
        IReadOnlyList<int> sourceFaces, IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs,
        int parentFacet, int sourceFace, Point3d point, Point2d expectedUv, double worldBound,
        double tolerance, HashSet<int> existing, C2SourcePathWitness witness, out int targetIndex,
        out double interiorL0, out double interiorL1, out double interiorL2, out string failure)
    {
        targetIndex = -1;
        interiorL0 = interiorL1 = interiorL2 = 0.0;
        failure = string.Empty;
        if (!TryShortlistC2SourcePathEdges(mesh, parentFacets, parentFacet, point, worldBound, tolerance,
                out var edgeMatches, out failure))
        {
            return C2SourcePathTargetKind.None;
        }

        var certifiedVertices = new List<int>();
        var vertexReasons = new List<string>();
        foreach (var vertex in existing)
        {
            if (TryCertifyC2SourcePathVertex(mesh, sourceFaces, parentFacets, vertexUvs, vertex,
                    parentFacet, sourceFace, point, expectedUv, witness, out var vertexReason))
            {
                certifiedVertices.Add(vertex);
            }
            else
            {
                vertexReasons.Add("v" + vertex + ":" + vertexReason);
            }
        }

        var certifiedEdges = new List<int>();
        var edgeReasons = new List<string>();
        foreach (var match in edgeMatches)
        {
            if (TryCertifyC2SourcePathEdge(mesh, sourceFaces, parentFacets, vertexUvs, match.Edge,
                    parentFacet, sourceFace, point, expectedUv, witness, out var edgeReason))
            {
                certifiedEdges.Add(match.Edge);
            }
            else
            {
                edgeReasons.Add("e" + match.Edge + ":" + edgeReason);
            }
        }

        var certifiedInterior = -1;
        var certifiedInteriorCount = 0;
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces.GetFace(faceIndex);
            if (parentFacets[faceIndex] != parentFacet || sourceFaces[faceIndex] != sourceFace ||
                !face.IsTriangle)
            {
                continue;
            }

            if (!TryBarycentric3d(mesh.Vertices.Point3dAt(face.A), mesh.Vertices.Point3dAt(face.B),
                    mesh.Vertices.Point3dAt(face.C), point, tolerance,
                    mesh.Vertices.UseDoublePrecisionVertices ? 0.0 : FloatStorageHalfUlp(point),
                    out var l0, out var l1, out var l2, out var l0Error, out var l1Error,
                    out var l2Error, out var residual) ||
                !(l0 - l0Error > 0.0) || !(l1 - l1Error > 0.0) || !(l2 - l2Error > 0.0))
            {
                continue;
            }

            var faceStorage = Math.Max(FloatStorageHalfUlp(mesh.Vertices.Point3dAt(face.A)),
                Math.Max(FloatStorageHalfUlp(mesh.Vertices.Point3dAt(face.B)),
                    FloatStorageHalfUlp(mesh.Vertices.Point3dAt(face.C))));
            var envelope = witness.WorldBound + FloatStorageHalfUlp(point) + faceStorage +
                C2Binary64PointEnvelope(point, point);
            if (!double.IsFinite(envelope) || !double.IsFinite(residual) || residual > envelope)
            {
                continue;
            }

            certifiedInteriorCount++;
            if (certifiedInterior < 0)
            {
                certifiedInterior = faceIndex;
                interiorL0 = l0;
                interiorL1 = l1;
                interiorL2 = l2;
            }
        }

        var total = certifiedVertices.Count + certifiedEdges.Count + certifiedInteriorCount;
        if (total > 1)
        {
            failure = "C2 source-path admission is ambiguous: more than one source-certified target";
            return C2SourcePathTargetKind.Ambiguous;
        }

        if (total == 0)
        {
            failure = "C2 source-path admission found no source-certified target for the W1 path node; broadEdges=" +
                edgeMatches.Count + ",certifiedEdges=0,certifiedVertices=" + certifiedVertices.Count +
                ",certifiedInterior=" + certifiedInteriorCount + "; " + string.Join(" | ", edgeReasons) +
                (vertexReasons.Count > 0 ? " || " + string.Join(" | ", vertexReasons) : string.Empty);
            return C2SourcePathTargetKind.None;
        }

        if (certifiedVertices.Count == 1)
        {
            targetIndex = certifiedVertices[0];
            return C2SourcePathTargetKind.Vertex;
        }

        if (certifiedEdges.Count == 1)
        {
            targetIndex = certifiedEdges[0];
            return C2SourcePathTargetKind.Edge;
        }

        targetIndex = certifiedInterior;
        return C2SourcePathTargetKind.Interior;
    }

    // Reuse/split exactly the single source-certified target; no fallback to a non-certified near candidate.
    private static bool TryEnsureC2VertexSourcePath(Mesh mesh, List<int> sourceFaces, List<int> parentFacets,
        List<Point2d> vertexUvs, int parentFacet, int sourceFace, FaceChart originalChart,
        IReadOnlyDictionary<int, FaceChart> originalCharts, Point3d point, Point2d expectedUv,
        double worldBound, double tolerance, Dictionary<string, int> endpointVertices, string eventKey,
        HashSet<int> existing, C2SourcePathWitness witness, out string failure)
    {
        failure = string.Empty;
        var kind = ClassifyC2SourcePathTarget(mesh, sourceFaces, parentFacets, vertexUvs, parentFacet,
            sourceFace, point, expectedUv, worldBound, tolerance, existing, witness, out var targetIndex,
            out var interiorL0, out var interiorL1, out var interiorL2, out failure);
        switch (kind)
        {
            case C2SourcePathTargetKind.Vertex:
                if (targetIndex < 0 || targetIndex >= vertexUvs.Count ||
                    !originalChart.TryValidateUvBirth(expectedUv, vertexUvs[targetIndex], point, worldBound,
                        mesh.Vertices.Point3dAt(targetIndex), 0.0, tolerance, out _, out _))
                {
                    failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 certified source-path vertex birth failed";
                    return false;
                }

                endpointVertices[eventKey] = targetIndex;
                return true;
            case C2SourcePathTargetKind.Edge:
                if (!TrySplitC2Edge(mesh, sourceFaces, parentFacets, vertexUvs, originalCharts, targetIndex,
                        parentFacet, sourceFace, originalChart, point, expectedUv, worldBound, tolerance,
                        out var splitVertex, out _, out failure))
                {
                    return false;
                }

                endpointVertices[eventKey] = splitVertex;
                return true;
            case C2SourcePathTargetKind.Interior:
                return TryInsertC2InteriorVertex(mesh, sourceFaces, parentFacets, vertexUvs, parentFacet,
                    sourceFace, originalChart, targetIndex, interiorL0, interiorL1, interiorL2, point,
                    expectedUv, worldBound, tolerance, endpointVertices, eventKey, out failure);
            default:
                failure = failure + " [eventKey=" + eventKey + "]";
                return false;
        }
    }

    private static bool TryEnsureC2Vertex(Mesh mesh, List<int> sourceFaces, List<int> parentFacets,
        List<Point2d> vertexUvs, int parentFacet, int sourceFace, FaceChart originalChart,
        IReadOnlyDictionary<int, FaceChart> originalCharts,
        Point3d point, Point2d expectedUv, double worldBound, double tolerance,
        Dictionary<string, int> endpointVertices,
        C2SourcePathWitness? sourcePathWitness,
        string eventKey, out string failure)
    {
        failure = string.Empty;
        if (!point.IsValid || !expectedUv.IsValid || !originalChart.IsValid ||
            originalChart.SourceFace != sourceFace ||
            !originalChart.TrySourceUvAtWorld(expectedUv, point, worldBound, point, 0.0,
                tolerance, out _))
        {
            failure = "C2_UV_WORLD_MISMATCH: endpoint W1 source UV does not fit the original WorldBound budget";
            return false;
        }

        var existing = new HashSet<int>();
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (parentFacets[faceIndex] != parentFacet || sourceFaces[faceIndex] != sourceFace)
            {
                continue;
            }

            foreach (var vertex in FaceVertices(mesh.Faces.GetFace(faceIndex)))
            {
                if (mesh.Vertices.Point3dAt(vertex).DistanceTo(point) <= tolerance)
                {
                    existing.Add(vertex);
                }
            }
        }

        if (sourcePathWitness is { } sourcePath)
        {
            return TryEnsureC2VertexSourcePath(mesh, sourceFaces, parentFacets, vertexUvs,
                parentFacet, sourceFace, originalChart, originalCharts, point, expectedUv,
                worldBound, tolerance, endpointVertices, eventKey, existing, sourcePath, out failure);
        }

        if (existing.Count > 1)
        {
            failure = "C2 endpoint matches multiple actual vertex copies in one source parent facet";
            return false;
        }

        if (existing.Count == 1)
        {
            var vertex = existing.Single();
            if (vertex >= vertexUvs.Count ||
                !originalChart.TryValidateUvBirth(expectedUv, vertexUvs[vertex], point, worldBound,
                    mesh.Vertices.Point3dAt(vertex), 0.0, tolerance, out _, out _))
            {
                failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 existing native endpoint UV does not forward-lift to its certified event and actual vertex";
                return false;
            }

            endpointVertices[eventKey] = vertex;
            return true;
        }

        var edgeMatches = new List<(int Edge, double Parameter)>();
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connectedFaces is null || !connectedFaces.Any(index => parentFacets[index] == parentFacet))
            {
                continue;
            }

            var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
            var direction = line.To - line.From;
            var lengthSquared = direction.SquareLength;
            if (!line.From.IsValid || !line.To.IsValid || !double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
            {
                failure = "C2 current native EdgeLine is invalid";
                return false;
            }

            var parameter = ((point - line.From) * direction) / lengthSquared;
            if (!double.IsFinite(parameter) || parameter <= 0.0 || parameter >= 1.0)
            {
                continue;
            }

            var residual = point.DistanceTo(line.PointAt(parameter));
            if (double.IsFinite(residual) && double.IsFinite(worldBound) && worldBound >= 0.0 &&
                worldBound + residual <= tolerance)
            {
                edgeMatches.Add((edgeIndex, parameter));
            }
        }

        if (edgeMatches.Count > 1)
        {
            failure = "C2 endpoint lies on multiple current native edges" +
                DescribeC2MultipleNativeEdges(mesh, sourceFaces, parentFacets, vertexUvs, parentFacet, sourceFace,
                    point, expectedUv, worldBound, tolerance, eventKey, existing, edgeMatches);
            return false;
        }

        if (edgeMatches.Count == 1)
        {
            if (!TrySplitC2Edge(mesh, sourceFaces, parentFacets, vertexUvs, originalCharts,
                    edgeMatches[0].Edge, parentFacet, sourceFace,
                    originalChart, point, expectedUv, worldBound, tolerance,
                    out var splitVertex, out _, out failure))
            {
                return false;
            }

            endpointVertices[eventKey] = splitVertex;
            return true;
        }

        var faceMatches = new List<(int Face, double L0, double L1, double L2)>();
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces.GetFace(faceIndex);
            if (parentFacets[faceIndex] != parentFacet || sourceFaces[faceIndex] != sourceFace || !face.IsTriangle)
            {
                continue;
            }

            if (TryBarycentric3d(mesh.Vertices.Point3dAt(face.A), mesh.Vertices.Point3dAt(face.B),
                    mesh.Vertices.Point3dAt(face.C), point, tolerance,
                    mesh.Vertices.UseDoublePrecisionVertices ? 0.0 : FloatStorageHalfUlp(point),
                    out var l0, out var l1, out var l2,
                    out var l0Error, out var l1Error, out var l2Error, out var residual) &&
                residual <= tolerance &&
                l0 + l0Error > 0.0 && l1 + l1Error > 0.0 && l2 + l2Error > 0.0)
            {
                faceMatches.Add((faceIndex, l0, l1, l2));
            }
        }

        if (faceMatches.Count != 1)
        {
            failure = faceMatches.Count == 0
                ? "C2 endpoint is not on a current native edge or in one unique source parent triangle"
                : "C2 endpoint is interior to more than one current source parent triangle";
            return false;
        }

        var selected = faceMatches[0];
        return TryInsertC2InteriorVertex(mesh, sourceFaces, parentFacets, vertexUvs, parentFacet,
            sourceFace, originalChart, selected.Face, selected.L0, selected.L1, selected.L2, point,
            expectedUv, worldBound, tolerance, endpointVertices, eventKey, out failure);
    }

    private static bool TryInsertC2InteriorVertex(Mesh mesh, List<int> sourceFaces, List<int> parentFacets,
        List<Point2d> vertexUvs, int parentFacet, int sourceFace, FaceChart originalChart,
        int faceIndex, double l0, double l1, double l2, Point3d point, Point2d expectedUv,
        double worldBound, double tolerance, Dictionary<string, int> endpointVertices, string eventKey,
        out string failure)
    {
        failure = string.Empty;
        var selectedFace = mesh.Faces.GetFace(faceIndex);
        var oldVertexCount = mesh.Vertices.Count;
        if (vertexUvs.Count != oldVertexCount ||
            !TryAppendInterpolatedVertexAttributes(mesh, selectedFace, l0, l1, l2, out failure))
        {
            if (string.IsNullOrEmpty(failure))
            {
                failure = "C2 source-UV sidecar does not align with current Mesh vertices";
            }

            return false;
        }

        var newVertex = mesh.Vertices.Add(point);
        if (newVertex != oldVertexCount || newVertex < 0)
        {
            failure = "C2 Rhino Mesh.Vertices.Add did not return the new interior actual-vertex index";
            return false;
        }

        var actualWorld = mesh.Vertices.Point3dAt(newVertex);
        if (!originalChart.TryValidateUvBirth(expectedUv, expectedUv, point, worldBound,
                actualWorld, 0.0, tolerance, out _, out _))
        {
            failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 face-interior vertex UV does not fit its original WorldBound";
            return false;
        }

        vertexUvs.Add(expectedUv);
        if (mesh.Vertices.Count != vertexUvs.Count ||
            !mesh.Faces.SetFace(faceIndex, selectedFace.A, selectedFace.B, newVertex))
        {
            failure = "C2 could not record the interior vertex or replace its source triangle";
            return false;
        }

        var secondFace = mesh.Faces.AddFace(selectedFace.B, selectedFace.C, newVertex);
        var thirdFace = mesh.Faces.AddFace(selectedFace.C, selectedFace.A, newVertex);
        if (secondFace != sourceFaces.Count || thirdFace != sourceFaces.Count + 1)
        {
            failure = "C2 Rhino face ancestry did not append both interior-point child triangles";
            return false;
        }

        sourceFaces.Add(sourceFace);
        sourceFaces.Add(sourceFace);
        parentFacets.Add(parentFacet);
        parentFacets.Add(parentFacet);
        endpointVertices[eventKey] = newVertex;
        return true;
    }

    private static bool TryAppendInterpolatedVertexAttributes(Mesh mesh, MeshFace face,
        double l0, double l1, double l2, out string failure)
    {
        failure = string.Empty;
        var vertices = new[] { face.A, face.B, face.C };
        var oldCount = mesh.Vertices.Count;
        if (mesh.TextureCoordinates.Count != 0)
        {
            if (mesh.TextureCoordinates.Count != oldCount)
            {
                failure = "C2 texture-coordinate attributes do not align with Mesh vertices";
                return false;
            }

            var a = mesh.TextureCoordinates[vertices[0]];
            var b = mesh.TextureCoordinates[vertices[1]];
            var c = mesh.TextureCoordinates[vertices[2]];
            mesh.TextureCoordinates.Add(new Point2f(
                (float)(l0 * a.X + l1 * b.X + l2 * c.X),
                (float)(l0 * a.Y + l1 * b.Y + l2 * c.Y)));
        }

        if (mesh.VertexColors.Count != 0)
        {
            if (mesh.VertexColors.Count != oldCount)
            {
                failure = "C2 vertex-color attributes do not align with Mesh vertices";
                return false;
            }

            var a = mesh.VertexColors[vertices[0]];
            var b = mesh.VertexColors[vertices[1]];
            var c = mesh.VertexColors[vertices[2]];
            int Channel(byte x, byte y, byte z) => Math.Max(0, Math.Min(255,
                (int)Math.Round(l0 * x + l1 * y + l2 * z, MidpointRounding.AwayFromZero)));
            mesh.VertexColors.Add(Color.FromArgb(Channel(a.A, b.A, c.A), Channel(a.R, b.R, c.R),
                Channel(a.G, b.G, c.G), Channel(a.B, b.B, c.B)));
        }

        if (mesh.Normals.Count != 0)
        {
            if (mesh.Normals.Count != oldCount)
            {
                failure = "C2 vertex-normal attributes do not align with Mesh vertices";
                return false;
            }

            var a = mesh.Normals[vertices[0]];
            var b = mesh.Normals[vertices[1]];
            var c = mesh.Normals[vertices[2]];
            var normal = new Vector3d(l0 * a.X + l1 * b.X + l2 * c.X,
                l0 * a.Y + l1 * b.Y + l2 * c.Y, l0 * a.Z + l1 * b.Z + l2 * c.Z);
            if (!normal.IsValid || !normal.Unitize())
            {
                failure = "C2 interpolated vertex normal is invalid";
                return false;
            }

            mesh.Normals.Add(new Vector3f((float)normal.X, (float)normal.Y, (float)normal.Z));
        }

        return true;
    }

    private static bool TryBarycentric3d(Point3d a, Point3d b, Point3d c, Point3d point,
        double tolerance, double pointStorageBound, out double l0, out double l1, out double l2,
        out double l0Error, out double l1Error, out double l2Error, out double residual)
    {
        // DL-7: the point may be float32-stored; its coordinate half-ULP is threaded into the certified
        // outward barycentric interval. Exact binary64 callers pass 0.0 and keep pure binary64 behavior.
        if (!TryStableFacetCoordinates(a, b, c, point, tolerance, pointStorageBound,
                out l0, out l1, out l2, out l0Error, out l1Error, out l2Error,
                out residual, out _, out var withinFacet))
        {
            return false;
        }

        return withinFacet && PointLiesOnSnapshotTriangle(point, a, b, c, tolerance, pointStorageBound);
    }

    private static bool TryBarycentric3dCoordinates(Point3d a, Point3d b, Point3d c,
        Point3d point, double tolerance, double pointStorageBound, out double l0, out double l1, out double l2,
        out double residual)
    {
        // DL-7: real float32 storage bound forwarded instead of the legacy hardcoded 0.0.
        return TryStableFacetCoordinates(a, b, c, point, tolerance, pointStorageBound,
            out l0, out l1, out l2, out _, out _, out _, out residual, out _, out _);
    }

    private static bool TryStableFacetCoordinates(Point3d a, Point3d b, Point3d c, Point3d point,
        double tolerance, double pointStorageBound, out double l0, out double l1, out double l2,
        out double l0Error, out double l1Error, out double l2Error, out double residual,
        out double reconstructionError, out bool withinFacet)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        l0 = l1 = l2 = l0Error = l1Error = l2Error = residual = reconstructionError = 0.0;
        withinFacet = false;
        if (!a.IsValid || !b.IsValid || !c.IsValid || !point.IsValid ||
            !double.IsFinite(tolerance) || tolerance <= 0.0 ||
            !double.IsFinite(pointStorageBound) || pointStorageBound < 0.0 ||
            !TryDifference(b.X, a.X, out var ux, out var uxError) ||
            !TryDifference(b.Y, a.Y, out var uy, out var uyError) ||
            !TryDifference(b.Z, a.Z, out var uz, out var uzError) ||
            !TryDifference(c.X, a.X, out var vx, out var vxError) ||
            !TryDifference(c.Y, a.Y, out var vy, out var vyError) ||
            !TryDifference(c.Z, a.Z, out var vz, out var vzError) ||
            !TryDifference(point.X, a.X, out var wx, out var wxError) ||
            !TryDifference(point.Y, a.Y, out var wy, out var wyError) ||
            !TryDifference(point.Z, a.Z, out var wz, out var wzError))
        {
            return false;
        }

        // The physical point may be float32-stored. Its coordinate half-ULP is an input uncertainty on
        // (point - A); propagating it through the existing determinant/ratio error arithmetic yields
        // certified outward barycentric intervals, so a legal float-stored vertex on a facet boundary is
        // not falsely rejected. Double-precision callers pass 0 and keep pure binary64 behavior.
        if (pointStorageBound > 0.0)
        {
            wxError = RoundUp(wxError + pointStorageBound);
            wyError = RoundUp(wyError + pointStorageBound);
            wzError = RoundUp(wzError + pointStorageBound);
        }

        // The chosen dominant projected determinant is the corresponding component of AB x AC.
        // Each candidate determinant carries a binary64 rounding envelope; ties are harmless because
        // any certified nonzero component is a valid projection plane.
        if (!TryDeterminant(uy, uyError, uz, uzError, vy, vyError, vz, vzError,
                out var normalX, out var normalXError) ||
            !TryDeterminant(uz, uzError, ux, uxError, vz, vzError, vx, vxError,
                out var normalY, out var normalYError) ||
            !TryDeterminant(ux, uxError, uy, uyError, vx, vxError, vy, vyError,
                out var normalZ, out var normalZError))
        {
            return false;
        }

        var candidates = new (int Axis, double Value, double Error)[]
        {
            (0, normalX, normalXError), (1, normalY, normalYError), (2, normalZ, normalZError),
        };
        var axis = -1;
        var bestLower = 0.0;
        foreach (var candidate in candidates)
        {
            var lower = Math.Abs(candidate.Value) - candidate.Error;
            if (double.IsFinite(lower) && lower > bestLower)
            {
                axis = candidate.Axis;
                bestLower = lower;
            }
        }

        if (axis < 0)
        {
            return false;
        }

        double denominator, denominatorError, numerator1, numerator1Error, numerator2, numerator2Error;
        if (axis == 0)
        {
            if (!TryDeterminant(uy, uyError, uz, uzError, vy, vyError, vz, vzError,
                    out denominator, out denominatorError) ||
                !TryDeterminant(wy, wyError, wz, wzError, vy, vyError, vz, vzError,
                    out numerator1, out numerator1Error) ||
                !TryDeterminant(uy, uyError, uz, uzError, wy, wyError, wz, wzError,
                    out numerator2, out numerator2Error)) return false;
        }
        else if (axis == 1)
        {
            if (!TryDeterminant(uz, uzError, ux, uxError, vz, vzError, vx, vxError,
                    out denominator, out denominatorError) ||
                !TryDeterminant(wz, wzError, wx, wxError, vz, vzError, vx, vxError,
                    out numerator1, out numerator1Error) ||
                !TryDeterminant(uz, uzError, ux, uxError, wz, wzError, wx, wxError,
                    out numerator2, out numerator2Error)) return false;
        }
        else
        {
            if (!TryDeterminant(ux, uxError, uy, uyError, vx, vxError, vy, vyError,
                    out denominator, out denominatorError) ||
                !TryDeterminant(wx, wxError, wy, wyError, vx, vxError, vy, vyError,
                    out numerator1, out numerator1Error) ||
                !TryDeterminant(ux, uxError, uy, uyError, wx, wxError, wy, wyError,
                    out numerator2, out numerator2Error)) return false;
        }

        var denominatorLower = Math.Abs(denominator) - denominatorError;
        if (!double.IsFinite(denominatorLower) || denominatorLower <= 0.0 ||
            !TryRatioWithError(numerator1, numerator1Error, denominator, denominatorError,
                out l1, out l1Error) ||
            !TryRatioWithError(numerator2, numerator2Error, denominator, denominatorError,
                out l2, out l2Error))
        {
            return false;
        }

        l0 = 1.0 - l1 - l2;
        l0Error = RoundUp(l1Error + l2Error + unitRoundoff *
            (1.0 + Math.Abs(l1) + Math.Abs(l2)));
        if (!double.IsFinite(l0) || !double.IsFinite(l0Error))
        {
            return false;
        }

        withinFacet = l0 + l0Error >= 0.0 && l1 + l1Error >= 0.0 && l2 + l2Error >= 0.0 &&
            l0 - l0Error <= 1.0 && l1 - l1Error <= 1.0 && l2 - l2Error <= 1.0;
        var ab = new Vector3d(ux, uy, uz);
        var ac = new Vector3d(vx, vy, vz);
        var lifted = new Point3d(a.X + l1 * ux + l2 * vx,
            a.Y + l1 * uy + l2 * vy, a.Z + l1 * uz + l2 * vz);
        residual = point.DistanceTo(lifted);
        var abLength = ab.Length;
        var acLength = ac.Length;
        var originMagnitude = Math.Sqrt(a.X * a.X + a.Y * a.Y + a.Z * a.Z);
        var operationMagnitude = originMagnitude + Math.Abs(l1) * abLength + Math.Abs(l2) * acLength;
        reconstructionError = RoundUp(l1Error * abLength + l2Error * acLength +
            unitRoundoff * operationMagnitude * 8.0);
        return lifted.IsValid && double.IsFinite(residual) && double.IsFinite(abLength) &&
            double.IsFinite(acLength) && double.IsFinite(operationMagnitude) &&
            double.IsFinite(reconstructionError) && residual + reconstructionError <= tolerance;
    }

    private static bool TryDifference(double left, double right, out double value, out double error)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        value = left - right;
        error = 0.0;
        if (!double.IsFinite(left) || !double.IsFinite(right) || !double.IsFinite(value)) return false;
        if (left == right || left == 0.0 || right == 0.0 ||
            Math.Sign(left) == Math.Sign(right) && Math.Min(Math.Abs(left), Math.Abs(right)) * 2.0 >=
                Math.Max(Math.Abs(left), Math.Abs(right)))
        {
            return value == 0.0 || Math.Abs(value) >= 2.2250738585072014e-308;
        }

        if (value == 0.0 || Math.Abs(value) < 2.2250738585072014e-308) return false;
        error = RoundUp(unitRoundoff * (Math.Abs(left) + Math.Abs(right)));
        return double.IsFinite(error);
    }

    private static bool TryDeterminant(double x0, double x0Error, double y0, double y0Error,
        double x1, double x1Error, double y1, double y1Error,
        out double determinant, out double error)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        determinant = error = 0.0;
        if (!TryProduct(x0, y1, out var first) || !TryProduct(y0, x1, out var second)) return false;
        var firstError = RoundUp(unitRoundoff * Math.Abs(first) + Math.Abs(x0) * y1Error +
            Math.Abs(y1) * x0Error + x0Error * y1Error);
        var secondError = RoundUp(unitRoundoff * Math.Abs(second) + Math.Abs(y0) * x1Error +
            Math.Abs(x1) * y0Error + y0Error * x1Error);
        determinant = first - second;
        var absoluteProducts = RoundUp(Math.Abs(first) + Math.Abs(second));
        error = RoundUp(firstError + secondError + unitRoundoff * absoluteProducts);
        return double.IsFinite(determinant) && double.IsFinite(error) &&
            (absoluteProducts == 0.0 || error >= 2.2250738585072014e-308);
    }

    private static bool TryProduct(double left, double right, out double product)
    {
        product = left * right;
        if (!double.IsFinite(product)) return false;
        return left == 0.0 || right == 0.0 ||
            Math.Abs(product) >= 2.2250738585072014e-308;
    }

    private static bool TryRatioWithError(double numerator, double numeratorError,
        double denominator, double denominatorError, out double ratio, out double ratioError)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        ratio = ratioError = 0.0;
        var denominatorLower = Math.Abs(denominator) - denominatorError;
        if (!double.IsFinite(numerator) || !double.IsFinite(numeratorError) || numeratorError < 0.0 ||
            !double.IsFinite(denominatorLower) || denominatorLower <= 0.0) return false;
        ratio = numerator / denominator;
        if (!double.IsFinite(ratio)) return false;
        ratioError = RoundUp((numeratorError + Math.Abs(ratio) * denominatorError) /
            denominatorLower + unitRoundoff * Math.Abs(ratio));
        return double.IsFinite(ratioError);
    }

    private static double RoundUp(double value) =>
        !double.IsFinite(value) || value <= 0.0 ? value : Math.BitIncrement(value);

    private static bool TrySplitC2Edge(Mesh mesh, List<int> sourceFaces, List<int> parentFacets,
        List<Point2d> vertexUvs, IReadOnlyDictionary<int, FaceChart> originalCharts, int edgeIndex, int parentFacet,
        int sourceFace, FaceChart originalChart, Point3d certifiedPoint, Point2d expectedUv,
        double worldBound, double tolerance, out int selectedVertex, out int ancestryCandidateChecks,
        out string failure)
    {
        selectedVertex = -1;
        ancestryCandidateChecks = 0;
        failure = string.Empty;
        var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
        var direction = line.To - line.From;
        var lengthSquared = direction.SquareLength;
        var currentParameter = ((certifiedPoint - line.From) * direction) / lengthSquared;
        var edgeResidual = line.From.IsValid && line.To.IsValid && double.IsFinite(currentParameter)
            ? certifiedPoint.DistanceTo(line.PointAt(currentParameter) )
            : double.NaN;
        if (!line.From.IsValid || !line.To.IsValid || !double.IsFinite(lengthSquared) || lengthSquared <= 0.0 ||
            !double.IsFinite(currentParameter) || currentParameter <= 0.0 || currentParameter >= 1.0 ||
            !double.IsFinite(edgeResidual) || !double.IsFinite(worldBound) || worldBound < 0.0 ||
            worldBound + edgeResidual > tolerance)
        {
            failure = "C2 current EdgeLine finite e or certified-point residual is invalid";
            return false;
        }

        var incidentFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        var topologyEnds = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        if (incidentFaces is null || incidentFaces.Length == 0 || incidentFaces.Length > 2 ||
            topologyEnds.Count != 2)
        {
            failure = "C2 source native edge has empty or non-manifold incident geometry";
            return false;
        }

        var preIncidentFaceIndices = incidentFaces.Distinct().ToArray();
        if (preIncidentFaceIndices.Length != incidentFaces.Length ||
            preIncidentFaceIndices.Any(index => index < 0 || index >= mesh.Faces.Count ||
                index >= parentFacets.Count))
        {
            failure = "C2 source native edge has invalid or duplicate pre-mutation incident face indices";
            return false;
        }

        if (!preIncidentFaceIndices.Any(index => parentFacets[index] == parentFacet))
        {
            failure = "C2 source native edge has no certified parent-facet incident face";
            return false;
        }

        var endpointCopies0 = mesh.TopologyVertices.MeshVertexIndices(topologyEnds.I);
        var endpointCopies1 = mesh.TopologyVertices.MeshVertexIndices(topologyEnds.J);
        if (endpointCopies0 is null || endpointCopies0.Length == 0 ||
            endpointCopies1 is null || endpointCopies1.Length == 0)
        {
            failure = "C2 native edge endpoint has no actual Mesh vertex copies";
            return false;
        }

        var oldFaces = new List<C2FaceSnapshot>(mesh.Faces.Count);
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            oldFaces.Add(new C2FaceSnapshot(mesh.Faces.GetFace(faceIndex),
                sourceFaces[faceIndex], parentFacets[faceIndex]));
        }

        var oldVertexCount = mesh.Vertices.Count;
        var oldVertexPoints = new Point3d[oldVertexCount];
        for (var index = 0; index < oldVertexCount; index++)
        {
            oldVertexPoints[index] = mesh.Vertices.Point3dAt(index);
        }

        var oldUvCount = vertexUvs.Count;
        var oldTextureCount = mesh.TextureCoordinates.Count;
        var oldColorCount = mesh.VertexColors.Count;
        var oldNormalCount = mesh.Normals.Count;

        // P3: reject a pre-existing nonempty but misaligned optional channel BEFORE any mutation. Absent
        // channels stay absent; an enabled channel must already align with the current actual vertices.
        if ((oldTextureCount != 0 && oldTextureCount != oldVertexCount) ||
            (oldColorCount != 0 && oldColorCount != oldVertexCount) ||
            (oldNormalCount != 0 && oldNormalCount != oldVertexCount))
        {
            failure = "C2 H1 pre-existing per-vertex attribute array is misaligned before mutation";
            return false;
        }

        // P2: split at the single finite Native EdgeLine.PointAt(currentParameter) location, already proven
        // within worldBound + edgeResidual <= tolerance, instead of an appended near-but-not-on W1 point.
        var nativePoint = line.PointAt(currentParameter);
        if (!nativePoint.IsValid || nativePoint.DistanceTo(certifiedPoint) > tolerance)
        {
            failure = "C2 H1 native split point is invalid or outside the certified tolerance";
            return false;
        }

        // H1 split via the Owner-decided minimal explicit reconstruction (IP-07 section 11.14.5 U2 H1
        // split): never consume the native Mesh.TopologyEdges.SplitEdge post-state. Emit exactly one new
        // actual vertex per distinct incident (SourceFace, ParentFacet); both child triangles of one
        // original parent facet share that single owner vertex, while sides with a different
        // SourceFace/ParentFacet stay distinct actual copies at the same native topology location.
        // Unaffected faces keep their slots and actual indices and the UV sidecar stays pure-append.
        // No weld/coordinate-dedupe/nearest, no global ancestry rebuild, no DeleteFaces/Compact/SplitEdge.
        var incidentSides = new List<(int FaceIndex, int A, int B, int C, int SourceFace, int ParentFacet)>();
        foreach (var faceIndex in preIncidentFaceIndices)
        {
            var face = mesh.Faces.GetFace(faceIndex);
            if (!face.IsTriangle)
            {
                failure = "C2 H1 incident face is not a triangle after W7 Quad materialization";
                return false;
            }

            var corners = new[] { face.A, face.B, face.C };
            var cutCorner = -1;
            for (var corner = 0; corner < 3; corner++)
            {
                var first = mesh.TopologyVertices.TopologyVertexIndex(corners[corner]);
                var second = mesh.TopologyVertices.TopologyVertexIndex(corners[(corner + 1) % 3]);
                if ((first == topologyEnds.I && second == topologyEnds.J) ||
                    (first == topologyEnds.J && second == topologyEnds.I))
                {
                    cutCorner = corner;
                    break;
                }
            }

            if (cutCorner < 0)
            {
                failure = "C2 H1 incident triangle does not carry the certified native edge as one directed cycle edge";
                return false;
            }

            incidentSides.Add((faceIndex, corners[cutCorner], corners[(cutCorner + 1) % 3],
                corners[(cutCorner + 2) % 3], sourceFaces[faceIndex], parentFacets[faceIndex]));
        }

        if (incidentSides.Count < 1 || incidentSides.Count > 2)
        {
            failure = "C2 H1 native edge does not have one or two distinct incident triangles";
            return false;
        }

        var ownerVertices = new List<(int SourceFace, int ParentFacet, int Vertex, Point2d Uv)>();
        foreach (var side in incidentSides)
        {
            if (ownerVertices.Any(owner => owner.SourceFace == side.SourceFace &&
                    owner.ParentFacet == side.ParentFacet))
            {
                continue;
            }

            if (!originalCharts.TryGetValue(side.ParentFacet, out var sideChart) ||
                sideChart.SourceFace != side.SourceFace)
            {
                failure = "C2 H1 incident side has no immutable original parent-facet chart";
                return false;
            }

            var sideUv = side.SourceFace == sourceFace && side.ParentFacet == parentFacet
                ? expectedUv
                : (sideChart.TrySourceUvFromWorld(certifiedPoint, tolerance, out var chartUv)
                    ? chartUv
                    : default);
            if (!sideUv.IsValid ||
                !sideChart.TryValidateUvBirth(sideUv, sideUv, certifiedPoint, worldBound,
                    nativePoint, 0.0, tolerance, out _, out _))
            {
                failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 H1 per-(SourceFace,ParentFacet) owner UV does not fit its chart";
                return false;
            }

            var sideParameter = mesh.TopologyVertices.TopologyVertexIndex(side.A) == topologyEnds.I
                ? currentParameter
                : 1.0 - currentParameter;
            if (!TryAppendInterpolatedVertexAttributes(mesh, new MeshFace(side.A, side.B, side.C),
                    1.0 - sideParameter, sideParameter, 0.0, out failure))
            {
                return false;
            }

            var ownerVertex = mesh.Vertices.Add(nativePoint);
            if (ownerVertex < oldVertexCount || ownerVertex >= mesh.Vertices.Count ||
                mesh.Vertices.Point3dAt(ownerVertex).DistanceTo(nativePoint) > tolerance)
            {
                failure = "C2 H1 Vertices.Add did not emit a traceable certified owner vertex";
                return false;
            }

            ownerVertices.Add((side.SourceFace, side.ParentFacet, ownerVertex, sideUv));
        }

        if (!ownerVertices.Any(owner => owner.SourceFace == sourceFace && owner.ParentFacet == parentFacet))
        {
            failure = "C2 H1 certified parent-facet side has no owner vertex";
            return false;
        }

        var oldFaceCount = mesh.Faces.Count;
        var postFaceSources = new List<int>(sourceFaces);
        var postParentFacets = new List<int>(parentFacets);
        var postFacesByNewVertex = new Dictionary<int, List<int>>();
        var addedFaceAncestors = new List<int>();
        foreach (var side in incidentSides)
        {
            var owner = ownerVertices.Single(item => item.SourceFace == side.SourceFace &&
                item.ParentFacet == side.ParentFacet);
            if (!mesh.Faces.SetFace(side.FaceIndex, side.A, owner.Vertex, side.C))
            {
                failure = "C2 H1 Faces.SetFace returned false for old slot " + side.FaceIndex;
                return false;
            }

            var addedFace = mesh.Faces.AddFace(owner.Vertex, side.B, side.C);
            if (addedFace < 0 || addedFace != mesh.Faces.Count - 1 || addedFace != postFaceSources.Count)
            {
                failure = "C2 H1 Faces.AddFace did not append one traceable child face";
                return false;
            }

            postFaceSources.Add(side.SourceFace);
            postParentFacets.Add(side.ParentFacet);
            addedFaceAncestors.Add(side.FaceIndex);
            if (!postFacesByNewVertex.TryGetValue(owner.Vertex, out var ownerFaces))
            {
                ownerFaces = new List<int>();
                postFacesByNewVertex.Add(owner.Vertex, ownerFaces);
            }

            ownerFaces.Add(side.FaceIndex);
            ownerFaces.Add(addedFace);
        }

        if (mesh.Faces.Count != oldFaceCount + incidentSides.Count ||
            postFaceSources.Count != mesh.Faces.Count)
        {
            failure = "C2 H1 reconstruction did not add exactly one child triangle per incident face";
            return false;
        }

        var postAncestors = new int[mesh.Faces.Count];
        for (var faceIndex = 0; faceIndex < oldFaceCount; faceIndex++)
        {
            postAncestors[faceIndex] = faceIndex;
        }

        for (var addedIndex = 0; addedIndex < addedFaceAncestors.Count; addedIndex++)
        {
            postAncestors[oldFaceCount + addedIndex] = addedFaceAncestors[addedIndex];
        }

        var newVertices = ownerVertices.Select(owner => owner.Vertex).ToHashSet();
        ancestryCandidateChecks = 0;

        var selectedCopies = newVertices.Where(index => postFacesByNewVertex.TryGetValue(index, out var faces) &&
            faces.Any(faceIndex => postFaceSources[faceIndex] == sourceFace &&
                                   postParentFacets[faceIndex] == parentFacet)).ToArray();
        if (selectedCopies.Length != 1)
        {
            failure = "C2 SplitEdge did not produce one unique actual vertex for the certified source owner; " +
                "sourceFace=" + sourceFace + ",parentFacet=" + parentFacet + ",newActualVertices=" +
                string.Join(",", newVertices) + ",selectedCopies=" + string.Join(",", selectedCopies) +
                ",postSourceFaces=" + string.Join(",", postFaceSources) +
                ",postParentFacets=" + string.Join(",", postParentFacets);
            return false;
        }

        var uvByNewVertex = new Dictionary<int, Point2d>();
        foreach (var newVertex in newVertices)
        {
            if (!postFacesByNewVertex.TryGetValue(newVertex, out var incidentPostFaces) ||
                incidentPostFaces.Count == 0)
            {
                failure = "C2 SplitEdge actual vertex is not referenced by a post-mutation face";
                return false;
            }

            Point2d? assignedUv = null;
            var assignedSourceFace = -1;
            FaceChart? assignedChart = null;
            var actualWorld = mesh.Vertices.Point3dAt(newVertex);
            foreach (var faceIndex in incidentPostFaces)
            {
                var currentSourceFace = postFaceSources[faceIndex];
                var oldFace = oldFaces[postAncestors[faceIndex]];
                var currentParentFacet = postParentFacets[faceIndex];
                if (!originalCharts.TryGetValue(currentParentFacet, out var currentChart) ||
                    currentChart.SourceFace != currentSourceFace)
                {
                    failure = "C2 SplitEdge actual vertex has no immutable chart for its own SourceFace/ParentFacet birth";
                    return false;
                }

                var oldEndpointFrom = oldFace.Vertices.Where(index =>
                    (endpointCopies0.Contains(index) || endpointCopies1.Contains(index)) &&
                    oldVertexPoints[index].DistanceTo(line.From) <= tolerance).ToArray();
                var oldEndpointTo = oldFace.Vertices.Where(index =>
                    (endpointCopies0.Contains(index) || endpointCopies1.Contains(index)) &&
                    oldVertexPoints[index].DistanceTo(line.To) <= tolerance).ToArray();
                if (oldEndpointFrom.Length != 1 || oldEndpointTo.Length != 1 ||
                    oldEndpointFrom[0] == oldEndpointTo[0] || oldEndpointFrom[0] >= oldUvCount ||
                    oldEndpointTo[0] >= oldUvCount)
                {
                    failure = "C2 SplitEdge descendant has no unique per-face endpoint source-UV ancestry";
                    return false;
                }

                var uv0 = vertexUvs[oldEndpointFrom[0]];
                var uv1 = vertexUvs[oldEndpointTo[0]];
                var uv = new Point2d(uv0.X + currentParameter * (uv1.X - uv0.X),
                    uv0.Y + currentParameter * (uv1.Y - uv0.Y));
                if (!uv.IsValid)
                {
                    failure = "C2 SplitEdge source-face chart produced a non-finite UV birth";
                    return false;
                }

                if (!currentChart.TryValidateUvBirth(uv, uv, certifiedPoint, worldBound,
                        actualWorld, 0.0, tolerance, out _, out _))
                {
                    failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 SplitEdge per-copy UV does not forward-lift to the certified event and actual vertex";
                    return false;
                }

                if (assignedUv.HasValue && assignedSourceFace != currentSourceFace)
                {
                    failure = "C2 one actual SplitEdge vertex is shared by distinct SourceFace owners; " +
                        "the per-actual-vertex source map cannot preserve both local UV charts";
                    return false;
                }

                if (assignedUv.HasValue && (assignedChart is null ||
                    !assignedChart.Value.TryValidateUvBirth(assignedUv.Value, uv, certifiedPoint,
                        worldBound, actualWorld, 0.0, tolerance, out _, out _)))
                {
                    failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 one actual SplitEdge vertex has non-equivalent forward UV births within one SourceFace chart";
                    return false;
                }

                assignedUv = uv;
                assignedSourceFace = currentSourceFace;
                assignedChart = currentChart;
            }

            if (!assignedUv.HasValue)
            {
                failure = "C2 SplitEdge actual vertex has no source-UV birth";
                return false;
            }

            var storedUv = newVertex == selectedCopies[0] ? expectedUv : assignedUv.Value;
            var birthChart = newVertex == selectedCopies[0] ? originalChart : assignedChart!.Value;
            if (!birthChart.TryValidateUvBirth(storedUv, storedUv, certifiedPoint, worldBound,
                    actualWorld, 0.0, tolerance, out _, out _))
            {
                failure = "SOURCE_BIRTH_WORLD_MISMATCH: selected or seam-copy UV does not fit its original facet WorldBound";
                return false;
            }

            uvByNewVertex.Add(newVertex, storedUv);
        }

        if (mesh.TextureCoordinates.Count != (oldTextureCount == 0 ? 0 : mesh.Vertices.Count) ||
            mesh.VertexColors.Count != (oldColorCount == 0 ? 0 : mesh.Vertices.Count) ||
            mesh.Normals.Count != (oldNormalCount == 0 ? 0 : mesh.Vertices.Count))
        {
            failure = "C2 SplitEdge did not preserve complete native per-vertex shading/texture arrays";
            return false;
        }

        for (var index = oldVertexCount; index < mesh.Vertices.Count; index++)
        {
            if (!uvByNewVertex.TryGetValue(index, out var uv))
            {
                failure = "C2 SplitEdge created an actual vertex with no source UV";
                return false;
            }

            vertexUvs.Add(uv);
        }

        if (vertexUvs.Count != mesh.Vertices.Count)
        {
            failure = "C2 SplitEdge source-UV sidecar does not align with post-writeback vertices";
            return false;
        }

        sourceFaces.Clear();
        sourceFaces.AddRange(postFaceSources);
        parentFacets.Clear();
        parentFacets.AddRange(postParentFacets);

        if (!vertexUvs[selectedCopies[0]].Equals(expectedUv) ||
            !originalChart.TryValidateUvBirth(expectedUv, vertexUvs[selectedCopies[0]], certifiedPoint,
                worldBound, mesh.Vertices.Point3dAt(selectedCopies[0]), 0.0, tolerance, out _, out _))
        {
            failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 SplitEdge did not preserve the exact source-event UV on its unique owner vertex";
            return false;
        }

        var candidateTopologyVertex = mesh.TopologyVertices.TopologyVertexIndex(selectedCopies[0]);
        if (candidateTopologyVertex < 0)
        {
            failure = "C2 SplitEdge new topology vertex index is invalid";
            return false;
        }

        var candidateTopologyPoint = mesh.TopologyVertices[candidateTopologyVertex];
        if (!candidateTopologyPoint.IsValid ||
            new Point3d(candidateTopologyPoint.X, candidateTopologyPoint.Y, candidateTopologyPoint.Z)
                .DistanceTo(nativePoint) > tolerance)
        {
            failure = "C2 SplitEdge new topology vertex does not match the certified World point";
            return false;
        }

        if (!TryFindCurrentTopologyVertexForCopies(mesh, endpointCopies0, line.From, tolerance,
                out var currentEnd0) ||
            !TryFindCurrentTopologyVertexForCopies(mesh, endpointCopies1, line.To, tolerance,
                out var currentEnd1))
        {
            failure = "C2 SplitEdge could not rebind both old endpoint topology vertices";
            return false;
        }

        var successor0 = mesh.TopologyEdges.GetEdgeIndex(candidateTopologyVertex, currentEnd0);
        var successor1 = mesh.TopologyEdges.GetEdgeIndex(candidateTopologyVertex, currentEnd1);
        if (successor0 < 0 || successor1 < 0 || successor0 == successor1 ||
            !C2SuccessorEdgeMatches(mesh, successor0, nativePoint, line.From, tolerance) ||
            !C2SuccessorEdgeMatches(mesh, successor1, nativePoint, line.To, tolerance))
        {
            failure = "C2 SplitEdge post-state lacks two ancestry-proven successor native edges";
            return false;
        }

        if (!originalChart.TryLift(expectedUv, out var sourceWorld) ||
            sourceWorld.DistanceTo(certifiedPoint) > tolerance)
        {
            failure = "C2 SplitEdge point disagrees with the immutable original parent-facet chart";
            return false;
        }

        selectedVertex = selectedCopies[0];
        return true;
    }

    private static bool PointLiesOnSnapshotTriangle(Point3d point, Point3d a, Point3d b,
        Point3d c, double tolerance, double pointStorageBound)
    {
        // DL-7: real float32 storage bound forwarded instead of the legacy hardcoded 0.0.
        if (!TryStableFacetCoordinates(a, b, c, point, tolerance, pointStorageBound,
                out var l0, out var l1, out var l2, out var l0Error, out var l1Error,
                out var l2Error, out var residual, out var reconstructionError, out _))
        {
            return false;
        }

        var definitelyInside = l0 - l0Error >= 0.0 && l1 - l1Error >= 0.0 &&
            l2 - l2Error >= 0.0 && l0 + l0Error <= 1.0 &&
            l1 + l1Error <= 1.0 && l2 + l2Error <= 1.0;
        if (definitelyInside)
        {
            return double.IsFinite(reconstructionError) &&
                residual + reconstructionError <= tolerance;
        }

        // Boundary-uncertain or exterior projections use the true finite original edges,
        // with a bounded segment parameter. No infinite-line sum or mesh-wide nearest search.
        if (!TryPointSegmentDistance(point, a, b, out var distanceAB, out var errorAB) ||
            !TryPointSegmentDistance(point, b, c, out var distanceBC, out var errorBC) ||
            !TryPointSegmentDistance(point, c, a, out var distanceCA, out var errorCA))
        {
            return false;
        }

        var upper = Math.Min(distanceAB + errorAB,
            Math.Min(distanceBC + errorBC, distanceCA + errorCA));
        var lower = Math.Min(Math.Max(0.0, distanceAB - errorAB),
            Math.Min(Math.Max(0.0, distanceBC - errorBC), Math.Max(0.0, distanceCA - errorCA)));
        return double.IsFinite(upper) && double.IsFinite(lower) &&
            (upper <= tolerance || lower > tolerance) && upper <= tolerance;
    }

    private static bool TryPointSegmentDistance(Point3d point, Point3d start, Point3d end,
        out double distance, out double error)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        distance = error = double.NaN;
        if (!point.IsValid || !start.IsValid || !end.IsValid ||
            !TryDifference(end.X, start.X, out var ex, out _) ||
            !TryDifference(end.Y, start.Y, out var ey, out _) ||
            !TryDifference(end.Z, start.Z, out var ez, out _) ||
            !TryDifference(point.X, start.X, out var wx, out _) ||
            !TryDifference(point.Y, start.Y, out var wy, out _) ||
            !TryDifference(point.Z, start.Z, out var wz, out _)) return false;

        var lengthSquared = ex * ex + ey * ey + ez * ez;
        var dot = wx * ex + wy * ey + wz * ez;
        if (!double.IsFinite(lengthSquared) || lengthSquared <= 0.0 ||
            !double.IsFinite(dot) || lengthSquared < 2.2250738585072014e-308) return false;
        var parameter = Math.Clamp(dot / lengthSquared, 0.0, 1.0);
        var dx = wx - parameter * ex;
        var dy = wy - parameter * ey;
        var dz = wz - parameter * ez;
        distance = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        var coordinateMagnitude = Math.Abs(point.X) + Math.Abs(point.Y) + Math.Abs(point.Z) +
            Math.Abs(start.X) + Math.Abs(start.Y) + Math.Abs(start.Z) +
            Math.Abs(end.X) + Math.Abs(end.Y) + Math.Abs(end.Z);
        error = RoundUp(64.0 * unitRoundoff * coordinateMagnitude +
            16.0 * unitRoundoff * (Math.Abs(wx) + Math.Abs(wy) + Math.Abs(wz) +
                Math.Abs(ex) + Math.Abs(ey) + Math.Abs(ez) + distance));
        return double.IsFinite(parameter) && double.IsFinite(dx) && double.IsFinite(dy) &&
            double.IsFinite(dz) && double.IsFinite(distance) && double.IsFinite(error);
    }

    private static bool TryFindCurrentTopologyVertexForCopies(Mesh mesh, int[] oldCopies,
        Point3d expectedPoint, double tolerance, out int topologyVertex)
    {
        topologyVertex = -1;
        var matches = new HashSet<int>();
        foreach (var actual in oldCopies)
        {
            if (actual < 0 || actual >= mesh.Vertices.Count ||
                mesh.Vertices.Point3dAt(actual).DistanceTo(expectedPoint) > tolerance)
            {
                return false;
            }

            var current = mesh.TopologyVertices.TopologyVertexIndex(actual);
            if (current < 0)
            {
                return false;
            }

            matches.Add(current);
        }

        if (matches.Count != 1)
        {
            return false;
        }

        topologyVertex = matches.Single();
        return true;
    }

    private static bool C2SuccessorEdgeMatches(Mesh mesh, int edgeIndex,
        Point3d expectedStart, Point3d expectedEnd, double tolerance)
    {
        if (edgeIndex < 0)
        {
            return false;
        }

        var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
        var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        var direct = line.From.DistanceTo(expectedStart) <= tolerance &&
                     line.To.DistanceTo(expectedEnd) <= tolerance;
        var reverse = line.To.DistanceTo(expectedStart) <= tolerance &&
                      line.From.DistanceTo(expectedEnd) <= tolerance;
        return line.From.IsValid && line.To.IsValid && (direct || reverse) &&
               connectedFaces is { Length: > 0 and <= 2 };
    }

    private static bool TryReadC2NativePathEdge(Mesh mesh, int edgeIndex, int fromTopology,
        int toTopology, double s0, double s1, int incidence, double maxWorldDeviation,
        out C2NativeEdge edge, out string failure)
    {
        edge = default;
        failure = string.Empty;
        if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count || fromTopology < 0 ||
            toTopology < 0 || fromTopology == toTopology || !double.IsFinite(s0) ||
            !double.IsFinite(s1) || s0 < 0.0 || s1 > 1.0 || s1 <= s0 || incidence != 2 ||
            !double.IsFinite(maxWorldDeviation) || maxWorldDeviation < 0.0)
        {
            failure = "C2 final path edge has invalid directed native identity or partition values";
            return false;
        }

        var nativeEnds = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (nativeEnds.Count != 2 || connected is null || connected.Length != 2 ||
            connected[0] == connected[1] ||
            !(nativeEnds.I == fromTopology && nativeEnds.J == toTopology ||
              nativeEnds.I == toTopology && nativeEnds.J == fromTopology))
        {
            failure = "C2 final path edge lost its real two-face topology incidence";
            return false;
        }

        var sides = new List<C2NativePathSide>(2);
        foreach (var faceSlot in connected)
        {
            if (faceSlot < 0 || faceSlot >= mesh.Faces.Count)
            {
                failure = "C2 final path edge has an invalid incident face slot";
                return false;
            }

            var faceEdges = mesh.TopologyEdges.GetEdgesForFace(faceSlot);
            var corners = FaceVertices(mesh.Faces.GetFace(faceSlot));
            if (faceEdges is null || faceEdges.Count(value => value == edgeIndex) != 1)
            {
                failure = "C2 final path edge is absent or duplicated in an incident face edge cycle";
                return false;
            }

            var matches = new List<C2NativePathSide>();
            for (var ordinal = 0; ordinal < corners.Length; ordinal++)
            {
                var actualFrom = corners[ordinal];
                var actualTo = corners[(ordinal + 1) % corners.Length];
                var topologyFrom = mesh.TopologyVertices.TopologyVertexIndex(actualFrom);
                var topologyTo = mesh.TopologyVertices.TopologyVertexIndex(actualTo);
                if (topologyFrom == nativeEnds.I && topologyTo == nativeEnds.J ||
                    topologyFrom == nativeEnds.J && topologyTo == nativeEnds.I)
                {
                    matches.Add(new C2NativePathSide(faceSlot, ordinal, actualFrom, actualTo,
                        topologyFrom, topologyTo));
                }
            }

            if (matches.Count != 1)
            {
                failure = "C2 final path edge has no unique directed local FaceCorner ordinal";
                return false;
            }

            sides.Add(matches[0]);
        }

        if (sides.Count != 2 || sides[0].FaceSlot == sides[1].FaceSlot ||
            sides[0].TopologyFrom != sides[1].TopologyTo ||
            sides[0].TopologyTo != sides[1].TopologyFrom)
        {
            failure = "C2 final path edge incident face corners are not oppositely oriented";
            return false;
        }

        edge = new C2NativeEdge(edgeIndex, fromTopology, toTopology, s0, s1,
            incidence, maxWorldDeviation, sides);
        return true;
    }

    private static bool TryFindCompleteNativeEdgePath(Mesh mesh, IReadOnlyList<int> parentFacets,
        int parentFacet, int startVertex, int endVertex, Point3d start, Point3d end,
        double tolerance, out C2NativePath path, out string failure)
    {
        path = default;
        failure = string.Empty;
        var sourceDirection = end - start;
        var sourceLengthSquared = sourceDirection.SquareLength;
        var actualStart = mesh.Vertices.Point3dAt(startVertex);
        var actualEnd = mesh.Vertices.Point3dAt(endVertex);
        var actualDirection = actualEnd - actualStart;
        var actualLengthSquared = actualDirection.SquareLength;
        if (!start.IsValid || !end.IsValid || !double.IsFinite(sourceLengthSquared) || sourceLengthSquared <= 0.0 ||
            !actualStart.IsValid || !actualEnd.IsValid || !double.IsFinite(actualLengthSquared) ||
            actualLengthSquared <= 0.0 || actualStart.DistanceTo(start) > tolerance ||
            actualEnd.DistanceTo(end) > tolerance)
        {
            failure = "C2 native path endpoints do not preserve the finite source facet chord";
            return false;
        }

        var startTopology = mesh.TopologyVertices.TopologyVertexIndex(startVertex);
        var endTopology = mesh.TopologyVertices.TopologyVertexIndex(endVertex);
        if (startTopology < 0 || endTopology < 0 || startTopology == endTopology)
        {
            failure = "C2 source endpoints do not identify two current topology vertices";
            return false;
        }

        var maxWorldDeviation = Math.Max(actualStart.DistanceTo(start), actualEnd.DistanceTo(end));
        var candidates = new List<(int Edge, int From, int To, double S0, double S1, int Incidence,
            double MaxDeviation)>();
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connected is null || !connected.Any(face => parentFacets[face] == parentFacet))
            {
                continue;
            }

            var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
            var s0 = ((line.From - actualStart) * actualDirection) / actualLengthSquared;
            var s1 = ((line.To - actualStart) * actualDirection) / actualLengthSquared;
            var actualQ0 = actualStart + s0 * actualDirection;
            var actualQ1 = actualStart + s1 * actualDirection;
            var sourceS0 = ((line.From - start) * sourceDirection) / sourceLengthSquared;
            var sourceS1 = ((line.To - start) * sourceDirection) / sourceLengthSquared;
            var sourceQ0 = start + Math.Max(0.0, Math.Min(1.0, sourceS0)) * sourceDirection;
            var sourceQ1 = start + Math.Max(0.0, Math.Min(1.0, sourceS1)) * sourceDirection;
            var deviation0 = line.From.DistanceTo(sourceQ0);
            var deviation1 = line.To.DistanceTo(sourceQ1);
            if (!double.IsFinite(s0) || !double.IsFinite(s1) || !double.IsFinite(sourceS0) ||
                !double.IsFinite(sourceS1) || !actualQ0.IsValid || !actualQ1.IsValid ||
                !sourceQ0.IsValid || !sourceQ1.IsValid || !double.IsFinite(deviation0) ||
                !double.IsFinite(deviation1) || line.From.DistanceTo(actualQ0) > tolerance ||
                line.To.DistanceTo(actualQ1) > tolerance || s0 < 0.0 || s0 > 1.0 ||
                s1 < 0.0 || s1 > 1.0 || s0 == s1 || deviation0 > tolerance || deviation1 > tolerance)
            {
                continue;
            }

            var topologyEnds = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            if (topologyEnds.Count != 2)
            {
                failure = "C2 current native edge has no two topology endpoints";
                return false;
            }

            var copiesI = mesh.TopologyVertices.MeshVertexIndices(topologyEnds.I);
            var copiesJ = mesh.TopologyVertices.MeshVertexIndices(topologyEnds.J);
            if (copiesI is null || copiesI.Length == 0 || copiesJ is null || copiesJ.Length == 0)
            {
                failure = "C2 current topology endpoint has no actual vertex copies for EdgeLine binding";
                return false;
            }

            var distanceI = copiesI.Min(index => mesh.Vertices.Point3dAt(index).DistanceTo(line.From));
            var distanceJ = copiesJ.Min(index => mesh.Vertices.Point3dAt(index).DistanceTo(line.From));
            if (!double.IsFinite(distanceI) || !double.IsFinite(distanceJ) ||
                Math.Min(distanceI, distanceJ) > tolerance || distanceI == distanceJ)
            {
                failure = "C2 current EdgeLine direction cannot be bound uniquely to its topology endpoints; edge=" +
                    edgeIndex + ",topology=" + topologyEnds.I + "," + topologyEnds.J + ",fromDistances=" +
                    distanceI + "," + distanceJ + ",length=" + line.Length;
                return false;
            }

            var lineFromTopology = distanceI < distanceJ ? topologyEnds.I : topologyEnds.J;
            var lineToTopology = distanceI < distanceJ ? topologyEnds.J : topologyEnds.I;
            var from = lineFromTopology;
            var to = lineToTopology;
            if (s0 > s1)
            {
                (s0, s1) = (s1, s0);
                (from, to) = (to, from);
            }

            candidates.Add((edgeIndex, from, to, s0, s1, connected.Length,
                Math.Max(deviation0, deviation1)));
        }

        var ordered = candidates.OrderBy(item => item.S0).ThenBy(item => item.S1).ToArray();
        var cursor = startTopology;
        var progress = 0.0;
        var edgeCount = 0;
        var minimumIncidence = int.MaxValue;
        var seen = new HashSet<int>();
        var verifiedEdges = new List<C2NativeEdge>();
        var sEnvelope = UnitParameterEnvelope();
        while (cursor != endTopology)
        {
            var next = ordered.Where(item => item.From == cursor &&
                    Math.Abs(item.S0 - progress) <= sEnvelope && !seen.Contains(item.Edge))
                .ToArray();
            if (next.Length == 0)
            {
                // An incomplete path is the ordinary H0 miss; H2 must get a chance to
                // materialize the chord. Structural ambiguity remains a hard failure.
                return false;
            }

            if (next.Length != 1)
            {
                failure = "C2 current native cut-edge path branches or repeats an edge";
                return false;
            }

            var edge = next[0];
            if (edge.To == cursor || edge.S1 <= edge.S0)
            {
                failure = "C2 current native cut-edge path has no strict directed progress";
                return false;
            }

            if (edge.Incidence != 2)
            {
                failure = "C2 complete source chord is not a two-face shared native edge";
                return false;
            }

            if (!TryReadC2NativePathEdge(mesh, edge.Edge, edge.From, edge.To,
                    edge.S0, edge.S1, edge.Incidence, edge.MaxDeviation,
                    out var edgeFact, out failure))
            {
                return false;
            }

            seen.Add(edge.Edge);
            verifiedEdges.Add(edgeFact);
            edgeCount++;
            minimumIncidence = Math.Min(minimumIncidence, edge.Incidence);
            maxWorldDeviation = Math.Max(maxWorldDeviation, edge.MaxDeviation);
            cursor = edge.To;
            progress = edge.S1;
            if (Math.Abs(progress - 1.0) <= sEnvelope && cursor != endTopology)
            {
                failure = "C2 native edge path reaches the chord end at a different topology vertex";
                return false;
            }
        }

        if (edgeCount == 0 || Math.Abs(progress - 1.0) > sEnvelope)
        {
            return false;
        }

        path = new C2NativePath(edgeCount, minimumIncidence, maxWorldDeviation, verifiedEdges);
        return true;
    }

    private static bool TryC2FaceComponentCount(Mesh mesh, out int componentCount)
    {
        componentCount = 0;
        var adjacency = Enumerable.Range(0, mesh.Faces.Count)
            .Select(_ => new List<int>()).ToArray();
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connected is null || connected.Any(face => face < 0 || face >= mesh.Faces.Count) ||
                connected.Length > 2 || connected.Length == 2 && connected[0] == connected[1])
            {
                return false;
            }

            if (connected.Length == 2)
            {
                adjacency[connected[0]].Add(connected[1]);
                adjacency[connected[1]].Add(connected[0]);
            }
        }

        var visited = new bool[mesh.Faces.Count];
        for (var start = 0; start < mesh.Faces.Count; start++)
        {
            if (visited[start]) continue;
            componentCount++;
            var pending = new Stack<int>();
            pending.Push(start);
            visited[start] = true;
            while (pending.Count > 0)
            {
                foreach (var next in adjacency[pending.Pop()])
                {
                    if (visited[next]) continue;
                    visited[next] = true;
                    pending.Push(next);
                }
            }
        }

        return true;
    }

    private static bool FaceEmbedsAllCorners(Mesh candidate, int faceIndex,
        IReadOnlyList<Point2d> vertexUvs, FaceChart chart)
    {
        var face = candidate.Faces.GetFace(faceIndex);
        foreach (var actual in new[] { face.A, face.B, face.C })
        {
            if (actual < 0 || actual >= vertexUvs.Count ||
                !chart.TryValidateWorldUvEmbedding(vertexUvs[actual], candidate.Vertices.Point3dAt(actual),
                    !candidate.Vertices.UseDoublePrecisionVertices, out _, out _, out _, out _))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// W2-V V1-S read-only publication gate. Every current child that carries a concrete
    /// <c>ParentFacet</c> must embed its actual SourceUV/World corners in exactly that written immutable
    /// original facet chart. A child that only fits the sibling facet fails <c>C2_PARENT_FACET_PUBLICATION_MISMATCH</c>;
    /// a child that fits both facets without independent positive-area proof fails
    /// <c>C2_PARENT_FACET_AMBIGUOUS</c>. This is an identity gate over the already-verified coverage, not a
    /// second facet classifier and not a repair of the strict final coverage proof.
    /// </summary>
    private static bool TryValidateC2ParentFacetPublication(Mesh source,
        BrepSourceEvaluationMap sourceMap, Mesh candidate, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs,
        IReadOnlyDictionary<int, FaceChart> originalCharts, out string failure)
    {
        failure = string.Empty;
        if (sourceMap is null || candidate is null || sourceFaces.Count != candidate.Faces.Count ||
            parentFacets.Count != candidate.Faces.Count || vertexUvs.Count != candidate.Vertices.Count)
        {
            failure = "C2_PARENT_FACET_PUBLICATION_MISMATCH: source map, candidate, or sidecars are misaligned";
            return false;
        }

        for (var faceIndex = 0; faceIndex < candidate.Faces.Count; faceIndex++)
        {
            var parentFacet = parentFacets[faceIndex];
            if (parentFacet < 0)
            {
                continue;
            }

            var parentFace = parentFacet / 2;
            if (parentFace < 0 || parentFace >= source.Faces.Count ||
                sourceFaces[faceIndex] != sourceMap.SourceFaceIndexByMeshFace[parentFace])
            {
                failure = "C2_PARENT_FACET_PUBLICATION_MISMATCH: child does not decode to its original " +
                    "SourceFace owner; face=" + faceIndex + ",parentFacet=" + parentFacet;
                return false;
            }

            if (!originalCharts.TryGetValue(parentFacet, out var claimedChart) || !claimedChart.IsValid ||
                claimedChart.SourceFace != sourceMap.SourceFaceIndexByMeshFace[parentFace])
            {
                failure = "C2_PARENT_FACET_PUBLICATION_MISMATCH: child has no immutable original chart for " +
                    "its written ParentFacet; face=" + faceIndex + ",parentFacet=" + parentFacet;
                return false;
            }

            var claimedEmbeds = FaceEmbedsAllCorners(candidate, faceIndex, vertexUvs, claimedChart);
            var siblingEmbeds = false;
            if (source.Faces.GetFace(parentFace).IsQuad &&
                originalCharts.TryGetValue(parentFacet ^ 1, out var siblingChart) && siblingChart.IsValid &&
                siblingChart.SourceFace == claimedChart.SourceFace)
            {
                siblingEmbeds = FaceEmbedsAllCorners(candidate, faceIndex, vertexUvs, siblingChart);
            }

            // The contradictory case the coverage proof's local sibling fallback can hide: the written
            // facet cannot embed the child while the sibling can. The published label is then not the one
            // the geometry proves.
            if (!claimedEmbeds && siblingEmbeds)
            {
                failure = "C2_PARENT_FACET_PUBLICATION_MISMATCH: child actual corners do not embed in its " +
                    "written original ParentFacet while the sibling facet does; face=" + faceIndex +
                    ",parentFacet=" + parentFacet;
                return false;
            }

            // Both facets embed within the numeric bound and there is no independent unique-owner proof.
            if (claimedEmbeds && siblingEmbeds)
            {
                failure = "C2_PARENT_FACET_AMBIGUOUS: child embeds in both original facets without a unique " +
                    "positive-area owner; face=" + faceIndex + ",parentFacet=" + parentFacet;
                return false;
            }
        }

        return true;
    }

    private static bool TryValidateC2OriginalFacetCoverageFinal(Mesh source,
        BrepSourceEvaluationMap sourceMap, Mesh candidate, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs,
        Dictionary<int, double> certifiedWorldBoundsByVertex,
        IReadOnlyDictionary<int, FaceChart> originalCharts, double tolerance, out string failure)
    {
        failure = string.Empty;
        if (source is null || sourceMap is null || candidate is null || originalCharts is null ||
            sourceFaces.Count != candidate.Faces.Count || parentFacets.Count != candidate.Faces.Count ||
            vertexUvs.Count != candidate.Vertices.Count ||
            sourceMap.SourceFaceIndexByMeshFace.Count != source.Faces.Count ||
            sourceMap.SurfaceParameterByMeshVertex.Count != source.Vertices.Count ||
            !double.IsFinite(tolerance) || tolerance <= 0.0)
        {
            failure = "C2 facet coverage source, candidate, map, sidecars, or tolerance are invalid";
            return false;
        }

        var originalQuadsByCorners = new Dictionary<(int Count, int A, int B, int C, int D), List<int>>();
        for (var faceIndex = 0; faceIndex < source.Faces.Count; faceIndex++)
        {
            var face = source.Faces.GetFace(faceIndex);
            if (!face.IsQuad) continue;
            var key = C2UnorientedCornerKey(FaceVertices(face));
            if (!originalQuadsByCorners.TryGetValue(key, out var owners))
            {
                owners = new List<int>();
                originalQuadsByCorners.Add(key, owners);
            }

            owners.Add(faceIndex);
        }

        var unchangedQuads = new HashSet<int>();
        var facetFaces = new Dictionary<int, List<int>>();
        for (var faceIndex = 0; faceIndex < candidate.Faces.Count; faceIndex++)
        {
            var face = candidate.Faces.GetFace(faceIndex);
            var parentFacet = parentFacets[faceIndex];
            if (parentFacet < 0)
            {
                if (!face.IsQuad)
                {
                    failure = "C2 facet coverage found an unowned non-Quad candidate face";
                    return false;
                }

                var key = C2UnorientedCornerKey(FaceVertices(face));
                if (!originalQuadsByCorners.TryGetValue(key, out var owners) || owners.Count != 1)
                {
                    failure = "C2 unchanged Quad has no unique immutable original oriented face identity";
                    return false;
                }

                var originalFaceIndex = owners[0];
                var originalFace = source.Faces.GetFace(originalFaceIndex);
                var currentCorners = FaceVertices(face);
                var originalCorners = FaceVertices(originalFace);
                if (!HasSameC2OrientedCycle(currentCorners, originalCorners) ||
                    sourceFaces[faceIndex] != sourceMap.SourceFaceIndexByMeshFace[originalFaceIndex])
                {
                    failure = "C2 unchanged Quad orientation or SourceFace owner changed";
                    return false;
                }

                foreach (var vertex in originalCorners)
                {
                    if (!source.Vertices.Point3dAt(vertex).Equals(candidate.Vertices.Point3dAt(vertex)) ||
                        vertex >= vertexUvs.Count ||
                        sourceMap.SurfaceParameterByMeshVertex[vertex] != vertexUvs[vertex])
                    {
                        failure = "C2 unchanged Quad actual point or SourceUV sidecar changed";
                        return false;
                    }
                }

                if (!unchangedQuads.Add(originalFaceIndex))
                {
                    failure = "C2 original Quad was represented more than once as unchanged";
                    return false;
                }

                continue;
            }

            if (parentFacet / 2 < 0 || parentFacet / 2 >= source.Faces.Count ||
                sourceFaces[faceIndex] != sourceMap.SourceFaceIndexByMeshFace[parentFacet / 2])
            {
                failure = "C2 child face ParentFacet or original SourceFace owner is invalid";
                return false;
            }

            var sourceFace = source.Faces.GetFace(parentFacet / 2);
            if (!sourceFace.IsTriangle && !sourceFace.IsQuad || sourceFace.IsTriangle && parentFacet % 2 != 0)
            {
                failure = "C2 child face has an invalid original physical-facet key";
                return false;
            }

            // Facet propagation: a W7-selected Quad shares its physical diagonal between both facets. If the
            // assigned facet cannot embed all three corners of this child but the sibling can, group the
            // whole child under the sibling so the facet area/orientation computation stays on one
            // consistent immutable facet. The SourceFace owner is unchanged (parentFacet / 2 is the same).
            if (sourceFace.IsQuad && originalCharts.TryGetValue(parentFacet, out var assignedChart) &&
                assignedChart.IsValid && !FaceEmbedsAllCorners(candidate, faceIndex, vertexUvs, assignedChart) &&
                originalCharts.TryGetValue(parentFacet ^ 1, out var siblingChart) && siblingChart.IsValid &&
                FaceEmbedsAllCorners(candidate, faceIndex, vertexUvs, siblingChart))
            {
                parentFacet ^= 1;
            }

            if (!facetFaces.TryGetValue(parentFacet, out var group))
            {
                group = new List<int>();
                facetFaces.Add(parentFacet, group);
            }

            group.Add(faceIndex);
        }

        for (var originalFaceIndex = 0; originalFaceIndex < source.Faces.Count; originalFaceIndex++)
        {
            var originalFace = source.Faces.GetFace(originalFaceIndex);
            if (originalFace.IsQuad && unchangedQuads.Contains(originalFaceIndex)) continue;
            var facetCount = originalFace.IsQuad ? 2 : originalFace.IsTriangle ? 1 : 0;
            if (facetCount == 0)
            {
                failure = "C2 original source contains a face without a supported physical-facet chart";
                return false;
            }

            for (var facetIndex = 0; facetIndex < facetCount; facetIndex++)
            {
                var parentFacet = originalFaceIndex * 2 + facetIndex;
                if (!facetFaces.ContainsKey(parentFacet))
                {
                    failure = "C2 original physical facet has no current child coverage; ParentFacet=" + parentFacet;
                    return false;
                }
            }
        }

        foreach (var (parentFacet, faceIndices) in facetFaces)
        {
            if (!originalCharts.TryGetValue(parentFacet, out var chart) || !chart.IsValid ||
                chart.SourceFace != sourceMap.SourceFaceIndexByMeshFace[parentFacet / 2])
            {
                failure = "C2 original physical facet has no immutable valid chart; ParentFacet=" + parentFacet;
                return false;
            }

            var edgeUses = new Dictionary<int, List<(int Face, int From, int To)>>();
            var faceAdjacency = faceIndices.ToDictionary(face => face, _ => new List<int>());
            var vertexFaces = new Dictionary<int, HashSet<int>>();
            var vertexBarycentric = new Dictionary<int, (Point2d Barycentric, double Error)>();
            var totalFacetArea = 0.0;
            var totalFacetAreaError = 0.0;
            foreach (var faceIndex in faceIndices)
            {
                var face = candidate.Faces.GetFace(faceIndex);
                if (!face.IsTriangle)
                {
                    failure = "C2 original physical-facet child is not a triangle";
                    return false;
                }

                var corners = new[] { face.A, face.B, face.C };
                var uvCorners = new Point2d[3];
                for (var corner = 0; corner < 3; corner++)
                {
                    var actual = corners[corner];
                    if (actual < 0 || actual >= vertexUvs.Count || !vertexUvs[actual].IsValid)
                    {
                        failure = "C2 facet corner SourceUV or actual-vertex index is invalid; ParentFacet=" +
                            parentFacet + ",face=" + faceIndex + ",actual=" + actual;
                        return false;
                    }

                    var actualWorld = candidate.Vertices.Point3dAt(actual);
                    var cornerChart = chart;
                    var embeddingValid = cornerChart.TryValidateWorldUvEmbedding(vertexUvs[actual], actualWorld,
                        !candidate.Vertices.UseDoublePrecisionVertices,
                        out var barycentric, out var barycentricError, out var worldResidual,
                        out var numericBound);
                    var certifiedWorldBound = certifiedWorldBoundsByVertex.TryGetValue(actual, out var eventBound)
                        ? eventBound : 0.0;
                    var combinedWorldBound = certifiedWorldBound + worldResidual;
                    if (!barycentric.IsValid || !double.IsFinite(barycentricError) ||
                        !double.IsFinite(worldResidual) || !double.IsFinite(numericBound) ||
                        !double.IsFinite(certifiedWorldBound) || certifiedWorldBound < 0.0 ||
                        !double.IsFinite(combinedWorldBound) || combinedWorldBound > tolerance ||
                        !embeddingValid && worldResidual > certifiedWorldBound)
                    {
                        failure = "C2 facet corner SourceUV does not forward-lift to its actual World point; " +
                            "ParentFacet=" + parentFacet + ",face=" + faceIndex + ",actual=" + actual +
                            ",SourceFace=" + cornerChart.SourceFace + ",facet=" + cornerChart.FacetIndex +
                            ",uv=" + vertexUvs[actual] + ",world=" + actualWorld +
                            ",barycentric=" + barycentric + ",barycentricError=" + barycentricError +
                            ",worldResidual=" + worldResidual + ",numericBound=" + numericBound +
                            ",certifiedWorldBound=" + certifiedWorldBound +
                            ",combinedWorldBound=" + combinedWorldBound;
                        return false;
                    }

                    uvCorners[corner] = barycentric;
                    vertexBarycentric[actual] = (barycentric, barycentricError);
                    var topologyVertex = candidate.TopologyVertices.TopologyVertexIndex(actual);
                    if (topologyVertex < 0)
                    {
                        failure = "C2 facet corner has no current Native TopologyVertex";
                        return false;
                    }

                    if (!vertexFaces.TryGetValue(topologyVertex, out var incidentFaces))
                    {
                        incidentFaces = new HashSet<int>();
                        vertexFaces.Add(topologyVertex, incidentFaces);
                    }

                    incidentFaces.Add(faceIndex);
                }

                if (!HasPositiveC2FacetTriangle(uvCorners[0], uvCorners[1], uvCorners[2],
                        vertexBarycentric[corners[0]].Error, vertexBarycentric[corners[1]].Error,
                        vertexBarycentric[corners[2]].Error))
                {
                    failure = "C2 physical-facet child area is not robustly positive in original barycentric coordinates";
                    return false;
                }

                const double unitRoundoff = 1.1102230246251565e-16;
                var ab = uvCorners[1] - uvCorners[0];
                var ac = uvCorners[2] - uvCorners[0];
                var areaProduct0 = ab.X * ac.Y;
                var areaProduct1 = ab.Y * ac.X;
                var faceArea = areaProduct0 - areaProduct1;
                // Conditioning-covariant first-order propagation of the per-corner original-facet
                // barycentric errors through the signed twice-area D = cross(ab, ac). The bound is
                // edge-scaled: it uses this child's own |ab|,|ac| and its own corner errors instead of
                // a global worst-case absolute constant, so a legal well-shaped small child is not
                // mis-rejected (IP-07 W2-S B5b).
                var cornerError0 = vertexBarycentric[corners[0]].Error;
                var cornerError1 = vertexBarycentric[corners[1]].Error;
                var cornerError2 = vertexBarycentric[corners[2]].Error;
                var edgeError01 = cornerError0 + cornerError1;
                var edgeError02 = cornerError0 + cornerError2;
                var propagatedAreaError = Math.Sqrt(2.0) * edgeError01 * ac.Length +
                    Math.Sqrt(2.0) * edgeError02 * ab.Length + 2.0 * edgeError01 * edgeError02;
                var faceAreaError = RoundUp(propagatedAreaError +
                    (3.0 + 16.0 * unitRoundoff) * unitRoundoff *
                    (Math.Abs(areaProduct0) + Math.Abs(areaProduct1)));
                if (!double.IsFinite(faceArea) || !double.IsFinite(propagatedAreaError) ||
                    !double.IsFinite(faceAreaError) || faceArea <= faceAreaError)
                {
                    failure = "C2 physical-facet child area is not robustly positive in original barycentric coordinates";
                    return false;
                }

                totalFacetArea += faceArea;
                totalFacetAreaError = RoundUp(totalFacetAreaError + faceAreaError +
                    unitRoundoff * (Math.Abs(totalFacetArea) + Math.Abs(faceArea)));
                if (!double.IsFinite(totalFacetArea) || !double.IsFinite(totalFacetAreaError))
                {
                    failure = "C2 original physical-facet area sum is not numerically bounded";
                    return false;
                }

                var nativeEdges = candidate.TopologyEdges.GetEdgesForFace(faceIndex);
                if (nativeEdges is null || nativeEdges.Length != 3)
                {
                    failure = "C2 physical-facet child has no complete Native edge cycle";
                    return false;
                }

                for (var edgeOffset = 0; edgeOffset < 3; edgeOffset++)
                {
                    if (!TryGetC2DirectedFaceEdge(candidate, faceIndex,
                            FindC2FaceEdge(candidate, faceIndex, corners[edgeOffset], corners[(edgeOffset + 1) % 3]),
                            out _, out _, out var topologyFrom, out var topologyTo, out failure))
                    {
                        return false;
                    }

                    var matchingEdges = nativeEdges.Where(edge =>
                    {
                        var ends = candidate.TopologyEdges.GetTopologyVertices(edge);
                        return ends.I == topologyFrom && ends.J == topologyTo ||
                            ends.I == topologyTo && ends.J == topologyFrom;
                    }).ToArray();
                    if (matchingEdges.Length != 1)
                    {
                        failure = "C2 physical-facet FaceCorner does not map to one real Native TopologyEdge";
                        return false;
                    }

                    var edgeIndex = matchingEdges[0];
                    var connected = candidate.TopologyEdges.GetConnectedFaces(edgeIndex);
                    if (connected is null || !connected.Contains(faceIndex) || connected.Length > 2)
                    {
                        failure = "C2 final native edge has missing or more than two real incident faces";
                        return false;
                    }

                    if (!edgeUses.TryGetValue(edgeIndex, out var uses))
                    {
                        uses = new List<(int Face, int From, int To)>();
                        edgeUses.Add(edgeIndex, uses);
                    }

                    uses.Add((faceIndex, topologyFrom, topologyTo));
                }
            }

            var boundaryUses = new List<(int Edge, int Face, int From, int To)>();
            foreach (var (edgeIndex, uses) in edgeUses)
            {
                if (uses.Count == 1)
                {
                    boundaryUses.Add((edgeIndex, uses[0].Face, uses[0].From, uses[0].To));
                    continue;
                }

                if (uses.Count != 2 || uses[0].Face == uses[1].Face ||
                    uses[0].From != uses[1].To || uses[0].To != uses[1].From)
                {
                    failure = "C2 physical-facet native edge pairing is duplicate or not oppositely oriented";
                    return false;
                }

                faceAdjacency[uses[0].Face].Add(uses[1].Face);
                faceAdjacency[uses[1].Face].Add(uses[0].Face);
            }

            var reachedFaces = new HashSet<int>();
            var facePending = new Stack<int>();
            facePending.Push(faceIndices[0]);
            reachedFaces.Add(faceIndices[0]);
            while (facePending.Count > 0)
            {
                foreach (var next in faceAdjacency[facePending.Pop()])
                {
                    if (reachedFaces.Add(next)) facePending.Push(next);
                }
            }

            if (reachedFaces.Count != faceIndices.Count || boundaryUses.Count < 3)
            {
                failure = "C2 original physical-facet children are disconnected or have no complete boundary";
                return false;
            }

            if (Math.Abs(totalFacetArea - 1.0) > totalFacetAreaError)
            {
                failure = "C2 original physical facet is not covered exactly once by its positive child areas; " +
                    "ParentFacet=" + parentFacet + ",childCount=" + faceIndices.Count +
                    ",childAreaSum=" + totalFacetArea + ",areaErrorBound=" + totalFacetAreaError;
                return false;
            }

            var boundaryNeighbors = new Dictionary<int, List<int>>();
            foreach (var edge in boundaryUses)
            {
                if (!boundaryNeighbors.TryGetValue(edge.From, out var fromNeighbors))
                {
                    fromNeighbors = new List<int>();
                    boundaryNeighbors.Add(edge.From, fromNeighbors);
                }

                if (!boundaryNeighbors.TryGetValue(edge.To, out var toNeighbors))
                {
                    toNeighbors = new List<int>();
                    boundaryNeighbors.Add(edge.To, toNeighbors);
                }

                fromNeighbors.Add(edge.To);
                toNeighbors.Add(edge.From);
            }

            if (boundaryNeighbors.Values.Any(neighbors => neighbors.Count != 2))
            {
                failure = "C2 original physical-facet boundary is not one simple native cycle";
                return false;
            }

            var boundaryVisited = new HashSet<int>();
            var boundaryPending = new Stack<int>();
            boundaryPending.Push(boundaryNeighbors.Keys.First());
            boundaryVisited.Add(boundaryNeighbors.Keys.First());
            while (boundaryPending.Count > 0)
            {
                foreach (var next in boundaryNeighbors[boundaryPending.Pop()])
                {
                    if (boundaryVisited.Add(next)) boundaryPending.Push(next);
                }
            }

            if (boundaryVisited.Count != boundaryNeighbors.Count)
            {
                failure = "C2 physical-facet boundary is disconnected";
                return false;
            }

            var sideIntervals = new Dictionary<int, List<(double Start, double End, double Error, int Edge)>>
            {
                [0] = new(), [1] = new(), [2] = new(),
            };
            foreach (var edge in boundaryUses)
            {
                var actualFace = candidate.Faces.GetFace(edge.Face);
                var actualCorners = FaceVertices(actualFace);
                var directedOffset = -1;
                for (var offset = 0; offset < actualCorners.Length; offset++)
                {
                    if (candidate.TopologyVertices.TopologyVertexIndex(actualCorners[offset]) == edge.From &&
                        candidate.TopologyVertices.TopologyVertexIndex(actualCorners[(offset + 1) % actualCorners.Length]) == edge.To)
                    {
                        directedOffset = offset;
                        break;
                    }
                }

                if (directedOffset < 0)
                {
                    failure = "C2 boundary Native edge lost its actual directed FaceCorner owner";
                    return false;
                }

                var fromActual = actualCorners[directedOffset];
                var toActual = actualCorners[(directedOffset + 1) % actualCorners.Length];
                var (fromBary, fromError) = vertexBarycentric[fromActual];
                var (toBary, toError) = vertexBarycentric[toActual];
                var fromL0 = 1.0 - fromBary.X - fromBary.Y;
                var toL0 = 1.0 - toBary.X - toBary.Y;
                var commonError = fromError + toError;
                var side = -1;
                double startParameter = 0.0, endParameter = 0.0;
                if (Math.Abs(fromBary.Y) <= commonError && Math.Abs(toBary.Y) <= commonError)
                {
                    side = 0; startParameter = fromBary.X; endParameter = toBary.X;
                }
                else if (Math.Abs(fromL0) <= commonError && Math.Abs(toL0) <= commonError)
                {
                    side = 1; startParameter = fromBary.Y; endParameter = toBary.Y;
                }
                else if (Math.Abs(fromBary.X) <= commonError && Math.Abs(toBary.X) <= commonError)
                {
                    side = 2; startParameter = fromL0; endParameter = toL0;
                }

                if (side < 0 || !double.IsFinite(startParameter) || !double.IsFinite(endParameter) ||
                    endParameter <= startParameter || !sideIntervals.TryGetValue(side, out var intervals))
                {
                    failure = "C2 physical-facet boundary edge is not a forward segment of one original finite side";
                    return false;
                }

                intervals.Add((startParameter, endParameter, commonError, edge.Edge));
            }

            foreach (var side in sideIntervals)
            {
                var intervals = side.Value.OrderBy(item => item.Start).ThenBy(item => item.End).ToArray();
                if (intervals.Length == 0 || intervals.Select(item => item.Edge).Distinct().Count() != intervals.Length ||
                    Math.Abs(intervals[0].Start) > intervals[0].Error ||
                    Math.Abs(intervals[^1].End - 1.0) > intervals[^1].Error)
                {
                    failure = "C2 original physical-facet boundary does not cover one original edge completely";
                    return false;
                }

                for (var index = 1; index < intervals.Length; index++)
                {
                    var gap = intervals[index].Start - intervals[index - 1].End;
                    if (Math.Abs(gap) > intervals[index].Error + intervals[index - 1].Error)
                    {
                        failure = "C2 original physical-facet boundary has a native gap or overlap";
                        return false;
                    }
                }
            }

            var vertexCount = vertexFaces.Keys.Count;
            if (vertexCount - edgeUses.Count + faceIndices.Count != 1)
            {
                failure = "C2 original physical-facet child topology does not form one Euler disk";
                return false;
            }

            foreach (var (topologyVertex, incidentFaces) in vertexFaces)
            {
                var localNeighbors = incidentFaces.ToDictionary(face => face, _ => new HashSet<int>());
                var boundaryEdgeCount = boundaryUses.Count(edge => edge.From == topologyVertex || edge.To == topologyVertex);
                foreach (var uses in edgeUses.Values.Where(uses => uses.Count == 2 &&
                             (uses[0].From == topologyVertex || uses[0].To == topologyVertex)))
                {
                    localNeighbors[uses[0].Face].Add(uses[1].Face);
                    localNeighbors[uses[1].Face].Add(uses[0].Face);
                }

                var localReached = new HashSet<int>();
                var localPending = new Stack<int>();
                localPending.Push(incidentFaces.First());
                localReached.Add(incidentFaces.First());
                while (localPending.Count > 0)
                {
                    foreach (var next in localNeighbors[localPending.Pop()])
                    {
                        if (localReached.Add(next)) localPending.Push(next);
                    }
                }

                var degrees = localNeighbors.Values.Select(items => items.Count).ToArray();
                var validFan = localReached.Count == incidentFaces.Count &&
                    (boundaryEdgeCount == 0
                        ? degrees.All(degree => degree == 2)
                        : boundaryEdgeCount == 2 && (incidentFaces.Count == 1
                            ? degrees[0] == 0
                            : degrees.Count(degree => degree == 1) == 2 &&
                              degrees.All(degree => degree is 1 or 2)));
                if (!validFan)
                {
                    failure = "C2 original physical-facet vertex has a disconnected or branched native face fan";
                    return false;
                }
            }
        }

        if (!TryC2FaceComponentCount(source, out var sourceComponents) ||
            !TryC2FaceComponentCount(candidate, out var candidateComponents) ||
            sourceComponents != candidateComponents || source.IsClosed != candidate.IsClosed ||
            source.Ngons.Count != candidate.Ngons.Count)
        {
            failure = "C2 final candidate changed original shell components, closedness, or Ngon count";
            return false;
        }

        for (var ngonIndex = 0; ngonIndex < source.Ngons.Count; ngonIndex++)
        {
            var sourceNgon = source.Ngons.GetNgon(ngonIndex);
            var candidateNgon = candidate.Ngons.GetNgon(ngonIndex);
            var sourceBoundary = sourceNgon.BoundaryVertexIndexList();
            var candidateBoundary = candidateNgon.BoundaryVertexIndexList();
            var sourceNgonFaces = sourceNgon.FaceIndexList().Select(face => checked((int)face)).ToArray();
            var candidateNgonFaces = candidateNgon.FaceIndexList().Select(face => checked((int)face)).ToArray();
            var sourceOrientation = source.Ngons.Orientation(ngonIndex, true);
            var candidateOrientation = candidate.Ngons.Orientation(ngonIndex, true);
            if (sourceBoundary is null || candidateBoundary is null ||
                sourceNgonFaces is null || candidateNgonFaces is null ||
                !sourceBoundary.SequenceEqual(candidateBoundary) ||
                !sourceNgonFaces.OrderBy(face => face).SequenceEqual(candidateNgonFaces.OrderBy(face => face)) ||
                sourceOrientation == 0 || candidateOrientation != sourceOrientation)
            {
                failure = "C2 final candidate changed original Ngon boundary, face membership, or orientation";
                return false;
            }

            foreach (var originalFaceIndex in sourceNgonFaces)
            {
                if (originalFaceIndex < 0 || originalFaceIndex >= source.Faces.Count ||
                    originalFaceIndex >= candidate.Faces.Count)
                {
                    failure = "C2 final candidate Ngon references a missing original face slot";
                    return false;
                }

                var originalFace = source.Faces.GetFace(originalFaceIndex);
                var currentFace = candidate.Faces.GetFace(originalFaceIndex);
                var expectedFacet = originalFace.IsTriangle ? originalFaceIndex * 2 : -1;
                if (parentFacets[originalFaceIndex] != expectedFacet ||
                    sourceFaces[originalFaceIndex] != sourceMap.SourceFaceIndexByMeshFace[originalFaceIndex] ||
                    !HasSameC2OrientedCycle(FaceVertices(currentFace), FaceVertices(originalFace)) ||
                    parentFacets.Where((facet, faceIndex) => facet >= 0 &&
                        facet / 2 == originalFaceIndex && faceIndex != originalFaceIndex).Any())
                {
                    failure = "C2 final candidate changed an original Ngon face or added an unbound descendant";
                    return false;
                }
            }
        }

        return true;
    }

    private static int FindC2FaceEdge(Mesh mesh, int faceIndex, int actualFrom, int actualTo)
    {
        var first = mesh.TopologyVertices.TopologyVertexIndex(actualFrom);
        var second = mesh.TopologyVertices.TopologyVertexIndex(actualTo);
        var edges = mesh.TopologyEdges.GetEdgesForFace(faceIndex);
        if (first < 0 || second < 0 || edges is null) return -1;
        var matches = edges.Where(edge =>
        {
            var ends = mesh.TopologyEdges.GetTopologyVertices(edge);
            return ends.I == first && ends.J == second || ends.I == second && ends.J == first;
        }).ToArray();
        return matches.Length == 1 ? matches[0] : -1;
    }

    private static bool TryValidateAllC2IntervalsFinal(Mesh mesh, IReadOnlyList<int> sourceFaces,
        IReadOnlyList<int> parentFacets, IReadOnlyList<Point2d> vertexUvs,
        IReadOnlyList<CertifiedInterval> certifiedIntervals,
        IReadOnlyDictionary<int, FaceChart> originalCharts,
        Dictionary<string, int> endpointVertices, double tolerance,
        C2IntervalFact[] factsByInterval, out string failure)
    {
        failure = string.Empty;
        if (mesh is null || sourceFaces.Count != mesh.Faces.Count || parentFacets.Count != mesh.Faces.Count ||
            vertexUvs.Count != mesh.Vertices.Count || factsByInterval.Length != certifiedIntervals.Count ||
            !double.IsFinite(tolerance) || tolerance <= 0.0)
        {
            failure = "C2 final interval postflight source/facet/UV arrays or owning tolerance are misaligned";
            return false;
        }

        for (var index = 0; index < certifiedIntervals.Count; index++)
        {
            var interval = certifiedIntervals[index];
            var startKey = C2EventKey(interval, interval.Start);
            var endKey = C2EventKey(interval, interval.End);
            if (!factsByInterval[index].CompleteCandidate || factsByInterval[index].EdgeIncidence != 2 ||
                !endpointVertices.TryGetValue(startKey, out var startVertex) ||
                !endpointVertices.TryGetValue(endKey, out var endVertex) ||
                startVertex < 0 || endVertex < 0 || startVertex >= mesh.Vertices.Count ||
                endVertex >= mesh.Vertices.Count || startVertex == endVertex ||
                !originalCharts.TryGetValue(interval.ParentFacet, out var chart))
            {
                failure = "C2 final interval postflight lost W1 endpoint, ParentFacet, or prior interval identity; " +
                    "index=" + index + ",step=" + interval.Step + ",span=" + interval.Span +
                    ",t0=" + interval.Start + ",t1=" + interval.End;
                return false;
            }

            var startWorld = interval.Polyline.Point(0);
            var endWorld = interval.Polyline.Point(interval.Polyline.PointCount - 1);
            if (!startWorld.IsValid || !endWorld.IsValid || !interval.SourceUvStart.IsValid ||
                !interval.SourceUvEnd.IsValid)
            {
                failure = "C2 final interval postflight endpoint or original W1 source UV is invalid; " +
                    "index=" + index + ",step=" + interval.Step + ",span=" + interval.Span +
                    ",t0=" + interval.Start + ",t1=" + interval.End;
                return false;
            }

            var startHasOwner = false;
            var endHasOwner = false;
            for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
            {
                if (sourceFaces[faceIndex] != interval.SourceFace ||
                    parentFacets[faceIndex] != interval.ParentFacet)
                {
                    continue;
                }

                var vertices = FaceVertices(mesh.Faces.GetFace(faceIndex));
                startHasOwner |= vertices.Contains(startVertex);
                endHasOwner |= vertices.Contains(endVertex);
            }

            if (!startHasOwner || !endHasOwner ||
                mesh.TopologyVertices.TopologyVertexIndex(startVertex) < 0 ||
                mesh.TopologyVertices.TopologyVertexIndex(endVertex) < 0)
            {
                failure = "C2 final interval postflight endpoint lost its current SourceFace/ParentFacet face ancestry; " +
                    "index=" + index + ",step=" + interval.Step + ",span=" + interval.Span;
                return false;
            }

            if (!TryFindCompleteNativeEdgePath(mesh, parentFacets, interval.ParentFacet,
                    startVertex, endVertex, startWorld, endWorld, tolerance,
                    out var finalPath, out var pathFailure))
            {
                failure = "C2 final interval native path postflight failed; index=" + index +
                    ",step=" + interval.Step + ",span=" + interval.Span +
                    ",t0=" + interval.Start + ",t1=" + interval.End +
                    ",reason=" + (string.IsNullOrEmpty(pathFailure) ? "complete oriented path not found" : pathFailure);
                return false;
            }

            if (!chart.TryValidateUvBirth(interval.SourceUvStart, vertexUvs[startVertex], startWorld,
                    interval.WorldBound, mesh.Vertices.Point3dAt(startVertex), finalPath.MaxWorldDeviation,
                    tolerance, out var startCombinedBound, out _) ||
                !chart.TryValidateUvBirth(interval.SourceUvEnd, vertexUvs[endVertex], endWorld,
                    interval.WorldBound, mesh.Vertices.Point3dAt(endVertex), finalPath.MaxWorldDeviation,
                    tolerance, out var endCombinedBound, out _))
            {
                failure = "SOURCE_BIRTH_WORLD_MISMATCH: C2 final interval endpoint UV/actual World exceeds the single original WorldBound budget; " +
                    "index=" + index + ",step=" + interval.Step + ",span=" + interval.Span +
                    ",t0=" + interval.Start + ",t1=" + interval.End;
                return false;
            }

            var finalWorldBound = Math.Max(startCombinedBound, endCombinedBound);
            if (!double.IsFinite(finalWorldBound) || finalWorldBound > tolerance ||
                finalPath.EdgeCount <= 0 || finalPath.EdgeIncidence != 2)
            {
                failure = "C2 final interval native path WorldBound/incidence postflight failed; index=" + index +
                    ",step=" + interval.Step + ",span=" + interval.Span +
                    ",w1=" + interval.WorldBound + ",finalDelta=" + finalPath.MaxWorldDeviation +
                    ",combined=" + finalWorldBound + ",tolerance=" + tolerance +
                    ",edges=" + finalPath.EdgeCount + ",incidence=" + finalPath.EdgeIncidence;
                return false;
            }

            factsByInterval[index] = new C2IntervalFact(interval, finalWorldBound, finalPath,
                startVertex, endVertex);
        }

        return true;
    }

    private static bool TryGetC2DirectedFaceEdge(Mesh mesh, int faceIndex, int edgeIndex,
        out int actualFrom, out int actualTo, out int topologyFrom, out int topologyTo, out string failure)
    {
        actualFrom = actualTo = topologyFrom = topologyTo = -1;
        failure = string.Empty;
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count || edgeIndex < 0 ||
            edgeIndex >= mesh.TopologyEdges.Count)
        {
            failure = "C2 native edge or incident face index is invalid";
            return false;
        }

        var faceEdges = mesh.TopologyEdges.GetEdgesForFace(faceIndex);
        var nativeEnds = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var incident = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (faceEdges is null || faceEdges.Count(value => value == edgeIndex) != 1 ||
            nativeEnds.I < 0 || nativeEnds.J < 0 || nativeEnds.I == nativeEnds.J ||
            incident is null || !incident.Contains(faceIndex) || incident.Length > 2)
        {
            failure = "C2 face-to-Native-TopologyEdge identity is missing, duplicated, or non-manifold";
            return false;
        }

        var corners = FaceVertices(mesh.Faces.GetFace(faceIndex));
        var matches = new List<(int ActualFrom, int ActualTo, int TopologyFrom, int TopologyTo)>();
        for (var offset = 0; offset < corners.Length; offset++)
        {
            var first = mesh.TopologyVertices.TopologyVertexIndex(corners[offset]);
            var second = mesh.TopologyVertices.TopologyVertexIndex(corners[(offset + 1) % corners.Length]);
            if (first == nativeEnds.I && second == nativeEnds.J ||
                first == nativeEnds.J && second == nativeEnds.I)
            {
                matches.Add((corners[offset], corners[(offset + 1) % corners.Length], first, second));
            }
        }

        if (matches.Count != 1)
        {
            failure = "C2 Native edge does not map to exactly one directed FaceCorner edge";
            return false;
        }

        actualFrom = matches[0].ActualFrom;
        actualTo = matches[0].ActualTo;
        topologyFrom = matches[0].TopologyFrom;
        topologyTo = matches[0].TopologyTo;
        return true;
    }

    private static bool TryMaterializeC2ProtectedSeamCrossing(Mesh mesh,
        List<int> sourceFaces, List<int> parentFacets, List<Point2d> vertexUvs,
        FaceChart originalChart, int parentFacet, int startVertex, int endVertex,
        Point2d startUv, Point2d endUv, double tolerance,
        out bool handled, out C2NativePath path, out string failure)
    {
        handled = false;
        path = default;
        failure = string.Empty;
        var chord = endUv - startUv;
        var protectedCrossings = new List<(int Edge, int FirstFace, int SecondFace,
            int FirstFrom, int FirstTo, int SecondFrom, int SecondTo,
            int FirstOther, int SecondOther, double ChordParameter)>();
        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var incident = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (incident is null || incident.Length != 2 || incident[0] == incident[1] ||
                incident.Any(face => face < 0 || face >= parentFacets.Count || parentFacets[face] != parentFacet))
            {
                continue;
            }

            if (!TryGetC2DirectedFaceEdge(mesh, incident[0], edgeIndex,
                    out var firstFrom, out var firstTo, out var firstTopoFrom, out var firstTopoTo,
                    out failure) ||
                !TryGetC2DirectedFaceEdge(mesh, incident[1], edgeIndex,
                    out var secondFrom, out var secondTo, out var secondTopoFrom, out var secondTopoTo,
                    out failure))
            {
                return false;
            }

            if (firstTopoFrom != secondTopoTo || firstTopoTo != secondTopoFrom)
            {
                failure = "C2 protected Native seam faces do not have opposite directed topology orientation";
                return false;
            }

            var firstFace = mesh.Faces.GetFace(incident[0]);
            var secondFace = mesh.Faces.GetFace(incident[1]);
            if (!firstFace.IsTriangle || !secondFace.IsTriangle)
            {
                continue;
            }

            var firstCorners = FaceVertices(firstFace);
            var secondCorners = FaceVertices(secondFace);
            var firstOther = firstCorners.Single(vertex => vertex != firstFrom && vertex != firstTo);
            var secondOther = secondCorners.Single(vertex => vertex != secondFrom && vertex != secondTo);
            if (!originalChart.TryBarycentricWorldWithinTolerance(mesh.Vertices.Point3dAt(firstFrom), tolerance,
                    out var firstUv, out _, out _, out _) ||
                !originalChart.TryBarycentricWorldWithinTolerance(mesh.Vertices.Point3dAt(firstTo), tolerance,
                    out var secondUv, out _, out _, out _))
            {
                failure = "C2 protected seam endpoints have no original parent-facet coordinates";
                return false;
            }

            var edgeDirection = secondUv - firstUv;
            var denominator = C2Cross(chord, edgeDirection);
            if (!double.IsFinite(denominator) || denominator == 0.0)
            {
                continue;
            }

            var offset = firstUv - startUv;
            var chordParameter = C2Cross(offset, edgeDirection) / denominator;
            var edgeParameter = C2Cross(offset, chord) / denominator;
            if (!double.IsFinite(chordParameter) || !double.IsFinite(edgeParameter) ||
                chordParameter <= 0.0 || chordParameter >= 1.0 ||
                edgeParameter <= 0.0 || edgeParameter >= 1.0)
            {
                continue;
            }

            var protectedEdge = mesh.TopologyEdges.IsEdgeUnwelded(edgeIndex) ||
                firstFrom != secondTo || firstTo != secondFrom ||
                vertexUvs[firstFrom] != vertexUvs[secondTo] || vertexUvs[firstTo] != vertexUvs[secondFrom];
            if (protectedEdge)
            {
                protectedCrossings.Add((edgeIndex, incident[0], incident[1], firstFrom, firstTo,
                    secondFrom, secondTo, firstOther, secondOther, chordParameter));
            }
        }

        if (protectedCrossings.Count == 0)
        {
            return true;
        }

        handled = true;
        if (protectedCrossings.Count != 1)
        {
            failure = "C2 protected seam chord has multiple interior crossings without a proven ordered local birth path";
            return false;
        }

        var crossing = protectedCrossings[0];
        var firstFaceCorners = FaceVertices(mesh.Faces.GetFace(crossing.FirstFace));
        var secondFaceCorners = FaceVertices(mesh.Faces.GetFace(crossing.SecondFace));
        var startInFirst = firstFaceCorners.Contains(startVertex);
        var endInSecond = secondFaceCorners.Contains(endVertex);
        var startInSecond = secondFaceCorners.Contains(startVertex);
        var endInFirst = firstFaceCorners.Contains(endVertex);
        if (!(startInFirst && endInSecond || startInSecond && endInFirst) ||
            sourceFaces[crossing.FirstFace] != sourceFaces[crossing.SecondFace] ||
            sourceFaces[crossing.FirstFace] != originalChart.SourceFace ||
            mesh.Ngons.NgonIndexFromFaceIndex(crossing.FirstFace) >= 0 ||
            mesh.Ngons.NgonIndexFromFaceIndex(crossing.SecondFace) >= 0 ||
            sourceFaces.Count != mesh.Faces.Count || parentFacets.Count != mesh.Faces.Count ||
            vertexUvs.Count != mesh.Vertices.Count)
        {
            failure = "C2 protected seam crossing does not have two owned triangle banks with aligned attributes";
            return false;
        }

        foreach (var actual in new[]
                 {
                     crossing.FirstFrom, crossing.FirstTo, crossing.FirstOther,
                     crossing.SecondFrom, crossing.SecondTo, crossing.SecondOther,
                 }.Distinct())
        {
            if (actual < 0 || actual >= vertexUvs.Count || !vertexUvs[actual].IsValid ||
                !originalChart.TryValidateWorldUvEmbedding(vertexUvs[actual], mesh.Vertices.Point3dAt(actual),
                    !mesh.Vertices.UseDoublePrecisionVertices,
                    out _, out _, out _, out _))
            {
                failure = "C2 protected seam actual-copy SourceUV does not forward-lift to its original facet World point";
                return false;
            }
        }

        var crossingUv = startUv + crossing.ChordParameter * chord;
        if (!originalChart.TryLiftParentFacetBarycentric(crossingUv, out var facetPoint))
        {
            failure = "C2 protected seam crossing cannot be lifted through its immutable original ParentFacet barycentric chart";
            return false;
        }

        var nativeLine = mesh.TopologyEdges.EdgeLine(crossing.Edge);
        var nativeDirection = nativeLine.To - nativeLine.From;
        var nativeLengthSquared = nativeDirection.SquareLength;
        var nativeParameter = ((facetPoint - nativeLine.From) * nativeDirection) / nativeLengthSquared;
        var nativePoint = nativeLine.From + nativeParameter * nativeDirection;
        var facetResidual = facetPoint.DistanceTo(nativePoint);
        if (!nativeLine.From.IsValid || !nativeLine.To.IsValid ||
            !double.IsFinite(nativeLengthSquared) || nativeLengthSquared <= 0.0 ||
            !double.IsFinite(nativeParameter) || nativeParameter <= 0.0 || nativeParameter >= 1.0 ||
            !nativePoint.IsValid || !double.IsFinite(facetResidual) || facetResidual > tolerance)
        {
            failure = "C2 protected seam crossing has no finite native TopologyEdge point within the owning tolerance; " +
                "edge=" + crossing.Edge + ",from=" + nativeLine.From + ",to=" + nativeLine.To +
                ",facetPoint=" + facetPoint + ",parameter=" + nativeParameter +
                ",facetResidual=" + facetResidual + ",tolerance=" + tolerance;
            return false;
        }

        var newCopies = new List<int>(2);
        foreach (var owner in new[]
                 {
                     (Face: crossing.FirstFace, From: crossing.FirstFrom, To: crossing.FirstTo,
                         Other: crossing.FirstOther),
                     (Face: crossing.SecondFace, From: crossing.SecondFrom, To: crossing.SecondTo,
                         Other: crossing.SecondOther),
                 })
        {
            var fromWorld = mesh.Vertices.Point3dAt(owner.From);
            var toWorld = mesh.Vertices.Point3dAt(owner.To);
            var direction = toWorld - fromWorld;
            var lengthSquared = direction.SquareLength;
            var parameter = ((nativePoint - fromWorld) * direction) / lengthSquared;
            var segmentPoint = fromWorld + parameter * direction;
            var edgeResidual = nativePoint.DistanceTo(segmentPoint);
            if (!double.IsFinite(lengthSquared) || lengthSquared <= 0.0 ||
                !double.IsFinite(parameter) || parameter <= 0.0 || parameter >= 1.0 ||
                !segmentPoint.IsValid || !double.IsFinite(edgeResidual) || edgeResidual > tolerance)
            {
                failure = "C2 protected seam actual copy has no finite-edge interpolation birth within the owning tolerance";
                return false;
            }

            if (!TryAppendInterpolatedVertexAttributes(mesh,
                    new MeshFace(owner.From, owner.To, owner.Other), 1.0 - parameter, parameter, 0.0,
                    out failure))
            {
                return false;
            }

            var uv = vertexUvs[owner.From] + parameter * (vertexUvs[owner.To] - vertexUvs[owner.From]);
            var crossingDeviation = Math.Max(facetResidual, edgeResidual);
            if (!uv.IsValid || !originalChart.TrySourceUvAtWorld(uv, facetPoint, 0.0,
                    nativePoint, crossingDeviation, tolerance, out _))
            {
                failure = "C2 protected seam interpolated SourceUV does not forward-lift to its certified World point";
                return false;
            }

            var vertex = mesh.Vertices.Add(nativePoint);
            if (vertex != vertexUvs.Count)
            {
                failure = "C2 protected seam actual vertex append did not preserve sidecar indexing";
                return false;
            }

            vertexUvs.Add(uv);
            var firstChild = new MeshFace(owner.From, vertex, owner.Other);
            var secondChild = new MeshFace(vertex, owner.To, owner.Other);
            if (!mesh.Faces.SetFace(owner.Face, firstChild))
            {
                failure = "C2 Rhino Faces.SetFace failed while preserving a protected seam side";
                return false;
            }

            var appendedFace = mesh.Faces.AddFace(secondChild);
            if (appendedFace != sourceFaces.Count || appendedFace != parentFacets.Count)
            {
                failure = "C2 protected seam child face did not append with a unique owner slot";
                return false;
            }

            sourceFaces.Add(sourceFaces[owner.Face]);
            parentFacets.Add(parentFacets[owner.Face]);
            newCopies.Add(vertex);
        }

        var firstNewTopology = mesh.TopologyVertices.TopologyVertexIndex(newCopies[0]);
        var secondNewTopology = mesh.TopologyVertices.TopologyVertexIndex(newCopies[1]);
        if (newCopies.Count != 2 || firstNewTopology < 0 || firstNewTopology != secondNewTopology)
        {
            failure = "C2 protected seam intermediate copies do not share one real Native TopologyVertex";
            return false;
        }

        var firstFromTopology = mesh.TopologyVertices.TopologyVertexIndex(crossing.FirstFrom);
        var firstToTopology = mesh.TopologyVertices.TopologyVertexIndex(crossing.FirstTo);
        var secondFromTopology = mesh.TopologyVertices.TopologyVertexIndex(crossing.SecondFrom);
        var secondToTopology = mesh.TopologyVertices.TopologyVertexIndex(crossing.SecondTo);
        if (firstFromTopology < 0 || firstToTopology < 0 || secondFromTopology < 0 || secondToTopology < 0 ||
            firstFromTopology != secondToTopology || firstToTopology != secondFromTopology)
        {
            failure = "C2 protected seam lost its actual original endpoint topology identity after face replacement; " +
                "edgeBefore=" + crossing.Edge + ",firstActual=" + crossing.FirstFrom + "," + crossing.FirstTo +
                ",secondActual=" + crossing.SecondFrom + "," + crossing.SecondTo + ",topology=" +
                firstFromTopology + "," + firstToTopology + "," + secondFromTopology + "," + secondToTopology;
            return false;
        }

        foreach (var endpoint in new[] { firstFromTopology, firstToTopology })
        {
            var successor = mesh.TopologyEdges.GetEdgeIndex(endpoint, firstNewTopology);
            var incident = successor >= 0 ? mesh.TopologyEdges.GetConnectedFaces(successor) : null;
            if (successor < 0 || incident is null || incident.Length != 2 ||
                !mesh.TopologyEdges.IsEdgeUnwelded(successor))
            {
                failure = "C2 protected seam did not preserve both unwelded Native successor edges; " +
                    "edgeBefore=" + crossing.Edge + ",endpointTopology=" + endpoint +
                    ",newTopology=" + firstNewTopology + ",successor=" + successor +
                    ",incident=" + (incident is null ? "null" : string.Join(",", incident)) +
                    ",unwelded=" + (successor >= 0 && mesh.TopologyEdges.IsEdgeUnwelded(successor));
                return false;
            }
        }

        if (!TryFindCompleteNativeEdgePath(mesh, parentFacets, parentFacet,
                startVertex, endVertex, mesh.Vertices.Point3dAt(startVertex), mesh.Vertices.Point3dAt(endVertex),
                tolerance, out path, out failure) || path.EdgeCount != 2 || path.EdgeIncidence != 2)
        {
            if (string.IsNullOrEmpty(failure))
            {
                failure = "C2 protected seam split did not materialize exactly two shared cut-edge successors";
            }

            return false;
        }

        return true;
    }

    private static bool TryInsertC2Chord(Mesh mesh, List<int> sourceFaces, List<int> parentFacets,
        List<Point2d> vertexUvs, FaceChart originalChart, int parentFacet,
        int startVertex, int endVertex, Point3d start, Point3d end, double tolerance,
        out C2NativePath path, out string failure)
    {
        path = default;
        failure = string.Empty;
        var materialStart = mesh.Vertices.Point3dAt(startVertex);
        var materialEnd = mesh.Vertices.Point3dAt(endVertex);
        if (!materialStart.IsValid || !materialEnd.IsValid ||
            materialStart.DistanceTo(start) > tolerance || materialEnd.DistanceTo(end) > tolerance ||
            !originalChart.TryBarycentricWorldWithinTolerance(materialStart, tolerance,
                out var startUv, out _, out _, out _) ||
            !originalChart.TryBarycentricWorldWithinTolerance(materialEnd, tolerance,
                out var endUv, out _, out _, out _))
        {
            failure = "C2 actual endpoint vertices are outside their original parent triangle or owning tolerance";
            return false;
        }

        var chord = endUv - startUv;
        var chordLengthSquared = chord.X * chord.X + chord.Y * chord.Y;
        var chordWorldLength = materialStart.DistanceTo(materialEnd);
        if (!double.IsFinite(chordLengthSquared) || chordLengthSquared <= 0.0 ||
            !double.IsFinite(chordWorldLength) || chordWorldLength <= 0.0)
        {
            failure = "C2 parent-facet barycentric chord is degenerate";
            return false;
        }

        if (!TryMaterializeC2ProtectedSeamCrossing(mesh, sourceFaces, parentFacets, vertexUvs,
                originalChart, parentFacet, startVertex, endVertex, startUv, endUv, tolerance,
                out var protectedSeamHandled, out var protectedSeamPath, out failure))
        {
            return false;
        }

        if (protectedSeamHandled)
        {
            path = protectedSeamPath;
            return true;
        }

        var corridor = new List<(int Face, double Start, double End)>();
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces.GetFace(faceIndex);
            if (parentFacets[faceIndex] != parentFacet)
            {
                continue;
            }

            if (!face.IsTriangle)
            {
                failure = "C2 affected parent-facet corridor contains a non-triangle face";
                return false;
            }

            var a = mesh.Vertices.Point3dAt(face.A);
            var b = mesh.Vertices.Point3dAt(face.B);
            var c = mesh.Vertices.Point3dAt(face.C);
            if (!originalChart.TryBarycentricWorldWithinTolerance(a, tolerance, out var ua, out _, out _, out _) ||
                !originalChart.TryBarycentricWorldWithinTolerance(b, tolerance, out var ub, out _, out _, out _) ||
                !originalChart.TryBarycentricWorldWithinTolerance(c, tolerance, out var uc, out _, out _, out _))
            {
                failure = "C2 affected child face does not lie in its immutable original parent facet";
                return false;
            }

            if (C2SegmentOverlapsEdge(startUv, endUv, ua, ub) ||
                C2SegmentOverlapsEdge(startUv, endUv, ub, uc) ||
                C2SegmentOverlapsEdge(startUv, endUv, uc, ua))
            {
                failure = "C2 finite segment partially overlaps a current native edge";
                return false;
            }

            if (TryClipC2SegmentToTriangle(startUv, endUv, ua, ub, uc,
                    Math.Max(originalChart.BarycentricStorageBound(a),
                        Math.Max(originalChart.BarycentricStorageBound(b),
                            originalChart.BarycentricStorageBound(c))),
                    out var clipStart, out var clipEnd) &&
                clipStart < clipEnd)
            {
                corridor.Add((faceIndex, clipStart, clipEnd));
            }
        }

        if (corridor.Count == 0)
        {
            failure = "C2 finite segment crosses no current child triangle";
            return false;
        }

        var clips = corridor.OrderBy(item => item.Start).ThenBy(item => item.End).ToArray();
        var startShortfall = clips[0].Start * chordWorldLength;
        var endShortfall = (1.0 - clips[^1].End) * chordWorldLength;
        if (!double.IsFinite(startShortfall) || !double.IsFinite(endShortfall) ||
            startShortfall > tolerance || endShortfall > tolerance)
        {
            failure = "C2 current-child intersections do not cover the complete finite source segment";
            return false;
        }

        for (var index = 1; index < clips.Length; index++)
        {
            var worldJoinError = Math.Abs(clips[index - 1].End - clips[index].Start) * chordWorldLength;
            if (!double.IsFinite(worldJoinError) || worldJoinError > tolerance)
            {
                failure = "C2 current-child segment coverage has a gap or overlap";
                return false;
            }
        }

        var edgeUse = new Dictionary<int, List<(int Face, int From, int To)>>();
        var corridorVertices = new HashSet<int>();
        var actualCopiesByTopology = new Dictionary<int, HashSet<int>>();
        foreach (var item in corridor)
        {
            var face = mesh.Faces.GetFace(item.Face);
            var vertices = new[] { face.A, face.B, face.C };
            foreach (var vertex in vertices)
            {
                var topologyVertex = mesh.TopologyVertices.TopologyVertexIndex(vertex);
                if (topologyVertex < 0)
                {
                    failure = "C2 corridor actual corner has no Native TopologyVertex";
                    return false;
                }

                corridorVertices.Add(topologyVertex);
                if (!actualCopiesByTopology.TryGetValue(topologyVertex, out var copies))
                {
                    copies = new HashSet<int>();
                    actualCopiesByTopology.Add(topologyVertex, copies);
                }

                copies.Add(vertex);
            }

            var faceEdges = mesh.TopologyEdges.GetEdgesForFace(item.Face);
            if (faceEdges is null || faceEdges.Length != 3)
            {
                failure = "C2 corridor triangle has no three real Native TopologyEdges";
                return false;
            }

            for (var index = 0; index < 3; index++)
            {
                var fromActual = vertices[index];
                var toActual = vertices[(index + 1) % 3];
                var from = mesh.TopologyVertices.TopologyVertexIndex(fromActual);
                var to = mesh.TopologyVertices.TopologyVertexIndex(toActual);
                if (from == to)
                {
                    failure = "C2 corridor face has a collapsed Native TopologyEdge";
                    return false;
                }

                var matches = faceEdges.Where(edge =>
                {
                    var ends = mesh.TopologyEdges.GetTopologyVertices(edge);
                    return ends.I == from && ends.J == to || ends.I == to && ends.J == from;
                }).ToArray();
                if (matches.Length != 1)
                {
                    failure = "C2 directed FaceCorner edge does not have one Native TopologyEdge identity";
                    return false;
                }

                var edgeIndex = matches[0];
                var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
                if (connected is null || !connected.Contains(item.Face) || connected.Length > 2)
                {
                    failure = "C2 corridor Native TopologyEdge has missing or non-manifold incident faces";
                    return false;
                }

                if (!edgeUse.TryGetValue(edgeIndex, out var uses))
                {
                    uses = new List<(int Face, int From, int To)>();
                    edgeUse.Add(edgeIndex, uses);
                }

                uses.Add((item.Face, from, to));
            }
        }

        if (edgeUse.Values.Any(uses => uses.Count > 2 ||
                uses.Count == 2 && (uses[0].Face == uses[1].Face ||
                                    uses[0].From != uses[1].To || uses[0].To != uses[1].From)))
        {
            failure = "C2 local corridor Native edge is non-manifold or has non-opposed face orientation";
            return false;
        }

        if (actualCopiesByTopology.Values.Any(copies => copies.Count != 1))
        {
            failure = "C2 corridor has multiple actual copies at one Native TopologyVertex without a protected-seam birth";
            return false;
        }

        var boundary = edgeUse.Where(pair => pair.Value.Count == 1).ToArray();
        var neighbors = new Dictionary<int, List<int>>();
        foreach (var edge in boundary)
        {
            var from = edge.Value[0].From;
            var to = edge.Value[0].To;
            if (!neighbors.TryGetValue(from, out var aNeighbors))
            {
                aNeighbors = new List<int>();
                neighbors.Add(from, aNeighbors);
            }

            if (!neighbors.TryGetValue(to, out var bNeighbors))
            {
                bNeighbors = new List<int>();
                neighbors.Add(to, bNeighbors);
            }

            aNeighbors.Add(to);
            bNeighbors.Add(from);
        }

        var startTopology = mesh.TopologyVertices.TopologyVertexIndex(startVertex);
        var endTopology = mesh.TopologyVertices.TopologyVertexIndex(endVertex);
        var eulerCharacteristic = corridorVertices.Count - edgeUse.Count + corridor.Count;
        if (neighbors.Count < 3 || neighbors.Values.Any(items => items.Count != 2) ||
            corridorVertices.Count != neighbors.Count || !neighbors.TryGetValue(startTopology, out var startNeighbors) ||
            !neighbors.TryGetValue(endTopology, out _) || corridor.Count != neighbors.Count - 2 ||
            eulerCharacteristic != 1)
        {
            var clippedFaces = corridor.Select(item =>
            {
                var face = mesh.Faces.GetFace(item.Face);
                return item.Face + ":" + face.A + "," + face.B + "," + face.C +
                    "[" + item.Start + "," + item.End + "]";
            });
            failure = "C2 local corridor is not one simple triangulated disk with a complete two-chain boundary; " +
                "faces=" + corridor.Count + ",topologyVertices=" + corridorVertices.Count + ",boundary=" +
                neighbors.Count + ",boundaryEdges=" + boundary.Length + ",nonDegreeTwo=" +
                neighbors.Count(pair => pair.Value.Count != 2) + ",euler=" + eulerCharacteristic +
                ",start=" + startTopology + ",startBoundary=" + neighbors.ContainsKey(startTopology) +
                ",end=" + endTopology + ",endBoundary=" + neighbors.ContainsKey(endTopology) +
                ",clippedFaces=" + string.Join(";", clippedFaces);
            return false;
        }

        var firstNeighbor = startNeighbors[0];
        var cycle = new List<int> { startTopology };
        var previous = startTopology;
        var current = firstNeighbor;
        while (current != startTopology)
        {
            if (cycle.Contains(current) || cycle.Count > neighbors.Count)
            {
                failure = "C2 local corridor boundary repeats a vertex";
                return false;
            }

            cycle.Add(current);
            var adjacent = neighbors[current];
            var next = adjacent[0] == previous ? adjacent[1] : adjacent[0];
            previous = current;
            current = next;
        }

        if (cycle.Count != neighbors.Count || !cycle.Contains(endTopology))
        {
            failure = "C2 local corridor boundary is disconnected or does not contain both certified endpoints";
            return false;
        }

        var endPosition = cycle.IndexOf(endTopology);
        var firstPath = cycle.Take(endPosition + 1).ToList();
        var secondPath = new List<int> { cycle[0] };
        secondPath.AddRange(cycle.Skip(endPosition + 1).Reverse());
        secondPath.Add(endTopology);
        var barycentricPoints = new Dictionary<int, Point2d>();
        var actualByTopology = new Dictionary<int, int>();
        // DL-8..DL-12: the lambda-space storage bound of the corridor's stored World points through the
        // owning chart, threaded once per bank instead of mirrored per predicate.
        var corridorStorageBound = 0.0;
        foreach (var topologyVertex in neighbors.Keys)
        {
            var actual = actualCopiesByTopology[topologyVertex].Single();
            var worldPoint = mesh.Vertices.Point3dAt(actual);
            if (!originalChart.TryBarycentricWorldWithinTolerance(worldPoint, tolerance,
                    out var uv, out _, out _, out _))
            {
                failure = "C2 corridor boundary vertex has no original parent-facet barycentric birth";
                return false;
            }

            var vertexStorageBound = originalChart.BarycentricStorageBound(worldPoint);
            if (!double.IsFinite(vertexStorageBound) || vertexStorageBound < 0.0)
            {
                failure = "C2 corridor boundary vertex has no finite storage bound";
                return false;
            }

            corridorStorageBound = Math.Max(corridorStorageBound, vertexStorageBound);
            barycentricPoints.Add(topologyVertex, uv);
            actualByTopology.Add(topologyVertex, actual);
        }

        if (!TryTriangulateC2Polygon(firstPath, barycentricPoints, corridorStorageBound,
                out var firstBank, out failure))
        {
            failure += "; boundary=" + string.Join(",", cycle) + ",firstBank=" +
                string.Join(",", firstPath) + ",secondBank=" + string.Join(",", secondPath);
            return false;
        }

        if (!TryTriangulateC2Polygon(secondPath, barycentricPoints, corridorStorageBound,
                out var secondBank, out failure))
        {
            failure += "; boundary=" + string.Join(",", cycle) + ",firstBank=" +
                string.Join(",", firstPath) + ",secondBank=" + string.Join(",", secondPath);
            return false;
        }

        var triangles = firstBank.Concat(secondBank).ToArray();
        if (triangles.Length != corridor.Count ||
            triangles.Any(triangle => !HasPositiveC2Area(triangle, barycentricPoints, corridorStorageBound)))
        {
            failure = "C2 deterministic two-bank ear clipping did not preserve positive original-facet area";
            return false;
        }

        var faceSlots = corridor.Select(item => item.Face).OrderBy(index => index).ToArray();
        for (var index = 0; index < faceSlots.Length; index++)
        {
            var triangle = triangles[index];
            if (triangle.Any(topologyVertex => !actualByTopology.ContainsKey(topologyVertex)) ||
                !mesh.Faces.SetFace(faceSlots[index], actualByTopology[triangle[0]],
                    actualByTopology[triangle[1]], actualByTopology[triangle[2]]))
            {
                failure = "C2 Rhino Faces.SetFace failed during local corridor replacement";
                return false;
            }
        }

        if (!TryFindCompleteNativeEdgePath(mesh, parentFacets, parentFacet,
                startVertex, endVertex, start, end, tolerance, out path, out failure))
        {
            if (string.IsNullOrEmpty(failure))
            {
                failure = "C2 local triangulation did not create the certified shared native cut edge";
            }

            return false;
        }

        return path.EdgeIncidence == 2;
    }

    private static bool TryClipC2SegmentToTriangle(Point2d start, Point2d end,
        Point2d a, Point2d b, Point2d c, double storageBound, out double clipStart, out double clipEnd)
    {
        clipStart = 0.0;
        clipEnd = 1.0;
        var ab = b - a;
        var ac = c - a;
        var area = C2Cross(ab, ac);
        // DL-12 (design §2.4.2 dimensionless lambda/oriented-cross row): composite envelope
        // E = c·u·scale + G·δ_storage for the triangle area and both side crosses.
        var areaEnvelope = CompositeDimensionlessEnvelope(ab.Length * ac.Length,
            ab.Length + ac.Length, storageBound);
        if (!double.IsFinite(area) || !double.IsFinite(areaEnvelope) || Math.Abs(area) <= areaEnvelope)
        {
            return false;
        }

        var orientation = Math.Sign(area);
        var direction = end - start;
        foreach (var edge in new[] { (a, b), (b, c), (c, a) })
        {
            var edgeDirection = edge.Item2 - edge.Item1;
            var sideAtStart = orientation * C2Cross(edgeDirection, start - edge.Item1);
            var sideProgress = orientation * C2Cross(edgeDirection, direction);
            if (!double.IsFinite(sideAtStart) || !double.IsFinite(sideProgress))
            {
                return false;
            }

            var sideEnvelope = CompositeDimensionlessEnvelope(edgeDirection.Length * direction.Length,
                edgeDirection.Length + direction.Length, storageBound);
            if (!double.IsFinite(sideEnvelope))
            {
                return false;
            }

            if (Math.Abs(sideProgress) <= sideEnvelope)
            {
                if (sideAtStart < -sideEnvelope)
                {
                    return false;
                }

                continue;
            }

            var crossing = -sideAtStart / sideProgress;
            if (sideProgress > 0.0)
            {
                clipStart = Math.Max(clipStart, crossing);
            }
            else
            {
                clipEnd = Math.Min(clipEnd, crossing);
            }

            if (clipStart > clipEnd)
            {
                return false;
            }
        }

        clipStart = Math.Max(0.0, clipStart);
        clipEnd = Math.Min(1.0, clipEnd);
        return clipStart <= clipEnd;
    }

    private static bool C2SegmentOverlapsEdge(Point2d start, Point2d end, Point2d a, Point2d b)
    {
        var direction = end - start;
        var edge = b - a;
        var directionLength = direction.Length;
        if (Math.Abs(C2Cross(direction, edge)) > DimensionlessEnvelope(directionLength * edge.Length) ||
            Math.Abs(C2Cross(direction, a - start)) >
                DimensionlessEnvelope(directionLength * (a - start).Length))
        {
            return false;
        }

        var lengthSquared = direction.X * direction.X + direction.Y * direction.Y;
        var ta = ((a.X - start.X) * direction.X + (a.Y - start.Y) * direction.Y) / lengthSquared;
        var tb = ((b.X - start.X) * direction.X + (b.Y - start.Y) * direction.Y) / lengthSquared;
        return Math.Max(0.0, Math.Min(ta, tb)) < Math.Min(1.0, Math.Max(ta, tb));
    }

    private static double C2Cross(Vector2d a, Vector2d b) => a.X * b.Y - a.Y * b.X;

    private static bool HasPositiveC2Area(int[] triangle, IReadOnlyDictionary<int, Point2d> points,
        double storageBound)
    {
        var ab = points[triangle[1]] - points[triangle[0]];
        var ac = points[triangle[2]] - points[triangle[0]];
        var area = C2Cross(ab, ac);
        // DL-9 (design §2.4.2 dimensionless lambda/oriented-cross row): area > E.
        var envelope = CompositeDimensionlessEnvelope(ab.Length * ac.Length, ab.Length + ac.Length, storageBound);
        return double.IsFinite(area) && double.IsFinite(envelope) && area > envelope;
    }

    private static bool TryTriangulateC2Polygon(List<int> input,
        IReadOnlyDictionary<int, Point2d> points, double storageBound,
        out List<int[]> triangles, out string failure)
    {
        triangles = new List<int[]>();
        failure = string.Empty;
        var polygon = input.ToList();
        if (polygon.Count < 3 || polygon.Distinct().Count() != polygon.Count)
        {
            failure = "C2 ear-clipping bank is not a vertex-simple polygon";
            return false;
        }

        var area = SignedC2Area(polygon, points, out var areaScale);
        var areaEnvelope = CompositeDimensionlessEnvelope(areaScale, PolygonEdgeScale(polygon, points), storageBound);
        if (!double.IsFinite(area) || !double.IsFinite(areaScale) || !double.IsFinite(areaEnvelope) ||
            Math.Abs(area) <= areaEnvelope)
        {
            failure = "C2 ear-clipping bank has zero or non-finite area";
            return false;
        }

        // DL-10 (design §2.4.2 dimensionless lambda/oriented-cross row): normalise only when the signed
        // area is beyond -E; a within-envelope sign is not provably orientable, so the guard above fails
        // closed instead of flipping an unproven orientation.
        if (area < -areaEnvelope)
        {
            polygon.Reverse();
        }

        while (polygon.Count > 3)
        {
            var ears = new List<(int Index, double X, double Y)>();
            for (var index = 0; index < polygon.Count; index++)
            {
                var previous = polygon[(index + polygon.Count - 1) % polygon.Count];
                var current = polygon[index];
                var next = polygon[(index + 1) % polygon.Count];
                var a = points[previous];
                var b = points[current];
                var c = points[next];
                var ba = b - a;
                var cb = c - b;
                var cross = C2Cross(ba, cb);
                // DL-11 (design §2.4.2 dimensionless lambda/oriented-cross row): accept an ear only when
                // the convexity cross is beyond E; a within-envelope ear is not provably convex.
                var crossEnvelope = CompositeDimensionlessEnvelope(ba.Length * cb.Length,
                    ba.Length + cb.Length, storageBound);
                if (!double.IsFinite(cross) || !double.IsFinite(crossEnvelope) || !(cross > crossEnvelope))
                {
                    continue;
                }

                var contains = false;
                foreach (var candidate in polygon)
                {
                    if (candidate == previous || candidate == current || candidate == next)
                    {
                        continue;
                    }

                    if (PointStrictlyInsideC2Triangle(points[candidate], a, b, c, storageBound))
                    {
                        contains = true;
                        break;
                    }
                }

                if (!contains)
                {
                    ears.Add((index, b.X, b.Y));
                }
            }

            if (ears.Count == 0)
            {
                failure = "C2 deterministic ear clipping found no provable positive-area ear";
                return false;
            }

            var selected = ears.OrderBy(item => item.X).ThenBy(item => item.Y).First();
            var tip = selected.Index;
            triangles.Add(new[] { polygon[(tip + polygon.Count - 1) % polygon.Count],
                polygon[tip], polygon[(tip + 1) % polygon.Count] });
            polygon.RemoveAt(tip);
        }

        if (!HasPositiveC2Area(new[] { polygon[0], polygon[1], polygon[2] }, points, storageBound))
        {
            failure = "C2 final ear triangle is degenerate or reverses parent-facet orientation";
            return false;
        }

        triangles.Add(new[] { polygon[0], polygon[1], polygon[2] });
        return true;
    }

    // A conservative bound on the signed-area gradient magnitude over a polygon: the sum of its
    // consecutive edge lengths, used only as the G in G·δ_storage for the winding test.
    private static double PolygonEdgeScale(IReadOnlyList<int> polygon, IReadOnlyDictionary<int, Point2d> points)
    {
        var scale = 0.0;
        for (var index = 0; index < polygon.Count; index++)
        {
            scale += (points[polygon[(index + 1) % polygon.Count]] - points[polygon[index]]).Length;
        }

        return double.IsFinite(scale) ? scale : double.NaN;
    }

    private static double SignedC2Area(IReadOnlyList<int> polygon,
        IReadOnlyDictionary<int, Point2d> points, out double scale)
    {
        var area = 0.0;
        scale = 0.0;
        for (var index = 0; index < polygon.Count; index++)
        {
            var a = points[polygon[index]];
            var b = points[polygon[(index + 1) % polygon.Count]];
            area += a.X * b.Y - b.X * a.Y;
            scale += Math.Abs(a.X * b.Y) + Math.Abs(b.X * a.Y);
        }

        return area * 0.5;
    }

    private static bool PointStrictlyInsideC2Triangle(Point2d point, Point2d a, Point2d b, Point2d c,
        double storageBound)
    {
        var ab = b - a;
        var bc = c - b;
        var ca = a - c;
        var pa = point - a;
        var pb = point - b;
        var pc = point - c;
        var crossAb = C2Cross(ab, pa);
        var crossBc = C2Cross(bc, pb);
        var crossCa = C2Cross(ca, pc);
        // DL-8 (design §2.4.2 dimensionless lambda/oriented-cross row): containment accepted when each
        // orientation cross is beyond -E with the composite envelope.
        var envelopeAb = CompositeDimensionlessEnvelope(ab.Length * pa.Length, ab.Length + pa.Length, storageBound);
        var envelopeBc = CompositeDimensionlessEnvelope(bc.Length * pb.Length, bc.Length + pb.Length, storageBound);
        var envelopeCa = CompositeDimensionlessEnvelope(ca.Length * pc.Length, ca.Length + pc.Length, storageBound);
        return double.IsFinite(envelopeAb) && double.IsFinite(envelopeBc) && double.IsFinite(envelopeCa) &&
            crossAb > -envelopeAb && crossBc > -envelopeBc && crossCa > -envelopeCa;
    }

    private static bool TryReadAreaSource(
        RegionDefinition definition,
        GeometryItemResult prepared,
        Mesh mesh,
        RegionBoundaryHit hit,
        out Curve sourceCurve,
        out int constraintIndex,
        out int sourceFaceIndex,
        out Point3d expectedEntry,
        out Point3d expectedExit,
        out string failure)
    {
        sourceCurve = null!;
        constraintIndex = hit.SourceStepIndex;
        sourceFaceIndex = -1;
        expectedEntry = hit.EntryPoint;
        expectedExit = hit.ExitPoint;
        failure = string.Empty;
        var area = definition.Area;
        if (area is null || hit.SourceStepIndex < 0 ||
            hit.SourceStepIndex >= area.Value.SourceConstraints.Count ||
            hit.FaceIndex < 0 || hit.FaceIndex >= mesh.Faces.Count ||
            hit.SourceSpanIndex < 0)
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Area-constraint-loop-or-face-out-of-range");
            return false;
        }

        var constraint = area.Value.SourceConstraints[hit.SourceStepIndex];
        if (constraint.TrimmedPatch is not { } patch || patch.Faces.Count != 1 ||
            constraint.Accepted.Kind != RegionAcceptedRelationKind.BrepFace ||
            !ReferenceEquals(constraint.Accepted.Source, area.Value.TargetSource) ||
            area.Value.TargetSource is not Brep targetBrep ||
            hit.SourceSpanIndex >= patch.Faces[0].Loops.Count || prepared.SourceEvaluationMap is null ||
            prepared.SourceEvaluationMap.SourceFaceIndexByMeshFace.Count != mesh.Faces.Count)
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Area-loop-or-source-chart-unavailable");
            return false;
        }

        sourceFaceIndex = prepared.SourceEvaluationMap.SourceFaceIndexByMeshFace[hit.FaceIndex];
        if (sourceFaceIndex != constraint.Accepted.SourceIndex ||
            sourceFaceIndex < 0 || sourceFaceIndex >= targetBrep.Faces.Count)
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Area-source-face-owner-is-not-unique");
            return false;
        }

        sourceCurve = patch.Faces[0].Loops[hit.SourceSpanIndex].To2dCurve();
        if (sourceCurve is null || sourceCurve.Dimension != 2)
        {
            sourceCurve?.Dispose();
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Area-loop-To2dCurve-unavailable");
            return false;
        }

        return true;
    }

    private static bool TryReadBoundarySource(
        RegionDefinition definition,
        GeometryItemResult prepared,
        Mesh mesh,
        RegionBoundaryHit hit,
        out Curve sourceCurve,
        out int constraintIndex,
        out int sourceFaceIndex,
        out Point3d expectedEntry,
        out Point3d expectedExit,
        out string failure)
    {
        sourceCurve = null!;
        constraintIndex = hit.SourceStepIndex;
        sourceFaceIndex = -1;
        expectedEntry = hit.EntryPoint;
        expectedExit = hit.ExitPoint;
        failure = string.Empty;
        if (definition.Boundary is not { } boundary || hit.SourceStepIndex < 0 ||
            hit.SourceStepIndex >= boundary.ClosedSourceConstraint.Steps.Count ||
            hit.FaceIndex < 0 || hit.FaceIndex >= mesh.Faces.Count ||
            prepared.SourceEvaluationMap is not { } sourceMap ||
            sourceMap.SourceFaceIndexByMeshFace.Count != mesh.Faces.Count ||
            sourceMap.SurfaceParameterByMeshVertex.Count != mesh.Vertices.Count)
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Boundary-step-or-source-face-map-unavailable");
            return false;
        }

        var step = boundary.ClosedSourceConstraint.Steps[hit.SourceStepIndex];
        if (step.Segment is null || !ReferenceEquals(step.Relation.Source, boundary.TargetSource) ||
            step.Segment.Dimension != 3)
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Boundary-W6-step-is-not-the-accepted-3D-source");
            return false;
        }

        if (!TryReadBoundarySourceFaces(boundary, step, hit.SourceSpanIndex,
                hit.EntryParameter, hit.ExitParameter, out var allowedSourceFaces, out failure))
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, failure);
            return false;
        }

        sourceFaceIndex = sourceMap.SourceFaceIndexByMeshFace[hit.FaceIndex];
        if (sourceFaceIndex < 0 || !allowedSourceFaces.Contains(sourceFaceIndex))
        {
            failure = Location(definition.Mode, constraintIndex, hit.SourceStepIndex,
                hit.SourceSpanIndex, "Boundary-current-face-is-not-an-accepted-W6-source-owner");
            return false;
        }

        sourceCurve = step.Segment;
        failure = string.Empty;
        return true;
    }

    private static bool TryReadBoundarySourceFaces(
        RegionBoundaryDefinition boundary,
        RegionBoundarySourceStep step,
        int spanIndex,
        double start,
        double end,
        out HashSet<int> sourceFaces,
        out string failure)
    {
        sourceFaces = new HashSet<int>();
        failure = string.Empty;
        if (step.Segment is null || step.Segment.Dimension != 3 ||
            !ReferenceEquals(step.Relation.Source, boundary.TargetSource) ||
            !double.IsFinite(start) || !double.IsFinite(end) ||
            !step.Segment.Domain.IncludesParameter(start) || !step.Segment.Domain.IncludesParameter(end))
        {
            failure = "Boundary-W6-source-step-or-original-domain-invalid";
            return false;
        }

        switch (step.Relation.Kind)
        {
            case RegionAcceptedRelationKind.BrepFace:
                if (boundary.TargetSource is not Brep faceBrep || spanIndex != -1 ||
                    step.Relation.SourceIndex < 0 || step.Relation.SourceIndex >= faceBrep.Faces.Count)
                {
                    failure = "Boundary-BrepFace-source-owner-invalid";
                    return false;
                }

                sourceFaces.Add(step.Relation.SourceIndex);
                break;

            case RegionAcceptedRelationKind.BrepFaceChain:
                var matchedSpan = -1;
                for (var index = 0; index < step.Relation.SpanAnchors.Count; index++)
                {
                    var anchor = step.Relation.SpanAnchors[index];
                    if (start < anchor.Start || start > anchor.End ||
                        end < anchor.Start || end > anchor.End)
                    {
                        continue;
                    }

                    if (matchedSpan >= 0)
                    {
                        failure = "Boundary-BrepFaceChain-has-multiple-raw-t-span-owners";
                        return false;
                    }

                    matchedSpan = index;
                    sourceFaces.Add(anchor.SourceIndex);
                }

                if (matchedSpan < 0 || matchedSpan != spanIndex || sourceFaces.Count != 1 ||
                    boundary.TargetSource is not Brep chainBrep || sourceFaces.Any(face =>
                        face < 0 || face >= chainBrep.Faces.Count))
                {
                    sourceFaces.Clear();
                    failure = "Boundary-BrepFaceChain-raw-t-span-owner-disagrees";
                    return false;
                }

                break;

            case RegionAcceptedRelationKind.BrepEdge:
                if (boundary.TargetSource is not Brep edgeBrep || spanIndex != -1 ||
                    step.Relation.SourceIndex < 0 || step.Relation.SourceIndex >= edgeBrep.Edges.Count)
                {
                    failure = "Boundary-BrepEdge-source-owner-invalid";
                    return false;
                }

                foreach (var faceIndex in edgeBrep.Edges[step.Relation.SourceIndex].AdjacentFaces())
                {
                    sourceFaces.Add(faceIndex);
                }

                if (sourceFaces.Count == 0 || sourceFaces.Any(face => face < 0 || face >= edgeBrep.Faces.Count))
                {
                    sourceFaces.Clear();
                    failure = "Boundary-BrepEdge-has-no-valid-original-adjacent-source-face";
                    return false;
                }

                break;

            default:
                failure = "Boundary-W6-relation-is-not-a-Brep-face-face-chain-or-edge";
                return false;
        }

        return true;
    }

    private static bool TryValidateCertifiedAnchor(
        RegionDefinition definition,
        GeometryItemResult prepared,
        Mesh mesh,
        ResolvedRegion region,
        RegionBoundaryComponent component,
        RegionBoundaryHit hit,
        out SharedSourceEvent sourceEvent,
        out string failure)
    {
        sourceEvent = null!;
        failure = string.Empty;
        var tolerance = prepared.DocumentSettings!.Value.AbsoluteTolerance;
        var allowedSourceFaces = new HashSet<int>();
        var sourceCurve = (Curve?)null;
        var ownsCurve = false;
        var expectedPoint = hit.Kind == RegionBoundaryHitKind.ExistingVertex
            ? hit.VertexPoint : hit.EdgePoint;
        if (hit.SourceStepIndex < 0 || !double.IsFinite(hit.EntryParameter) ||
            hit.EntryParameter != hit.ExitParameter)
        {
            failure = Location(definition.Mode, -1, hit.SourceStepIndex, hit.SourceSpanIndex,
                "native-anchor-has-no-single-certified-original-W6-SourceT");
            return false;
        }

        try
        {
            if (definition.Mode == RegionDefinitionMode.Boundary)
            {
                var boundary = definition.Boundary;
                if (boundary is null || hit.SourceStepIndex >= boundary.Value.ClosedSourceConstraint.Steps.Count)
                {
                    failure = Location(definition.Mode, -1, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "Boundary-anchor-W6-step-out-of-range");
                    return false;
                }

                var step = boundary.Value.ClosedSourceConstraint.Steps[hit.SourceStepIndex];
                sourceCurve = step.Segment;
                if (sourceCurve is null || sourceCurve.Dimension != 3 ||
                    !ReferenceEquals(step.Relation.Source, boundary.Value.TargetSource))
                {
                    failure = Location(definition.Mode, -1, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "Boundary-anchor-does-not-name-the-accepted-W6-3D-step");
                    return false;
                }

                if (!TryReadBoundarySourceFaces(boundary.Value, step, hit.SourceSpanIndex,
                        hit.EntryParameter, hit.EntryParameter, out allowedSourceFaces, out var ownerFailure))
                {
                    failure = Location(definition.Mode, -1, hit.SourceStepIndex,
                        hit.SourceSpanIndex, ownerFailure);
                    return false;
                }
            }
            else if (definition.Mode == RegionDefinitionMode.Area)
            {
                var area = definition.Area;
                if (area is null || hit.SourceStepIndex >= area.Value.SourceConstraints.Count ||
                    hit.SourceSpanIndex < 0 || area.Value.TargetSource is not Brep sourceBrep)
                {
                    failure = Location(definition.Mode, -1, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "Area-anchor-constraint-or-loop-out-of-range");
                    return false;
                }

                var constraint = area.Value.SourceConstraints[hit.SourceStepIndex];
                if (constraint.TrimmedPatch is not { } patch || patch.Faces.Count != 1 ||
                    constraint.Accepted.Kind != RegionAcceptedRelationKind.BrepFace ||
                    !ReferenceEquals(constraint.Accepted.Source, area.Value.TargetSource) ||
                    hit.SourceSpanIndex >= patch.Faces[0].Loops.Count)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "Area-anchor-W5-loop-unavailable");
                    return false;
                }

                if (constraint.Accepted.SourceIndex < 0 ||
                    constraint.Accepted.SourceIndex >= sourceBrep.Faces.Count)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "Area-anchor-source-face-owner-invalid");
                    return false;
                }

                allowedSourceFaces.Add(constraint.Accepted.SourceIndex);
                sourceCurve = patch.Faces[0].Loops[hit.SourceSpanIndex].To2dCurve();
                ownsCurve = true;
            }
            else
            {
                failure = "anchor-source-mode-unknown";
                return false;
            }

            if (sourceCurve is null ||
                sourceCurve.Dimension != (definition.Mode == RegionDefinitionMode.Area ? 2 : 3) ||
                !sourceCurve.Domain.IncludesParameter(hit.EntryParameter))
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-SourceT-outside-original-W6-domain-or-mode-curve");
                return false;
            }

            var nativePoint = expectedPoint;
            var sourcePoint = sourceCurve.PointAt(hit.EntryParameter);
            if (!sourcePoint.IsValid)
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-original-source-point-is-invalid");
                return false;
            }

            var eventWorld = expectedPoint;
            var incidentFaces = new HashSet<int>();
            if (hit.Kind == RegionBoundaryHitKind.ExistingVertex)
            {
                if (hit.TopologyVertexIndex < 0 || hit.TopologyVertexIndex >= mesh.TopologyVertices.Count)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-native-topology-vertex-out-of-range");
                    return false;
                }

                var vertex = mesh.TopologyVertices[hit.TopologyVertexIndex];
                nativePoint = new Point3d(vertex.X, vertex.Y, vertex.Z);
                eventWorld = nativePoint;
                var connectedEdges = mesh.TopologyVertices.ConnectedEdges(hit.TopologyVertexIndex);
                if (connectedEdges is null || connectedEdges.Length == 0)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-native-topology-vertex-has-no-connected-edges");
                    return false;
                }

                foreach (var edgeIndex in connectedEdges)
                {
                    if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-connected-topology-edge-index-out-of-range");
                        return false;
                    }

                    var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
                    if (connectedFaces is null || connectedFaces.Length == 0)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-connected-topology-edge-has-no-incident-faces");
                        return false;
                    }

                    foreach (var faceIndex in connectedFaces)
                    {
                        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
                        {
                            failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                                hit.SourceSpanIndex, "anchor-connected-topology-edge-face-index-out-of-range");
                            return false;
                        }

                        incidentFaces.Add(faceIndex);
                    }
                }
            }
            else if (hit.Kind == RegionBoundaryHitKind.TopologyEdgeInterior)
            {
                if (hit.TopologyEdgeIndex < 0 || hit.TopologyEdgeIndex >= mesh.TopologyEdges.Count ||
                    !double.IsFinite(hit.EdgeParameter) || hit.EdgeParameter <= 0.0 || hit.EdgeParameter >= 1.0)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-native-topology-edge-or-parameter-invalid");
                    return false;
                }

                var edgeLine = mesh.TopologyEdges.EdgeLine(hit.TopologyEdgeIndex);
                nativePoint = edgeLine.PointAt(hit.EdgeParameter);
                eventWorld = nativePoint;
                if (definition.Mode == RegionDefinitionMode.Boundary)
                {
                    var edgeDirection = edgeLine.To - edgeLine.From;
                    var edgeLengthSquared = edgeDirection.SquareLength;
                    var rawParameter = edgeLengthSquared > 0.0
                        ? ((sourcePoint - edgeLine.From) * edgeDirection) / edgeLengthSquared
                        : double.NaN;
                    if (!double.IsFinite(edgeLengthSquared) || edgeLengthSquared <= 0.0 ||
                        !double.IsFinite(rawParameter) || rawParameter < 0.0 || rawParameter > 1.0)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-source-event-is-outside-finite-native-edge");
                        return false;
                    }

                    eventWorld = edgeLine.From + rawParameter * edgeDirection;
                    if (!eventWorld.IsValid || eventWorld.DistanceTo(sourcePoint) > tolerance ||
                        eventWorld.DistanceTo(nativePoint) > tolerance)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-source-event-does-not-match-one-finite-native-edge-point");
                        return false;
                    }
                }

                var connected = mesh.TopologyEdges.GetConnectedFaces(hit.TopologyEdgeIndex);
                if (connected is null || connected.Length == 0)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-native-topology-edge-has-no-incident-faces");
                    return false;
                }

                foreach (var faceIndex in connected)
                {
                    incidentFaces.Add(faceIndex);
                }
            }

            if (!nativePoint.IsValid || !eventWorld.IsValid ||
                nativePoint.DistanceTo(expectedPoint) > tolerance || incidentFaces.Count == 0 ||
                (definition.Mode == RegionDefinitionMode.Boundary && sourcePoint.DistanceTo(eventWorld) > tolerance))
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-does-not-match-a-real-current-native-topology-point-or-edge");
                return false;
            }

            if (prepared.SourceEvaluationMap is not { } sourceMap ||
                sourceMap.SourceFaceIndexByMeshFace.Count != mesh.Faces.Count ||
                sourceMap.SurfaceParameterByMeshVertex.Count != mesh.Vertices.Count)
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-source-face-UV-map-unavailable");
                return false;
            }

            var chartFound = false;
            var chartUvsBySourceFace = new Dictionary<int, (Point2d Uv, FaceChart Chart)>();
            var certifiedEvent = new SharedSourceEvent(hit.SourceStepIndex, hit.SourceSpanIndex,
                hit.EntryParameter, eventWorld);
            foreach (var faceIndex in incidentFaces)
            {
                if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-native-face-index-out-of-range");
                    return false;
                }

                var candidateSourceFace = sourceMap.SourceFaceIndexByMeshFace[faceIndex];
                if (!allowedSourceFaces.Contains(candidateSourceFace))
                {
                    continue;
                }

                if (!TryReadChart(mesh, sourceMap, definition.Mode, faceIndex, candidateSourceFace,
                        sourceCurve, hit.EntryParameter, hit.EntryParameter,
                        out var candidateChart, out var chartFailure) ||
                    !TryPointOnParent(sourceCurve, candidateChart, definition.Mode,
                        hit.EntryParameter, tolerance,
                        out var candidateWorld, out var candidateUv))
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-source-chart-disagrees:" + chartFailure);
                    return false;
                }

                // A quad parent carries both physical facets on one temporary chart but TryReadChart
                // returns the primary (facet 0) chart. When the anchor UV belongs to the other facet the
                // primary lift rejects it; retry the sibling facet so the accepted forward-World proof runs
                // on the facet that actually owns the anchor. No other chart/consumer behavior changes.
                var liftChart = candidateChart;
                var liftOk = candidateChart.TrySourceUvAtWorld(
                    candidateUv, eventWorld, 0.0, candidateWorld, 0.0, tolerance, out _);
                if (!liftOk && candidateChart.IsQuad)
                {
                    liftChart = candidateChart.OtherFacet;
                    liftOk = liftChart.TrySourceUvAtWorld(
                        candidateUv, eventWorld, 0.0, candidateWorld, 0.0, tolerance, out _);
                }

                if (candidateWorld.DistanceTo(nativePoint) > tolerance || !liftOk)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-source-t-or-UV-does-not-forward-lift-to-the-certified-World");
                    return false;
                }

                if (chartUvsBySourceFace.TryGetValue(candidateSourceFace, out var priorSourceChart) &&
                    (!priorSourceChart.Chart.TrySourceUvAtWorld(priorSourceChart.Uv, eventWorld, 0.0,
                         candidateWorld, 0.0, tolerance, out _) ||
                     !liftChart.TrySourceUvAtWorld(candidateUv, eventWorld, 0.0,
                         candidateWorld, 0.0, tolerance, out _)))
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-incident-source-charts-do-not-forward-lift-to-one-W6-World");
                    return false;
                }

                Point2d eventUv;
                if (definition.Mode == RegionDefinitionMode.Boundary)
                {
                    eventUv = candidateUv;
                }
                else
                {
                    eventUv = candidateUv;
                    if (candidateWorld.DistanceTo(eventWorld) > tolerance)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-shared-area-event-does-not-lift-to-native-point");
                        return false;
                    }
                }

                if (!certifiedEvent.TryAdd(candidateSourceFace, eventWorld, eventUv, liftChart, tolerance))
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-has-non-equivalent-shared-source-event");
                    return false;
                }

                if (!chartFound)
                {
                    chartFound = true;
                }

                chartUvsBySourceFace[candidateSourceFace] = (candidateUv, liftChart);
            }

            if (!chartFound)
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-has-no-source-owned-incident-parent-facet");
                return false;
            }

            var selectedIncident = false;
            var outsideIncident = false;
            foreach (var faceIndex in incidentFaces)
            {
                if (faceIndex < 0 || faceIndex >= region.FaceMembership.Count)
                {
                    failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                        hit.SourceSpanIndex, "anchor-membership-face-index-out-of-range");
                    return false;
                }

                // A Crossed face contains both sides of the accepted W7 source boundary.
                // It is therefore sufficient selected-side evidence for an anchor when the
                // native mesh has no fully Inside face incident to that edge.
                selectedIncident |= region.FaceMembership[faceIndex] == RegionMembership.Inside ||
                                    region.FaceMembership[faceIndex] == RegionMembership.Crossed;
                outsideIncident |= region.FaceMembership[faceIndex] == RegionMembership.Outside ||
                                   region.FaceMembership[faceIndex] == RegionMembership.Crossed;
            }

            if (!selectedIncident || !outsideIncident)
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-is-not-on-the-accepted-selected-outside-interface");
                return false;
            }

            var matchingFaceInteriorEndpoint = false;
            foreach (var adjacent in component.Hits)
            {
                if (adjacent.Kind != RegionBoundaryHitKind.FaceInterior ||
                    adjacent.SourceStepIndex != hit.SourceStepIndex ||
                    adjacent.SourceSpanIndex != hit.SourceSpanIndex)
                {
                    continue;
                }

                if (adjacent.EntryParameter == hit.EntryParameter)
                {
                    matchingFaceInteriorEndpoint = true;
                    if (adjacent.EntryPoint.DistanceTo(eventWorld) > tolerance)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-disagrees-with-directed-FaceInterior-entry-endpoint");
                        return false;
                    }
                }

                if (adjacent.ExitParameter == hit.EntryParameter)
                {
                    matchingFaceInteriorEndpoint = true;
                    if (adjacent.ExitPoint.DistanceTo(eventWorld) > tolerance)
                    {
                        failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                            hit.SourceSpanIndex, "anchor-disagrees-with-directed-FaceInterior-exit-endpoint");
                        return false;
                    }
                }
            }

            if (!matchingFaceInteriorEndpoint)
            {
                failure = Location(definition.Mode, hit.SourceStepIndex, hit.SourceStepIndex,
                    hit.SourceSpanIndex, "anchor-has-no-matching-directed-FaceInterior-endpoint");
                return false;
            }

            sourceEvent = certifiedEvent;
            return true;
        }
        finally
        {
            if (ownsCurve)
            {
                sourceCurve?.Dispose();
            }
        }
    }

    private static bool TryReadChart(
        Mesh mesh,
        BrepSourceEvaluationMap sourceMap,
        RegionDefinitionMode mode,
        int faceIndex,
        int sourceFaceIndex,
        Curve sourceCurve,
        double t0,
        double t1,
        out FaceChart chart,
        out string failure)
    {
        chart = default;
        failure = string.Empty;
        if (sourceCurve.Dimension != (mode == RegionDefinitionMode.Area ? 2 : 3) ||
            sourceFaceIndex < 0 || faceIndex < 0 || faceIndex >= sourceMap.SourceFaceIndexByMeshFace.Count ||
            sourceMap.SourceFaceIndexByMeshFace[faceIndex] != sourceFaceIndex ||
            sourceMap.SurfaceParameterByMeshVertex.Count != mesh.Vertices.Count)
        {
            failure = "source chart owner/count mismatch";
            return false;
        }

        var face = mesh.Faces.GetFace(faceIndex);
        if (!face.IsQuad && !face.IsTriangle)
        {
            failure = "source parent face is neither a triangle nor a quad";
            return false;
        }

        var vertices = face.IsQuad
            ? new[] { face.A, face.B, face.C, face.D }
            : new[] { face.A, face.B, face.C };
        if (vertices.Length == 4)
        {
            var ac = mesh.Vertices.Point3dAt(vertices[0]).DistanceTo(mesh.Vertices.Point3dAt(vertices[2]));
            var bd = mesh.Vertices.Point3dAt(vertices[1]).DistanceTo(mesh.Vertices.Point3dAt(vertices[3]));
            if (!double.IsFinite(ac) || !double.IsFinite(bd) || ac <= 0.0 || bd <= 0.0)
            {
                failure = "warped-quad has an invalid 3-D parent-facet diagonal";
                return false;
            }

            var useAc = ac <= bd;
            var diagonalA = useAc ? vertices[0] : vertices[1];
            var diagonalB = useAc ? vertices[2] : vertices[3];
            var first = useAc
                ? new FaceChart(mesh, sourceMap, vertices[0], vertices[1], vertices[2], sourceFaceIndex, 0, true, diagonalA, diagonalB, vertices[0], vertices[2], vertices[3])
                : new FaceChart(mesh, sourceMap, vertices[1], vertices[2], vertices[3], sourceFaceIndex, 0, true, diagonalA, diagonalB, vertices[1], vertices[3], vertices[0]);
            var second = useAc
                ? new FaceChart(mesh, sourceMap, vertices[0], vertices[2], vertices[3], sourceFaceIndex, 1, true, diagonalA, diagonalB, vertices[0], vertices[1], vertices[2])
                : new FaceChart(mesh, sourceMap, vertices[1], vertices[3], vertices[0], sourceFaceIndex, 1, true, diagonalA, diagonalB, vertices[1], vertices[2], vertices[3]);
            if (!first.IsValid || !second.IsValid)
            {
                failure = "warped-quad source chart is singular";
                return false;
            }

            // Keep both candidate facets on this temporary chart. The real source-t diagonal
            // events and unique elementary-child owner are established later in TryAppendInterval.
            chart = first;
            return true;
        }

        var triangle = new FaceChart(mesh, sourceMap, face.A, face.B, face.C, sourceFaceIndex);
        if (!triangle.IsValid)
        {
            failure = "source-backed triangle chart is singular";
            return false;
        }

        if (mode == RegionDefinitionMode.Area &&
            !ContainsSourcePoint(triangle, sourceCurve.PointAt(Midpoint(t0, t1))))
        {
            failure = "source-backed triangle midpoint is outside its source UV facet";
            return false;
        }

        chart = triangle;
        return true;
    }

    private static bool MergeSharedEvent(RegionDefinitionMode mode, List<SharedSourceEvent> events,
        SharedSourceEvent candidate, double tolerance, out string failure)
    {
        failure = string.Empty;
        if (candidate is null || !candidate.World.IsValid)
        {
            failure = "shared-source-event-is-invalid";
            return false;
        }

        var existing = events.FirstOrDefault(item => item.Step == candidate.Step &&
            item.Span == candidate.Span && item.Parameter == candidate.Parameter);
        if (existing is null)
        {
            events.Add(candidate);
            return true;
        }

        if (existing.World.DistanceTo(candidate.World) > tolerance)
        {
            failure = Location(mode, -1, candidate.Step, candidate.Span,
                "same-source-t-has-non-equivalent-native-event-points");
            return false;
        }

        foreach (var sourceUv in candidate.SourceUvs)
        {
            if (!existing.TryAdd(sourceUv.Key, candidate.World, sourceUv.Value,
                    candidate.SourceCharts[sourceUv.Key], tolerance))
            {
                failure = Location(mode, -1, candidate.Step, candidate.Span,
                    "same-source-t-has-non-equivalent-source-face-event-UV");
                return false;
            }
        }

        return true;
    }

    private static bool TryAddSharedEvent(List<SharedSourceEvent> events, int step, int span, double parameter,
        int sourceFace, Point3d world, Point2d sourceUv, FaceChart chart, double tolerance, out string failure)
    {
        failure = string.Empty;
        var sourceEvent = events.FirstOrDefault(item => item.Step == step && item.Span == span &&
            item.Parameter == parameter);
        if (sourceEvent is null)
        {
            sourceEvent = new SharedSourceEvent(step, span, parameter, world);
            events.Add(sourceEvent);
        }

        if (!sourceEvent.TryAdd(sourceFace, world, sourceUv, chart, tolerance))
        {
            failure = "same-original-source-t-has-non-equivalent-shared-event";
            return false;
        }

        return true;
    }

    private static bool TryUseSharedEvent(List<SharedSourceEvent> events, int step, int span, double parameter,
        int sourceFace, FaceChart chart, double tolerance, ref Point3d world, ref Point2d sourceUv, out string failure)
    {
        failure = string.Empty;
        var sourceEvent = events.FirstOrDefault(item => item.Step == step && item.Span == span &&
            item.Parameter == parameter);
        if (sourceEvent is null)
        {
            return true;
        }

        if (!sourceEvent.TryGet(sourceFace, out var eventUv) ||
            !sourceEvent.TryGetChart(sourceFace, out var eventChart) ||
            !world.IsValid || world.DistanceTo(sourceEvent.World) > tolerance ||
            !eventChart.TrySourceUvAtWorld(eventUv, sourceEvent.World, 0.0, sourceEvent.World,
                0.0, tolerance, out _) ||
            !chart.TrySourceUvAtWorld(eventUv, sourceEvent.World, 0.0, world, 0.0, tolerance, out _) ||
            !chart.TrySourceUvAtWorld(sourceUv, sourceEvent.World, 0.0, world, 0.0, tolerance, out _))
        {
            failure = "shared-native-event-does-not-match-child-source-facet-forward-World-locus";
            return false;
        }

        world = sourceEvent.World;
        sourceUv = eventUv;
        return true;
    }

    private static bool ContainsSourcePoint(FaceChart chart, Point3d point)
    {
        if (!point.IsValid)
        {
            return false;
        }

        return chart.Contains(new Point2d(point.X, point.Y));
    }

    private static bool TryPoint(
        Curve curve, FaceChart chart, RegionDefinitionMode mode, double t,
        double tolerance, out Point3d point, out Point2d sourceUv)
    {
        var raw = curve.PointAt(t);
        if (!raw.IsValid)
        {
            point = default;
            sourceUv = default;
            return false;
        }

        if (mode == RegionDefinitionMode.Area && curve.Dimension == 2)
        {
            sourceUv = new Point2d(raw.X, raw.Y);
            return chart.TryLift(sourceUv, out point);
        }

        if (mode == RegionDefinitionMode.Boundary && curve.Dimension == 3 &&
            chart.TrySourceUvFromWorld(raw, tolerance, out sourceUv))
        {
            return chart.TryLift(sourceUv, out point);
        }

        point = default;
        sourceUv = default;
        return false;
    }

    private static bool TryPointOnParent(
        Curve curve, FaceChart chart, RegionDefinitionMode mode, double t,
        double tolerance, out Point3d point, out Point2d sourceUv)
    {
        if (!chart.IsQuad)
        {
            return TryPoint(curve, chart, mode, t, tolerance, out point, out sourceUv);
        }

        var first = chart.FacetIndex == 0 ? chart : chart.OtherFacet;
        var second = chart.FacetIndex == 0 ? chart.OtherFacet : chart;
        var firstOk = TryPoint(curve, first, mode, t, tolerance, out var firstPoint, out var firstUv);
        var secondOk = TryPoint(curve, second, mode, t, tolerance, out var secondPoint, out var secondUv);
        if (firstOk && secondOk)
        {
            var originalWorld = mode == RegionDefinitionMode.Boundary ? curve.PointAt(t) : default;
            if (firstPoint.DistanceTo(secondPoint) > tolerance ||
                (mode == RegionDefinitionMode.Boundary &&
                 (!first.TrySourceUvAtWorld(firstUv, originalWorld, 0.0, firstPoint, 0.0,
                      tolerance, out _) ||
                  !second.TrySourceUvAtWorld(secondUv, originalWorld, 0.0, secondPoint, 0.0,
                      tolerance, out _))))
            {
                point = default;
                sourceUv = default;
                return false;
            }

            point = firstPoint;
            sourceUv = firstUv;
            return true;
        }

        point = firstOk ? firstPoint : secondPoint;
        sourceUv = firstOk ? firstUv : secondUv;
        return firstOk || secondOk;
    }

    private static bool TryAppendInterval(
        RegionDefinitionMode mode,
        int constraintIndex,
        int stepIndex,
        int spanIndex,
        int sourceFaceIndex,
        int parentFaceIndex,
        Curve sourceCurve,
        FaceChart chart,
        double start,
        double end,
        double tolerance,
        ref int childCount,
        List<SharedSourceEvent> sharedEvents,
        List<CertifiedInterval> output,
        out string failure)
    {
        failure = string.Empty;
        var cuts = new List<double> { start, end };
        if (chart.IsValid && sourceCurve is not null &&
            !TryAddQuadDiagonalEvents(mode, sourceCurve, chart, start, end, tolerance,
                stepIndex, spanIndex, sourceFaceIndex, sharedEvents, cuts,
                out var diagonalEventFailure))
        {
            failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                "native-source-curve-diagonal-events-ambiguous:" + diagonalEventFailure);
            return false;
        }

        if (!double.IsFinite(start) || !double.IsFinite(end) || start == end ||
            !double.IsFinite(end - start))
        {
            failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                "source-t-interval-is-not-finite-and-directed");
            return false;
        }

        var direction = Math.Sign(end - start);
        var sourceEnvelope = ParameterDomainEnvelope(sourceCurve!.Domain.Length);

        var firstOutputIndex = output.Count;
        cuts.Sort();
        if (direction < 0)
        {
            cuts.Reverse();
        }

        for (var index = 0; index + 1 < cuts.Count; index++)
        {
            var childChart = chart;
            if (chart.IsQuad &&
                !TryReadChartForChild(mode, sourceCurve!, chart, cuts[index], cuts[index + 1],
                    tolerance, out childChart))
            {
                failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                    "quad-child-has-no-unique-parent-facet");
                return false;
            }

            if (!TryRefine(sourceCurve!, childChart, mode, cuts[index], cuts[index + 1], tolerance,
                    0, ref childCount, constraintIndex, stepIndex, spanIndex, sourceFaceIndex,
                    parentFaceIndex, sharedEvents, output, out var refineFailure))
            {
                failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                    refineFailure);
                return false;
            }

        }

        var expected = start;
        for (var index = firstOutputIndex; index < output.Count; index++)
        {
            var child = output[index];
            if (Math.Abs(child.Start - expected) > sourceEnvelope ||
                Math.Sign(child.End - child.Start) != direction)
            {
                failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                    "certified-children-do-not-preserve-exact-directed-source-t-partition");
                return false;
            }

            expected = child.End;
        }

        if (Math.Abs(expected - end) > sourceEnvelope || output.Count == firstOutputIndex)
        {
            failure = Location(mode, constraintIndex, stepIndex, spanIndex,
                "certified-children-do-not-reach-exact-original-source-t-endpoint");
            return false;
        }

        return true;
    }

    private static bool TryReadChartForChild(
        RegionDefinitionMode mode, Curve sourceCurve, FaceChart chart, double start, double end,
        double tolerance, out FaceChart selected)
    {
        selected = chart;
        var middleT = Midpoint(start, end);
        var first = chart.FacetIndex == 0 ? chart : chart.OtherFacet;
        var second = chart.FacetIndex == 0 ? chart.OtherFacet : chart;
        var firstContains = TryPoint(sourceCurve, first, mode, middleT, tolerance, out _, out _);
        var secondContains = TryPoint(sourceCurve, second, mode, middleT, tolerance, out _, out _);
        if (firstContains == secondContains)
        {
            return false;
        }

        selected = firstContains ? first : second;
        return true;
    }

    private static bool TryAddQuadDiagonalEvents(
        RegionDefinitionMode mode, Curve curve, FaceChart chart,
        double start, double end, double worldTolerance, int step, int span, int sourceFace,
        List<SharedSourceEvent> sharedEvents, List<double> cuts, out string failure)
    {
        failure = string.Empty;
        if (!chart.IsQuad)
        {
            return true;
        }

        if (!double.IsFinite(start) || !double.IsFinite(end) || start == end ||
            !curve.Domain.IncludesParameter(start) || !curve.Domain.IncludesParameter(end))
        {
            failure = "invalid-original-source-domain";
            return false;
        }

        var area = mode == RegionDefinitionMode.Area;
        var tolerance = area
            ? DimensionlessEnvelope(chart.QuadDiagonalStartUv.DistanceTo(chart.QuadDiagonalEndUv))
            : worldTolerance;
        var diagonalA = area
            ? new Point3d(chart.QuadDiagonalStartUv.X, chart.QuadDiagonalStartUv.Y, 0.0)
            : chart.QuadDiagonalStartWorld;
        var diagonalB = area
            ? new Point3d(chart.QuadDiagonalEndUv.X, chart.QuadDiagonalEndUv.Y, 0.0)
            : chart.QuadDiagonalEndWorld;
        var direction = diagonalB - diagonalA;
        var lengthSquared = direction.SquareLength;
        if (!diagonalA.IsValid || !diagonalB.IsValid || !double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
        {
            failure = "invalid-finite-diagonal";
            return false;
        }

        Curve intersectionSource = curve;
        Curve? areaIntersectionSource = null;
        if (area)
        {
            areaIntersectionSource = curve.DuplicateCurve();
            if (areaIntersectionSource is null || areaIntersectionSource.Dimension != 2 ||
                !areaIntersectionSource.ChangeDimension(3) || areaIntersectionSource.Dimension != 3 ||
                areaIntersectionSource.Domain.T0 != curve.Domain.T0 ||
                areaIntersectionSource.Domain.T1 != curve.Domain.T1)
            {
                areaIntersectionSource?.Dispose();
                failure = "area-source-curve-could-not-be-lifted-to-3d-with-exact-original-domain";
                return false;
            }

            intersectionSource = areaIntersectionSource;
        }

        var diagonal = new Line(diagonalA, diagonalB);
        Curve? diagonalCurve = area
            ? new LineCurve(new Point3d(chart.QuadDiagonalStartUv.X, chart.QuadDiagonalStartUv.Y, 0.0),
                new Point3d(chart.QuadDiagonalEndUv.X, chart.QuadDiagonalEndUv.Y, 0.0))
            : null;
        var roots = new Dictionary<double, Point3d>();
        try
        {
            var events = area
                ? Intersection.CurveCurve(intersectionSource, diagonalCurve!, tolerance, tolerance)
                : Intersection.CurveLine(curve, diagonal, worldTolerance, worldTolerance);
            if (events is null)
            {
                failure = area ? "source-curve-curve-returned-null" : "source-curve-line-returned-null";
                return false;
            }

            using (events)
            {
                foreach (var item in events)
                {
                    if (item.IsOverlap)
                    {
                        failure = "source-diagonal-overlap-event";
                        return false;
                    }

                    if (!item.IsPoint)
                    {
                        failure = "source-diagonal-event-is-not-a-point";
                        return false;
                    }

                    var rawT = item.ParameterA;
                    if (!double.IsFinite(rawT) || !curve.Domain.IncludesParameter(rawT) ||
                        !double.IsFinite(item.ParameterB))
                    {
                        failure = "source-diagonal-event-has-invalid-parameters";
                        return false;
                    }

                    if (rawT <= Math.Min(start, end) || rawT >= Math.Max(start, end))
                    {
                        continue;
                    }

                    var sourcePoint = curve.PointAt(rawT);
                    if (!sourcePoint.IsValid)
                    {
                        failure = "original-source-point-is-invalid-at-event";
                        return false;
                    }

                    var amount = ((sourcePoint - diagonalA) * direction) / lengthSquared;
                    if (!double.IsFinite(amount) || amount < 0.0 || amount > 1.0)
                    {
                        failure = "event-is-outside-finite-quad-diagonal";
                        return false;
                    }

                    var diagonalPoint = diagonalA + amount * direction;
                    var residual = sourcePoint.DistanceTo(diagonalPoint);
                    var eventSourceResidual = item.PointA.DistanceTo(sourcePoint);
                    var eventDiagonalResidual = item.PointB.DistanceTo(diagonalPoint);
                    if (!diagonalPoint.IsValid || !double.IsFinite(residual) || residual > tolerance ||
                        !item.PointA.IsValid || !item.PointB.IsValid ||
                        !double.IsFinite(eventSourceResidual) || eventSourceResidual > tolerance ||
                        !double.IsFinite(eventDiagonalResidual) || eventDiagonalResidual > tolerance)
                    {
                        failure = "source-or-diagonal-event-point-residual-exceeds-mode-tolerance";
                        return false;
                    }

                    var tangent = curve.TangentAt(rawT);
                    var crossing = area
                        ? tangent.X * direction.Y - tangent.Y * direction.X
                        : Vector3d.CrossProduct(tangent, direction).Length;
                    if (!double.IsFinite(crossing) || crossing == 0.0)
                    {
                        failure = "source-tangent-is-ambiguous-at-diagonal-event";
                        return false;
                    }

                    var eventWorld = diagonalPoint;
                    Point2d eventUv;
                    if (area)
                    {
                        if (!TryPointOnParent(curve, chart, mode, rawT, worldTolerance,
                                out var worldPoint, out eventUv))
                        {
                            failure = "area-diagonal-event-has-no-unique-parent-world-lift";
                            return false;
                        }

                        var worldDiagonalPoint = chart.QuadDiagonalStartWorld + amount *
                            (chart.QuadDiagonalEndWorld - chart.QuadDiagonalStartWorld);
                        if (!worldDiagonalPoint.IsValid ||
                            worldPoint.DistanceTo(worldDiagonalPoint) > worldTolerance)
                        {
                            failure = "area-diagonal-event-world-point-disagrees-with-quad-diagonal";
                            return false;
                        }

                        eventWorld = worldDiagonalPoint;
                    }
                    else
                    {
                        if (!TryPointOnParent(curve, chart, mode, rawT, worldTolerance,
                                out var worldPoint, out eventUv))
                        {
                            failure = "boundary-diagonal-event-has-no-unique-parent-world-and-UV";
                            return false;
                        }

                        if (worldPoint.DistanceTo(diagonalPoint) > worldTolerance)
                        {
                            failure = "boundary-diagonal-event-does-not-match-parent-facet-point";
                            return false;
                        }
                    }

                    if (!TryAddSharedEvent(sharedEvents, step, span, rawT, sourceFace,
                            eventWorld, eventUv, chart, worldTolerance, out failure))
                    {
                        return false;
                    }

                    if (roots.TryGetValue(rawT, out var priorPoint))
                    {
                        if (priorPoint.DistanceTo(sourcePoint) > tolerance)
                        {
                            failure = "duplicate-original-t-root-has-non-equivalent-source-point";
                            return false;
                        }

                        continue;
                    }

                    roots.Add(rawT, sourcePoint);
                    if (!cuts.Contains(rawT))
                    {
                        cuts.Add(rawT);
                    }
                }
            }

            return true;
        }
        finally
        {
            areaIntersectionSource?.Dispose();
            diagonalCurve?.Dispose();
        }
    }

    private static bool TryRefine(
        Curve sourceCurve, FaceChart chart, RegionDefinitionMode mode, double start, double end,
        double tolerance, int depth, ref int childCount, int constraint, int step, int span,
        int sourceFace, int parentFace, List<SharedSourceEvent> sharedEvents,
        List<CertifiedInterval> output, out string failure)
    {
        failure = string.Empty;
        if (output.Count >= MaxCertifiedChildren || ++childCount > MaxCertifiedChildren)
        {
            failure = "source interval output/recursion budget reached";
            return false;
        }

        if (depth > MaxSubdivisionDepth)
        {
            failure = "source interval subdivision depth limit reached at depth=" + depth;
            return false;
        }

        var low = Math.Min(start, end);
        var high = Math.Max(start, end);
        if (!double.IsFinite(start) || !double.IsFinite(end) || start == end ||
            !double.IsFinite(end - start))
        {
            failure = "original W6 source interval has no finite directed progress";
            return false;
        }

        var direction = Math.Sign(end - start);

        Curve? trimmed = null;
        NurbsCurve? nurbs = null;
        try
        {
            trimmed = sourceCurve.Trim(new Interval(low, high));
            if (trimmed is null)
            {
                failure = "native source Curve.Trim returned null";
                return false;
            }

            var hasNurbs = trimmed.HasNurbsForm();
            if (hasNurbs == 2)
            {
                failure = "geometryLocusObserved=true; originalSourceDirectionProven=false; " +
                          "native trimmed source HasNurbsForm()=2 does not preserve certified original W6 t progress";
                return false;
            }

            if (hasNurbs != 1 ||
                (direction < 0 && !trimmed.Reverse()) ||
                (nurbs = trimmed.ToNurbsCurve()) is null || nurbs.Points.Count == 0)
            {
                failure = "native trimmed source HasNurbsForm()=" + hasNurbs +
                          "; an exact same-locus, original-direction NURBS form is unavailable";
                return false;
            }

            if (!TryPoint(sourceCurve, chart, mode, start, tolerance,
                    out var first, out var firstUv) ||
                !TryPoint(sourceCurve, chart, mode, end, tolerance,
                    out var last, out var lastUv))
            {
                failure = "source interval endpoint is outside its parent facet; facet=" +
                          (parentFace * 2 + chart.FacetIndex) + ",t0=" + start + ",t1=" + end +
                          ",p0=" + sourceCurve.PointAt(start) + ",p1=" + sourceCurve.PointAt(end);
                return false;
            }

            if (!TryUseSharedEvent(sharedEvents, step, span, start, sourceFace, chart, tolerance,
                    ref first, ref firstUv, out failure) ||
                !TryUseSharedEvent(sharedEvents, step, span, end, sourceFace, chart, tolerance,
                    ref last, ref lastUv, out failure))
            {
                return false;
            }

            var chord = last - first;
            var chordLengthSquared = chord.SquareLength;
            if (!double.IsFinite(chordLengthSquared))
            {
                failure = "source interval has no finite directed chord";
                return false;
            }

            var bound = 0.0;
            var hasChord = chordLengthSquared > 0.0;
            var mustSubdivide = !hasChord;
            var chordLength = hasChord ? Math.Sqrt(chordLengthSquared) : 0.0;

            var progresses = new List<double>();
            for (var index = 0; index < nurbs.Points.Count; index++)
            {
                var control = nurbs.Points[index];
                var raw = control.Location;
                if (!raw.IsValid || !double.IsFinite(control.Weight) || control.Weight <= 0.0)
                {
                    failure = "source NURBS control point or weight is invalid";
                    return false;
                }

                Point2d controlUv;
                Point3d lifted;
                if (mode == RegionDefinitionMode.Area && sourceCurve.Dimension == 2)
                {
                    controlUv = new Point2d(raw.X, raw.Y);
                    if (!chart.TryLift(controlUv, out lifted))
                    {
                        failure = "control-point-outside-parent-facet";
                        return false;
                    }
                }
                else if (mode == RegionDefinitionMode.Boundary && sourceCurve.Dimension == 3 &&
                         chart.TrySourceUvFromWorld(raw, tolerance, out controlUv))
                {
                    lifted = raw;
                }
                else
                {
                    failure = "control-point-outside-parent-facet";
                    return false;
                }

                if (!hasChord)
                {
                    continue;
                }

                var progress = ((lifted - first) * chord) / chordLengthSquared;
                if (!double.IsFinite(progress))
                {
                    failure = "source control-point progress is non-finite";
                    return false;
                }

                progresses.Add(progress);
                var nearest = first + chord * Math.Max(0.0, Math.Min(1.0, progress));
                var distance = lifted.DistanceTo(nearest);
                if (!double.IsFinite(distance))
                {
                    failure = "source control-point chord distance is non-finite";
                    return false;
                }

                bound = Math.Max(bound, distance);
            }

            var controlPointBacktracks = false;
            for (var index = 1; index < progresses.Count; index++)
            {
                var reverseProgress = progresses[index - 1] - progresses[index];
                if (reverseProgress > 0.0 && reverseProgress * chordLength > RhinoMath.ZeroTolerance)
                {
                    controlPointBacktracks = true;
                    mustSubdivide = true;
                }
            }

            var leavesDirectedInterval = false;
            foreach (var progress in progresses)
            {
                var outsideProgress = progress < 0.0 ? -progress : progress > 1.0 ? progress - 1.0 : 0.0;
                if (outsideProgress > 0.0 && outsideProgress * chordLength > RhinoMath.ZeroTolerance)
                {
                    leavesDirectedInterval = true;
                    break;
                }
            }

            mustSubdivide |= leavesDirectedInterval;

            if (depth >= MaxSubdivisionDepth && (mustSubdivide || bound > tolerance))
            {
                failure = "source interval subdivision depth limit reached; original source direction " +
                          "cannot be certified; t0=" + start + ",t1=" + end + ",zeroChord=" + !hasChord +
                          ",controlPointBacktracks=" + controlPointBacktracks +
                          ",controlPointLeavesDirectedInterval=" + leavesDirectedInterval +
                          ",worldBound=" + bound + ",worldTolerance=" + tolerance;
                return false;
            }

            if (!mustSubdivide && bound <= tolerance)
            {
                if (output.Count >= MaxCertifiedChildren)
                {
                    failure = "source interval output/recursion budget reached";
                    return false;
                }

                var polyline = new Polyline(new[] { first, last });
                if (!polyline.IsValid)
                {
                    failure = "certified chord polyline is invalid";
                    return false;
                }

                output.Add(new CertifiedInterval(constraint, mode, step, span, sourceFace,
                    parentFace * 2 + chart.FacetIndex, start, end, firstUv, lastUv, bound,
                    new PolylineCurve(polyline)));
                return true;
            }

            var middle = Midpoint(start, end);
            if (middle == start || middle == end || !double.IsFinite(middle))
            {
                failure = mustSubdivide
                    ? "original source direction cannot be certified by bounded native subdivision"
                    : "source interval cannot be subdivided further";
                return false;
            }

            if (!TryRefine(sourceCurve, chart, mode, start, middle, tolerance, depth + 1, ref childCount,
                    constraint, step, span, sourceFace, parentFace, sharedEvents, output, out failure))
            {
                return false;
            }

            return TryRefine(sourceCurve, chart, mode, middle, end, tolerance, depth + 1, ref childCount,
                constraint, step, span, sourceFace, parentFace, sharedEvents, output, out failure);
        }
        catch (Exception error)
        {
            failure = "source certificate native exception: " + error.GetType().Name;
            return false;
        }
        finally
        {
            nurbs?.Dispose();
            trimmed?.Dispose();
        }
    }

    private static double Midpoint(double start, double end) => start + (end - start) * 0.5;

    private static string Location(RegionDefinitionMode mode, int constraint, int step, int span, string hit) =>
        "mode=" + mode + ",constraint=" + constraint + ",step/loop=" + step + "/" + span + ",hit=" + hit;

    private static void DisposeIntervals(List<CertifiedInterval> intervals)
    {
        foreach (var interval in intervals)
        {
            interval.Polyline.Dispose();
        }
    }

    private sealed class SharedSourceEvent
    {
        private readonly Dictionary<int, Point2d> _sourceUvs = new();
        private readonly Dictionary<int, FaceChart> _sourceCharts = new();

        internal SharedSourceEvent(int step, int span, double parameter, Point3d world)
        {
            Step = step;
            Span = span;
            Parameter = parameter;
            World = world;
        }

        internal int Step { get; }
        internal int Span { get; }
        internal double Parameter { get; }
        internal Point3d World { get; private set; }
        internal IReadOnlyDictionary<int, Point2d> SourceUvs => _sourceUvs;
        internal IReadOnlyDictionary<int, FaceChart> SourceCharts => _sourceCharts;

        internal bool TryAdd(int sourceFace, Point3d world, Point2d sourceUv, FaceChart chart, double tolerance)
        {
            if (sourceFace < 0 || !double.IsFinite(Parameter) || !World.IsValid || !world.IsValid ||
                !sourceUv.IsValid || !chart.IsValid || !double.IsFinite(tolerance) || tolerance <= 0.0 ||
                World.DistanceTo(world) > tolerance ||
                !chart.TrySourceUvAtWorld(sourceUv, World, 0.0, world, 0.0, tolerance, out _))
            {
                return false;
            }

            if (_sourceUvs.TryGetValue(sourceFace, out var priorUv))
            {
                return _sourceCharts.TryGetValue(sourceFace, out var priorChart) &&
                    priorChart.TrySourceUvAtWorld(priorUv, World, 0.0, world, 0.0, tolerance, out _) &&
                    chart.TrySourceUvAtWorld(sourceUv, World, 0.0, world, 0.0, tolerance, out _);
            }

            _sourceUvs.Add(sourceFace, sourceUv);
            _sourceCharts.Add(sourceFace, chart);
            return true;
        }

        internal bool TryGet(int sourceFace, out Point2d sourceUv) =>
            _sourceUvs.TryGetValue(sourceFace, out sourceUv);

        internal bool TryGetChart(int sourceFace, out FaceChart chart) =>
            _sourceCharts.TryGetValue(sourceFace, out chart);
    }

    internal readonly struct CertifiedInterval
    {
        internal CertifiedInterval(int constraint, RegionDefinitionMode mode, int step, int span,
            int sourceFace, int parentFacet,
            double start, double end, Point2d sourceUvStart, Point2d sourceUvEnd,
            double worldBound, PolylineCurve polyline)
        {
            Constraint = constraint;
            Mode = mode;
            Step = step;
            Span = span;
            SourceFace = sourceFace;
            ParentFacet = parentFacet;
            Start = start;
            End = end;
            SourceUvStart = sourceUvStart;
            SourceUvEnd = sourceUvEnd;
            WorldBound = worldBound;
            Polyline = polyline;
        }

        internal int Constraint { get; }
        internal RegionDefinitionMode Mode { get; }
        internal int Step { get; }
        internal int Span { get; }
        internal int SourceFace { get; }
        internal int ParentFacet { get; }
        internal double Start { get; }
        internal double End { get; }
        internal Point2d SourceUvStart { get; }
        internal Point2d SourceUvEnd { get; }
        internal double WorldBound { get; }
        internal PolylineCurve Polyline { get; }
    }

    private readonly struct FaceChart
    {
        private readonly Point2d _u0, _u1, _u2;
        private readonly Point3d _p0, _p1, _p2;
        private readonly double _determinant;
        private readonly int _sourceFace;
        private readonly bool _quad;
        private readonly Point2d _diagUvA, _diagUvB;
        private readonly Point3d _diagWorldA, _diagWorldB;
        private readonly Point2d _otherU0, _otherU1, _otherU2;
        private readonly Point3d _otherP0, _otherP1, _otherP2;
        private readonly int _facet;
        // DL-7: whether this chart's stored World points come from a float32 Mesh (true) or a
        // double-precision Mesh (false). Exact-double charts pass 0.0 storage and keep binary64 behavior.
        private readonly bool _useMeshStorageBound;

        internal FaceChart(Mesh mesh, BrepSourceEvaluationMap map,
            int a, int b, int c, int sourceFace, int facet = 0, bool quad = false,
            int diagA = -1, int diagB = -1, int otherA = -1, int otherB = -1, int otherC = -1)
        {
            _u0 = map.SurfaceParameterByMeshVertex[a];
            _u1 = map.SurfaceParameterByMeshVertex[b];
            _u2 = map.SurfaceParameterByMeshVertex[c];
            _p0 = mesh.Vertices.Point3dAt(a);
            _p1 = mesh.Vertices.Point3dAt(b);
            _p2 = mesh.Vertices.Point3dAt(c);
            _determinant = (_u1.X - _u0.X) * (_u2.Y - _u0.Y) -
                           (_u2.X - _u0.X) * (_u1.Y - _u0.Y);
            _sourceFace = sourceFace;
            _facet = facet;
            _quad = quad;
            if (quad && otherA >= 0 && otherB >= 0 && otherC >= 0)
            {
                _otherU0 = map.SurfaceParameterByMeshVertex[otherA];
                _otherU1 = map.SurfaceParameterByMeshVertex[otherB];
                _otherU2 = map.SurfaceParameterByMeshVertex[otherC];
                _otherP0 = mesh.Vertices.Point3dAt(otherA);
                _otherP1 = mesh.Vertices.Point3dAt(otherB);
                _otherP2 = mesh.Vertices.Point3dAt(otherC);
            }
            else
            {
                _otherU0 = _otherU1 = _otherU2 = default;
                _otherP0 = _otherP1 = _otherP2 = default;
            }
            if (quad && diagA >= 0 && diagB >= 0)
            {
                _diagUvA = map.SurfaceParameterByMeshVertex[diagA];
                _diagUvB = map.SurfaceParameterByMeshVertex[diagB];
                _diagWorldA = mesh.Vertices.Point3dAt(diagA);
                _diagWorldB = mesh.Vertices.Point3dAt(diagB);
            }
            else
            {
                _diagUvA = _diagUvB = default;
                _diagWorldA = _diagWorldB = default;
            }

            _useMeshStorageBound = !mesh.Vertices.UseDoublePrecisionVertices;
        }

        internal bool IsQuad => _quad;
        internal int FacetIndex => _facet;
        internal int SourceFace => _sourceFace;
        internal FaceChart OtherFacet => new FaceChart(
            _otherP0, _otherP1, _otherP2, _otherU0, _otherU1, _otherU2,
            _p0, _p1, _p2, _u0, _u1, _u2, _sourceFace, 1 - _facet,
            _quad, _diagUvA, _diagUvB, _diagWorldA, _diagWorldB, _useMeshStorageBound);
        internal bool IsValid => _sourceFace >= 0 && double.IsFinite(_determinant) &&
            Math.Abs(_determinant) > 64.0 * ConformEnvelopeUnitRoundoff *
                (Math.Abs((_u1.X - _u0.X) * (_u2.Y - _u0.Y)) +
                 Math.Abs((_u2.X - _u0.X) * (_u1.Y - _u0.Y)));
        internal Point2d QuadDiagonalStartUv => _diagUvA;
        internal Point2d QuadDiagonalEndUv => _diagUvB;
        internal Point3d QuadDiagonalStartWorld => _diagWorldA;
        internal Point3d QuadDiagonalEndWorld => _diagWorldB;

        internal FaceChart(Point3d p0, Point3d p1, Point3d p2,
            Point2d u0, Point2d u1, Point2d u2,
            Point3d otherP0, Point3d otherP1, Point3d otherP2,
            Point2d otherU0, Point2d otherU1, Point2d otherU2, int sourceFace, int facet,
            bool quad, Point2d diagUvA, Point2d diagUvB, Point3d diagWorldA, Point3d diagWorldB)
            : this(p0, p1, p2, u0, u1, u2, otherP0, otherP1, otherP2, otherU0, otherU1, otherU2,
                sourceFace, facet, quad, diagUvA, diagUvB, diagWorldA, diagWorldB, false)
        {
        }

        private FaceChart(Point3d p0, Point3d p1, Point3d p2,
            Point2d u0, Point2d u1, Point2d u2,
            Point3d otherP0, Point3d otherP1, Point3d otherP2,
            Point2d otherU0, Point2d otherU1, Point2d otherU2, int sourceFace, int facet,
            bool quad, Point2d diagUvA, Point2d diagUvB, Point3d diagWorldA, Point3d diagWorldB,
            bool useMeshStorageBound)
        {
            _p0 = p0;
            _p1 = p1;
            _p2 = p2;
            _u0 = u0;
            _u1 = u1;
            _u2 = u2;
            _determinant = (_u1.X - _u0.X) * (_u2.Y - _u0.Y) -
                           (_u2.X - _u0.X) * (_u1.Y - _u0.Y);
            _sourceFace = sourceFace;
            _facet = facet;
            _quad = quad;
            _otherP0 = otherP0;
            _otherP1 = otherP1;
            _otherP2 = otherP2;
            _otherU0 = otherU0;
            _otherU1 = otherU1;
            _otherU2 = otherU2;
            _diagUvA = diagUvA;
            _diagUvB = diagUvB;
            _diagWorldA = diagWorldA;
            _diagWorldB = diagWorldB;
            _useMeshStorageBound = useMeshStorageBound;
        }

        internal bool Contains(Point2d uv) => TryBarycentric(uv, out var l0, out var l1, out var l2) &&
            InFacet(l0, l1, l2);

        // DL-8..DL-12 (design §2.4.2 dimensionless lambda/oriented-cross row): the lambda-space storage
        // uncertainty G·δ_storage of one stored World point through this chart. λ ≈ distance/worldEdge,
        // so ∂λ/∂World ≈ 1/worldEdge and G·δ_storage = float32 half-ULP(point)/worldEdge.
        internal double BarycentricStorageBound(Point3d point)
        {
            if (!_useMeshStorageBound)
            {
                return 0.0;
            }

            var worldEdge = Math.Max((_p1 - _p0).Length, (_p2 - _p0).Length);
            if (!(worldEdge > 0.0) || !double.IsFinite(worldEdge))
            {
                return double.NaN;
            }

            var storage = FloatStorageHalfUlp(point);
            var result = storage / worldEdge;
            return double.IsFinite(result) ? result : double.NaN;
        }

        // DL-14/DL-15 (design §2.4.2 dimensionless lambda/oriented-cross row): the chart's lambda-space
        // storage envelope, the float32 half-ULP of the stored World corners propagated through the
        // chart's own UV/World metric. Zero for an exactly double-precision chart.
        private double ChartStorageLambda()
        {
            if (!_useMeshStorageBound)
            {
                return 0.0;
            }

            var storage = Math.Max(FloatStorageHalfUlp(_p0),
                Math.Max(FloatStorageHalfUlp(_p1), FloatStorageHalfUlp(_p2)));
            var world1 = (_p1 - _p0).Length;
            var world2 = (_p2 - _p0).Length;
            var uv1 = (_u1 - _u0).Length;
            var uv2 = (_u2 - _u0).Length;
            if (!(world1 > 0.0) || !(world2 > 0.0) || !double.IsFinite(world1) ||
                !double.IsFinite(world2) || !double.IsFinite(uv1) || !double.IsFinite(uv2))
            {
                return double.NaN;
            }

            var gradient = Math.Max(uv1 / world1, uv2 / world2);
            var result = gradient * storage;
            return double.IsFinite(result) ? result : double.NaN;
        }

        internal bool TryLift(Point2d uv, out Point3d point)
        {
            point = default;
            if (!IsValid || !uv.IsValid ||
                !TryBarycentric(uv, out var l0, out var l1, out var l2) || !InFacet(l0, l1, l2))
            {
                return false;
            }

            var edge1 = _p1 - _p0;
            var edge2 = _p2 - _p0;
            point = _p0 + l1 * edge1 + l2 * edge2;
            return point.IsValid;
        }

        internal bool TryLiftParentFacetBarycentric(Point2d barycentric, out Point3d point)
        {
            point = default;
            if (!IsValid || !barycentric.IsValid)
            {
                return false;
            }

            var lambda1 = barycentric.X;
            var lambda2 = barycentric.Y;
            var lambda0 = 1.0 - lambda1 - lambda2;
            var scale = Math.Abs(lambda0) + Math.Abs(lambda1) + Math.Abs(lambda2);
            // DL-14 (design §2.4.2 dimensionless lambda row): composite envelope replaces the raw
            // 0.0 / 1.0 bounds; a genuinely outside lambda beyond the envelope still fails closed.
            var envelope = CompositeDimensionlessEnvelope(scale, 1.0, ChartStorageLambda());
            if (!double.IsFinite(lambda0) || !double.IsFinite(lambda1) || !double.IsFinite(lambda2) ||
                !double.IsFinite(envelope) ||
                lambda0 < -envelope || lambda1 < -envelope || lambda2 < -envelope ||
                lambda0 > 1.0 + envelope || lambda1 > 1.0 + envelope || lambda2 > 1.0 + envelope)
            {
                return false;
            }

            point = _p0 + lambda1 * (_p1 - _p0) + lambda2 * (_p2 - _p0);
            return point.IsValid;
        }

        internal bool TrySourceUvAtWorld(Point2d sourceUv, Point3d certifiedWorld,
            double worldBound, Point3d actualWorld, double nativeDelta, double tolerance,
            out double combinedBound)
        {
            combinedBound = double.NaN;
            if (!IsValid || !sourceUv.IsValid || !certifiedWorld.IsValid || !actualWorld.IsValid ||
                !double.IsFinite(worldBound) || worldBound < 0.0 ||
                !double.IsFinite(nativeDelta) || nativeDelta < 0.0 ||
                !double.IsFinite(tolerance) || tolerance <= 0.0 ||
                !TryLift(sourceUv, out var sourceWorld))
            {
                return false;
            }

            var sourceToCertified = sourceWorld.DistanceTo(certifiedWorld);
            var actualToCertified = actualWorld.DistanceTo(certifiedWorld);
            var sourceToActual = sourceWorld.DistanceTo(actualWorld);
            var maximumDeviation = Math.Max(nativeDelta,
                Math.Max(sourceToCertified, Math.Max(actualToCertified, sourceToActual)));
            combinedBound = worldBound + maximumDeviation;
            return double.IsFinite(sourceToCertified) && double.IsFinite(actualToCertified) &&
                double.IsFinite(sourceToActual) && double.IsFinite(maximumDeviation) &&
                double.IsFinite(combinedBound) && combinedBound <= tolerance;
        }

        internal bool TryValidateWorldUvEmbedding(Point2d sourceUv, Point3d actualWorld,
            bool useMeshStorageBound,
            out Point2d worldBarycentric, out double barycentricError,
            out double worldResidual, out double numericBound)
        {
            const double unitRoundoff = 1.1102230246251565e-16;
            worldBarycentric = default;
            barycentricError = worldResidual = numericBound = double.NaN;
            if (!IsValid || !sourceUv.IsValid || !actualWorld.IsValid ||
                !TryDifference(_u1.X, _u0.X, out var u10, out var u10Error) ||
                !TryDifference(_u1.Y, _u0.Y, out var u11, out var u11Error) ||
                !TryDifference(_u2.X, _u0.X, out var u20, out var u20Error) ||
                !TryDifference(_u2.Y, _u0.Y, out var u21, out var u21Error) ||
                !TryDifference(sourceUv.X, _u0.X, out var u30, out var u30Error) ||
                !TryDifference(sourceUv.Y, _u0.Y, out var u31, out var u31Error) ||
                !TryDeterminant(u10, u10Error, u11, u11Error, u20, u20Error, u21, u21Error,
                    out var determinant, out var determinantError) ||
                !TryDeterminant(u30, u30Error, u31, u31Error, u20, u20Error, u21, u21Error,
                    out var numerator1, out var numerator1Error) ||
                !TryDeterminant(u10, u10Error, u11, u11Error, u30, u30Error, u31, u31Error,
                    out var numerator2, out var numerator2Error) ||
                !TryRatioWithError(numerator1, numerator1Error, determinant, determinantError,
                    out var lambda1, out var lambda1Error) ||
                !TryRatioWithError(numerator2, numerator2Error, determinant, determinantError,
                    out var lambda2, out var lambda2Error))
            {
                return false;
            }

            var denominatorLower = Math.Abs(determinant) - determinantError;
            if (!double.IsFinite(denominatorLower) || denominatorLower <= 0.0)
            {
                return false;
            }

            // The frozen source UV and the immutable facet-chart UV corners are binary64 source-space
            // evaluations: the W7 formation that forms the SourceUV (TryPoint -> curve.PointAt(t)) and the
            // decoded native surface parameters are carried at binary64 precision. Their certified
            // source-space interval is the relative binary64 bounded-evaluation bound gamma8 * |coordinate|
            // -- the same certified arithmetic that forms the SourceUV -- folded through the exact facet
            // inverse (d lambda / d uv). This makes the containment below an outward-bounded source-UV
            // decision: no fixed absolute epsilon, and no World tolerance substituted for the source-UV
            // ancestry.
            const double sourceEvaluationGamma = 8.0 * unitRoundoff / (1.0 - 8.0 * unitRoundoff);
            var uvBoundX = RoundUp(sourceEvaluationGamma * (Math.Abs(sourceUv.X) + Math.Abs(_u0.X) +
                Math.Abs(_u1.X) + Math.Abs(_u2.X)));
            var uvBoundY = RoundUp(sourceEvaluationGamma * (Math.Abs(sourceUv.Y) + Math.Abs(_u0.Y) +
                Math.Abs(_u1.Y) + Math.Abs(_u2.Y)));
            var gradient1X = Math.Abs(_u2.Y - _u0.Y) / denominatorLower;
            var gradient1Y = Math.Abs(_u2.X - _u0.X) / denominatorLower;
            var gradient2X = Math.Abs(_u1.Y - _u0.Y) / denominatorLower;
            var gradient2Y = Math.Abs(_u1.X - _u0.X) / denominatorLower;
            if (!double.IsFinite(uvBoundX) || !double.IsFinite(uvBoundY) ||
                !double.IsFinite(gradient1X) || !double.IsFinite(gradient1Y) ||
                !double.IsFinite(gradient2X) || !double.IsFinite(gradient2Y))
            {
                return false;
            }

            lambda1Error = RoundUp(lambda1Error + gradient1X * uvBoundX + gradient1Y * uvBoundY);
            lambda2Error = RoundUp(lambda2Error + gradient2X * uvBoundX + gradient2Y * uvBoundY);
            var lambda0 = 1.0 - lambda1 - lambda2;
            var lambda0Error = RoundUp(lambda1Error + lambda2Error + unitRoundoff *
                (1.0 + Math.Abs(lambda1) + Math.Abs(lambda2)));
            if (!double.IsFinite(lambda0) || !double.IsFinite(lambda0Error))
            {
                return false;
            }

            // Outward-bounded source-UV containment on the certified interval: the child's actual source UV
            // is contained in the chart only when the certified source-UV barycentric interval intersects
            // [0, 1]. A legal certified on-diagonal boundary event whose source UV rounds a hair outside one
            // facet is admitted exactly when this certified interval includes the boundary; a source UV
            // strictly outside beyond the certified source-space interval is still rejected here, before the
            // World storage envelope can mask it.
            if (lambda0 + lambda0Error < 0.0 || lambda1 + lambda1Error < 0.0 ||
                lambda2 + lambda2Error < 0.0 || lambda0 - lambda0Error > 1.0 ||
                lambda1 - lambda1Error > 1.0 || lambda2 - lambda2Error > 1.0)
            {
                return false;
            }

            var edge1 = _p1 - _p0;
            var edge2 = _p2 - _p0;
            var sourceWorld = _p0 + lambda1 * edge1 + lambda2 * edge2;
            var edge1Length = edge1.Length;
            var edge2Length = edge2.Length;
            var storageRoundoffX = FloatMeshCoordinateRoundingBound(actualWorld.X);
            var storageRoundoffY = FloatMeshCoordinateRoundingBound(actualWorld.Y);
            var storageRoundoffZ = FloatMeshCoordinateRoundingBound(actualWorld.Z);
            var meshStorageBound = Math.Sqrt(storageRoundoffX * storageRoundoffX +
                storageRoundoffY * storageRoundoffY + storageRoundoffZ * storageRoundoffZ);
            // The physical mesh vertex may be float32-stored. Feed its coordinate half-ULP into the
            // existing determinant/ratio error arithmetic as an input uncertainty on (point - A) so the
            // certified outward barycentric intervals absorb the real storage error. Double-precision
            // callers pass false and keep pure binary64 behavior.
            var pointStorageBound = useMeshStorageBound && double.IsFinite(meshStorageBound)
                ? meshStorageBound
                : 0.0;
            if (!TryStableFacetCoordinates(_p0, _p1, _p2, actualWorld, double.MaxValue, pointStorageBound,
                    out var actualLambda0, out var actualLambda1, out var actualLambda2,
                    out var actualError0, out var actualError1, out var actualError2,
                    out _, out var actualReconstructionError, out var actualWithinFacet) ||
                !actualWithinFacet)
            {
                return false;
            }

            var operationMagnitude = Math.Abs(_p0.X) + Math.Abs(_p0.Y) + Math.Abs(_p0.Z) +
                Math.Abs(lambda1) * edge1Length + Math.Abs(lambda2) * edge2Length;
            barycentricError = Math.Max(actualError0, Math.Max(actualError1, actualError2));
            worldBarycentric = new Point2d(actualLambda1, actualLambda2);
            worldResidual = sourceWorld.DistanceTo(actualWorld);
            numericBound = RoundUp(lambda1Error * edge1Length + lambda2Error * edge2Length +
                actualReconstructionError + 16.0 * unitRoundoff * operationMagnitude + meshStorageBound);
            return worldBarycentric.IsValid && double.IsFinite(edge1Length) &&
                double.IsFinite(edge2Length) && double.IsFinite(operationMagnitude) &&
                double.IsFinite(barycentricError) && double.IsFinite(worldResidual) &&
                double.IsFinite(storageRoundoffX) && double.IsFinite(storageRoundoffY) &&
                double.IsFinite(storageRoundoffZ) && double.IsFinite(meshStorageBound) &&
                double.IsFinite(numericBound) && worldResidual <= numericBound;
        }

        private static double FloatMeshCoordinateRoundingBound(double coordinate)
        {
            return LocalBoundaryConform.FloatMeshCoordinateRoundingBound(coordinate);
        }

        internal bool TryValidateUvBirth(Point2d expectedUv, Point2d givenUv,
            Point3d certifiedWorld, double worldBound, Point3d actualWorld,
            double nativeDelta, double tolerance, out double combinedBound,
            out double maximumDeviation)
        {
            combinedBound = double.NaN;
            maximumDeviation = double.NaN;
            if (!IsValid || !expectedUv.IsValid || !givenUv.IsValid ||
                !certifiedWorld.IsValid || !actualWorld.IsValid ||
                !double.IsFinite(worldBound) || worldBound < 0.0 ||
                !double.IsFinite(nativeDelta) || nativeDelta < 0.0 ||
                !double.IsFinite(tolerance) || tolerance <= 0.0 ||
                !TryLift(expectedUv, out var expectedWorld) || !TryLift(givenUv, out var givenWorld))
            {
                return false;
            }

            var expectedToCertified = expectedWorld.DistanceTo(certifiedWorld);
            var actualToCertified = actualWorld.DistanceTo(certifiedWorld);
            var givenToCertified = givenWorld.DistanceTo(certifiedWorld);
            var givenToActual = givenWorld.DistanceTo(actualWorld);
            var givenToExpected = givenWorld.DistanceTo(expectedWorld);
            maximumDeviation = Math.Max(nativeDelta, Math.Max(expectedToCertified,
                Math.Max(actualToCertified, Math.Max(givenToCertified,
                    Math.Max(givenToActual, givenToExpected)))));
            combinedBound = worldBound + maximumDeviation;
            return double.IsFinite(expectedToCertified) && double.IsFinite(actualToCertified) &&
                double.IsFinite(givenToCertified) && double.IsFinite(givenToActual) &&
                double.IsFinite(givenToExpected) && double.IsFinite(maximumDeviation) &&
                double.IsFinite(combinedBound) && combinedBound <= tolerance;
        }

        // Retained only as the F10 OLD-RED diagnostic; production birth decisions use forward World checks.
        internal bool SourceUvMatches(Point2d expectedUv, Point2d givenUv)
        {
            const double unitRoundoff = 1.1102230246251565e-16;
            var gamma8 = 8.0 * unitRoundoff / (1.0 - 8.0 * unitRoundoff);
            if (!IsValid || !expectedUv.IsValid || !givenUv.IsValid ||
                !TryBarycentric(expectedUv, out var lambda0, out var lambda1, out var lambda2))
            {
                return false;
            }

            var expectedU = lambda0 * _u0.X + lambda1 * _u1.X + lambda2 * _u2.X;
            var expectedV = lambda0 * _u0.Y + lambda1 * _u1.Y + lambda2 * _u2.Y;
            var uError = 2.0 * gamma8 * (Math.Abs(lambda0 * _u0.X) +
                Math.Abs(lambda1 * _u1.X) + Math.Abs(lambda2 * _u2.X) + Math.Abs(givenUv.X));
            var vError = 2.0 * gamma8 * (Math.Abs(lambda0 * _u0.Y) +
                Math.Abs(lambda1 * _u1.Y) + Math.Abs(lambda2 * _u2.Y) + Math.Abs(givenUv.Y));
            return double.IsFinite(expectedU) && double.IsFinite(expectedV) &&
                double.IsFinite(uError) && double.IsFinite(vError) &&
                Math.Abs(givenUv.X - expectedU) <= uError &&
                Math.Abs(givenUv.Y - expectedV) <= vError;
        }

        internal bool TrySourceUvFromWorld(Point3d point, double tolerance, out Point2d uv)
        {
            uv = default;
            if (!IsValid || !TryBarycentricWorld(point, tolerance,
                    out _, out var lambda0, out var lambda1, out var lambda2))
            {
                return false;
            }

            uv = new Point2d(_u0.X + lambda1 * (_u1.X - _u0.X) + lambda2 * (_u2.X - _u0.X),
                _u0.Y + lambda1 * (_u1.Y - _u0.Y) + lambda2 * (_u2.Y - _u0.Y));
            return uv.IsValid;
        }

        internal bool TryBarycentricWorld(Point3d point, double tolerance, out Point2d barycentric,
            out double lambda0, out double lambda1, out double lambda2)
        {
            barycentric = default;
            if (!TryBarycentric3d(_p0, _p1, _p2, point, tolerance,
                    _useMeshStorageBound ? FloatStorageHalfUlp(point) : 0.0,
                    out lambda0, out lambda1, out lambda2, out _, out _, out _, out _))
            {
                return false;
            }

            barycentric = new Point2d(lambda1, lambda2);
            return barycentric.IsValid;
        }

        internal bool TryBarycentricWorldWithinTolerance(Point3d point, double tolerance,
            out Point2d barycentric, out double lambda0, out double lambda1, out double lambda2)
        {
            barycentric = default;
            lambda0 = lambda1 = lambda2 = 0.0;
            var storageBound = _useMeshStorageBound ? FloatStorageHalfUlp(point) : 0.0;
            if (!IsValid || !TryBarycentric3dCoordinates(_p0, _p1, _p2, point, tolerance, storageBound,
                    out lambda0, out lambda1, out lambda2, out _) ||
                !PointLiesOnSnapshotTriangle(point, _p0, _p1, _p2, tolerance, storageBound))
            {
                return false;
            }

            barycentric = new Point2d(lambda1, lambda2);
            return barycentric.IsValid;
        }

        private bool TryBarycentric(Point2d uv, out double l0, out double l1, out double l2)
        {
            l0 = l1 = l2 = 0.0;
            if (!IsValid || !uv.IsValid)
            {
                return false;
            }

            l1 = ((uv.X - _u0.X) * (_u2.Y - _u0.Y) -
                  (uv.Y - _u0.Y) * (_u2.X - _u0.X)) / _determinant;
            l2 = ((_u1.X - _u0.X) * (uv.Y - _u0.Y) -
                  (_u1.Y - _u0.Y) * (uv.X - _u0.X)) / _determinant;
            l0 = 1.0 - l1 - l2;
            return double.IsFinite(l0) && double.IsFinite(l1) && double.IsFinite(l2);
        }

        private bool InFacet(double l0, double l1, double l2)
        {
            var scale = Math.Abs(l0) + Math.Abs(l1) + Math.Abs(l2);
            // DL-15 (design §2.4.2 dimensionless lambda row): the fixed 1e-12 is removed; containment
            // uses the composite envelope E = c·u·scale + G·δ_storage of this chart.
            var envelope = CompositeDimensionlessEnvelope(scale, 1.0, ChartStorageLambda());
            return double.IsFinite(envelope) &&
                l0 >= -envelope && l1 >= -envelope && l2 >= -envelope &&
                l0 <= 1.0 + envelope && l1 <= 1.0 + envelope && l2 <= 1.0 + envelope;
        }
    }
}

// ------------------------------------------------------------------ IP07-W4/W6 Cut exact rim + sidewall

/// <summary>
/// One IP07-W4 rim endpoint anchor. <see cref="FaceSlot"/> + <see cref="CornerOrdinal"/> address the
/// original surface face corner; that face-slot/corner address, never a mapping-dependent actual vertex
/// index, is the W4 to W6 reference across a later native IP-03 Mapping seam unweld. <see cref="World"/>
/// is the certified W4 world location. Solve-local only: no persistent rim identity.
/// </summary>
internal readonly struct CutRimAnchor
{
    internal CutRimAnchor(int faceSlot, int cornerOrdinal, Point3d world, int rimVertexIndex)
    {
        FaceSlot = faceSlot;
        CornerOrdinal = cornerOrdinal;
        World = world;
        RimVertexIndex = rimVertexIndex;
    }

    internal int FaceSlot { get; }

    internal int CornerOrdinal { get; }

    internal Point3d World { get; }

    internal int RimVertexIndex { get; }
}

/// <summary>
/// One IP07-W4 directed selected-left interface segment and its exact inside/outside rim endpoint anchors.
/// The outside anchor keeps base geometry; the inside anchor receives the IP-04 displacement.
/// </summary>
internal readonly struct CutRimSegment
{
    internal CutRimSegment(
        int faceComponentIndex,
        int selectedFaceSlot,
        int outsideFaceSlot,
        int fromTopologyVertexIndex,
        int toTopologyVertexIndex,
        CutRimAnchor selectedFrom,
        CutRimAnchor selectedTo,
        CutRimAnchor outsideFrom,
        CutRimAnchor outsideTo)
    {
        FaceComponentIndex = faceComponentIndex;
        SelectedFaceSlot = selectedFaceSlot;
        OutsideFaceSlot = outsideFaceSlot;
        FromTopologyVertexIndex = fromTopologyVertexIndex;
        ToTopologyVertexIndex = toTopologyVertexIndex;
        SelectedFrom = selectedFrom;
        SelectedTo = selectedTo;
        OutsideFrom = outsideFrom;
        OutsideTo = outsideTo;
    }

    internal int FaceComponentIndex { get; }

    internal int SelectedFaceSlot { get; }

    internal int OutsideFaceSlot { get; }

    internal int FromTopologyVertexIndex { get; }

    internal int ToTopologyVertexIndex { get; }

    internal CutRimAnchor SelectedFrom { get; }

    internal CutRimAnchor SelectedTo { get; }

    internal CutRimAnchor OutsideFrom { get; }

    internal CutRimAnchor OutsideTo { get; }
}

/// <summary>One W4 interface component: its ordered segments and, for an open chain, its two terminals.</summary>
internal readonly struct CutRimComponent
{
    internal CutRimComponent(
        int componentIndex,
        bool isClosed,
        int[] segmentOrdinals,
        int[] openTerminalTopologyVertexIndices)
    {
        ComponentIndex = componentIndex;
        IsClosed = isClosed;
        SegmentOrdinals = segmentOrdinals;
        OpenTerminalTopologyVertexIndices = openTerminalTopologyVertexIndices;
    }

    internal int ComponentIndex { get; }

    internal bool IsClosed { get; }

    internal int[] SegmentOrdinals { get; }

    internal int[] OpenTerminalTopologyVertexIndices { get; }
}

/// <summary>
/// The IP07-W4 operation-local result: the split rim face-slot roles and the exact per-component paired
/// rim segment anchors. It is rebuilt on every solve and dies with it.
/// </summary>
internal sealed class CutRimFacts
{
    internal CutRimFacts(
        int faceCount,
        bool[] insideFaceSlot,
        CutRimSegment[] segments,
        CutRimComponent[] components,
        int rimVertexCount)
    {
        FaceCount = faceCount;
        InsideFaceSlot = insideFaceSlot;
        Segments = segments;
        Components = components;
        RimVertexCount = rimVertexCount;
    }

    internal int FaceCount { get; }

    internal int RimVertexCount { get; }

    internal bool[] InsideFaceSlot { get; }

    internal CutRimSegment[] Segments { get; }

    internal CutRimComponent[] Components { get; }
}

/// <summary>
/// IP07-W4 exact Cut rim construction. For each W3 interface component it duplicates only the actual
/// surface vertices that are shared by selected and outside incident faces, keeps the original index for
/// the outside sheet and rewires every selected incident face corner to the new inside copy. Closed cycles
/// and open-source chains are allowed; cross-component pairing, unmatched open endpoints and any
/// non-preserved surface face geometry fail the whole operation. W4 never builds a sidewall and never
/// re-resolves the Region.
/// </summary>
internal static class LocalCutRim
{
    internal static bool TryPrepare(
        Mesh mesh,
        LocalInterfaceExtraction extraction,
        out Mesh? rimMesh,
        out CutRimFacts? facts,
        out string failure)
    {
        rimMesh = null;
        facts = null;
        failure = string.Empty;

        if (mesh is null || mesh.Faces.Count == 0 || !mesh.IsValid)
        {
            failure = "W4-mesh-invalid";
            return false;
        }

        if (extraction.InterfaceEdgeCount <= 0 || extraction.Chains is null || extraction.Chains.Length == 0)
        {
            failure = "W4-no-interface";
            return false;
        }

        var membership = extraction.FreshRegion.FaceMembership;
        var faceCount = mesh.Faces.Count;
        if (membership is null || membership.Count != faceCount)
        {
            failure = "W4-membership-count";
            return false;
        }

        var insideFace = new bool[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            if (membership[face] != RegionMembership.Inside && membership[face] != RegionMembership.Outside)
            {
                failure = "W4-membership-not-hard:" + face;
                return false;
            }

            insideFace[face] = membership[face] == RegionMembership.Inside;
        }

        if (!TryValidateDeclaredComponents(mesh, extraction, out failure))
        {
            return false;
        }

        var declaredComponent = new int[faceCount];
        for (var component = 0; component < extraction.Components.Length; component++)
        {
            var componentFaces = extraction.Components[component].FaceIndices;
            if (componentFaces is null)
            {
                failure = "W4-component-faces";
                return false;
            }

            for (var index = 0; index < componentFaces.Length; index++)
            {
                declaredComponent[componentFaces[index]] = component;
            }
        }

        foreach (var chain in extraction.Chains)
        {
            if (chain.FaceComponentIndex < 0 || chain.FaceComponentIndex >= extraction.Components.Length)
            {
                failure = "W4-chain-component";
                return false;
            }

            foreach (var edge in chain.Edges)
            {
                if (edge.SelectedFaceIndex < 0 || edge.SelectedFaceIndex >= faceCount ||
                    edge.OutsideFaceIndex < 0 || edge.OutsideFaceIndex >= faceCount ||
                    declaredComponent[edge.SelectedFaceIndex] != chain.FaceComponentIndex ||
                    declaredComponent[edge.OutsideFaceIndex] != chain.FaceComponentIndex)
                {
                    failure = "W4-cross-component-pairing";
                    return false;
                }
            }
        }


        var vertexCount = mesh.Vertices.Count;
        var usedInside = new bool[vertexCount];
        var usedOutside = new bool[vertexCount];
        for (var face = 0; face < faceCount; face++)
        {
            var corners = FaceCorners(mesh.Faces[face]);
            for (var corner = 0; corner < corners.Length; corner++)
            {
                var vertex = corners[corner];
                if (vertex < 0 || vertex >= vertexCount)
                {
                    failure = "W4-face-corner-range";
                    return false;
                }

                if (insideFace[face])
                {
                    usedInside[vertex] = true;
                }
                else
                {
                    usedOutside[vertex] = true;
                }
            }
        }

        var rim = mesh.DuplicateMesh();
        if (rim is null)
        {
            failure = "W4-duplicate-failed";
            return false;
        }

        var hasUv = mesh.TextureCoordinates.Count == vertexCount;
        var hasColors = mesh.VertexColors.Count == vertexCount;
        var hasNormals = mesh.Normals.Count == vertexCount;
        var insideCopy = new Dictionary<int, int>();
        var completed = false;
        try
        {
            for (var vertex = 0; vertex < vertexCount; vertex++)
            {
                if (!usedInside[vertex] || !usedOutside[vertex])
                {
                    continue;
                }

                var point = mesh.Vertices.Point3dAt(vertex);
                var copy = rim.Vertices.Add(point.X, point.Y, point.Z);
                if (copy != rim.Vertices.Count - 1)
                {
                    failure = "W4-copy-index";
                    return false;
                }

                if (hasUv)
                {
                    rim.TextureCoordinates.Add(mesh.TextureCoordinates[vertex]);
                }

                if (hasColors)
                {
                    rim.VertexColors.Add(mesh.VertexColors[vertex]);
                }

                if (hasNormals)
                {
                    rim.Normals.Add(mesh.Normals[vertex]);
                }

                insideCopy[vertex] = copy;
            }

            for (var face = 0; face < faceCount; face++)
            {
                if (!insideFace[face])
                {
                    continue;
                }

                var original = mesh.Faces[face];
                var a = Substitute(insideCopy, original.A);
                var b = Substitute(insideCopy, original.B);
                var c = Substitute(insideCopy, original.C);
                if (original.IsQuad)
                {
                    var d = Substitute(insideCopy, original.D);
                    if ((a != original.A || b != original.B || c != original.C || d != original.D) &&
                        !rim.Faces.SetFace(face, new MeshFace(a, b, c, d)))
                    {
                        failure = "W4-setface:" + face;
                        return false;
                    }
                }
                else if ((a != original.A || b != original.B || c != original.C) &&
                         !rim.Faces.SetFace(face, new MeshFace(a, b, c)))
                {
                    failure = "W4-setface:" + face;
                    return false;
                }
            }

            for (var face = 0; face < faceCount; face++)
            {
                var before = mesh.Faces[face];
                var after = rim.Faces[face];
                var beforeCorners = FaceCorners(before);
                var afterCorners = FaceCorners(after);
                if (beforeCorners.Length != afterCorners.Length)
                {
                    failure = "W4-face-shape:" + face;
                    return false;
                }

                for (var corner = 0; corner < beforeCorners.Length; corner++)
                {
                    var pb = mesh.Vertices.Point3dAt(beforeCorners[corner]);
                    var pa = rim.Vertices.Point3dAt(afterCorners[corner]);
                    if (pb.X != pa.X || pb.Y != pa.Y || pb.Z != pa.Z)
                    {
                        failure = "W4-face-geometry:" + face;
                        return false;
                    }
                }
            }

            var segments = new List<CutRimSegment>();
            var components = new List<CutRimComponent>();
            foreach (var chain in extraction.Chains)
            {
                if (chain.FaceComponentIndex < 0 ||
                    chain.FaceComponentIndex >= extraction.Components.Length)
                {
                    failure = "W4-chain-component";
                    return false;
                }

                if (!TryValidateChainShape(chain, out failure))
                {
                    return false;
                }

                var ordinals = new List<int>();
                foreach (var edge in chain.Edges)
                {
                    if (!TryBuildSegment(mesh, rim, extraction, chain.FaceComponentIndex, edge,
                            out var segment, out failure))
                    {
                        return false;
                    }

                    segments.Add(segment);
                    ordinals.Add(segments.Count - 1);
                }

                components.Add(new CutRimComponent(chain.FaceComponentIndex, chain.IsClosed,
                    ordinals.ToArray(), chain.OpenTerminalTopologyVertexIndices ?? Array.Empty<int>()));
            }

            if (segments.Count != extraction.InterfaceEdgeCount)
            {
                failure = "W4-segment-count";
                return false;
            }

            rimMesh = rim;
            facts = new CutRimFacts(faceCount, insideFace, segments.ToArray(), components.ToArray(),
                rim.Vertices.Count);
            completed = true;
            return true;
        }
        finally
        {
            if (!completed)
            {
                rim.Dispose();
            }
        }
    }

    /// <summary>
    /// Build the dense solve-local IP-04 continuity partitions and per-partition weights over any mesh
    /// whose face slots still carry the W4 role labels (the W4 rim mesh before Mapping, or the post-Mapping
    /// mesh after the W4 face-slot/corner rebind). Every partition maps to exactly one current native
    /// topology location and one role; a co-located inside/outside mate splits one location into two
    /// partitions with weights 1/0. No coordinate-nearest merge.
    /// </summary>
    internal static bool TryBuildPartitions(
        Mesh mesh,
        CutRimFacts facts,
        out int[] partitions,
        out double[] weights,
        out string failure)
    {
        partitions = Array.Empty<int>();
        weights = Array.Empty<double>();
        failure = string.Empty;

        if (mesh is null || facts is null || mesh.Faces.Count != facts.FaceCount)
        {
            failure = "W6-partition-input";
            return false;
        }

        var vertexCount = mesh.Vertices.Count;
        var role = new sbyte[vertexCount];
        for (var vertex = 0; vertex < vertexCount; vertex++)
        {
            role[vertex] = -1;
        }

        for (var face = 0; face < facts.FaceCount; face++)
        {
            var expected = (sbyte)(facts.InsideFaceSlot[face] ? 1 : 0);
            var corners = FaceCorners(mesh.Faces[face]);
            for (var corner = 0; corner < corners.Length; corner++)
            {
                var vertex = corners[corner];
                if (vertex < 0 || vertex >= vertexCount)
                {
                    failure = "W6-corner-range";
                    return false;
                }

                if (role[vertex] == -1)
                {
                    role[vertex] = expected;
                }
                else if (role[vertex] != expected)
                {
                    failure = "W6-role-conflict:" + vertex;
                    return false;
                }
            }
        }

        for (var vertex = 0; vertex < vertexCount; vertex++)
        {
            if (role[vertex] == -1)
            {
                failure = "W6-orphan-vertex:" + vertex;
                return false;
            }
        }

        var groups = new Dictionary<(int Topology, int Role), int>();
        partitions = new int[vertexCount];
        var groupCount = 0;
        for (var vertex = 0; vertex < vertexCount; vertex++)
        {
            var topology = mesh.TopologyVertices.TopologyVertexIndex(vertex);
            if (topology < 0)
            {
                failure = "W6-topology-index:" + vertex;
                return false;
            }

            var key = (topology, role[vertex]);
            if (!groups.TryGetValue(key, out var group))
            {
                group = groupCount++;
                groups[key] = group;
            }

            partitions[vertex] = group;
        }

        weights = new double[groupCount];
        for (var vertex = 0; vertex < vertexCount; vertex++)
        {
            weights[partitions[vertex]] = role[vertex] == 1 ? 1.0 : 0.0;
        }

        return true;
    }

    internal static int[] FaceCorners(MeshFace face) =>
        face.IsQuad ? new[] { face.A, face.B, face.C, face.D } : new[] { face.A, face.B, face.C };

    private static bool TryBuildSegment(
        Mesh mesh,
        Mesh rim,
        LocalInterfaceExtraction extraction,
        int componentIndex,
        LocalInterfaceEdge edge,
        out CutRimSegment segment,
        out string failure)
    {
        segment = default;
        failure = string.Empty;
        var faceCount = mesh.Faces.Count;
        if (edge.SelectedFaceIndex < 0 || edge.SelectedFaceIndex >= faceCount ||
            edge.OutsideFaceIndex < 0 || edge.OutsideFaceIndex >= faceCount)
        {
            failure = "W4-edge-face-index";
            return false;
        }

        var connected = mesh.TopologyEdges.GetConnectedFaces(edge.TopologyEdgeIndex);
        if (connected is null || connected.Length != 2 ||
            !((connected[0] == edge.SelectedFaceIndex && connected[1] == edge.OutsideFaceIndex) ||
              (connected[1] == edge.SelectedFaceIndex && connected[0] == edge.OutsideFaceIndex)))
        {
            failure = "W4-edge-incidence";
            return false;
        }

        var membership = extraction.FreshRegion.FaceMembership;
        if (membership[edge.SelectedFaceIndex] != RegionMembership.Inside ||
            membership[edge.OutsideFaceIndex] != RegionMembership.Outside)
        {
            failure = "W4-edge-role";
            return false;
        }

        if (!TryCornerOrdinal(mesh, edge.SelectedFaceIndex, edge.FromTopologyVertexIndex,
                out var selectedFrom, out failure) ||
            !TryCornerOrdinal(mesh, edge.SelectedFaceIndex, edge.ToTopologyVertexIndex,
                out var selectedTo, out failure) ||
            !TryCornerOrdinal(mesh, edge.OutsideFaceIndex, edge.FromTopologyVertexIndex,
                out var outsideFrom, out failure) ||
            !TryCornerOrdinal(mesh, edge.OutsideFaceIndex, edge.ToTopologyVertexIndex,
                out var outsideTo, out failure))
        {
            return false;
        }

        segment = new CutRimSegment(
            componentIndex,
            edge.SelectedFaceIndex,
            edge.OutsideFaceIndex,
            edge.FromTopologyVertexIndex,
            edge.ToTopologyVertexIndex,
            new CutRimAnchor(edge.SelectedFaceIndex, selectedFrom,
                PointAt(mesh, edge.SelectedFaceIndex, selectedFrom), CornerAt(rim, edge.SelectedFaceIndex, selectedFrom)),
            new CutRimAnchor(edge.SelectedFaceIndex, selectedTo,
                PointAt(mesh, edge.SelectedFaceIndex, selectedTo), CornerAt(rim, edge.SelectedFaceIndex, selectedTo)),
            new CutRimAnchor(edge.OutsideFaceIndex, outsideFrom,
                PointAt(mesh, edge.OutsideFaceIndex, outsideFrom), CornerAt(rim, edge.OutsideFaceIndex, outsideFrom)),
            new CutRimAnchor(edge.OutsideFaceIndex, outsideTo,
                PointAt(mesh, edge.OutsideFaceIndex, outsideTo), CornerAt(rim, edge.OutsideFaceIndex, outsideTo)));
        return true;
    }

    private static bool TryCornerOrdinal(
        Mesh mesh,
        int faceSlot,
        int topologyVertex,
        out int ordinal,
        out string failure)
    {
        ordinal = -1;
        failure = string.Empty;
        var copies = mesh.TopologyVertices.MeshVertexIndices(topologyVertex);
        if (copies is null || copies.Length == 0)
        {
            failure = "W4-topology-vertex";
            return false;
        }

        var copySet = new HashSet<int>(copies);
        var corners = FaceCorners(mesh.Faces[faceSlot]);
        var found = -1;
        for (var corner = 0; corner < corners.Length; corner++)
        {
            if (!copySet.Contains(corners[corner]))
            {
                continue;
            }

            if (found >= 0)
            {
                failure = "W4-corner-ambiguous";
                return false;
            }

            found = corner;
        }

        if (found < 0)
        {
            failure = "W4-corner-not-found";
            return false;
        }

        ordinal = found;
        return true;
    }

    private static bool TryValidateChainShape(LocalInterfaceChain chain, out string failure)
    {
        failure = string.Empty;
        var edges = chain.Edges;
        if (edges is null || edges.Length == 0)
        {
            failure = "W4-empty-chain";
            return false;
        }

        var degree = new Dictionary<int, int>();
        for (var index = 0; index < edges.Length; index++)
        {
            var edge = edges[index];
            if (edge.FromTopologyVertexIndex == edge.ToTopologyVertexIndex)
            {
                failure = "W4-zero-length-segment";
                return false;
            }

            Bump(degree, edge.FromTopologyVertexIndex);
            Bump(degree, edge.ToTopologyVertexIndex);
        }

        if (chain.IsClosed)
        {
            foreach (var pair in degree)
            {
                if (pair.Value != 2)
                {
                    failure = "W4-closed-chain-degree:" + pair.Key;
                    return false;
                }
            }

            return true;
        }

        var terminals = new List<int>();
        foreach (var pair in degree)
        {
            if (pair.Value == 1)
            {
                terminals.Add(pair.Key);
            }
            else if (pair.Value != 2)
            {
                failure = "W4-open-chain-degree:" + pair.Key;
                return false;
            }
        }

        if (terminals.Count != 2)
        {
            failure = "W4-open-chain-terminals";
            return false;
        }

        var declared = chain.OpenTerminalTopologyVertexIndices;
        if (declared is null || declared.Length != 2 ||
            !((declared[0] == terminals[0] && declared[1] == terminals[1]) ||
              (declared[0] == terminals[1] && declared[1] == terminals[0])))
        {
            failure = "W4-open-chain-terminal-mismatch";
            return false;
        }

        return true;
    }

    private static bool TryValidateDeclaredComponents(
        Mesh mesh,
        LocalInterfaceExtraction extraction,
        out string failure)
    {
        failure = string.Empty;
        var faceCount = mesh.Faces.Count;
        var declared = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            declared[face] = -1;
        }

        for (var component = 0; component < extraction.Components.Length; component++)
        {
            var faces = extraction.Components[component].FaceIndices;
            if (faces is null)
            {
                failure = "W4-component-faces";
                return false;
            }

            for (var index = 0; index < faces.Length; index++)
            {
                var face = faces[index];
                if (face < 0 || face >= faceCount || declared[face] != -1)
                {
                    failure = "W4-component-membership";
                    return false;
                }

                declared[face] = component;
            }
        }

        for (var face = 0; face < faceCount; face++)
        {
            if (declared[face] < 0)
            {
                failure = "W4-face-unclassified:" + face;
                return false;
            }
        }

        var parent = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            parent[face] = face;
        }

        for (var edge = 0; edge < mesh.TopologyEdges.Count; edge++)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edge);
            if (connected is null)
            {
                continue;
            }

            if (connected.Length > 2)
            {
                failure = "W4-non-manifold-edge:" + edge;
                return false;
            }

            if (connected.Length == 2)
            {
                CutUnion(parent, connected[0], connected[1]);
            }
        }

        var liveToDeclared = new Dictionary<int, int>();
        var declaredToLive = new Dictionary<int, int>();
        for (var face = 0; face < faceCount; face++)
        {
            var live = CutFind(parent, face);
            var label = declared[face];
            if (!liveToDeclared.TryAdd(live, label) && liveToDeclared[live] != label)
            {
                failure = "W4-component-live-mismatch";
                return false;
            }

            if (!declaredToLive.TryAdd(label, live) && declaredToLive[label] != live)
            {
                failure = "W4-component-declared-mismatch";
                return false;
            }
        }

        return true;
    }

    private static int Substitute(Dictionary<int, int> copies, int vertex) =>
        copies.TryGetValue(vertex, out var copy) ? copy : vertex;

    private static Point3d PointAt(Mesh mesh, int faceSlot, int ordinal) =>
        mesh.Vertices.Point3dAt(FaceCorners(mesh.Faces[faceSlot])[ordinal]);

    private static int CornerAt(Mesh mesh, int faceSlot, int ordinal) =>
        FaceCorners(mesh.Faces[faceSlot])[ordinal];

    private static void Bump(Dictionary<int, int> degree, int vertex)
    {
        degree.TryGetValue(vertex, out var count);
        degree[vertex] = count + 1;
    }

    private static int CutFind(int[] parent, int face)
    {
        while (parent[face] != face)
        {
            parent[face] = parent[parent[face]];
            face = parent[face];
        }

        return face;
    }

    private static void CutUnion(int[] parent, int first, int second)
    {
        var left = CutFind(parent, first);
        var right = CutFind(parent, second);
        if (left != right)
        {
            parent[right] = left;
        }
    }
}

/// <summary>IP07-W6 operation receipt: exact mate classification and appended sidewall face count.</summary>
internal readonly struct CutSidewallReceipt
{
    internal CutSidewallReceipt(
        int segmentCount,
        int separatedEndpointCount,
        int coLocatedEndpointCount,
        int twoSeparatedSegmentCount,
        int oneSeparatedSegmentCount,
        int coLocatedSegmentCount,
        int wallFaceCount)
    {
        SegmentCount = segmentCount;
        SeparatedEndpointCount = separatedEndpointCount;
        CoLocatedEndpointCount = coLocatedEndpointCount;
        TwoSeparatedSegmentCount = twoSeparatedSegmentCount;
        OneSeparatedSegmentCount = oneSeparatedSegmentCount;
        CoLocatedSegmentCount = coLocatedSegmentCount;
        WallFaceCount = wallFaceCount;
    }

    internal int SegmentCount { get; }

    internal int SeparatedEndpointCount { get; }

    internal int CoLocatedEndpointCount { get; }

    internal int TwoSeparatedSegmentCount { get; }

    internal int OneSeparatedSegmentCount { get; }

    internal int CoLocatedSegmentCount { get; }

    internal int WallFaceCount { get; }
}

/// <summary>
/// IP07-W6 Cut displacement and separation-aware per-component sidewall. It rebinds the W4 face-slot/corner
/// anchors onto the caller's current mapped Mesh, builds the solve-local partitions/weights, hands them to
/// the single existing IP-04 <see cref="MeshDisplacement.TryApply"/> seam, then classifies each exact mate
/// from the actually displaced geometry plus the current native topology and appends only the required
/// 2/1/0 wall faces. It never caps, never walls a source naked edge, never bridges components and never
/// performs any post-displacement collapse, merge, reindex or tolerance repair.
/// </summary>
internal static class LocalCutSidewall
{
    internal static bool TryBuild(
        Mesh mappedMesh,
        Core.MappedCoordinates coordinates,
        Core.TextureField field,
        Core.TextureNeutral neutral,
        double height,
        double absoluteTolerance,
        CutRimFacts facts,
        out Mesh? result,
        out CutSidewallReceipt receipt,
        out string failure)
    {
        result = null;
        receipt = default;
        failure = string.Empty;

        if (mappedMesh is null || coordinates is null || field is null || facts is null)
        {
            failure = "W6-input";
            return false;
        }

        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            failure = "W6-tolerance";
            return false;
        }

        var segmentCount = facts.Segments.Length;
        var selectedFrom = new int[segmentCount];
        var selectedTo = new int[segmentCount];
        var outsideFrom = new int[segmentCount];
        var outsideTo = new int[segmentCount];
        for (var index = 0; index < segmentCount; index++)
        {
            var segment = facts.Segments[index];
            if (!TryReadAnchor(mappedMesh, segment.SelectedFrom, out selectedFrom[index], out failure) ||
                !TryReadAnchor(mappedMesh, segment.SelectedTo, out selectedTo[index], out failure) ||
                !TryReadAnchor(mappedMesh, segment.OutsideFrom, out outsideFrom[index], out failure) ||
                !TryReadAnchor(mappedMesh, segment.OutsideTo, out outsideTo[index], out failure))
            {
                return false;
            }
        }

        if (!LocalCutRim.TryBuildPartitions(mappedMesh, facts, out var partitions, out var weights, out failure))
        {
            return false;
        }

        if (!MeshDisplacement.TryApply(mappedMesh, coordinates, field, neutral, height, weights, partitions,
                out var displaced) || displaced is null)
        {
            failure = "W6-displacement-failed";
            return false;
        }

        var completed = false;
        try
        {
            if (displaced.Faces.Count != facts.FaceCount)
            {
                failure = "W6-displaced-face-count";
                return false;
            }

            var wallFaces = 0;
            var separatedEndpoints = 0;
            var coLocatedEndpoints = 0;
            var twoSeparatedSegments = 0;
            var oneSeparatedSegments = 0;
            var coLocatedSegments = 0;

            foreach (var component in facts.Components)
            {
                foreach (var ordinal in component.SegmentOrdinals)
                {
                    if (!TryClassifyEndpoint(displaced, selectedFrom[ordinal], outsideFrom[ordinal],
                            absoluteTolerance, out var fromCoLocated, out var fromSeparated, out failure) ||
                        !TryClassifyEndpoint(displaced, selectedTo[ordinal], outsideTo[ordinal],
                            absoluteTolerance, out var toCoLocated, out var toSeparated, out failure))
                    {
                        return false;
                    }

                    separatedEndpoints += (fromSeparated ? 1 : 0) + (toSeparated ? 1 : 0);
                    coLocatedEndpoints += (fromCoLocated ? 1 : 0) + (toCoLocated ? 1 : 0);

                    if (fromSeparated && toSeparated)
                    {
                        twoSeparatedSegments++;
                        if (!TryAddWallTriangle(displaced, outsideFrom[ordinal], outsideTo[ordinal],
                                selectedTo[ordinal], absoluteTolerance, out failure))
                        {
                            return false;
                        }

                        wallFaces++;
                        if (!TryAddWallTriangle(displaced, outsideFrom[ordinal], selectedTo[ordinal],
                                selectedFrom[ordinal], absoluteTolerance, out failure))
                        {
                            return false;
                        }

                        wallFaces++;
                    }
                    else if (fromCoLocated && toSeparated)
                    {
                        oneSeparatedSegments++;
                        if (!TryAddWallTriangle(displaced, outsideFrom[ordinal], outsideTo[ordinal],
                                selectedTo[ordinal], absoluteTolerance, out failure))
                        {
                            return false;
                        }

                        wallFaces++;
                    }
                    else if (fromSeparated && toCoLocated)
                    {
                        oneSeparatedSegments++;
                        if (!TryAddWallTriangle(displaced, outsideFrom[ordinal], outsideTo[ordinal],
                                selectedFrom[ordinal], absoluteTolerance, out failure))
                        {
                            return false;
                        }

                        wallFaces++;
                    }
                    else
                    {
                        coLocatedSegments++;
                        if (!TryValidateCoLocatedEdge(displaced, selectedFrom[ordinal], selectedTo[ordinal],
                                out failure))
                        {
                            return false;
                        }
                    }
                }
            }

            if (wallFaces > 0)
            {
                displaced.FaceNormals.ComputeFaceNormals();
                displaced.Normals.ComputeNormals();
            }

            if (!displaced.IsValid)
            {
                failure = "W6-mesh-invalid";
                return false;
            }

            receipt = new CutSidewallReceipt(segmentCount, separatedEndpoints, coLocatedEndpoints,
                twoSeparatedSegments, oneSeparatedSegments, coLocatedSegments, wallFaces);
            result = displaced;
            completed = true;
            return true;
        }
        finally
        {
            if (!completed)
            {
                displaced.Dispose();
            }
        }
    }

    private static bool TryReadAnchor(Mesh mesh, CutRimAnchor anchor, out int actual, out string failure)
    {
        actual = -1;
        failure = string.Empty;
        if (anchor.FaceSlot < 0 || anchor.FaceSlot >= mesh.Faces.Count)
        {
            failure = "W6-anchor-slot";
            return false;
        }

        var corners = LocalCutRim.FaceCorners(mesh.Faces[anchor.FaceSlot]);
        if (anchor.CornerOrdinal < 0 || anchor.CornerOrdinal >= corners.Length)
        {
            failure = "W6-anchor-ordinal";
            return false;
        }

        actual = corners[anchor.CornerOrdinal];
        if (actual < 0 || actual >= mesh.Vertices.Count)
        {
            failure = "W6-anchor-index";
            return false;
        }

        var point = mesh.Vertices.Point3dAt(actual);
        if (point.X != anchor.World.X || point.Y != anchor.World.Y || point.Z != anchor.World.Z)
        {
            failure = "W6-anchor-moved";
            return false;
        }

        return true;
    }

    private static bool TryClassifyEndpoint(
        Mesh mesh,
        int inside,
        int outside,
        double epsilon,
        out bool coLocated,
        out bool separated,
        out string failure)
    {
        coLocated = false;
        separated = false;
        failure = string.Empty;
        var insidePoint = mesh.Vertices.Point3dAt(inside);
        var outsidePoint = mesh.Vertices.Point3dAt(outside);
        if (!IsFinite(insidePoint) || !IsFinite(outsidePoint))
        {
            failure = "W6-mate-non-finite";
            return false;
        }

        var dx = insidePoint.X - outsidePoint.X;
        var dy = insidePoint.Y - outsidePoint.Y;
        var dz = insidePoint.Z - outsidePoint.Z;
        var distance = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
        if (!double.IsFinite(distance))
        {
            failure = "W6-mate-non-finite";
            return false;
        }

        var insideTopology = mesh.TopologyVertices.TopologyVertexIndex(inside);
        var outsideTopology = mesh.TopologyVertices.TopologyVertexIndex(outside);
        if (insideTopology < 0 || outsideTopology < 0)
        {
            failure = "W6-mate-topology";
            return false;
        }

        var sameTopology = insideTopology == outsideTopology;
        var exactCoordinates = dx == 0.0 && dy == 0.0 && dz == 0.0;
        coLocated = exactCoordinates && sameTopology;
        separated = distance > epsilon && !sameTopology;
        if (!coLocated && !separated)
        {
            failure = "W6-mate-ambiguous";
            return false;
        }

        return true;
    }

    private static bool TryAddWallTriangle(
        Mesh mesh,
        int a,
        int b,
        int c,
        double epsilon,
        out string failure)
    {
        failure = string.Empty;
        if (a == b || b == c || c == a)
        {
            failure = "W6-wall-degenerate-index";
            return false;
        }

        var pa = mesh.Vertices.Point3dAt(a);
        var pb = mesh.Vertices.Point3dAt(b);
        var pc = mesh.Vertices.Point3dAt(c);
        var ab = pb - pa;
        var ac = pc - pa;
        var twiceArea = Vector3d.CrossProduct(ab, ac).Length;
        var longest = Math.Max(Math.Max(ab.Length, (pc - pb).Length), (pa - pc).Length);
        if (!double.IsFinite(twiceArea) || !double.IsFinite(longest) || longest <= epsilon)
        {
            failure = "W6-wall-degenerate";
            return false;
        }

        var minimumAltitude = twiceArea / longest;
        if (!double.IsFinite(minimumAltitude) || minimumAltitude <= epsilon)
        {
            failure = "W6-wall-degenerate";
            return false;
        }

        if (mesh.Faces.AddFace(a, b, c) < 0)
        {
            failure = "W6-wall-addface";
            return false;
        }

        return true;
    }

    private static bool TryValidateCoLocatedEdge(
        Mesh mesh,
        int insideFrom,
        int insideTo,
        out string failure)
    {
        failure = string.Empty;
        var from = mesh.TopologyVertices.TopologyVertexIndex(insideFrom);
        var to = mesh.TopologyVertices.TopologyVertexIndex(insideTo);
        if (from < 0 || to < 0)
        {
            failure = "W6-co-co-topology";
            return false;
        }

        var edges = mesh.TopologyVertices.ConnectedEdges(from);
        if (edges is null)
        {
            failure = "W6-co-co-edges";
            return false;
        }

        for (var index = 0; index < edges.Length; index++)
        {
            var ends = mesh.TopologyEdges.GetTopologyVertices(edges[index]);
            if (!((ends.I == from && ends.J == to) || (ends.J == from && ends.I == to)))
            {
                continue;
            }

            var faces = mesh.TopologyEdges.GetConnectedFaces(edges[index]);
            if (faces is { Length: 2 })
            {
                return true;
            }

            failure = "W6-co-co-incidence:" + (faces?.Length ?? -1);
            return false;
        }

        failure = "W6-co-co-edge-missing";
        return false;
    }

    private static bool IsFinite(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);
}

// ------------------------------------------------------------------ IP07-W7/W8 Smooth distance / falloff

/// <summary>
/// One selected-facet (native edge-connected) group of selected faces inside a partial connected face
/// component. Solve-local only; rebuilt on every solve and discarded with it.
/// </summary>
internal sealed class LocalSmoothFacetComponent
{
    internal LocalSmoothFacetComponent(int componentIndex, int faceComponentIndex, int[] faceIndices)
    {
        ComponentIndex = componentIndex;
        FaceComponentIndex = faceComponentIndex;
        FaceIndices = faceIndices;
    }

    internal int ComponentIndex { get; }

    internal int FaceComponentIndex { get; }

    internal int[] FaceIndices { get; }
}

/// <summary>
/// The IP07-W7 solve-local result: the finite selected-facet path distance on every true-interface-bearing
/// partial component plus the flattened per-native-topology-vertex view.
/// <see cref="double.PositiveInfinity"/> marks a topology vertex that belongs to no partial selected-facet
/// component (outside-only or component-complete) and therefore receives no distance. Rebuilt on every solve
/// and discarded with it.
/// </summary>
internal sealed class LocalSmoothDistanceFacts
{
    internal LocalSmoothDistanceFacts(
        double[] distanceByTopologyVertex,
        int[] selectedFacetComponentByTopologyVertex,
        LocalSmoothFacetComponent[] selectedFacetComponents,
        double[] maxFiniteDistanceBySelectedFacetComponent)
    {
        DistanceByTopologyVertex = distanceByTopologyVertex;
        SelectedFacetComponentByTopologyVertex = selectedFacetComponentByTopologyVertex;
        SelectedFacetComponents = selectedFacetComponents;
        MaxFiniteDistanceBySelectedFacetComponent = maxFiniteDistanceBySelectedFacetComponent;
    }

    internal double[] DistanceByTopologyVertex { get; }

    internal int[] SelectedFacetComponentByTopologyVertex { get; }

    internal LocalSmoothFacetComponent[] SelectedFacetComponents { get; }

    internal double[] MaxFiniteDistanceBySelectedFacetComponent { get; }
}

/// <summary>
/// The IP07-W8 solve-local result: one finite effective weight per current native topology location, the W7
/// distance facts it consumed and the operation-local warnings. Rebuilt on every solve and discarded with
/// it; never serialized and never promoted to a persistent weight/continuity model.
/// </summary>
internal sealed class LocalSmoothWeightFacts
{
    internal LocalSmoothWeightFacts(
        double[] effectiveWeights,
        LocalSmoothDistanceFacts distanceFacts,
        string[] warnings)
    {
        EffectiveWeights = effectiveWeights;
        DistanceFacts = distanceFacts;
        Warnings = warnings;
    }

    internal double[] EffectiveWeights { get; }

    internal LocalSmoothDistanceFacts DistanceFacts { get; }

    internal string[] Warnings { get; }
}

/// <summary>
/// IP07-W7/W8 Smooth distance and falloff. It consumes an existing W3 <see cref="LocalInterfaceExtraction"/>
/// (fresh IP-06 membership and TRUE selected/unselected native interface edges) and never derives membership
/// or re-runs the Region. Distance is seeded only at the endpoints of true interface edges and, for the
/// selected facet genuinely adjacent to such an edge, at its opposite vertex with the finite in-face segment
/// distance; it is then propagated with a single standard-library multi-source Dijkstra over the actual
/// selected-facet edges (a quad virtual diagonal is a traversal path only). Ordinary selected-selected edges
/// never receive a fabricated zero distance. W7 mutates no topology; W8 only multiplies the resulting weight
/// into the existing IP-04 displacement seam.
/// </summary>
internal static class LocalSmooth
{
    internal const string NoFullStrengthCoreWarning = "NoFullStrengthCore";

    internal static bool TryBuildDistances(
        Mesh mesh,
        LocalInterfaceExtraction extraction,
        out LocalSmoothDistanceFacts? facts,
        out string failure)
    {
        facts = null;
        failure = string.Empty;

        if (mesh is null || mesh.Faces.Count == 0 || !mesh.IsValid)
        {
            failure = "Smooth-mesh-invalid";
            return false;
        }

        var membership = extraction.FreshRegion.FaceMembership;
        var faceCount = mesh.Faces.Count;
        if (membership.Count != faceCount)
        {
            failure = "Smooth-membership-count";
            return false;
        }

        for (var face = 0; face < faceCount; face++)
        {
            if (membership[face] != RegionMembership.Inside && membership[face] != RegionMembership.Outside)
            {
                failure = "Smooth-membership-not-hard:" + face;
                return false;
            }
        }

        if (!TryBuildFaceComponentMap(extraction, faceCount, out var classificationByComponent,
                out var componentIndexByFace, out failure) || classificationByComponent is null)
        {
            return false;
        }

        var selectedParent = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            selectedParent[face] = face;
        }

        var topologyEdges = mesh.TopologyEdges;
        for (var edge = 0; edge < topologyEdges.Count; edge++)
        {
            var connected = topologyEdges.GetConnectedFaces(edge);
            if (connected is not { Length: 2 })
            {
                continue;
            }

            if (membership[connected[0]] == RegionMembership.Inside &&
                membership[connected[1]] == RegionMembership.Inside)
            {
                UnionSelected(selectedParent, connected[0], connected[1]);
            }
        }

        var selectedFacesByRoot = new Dictionary<int, List<int>>();
        for (var face = 0; face < faceCount; face++)
        {
            if (membership[face] != RegionMembership.Inside)
            {
                continue;
            }

            var root = FindSelected(selectedParent, face);
            if (!selectedFacesByRoot.TryGetValue(root, out var list))
            {
                list = new List<int>();
                selectedFacesByRoot[root] = list;
            }

            list.Add(face);
        }

        var selectedFaceOrdinal = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            selectedFaceOrdinal[face] = -1;
        }

        var selectedFacetComponents = new List<LocalSmoothFacetComponent>();
        foreach (var pair in selectedFacesByRoot)
        {
            var faces = pair.Value;
            var faceComponentIndex = componentIndexByFace[faces[0]];
            if (classificationByComponent[faceComponentIndex] != LocalComponentClassification.PartialInterfaceBearing)
            {
                // Component-complete selected faces keep weight 1 and build no distance graph; outside-only
                // faces keep weight 0. Neither is a distance domain.
                continue;
            }

            var ordinal = selectedFacetComponents.Count;
            selectedFacetComponents.Add(new LocalSmoothFacetComponent(ordinal, faceComponentIndex, faces.ToArray()));
            for (var face = 0; face < faces.Count; face++)
            {
                selectedFaceOrdinal[faces[face]] = ordinal;
            }
        }

        var interfaceEdgesByComponent = new List<LocalInterfaceEdge>[selectedFacetComponents.Count];
        for (var component = 0; component < interfaceEdgesByComponent.Length; component++)
        {
            interfaceEdgesByComponent[component] = new List<LocalInterfaceEdge>();
        }

        var chains = extraction.Chains;
        for (var chain = 0; chain < chains.Length; chain++)
        {
            var edges = chains[chain].Edges;
            for (var index = 0; index < edges.Length; index++)
            {
                var edge = edges[index];
                var ordinal = selectedFaceOrdinal[edge.SelectedFaceIndex];
                if (ordinal < 0)
                {
                    failure = "Smooth-interface-face-not-partial:" + edge.SelectedFaceIndex;
                    return false;
                }

                interfaceEdgesByComponent[ordinal].Add(edge);
            }
        }

        var topologyByComponent = new List<int[]>();
        var distanceByComponent = new List<double[]>();
        var maxByComponent = new double[selectedFacetComponents.Count];
        for (var component = 0; component < selectedFacetComponents.Count; component++)
        {
            if (!TryBuildComponentDistances(mesh, selectedFacetComponents[component].FaceIndices,
                    interfaceEdgesByComponent[component], out var componentTopology, out var componentDistances,
                    out failure))
            {
                return false;
            }

            topologyByComponent.Add(componentTopology);
            distanceByComponent.Add(componentDistances);
            var maximum = 0.0;
            for (var index = 0; index < componentDistances.Length; index++)
            {
                maximum = Math.Max(maximum, componentDistances[index]);
            }

            maxByComponent[component] = maximum;
        }

        var topologyCount = mesh.TopologyVertices.Count;
        var distanceByTopology = new double[topologyCount];
        for (var index = 0; index < topologyCount; index++)
        {
            distanceByTopology[index] = double.PositiveInfinity;
        }

        var componentByTopology = new int[topologyCount];
        for (var index = 0; index < topologyCount; index++)
        {
            componentByTopology[index] = -1;
        }

        for (var component = 0; component < topologyByComponent.Count; component++)
        {
            var topology = topologyByComponent[component];
            var distances = distanceByComponent[component];
            for (var index = 0; index < topology.Length; index++)
            {
                var topologyVertex = topology[index];
                if (componentByTopology[topologyVertex] < 0)
                {
                    componentByTopology[topologyVertex] = component;
                    distanceByTopology[topologyVertex] = distances[index];
                }
                else if (distanceByTopology[topologyVertex] != distances[index])
                {
                    // A vertex-only pinch joining two selected-facet components cannot represent two
                    // different distances on one native topology location; fail closed instead of averaging.
                    failure = "Smooth-distance-conflict:" + topologyVertex;
                    return false;
                }
            }
        }

        facts = new LocalSmoothDistanceFacts(distanceByTopology, componentByTopology,
            selectedFacetComponents.ToArray(), maxByComponent);
        return true;
    }

    internal static bool TryBuildWeights(
        Mesh mesh,
        LocalInterfaceExtraction extraction,
        double width,
        out LocalSmoothWeightFacts? facts,
        out string failure)
    {
        facts = null;
        failure = string.Empty;

        if (!double.IsFinite(width) || width <= 0.0)
        {
            failure = "Smooth-width-invalid";
            return false;
        }

        if (!TryBuildDistances(mesh, extraction, out var distanceFacts, out failure) || distanceFacts is null)
        {
            return false;
        }

        var membership = extraction.FreshRegion.FaceMembership;
        var faceCount = mesh.Faces.Count;
        if (!TryBuildFaceComponentMap(extraction, faceCount, out var classificationByComponent,
                out var componentIndexByFace, out failure) || classificationByComponent is null)
        {
            return false;
        }

        var topologyCount = mesh.TopologyVertices.Count;
        var weights = new double[topologyCount];
        var assigned = new bool[topologyCount];

        for (var faceIndex = 0; faceIndex < faceCount; faceIndex++)
        {
            var face = mesh.Faces[faceIndex];
            var vertices = SmoothFaceVertices(face, out var valid);
            if (!valid)
            {
                failure = "Smooth-face-kind:" + faceIndex;
                return false;
            }

            var classification = classificationByComponent[componentIndexByFace[faceIndex]];
            var inside = membership[faceIndex] == RegionMembership.Inside;
            for (var corner = 0; corner < vertices.Length; corner++)
            {
                var topologyVertex = mesh.TopologyVertices.TopologyVertexIndex(vertices[corner]);
                if (topologyVertex < 0)
                {
                    failure = "Smooth-topology-index:" + faceIndex;
                    return false;
                }

                double contribution;
                if (classification == LocalComponentClassification.OutsideOnly)
                {
                    contribution = 0.0;
                }
                else if (classification == LocalComponentClassification.ComponentComplete)
                {
                    contribution = 1.0;
                }
                else if (!inside)
                {
                    contribution = 0.0;
                }
                else
                {
                    var distance = distanceFacts.DistanceByTopologyVertex[topologyVertex];
                    if (!double.IsFinite(distance))
                    {
                        failure = "Smooth-missing-distance:" + topologyVertex;
                        return false;
                    }

                    contribution = SmoothstepWeight(distance, width);
                }

                if (!assigned[topologyVertex])
                {
                    weights[topologyVertex] = contribution;
                    assigned[topologyVertex] = true;
                }
                else if (weights[topologyVertex] != contribution)
                {
                    failure = "Smooth-weight-conflict:" + topologyVertex;
                    return false;
                }
            }
        }

        for (var topologyVertex = 0; topologyVertex < topologyCount; topologyVertex++)
        {
            if (!assigned[topologyVertex])
            {
                failure = "Smooth-unassigned-topology:" + topologyVertex;
                return false;
            }
        }

        var warning = false;
        var maxima = distanceFacts.MaxFiniteDistanceBySelectedFacetComponent;
        for (var component = 0; component < maxima.Length; component++)
        {
            if (maxima[component] < width)
            {
                warning = true;
            }
        }

        var warnings = warning ? new[] { NoFullStrengthCoreWarning } : Array.Empty<string>();
        facts = new LocalSmoothWeightFacts(weights, distanceFacts, warnings);
        return true;
    }

    private static bool TryBuildComponentDistances(
        Mesh mesh,
        int[] faces,
        List<LocalInterfaceEdge> interfaceEdges,
        out int[] componentTopology,
        out double[] componentDistances,
        out string failure)
    {
        componentTopology = Array.Empty<int>();
        componentDistances = Array.Empty<double>();
        failure = string.Empty;

        if (interfaceEdges.Count == 0)
        {
            failure = "Smooth-partial-without-interface";
            return false;
        }

        var topologyByNode = new List<int>();
        var nodeByTopology = new Dictionary<int, int>();
        var adjacency = new List<List<(int Node, double Length)>>();

        int Node(int topologyVertex)
        {
            if (nodeByTopology.TryGetValue(topologyVertex, out var existing))
            {
                return existing;
            }

            var node = topologyByNode.Count;
            nodeByTopology[topologyVertex] = node;
            topologyByNode.Add(topologyVertex);
            adjacency.Add(new List<(int, double)>());
            return node;
        }

        var facets = new List<SmoothFacet>();
        for (var index = 0; index < faces.Length; index++)
        {
            var faceIndex = faces[index];
            var face = mesh.Faces[faceIndex];
            if (face.IsTriangle)
            {
                if (!TryReadFacet(mesh, faceIndex, face.A, face.B, face.C, out var facet, out failure))
                {
                    return false;
                }

                facets.Add(facet);
            }
            else if (face.IsQuad)
            {
                if (!TryReadFacet(mesh, faceIndex, face.A, face.B, face.C, out var first, out failure) ||
                    !TryReadFacet(mesh, faceIndex, face.A, face.C, face.D, out var second, out failure))
                {
                    return false;
                }

                facets.Add(first);
                facets.Add(second);
            }
            else
            {
                failure = "Smooth-face-kind:" + faceIndex;
                return false;
            }
        }

        var facetsByEdge = new Dictionary<long, List<int>>();
        for (var index = 0; index < facets.Count; index++)
        {
            var facet = facets[index];
            var nodeA = Node(facet.A);
            var nodeB = Node(facet.B);
            var nodeC = Node(facet.C);
            AddUndirected(adjacency, nodeA, nodeB, facet.PA.DistanceTo(facet.PB));
            AddUndirected(adjacency, nodeB, nodeC, facet.PB.DistanceTo(facet.PC));
            AddUndirected(adjacency, nodeC, nodeA, facet.PC.DistanceTo(facet.PA));
            AddFacetEdge(facetsByEdge, facet.A, facet.B, index);
            AddFacetEdge(facetsByEdge, facet.B, facet.C, index);
            AddFacetEdge(facetsByEdge, facet.C, facet.A, index);
        }

        var nodeCount = topologyByNode.Count;
        var distances = new double[nodeCount];
        for (var index = 0; index < nodeCount; index++)
        {
            distances[index] = double.PositiveInfinity;
        }

        for (var index = 0; index < interfaceEdges.Count; index++)
        {
            var edge = interfaceEdges[index];
            if (!nodeByTopology.TryGetValue(edge.FromTopologyVertexIndex, out var fromNode) ||
                !nodeByTopology.TryGetValue(edge.ToTopologyVertexIndex, out var toNode))
            {
                failure = "Smooth-interface-endpoint-missing";
                return false;
            }

            distances[fromNode] = 0.0;
            distances[toNode] = 0.0;

            if (!facetsByEdge.TryGetValue(EdgeKey(edge.FromTopologyVertexIndex, edge.ToTopologyVertexIndex),
                    out var incidentFacets))
            {
                failure = "Smooth-interface-facet-missing";
                return false;
            }

            for (var incident = 0; incident < incidentFacets.Count; incident++)
            {
                var facet = facets[incidentFacets[incident]];
                if (facet.FaceIndex != edge.SelectedFaceIndex ||
                    !ContainsBoth(facet, edge.FromTopologyVertexIndex, edge.ToTopologyVertexIndex, out var opposite))
                {
                    continue;
                }

                var start = PositionOf(facet, edge.FromTopologyVertexIndex);
                var end = PositionOf(facet, edge.ToTopologyVertexIndex);
                var third = PositionOf(facet, opposite);
                if (!TrySeedTriangle(start, end, third, out var seed, out failure))
                {
                    return false;
                }

                var oppositeNode = Node(opposite);
                if (seed < distances[oppositeNode])
                {
                    distances[oppositeNode] = seed;
                }
            }
        }

        var queue = new PriorityQueue<int, double>();
        for (var node = 0; node < nodeCount; node++)
        {
            if (double.IsFinite(distances[node]))
            {
                queue.Enqueue(node, distances[node]);
            }
        }

        var settled = new bool[nodeCount];
        while (queue.TryDequeue(out var node, out var queued))
        {
            if (settled[node] || queued > distances[node])
            {
                continue;
            }

            settled[node] = true;
            var neighbours = adjacency[node];
            for (var index = 0; index < neighbours.Count; index++)
            {
                var (other, length) = neighbours[index];
                if (!double.IsFinite(length) || length <= 0.0)
                {
                    failure = "Smooth-facet-edge-length";
                    return false;
                }

                var candidate = distances[node] + length;
                if (!double.IsFinite(candidate))
                {
                    failure = "Smooth-distance-overflow";
                    return false;
                }

                if (candidate < distances[other])
                {
                    distances[other] = candidate;
                    queue.Enqueue(other, candidate);
                }
            }
        }

        for (var node = 0; node < nodeCount; node++)
        {
            if (!double.IsFinite(distances[node]))
            {
                failure = "Smooth-unreachable-vertex:" + topologyByNode[node];
                return false;
            }
        }

        componentTopology = topologyByNode.ToArray();
        componentDistances = distances;
        return true;
    }

    private static bool TryBuildFaceComponentMap(
        LocalInterfaceExtraction extraction,
        int faceCount,
        out LocalComponentClassification[]? classificationByComponent,
        out int[] componentIndexByFace,
        out string failure)
    {
        classificationByComponent = null;
        componentIndexByFace = new int[faceCount];
        failure = string.Empty;
        for (var face = 0; face < faceCount; face++)
        {
            componentIndexByFace[face] = -1;
        }

        var components = extraction.Components;
        if (components.Length == 0)
        {
            failure = "Smooth-components-missing";
            return false;
        }

        classificationByComponent = new LocalComponentClassification[components.Length];
        for (var component = 0; component < components.Length; component++)
        {
            classificationByComponent[component] = components[component].Classification;
            var faces = components[component].FaceIndices;
            for (var index = 0; index < faces.Length; index++)
            {
                var face = faces[index];
                if (face < 0 || face >= faceCount)
                {
                    failure = "Smooth-component-face:" + face;
                    return false;
                }

                componentIndexByFace[face] = component;
            }
        }

        for (var face = 0; face < faceCount; face++)
        {
            if (componentIndexByFace[face] < 0)
            {
                failure = "Smooth-face-without-component:" + face;
                return false;
            }
        }

        return true;
    }

    private static bool TryReadFacet(
        Mesh mesh,
        int faceIndex,
        int a,
        int b,
        int c,
        out SmoothFacet facet,
        out string failure)
    {
        facet = default;
        failure = string.Empty;

        var topologyA = mesh.TopologyVertices.TopologyVertexIndex(a);
        var topologyB = mesh.TopologyVertices.TopologyVertexIndex(b);
        var topologyC = mesh.TopologyVertices.TopologyVertexIndex(c);
        if (topologyA < 0 || topologyB < 0 || topologyC < 0)
        {
            failure = "Smooth-topology-index:" + faceIndex;
            return false;
        }

        var pa = mesh.Vertices.Point3dAt(a);
        var pb = mesh.Vertices.Point3dAt(b);
        var pc = mesh.Vertices.Point3dAt(c);
        if (!IsFinitePoint(pa) || !IsFinitePoint(pb) || !IsFinitePoint(pc))
        {
            failure = "Smooth-vertex-not-finite:" + faceIndex;
            return false;
        }

        var normal = Vector3d.CrossProduct(pb - pa, pc - pa);
        var area = normal.Length;
        if (!double.IsFinite(area) || area <= 0.0)
        {
            failure = "Smooth-degenerate-facet:" + faceIndex;
            return false;
        }

        facet = new SmoothFacet(faceIndex, topologyA, topologyB, topologyC, pa, pb, pc);
        return true;
    }

    private static bool TrySeedTriangle(
        Point3d start,
        Point3d end,
        Point3d third,
        out double seed,
        out string failure)
    {
        seed = 0.0;
        failure = string.Empty;

        var direction = end - start;
        var lengthSquared = direction.SquareLength;
        if (!double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
        {
            failure = "Smooth-interface-edge-degenerate";
            return false;
        }

        var offset = third - start;
        var projection = (offset.X * direction.X + offset.Y * direction.Y + offset.Z * direction.Z) / lengthSquared;
        if (!double.IsFinite(projection))
        {
            failure = "Smooth-seed-not-finite";
            return false;
        }

        projection = Math.Clamp(projection, 0.0, 1.0);
        var foot = start + projection * direction;
        seed = third.DistanceTo(foot);
        if (!double.IsFinite(seed) || seed < 0.0)
        {
            failure = "Smooth-seed-not-finite";
            return false;
        }

        return true;
    }

    private static bool ContainsBoth(SmoothFacet facet, int first, int second, out int opposite)
    {
        opposite = -1;
        if (first == second)
        {
            return false;
        }

        var hasFirst = facet.A == first || facet.B == first || facet.C == first;
        var hasSecond = facet.A == second || facet.B == second || facet.C == second;
        if (!hasFirst || !hasSecond)
        {
            return false;
        }

        if (facet.A != first && facet.A != second)
        {
            opposite = facet.A;
        }
        else if (facet.B != first && facet.B != second)
        {
            opposite = facet.B;
        }
        else
        {
            opposite = facet.C;
        }

        return true;
    }

    private static Point3d PositionOf(SmoothFacet facet, int topologyVertex)
    {
        if (facet.A == topologyVertex)
        {
            return facet.PA;
        }

        return facet.B == topologyVertex ? facet.PB : facet.PC;
    }

    private static void AddUndirected(
        List<List<(int Node, double Length)>> adjacency,
        int first,
        int second,
        double length)
    {
        adjacency[first].Add((second, length));
        adjacency[second].Add((first, length));
    }

    private static long EdgeKey(int first, int second) =>
        first < second ? ((long)first << 32) | (uint)second : ((long)second << 32) | (uint)first;

    private static void AddFacetEdge(Dictionary<long, List<int>> facetsByEdge, int first, int second, int facet)
    {
        var key = EdgeKey(first, second);
        if (!facetsByEdge.TryGetValue(key, out var list))
        {
            list = new List<int>();
            facetsByEdge[key] = list;
        }

        list.Add(facet);
    }

    private static int[] SmoothFaceVertices(MeshFace face, out bool valid)
    {
        if (face.IsTriangle)
        {
            valid = true;
            return new[] { face.A, face.B, face.C };
        }

        if (face.IsQuad)
        {
            valid = true;
            return new[] { face.A, face.B, face.C, face.D };
        }

        valid = false;
        return Array.Empty<int>();
    }

    private static double SmoothstepWeight(double distance, double width)
    {
        double t;
        if (distance <= 0.0)
        {
            t = 0.0;
        }
        else if (distance >= width)
        {
            t = 1.0;
        }
        else
        {
            t = distance / width;
        }

        return t * t * (3.0 - 2.0 * t);
    }

    private static int FindSelected(int[] parent, int face)
    {
        var root = face;
        while (parent[root] != root)
        {
            root = parent[root];
        }

        while (parent[face] != root)
        {
            var next = parent[face];
            parent[face] = root;
            face = next;
        }

        return root;
    }

    private static void UnionSelected(int[] parent, int first, int second)
    {
        var firstRoot = FindSelected(parent, first);
        var secondRoot = FindSelected(parent, second);
        if (firstRoot != secondRoot)
        {
            parent[secondRoot] = firstRoot;
        }
    }

    private static bool IsFinitePoint(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    private readonly struct SmoothFacet
    {
        internal SmoothFacet(int faceIndex, int a, int b, int c, Point3d pa, Point3d pb, Point3d pc)
        {
            FaceIndex = faceIndex;
            A = a;
            B = b;
            C = c;
            PA = pa;
            PB = pb;
            PC = pc;
        }

        internal int FaceIndex { get; }

        internal int A { get; }

        internal int B { get; }

        internal int C { get; }

        internal Point3d PA { get; }

        internal Point3d PB { get; }

        internal Point3d PC { get; }
    }
}

// ------------------------------------------------------------------ IP07-W5/W9/W10 final Local closure

/// <summary>
/// IP07-W5 final Local-topology handoff. Smooth carries the W3 conformed topology as its final
/// pre-displacement topology; Cut carries the W4 rim-prepared topology. Only the same-operation IP-07
/// construction facts are retained: for Cut the pre-rim IP-06 ResolvedRegion is deliberately dropped, so no
/// stale membership or mapping can be consumed after the rim mutation. Solve-local, never serialized and
/// never promoted to Region truth.
/// </summary>
internal sealed class LocalTopologyHandoff
{
    internal LocalTopologyHandoff(
        LocalBoundaryMode mode,
        Mesh finalMesh,
        LocalInterfaceExtraction? localExtraction,
        CutRimFacts? cutFacts,
        double absoluteTolerance,
        string[] retainedLocalFacts)
    {
        Mode = mode;
        FinalMesh = finalMesh;
        LocalExtraction = localExtraction;
        CutFacts = cutFacts;
        AbsoluteTolerance = absoluteTolerance;
        RetainedLocalFacts = retainedLocalFacts;
    }

    internal LocalBoundaryMode Mode { get; }

    internal Mesh FinalMesh { get; }

    internal int FinalFaceCount => FinalMesh.Faces.Count;

    internal LocalInterfaceExtraction? LocalExtraction { get; }

    internal CutRimFacts? CutFacts { get; }

    internal double AbsoluteTolerance { get; }

    internal string[] RetainedLocalFacts { get; }

    internal bool PreConformRegionStale => _mutationInvalidated;

    /// <summary>After any conform/rim mutation the pre-conform Mapping is invalid by construction.</summary>
    internal bool PreConformMappingStale => _mutationInvalidated;

    private readonly bool _mutationInvalidated = true;
}

internal static class LocalTopologyHandoffFactory
{
    private static readonly string[] SmoothRetainedFacts =
        { "W3FreshHardMembership", "W3DirectedInterfaceChains" };

    private static readonly string[] CutRetainedFacts =
        { "W4InsideFaceSlotClassification", "W4ExactPairedRimSegments", "W4FaceComponentIndex" };

    private static readonly string[] ComponentCompleteCutRetainedFacts =
        { "W3FreshHardMembership", "W3ComponentCompleteClassification" };

    internal static bool TryBuildSmooth(
        Mesh w3ConformedMesh,
        LocalInterfaceExtraction extraction,
        out LocalTopologyHandoff? handoff,
        out string failure)
    {
        handoff = null;
        failure = string.Empty;
        if (w3ConformedMesh is null || w3ConformedMesh.Faces.Count == 0 || !w3ConformedMesh.IsValid)
        {
            failure = "W5-smooth-mesh";
            return false;
        }

        if (extraction.FreshRegion.FaceMembership is null ||
            extraction.FreshRegion.FaceMembership.Count != w3ConformedMesh.Faces.Count)
        {
            failure = "W5-smooth-region-binding";
            return false;
        }

        handoff = new LocalTopologyHandoff(LocalBoundaryMode.Smooth, w3ConformedMesh, extraction, null, 0.0,
            SmoothRetainedFacts);
        return true;
    }

    internal static bool TryBuildCut(
        Mesh w4RimMesh,
        CutRimFacts? cutFacts,
        LocalInterfaceExtraction extraction,
        double absoluteTolerance,
        out LocalTopologyHandoff? handoff,
        out string failure)
    {
        handoff = null;
        failure = string.Empty;
        if (w4RimMesh is null || w4RimMesh.Faces.Count == 0 || !w4RimMesh.IsValid)
        {
            failure = "W5-cut-mesh";
            return false;
        }

        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            failure = "W5-cut-tolerance";
            return false;
        }

        if (cutFacts is null)
        {
            // A component-complete / outside-only Cut has no interface: W4 mutates no topology, so the W3
            // conformed topology is the final topology and every face reaches the same IP-04 primitive at
            // full weight (inside) or zero weight (outside). No fake interface and no sidecar are created.
            if (extraction.InterfaceEdgeCount != 0 ||
                extraction.FreshRegion.FaceMembership is null ||
                extraction.FreshRegion.FaceMembership.Count != w4RimMesh.Faces.Count)
            {
                failure = "W5-cut-missing-facts";
                return false;
            }

            handoff = new LocalTopologyHandoff(LocalBoundaryMode.Cut, w4RimMesh, extraction, null,
                absoluteTolerance, ComponentCompleteCutRetainedFacts);
            return true;
        }

        if (cutFacts.FaceCount != w4RimMesh.Faces.Count)
        {
            failure = "W5-cut-facts";
            return false;
        }

        handoff = new LocalTopologyHandoff(LocalBoundaryMode.Cut, w4RimMesh, null, cutFacts, absoluteTolerance,
            CutRetainedFacts);
        return true;
    }

    /// <summary>
    /// W5/W9 mapping binding: the caller's Mapping/scalar facts must belong to the handoff final topology.
    /// A pre-conform mapping with a different face/triangle count is rejected here instead of being consumed.
    /// </summary>
    internal static bool TryBindCurrentTopologyMapping(
        LocalTopologyHandoff? handoff,
        Mesh? mappedMesh,
        Core.MappedCoordinates? coordinates,
        out string failure)
    {
        failure = string.Empty;
        if (handoff is null || mappedMesh is null || coordinates is null)
        {
            failure = "W5-mapping-input";
            return false;
        }

        if (mappedMesh.Faces.Count != handoff.FinalFaceCount)
        {
            failure = "W5-mapping-face-count";
            return false;
        }

        var triangles = TriangleCount(mappedMesh);
        if (triangles < 0 || coordinates.Triangles.Count != triangles)
        {
            failure = "W5-mapping-triangle-count";
            return false;
        }

        if (mappedMesh.TextureCoordinates.Count != mappedMesh.Vertices.Count)
        {
            failure = "W5-mapping-uv-count";
            return false;
        }

        return true;
    }

    private static int TriangleCount(Mesh mesh)
    {
        var count = 0;
        for (var index = 0; index < mesh.Faces.Count; index++)
        {
            var face = mesh.Faces[index];
            if (face.IsTriangle)
            {
                count++;
            }
            else if (face.IsQuad)
            {
                count += 2;
            }
            else
            {
                return -1;
            }
        }

        return count;
    }
}

/// <summary>
/// IP07-W9 Local displacement continuity. Smooth keeps the IP-04 native-topology-first behavior: one
/// effective weight per current native topology location and no continuity partitions. Cut consumes only the
/// W4 exact paired-rim operation-local partitions/weights, which split an intentional co-located
/// inside/outside mate into 1/0 while every ordinary copy keeps its single native topology location. A
/// component-complete selected component therefore reaches the same IP-04 primitive at full weight without
/// a fake interface.
/// </summary>
internal static class LocalDisplacement
{
    internal static bool TryApply(
        LocalTopologyHandoff? handoff,
        Mesh? mappedMesh,
        Core.MappedCoordinates? coordinates,
        Core.TextureField? field,
        Core.TextureNeutral neutral,
        double height,
        double width,
        out Mesh? result,
        out CutSidewallReceipt sidewall,
        out string failure)
    {
        result = null;
        sidewall = default;
        failure = string.Empty;
        if (!LocalTopologyHandoffFactory.TryBindCurrentTopologyMapping(handoff, mappedMesh, coordinates,
                out failure))
        {
            return false;
        }

        if (handoff!.Mode == LocalBoundaryMode.Smooth)
        {
            if (handoff.LocalExtraction is null)
            {
                failure = "W9-smooth-facts";
                return false;
            }

            if (!LocalSmooth.TryBuildWeights(mappedMesh!, handoff.LocalExtraction.Value, width,
                    out var weightFacts, out failure) || weightFacts is null)
            {
                return false;
            }

            if (!MeshDisplacement.TryApply(mappedMesh!, coordinates!, field!, neutral, height,
                    weightFacts.EffectiveWeights, null, out result) || result is null)
            {
                failure = "W9-smooth-displacement";
                return false;
            }

            return true;
        }

        if (handoff.CutFacts is null)
        {
            // Component-complete / outside-only Cut: native-topology-first hard 1/0 with no partitions.
            if (handoff.LocalExtraction is null)
            {
                failure = "W9-cut-facts";
                return false;
            }

            if (!LocalHardWeight.TryBuild(mappedMesh!, handoff.LocalExtraction.Value, out var hardWeights,
                    out failure))
            {
                return false;
            }

            if (!MeshDisplacement.TryApply(mappedMesh!, coordinates!, field!, neutral, height,
                    hardWeights, null, out result) || result is null)
            {
                failure = "W9-component-complete-displacement";
                return false;
            }

            return true;
        }

        return LocalCutSidewall.TryBuild(mappedMesh!, coordinates!, field!, neutral, height,
            handoff.AbsoluteTolerance, handoff.CutFacts, out result, out sidewall, out failure);
    }
}

/// <summary>
/// IP07-W9 native-topology-first hard membership weight for a Cut op with no interface: every current
/// native topology location is shared by all its actual copies, inside is full weight and outside is zero.
/// It introduces no continuity partitions, no sidecar and no persistent identity.
/// </summary>
internal static class LocalHardWeight
{
    internal static bool TryBuild(
        Mesh mesh,
        LocalInterfaceExtraction extraction,
        out double[] weights,
        out string failure)
    {
        weights = Array.Empty<double>();
        failure = string.Empty;
        var membership = extraction.FreshRegion.FaceMembership;
        var faceCount = mesh.Faces.Count;
        if (membership is null || membership.Count != faceCount)
        {
            failure = "W9-hard-membership";
            return false;
        }

        var topologyCount = mesh.TopologyVertices.Count;
        weights = new double[topologyCount];
        var assigned = new bool[topologyCount];
        for (var face = 0; face < faceCount; face++)
        {
            var role = membership[face];
            if (role != RegionMembership.Inside && role != RegionMembership.Outside)
            {
                failure = "W9-hard-role:" + face;
                return false;
            }

            var value = role == RegionMembership.Inside ? 1.0 : 0.0;
            var meshFace = mesh.Faces[face];
            var actual = meshFace.IsQuad
                ? new[] { meshFace.A, meshFace.B, meshFace.C, meshFace.D }
                : new[] { meshFace.A, meshFace.B, meshFace.C };
            for (var corner = 0; corner < actual.Length; corner++)
            {
                var topology = mesh.TopologyVertices.TopologyVertexIndex(actual[corner]);
                if (topology < 0)
                {
                    failure = "W9-hard-topology:" + face;
                    return false;
                }

                if (!assigned[topology])
                {
                    weights[topology] = value;
                    assigned[topology] = true;
                }
                else if (weights[topology] != value)
                {
                    failure = "W9-hard-weight-conflict:" + topology;
                    return false;
                }
            }
        }

        for (var topology = 0; topology < topologyCount; topology++)
        {
            if (!assigned[topology])
            {
                failure = "W9-hard-unassigned:" + topology;
                return false;
            }
        }

        return true;
    }
}

/// <summary>
/// IP07-W10 structural receipt for the final Local candidate. Self-intersection is explicitly recorded as
/// NOT checked and NOT qualified because the IP-07 Owner has not yet qualified the native checker for the
/// named classes; no global self-intersection claim is implied by a successful structural proof.
/// </summary>
internal sealed class LocalStructuralReceipt
{
    internal LocalStructuralReceipt(
        int faceCount,
        int vertexCount,
        int edgeCount,
        int componentCount,
        int nakedEdgeCount,
        int boundaryLoopCount,
        bool closedOutput,
        int[] componentChiBefore,
        int[] componentChiAfter,
        int[] componentBoundaryLoopsBefore,
        int[] componentBoundaryLoopsAfter,
        bool nativeIncidenceProven,
        bool vertexLinkProven,
        bool shellOneToOneProven,
        bool eulerConserved,
        bool boundaryLoopsConserved,
        bool selfIntersectionChecked,
        bool selfIntersectionQualified)
    {
        FaceCount = faceCount;
        VertexCount = vertexCount;
        EdgeCount = edgeCount;
        ComponentCount = componentCount;
        NakedEdgeCount = nakedEdgeCount;
        BoundaryLoopCount = boundaryLoopCount;
        ClosedOutput = closedOutput;
        ComponentChiBefore = componentChiBefore;
        ComponentChiAfter = componentChiAfter;
        ComponentBoundaryLoopsBefore = componentBoundaryLoopsBefore;
        ComponentBoundaryLoopsAfter = componentBoundaryLoopsAfter;
        NativeIncidenceProven = nativeIncidenceProven;
        VertexLinkProven = vertexLinkProven;
        ShellOneToOneProven = shellOneToOneProven;
        EulerConserved = eulerConserved;
        BoundaryLoopsConserved = boundaryLoopsConserved;
        SelfIntersectionChecked = selfIntersectionChecked;
        SelfIntersectionQualified = selfIntersectionQualified;
    }

    internal int FaceCount { get; }

    internal int VertexCount { get; }

    internal int EdgeCount { get; }

    internal int ComponentCount { get; }

    internal int NakedEdgeCount { get; }

    internal int BoundaryLoopCount { get; }

    internal bool ClosedOutput { get; }

    internal int[] ComponentChiBefore { get; }

    internal int[] ComponentChiAfter { get; }

    internal int[] ComponentBoundaryLoopsBefore { get; }

    internal int[] ComponentBoundaryLoopsAfter { get; }

    internal bool NativeIncidenceProven { get; }

    internal bool VertexLinkProven { get; }

    internal bool ShellOneToOneProven { get; }

    internal bool EulerConserved { get; }

    internal bool BoundaryLoopsConserved { get; }

    internal bool SelfIntersectionChecked { get; }

    internal bool SelfIntersectionQualified { get; }

    internal bool Ip01ValidationReused { get; private set; }

    internal void MarkIp01ValidationReused() => Ip01ValidationReused = true;
}

/// <summary>
/// IP07-W10 structural validation. It proves the actual native edge incidence, the single-fan vertex link,
/// per-source Shell 1:1, the Euler characteristic and the open boundary loops on the real final Mesh, then
/// reuses the existing IP-01 <see cref="GeometrySourcePreparer.ValidateWorkingMesh"/>. Success returns the
/// one complete candidate; any structural failure leaves no partial result. Global self-intersection stays
/// explicitly unclaimed until the IP-07 Owner qualifies the native checker.
/// </summary>
internal static class LocalStructuralValidation
{
    internal static bool TryValidateNativeStructure(
        Mesh? before,
        Mesh? after,
        IReadOnlyList<int>? afterFaceSourceFace,
        GeometryExpectation expectation,
        out LocalStructuralReceipt? receipt,
        out string failure)
    {
        receipt = null;
        failure = string.Empty;
        if (before is null || after is null || before.Faces.Count == 0 || after.Faces.Count == 0 ||
            !before.IsValid || !after.IsValid)
        {
            failure = "W10-mesh-invalid";
            return false;
        }

        if (!TryBuildProvenance(before.Faces.Count, after.Faces.Count, afterFaceSourceFace,
                out var provenance, out failure))
        {
            return false;
        }

        if (!TryValidateFaceAreas(after, out failure))
        {
            return false;
        }

        if (!TryBuildComponents(before, out var beforeComponentByFace, out var beforeComponentCount,
                out failure) ||
            !TryBuildComponents(after, out var afterComponentByFace, out var afterComponentCount,
                out failure))
        {
            return false;
        }

        if (afterComponentCount != beforeComponentCount)
        {
            failure = "W10-shell-count:" + afterComponentCount + "!=" + beforeComponentCount;
            return false;
        }

        var labelByAfterComponent = new int[afterComponentCount];
        for (var index = 0; index < labelByAfterComponent.Length; index++)
        {
            labelByAfterComponent[index] = -1;
        }

        for (var face = 0; face < after.Faces.Count; face++)
        {
            var source = provenance[face];
            if (source < 0)
            {
                // A wall/derived face has no source Face; its source component is proven through connectivity.
                continue;
            }

            var label = beforeComponentByFace[source];
            var component = afterComponentByFace[face];
            if (labelByAfterComponent[component] < 0)
            {
                labelByAfterComponent[component] = label;
            }
            else if (labelByAfterComponent[component] != label)
            {
                failure = "W10-cross-source-bridge:" + component;
                return false;
            }
        }

        var labelSeen = new bool[beforeComponentCount];
        for (var component = 0; component < afterComponentCount; component++)
        {
            var label = labelByAfterComponent[component];
            if (label < 0 || label >= beforeComponentCount || labelSeen[label])
            {
                failure = "W10-shell-one-to-one:" + component;
                return false;
            }

            labelSeen[label] = true;
        }

        if (!TryValidateNativeIncidence(after, expectation, out failure) ||
            !TryValidateVertexLinks(after, out failure))
        {
            return false;
        }

        if (!TryComponentStats(before, beforeComponentByFace, beforeComponentCount,
                out var chiBefore, out var loopsBefore, out _, out failure) ||
            !TryComponentStats(after, afterComponentByFace, afterComponentCount,
                out var chiAfterByComponent, out var loopsAfterByComponent, out var nakedEdgeCount,
                out failure))
        {
            return false;
        }

        var chiAfter = new int[beforeComponentCount];
        var loopsAfter = new int[beforeComponentCount];
        for (var component = 0; component < afterComponentCount; component++)
        {
            var label = labelByAfterComponent[component];
            chiAfter[label] = chiAfterByComponent[component];
            loopsAfter[label] = loopsAfterByComponent[component];
        }

        var boundaryLoopCount = 0;
        for (var label = 0; label < beforeComponentCount; label++)
        {
            if (chiBefore[label] != chiAfter[label])
            {
                failure = "W10-euler:" + label + ":" + chiBefore[label] + "!=" + chiAfter[label];
                return false;
            }

            if (loopsBefore[label] != loopsAfter[label])
            {
                failure = "W10-boundary-loop:" + label + ":" + loopsBefore[label] + "!=" + loopsAfter[label];
                return false;
            }

            boundaryLoopCount += loopsAfter[label];
        }

        receipt = new LocalStructuralReceipt(after.Faces.Count, after.TopologyVertices.Count,
            after.TopologyEdges.Count, afterComponentCount, nakedEdgeCount, boundaryLoopCount,
            after.IsClosed, chiBefore, chiAfter, loopsBefore, loopsAfter,
            true, true, true, true, true, false, false);
        return true;
    }

    internal static bool TryValidate(
        Mesh? before,
        Mesh? after,
        IReadOnlyList<int>? afterFaceSourceFace,
        GeometryItemIdentity identity,
        GeometrySourceKind sourceKind,
        GeometryExpectation expectation,
        GeometryDocumentSettings settings,
        out LocalStructuralReceipt? receipt,
        out string failure)
    {
        receipt = null;
        if (!TryValidateNativeStructure(before, after, afterFaceSourceFace, expectation, out receipt,
                out failure) || receipt is null)
        {
            return false;
        }

        var outcome = GeometrySourcePreparer.ValidateWorkingMesh(identity, sourceKind, expectation, settings,
            after!, null);
        if (outcome.Prepared is null)
        {
            failure = "W10-ip01-validation:" + (outcome.Failure?.ToString() ?? "unknown");
            receipt = null;
            return false;
        }

        receipt.MarkIp01ValidationReused();
        return true;
    }

    private static bool TryBuildProvenance(
        int beforeFaceCount,
        int afterFaceCount,
        IReadOnlyList<int>? afterFaceSourceFace,
        out int[] provenance,
        out string failure)
    {
        failure = string.Empty;
        if (afterFaceSourceFace is not null)
        {
            if (afterFaceSourceFace.Count != afterFaceCount)
            {
                provenance = Array.Empty<int>();
                failure = "W10-provenance-count";
                return false;
            }

            provenance = new int[afterFaceCount];
            for (var face = 0; face < afterFaceCount; face++)
            {
                var source = afterFaceSourceFace[face];
                if (source >= beforeFaceCount)
                {
                    failure = "W10-provenance-range:" + face;
                    provenance = Array.Empty<int>();
                    return false;
                }

                provenance[face] = source;
            }

            return true;
        }

        // The W4/W6 contract preserves the surface face slots and appends any wall faces after them, so a
        // negative (wall) provenance is the correct default for every appended face.
        provenance = new int[afterFaceCount];
        for (var face = 0; face < afterFaceCount; face++)
        {
            provenance[face] = face < beforeFaceCount ? face : -1;
        }

        return true;
    }

    private static bool TryValidateFaceAreas(Mesh mesh, out string failure)
    {
        failure = string.Empty;
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces[faceIndex];
            var area = face.IsQuad
                ? TriangleArea(mesh, face.A, face.B, face.C) + TriangleArea(mesh, face.A, face.C, face.D)
                : face.IsTriangle
                    ? TriangleArea(mesh, face.A, face.B, face.C)
                    : double.NaN;
            if (!double.IsFinite(area) || area <= 0.0)
            {
                failure = "W10-degenerate-face:" + faceIndex;
                return false;
            }
        }

        return true;
    }

    private static double TriangleArea(Mesh mesh, int a, int b, int c)
    {
        var ab = mesh.Vertices.Point3dAt(b) - mesh.Vertices.Point3dAt(a);
        var ac = mesh.Vertices.Point3dAt(c) - mesh.Vertices.Point3dAt(a);
        return Vector3d.CrossProduct(ab, ac).Length * 0.5;
    }

    private static bool TryBuildComponents(
        Mesh mesh,
        out int[] componentByFace,
        out int componentCount,
        out string failure)
    {
        failure = string.Empty;
        componentByFace = Array.Empty<int>();
        componentCount = 0;
        var faceCount = mesh.Faces.Count;
        var parent = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            parent[face] = face;
        }

        var edges = mesh.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is null)
            {
                continue;
            }

            if (connected.Length > 2)
            {
                failure = "W10-non-manifold-edge:" + edge;
                return false;
            }

            if (connected.Length == 2)
            {
                UnionComponent(parent, connected[0], connected[1]);
            }
        }

        componentByFace = new int[faceCount];
        var indexByRoot = new Dictionary<int, int>();
        for (var face = 0; face < faceCount; face++)
        {
            var root = FindComponent(parent, face);
            if (!indexByRoot.TryGetValue(root, out var index))
            {
                index = componentCount++;
                indexByRoot[root] = index;
            }

            componentByFace[face] = index;
        }

        return true;
    }

    private static bool TryValidateNativeIncidence(
        Mesh mesh,
        GeometryExpectation expectation,
        out string failure)
    {
        failure = string.Empty;
        var edges = mesh.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge, out var orientationMatches);
            if (connected is null || orientationMatches is null ||
                connected.Length != orientationMatches.Length)
            {
                failure = "W10-edge-incidence-null:" + edge;
                return false;
            }

            if (connected.Length == 2)
            {
                if (connected[0] == connected[1])
                {
                    failure = "W10-edge-duplicate-face:" + edge;
                    return false;
                }

                if (orientationMatches[0] == orientationMatches[1])
                {
                    failure = "W10-edge-orientation:" + edge;
                    return false;
                }
            }
            else if (connected.Length == 1)
            {
                if (expectation == GeometryExpectation.Closed)
                {
                    failure = "W10-closed-naked-edge:" + edge;
                    return false;
                }
            }
            else
            {
                failure = "W10-edge-incidence:" + edge + ":" + connected.Length;
                return false;
            }
        }

        return true;
    }

    private static bool TryValidateVertexLinks(Mesh mesh, out string failure)
    {
        failure = string.Empty;
        var topologyCount = mesh.TopologyVertices.Count;
        if (topologyCount == 0)
        {
            failure = "W10-vertex-none";
            return false;
        }

        var linkEdges = new List<(int First, int Second)>[topologyCount];
        var referenced = new bool[topologyCount];
        var nakedIncident = new int[topologyCount];
        var edges = mesh.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is not { Length: 1 })
            {
                continue;
            }

            var ends = edges.GetTopologyVertices(edge);
            nakedIncident[ends.I]++;
            nakedIncident[ends.J]++;
        }

        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces[faceIndex];
            int[] actual;
            if (face.IsTriangle)
            {
                actual = new[] { face.A, face.B, face.C };
            }
            else if (face.IsQuad)
            {
                actual = new[] { face.A, face.B, face.C, face.D };
            }
            else
            {
                failure = "W10-face-kind:" + faceIndex;
                return false;
            }

            var topology = new int[actual.Length];
            for (var corner = 0; corner < actual.Length; corner++)
            {
                var value = mesh.TopologyVertices.TopologyVertexIndex(actual[corner]);
                if (value < 0 || value >= topologyCount)
                {
                    failure = "W10-face-topology-index:" + faceIndex;
                    return false;
                }

                topology[corner] = value;
            }

            for (var first = 0; first < topology.Length; first++)
            {
                for (var second = first + 1; second < topology.Length; second++)
                {
                    if (topology[first] == topology[second])
                    {
                        failure = "W10-face-duplicate-vertex:" + faceIndex;
                        return false;
                    }
                }
            }

            for (var corner = 0; corner < topology.Length; corner++)
            {
                var vertex = topology[corner];
                referenced[vertex] = true;
                var previous = topology[(corner + topology.Length - 1) % topology.Length];
                var next = topology[(corner + 1) % topology.Length];
                linkEdges[vertex] ??= new List<(int, int)>();
                linkEdges[vertex].Add((previous, next));
            }
        }

        for (var vertex = 0; vertex < topologyCount; vertex++)
        {
            if (!referenced[vertex])
            {
                failure = "W10-isolated-vertex:" + vertex;
                return false;
            }

            var links = linkEdges[vertex];
            if (links is null || links.Count == 0)
            {
                failure = "W10-vertex-link-empty:" + vertex;
                return false;
            }

            var degree = new Dictionary<int, int>();
            for (var index = 0; index < links.Count; index++)
            {
                var (first, second) = links[index];
                degree[first] = degree.TryGetValue(first, out var firstDegree) ? firstDegree + 1 : 1;
                degree[second] = degree.TryGetValue(second, out var secondDegree) ? secondDegree + 1 : 1;
            }

            var ones = 0;
            var branched = false;
            foreach (var pair in degree)
            {
                if (pair.Value == 1)
                {
                    ones++;
                }
                else if (pair.Value != 2)
                {
                    branched = true;
                }
            }

            if (branched)
            {
                failure = "W10-vertex-link-branch:" + vertex;
                return false;
            }

            if (nakedIncident[vertex] == 0)
            {
                if (ones != 0)
                {
                    failure = "W10-interior-vertex-link-open:" + vertex;
                    return false;
                }
            }
            else if (nakedIncident[vertex] != 2 || ones != 2)
            {
                failure = "W10-boundary-vertex-link:" + vertex;
                return false;
            }

            if (!HasSingleLinkComponent(degree.Keys, links))
            {
                failure = "W10-vertex-link-disconnected:" + vertex;
                return false;
            }
        }

        return true;
    }

    private static bool HasSingleLinkComponent(
        IEnumerable<int> nodes,
        List<(int First, int Second)> links)
    {
        var parent = new Dictionary<int, int>();

        int Find(int node)
        {
            var root = node;
            while (parent[root] != root)
            {
                root = parent[root];
            }

            while (parent[node] != root)
            {
                var next = parent[node];
                parent[node] = root;
                node = next;
            }

            return root;
        }

        foreach (var node in nodes)
        {
            if (!parent.ContainsKey(node))
            {
                parent[node] = node;
            }
        }

        for (var index = 0; index < links.Count; index++)
        {
            var first = Find(links[index].First);
            var second = Find(links[index].Second);
            if (first != second)
            {
                parent[second] = first;
            }
        }

        var expected = -1;
        foreach (var node in parent.Keys)
        {
            var root = Find(node);
            if (expected < 0)
            {
                expected = root;
            }
            else if (expected != root)
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryComponentStats(
        Mesh mesh,
        int[] componentByFace,
        int componentCount,
        out int[] chi,
        out int[] boundaryLoops,
        out int nakedEdgeCount,
        out string failure)
    {
        chi = new int[componentCount];
        boundaryLoops = new int[componentCount];
        nakedEdgeCount = 0;
        failure = string.Empty;

        var faceCount = new int[componentCount];
        var vertices = new HashSet<int>[componentCount];
        var edgeSets = new HashSet<int>[componentCount];
        var nakedEdges = new List<int>[componentCount];
        for (var component = 0; component < componentCount; component++)
        {
            vertices[component] = new HashSet<int>();
            edgeSets[component] = new HashSet<int>();
            nakedEdges[component] = new List<int>();
        }

        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            var component = componentByFace[face];
            faceCount[component]++;
            var meshFace = mesh.Faces[face];
            var actual = meshFace.IsQuad
                ? new[] { meshFace.A, meshFace.B, meshFace.C, meshFace.D }
                : new[] { meshFace.A, meshFace.B, meshFace.C };
            for (var corner = 0; corner < actual.Length; corner++)
            {
                var topology = mesh.TopologyVertices.TopologyVertexIndex(actual[corner]);
                if (topology < 0)
                {
                    failure = "W10-component-topology:" + face;
                    return false;
                }

                vertices[component].Add(topology);
            }
        }

        var edges = mesh.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is null || connected.Length == 0)
            {
                failure = "W10-edge-without-face:" + edge;
                return false;
            }

            for (var index = 0; index < connected.Length; index++)
            {
                edgeSets[componentByFace[connected[index]]].Add(edge);
            }

            if (connected.Length == 1)
            {
                nakedEdgeCount++;
                nakedEdges[componentByFace[connected[0]]].Add(edge);
            }
        }

        for (var component = 0; component < componentCount; component++)
        {
            chi[component] = vertices[component].Count - edgeSets[component].Count + faceCount[component];
            if (!TryCountBoundaryLoops(mesh, nakedEdges[component], out boundaryLoops[component], out failure))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryCountBoundaryLoops(
        Mesh mesh,
        List<int> nakedEdges,
        out int loopCount,
        out string failure)
    {
        loopCount = 0;
        failure = string.Empty;
        if (nakedEdges.Count == 0)
        {
            return true;
        }

        var adjacency = new Dictionary<int, List<int>>();
        var edges = mesh.TopologyEdges;
        for (var index = 0; index < nakedEdges.Count; index++)
        {
            var ends = edges.GetTopologyVertices(nakedEdges[index]);
            AddNeighbour(adjacency, ends.I, ends.J);
            AddNeighbour(adjacency, ends.J, ends.I);
        }

        var visited = new HashSet<int>();
        foreach (var pair in adjacency)
        {
            if (pair.Value.Count != 2)
            {
                failure = "W10-boundary-vertex-degree:" + pair.Key;
                return false;
            }

            if (visited.Contains(pair.Key))
            {
                continue;
            }

            var start = pair.Key;
            var current = start;
            var previous = -1;
            var guard = 0;
            while (true)
            {
                visited.Add(current);
                var neighbours = adjacency[current];
                var next = neighbours[0] == previous ? neighbours[1] : neighbours[0];
                previous = current;
                current = next;
                guard++;
                if (current == start)
                {
                    break;
                }

                if (guard > adjacency.Count)
                {
                    failure = "W10-boundary-loop-walk:" + start;
                    return false;
                }
            }

            loopCount++;
        }

        return true;
    }

    private static void AddNeighbour(Dictionary<int, List<int>> adjacency, int from, int to)
    {
        if (!adjacency.TryGetValue(from, out var list))
        {
            list = new List<int>();
            adjacency[from] = list;
        }

        list.Add(to);
    }

    private static int FindComponent(int[] parent, int face)
    {
        var root = face;
        while (parent[root] != root)
        {
            root = parent[root];
        }

        while (parent[face] != root)
        {
            var next = parent[face];
            parent[face] = root;
            face = next;
        }

        return root;
    }

    private static void UnionComponent(int[] parent, int first, int second)
    {
        var firstRoot = FindComponent(parent, first);
        var secondRoot = FindComponent(parent, second);
        if (firstRoot != secondRoot)
        {
            parent[secondRoot] = firstRoot;
        }
    }
}

using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Evaluates per-corner SOURCE_BREP normals for subdivided Whole observation snapshots.</summary>
internal static class SourceNormalObservationEvaluator
{
    internal static WholeComputeNormalSnapshot EvaluateSourceNormalsCore(
        ObservationMeshData current,
        ObservationMeshData original,
        IReadOnlyList<int> currentSourceFaceByFace,
        IReadOnlyList<GeometrySourceSide> currentSourceSideByFace,
        IReadOnlyList<Point2d> currentSourceUvByVertex,
        IReadOnlyList<int> originalSourceFaceByFace,
        IReadOnlyList<GeometrySourceSide> originalSourceSideByFace,
        IReadOnlyList<Point2d> originalUvByVertex,
        W5RefinementBirth birth,
        double correspondenceTolerance,
        WholeComputeObservationBuilder.TryProjectNativeChartDelegate tryProjectNativeChart,
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate tryEvaluateNative,
        Point3d[]? preDisplacementVertices = null)
    {
        bool hasOriginalFaces = birth.OriginalFaceByCurrentFace.Length == current.FaceCount;
        if (birth.OriginalFaceByCurrentFace.Length != 0 && !hasOriginalFaces)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record does not cover every current face.");
        }

        if (birth.SourceFaceByCurrentFace.Length != current.FaceCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record does not carry a source face index for every current face.");
        }

        if (currentSourceFaceByFace.Count != current.FaceCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The current source map does not describe every current face.");
        }

        bool usesAnyOriginalFace = false;
        if (hasOriginalFaces)
        {
            for (int f = 0; f < current.FaceCount; f++)
            {
                if (birth.OriginalFaceByCurrentFace[f] >= 0)
                {
                    usesAnyOriginalFace = true;
                    break;
                }
            }
        }

        if (usesAnyOriginalFace &&
            (originalSourceFaceByFace.Count != original.FaceCount ||
             originalUvByVertex.Count != original.VertexCount))
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The original source map does not describe the prepared original Mesh.");
        }

        long expectedLambdaLength =
            (long)current.FaceCount * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents;
        if (usesAnyOriginalFace)
        {
            if (birth.LambdaFlatByCurrentFaceCorner.Length != expectedLambdaLength)
            {
                return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record lambda array does not match the current face count.");
            }
        }
        else if (birth.LambdaFlatByCurrentFaceCorner.Length != 0 &&
                 birth.LambdaFlatByCurrentFaceCorner.Length != expectedLambdaLength)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record lambda array does not match the current face count.");
        }

        if (preDisplacementVertices is not null && preDisplacementVertices.Length != current.VertexCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The pre-displacement vertex array does not match the current vertex count.");
        }

        bool hasOriginalSides = usesAnyOriginalFace && originalSourceSideByFace.Count == original.FaceCount;
        if (birth.SourceSideByCurrentFace is { Length: > 0 } birthSides && birthSides.Length != current.FaceCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record source sides do not match the current face count.");
        }

        if (currentSourceSideByFace.Count > 0 && currentSourceSideByFace.Count != current.FaceCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The current source map source sides do not match the current face count.");
        }

        if (birth.SourceUvByCurrentVertex is { } birthUvs && birthUvs.Length != current.VertexCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The birth record source UVs do not match the current vertex count.");
        }

        if (currentSourceUvByVertex.Count > 0 && currentSourceUvByVertex.Count != current.VertexCount)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The current source map UVs do not match the current vertex count.");
        }

        if (!double.IsFinite(correspondenceTolerance) || correspondenceTolerance < 0.0)
        {
            return WholeComputeObservationBuilder.UnmeasuredNormals("The source correspondence tolerance is invalid.");
        }

        int cornerCount = 0;
        for (int faceIndex = 0; faceIndex < current.FaceCount; faceIndex++)
        {
            cornerCount += current.FaceIsQuad[faceIndex] ? 4 : 3;
        }

        static bool IsValidSide(GeometrySourceSide side) =>
            side is GeometrySourceSide.Surface or GeometrySourceSide.Front or GeometrySourceSide.Back;

        bool TryResolveNativeSide(int faceIndex, out GeometrySourceSide side, out string? error)
        {
            side = default;
            error = null;
            GeometrySourceSide? birthSide = birth.SourceSideByCurrentFace is { Length: > 0 } bs
                ? bs[faceIndex]
                : null;
            GeometrySourceSide? mapSide = currentSourceSideByFace.Count == current.FaceCount
                ? currentSourceSideByFace[faceIndex]
                : null;
            if (birthSide is { } bsVal && mapSide is { } msVal && bsVal != msVal)
            {
                error = "Current face " + faceIndex + " birth source side disagrees with current source map.";
                return false;
            }

            GeometrySourceSide? candidate = birthSide ?? mapSide;
            if (candidate is not { } valid || !IsValidSide(valid))
            {
                error = "Current face " + faceIndex + " has no valid native source side for cross-M0 evaluation.";
                return false;
            }

            side = valid;
            return true;
        }

        bool TryResolveVertexChart(int faceIndex, int corner, int cornerVertex, out Point2d? vertexChart, out string? error)
        {
            error = null;
            vertexChart = birth.SourceUvByCurrentVertex is { } birthCharts
                ? birthCharts[cornerVertex]
                : null;
            if (currentSourceUvByVertex.Count == current.VertexCount)
            {
                Point2d mapUv = currentSourceUvByVertex[cornerVertex];
                if (!double.IsFinite(mapUv.X) || !double.IsFinite(mapUv.Y))
                {
                    error = "Current face " + faceIndex + " corner " + corner + " vertex " + cornerVertex +
                            " carries a non-finite source UV in the current source map.";
                    return false;
                }

                if (vertexChart is { } bc)
                {
                    if (Math.Abs(mapUv.X - bc.X) > 1e-12 || Math.Abs(mapUv.Y - bc.Y) > 1e-12)
                    {
                        error = "Current face " + faceIndex + " corner " + corner + " vertex " + cornerVertex +
                                " source UV disagrees between birth record and current source map.";
                        return false;
                    }
                }
                else
                {
                    vertexChart = mapUv;
                }
            }

            if (vertexChart is { } vc && (!double.IsFinite(vc.X) || !double.IsFinite(vc.Y)))
            {
                error = "Current face " + faceIndex + " corner " + corner + " vertex " + cornerVertex +
                        " carries a non-finite birth source UV.";
                return false;
            }

            return true;
        }

        List<(int SourceFace, GeometrySourceSide Side)>[]? incidentNativeDomainsByVertex = null;

        void EnsureIncidentNativeDomainLookup()
        {
            if (incidentNativeDomainsByVertex is not null)
            {
                return;
            }

            incidentNativeDomainsByVertex = new List<(int SourceFace, GeometrySourceSide Side)>[current.VertexCount];
            for (int f = 0; f < current.FaceCount; f++)
            {
                int cornersInFace = current.FaceIsQuad[f] ? 4 : 3;
                int sf = birth.SourceFaceByCurrentFace[f];
                int origF = hasOriginalFaces ? birth.OriginalFaceByCurrentFace[f] : -1;
                GeometrySourceSide ss;
                if (birth.SourceSideByCurrentFace is { Length: > 0 } bs && f < bs.Length)
                {
                    ss = bs[f];
                }
                else if (currentSourceSideByFace.Count == current.FaceCount)
                {
                    ss = currentSourceSideByFace[f];
                }
                else if (hasOriginalSides && origF >= 0 && origF < originalSourceSideByFace.Count)
                {
                    ss = originalSourceSideByFace[origF];
                }
                else
                {
                    ss = GeometrySourceSide.Surface;
                }

                var domainKey = (sf, ss);
                int fOffset = f * 4;
                for (int c = 0; c < cornersInFace; c++)
                {
                    int v = current.FaceCornersFlat[fOffset + c];
                    if (v < 0 || v >= current.VertexCount)
                    {
                        continue;
                    }

                    List<(int SourceFace, GeometrySourceSide Side)>? list = incidentNativeDomainsByVertex[v];
                    if (list is null)
                    {
                        list = new List<(int SourceFace, GeometrySourceSide Side)>(2);
                        incidentNativeDomainsByVertex[v] = list;
                    }

                    if (!list.Contains(domainKey))
                    {
                        list.Add(domainKey);
                    }
                }
            }
        }

        var values = new Vector3d[cornerCount];
        int written = 0;
        for (int faceIndex = 0; faceIndex < current.FaceCount; faceIndex++)
        {
            int corners = current.FaceIsQuad[faceIndex] ? 4 : 3;
            int curOffset = faceIndex * 4;
            int nativeFace = birth.SourceFaceByCurrentFace[faceIndex];
            if (nativeFace < 0 || currentSourceFaceByFace[faceIndex] != nativeFace)
            {
                return WholeComputeObservationBuilder.UnmeasuredNormals(
                    "Current face " + faceIndex + " source face index disagrees with current source map.");
            }

            int originalFace = hasOriginalFaces ? birth.OriginalFaceByCurrentFace[faceIndex] : -1;
            if (originalFace < 0)
            {
                // Native-direct cross-M0 path: no M0 PreparedFace ID or Lambda required; every corner proves
                // direct native (NativeFace, Side, UV) correspondence against pre-displacement vertices.
                if (preDisplacementVertices is null)
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Cross-M0 native source correspondence requires pre-displacement vertex coordinates.");
                }

                if (!TryResolveNativeSide(faceIndex, out GeometrySourceSide nativeSide, out string? sideError))
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(sideError!);
                }

                for (int corner = 0; corner < corners; corner++)
                {
                    int cornerVertex = current.FaceCornersFlat[curOffset + corner];
                    if (cornerVertex < 0 || cornerVertex >= current.VertexCount)
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " vertex index " + cornerVertex +
                            " is out of range.");
                    }

                    if (!TryResolveVertexChart(faceIndex, corner, cornerVertex, out Point2d? resolvedChart, out string? uvError))
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(uvError!);
                    }

                    if (resolvedChart is not { } vc)
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " vertex " + cornerVertex +
                            " has no source UV for cross-M0 native evaluation.");
                    }

                    if (!tryProjectNativeChart(nativeFace, vc, out Point2d chart) ||
                        !tryEvaluateNative(nativeFace, nativeSide, chart, out GeometrySourceEvaluation evaluation) ||
                        !WholeComputeObservationBuilder.IsFinitePoint(evaluation.Point) ||
                        !WholeComputeObservationBuilder.IsFiniteNonzero(evaluation.Normal) ||
                        evaluation.SourceFaceIndex != nativeFace ||
                        evaluation.Side != nativeSide)
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " could not be evaluated on native source face " +
                            nativeFace + " / side " + nativeSide + " at chart (" + vc.X + ", " + vc.Y + ").");
                    }

                    double worldGap = evaluation.Point.DistanceTo(preDisplacementVertices[cornerVertex]);
                    if (!double.IsFinite(worldGap) || worldGap > correspondenceTolerance)
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " vertex " + cornerVertex +
                            " source point disagrees with its pre-displacement position: " + worldGap + " mm apart.");
                    }

                    values[written++] = evaluation.Normal;
                }

                continue;
            }

            if (originalFace >= original.FaceCount)
            {
                return WholeComputeObservationBuilder.UnmeasuredNormals("Current face " + faceIndex + " has no original face.");
            }

            int expectedSourceFace = originalSourceFaceByFace[originalFace];
            if (nativeFace != expectedSourceFace)
            {
                return WholeComputeObservationBuilder.UnmeasuredNormals(
                    "Current face " + faceIndex + " source face index disagrees with original face " +
                    originalFace + ".");
            }

            GeometrySourceSide expectedSide = hasOriginalSides
                ? originalSourceSideByFace[originalFace]
                : GeometrySourceSide.Surface;
            if (hasOriginalSides)
            {
                if (birth.SourceSideByCurrentFace is { Length: > 0 } bSides && bSides[faceIndex] != expectedSide)
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " birth source side disagrees with original face " +
                        originalFace + ".");
                }

                if (currentSourceSideByFace.Count == current.FaceCount &&
                    currentSourceSideByFace[faceIndex] != expectedSide)
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " map source side disagrees with original face " +
                        originalFace + ".");
                }
            }

            int origOffset = originalFace * 4;
            int originalCornerCount = original.FaceIsQuad[originalFace] ? 4 : 3;

            for (int corner = 0; corner < corners; corner++)
            {
                int cornerVertex = current.FaceCornersFlat[curOffset + corner];
                if (cornerVertex < 0 || cornerVertex >= current.VertexCount)
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " corner " + corner + " vertex index " + cornerVertex +
                        " is out of range.");
                }

                int offset = ((faceIndex * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                double lambdaTotal = 0.0;
                double chartU = 0.0;
                double chartV = 0.0;
                double chordX = 0.0;
                double chordY = 0.0;
                double chordZ = 0.0;
                for (int component = 0; component < originalCornerCount; component++)
                {
                    double lambda = birth.LambdaFlatByCurrentFaceCorner[offset + component];
                    if (!double.IsFinite(lambda))
                    {
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " carries a non-finite source weight.");
                    }

                    lambdaTotal += lambda;
                    if (lambda == 0.0)
                    {
                        continue;
                    }

                    int originalVertex = original.FaceCornersFlat[origOffset + component];
                    if (originalVertex < 0 || originalVertex >= original.VertexCount)
                    {
                        if (Math.Abs(lambda) > 1e-9)
                        {
                            return WholeComputeObservationBuilder.UnmeasuredNormals(
                                "Current face " + faceIndex + " has weight on a corner the original facet does not have.");
                        }

                        continue;
                    }

                    Point2d sourceChart = originalUvByVertex[originalVertex];
                    chartU += lambda * sourceChart.X;
                    chartV += lambda * sourceChart.Y;
                    Point3d origPt = original.Vertices[originalVertex];
                    chordX += lambda * origPt.X;
                    chordY += lambda * origPt.Y;
                    chordZ += lambda * origPt.Z;
                }

                // Refuse rather than renormalise: a weight vector that does not sum to one means the birth record is not
                // describing this corner, and dividing by its own total would turn that into a plausible-looking chart
                // published as OBSERVED.
                if (Math.Abs(lambdaTotal - 1.0) > WholeComputeObservationBuilder.LambdaTotalEnvelope)
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " corner " + corner + " carries source weights summing to " +
                        lambdaTotal + " instead of 1; raw row = [" +
                        birth.LambdaFlatByCurrentFaceCorner[offset] + ", " +
                        birth.LambdaFlatByCurrentFaceCorner[offset + 1] + ", " +
                        birth.LambdaFlatByCurrentFaceCorner[offset + 2] + ", " +
                        birth.LambdaFlatByCurrentFaceCorner[offset + 3] + "] for " + originalCornerCount +
                        " original corners.");
                }

                if (!tryProjectNativeChart(expectedSourceFace, new Point2d(chartU, chartV), out Point2d chart))
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " corner " + corner + " blends to chart (" + chartU + ", " +
                        chartV + ") which is outside the original face " + originalFace + " parameter region.");
                }

                if (!tryEvaluateNative(expectedSourceFace, expectedSide, chart, out GeometrySourceEvaluation evaluation) ||
                    !WholeComputeObservationBuilder.IsFinitePoint(evaluation.Point) ||
                    !WholeComputeObservationBuilder.IsFiniteNonzero(evaluation.Normal))
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " corner " + corner + " could not be evaluated on the " +
                        "original surface face " + originalFace + " at chart (" + chart.X + ", " + chart.Y +
                        ") with " + originalCornerCount + " original corners.");
                }

                if (evaluation.SourceFaceIndex != expectedSourceFace ||
                    (hasOriginalSides && evaluation.Side != expectedSide))
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(
                        "Current face " + faceIndex + " corner " + corner + " evaluated on unexpected source face " +
                        evaluation.SourceFaceIndex + " / side " + evaluation.Side + ".");
                }

                bool isPlaced = birth.SourcePlacedByCurrentVertex is { } placed &&
                                placed.Length > cornerVertex && placed[cornerVertex];
                Point3d preDispPoint = default;
                bool hasPreDisp = preDisplacementVertices is not null;
                if (hasPreDisp)
                {
                    preDispPoint = preDisplacementVertices![cornerVertex];
                    if (isPlaced)
                    {
                        double worldGap = evaluation.Point.DistanceTo(preDispPoint);
                        if (!double.IsFinite(worldGap) || worldGap > correspondenceTolerance)
                        {
                            return WholeComputeObservationBuilder.UnmeasuredNormals(
                                "Current face " + faceIndex + " corner " + corner + " placed vertex " + cornerVertex +
                                " source point disagrees with its pre-displacement position: " + worldGap + " mm apart.");
                        }
                    }
                    else
                    {
                        var expectedChord = new Point3d(chordX, chordY, chordZ);
                        double chordGap = expectedChord.DistanceTo(preDispPoint);
                        if (!double.IsFinite(chordGap) || chordGap > correspondenceTolerance)
                        {
                            return WholeComputeObservationBuilder.UnmeasuredNormals(
                                "Current face " + faceIndex + " corner " + corner + " inherited vertex " + cornerVertex +
                                " chord position disagrees with its pre-displacement position: " + chordGap + " mm apart.");
                        }
                    }
                }

                if (!TryResolveVertexChart(faceIndex, corner, cornerVertex, out Point2d? vertexChart, out string? uvError))
                {
                    return WholeComputeObservationBuilder.UnmeasuredNormals(uvError!);
                }

                if (vertexChart is { } vc)
                {
                    GeometrySourceEvaluation birthEvaluation = default;
                    bool birthEvalOk = tryProjectNativeChart(expectedSourceFace, vc, out Point2d projectedVc) &&
                                       tryEvaluateNative(expectedSourceFace, expectedSide, projectedVc, out birthEvaluation) &&
                                       WholeComputeObservationBuilder.IsFinitePoint(birthEvaluation.Point);
                    bool matched = birthEvalOk &&
                                   birthEvaluation.Point.DistanceTo(evaluation.Point) <= correspondenceTolerance;
                    double failedGap = double.NaN;
                    if (!matched)
                    {
                        if (birthEvalOk)
                        {
                            failedGap = birthEvaluation.Point.DistanceTo(evaluation.Point);
                        }

                        EnsureIncidentNativeDomainLookup();
                        List<(int SourceFace, GeometrySourceSide Side)>? incidentDomains =
                            incidentNativeDomainsByVertex![cornerVertex];
                        if (incidentDomains is not null)
                        {
                            for (int sIdx = 0; sIdx < incidentDomains.Count; sIdx++)
                            {
                                (int incidentSourceFace, GeometrySourceSide incidentSide) = incidentDomains[sIdx];
                                if (incidentSourceFace == expectedSourceFace && incidentSide == expectedSide)
                                {
                                    continue;
                                }

                                if (tryProjectNativeChart(incidentSourceFace, vc, out Point2d incidentProjectedVc) &&
                                    tryEvaluateNative(incidentSourceFace, incidentSide, incidentProjectedVc,
                                        out GeometrySourceEvaluation incidentEval) &&
                                    WholeComputeObservationBuilder.IsFinitePoint(incidentEval.Point) &&
                                    incidentEval.SourceFaceIndex == incidentSourceFace &&
                                    incidentEval.Side == incidentSide &&
                                    incidentEval.Point.DistanceTo(evaluation.Point) <= correspondenceTolerance &&
                                    (!hasPreDisp || !isPlaced || incidentEval.Point.DistanceTo(preDispPoint) <= correspondenceTolerance))
                                {
                                    matched = true;
                                    break;
                                }
                            }
                        }
                    }

                    if (!matched)
                    {
                        string detail = double.IsFinite(failedGap)
                            ? failedGap + " mm apart."
                            : "birth chart does not evaluate on any matching incident source face.";
                        return WholeComputeObservationBuilder.UnmeasuredNormals(
                            "Current face " + faceIndex + " corner " + corner + " (vertex " + cornerVertex +
                            ", original face " + originalFace + ") weights describe a different original surface " +
                            "point than its recorded source chart: " + detail);
                    }
                }

                values[written++] = evaluation.Normal;
            }
        }

        return new WholeComputeNormalSnapshot(
            WholeComputeObservationStatus.OBSERVED,
            WholeComputeNormalProvenance.SOURCE_BREP,
            "SOURCE_BREP normals evaluated on the original surface per face corner at each corner's own source chart.",
            Array.AsReadOnly(values));
    }

}

using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Source birth lineage validation core.</summary>
internal static class DisplaceBirthValidator
{
    internal static bool TryValidateBirthCore(
        ObservationMeshData originalMesh,
        ObservationMeshData currentMesh,
        W5RefinementBirth birth,
        IReadOnlyList<int> originalSourceFaceByFace,
        IReadOnlyList<GeometrySourceSide> originalSourceSideByFace,
        IReadOnlyList<Point2d> originalUvByVertex,
        double numericalMargin,
        WholeComputeObservationBuilder.TryProjectNativeChartDelegate? tryProjectNativeChart,
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate? tryEvaluateNative,
        bool requiresSourceProvenance = false,
        W5PlanningDiagnostic? diagnostic = null,
        bool allowCollinearBoundaryMerge = false)
    {
        bool Reject(string clause)
        {
            diagnostic?.Record("TryValidateBirth precondition clause failed: " + clause);
            return false;
        }

        bool RejectCheck(string check)
        {
            diagnostic?.Record("TryValidateBirth check failed: " + check);
            return false;
        }

        if (birth is null)
        {
            return Reject("birth is null");
        }

        if (originalSourceFaceByFace is null)
        {
            return Reject("originalSourceFaceByFace is null");
        }

        if (originalUvByVertex is null)
        {
            return Reject("originalUvByVertex is null");
        }

        if (originalMesh.FaceCount <= 0 || originalMesh.VertexCount <= 0)
        {
            return Reject("originalMesh has no geometry");
        }

        if (currentMesh.FaceCount <= 0 || currentMesh.VertexCount <= 0)
        {
            return Reject("currentMesh has no geometry");
        }

        if (birth.Passes <= 0)
        {
            return Reject("birth.Passes is not greater than zero");
        }

        if (birth.OriginalFaceCount != originalMesh.FaceCount)
        {
            return Reject("birth.OriginalFaceCount differs from originalMesh.FaceCount");
        }

        bool hasOriginalFaces = birth.OriginalFaceByCurrentFace.Length == currentMesh.FaceCount;
        if (birth.OriginalFaceByCurrentFace.Length != 0 && !hasOriginalFaces)
        {
            return Reject("birth.OriginalFaceByCurrentFace.Length differs from currentMesh.FaceCount");
        }

        if (birth.SourceFaceByCurrentFace.Length != currentMesh.FaceCount)
        {
            return Reject("birth.SourceFaceByCurrentFace.Length differs from currentMesh.FaceCount");
        }

        if (birth.SourceUvByCurrentVertex is not { } sourceUv)
        {
            return Reject("birth.SourceUvByCurrentVertex is null");
        }

        if (sourceUv.Length != currentMesh.VertexCount)
        {
            return Reject("birth.SourceUvByCurrentVertex.Length differs from currentMesh.VertexCount");
        }

        bool hasQuadDiagonals = birth.OriginalQuadDiagonalCornerByFace.Length == originalMesh.FaceCount;
        if (birth.OriginalQuadDiagonalCornerByFace.Length != 0 && !hasQuadDiagonals)
        {
            return Reject("birth.OriginalQuadDiagonalCornerByFace.Length differs from originalMesh.FaceCount");
        }

        long expectedLambdaLength = checked((long)currentMesh.FaceCount * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents);
        bool hasLambda = birth.LambdaFlatByCurrentFaceCorner.Length == expectedLambdaLength;
        if (birth.LambdaFlatByCurrentFaceCorner.Length != 0 && !hasLambda)
        {
            return Reject(
                "birth.LambdaFlatByCurrentFaceCorner.Length differs from currentMesh.FaceCount * " +
                "LambdaStride * LambdaComponents");
        }

        if (birth.SourceSideByCurrentFace is { Length: > 0 } bSidesPre &&
            bSidesPre.Length != currentMesh.FaceCount)
        {
            return Reject("birth.SourceSideByCurrentFace.Length differs from currentMesh.FaceCount");
        }

        if (originalSourceFaceByFace.Count != originalMesh.FaceCount)
        {
            return Reject("originalSourceFaceByFace.Count differs from originalMesh.FaceCount");
        }

        if (originalSourceSideByFace is not null && originalSourceSideByFace.Count > 0 &&
            originalSourceSideByFace.Count != originalMesh.FaceCount)
        {
            return Reject("originalSourceSideByFace.Count differs from originalMesh.FaceCount");
        }

        if (originalUvByVertex.Count != originalMesh.VertexCount)
        {
            return Reject("originalUvByVertex.Count differs from originalMesh.VertexCount");
        }

        if (!double.IsFinite(numericalMargin))
        {
            return Reject("numericalMargin is not finite");
        }

        if (numericalMargin < 0.0)
        {
            return Reject("numericalMargin is negative");
        }

        if (hasQuadDiagonals)
        {
            int[] originalQuadDiagonals = DisplaceBirthSeeding.BuildQuadDiagonals(originalMesh);
            if (!birth.OriginalQuadDiagonalCornerByFace.SequenceEqual(originalQuadDiagonals))
            {
                return RejectCheck(
                    "birth.OriginalQuadDiagonalCornerByFace does not match the frozen original quad diagonal sequence");
            }
        }

        for (int vertex = 0; vertex < sourceUv.Length; vertex++)
        {
            if (!double.IsFinite(sourceUv[vertex].X) || !double.IsFinite(sourceUv[vertex].Y))
            {
                return RejectCheck("a stored source UV coordinate is not finite");
            }
        }

        bool hasOriginalSides = originalSourceSideByFace is { Count: > 0 };
        var origDomains =
            new Dictionary<(int SourceFace, GeometrySourceSide Side), List<NativeDomainUvCoverage.UvTriangle>>();
        var uniqueSideBySourceFace = new Dictionary<int, GeometrySourceSide?>();

        void AddOrigTri(int sourceFace, GeometrySourceSide side, int v0, int v1, int v2)
        {
            var key = (sourceFace, side);
            if (!origDomains.TryGetValue(key, out var list))
            {
                list = new List<NativeDomainUvCoverage.UvTriangle>();
                origDomains.Add(key, list);
            }

            list.Add(new NativeDomainUvCoverage.UvTriangle(v0, v1, v2));
        }

        for (int origFaceIndex = 0; origFaceIndex < originalMesh.FaceCount; origFaceIndex++)
        {
            int origSourceFace = originalSourceFaceByFace[origFaceIndex];
            if (origSourceFace < 0)
            {
                return RejectCheck("an original face carries a negative source face index");
            }

            GeometrySourceSide origSide = hasOriginalSides
                ? originalSourceSideByFace![origFaceIndex]
                : GeometrySourceSide.Front;
            if (!DisplaceBirthSeeding.IsValidBirthSourceSide(origSide))
            {
                return RejectCheck("an original face carries an invalid source side");
            }

            if (!uniqueSideBySourceFace.TryGetValue(origSourceFace, out GeometrySourceSide? trackedSide))
            {
                uniqueSideBySourceFace.Add(origSourceFace, origSide);
            }
            else if (trackedSide is { } existingSide && existingSide != origSide)
            {
                uniqueSideBySourceFace[origSourceFace] = null;
            }

            int fOffset = origFaceIndex * 4;
            int va = originalMesh.FaceCornersFlat[fOffset];
            int vb = originalMesh.FaceCornersFlat[fOffset + 1];
            int vc = originalMesh.FaceCornersFlat[fOffset + 2];
            int vd = originalMesh.FaceIsQuad[origFaceIndex] ? originalMesh.FaceCornersFlat[fOffset + 3] : -1;
            if (va < 0 || va >= originalMesh.VertexCount ||
                vb < 0 || vb >= originalMesh.VertexCount ||
                vc < 0 || vc >= originalMesh.VertexCount ||
                (originalMesh.FaceIsQuad[origFaceIndex] && (vd < 0 || vd >= originalMesh.VertexCount)))
            {
                return RejectCheck("an original face references an out-of-range vertex index");
            }

            if (!originalMesh.FaceIsQuad[origFaceIndex])
            {
                AddOrigTri(origSourceFace, origSide, va, vb, vc);
            }
            else
            {
                double ac = DisplaceNativeLineageBuilder.ManagedDistance3dSquared(originalMesh.Vertices[va], originalMesh.Vertices[vc]);
                double bd = DisplaceNativeLineageBuilder.ManagedDistance3dSquared(originalMesh.Vertices[vb], originalMesh.Vertices[vd]);
                if (ac <= bd)
                {
                    AddOrigTri(origSourceFace, origSide, va, vb, vc);
                    AddOrigTri(origSourceFace, origSide, va, vc, vd);
                }
                else
                {
                    AddOrigTri(origSourceFace, origSide, va, vb, vd);
                    AddOrigTri(origSourceFace, origSide, vb, vc, vd);
                }
            }
        }

        var currDomains =
            new Dictionary<(int SourceFace, GeometrySourceSide Side), List<NativeDomainUvCoverage.UvTriangle>>();
        var currDomainByFace = new (int SourceFace, GeometrySourceSide Side)[currentMesh.FaceCount];
        GeometrySourceSide[]? birthSides = birth.SourceSideByCurrentFace is { Length: > 0 } bs ? bs : null;

        for (int faceIndex = 0; faceIndex < currentMesh.FaceCount; faceIndex++)
        {
            if (currentMesh.FaceIsQuad[faceIndex])
            {
                return RejectCheck("a current face is not a triangle");
            }

            int nativeFace = birth.SourceFaceByCurrentFace[faceIndex];
            if (nativeFace < 0)
            {
                return RejectCheck("a current face has a negative source face index");
            }

            int originalFaceIndex = hasOriginalFaces ? birth.OriginalFaceByCurrentFace[faceIndex] : -1;
            if (hasOriginalFaces && originalFaceIndex >= 0 &&
                (originalFaceIndex >= originalMesh.FaceCount ||
                 nativeFace != originalSourceFaceByFace[originalFaceIndex]))
            {
                return RejectCheck(
                    "a current face original index is out of range or its source face disagrees with that original face");
            }

            GeometrySourceSide nativeSide;
            if (birthSides is not null)
            {
                nativeSide = birthSides[faceIndex];
                if (!DisplaceBirthSeeding.IsValidBirthSourceSide(nativeSide))
                {
                    return RejectCheck("a current face carries an invalid birth source side");
                }

                if (hasOriginalFaces && hasOriginalSides && originalFaceIndex >= 0 &&
                    nativeSide != originalSourceSideByFace![originalFaceIndex])
                {
                    return RejectCheck("a current face birth source side disagrees with its original face");
                }
            }
            else if (hasOriginalFaces && hasOriginalSides && originalFaceIndex >= 0)
            {
                nativeSide = originalSourceSideByFace![originalFaceIndex];
            }
            else if (hasOriginalSides)
            {
                if (!uniqueSideBySourceFace.TryGetValue(nativeFace, out GeometrySourceSide? uniqueSide) ||
                    uniqueSide is not { } resolvedSide)
                {
                    return RejectCheck(
                        "a cross-M0 current face cannot resolve a unique native source side without SourceSideByCurrentFace");
                }

                nativeSide = resolvedSide;
            }
            else
            {
                nativeSide = GeometrySourceSide.Front;
            }

            var domainKey = (nativeFace, nativeSide);
            if (!origDomains.ContainsKey(domainKey))
            {
                return RejectCheck(FormattableString.Invariant(
                    $"current face {faceIndex} references unknown or mismatched native source domain ({nativeFace}, {nativeSide})"));
            }

            int cOffset = faceIndex * 4;
            int c0 = currentMesh.FaceCornersFlat[cOffset];
            int c1 = currentMesh.FaceCornersFlat[cOffset + 1];
            int c2 = currentMesh.FaceCornersFlat[cOffset + 2];
            if (c0 < 0 || c0 >= currentMesh.VertexCount ||
                c1 < 0 || c1 >= currentMesh.VertexCount ||
                c2 < 0 || c2 >= currentMesh.VertexCount)
            {
                return RejectCheck("a current face references an out-of-range vertex index");
            }

            currDomainByFace[faceIndex] = domainKey;
            if (!currDomains.TryGetValue(domainKey, out var currList))
            {
                currList = new List<NativeDomainUvCoverage.UvTriangle>();
                currDomains.Add(domainKey, currList);
            }

            currList.Add(new NativeDomainUvCoverage.UvTriangle(c0, c1, c2));
        }

        if (currDomains.Count != origDomains.Count)
        {
            return RejectCheck(
                "not every original native (SourceFace, Side) domain is covered by the current faces");
        }

        bool hasNativeProbe = tryProjectNativeChart is not null && tryEvaluateNative is not null;
        foreach (KeyValuePair<(int SourceFace, GeometrySourceSide Side), List<NativeDomainUvCoverage.UvTriangle>> entry
                 in origDomains)
        {
            List<NativeDomainUvCoverage.VerifiedSingularLine>? singularLines = hasNativeProbe
                ? NativeDomainUvCoverage.DetectVerifiedSingularLines(
                    entry.Value,
                    originalUvByVertex,
                    originalMesh.Vertices,
                    entry.Key.SourceFace,
                    entry.Key.Side,
                    numericalMargin,
                    tryProjectNativeChart!,
                    tryEvaluateNative!)
                : null;
            string? coverageFailure = null;
            if (!currDomains.TryGetValue(entry.Key, out var currTris) ||
                !NativeDomainUvCoverage.TryVerifyDomainCoverage(
                    entry.Value,
                    originalUvByVertex,
                    currTris,
                    sourceUv,
                    allowCollinearBoundaryMerge,
                    out coverageFailure,
                    singularLines,
                    entry.Key.SourceFace,
                    entry.Key.Side,
                    numericalMargin,
                    tryProjectNativeChart,
                    tryEvaluateNative))
            {
                return RejectCheck(FormattableString.Invariant(
                    $"native UV domain ({entry.Key.SourceFace}, {entry.Key.Side}) coverage failed: {coverageFailure ?? "missing domain"}"));
            }
        }

        if (requiresSourceProvenance && (tryProjectNativeChart is null || tryEvaluateNative is null))
        {
            return RejectCheck(
                "source provenance is required and no native evaluator is available on the prepared source");
        }

        if (tryProjectNativeChart is not null && tryEvaluateNative is not null)
        {
            List<(int SourceFace, GeometrySourceSide Side)>?[] incidentDomainsByVertex =
                DisplaceBirthSeeding.BuildIncidentNativeDomainsByVertex(currentMesh, currDomainByFace);
            var evalCache =
                new Dictionary<(int Vertex, int SourceFace, GeometrySourceSide Side), (bool Evaluated, bool Landed, double Distance)>();

            (bool Evaluated, bool Landed, double Distance) ProbeVertex(int vertex, int sourceFace, GeometrySourceSide side)
            {
                var cacheKey = (vertex, sourceFace, side);
                if (evalCache.TryGetValue(cacheKey, out var cached))
                {
                    return cached;
                }

                bool evaluated = false;
                bool landed = false;
                double distance = double.PositiveInfinity;
                if (tryProjectNativeChart(sourceFace, sourceUv[vertex], out Point2d projectedUv) &&
                    tryEvaluateNative(sourceFace, side, projectedUv, out GeometrySourceEvaluation evaluation) &&
                    DisplaceFacetMetrics.IsFinite(evaluation.Point) &&
                    evaluation.SourceFaceIndex == sourceFace &&
                    evaluation.Side == side)
                {
                    evaluated = true;
                    Point3d currentPoint = currentMesh.Vertices[vertex];
                    if (DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(currentPoint, evaluation.Point, numericalMargin))
                    {
                        landed = true;
                        distance = 0.0;
                    }
                    else
                    {
                        distance = DisplaceNativeLineageBuilder.ManagedDistance3d(currentPoint, evaluation.Point);
                    }
                }

                var result = (evaluated, landed, distance);
                evalCache.Add(cacheKey, result);
                return result;
            }

            var lambdaSlice = hasLambda ? new double[DisplaceQuality.LambdaComponents] : Array.Empty<double>();
            for (int faceIndex = 0; faceIndex < currentMesh.FaceCount; faceIndex++)
            {
                (int ownSourceFace, GeometrySourceSide ownSide) = currDomainByFace[faceIndex];
                int originalFaceIndex = hasOriginalFaces ? birth.OriginalFaceByCurrentFace[faceIndex] : -1;
                int fOffset = faceIndex * 4;

                for (int corner = 0; corner < 3; corner++)
                {
                    int cornerVertex = currentMesh.FaceCornersFlat[fOffset + corner];
                    int sourceFacesTried = 1;
                    int closestSourceFace = -1;
                    double closestDistance = double.PositiveInfinity;
                    var ownProbe = ProbeVertex(cornerVertex, ownSourceFace, ownSide);
                    bool evaluatedOnSource = ownProbe.Evaluated;
                    bool landedOnSource = ownProbe.Landed;
                    if (ownProbe.Evaluated && !ownProbe.Landed)
                    {
                        closestDistance = ownProbe.Distance;
                        closestSourceFace = ownSourceFace;
                    }

                    if (!landedOnSource && incidentDomainsByVertex[cornerVertex] is { } incidentDomains)
                    {
                        for (int candidate = 0; candidate < incidentDomains.Count; candidate++)
                        {
                            (int incidentFace, GeometrySourceSide incidentSide) = incidentDomains[candidate];
                            if (incidentFace == ownSourceFace && incidentSide == ownSide)
                            {
                                continue;
                            }

                            sourceFacesTried++;
                            var incidentProbe = ProbeVertex(cornerVertex, incidentFace, incidentSide);
                            if (!incidentProbe.Evaluated)
                            {
                                continue;
                            }

                            evaluatedOnSource = true;
                            if (incidentProbe.Landed)
                            {
                                landedOnSource = true;
                                break;
                            }

                            if (incidentProbe.Distance < closestDistance)
                            {
                                closestDistance = incidentProbe.Distance;
                                closestSourceFace = incidentFace;
                            }
                        }
                    }

                    if (!landedOnSource &&
                        !DisplaceReportingAndFacets.IsSourcePlacedVertex(birth, cornerVertex) &&
                        hasOriginalFaces && originalFaceIndex >= 0 && hasLambda)
                    {
                        int lambdaOffset = ((faceIndex * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                        for (int k = 0; k < DisplaceQuality.LambdaComponents; k++)
                        {
                            lambdaSlice[k] = birth.LambdaFlatByCurrentFaceCorner[lambdaOffset + k];
                        }

                        if (DisplaceReportingAndFacets.TryReconstructFacePoint(originalMesh, originalFaceIndex, lambdaSlice, out Point3d expected) &&
                            DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(currentMesh.Vertices[cornerVertex], expected, numericalMargin))
                        {
                            landedOnSource = true;
                        }
                    }

                    if (!evaluatedOnSource && !landedOnSource)
                    {
                        return RejectCheck("a source-placed or cross-M0 vertex cannot be evaluated on the prepared source");
                    }

                    if (!landedOnSource)
                    {
                        int mapSourceFace = originalFaceIndex >= 0 && originalFaceIndex < originalSourceFaceByFace.Count
                            ? originalSourceFaceByFace[originalFaceIndex]
                            : -1;
                        return RejectCheck(FormattableString.Invariant(
                            $"a vertex re-evaluates {closestDistance:R} from its current vertex, outside the numerical margin {numericalMargin:R} (current face {faceIndex}, original face {originalFaceIndex}, birth source face {ownSourceFace}, map source face {mapSourceFace}, vertex {cornerVertex}, {sourceFacesTried} incident source face(s) tried, closest source face {closestSourceFace})"));
                    }
                }
            }
        }
        else if (hasOriginalFaces && hasLambda)
        {
            var lambdaSlice = new double[DisplaceQuality.LambdaComponents];
            for (int faceIndex = 0; faceIndex < currentMesh.FaceCount; faceIndex++)
            {
                int originalFaceIndex = birth.OriginalFaceByCurrentFace[faceIndex];
                if (originalFaceIndex < 0)
                {
                    continue;
                }

                int fOffset = faceIndex * 4;
                for (int corner = 0; corner < 3; corner++)
                {
                    int cornerVertex = currentMesh.FaceCornersFlat[fOffset + corner];
                    if (DisplaceReportingAndFacets.IsSourcePlacedVertex(birth, cornerVertex))
                    {
                        continue;
                    }

                    int lambdaOffset = ((faceIndex * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                    for (int k = 0; k < DisplaceQuality.LambdaComponents; k++)
                    {
                        lambdaSlice[k] = birth.LambdaFlatByCurrentFaceCorner[lambdaOffset + k];
                    }

                    if (!DisplaceReportingAndFacets.TryReconstructFacePoint(originalMesh, originalFaceIndex, lambdaSlice, out Point3d expected) ||
                        !DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(currentMesh.Vertices[cornerVertex], expected, numericalMargin))
                    {
                        return RejectCheck(
                            "a current face corner does not reconstruct as its stored barycentric point within the numerical margin");
                    }
                }
            }
        }

        return true;
    }
}

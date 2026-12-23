using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Birth seeding, quad diagonals, local guard and resident mesh guard.</summary>
internal static class DisplaceBirthSeeding
{
    internal static bool IsValidBirthSourceSide(GeometrySourceSide side) =>
        side is GeometrySourceSide.Surface or GeometrySourceSide.Front or GeometrySourceSide.Back;

    internal static bool HasLegacyFacetLineage(Mesh originalMesh, Mesh currentMesh, W5RefinementBirth birth) =>
        birth.OriginalFaceByCurrentFace.Length == currentMesh.Faces.Count &&
        birth.OriginalQuadDiagonalCornerByFace.Length == originalMesh.Faces.Count &&
        birth.LambdaFlatByCurrentFaceCorner.Length ==
            checked((long)currentMesh.Faces.Count * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents);

    internal static List<(int SourceFace, GeometrySourceSide Side)>?[] BuildIncidentNativeDomainsByVertex(
        ObservationMeshData currentMesh,
        (int SourceFace, GeometrySourceSide Side)[] currDomainByFace)
    {
        var result = new List<(int SourceFace, GeometrySourceSide Side)>?[currentMesh.VertexCount];
        for (int faceIndex = 0; faceIndex < currentMesh.FaceCount; faceIndex++)
        {
            var domainKey = currDomainByFace[faceIndex];
            int cornerCount = currentMesh.FaceIsQuad[faceIndex] ? 4 : 3;
            int offset = faceIndex * 4;
            for (int corner = 0; corner < cornerCount; corner++)
            {
                int vertex = currentMesh.FaceCornersFlat[offset + corner];
                if (vertex < 0 || vertex >= result.Length)
                {
                    continue;
                }

                List<(int SourceFace, GeometrySourceSide Side)>? domains = result[vertex];
                if (domains is null)
                {
                    domains = new List<(int SourceFace, GeometrySourceSide Side)>(2);
                    result[vertex] = domains;
                }

                if (!domains.Contains(domainKey))
                {
                    domains.Add(domainKey);
                }
            }
        }

        return result;
    }

    internal static bool TrySeedBirth(
        PreparedGeometryItem? sourcePrepared,
        Mesh originalMesh,
        Mesh currentMesh,
        BrepSourceEvaluationMap sourceMap,
        W5RefinementBirth? currentBirth,
        double numericalMargin,
        out int[] originalFaceByFace,
        out int[] sourceFaceByFace,
        out Point2d[] sourceUvByVertex,
        out int[] quadDiagonalByFace,
        out double[] lambdaFlat)
    {
        originalFaceByFace = Array.Empty<int>();
        sourceFaceByFace = Array.Empty<int>();
        sourceUvByVertex = Array.Empty<Point2d>();
        quadDiagonalByFace = Array.Empty<int>();
        lambdaFlat = Array.Empty<double>();
        if (currentBirth is not null)
        {
            if (!HasLegacyFacetLineage(originalMesh, currentMesh, currentBirth) ||
                !DisplaceNativeLineageBuilder.TryValidateBirth(originalMesh, currentMesh, currentBirth, sourceMap,
                    numericalMargin, sourcePrepared))
            {
                return false;
            }

            originalFaceByFace = currentBirth.OriginalFaceByCurrentFace;
            sourceFaceByFace = currentBirth.SourceFaceByCurrentFace;
            sourceUvByVertex = currentBirth.SourceUvByCurrentVertex!;
            quadDiagonalByFace = currentBirth.OriginalQuadDiagonalCornerByFace;
            lambdaFlat = currentBirth.LambdaFlatByCurrentFaceCorner;
            return true;
        }

        if (!ReferenceEquals(originalMesh, currentMesh))
        {
            return false;
        }

        var faceCount = originalMesh.Faces.Count;
        if (sourceMap.SourceFaceIndexByMeshFace.Count != faceCount ||
            sourceMap.SurfaceParameterByMeshVertex.Count != originalMesh.Vertices.Count)
        {
            return false;
        }

        originalFaceByFace = new int[faceCount];
        sourceFaceByFace = new int[faceCount];
        lambdaFlat = new double[checked(faceCount * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents)];
        for (var face = 0; face < faceCount; face++)
        {
            originalFaceByFace[face] = face;
            var sourceFace = sourceMap.SourceFaceIndexByMeshFace[face];
            if (sourceFace < 0)
            {
                return false;
            }

            sourceFaceByFace[face] = sourceFace;
            var corners = FaceCorners(originalMesh.Faces.GetFace(face));
            for (var corner = 0; corner < corners.Length; corner++)
            {
                lambdaFlat[(((face * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents) + corner] = 1.0;
            }
        }

        sourceUvByVertex = new Point2d[originalMesh.Vertices.Count];
        for (var vertex = 0; vertex < sourceUvByVertex.Length; vertex++)
        {
            var uv = sourceMap.SurfaceParameterByMeshVertex[vertex];
            if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
            {
                return false;
            }

            sourceUvByVertex[vertex] = uv;
        }

        quadDiagonalByFace = BuildQuadDiagonals(originalMesh);
        return true;
    }

    internal static int[] BuildQuadDiagonals(Mesh mesh)
    {
        var diagonals = new int[mesh.Faces.Count];
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            var current = mesh.Faces.GetFace(face);
            diagonals[face] = -1;
            if (!current.IsQuad)
            {
                continue;
            }

            var ac = mesh.Vertices.Point3dAt(current.A).DistanceTo(mesh.Vertices.Point3dAt(current.C));
            var bd = mesh.Vertices.Point3dAt(current.B).DistanceTo(mesh.Vertices.Point3dAt(current.D));
            diagonals[face] = ac <= bd ? current.C : current.D;
        }

        return diagonals;
    }

    internal static int[] BuildQuadDiagonals(ObservationMeshData mesh)
    {
        var diagonals = new int[mesh.FaceCount];
        for (int face = 0; face < mesh.FaceCount; face++)
        {
            diagonals[face] = -1;
            if (!mesh.FaceIsQuad[face])
            {
                continue;
            }

            int offset = face * 4;
            int a = mesh.FaceCornersFlat[offset];
            int b = mesh.FaceCornersFlat[offset + 1];
            int c = mesh.FaceCornersFlat[offset + 2];
            int d = mesh.FaceCornersFlat[offset + 3];
            double ac = DisplaceNativeLineageBuilder.ManagedDistance3d(mesh.Vertices[a], mesh.Vertices[c]);
            double bd = DisplaceNativeLineageBuilder.ManagedDistance3d(mesh.Vertices[b], mesh.Vertices[d]);
            diagonals[face] = ac <= bd ? c : d;
        }

        return diagonals;
    }

    internal static bool WithinStorageUv(double actual, double expected)
    {
        var scale = 1.0 + Math.Abs(actual) + Math.Abs(expected);
        return double.IsFinite(actual) && double.IsFinite(expected) &&
            Math.Abs(actual - expected) <= 64.0 * FloatStorageRoundoff * scale;
    }

    internal const double FloatStorageRoundoff = 5.9604644775390625e-8; // 2^-24

    internal static int[] FaceCorners(MeshFace face) => face.IsQuad
        ? new[] { face.A, face.B, face.C, face.D }
        : new[] { face.A, face.B, face.C };

    internal static bool IsFinitePoint(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    /// <summary>
    /// W4: the one monotonic pre-mutation projection, in projected managed-payload bytes. It never decreases
    /// as <paramref name="edge"/> becomes finer. Non-finite, non-positive or overflowed inputs return
    /// <see cref="double.PositiveInfinity"/> so the guard fails closed rather than reaching a cheap value.
    /// </summary>
    internal static double ProjectedCost(Mesh currentMesh, double edge, DisplaceQualityScope scope, double fixedFloorBytes = 0.0)
    {
        if (currentMesh is null || !currentMesh.IsValid ||
            !double.IsFinite(edge) || edge <= 0.0 ||
            !double.IsFinite(fixedFloorBytes) || fixedFloorBytes < 0.0)
        {
            return double.PositiveInfinity;
        }

        if (!DisplaceCostModel.TryProjectRefinedCounts(currentMesh, edge, out var counts))
        {
            return double.PositiveInfinity;
        }

        var managed = DisplaceCostModel.ManagedMeshCost(counts);
        var local = scope == DisplaceQualityScope.Local ? DisplaceCostModel.LocalConstructionCost(counts) : 0.0;
        if (!double.IsFinite(managed) || !double.IsFinite(local))
        {
            return double.PositiveInfinity;
        }

        // Section 12.5.2 point 9: the already-resident Texture/host floor cannot be reduced by coarsening.
        return DisplaceCostModel.AddManagedFloor(managed, local, fixedFloorBytes);
    }

    /// <summary>
    /// W4: Whole admits the already-resident Mesh by Rhino's memory estimate and leaves new Native/W5
    /// candidates to their real measurements. Deferred Local retains its existing pre-mutation projection.
    /// </summary>

    /// <summary>Admits a real resident Whole Mesh by its measured Rhino memory estimate.</summary>
    internal static DisplaceQualityGuardResult EvaluateResidentMeshGuard(
        double currentMaxEdge,
        long residentMemoryBytes,
        double? requestedEdge,
        bool auto,
        DisplaceQualityScope scope,
        double fixedFloorBytes = 0.0)
    {
        if (scope != DisplaceQualityScope.Whole ||
            !double.IsFinite(currentMaxEdge) || currentMaxEdge <= 0.0 || residentMemoryBytes <= 0 ||
            !double.IsFinite(fixedFloorBytes) || fixedFloorBytes < 0.0 ||
            (!auto && requestedEdge is null) ||
            (requestedEdge is { } requested && (!double.IsFinite(requested) || requested <= 0.0)))
        {
            // A non-finite measured edge is a measurement the guard cannot use; anything else here is a request the
            // caller made incorrectly. Both are refused, but they are not resource limits.
            DisplaceQualityBlockReason reason =
                !double.IsFinite(currentMaxEdge) || currentMaxEdge <= 0.0 || residentMemoryBytes <= 0
                    ? DisplaceQualityBlockReason.UnmeasurableEdge
                    : DisplaceQualityBlockReason.InvalidRequest;
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, null, blockReason: reason);
        }

        double residentCost = residentMemoryBytes + fixedFloorBytes;
        if (!double.IsFinite(residentCost) || residentCost > DisplaceQuality.NativeAdmissionHeadroomBytes)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, residentCost,
                residentMemoryBytes, DisplaceQualityBlockReason.ResourceLimit);
        }

        // The source is already resident; do not charge it for a Native or W5 mesh that has not been built.
        // W5 candidates are separately admitted from their exact W4LiveSetFacts after planning.
        return new DisplaceQualityGuardResult(
            DisplaceQualityGuardState.Executable, requestedEdge, requestedEdge, null, null, residentMemoryBytes);
    }

    internal static DisplaceQualityGuardResult EvaluateLocalGuard(
        Mesh currentMesh,
        double currentMaxEdge,
        double? requestedEdge,
        bool auto,
        double fixedFloorBytes)
    {
        var baseCost = ProjectedCost(currentMesh, currentMaxEdge, DisplaceQualityScope.Local, fixedFloorBytes);
        if (!double.IsFinite(baseCost) || baseCost > DisplaceQuality.CostLimit)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, baseCost);
        }

        if (!DisplaceCostModel.TryFindBudgetEdge(currentMesh, DisplaceQualityScope.Local, fixedFloorBytes, out var budgetEdge))
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, baseCost);
        }

        var effective = auto
            ? requestedEdge is { } requested
                ? Math.Max(requested, budgetEdge)
                : budgetEdge
            : requestedEdge;

        if (effective is not { } chosen)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, budgetEdge, baseCost);
        }

        var chosenCost = ProjectedCost(currentMesh, chosen, DisplaceQualityScope.Local, fixedFloorBytes);
        var budgetLimited = auto && requestedEdge is { } request && request < budgetEdge;
        var state = auto
            ? budgetLimited ? DisplaceQualityGuardState.AutoBudgetLimited : DisplaceQualityGuardState.Executable
            : chosen < budgetEdge ? DisplaceQualityGuardState.ManualBlocked : DisplaceQualityGuardState.Executable;

        return new DisplaceQualityGuardResult(state, requestedEdge, chosen, budgetEdge, chosenCost);
    }
}

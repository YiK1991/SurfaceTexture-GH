using System;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Builds closed 6-chart CubeSphere Rhino meshes and final error reports.</summary>
internal static class SphereCubeChartMeshBuilder
{
    internal static string DescribeSphereDemandDecision(
        Point3d center,
        double radius,
        double resolvedAllowanceMm,
        double allowanceModelUnits,
        int maxTriangles,
        CubeSphereClosedMesh closedSpec,
        int vertexCount,
        int faceCount,
        string modelUnits,
        string? contentIdentity,
        double height,
        bool isExplicitAllowance,
        double geometryConstructionElapsedMs,
        double reportElapsedMs,
        double transferElapsedMs,
        double spatialSolveElapsedMs,
        double? manualRequestedEdge = null,
        double? actualMaxEdge = null)
    {
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string identity = string.IsNullOrWhiteSpace(contentIdentity) ? "unavailable" : contentIdentity;
        string allowanceMode = isExplicitAllowance ? "explicit" : "auto";
        if (manualRequestedEdge is double manualReq)
        {
            string actualEdgeText = actualMaxEdge is double a && double.IsFinite(a)
                ? a.ToString("R", CultureInfo.InvariantCulture) + " " + units
                : closedSpec.FinalMaxEdgeLength.ToString("R", CultureInfo.InvariantCulture) + " " + units;
            return FormattableString.Invariant(
                $"Manual Target Edge {manualReq:R} {units} routed closed analytic sphere (center=({center.X:R},{center.Y:R},{center.Z:R}), R={radius:R} {units}) through single-pass CubeSphere 6-chart joint Rivara LEPP ({allowanceMode} allowance={resolvedAllowanceMm:R} mm -> {allowanceModelUnits:R} {units}, achievedFinalMaxEdge={actualEdgeText}, coreFinalMaxEdge={closedSpec.FinalMaxEdgeLength:R} {units}, height={height:R} {units}, maxTriangles={maxTriangles}, image identity {identity}): {vertexCount} vertices / {faceCount} triangles, sharedSeamVertices={closedSpec.SharedSeamVertexCount}, maxMeasuredVectorError={closedSpec.MaxMeasuredVectorError:R} {units}, budgetLimited={closedSpec.BudgetLimited}, unresolvedHint={closedSpec.HasUnresolvedDemandHint}, timing geometryConstruction={geometryConstructionElapsedMs:R} ms (Core CubeSphere + Rhino Mesh population/normals/closure validation), report={reportElapsedMs:R} ms, transfer={transferElapsedMs:R} ms, spatialSolve={spatialSolveElapsedMs:R} ms (post-M0 source preparation; NativeSeed and SharedCreaseManualEdgeRefiner bypassed).");
        }

        return FormattableString.Invariant(
            $"Auto Target Edge routed closed analytic sphere (center=({center.X:R},{center.Y:R},{center.Z:R}), R={radius:R} {units}) through CubeSphere 6-chart Triplanar demand ({allowanceMode} allowance={resolvedAllowanceMm:R} mm -> {allowanceModelUnits:R} {units}, height={height:R} {units}, maxTriangles={maxTriangles}, image identity {identity}): {vertexCount} vertices / {faceCount} triangles, sharedSeamVertices={closedSpec.SharedSeamVertexCount}, maxMeasuredVectorError={closedSpec.MaxMeasuredVectorError:R} {units}, budgetLimited={closedSpec.BudgetLimited}, unresolvedHint={closedSpec.HasUnresolvedDemandHint}, timing geometryConstruction={geometryConstructionElapsedMs:R} ms (Core CubeSphere + Rhino Mesh population/normals/closure validation), report={reportElapsedMs:R} ms, transfer={transferElapsedMs:R} ms, spatialSolve={spatialSolveElapsedMs:R} ms (post-M0 source preparation; NativeSeed bypassed).");
    }

    /// <summary>
    /// Builds a closed watertight displaced sphere <see cref="Mesh"/> driven by real 3D vector error
    /// plus exact placement-local Triplanar spherical-triangle demand witnesses, and computes an
    /// independent <see cref="DisplaceFinalMeshErrorReport"/> against the true analytic sphere and
    /// frozen Triplanar texture field.
    /// </summary>

    internal static bool TryBuildMeshAndReport(
        CubeSpherePoint3 coreCenter,
        double sphereRadius,
        Func<CubeSpherePoint3, CubeSpherePoint3, double> evaluateDisplacement,
        double allowanceModelUnits,
        double? maxEdgeLength,
        int maxTriangles,
        CubeSphereTriangleDemandEvaluator? demandEvaluator,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits,
        System.Diagnostics.Stopwatch geometryConstructionTimer,
        out Mesh? sphereMesh,
        out DisplaceFinalMeshErrorReport? finalError,
        out CubeSphereClosedMesh? closedSpec,
        out string? failureDetail)
    {
        sphereMesh = null;
        finalError = null;
        closedSpec = null;
        failureDetail = null;
        if (!CubeSphereAdaptiveChartBuilder.TryBuildClosedSixChartSphere(
                coreCenter, sphereRadius, evaluateDisplacement, allowanceModelUnits,
                maxEdgeLength, maxTriangles, out closedSpec, demandEvaluator) ||
            closedSpec is null)
        {
            failureDetail = "Pure Core 6-chart CubeSphere adaptive vector-error construction failed (check positive radial domain R+D>0 or inputs).";
            return false;
        }
        var mesh = new Mesh();
        try
        {
            mesh.Vertices.UseDoublePrecisionVertices = true;
            for (int vi = 0; vi < closedSpec.DisplacedPositions.Length; vi++)
            {
                CubeSpherePoint3 pt = closedSpec.DisplacedPositions[vi];
                mesh.Vertices.Add(pt.X, pt.Y, pt.Z);
            }

            for (int ti = 0; ti < closedSpec.Triangles.Length; ti++)
            {
                (int a, int b, int c) = closedSpec.Triangles[ti];
                mesh.Faces.AddFace(a, b, c);
            }

            mesh.FaceNormals.ComputeFaceNormals();
            mesh.Normals.ComputeNormals();
            if (!mesh.IsValid || !mesh.IsClosed ||
                mesh.Vertices.Count != closedSpec.DisplacedPositions.Length ||
                mesh.Faces.Count != closedSpec.Triangles.Length)
            {
                failureDetail = "Constructed 6-chart CubeSphere mesh failed Rhino validity or closure checks.";
                return false;
            }

            geometryConstructionTimer.Stop();
            var evaluator = new CubeSphereFacetEvaluator(
                coreCenter,
                sphereRadius,
                closedSpec,
                spatial,
                decodedField,
                processedField,
                neutral,
                height);

            finalError = FinalMeshErrorReport.BuildForFacetDomainEvaluator(
                mesh,
                evaluator,
                spatial,
                decodedField,
                processedField,
                neutral,
                height,
                documentTolerance,
                contentIdentity,
                modelUnits);

            finalError.RefinementElapsedMilliseconds = geometryConstructionTimer.Elapsed.TotalMilliseconds;
            sphereMesh = mesh;
            mesh = null!;
            return true;
        }
        finally
        {
            mesh?.Dispose();
        }
    }
}

    internal sealed class CubeSphereFacetEvaluator : IFacetErrorDomainEvaluator
    {
        private readonly CubeSpherePoint3 _center;
        private readonly double _radius;
        private readonly CubeSphereClosedMesh _closedSpec;
        private readonly AutoSpatialMappingDefinition _spatial;
        private readonly TextureField _decodedField;
        private readonly SpatialProjectionField _processedField;
        private readonly TextureNeutral _neutral;
        private readonly double _height;

        private int _preparedFaceIndex = -1;
        private bool _preparedValid;
        private CubeSphereFace _preparedFace;
        private (double U, double V) _preparedG0;
        private (double U, double V) _preparedG1;
        private (double U, double V) _preparedG2;

        internal CubeSphereFacetEvaluator(
            CubeSpherePoint3 center,
            double radius,
            CubeSphereClosedMesh closedSpec,
            AutoSpatialMappingDefinition spatial,
            TextureField decodedField,
            SpatialProjectionField processedField,
            TextureNeutral neutral,
            double height)
        {
            _center = center;
            _radius = radius;
            _closedSpec = closedSpec;
            _spatial = spatial;
            _decodedField = decodedField;
            _processedField = processedField;
            _neutral = neutral;
            _height = height;
        }

        public bool TryPrepareFacet(int finalFaceIndex, out PreparedFacetDomain facet)
        {
            facet = default;
            _preparedFaceIndex = finalFaceIndex;
            _preparedValid = false;

            if ((uint)finalFaceIndex >= (uint)_closedSpec.TriangleFaces.Length)
            {
                return false;
            }

            _preparedFace = _closedSpec.TriangleFaces[finalFaceIndex];
            ((double Alpha, double Beta) p0, (double Alpha, double Beta) p1, (double Alpha, double Beta) p2) =
                _closedSpec.TriangleChartParams[finalFaceIndex];
            _preparedG0 = (Math.Tan(p0.Alpha), Math.Tan(p0.Beta));
            _preparedG1 = (Math.Tan(p1.Alpha), Math.Tan(p1.Beta));
            _preparedG2 = (Math.Tan(p2.Alpha), Math.Tan(p2.Beta));
            _preparedValid = true;

            bool hasSpan = false;
            double texelsU = 0.0;
            double texelsV = 0.0;
            if (CubeSphereChart.TryEvaluateGnomonicPositionNormal(_preparedFace, _preparedG0.U, _preparedG0.V, _center, _radius, out CubeSpherePoint3 s0p, out CubeSpherePoint3 s0n) &&
                CubeSphereChart.TryEvaluateGnomonicPositionNormal(_preparedFace, _preparedG1.U, _preparedG1.V, _center, _radius, out CubeSpherePoint3 s1p, out CubeSpherePoint3 s1n) &&
                CubeSphereChart.TryEvaluateGnomonicPositionNormal(_preparedFace, _preparedG2.U, _preparedG2.V, _center, _radius, out CubeSpherePoint3 s2p, out CubeSpherePoint3 s2n))
            {
                hasSpan = FinalMeshErrorReport.TryComputeSpatialTexelSpan(
                    _spatial,
                    _decodedField,
                    new Point3d(s0p.X, s0p.Y, s0p.Z),
                    new Vector3d(s0n.X, s0n.Y, s0n.Z),
                    new Point3d(s1p.X, s1p.Y, s1p.Z),
                    new Vector3d(s1n.X, s1n.Y, s1n.Z),
                    new Point3d(s2p.X, s2p.Y, s2p.Z),
                    new Vector3d(s2n.X, s2n.Y, s2n.Z),
                    out texelsU,
                    out texelsV);
            }

            // Smooth CubeSphere chart seams are NOT sharp creases; always use full 3D error checks.
            facet = new PreparedFacetDomain(texelsU, texelsV, hasSpan, IsCreaseFacet: false);
            return true;
        }

        public bool TryEvaluateSample(
            int finalFaceIndex,
            double b0, double b1, double b2,
            out Point3d sourceP0,
            out Vector3d sourceN0,
            out double expectedDisplacementD,
            out FacetSampleDiagnostics diagnostics)
        {
            sourceP0 = Point3d.Unset;
            sourceN0 = Vector3d.Zero;
            expectedDisplacementD = 0.0;
            diagnostics = default;

            if (finalFaceIndex != _preparedFaceIndex && !TryPrepareFacet(finalFaceIndex, out _))
            {
                return false;
            }

            if (!_preparedValid)
            {
                return false;
            }

            double u = (_preparedG0.U * b0) + (_preparedG1.U * b1) + (_preparedG2.U * b2);
            double v = (_preparedG0.V * b0) + (_preparedG1.V * b1) + (_preparedG2.V * b2);
            if (!CubeSphereChart.TryEvaluateGnomonicPositionNormal(_preparedFace, u, v, _center, _radius, out CubeSpherePoint3 pos, out CubeSpherePoint3 unitN))
            {
                return false;
            }

            sourceP0 = new Point3d(pos.X, pos.Y, pos.Z);
            sourceN0 = new Vector3d(unitN.X, unitN.Y, unitN.Z);

            if (!_spatial.TryProject(
                    sourceP0.X, sourceP0.Y, sourceP0.Z,
                    sourceN0.X, sourceN0.Y, sourceN0.Z,
                    out SpatialProjectionCoordinates coords))
            {
                return false;
            }

            if (_height != 0.0 &&
                !_processedField.TryDisplacement(coords, _neutral, _height, out expectedDisplacementD))
            {
                return false;
            }

            FinalMeshErrorReport.ClassifySpatialProjection(
                in coords,
                _decodedField.Width,
                _decodedField.Height,
                out string direction,
                out bool nearSeam,
                out bool nearBlend);
            diagnostics = new FacetSampleDiagnostics(direction, nearSeam, nearBlend);
            return true;
        }
    }

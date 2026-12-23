using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Builds open/trimmed cylindrical meshes with native UV mapping and single-pass displacement.</summary>
internal static class CylinderOpenMeshBuilder
{
    internal static bool TryMapDemandVerticesToNativeUv(
        Surface surface,
        CylinderDemandWholePilot.CylinderSourceDomain domain,
        IReadOnlyList<CylinderDemandVertex> vertices,
        out Point2d[]? uvArray)
    {
        uvArray = null;
        if (vertices is null || vertices.Count < 3)
        {
            return false;
        }

        var result = new Point2d[vertices.Count];
        Interval angDom = domain.Axis0IsAngular ? domain.DomainU : domain.DomainV;
        Interval axDom = domain.Axis0IsAngular ? domain.DomainV : domain.DomainU;
        double dTheta = domain.ThetaAtAng1 - domain.ThetaAtAng0;
        double dAxial = domain.AxialAtAx1 - domain.AxialAtAx0;

        for (int i = 0; i < vertices.Count; i++)
        {
            CylinderDemandVertex v = vertices[i];
            double u;
            double vParam;
            if (domain.IsLinearUv)
            {
                double tAng = (v.Coordinates.Theta - domain.ThetaAtAng0) / dTheta;
                if (domain.SurfaceIsClosedCircumference)
                {
                    tAng -= Math.Floor(tAng);
                    if (tAng >= 1.0 - 1e-12)
                    {
                        tAng = 0.0;
                    }
                }

                double tAx = (v.Coordinates.AxialMm - domain.AxialAtAx0) / dAxial;
                double pAng = angDom.Min + (tAng * angDom.Length);
                double pAx = axDom.Min + (tAx * axDom.Length);
                (double rawU, double rawV) = domain.Axis0IsAngular ? (pAng, pAx) : (pAx, pAng);
                if (!BrepSourceEvaluationMap.TryProjectInto(domain.DomainU, rawU, out u) ||
                    !BrepSourceEvaluationMap.TryProjectInto(domain.DomainV, rawV, out vParam))
                {
                    return false;
                }
            }
            else
            {
                var basePt = new Point3d(v.BaseX, v.BaseY, v.BaseZ);
                if (!surface.ClosestPoint(basePt, out double cpU, out double cpV) ||
                    !BrepSourceEvaluationMap.TryProjectInto(domain.DomainU, cpU, out u) ||
                    !BrepSourceEvaluationMap.TryProjectInto(domain.DomainV, cpV, out vParam))
                {
                    return false;
                }

                if (domain.Frame.IsClosedCircumference)
                {
                    double angSpan = angDom.Length;
                    if (domain.Axis0IsAngular && Math.Abs(u - angDom.Max) <= 1e-7 * angSpan)
                    {
                        u = angDom.Min;
                    }
                    else if (!domain.Axis0IsAngular && Math.Abs(vParam - angDom.Max) <= 1e-7 * angSpan)
                    {
                        vParam = angDom.Min;
                    }
                }
            }

            result[i] = new Point2d(u, vParam);
        }

        uvArray = result;
        return true;
    }

    internal static bool TryBuildUndisplacedCylinderMesh(
        CylinderDemandWholePilot.CylinderSourceDomain domain,
        double absoluteTolerance,
        IReadOnlyList<CylinderDemandVertex> vertices,
        IReadOnlyList<CylinderDemandTriangle> triangles,
        out Mesh? mesh)
    {
        mesh = null;
        if (vertices.Count < 3 || triangles.Count == 0)
        {
            return false;
        }

        var candidate = new Mesh();
        try
        {
            candidate.Vertices.UseDoublePrecisionVertices = true;
            for (int i = 0; i < vertices.Count; i++)
            {
                CylinderDemandVertex v = vertices[i];
                if (!double.IsFinite(v.BaseX) || !double.IsFinite(v.BaseY) || !double.IsFinite(v.BaseZ))
                {
                    return false;
                }

                candidate.Vertices.Add(v.BaseX, v.BaseY, v.BaseZ);
            }

            for (int i = 0; i < triangles.Count; i++)
            {
                CylinderDemandTriangle tri = triangles[i];
                candidate.Faces.AddFace(tri.A, tri.B, tri.C);
            }

            candidate.Normals.ComputeNormals();
            candidate.FaceNormals.ComputeFaceNormals();
            candidate.Compact();

            if (candidate.Vertices.Count != vertices.Count ||
                candidate.Faces.Count != triangles.Count ||
                candidate.IsClosed ||
                !candidate.IsValid ||
                !candidate.IsManifold(true, out bool isOriented, out _) ||
                !isOriented)
            {
                return false;
            }

            if (domain.Frame.IsClosedCircumference)
            {
                double rimTol = Math.Max(absoluteTolerance * 2.0, 1e-6 * Math.Max(1.0, domain.AxialMaxMm - domain.AxialMinMm));
                int nakedEdgeCount = 0;
                for (int e = 0; e < candidate.TopologyEdges.Count; e++)
                {
                    if (candidate.TopologyEdges.GetConnectedFaces(e).Length != 1)
                    {
                        continue;
                    }

                    nakedEdgeCount++;
                    Rhino.IndexPair endVerts = candidate.TopologyEdges.GetTopologyVertices(e);
                    int vi = candidate.TopologyVertices.MeshVertexIndices(endVerts.I)[0];
                    int vj = candidate.TopologyVertices.MeshVertexIndices(endVerts.J)[0];
                    if (domain.IsTrimmed)
                    {
                        if (vertices[vi].IsOnSeam && vertices[vj].IsOnSeam)
                        {
                            return false;
                        }
                    }
                    else
                    {
                        double zi = vertices[vi].Coordinates.AxialMm;
                        double zj = vertices[vj].Coordinates.AxialMm;
                        bool onBottomRim = Math.Abs(zi - domain.AxialMinMm) <= rimTol && Math.Abs(zj - domain.AxialMinMm) <= rimTol;
                        bool onTopRim = Math.Abs(zi - domain.AxialMaxMm) <= rimTol && Math.Abs(zj - domain.AxialMaxMm) <= rimTol;
                        if (!onBottomRim && !onTopRim)
                        {
                            return false;
                        }
                    }
                }

                if (nakedEdgeCount < 6)
                {
                    return false;
                }
            }

            mesh = candidate;
            candidate = null!;
            return true;
        }
        finally
        {
            candidate?.Dispose();
        }
    }

    internal static bool TryApplySinglePassCylinderDisplacement(
        Mesh baseMesh,
        IReadOnlyList<CylinderDemandVertex> demandVertices,
        SessionSourceTargets? targets,
        SourceTargetCoverage coverage,
        out Mesh? displaced,
        out string? failureReason)
    {
        displaced = null;
        failureReason = null;
        int vertexCount = baseMesh.Vertices.Count;
        if (vertexCount != demandVertices.Count)
        {
            failureReason = "Base mesh vertex count disagreed with CylinderDemandMesh vertex count.";
            return false;
        }

        Mesh? candidate = baseMesh.DuplicateMesh();
        if (candidate is null)
        {
            failureReason = "baseMesh.DuplicateMesh() returned null.";
            return false;
        }

        try
        {
            candidate.Vertices.UseDoublePrecisionVertices = true;
            bool hasTargets = targets is not null &&
                              targets.Positions.Count == vertexCount &&
                              targets.Normals.Count == vertexCount &&
                              targets.Unavailable.Count == vertexCount;

            for (int i = 0; i < vertexCount; i++)
            {
                CylinderDemandVertex dv = demandVertices[i];
                double d = dv.Displacement;
                if (!double.IsFinite(d))
                {
                    failureReason = FormattableString.Invariant($"Non-finite displacement at vertex {i}.");
                    return false;
                }

                Point3d p0;
                Vector3d n0;
                if (hasTargets && !targets!.Unavailable[i] &&
                    TryUnitizeFinite(targets.Normals[i], out n0))
                {
                    Vector3d tp = targets.Positions[i];
                    if (!double.IsFinite(tp.X) || !double.IsFinite(tp.Y) || !double.IsFinite(tp.Z))
                    {
                        failureReason = FormattableString.Invariant($"Non-finite native target position at vertex {i}.");
                        return false;
                    }

                    p0 = new Point3d(tp.X, tp.Y, tp.Z);
                    coverage.SourceTargetLocations++;
                }
                else
                {
                    p0 = new Point3d(dv.BaseX, dv.BaseY, dv.BaseZ);
                    if (!TryUnitizeFinite(new Vector3d(dv.Nx, dv.Ny, dv.Nz), out n0))
                    {
                        failureReason = FormattableString.Invariant($"Invalid cylindrical normal at vertex {i}.");
                        return false;
                    }

                    coverage.ApproximatedLocations++;
                    if (hasTargets && targets!.Unavailable[i])
                    {
                        coverage.FellBackLocations++;
                    }
                }

                double x = p0.X + (d * n0.X);
                double y = p0.Y + (d * n0.Y);
                double z = p0.Z + (d * n0.Z);
                if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z) ||
                    Math.Abs(x) > float.MaxValue || Math.Abs(y) > float.MaxValue || Math.Abs(z) > float.MaxValue)
                {
                    failureReason = FormattableString.Invariant(
                        $"Vertex {i} displaced coordinates ({x:R},{y:R},{z:R}) exceed finite Mesh single-precision bounds.");
                    return false;
                }

                candidate.Vertices.SetVertex(i, new Point3d(x, y, z));
            }

            candidate.FaceNormals.ComputeFaceNormals();
            candidate.Normals.ComputeNormals();
            if (!candidate.IsValid)
            {
                _ = candidate.IsValidWithLog(out string log);
                failureReason = string.IsNullOrWhiteSpace(log)
                    ? "Final displaced cylinder Mesh reported IsValid=false."
                    : "Final displaced cylinder Mesh reported IsValid=false: " + log;
                return false;
            }

            displaced = candidate;
            candidate = null;
            return true;
        }
        finally
        {
            candidate?.Dispose();
        }
    }


    internal static bool TryUnitizeFinite(Vector3d vector, out Vector3d unit)
    {
        unit = Vector3d.Unset;
        if (!vector.IsValid ||
            !double.IsFinite(vector.X) || !double.IsFinite(vector.Y) || !double.IsFinite(vector.Z))
        {
            return false;
        }

        unit = vector;
        return unit.Unitize() && double.IsFinite(unit.Length) && unit.Length > 0.0;
    }

}

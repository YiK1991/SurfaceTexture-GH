using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class FrozenMeshSource
{
    internal const double CoplanarNormalCosine = 0.999999;
    internal const double HardCreaseCosine = 0.8660254037844386; // cos(30 deg)

    private readonly PlanarDomain?[] _domains;

    internal FrozenMeshSource(
        Point3d[] positions,
        Vector3d[] normals,
        Point2d[] uvs,
        int[] topoGroups,
        (int V0, int V1, int V2)[] facetVertices,
        int[] facetSourceFace,
        PlanarDomain?[] domains,
        int planarChartDomainCount,
        int originalInputVertexCount)
    {
        Positions = positions;
        Normals = normals;
        Uvs = uvs;
        TopoGroups = topoGroups;
        FacetVertices = facetVertices;
        FacetSourceFace = facetSourceFace;
        _domains = domains;
        PlanarChartDomainCount = planarChartDomainCount;
        OriginalInputVertexCount = originalInputVertexCount;
    }

    internal Point3d[] Positions { get; }
    internal Vector3d[] Normals { get; }
    internal Point2d[] Uvs { get; }
    internal int[] TopoGroups { get; }
    internal (int V0, int V1, int V2)[] FacetVertices { get; }
    internal int[] FacetSourceFace { get; }
    internal int OriginalVertexSplitCount => Positions.Length;
    internal int OriginalInputVertexCount { get; }
    internal PlanarDomain?[] Domains => _domains;
    internal int DomainCount => _domains.Length;
    internal int PlanarChartDomainCount { get; }

    internal sealed class PlanarDomain
    {
        internal readonly Point3d Origin;
        internal readonly Vector3d AxisU;
        internal readonly Vector3d AxisV;
        internal readonly Vector3d Normal;
        internal readonly double MinU;
        internal readonly double MaxU;
        internal readonly double MinV;
        internal readonly double MaxV;
        internal readonly double Tol;
        internal readonly int GridDim;
        internal readonly int[] CellOffsets;
        internal readonly (Point2d A, Point2d B, Point2d C)[] Tris2d;
        internal readonly int[] CellTris;
        internal readonly int[] LocalToFrozenFacet;

        internal PlanarDomain(
            Point3d origin,
            Vector3d axisU,
            Vector3d axisV,
            Vector3d normal,
            double minU,
            double maxU,
            double minV,
            double maxV,
            double tol,
            int gridDim,
            int[] cellOffsets,
            (Point2d A, Point2d B, Point2d C)[] tris2d,
            int[] cellTris,
            int[] localToFrozenFacet)
        {
            Origin = origin;
            AxisU = axisU;
            AxisV = axisV;
            Normal = normal;
            MinU = minU;
            MaxU = maxU;
            MinV = minV;
            MaxV = maxV;
            Tol = tol;
            GridDim = gridDim;
            CellOffsets = cellOffsets;
            Tris2d = tris2d;
            CellTris = cellTris;
            LocalToFrozenFacet = localToFrozenFacet;
        }

        internal bool TryLocateExactFacet(
            Point2d q,
            out int frozenFacetIndex,
            out double l0,
            out double l1,
            out double l2)
        {
            frozenFacetIndex = -1;
            l0 = 0.0;
            l1 = 0.0;
            l2 = 0.0;
            const double ExactInsideTol = 1e-9;
            if (q.X < MinU - ExactInsideTol || q.X > MaxU + ExactInsideTol ||
                q.Y < MinV - ExactInsideTol || q.Y > MaxV + ExactInsideTol)
            {
                return false;
            }

            double spanU = Math.Max(1e-12, MaxU - MinU);
            double spanV = Math.Max(1e-12, MaxV - MinV);
            int cx = Math.Clamp((int)Math.Floor(((q.X - MinU) / spanU) * GridDim), 0, GridDim - 1);
            int cy = Math.Clamp((int)Math.Floor(((q.Y - MinV) / spanV) * GridDim), 0, GridDim - 1);
            int cell = (cy * GridDim) + cx;
            int start = CellOffsets[cell];
            int end = CellOffsets[cell + 1];

            int bestFacet = int.MaxValue;
            double best0 = 0.0;
            double best1 = 0.0;
            double best2 = 0.0;
            for (int i = start; i < end; i++)
            {
                int localTri = CellTris[i];
                (Point2d a, Point2d b, Point2d c) = Tris2d[localTri];
                double v0x = b.X - a.X;
                double v0y = b.Y - a.Y;
                double v1x = c.X - a.X;
                double v1y = c.Y - a.Y;
                double det = (v0x * v1y) - (v1x * v0y);
                if (Math.Abs(det) <= 1e-24)
                {
                    continue;
                }

                double px = q.X - a.X;
                double py = q.Y - a.Y;
                double w1 = ((px * v1y) - (v1x * py)) / det;
                double w2 = ((v0x * py) - (px * v0y)) / det;
                double w0 = 1.0 - w1 - w2;
                if (w0 >= -ExactInsideTol && w1 >= -ExactInsideTol && w2 >= -ExactInsideTol)
                {
                    int frozen = LocalToFrozenFacet[localTri];
                    if (frozen < bestFacet)
                    {
                        double c0 = Math.Max(0.0, w0);
                        double c1 = Math.Max(0.0, w1);
                        double c2 = Math.Max(0.0, w2);
                        double sum = c0 + c1 + c2;
                        if (sum > 0.0)
                        {
                            bestFacet = frozen;
                            best0 = c0 / sum;
                            best1 = c1 / sum;
                            best2 = c2 / sum;
                        }
                    }
                }
            }

            if (bestFacet == int.MaxValue)
            {
                return false;
            }

            frozenFacetIndex = bestFacet;
            l0 = best0;
            l1 = best1;
            l2 = best2;
            return true;
        }

        internal bool ContainsPoint2d(Point2d q)
        {
            if (q.X < MinU - Tol || q.X > MaxU + Tol || q.Y < MinV - Tol || q.Y > MaxV + Tol)
            {
                return false;
            }

            double spanU = Math.Max(1e-12, MaxU - MinU);
            double spanV = Math.Max(1e-12, MaxV - MinV);
            int cx = Math.Clamp((int)Math.Floor(((q.X - MinU) / spanU) * GridDim), 0, GridDim - 1);
            int cy = Math.Clamp((int)Math.Floor(((q.Y - MinV) / spanV) * GridDim), 0, GridDim - 1);
            int cell = (cy * GridDim) + cx;
            double tolSq = Tol * Tol;
            int start = CellOffsets[cell];
            int end = CellOffsets[cell + 1];
            for (int i = start; i < end; i++)
            {
                (Point2d a, Point2d b, Point2d c) = Tris2d[CellTris[i]];
                if (IsPointInOrNearTriangle2d(q, a, b, c, tolSq))
                {
                    return true;
                }
            }

            return false;
        }
    }

    internal static bool TryCreate(Mesh workingMesh, double documentTolerance, out FrozenMeshSource? source)
    {
        source = null;
        if (workingMesh is null || !workingMesh.IsValid ||
            workingMesh.Vertices.Count == 0 || workingMesh.Faces.Count == 0 ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0)
        {
            return false;
        }

        int vCount = workingMesh.Vertices.Count;
        var rawPositions = new Point3d[vCount];
        var rawTopoGroups = new int[vCount];
        for (int v = 0; v < vCount; v++)
        {
            Point3d p = workingMesh.Vertices.Point3dAt(v);
            if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
            {
                return false;
            }

            int tg = workingMesh.TopologyVertices.TopologyVertexIndex(v);
            rawPositions[v] = p;
            rawTopoGroups[v] = tg >= 0 ? tg : v;
        }

        int fCount = workingMesh.Faces.Count;
        var rawFaces = new (int A, int B, int C, int D, bool IsTriangle)[fCount];
        for (int f = 0; f < fCount; f++)
        {
            MeshFace mf = workingMesh.Faces[f];
            if (!mf.IsTriangle && !mf.IsQuad)
            {
                return false;
            }

            rawFaces[f] = (mf.A, mf.B, mf.C, mf.D, mf.IsTriangle);
        }

        return TryCreateFromRawData(rawPositions, rawTopoGroups, rawFaces, documentTolerance, out source);
    }

    internal static bool TryBuildUnmodifiedVertexTargets(
        Mesh mesh,
        double documentTolerance,
        out Vector3d[] positions,
        out Vector3d[] normals)
    {
        positions = Array.Empty<Vector3d>();
        normals = Array.Empty<Vector3d>();
        if (!TryCreate(mesh, documentTolerance, out FrozenMeshSource? frozen) ||
            frozen is null ||
            frozen.OriginalVertexSplitCount != mesh.Vertices.Count)
        {
            return false;
        }

        int count = frozen.Positions.Length;
        positions = new Vector3d[count];
        normals = new Vector3d[count];
        for (int i = 0; i < count; i++)
        {
            Point3d p = frozen.Positions[i];
            positions[i] = new Vector3d(p.X, p.Y, p.Z);
            normals[i] = frozen.Normals[i];
        }

        return true;
    }


    internal static bool TryCreateFromRawData(
        IReadOnlyList<Point3d> rawPositions, IReadOnlyList<int> rawTopoGroups,
        IReadOnlyList<(int A, int B, int C, int D, bool IsTriangle)> rawFaces,
        double documentTolerance, out FrozenMeshSource? source) =>
        FrozenMeshSourceBuilder.TryCreateFromRawData(rawPositions, rawTopoGroups, rawFaces, documentTolerance, out source);

    internal bool TryEvaluateNative(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d planeUv,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        if (side != GeometrySourceSide.Front ||
            (uint)nativeFaceIndex >= (uint)_domains.Length ||
            !double.IsFinite(planeUv.X) || !double.IsFinite(planeUv.Y))
        {
            return false;
        }

        PlanarDomain? dom = _domains[nativeFaceIndex];
        if (dom is null || !dom.ContainsPoint2d(planeUv))
        {
            return false;
        }

        Point3d point = dom.Origin + (dom.AxisU * planeUv.X) + (dom.AxisV * planeUv.Y);
        evaluation = new GeometrySourceEvaluation(nativeFaceIndex, GeometrySourceSide.Front, point, dom.Normal);
        return true;
    }

    internal bool TryEvaluateFacet(
        int frozenFacetIndex,
        Point2d planeUv,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        if ((uint)frozenFacetIndex >= (uint)FacetSourceFace.Length)
        {
            return false;
        }

        int domainId = FacetSourceFace[frozenFacetIndex];
        return domainId >= 0 && TryEvaluateNative(domainId, GeometrySourceSide.Front, planeUv, out evaluation);
    }

    /// <summary>
    /// Locates the exact containing original triangle in <paramref name="domainId"/> and returns normalized
    /// barycentric coordinates with deterministic lowest-facet-index tie-breaking on shared edges.
    /// </summary>
    internal bool TryLocateOriginalFacet(
        int domainId,
        Point2d uv,
        out int frozenFacetIndex,
        out double l0,
        out double l1,
        out double l2)
    {
        frozenFacetIndex = -1;
        l0 = 0.0;
        l1 = 0.0;
        l2 = 0.0;
        if ((uint)domainId >= (uint)_domains.Length ||
            !double.IsFinite(uv.X) || !double.IsFinite(uv.Y) ||
            _domains[domainId] is not { } dom)
        {
            return false;
        }

        return dom.TryLocateExactFacet(uv, out frozenFacetIndex, out l0, out l1, out l2);
    }

    private static bool IsPointInOrNearTriangle2d(Point2d p, Point2d a, Point2d b, Point2d c, double tolSq)
    {
        double v0x = b.X - a.X;
        double v0y = b.Y - a.Y;
        double v1x = c.X - a.X;
        double v1y = c.Y - a.Y;
        double det = (v0x * v1y) - (v1x * v0y);
        if (Math.Abs(det) > 1e-24)
        {
            double px = p.X - a.X;
            double py = p.Y - a.Y;
            double w1 = ((px * v1y) - (v1x * py)) / det;
            double w2 = ((v0x * py) - (px * v0y)) / det;
            double w0 = 1.0 - w1 - w2;
            if (w0 >= -1e-7 && w1 >= -1e-7 && w2 >= -1e-7)
            {
                return true;
            }
        }

        return PointToSegmentDistSq2d(p, a, b) <= tolSq ||
               PointToSegmentDistSq2d(p, b, c) <= tolSq ||
               PointToSegmentDistSq2d(p, c, a) <= tolSq;
    }

    private static double PointToSegmentDistSq2d(Point2d p, Point2d a, Point2d b)
    {
        double vx = b.X - a.X;
        double vy = b.Y - a.Y;
        double lenSq = (vx * vx) + (vy * vy);
        if (lenSq <= 1e-30)
        {
            double dx = p.X - a.X;
            double dy = p.Y - a.Y;
            return (dx * dx) + (dy * dy);
        }

        double t = Math.Clamp((((p.X - a.X) * vx) + ((p.Y - a.Y) * vy)) / lenSq, 0.0, 1.0);
        double rx = a.X + (vx * t) - p.X;
        double ry = a.Y + (vy * t) - p.Y;
        return (rx * rx) + (ry * ry);
    }

    internal static bool TryUnitize(ref Vector3d v)
    {
        if (!double.IsFinite(v.X) || !double.IsFinite(v.Y) || !double.IsFinite(v.Z))
        {
            return false;
        }

        double lenSq = (v.X * v.X) + (v.Y * v.Y) + (v.Z * v.Z);
        if (!double.IsFinite(lenSq) || lenSq <= 1e-24)
        {
            return false;
        }

        double inv = 1.0 / Math.Sqrt(lenSq);
        v = new Vector3d(v.X * inv, v.Y * inv, v.Z * inv);
        return true;
    }

    internal static ulong CanonicalKey(int a, int b)
    {
        uint lo = (uint)Math.Min(a, b);
        uint hi = (uint)Math.Max(a, b);
        return ((ulong)hi << 32) | lo;
    }
}

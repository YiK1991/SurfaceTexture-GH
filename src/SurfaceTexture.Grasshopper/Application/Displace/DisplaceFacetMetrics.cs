using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>UV/spatial facet evaluation, Jacobian condition and max surface edge helpers.</summary>
internal static class DisplaceFacetMetrics
{
    internal static DisplaceTargetEdgeFailure? EvaluateFacet(
        Mesh mesh,
        int a,
        int b,
        int c,
        int textureWidth,
        int textureHeight,
        ref double minimumFootprint,
        ref double minimumRatio,
        ref bool anyTriangle)
    {
        var p0 = mesh.Vertices.Point3dAt(a);
        var p1 = mesh.Vertices.Point3dAt(b);
        var p2 = mesh.Vertices.Point3dAt(c);
        var q0 = mesh.TextureCoordinates[a];
        var q1 = mesh.TextureCoordinates[b];
        var q2 = mesh.TextureCoordinates[c];

        if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2) ||
            !IsFinite(q0) || !IsFinite(q1) || !IsFinite(q2))
        {
            return DisplaceTargetEdgeFailure.NonFiniteCoordinate;
        }

        var u1 = new Vector2d(q1.X - q0.X, q1.Y - q0.Y);
        var u2 = new Vector2d(q2.X - q0.X, q2.Y - q0.Y);
        if (!TryUvCondition(u1, u2, out var ratio))
        {
            return DisplaceTargetEdgeFailure.SingularUvBasis;
        }

        if (ratio < DisplaceQuality.UvConditionMin)
        {
            return DisplaceTargetEdgeFailure.IllConditionedUvBasis;
        }

        if (!TryFootprint(p0, p1, p2, u1, u2, textureWidth, textureHeight, out var footprint))
        {
            return DisplaceTargetEdgeFailure.NonFiniteFootprint;
        }

        if (footprint <= 0.0)
        {
            return DisplaceTargetEdgeFailure.SingularUvBasis;
        }

        anyTriangle = true;
        if (footprint < minimumFootprint)
        {
            minimumFootprint = footprint;
        }

        if (ratio < minimumRatio)
        {
            minimumRatio = ratio;
        }

        return null;
    }

    internal static DisplaceTargetEdgeFailure? FirstFailure(
        DisplaceTargetEdgeFailure? first,
        DisplaceTargetEdgeFailure? second) => first ?? second;

    internal static bool TryUvCondition(Vector2d u1, Vector2d u2, out double ratio)
    {
        ratio = 0.0;
        var g00 = u1.X * u1.X + u1.Y * u1.Y;
        var g01 = u1.X * u2.X + u1.Y * u2.Y;
        var g11 = u2.X * u2.X + u2.Y * u2.Y;
        if (!double.IsFinite(g00) || !double.IsFinite(g01) || !double.IsFinite(g11))
        {
            return false;
        }

        var trace = g00 + g11;
        var disc = Math.Sqrt(Math.Max(0.0, (g00 - g11) * (g00 - g11) + 4.0 * g01 * g01));
        var lambdaMax = 0.5 * (trace + disc);
        if (!double.IsFinite(lambdaMax) || lambdaMax <= 0.0)
        {
            return false;
        }

        var determinant = g00 * g11 - g01 * g01;
        if (determinant <= 0.0 || !double.IsFinite(determinant))
        {
            return false;
        }

        var lambdaMin = determinant / lambdaMax;
        if (!double.IsFinite(lambdaMin) || lambdaMin <= 0.0)
        {
            return false;
        }

        ratio = Math.Sqrt(lambdaMin / lambdaMax);
        return double.IsFinite(ratio) && ratio > 0.0;
    }

    internal static bool TryFootprint(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector2d u1,
        Vector2d u2,
        int textureWidth,
        int textureHeight,
        out double footprint)
    {
        footprint = 0.0;
        var determinant = u1.X * u2.Y - u2.X * u1.Y;
        if (!double.IsFinite(determinant) || determinant == 0.0)
        {
            return false;
        }

        var w1 = new Vector3d(p1.X - p0.X, p1.Y - p0.Y, p1.Z - p0.Z);
        var w2 = new Vector3d(p2.X - p0.X, p2.Y - p0.Y, p2.Z - p0.Z);

        var inv00 = u2.Y / determinant;
        var inv01 = -u2.X / determinant;
        var inv10 = -u1.Y / determinant;
        var inv11 = u1.X / determinant;

        var t1 = new Vector3d(
            w1.X * inv00 + w2.X * inv10,
            w1.Y * inv00 + w2.Y * inv10,
            w1.Z * inv00 + w2.Z * inv10);
        var t2 = new Vector3d(
            w1.X * inv01 + w2.X * inv11,
            w1.Y * inv01 + w2.Y * inv11,
            w1.Z * inv01 + w2.Z * inv11);

        var a = t1 / textureWidth;
        var b = t2 / textureHeight;
        var g00 = a.X * a.X + a.Y * a.Y + a.Z * a.Z;
        var g01 = a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        var g11 = b.X * b.X + b.Y * b.Y + b.Z * b.Z;
        if (!double.IsFinite(g00) || !double.IsFinite(g01) || !double.IsFinite(g11))
        {
            return false;
        }

        var trace = g00 + g11;
        var disc = Math.Sqrt(Math.Max(0.0, (g00 - g11) * (g00 - g11) + 4.0 * g01 * g01));
        var lambdaMax = 0.5 * (trace + disc);
        if (!double.IsFinite(lambdaMax) || lambdaMax <= 0.0)
        {
            return false;
        }

        var detGram = g00 * g11 - g01 * g01;
        if (detGram <= 0.0 || !double.IsFinite(detGram))
        {
            return false;
        }

        var lambdaMin = detGram / lambdaMax;
        if (!double.IsFinite(lambdaMin) || lambdaMin <= 0.0)
        {
            return false;
        }

        footprint = Math.Sqrt(lambdaMin);
        return double.IsFinite(footprint) && footprint > 0.0;
    }

    /// <summary>B3-P2: the three frozen directed world projection axes of IP-03 搂7.12.2.1.</summary>
    internal enum SpatialProjectionAxis
    {
        XY,
        XZ,
        YZ
    }

    /// <summary>
    /// B3-P2: the per-triangle spatial footprint. It builds the unit orthonormal world tangent basis by
    /// Gram-Schmidt, then takes the minimum positive <c>1/sigmaMax</c> over the finite full-rank
    /// XY/XZ/YZ directed projections. A non-finite vertex fails closed, and a facet whose three projections
    /// all fail (non-positive area or all below <see cref="DisplaceQuality.UvConditionMin"/>) is reported unusable.
    /// </summary>
    internal static DisplaceTargetEdgeFailure? EvaluateSpatialFacet(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d normal0,
        Vector3d normal1,
        Vector3d normal2,
        AutoSpatialMappingDefinition spatial,
        int textureWidth,
        int textureHeight,
        ref double minimumFootprint,
        ref double minimumRatio,
        ref bool anyProjection)
    {
        if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2))
        {
            return DisplaceTargetEdgeFailure.NonFiniteCoordinate;
        }

        if (!TryWorldTangentBasis(p0, p1, p2, out var t1, out var t2, out _))
        {
            return DisplaceTargetEdgeFailure.UnsupportedFace;
        }

        var points = new[] { p0, p1, p2 };
        var normals = new[] { normal0, normal1, normal2 };
        bool valid = false;
        for (int index = 0; index < points.Length; index++)
        {
            Vector3d normal = normals[index];
            Point3d anchor = points[index];
            if (!spatial.TryProject(anchor.X, anchor.Y, anchor.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates anchorCoordinates) ||
                !spatial.TryProject(anchor.X + t1.X, anchor.Y + t1.Y, anchor.Z + t1.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates firstCoordinates) ||
                !spatial.TryProject(anchor.X + t2.X, anchor.Y + t2.Y, anchor.Z + t2.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates secondCoordinates))
            {
                return DisplaceTargetEdgeFailure.UnsupportedFace;
            }

            // Core projects every physical chart with the placement-local normal signs.
            valid |= TrySpatialProjection(
                anchorCoordinates, firstCoordinates, secondCoordinates, SpatialProjectionAxis.XY,
                textureWidth, textureHeight, ref minimumFootprint, ref minimumRatio);
            valid |= TrySpatialProjection(
                anchorCoordinates, firstCoordinates, secondCoordinates, SpatialProjectionAxis.XZ,
                textureWidth, textureHeight, ref minimumFootprint, ref minimumRatio);
            valid |= TrySpatialProjection(
                anchorCoordinates, firstCoordinates, secondCoordinates, SpatialProjectionAxis.YZ,
                textureWidth, textureHeight, ref minimumFootprint, ref minimumRatio);
        }

        if (!valid)
        {
            return DisplaceTargetEdgeFailure.UnsupportedFace;
        }

        anyProjection = true;
        return null;
    }

    /// <summary>One spatial projection's <c>1/sigmaMax</c> footprint, or false when it does not participate.</summary>
    internal static bool TrySpatialProjection(
        SpatialProjectionCoordinates anchorCoordinates,
        SpatialProjectionCoordinates firstCoordinates,
        SpatialProjectionCoordinates secondCoordinates,
        SpatialProjectionAxis axis,
        int textureWidth,
        int textureHeight,
        ref double minimumFootprint,
        ref double minimumRatio)
    {
        if (!SpatialPixelPhase(anchorCoordinates, axis, textureWidth, textureHeight,
                out Vector2d anchorPhase) ||
            !SpatialPixelPhase(firstCoordinates, axis, textureWidth, textureHeight, out Vector2d firstPointPhase) ||
            !SpatialPixelPhase(secondCoordinates, axis, textureWidth, textureHeight, out Vector2d secondPointPhase))
        {
            return false;
        }

        // The affine phase at the anchor and its offsets cancel; retain Core's mapping for the derivative.
        var first = new Vector2d(firstPointPhase.X - anchorPhase.X, firstPointPhase.Y - anchorPhase.Y);
        var second = new Vector2d(secondPointPhase.X - anchorPhase.X, secondPointPhase.Y - anchorPhase.Y);
        if (!TrySpatialJacobianCondition(first, second, out var sigmaMax, out var ratio) || ratio < DisplaceQuality.UvConditionMin)
        {
            return false;
        }

        var footprint = 1.0 / sigmaMax;
        if (!double.IsFinite(footprint) || footprint <= 0.0)
        {
            return false;
        }

        if (footprint < minimumFootprint)
        {
            minimumFootprint = footprint;
        }

        if (ratio < minimumRatio)
        {
            minimumRatio = ratio;
        }

        return true;
    }

    /// <summary>Converts a Core spatial projection result to the selected chart's pixel phase.</summary>
    internal static bool SpatialPixelPhase(
        SpatialProjectionCoordinates coordinates,
        SpatialProjectionAxis axis,
        int textureWidth,
        int textureHeight,
        out Vector2d phase)
    {
        phase = default;
        double u = axis switch
        {
            SpatialProjectionAxis.XY => coordinates.Uxy,
            SpatialProjectionAxis.XZ => coordinates.Uxz,
            _ => coordinates.Uyz
        };
        double v = axis switch
        {
            SpatialProjectionAxis.XY => coordinates.Vxy,
            SpatialProjectionAxis.XZ => coordinates.Vxz,
            _ => coordinates.Vyz
        };
        phase = new Vector2d(textureWidth * u, textureHeight * v);
        return double.IsFinite(phase.X) && double.IsFinite(phase.Y);
    }

    /// <summary>
    /// B3-P2: the 2x2 column Gram/eigen condition of the pixel-phase Jacobian. It is the same
    /// double-precision route as <see cref="TryUvCondition"/>, kept separate so the legacy UV estimator is
    /// untouched; it returns <c>sigmaMax</c> as well as the dimension-agnostic <c>sigmaMin/sigmaMax</c>.
    /// </summary>
    internal static bool TrySpatialJacobianCondition(
        Vector2d first,
        Vector2d second,
        out double sigmaMax,
        out double ratio)
    {
        sigmaMax = 0.0;
        ratio = 0.0;
        var g00 = first.X * first.X + first.Y * first.Y;
        var g01 = first.X * second.X + first.Y * second.Y;
        var g11 = second.X * second.X + second.Y * second.Y;
        if (!double.IsFinite(g00) || !double.IsFinite(g01) || !double.IsFinite(g11))
        {
            return false;
        }

        var trace = g00 + g11;
        var disc = Math.Sqrt(Math.Max(0.0, (g00 - g11) * (g00 - g11) + 4.0 * g01 * g01));
        var lambdaMax = 0.5 * (trace + disc);
        if (!double.IsFinite(lambdaMax) || lambdaMax <= 0.0)
        {
            return false;
        }

        var determinant = g00 * g11 - g01 * g01;
        if (determinant <= 0.0 || !double.IsFinite(determinant))
        {
            return false;
        }

        var lambdaMin = determinant / lambdaMax;
        if (!double.IsFinite(lambdaMin) || lambdaMin <= 0.0)
        {
            return false;
        }

        sigmaMax = Math.Sqrt(lambdaMax);
        ratio = Math.Sqrt(lambdaMin / lambdaMax);
        return double.IsFinite(sigmaMax) && sigmaMax > 0.0 && double.IsFinite(ratio) && ratio > 0.0;
    }

    /// <summary>Gram-Schmidt orthonormal tangent basis and unit face normal of one non-degenerate triangle.</summary>
    internal static bool TryWorldTangentBasis(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        out Vector3d t1,
        out Vector3d t2,
        out Vector3d normal)
    {
        t1 = default;
        t2 = default;
        normal = default;
        var e1 = new Vector3d(p1.X - p0.X, p1.Y - p0.Y, p1.Z - p0.Z);
        var e2 = new Vector3d(p2.X - p0.X, p2.Y - p0.Y, p2.Z - p0.Z);
        var length1 = e1.Length;
        if (!double.IsFinite(length1) || length1 <= 0.0)
        {
            return false;
        }

        t1 = new Vector3d(e1.X / length1, e1.Y / length1, e1.Z / length1);
        var cross = Vector3d.CrossProduct(e1, e2);
        var normalLength = cross.Length;
        if (!double.IsFinite(normalLength) || normalLength <= 0.0)
        {
            return false;
        }

        normal = new Vector3d(cross.X / normalLength, cross.Y / normalLength, cross.Z / normalLength);
        var dot = (e2.X * t1.X) + (e2.Y * t1.Y) + (e2.Z * t1.Z);
        var perpendicular = new Vector3d(
            e2.X - (dot * t1.X), e2.Y - (dot * t1.Y), e2.Z - (dot * t1.Z));
        var perpendicularLength = perpendicular.Length;
        if (!double.IsFinite(perpendicularLength) || perpendicularLength <= 0.0)
        {
            return false;
        }

        t2 = new Vector3d(
            perpendicular.X / perpendicularLength,
            perpendicular.Y / perpendicularLength,
            perpendicular.Z / perpendicularLength);
        return IsFinite(t1) && IsFinite(t2) && IsFinite(normal);
    }

    internal static bool IsFinite(Vector3d vector) =>
        double.IsFinite(vector.X) && double.IsFinite(vector.Y) && double.IsFinite(vector.Z);

    internal static Point3d[] WorldCorners(Mesh mesh, MeshFace face)
    {
        var count = face.IsQuad ? 4 : 3;
        var result = new Point3d[4];
        result[0] = mesh.Vertices.Point3dAt(face.A);
        result[1] = mesh.Vertices.Point3dAt(face.B);
        result[2] = mesh.Vertices.Point3dAt(face.C);
        result[3] = count == 4 ? mesh.Vertices.Point3dAt(face.D) : default;
        return result;
    }

    internal static bool IsFinite(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    internal static bool IsWithinSourceWorldMargin(
        Point3d actual,
        Point3d a,
        Point3d b,
        Point3d c,
        double lambdaA,
        double lambdaB,
        double lambdaC,
        double numericalMargin)
    {
        if (!IsFinite(actual) || !IsFinite(a) || !IsFinite(b) || !IsFinite(c) ||
            !double.IsFinite(lambdaA) || !double.IsFinite(lambdaB) || !double.IsFinite(lambdaC) ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        double expectedX = (lambdaA * a.X) + (lambdaB * b.X) + (lambdaC * c.X);
        double expectedY = (lambdaA * a.Y) + (lambdaB * b.Y) + (lambdaC * c.Y);
        double expectedZ = (lambdaA * a.Z) + (lambdaB * b.Z) + (lambdaC * c.Z);
        double errorX = Math.Abs(actual.X - expectedX);
        double errorY = Math.Abs(actual.Y - expectedY);
        double errorZ = Math.Abs(actual.Z - expectedZ);
        double roundoffX = 32.0 * 1.1102230246251565e-16 *
            (Math.Abs(lambdaA * a.X) + Math.Abs(lambdaB * b.X) +
             Math.Abs(lambdaC * c.X) + Math.Abs(expectedX) + Math.Abs(actual.X));
        double roundoffY = 32.0 * 1.1102230246251565e-16 *
            (Math.Abs(lambdaA * a.Y) + Math.Abs(lambdaB * b.Y) +
             Math.Abs(lambdaC * c.Y) + Math.Abs(expectedY) + Math.Abs(actual.Y));
        double roundoffZ = 32.0 * 1.1102230246251565e-16 *
            (Math.Abs(lambdaA * a.Z) + Math.Abs(lambdaB * b.Z) +
             Math.Abs(lambdaC * c.Z) + Math.Abs(expectedZ) + Math.Abs(actual.Z));
        double distance = Math.Sqrt((errorX * errorX) + (errorY * errorY) + (errorZ * errorZ));
        double roundoffDistance = Math.Sqrt((roundoffX * roundoffX) +
            (roundoffY * roundoffY) + (roundoffZ * roundoffZ));
        return double.IsFinite(distance) && double.IsFinite(roundoffDistance) &&
            distance <= numericalMargin + roundoffDistance;
    }

    internal static bool IsFinite(Point2f point) => double.IsFinite(point.X) && double.IsFinite(point.Y);

    internal static bool TryMaxSurfaceEdge(Mesh mesh, out double maxEdge)
    {
        maxEdge = 0.0;
        if (mesh.TopologyEdges.Count == 0)
        {
            return false;
        }

        var maximum = 0.0;
        for (var index = 0; index < mesh.TopologyEdges.Count; index++)
        {
            var pair = mesh.TopologyEdges.GetTopologyVertices(index);
            if (!TryTopologyPoint(mesh, pair.I, out var first) || !TryTopologyPoint(mesh, pair.J, out var second))
            {
                return false;
            }

            var length = first.DistanceTo(second);
            if (!double.IsFinite(length))
            {
                return false;
            }

            if (length > maximum)
            {
                maximum = length;
            }
        }

        maxEdge = maximum;
        return true;
    }

    internal static bool TryGetMaximumSurfaceEdge(Mesh mesh, out double maxEdge) =>
        TryMaxSurfaceEdge(mesh, out maxEdge);

    internal static bool TryTopologyPoint(Mesh mesh, int topologyVertex, out Point3d point)
    {
        point = default;
        var indices = mesh.TopologyVertices.MeshVertexIndices(topologyVertex);
        if (indices is null || indices.Length == 0)
        {
            return false;
        }

        point = mesh.Vertices.Point3dAt(indices[0]);
        return IsFinite(point);
    }
}

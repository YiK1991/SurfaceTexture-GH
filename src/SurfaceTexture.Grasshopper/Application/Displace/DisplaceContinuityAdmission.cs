using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// The one frozen W6 outcome. <see cref="CheckedEdgeCount"/> counts ordinary two-face manifold native edges,
/// <see cref="WitnessedEdgeCount"/> counts the subset that actually carried a UV/chart branch difference, and
/// <see cref="MaximumError"/> is the largest induced field difference seen in document units.
/// </summary>
internal sealed class DisplaceContinuityAdmissionResult
{
    private DisplaceContinuityAdmissionResult(
        bool passed,
        int checkedEdgeCount,
        int witnessedEdgeCount,
        double maximumError,
        int blockingEdgeIndex)
    {
        Passed = passed;
        CheckedEdgeCount = checkedEdgeCount;
        WitnessedEdgeCount = witnessedEdgeCount;
        MaximumError = maximumError;
        BlockingEdgeIndex = blockingEdgeIndex;
    }

    internal bool Passed { get; }

    internal int CheckedEdgeCount { get; }

    internal int WitnessedEdgeCount { get; }

    internal double MaximumError { get; }

    internal int BlockingEdgeIndex { get; }

    internal static DisplaceContinuityAdmissionResult Admitted(
        int checkedEdgeCount,
        int witnessedEdgeCount,
        double maximumError)
        => new(true, checkedEdgeCount, witnessedEdgeCount, maximumError, -1);

    internal static DisplaceContinuityAdmissionResult Blocked(
        int checkedEdgeCount,
        int witnessedEdgeCount,
        double maximumError,
        int blockingEdgeIndex)
        => new(false, checkedEdgeCount, witnessedEdgeCount, maximumError, blockingEdgeIndex);
}

/// <summary>
/// The one private package-local pre-displacement continuity admission (Owner 搂12.16.3 IP08-W6). It enumerates
/// ONLY final Mesh native topology edges, rebuilds each ordinary two-face manifold edge as an aligned adjacent
/// triangle pair through the accepted IP-03 face / current physical-facet traversal plus the current
/// <see cref="MappedCoordinates"/>, and aligns the shared corners only by native topology-vertex identity. The
/// PR281 local dual-pullback witness runs only when the two sides carry different UV/chart branches; an integer
/// Repeat seam passes naturally through the same periodic IP-02 sampler. Intentional Cut partitions, sharp
/// features and non-native virtual quad diagonals are never enumerated because they are not topology edges.
/// </summary>
internal static class DisplaceContinuityAdmission
{
    /// <summary>
    /// The minimal package-local floating-point arithmetic protection floor, in document length units. It is
    /// receipt-backed by the exact-host equal-field / mismatch controls in <c>DisplaceWholeComputeHostChecks.py</c>
    /// and is not a user-visible tolerance. The accepted IP-03 <see cref="MappedCoordinates"/> carries the final
    /// mesh's single-precision corner UVs, so an integer-period equivalence control still shows a small
    /// float32-rounded pullback residual; the frozen floor sits above that measured residual and far below the
    /// material-mismatch controls.
    /// </summary>
    private const double NumericSlack = 1.0e-7;

    internal static DisplaceContinuityAdmissionResult Evaluate(
        Mesh mesh,
        MappedCoordinates coordinates,
        TextureField field,
        TextureNeutral neutral,
        double height,
        double documentAbsoluteTolerance)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(coordinates);
        ArgumentNullException.ThrowIfNull(field);

        if (!mesh.IsValid || mesh.TopologyEdges.Count == 0 ||
            !double.IsFinite(height) || !double.IsFinite(documentAbsoluteTolerance) ||
            documentAbsoluteTolerance <= 0.0)
        {
            return DisplaceContinuityAdmissionResult.Blocked(0, 0, double.PositiveInfinity, -1);
        }

        if (!TryBuildFacetOffsets(mesh, coordinates, out var facetOffsets))
        {
            return DisplaceContinuityAdmissionResult.Blocked(0, 0, double.PositiveInfinity, -1);
        }

        var threshold = Math.Max(NumericSlack, Math.Min(documentAbsoluteTolerance, Math.Abs(height) / 255.0));
        var checkedEdges = 0;
        var witnessedEdges = 0;
        var maximumError = 0.0;

        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connectedFaces is null || connectedFaces.Length != 2)
            {
                continue;
            }

            var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            checkedEdges++;

            if (!TryResolveSeamSide(mesh, coordinates, facetOffsets, connectedFaces[0], pair.I, pair.J, out var sideA) ||
                !TryResolveSeamSide(mesh, coordinates, facetOffsets, connectedFaces[1], pair.I, pair.J, out var sideB))
            {
                return DisplaceContinuityAdmissionResult.Blocked(
                    checkedEdges, witnessedEdges, maximumError, edgeIndex);
            }

            if (sideA.SharedActualA == sideB.SharedActualA && sideA.SharedActualB == sideB.SharedActualB)
            {
                continue;
            }

            witnessedEdges++;
            if (!TryWitnessError(mesh, sideA, sideB, field, neutral, height, out var error))
            {
                return DisplaceContinuityAdmissionResult.Blocked(
                    checkedEdges, witnessedEdges, maximumError, edgeIndex);
            }

            if (error > maximumError)
            {
                maximumError = error;
            }

            if (error > threshold)
            {
                return DisplaceContinuityAdmissionResult.Blocked(
                    checkedEdges, witnessedEdges, maximumError, edgeIndex);
            }
        }

        return DisplaceContinuityAdmissionResult.Admitted(checkedEdges, witnessedEdges, maximumError);
    }

    private static bool TryBuildFacetOffsets(Mesh mesh, MappedCoordinates coordinates, out int[] facetOffsets)
    {
        facetOffsets = new int[mesh.Faces.Count + 1];
        var triangles = 0;
        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            facetOffsets[faceIndex] = triangles;
            var face = mesh.Faces[faceIndex];
            if (face.IsTriangle)
            {
                triangles += 1;
            }
            else if (face.IsQuad)
            {
                triangles += 2;
            }
            else
            {
                return false;
            }
        }

        facetOffsets[mesh.Faces.Count] = triangles;
        return triangles == coordinates.Triangles.Count;
    }

    private static bool TryResolveSeamSide(
        Mesh mesh,
        MappedCoordinates coordinates,
        int[] facetOffsets,
        int faceIndex,
        int topologyA,
        int topologyB,
        out SeamSide side)
    {
        side = default;
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        var face = mesh.Faces[faceIndex];
        var offset = facetOffsets[faceIndex];
        if (face.IsTriangle)
        {
            return TryMatchFacet(mesh, coordinates, offset, face.A, face.B, face.C, topologyA, topologyB, out side);
        }

        if (face.IsQuad)
        {
            return TryMatchFacet(mesh, coordinates, offset, face.A, face.B, face.C, topologyA, topologyB, out side) ||
                   TryMatchFacet(mesh, coordinates, offset + 1, face.A, face.C, face.D, topologyA, topologyB, out side);
        }

        return false;
    }

    private static bool TryMatchFacet(
        Mesh mesh,
        MappedCoordinates coordinates,
        int triangleIndex,
        int c0,
        int c1,
        int c2,
        int topologyA,
        int topologyB,
        out SeamSide side)
    {
        side = default;
        if (triangleIndex < 0 || triangleIndex >= coordinates.Triangles.Count)
        {
            return false;
        }

        var corners = new[] { c0, c1, c2 };
        for (var start = 0; start < 3; start++)
        {
            var first = corners[start];
            var second = corners[(start + 1) % 3];
            var third = corners[(start + 2) % 3];
            if (!IsSharedEdge(mesh, first, second, topologyA, topologyB))
            {
                continue;
            }

            var triangle = coordinates.Triangles[triangleIndex];
            var uvs = new[] { triangle.A, triangle.B, triangle.C };
            var firstUv = uvs[start];
            var secondUv = uvs[(start + 1) % 3];
            var thirdUv = uvs[(start + 2) % 3];

            side = mesh.TopologyVertices.TopologyVertexIndex(first) == topologyA
                ? new SeamSide(first, second, third, firstUv, secondUv, thirdUv)
                : new SeamSide(second, first, third, secondUv, firstUv, thirdUv);
            return true;
        }

        return false;
    }

    private static bool IsSharedEdge(Mesh mesh, int first, int second, int topologyA, int topologyB)
    {
        var firstTopology = mesh.TopologyVertices.TopologyVertexIndex(first);
        var secondTopology = mesh.TopologyVertices.TopologyVertexIndex(second);
        return (firstTopology == topologyA && secondTopology == topologyB) ||
               (firstTopology == topologyB && secondTopology == topologyA);
    }

    private static bool TryWitnessError(
        Mesh mesh,
        SeamSide sideA,
        SeamSide sideB,
        TextureField field,
        TextureNeutral neutral,
        double height,
        out double error)
    {
        // ponytail: the fixed PR281 five-point witness set; add mapped-texel-footprint refinement only when a
        // current material-mismatch fixture aliases on those five points (PR281 F4c).
        error = 0.0;

        var p0 = mesh.Vertices.Point3dAt(sideA.SharedActualA);
        var p1 = mesh.Vertices.Point3dAt(sideA.SharedActualB);
        var pa = mesh.Vertices.Point3dAt(sideA.OppositeActual);
        var pb = mesh.Vertices.Point3dAt(sideB.OppositeActual);
        if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(pa) || !IsFinite(pb))
        {
            return false;
        }

        var length = p1.DistanceTo(p0);
        if (!double.IsFinite(length) || length <= 0.0)
        {
            return false;
        }

        if (!TryPlaceOpposite(p0, p1, pa, length, +1.0, out var localA) ||
            !TryPlaceOpposite(p0, p1, pb, length, -1.0, out var localB))
        {
            return false;
        }

        var origin = new Point2d(0.0, 0.0);
        var far = new Point2d(length, 0.0);
        if (!TryAffineUvMap(origin, far, localA, sideA, out var mapA) ||
            !TryAffineUvMap(origin, far, localB, sideB, out var mapB))
        {
            return false;
        }

        var local = new[]
        {
            origin,
            new Point2d(length / 2.0, 0.0),
            far,
            new Point2d((length + localA.X) / 3.0, localA.Y / 3.0),
            new Point2d((length + localB.X) / 3.0, localB.Y / 3.0),
        };

        for (var index = 0; index < local.Length; index++)
        {
            var uvA = mapA(local[index]);
            var uvB = mapB(local[index]);
            double deltaA;
            double deltaB;
            try
            {
                deltaA = field.DisplacementAt(uvA.U, uvA.V, neutral, height);
                deltaB = field.DisplacementAt(uvB.U, uvB.V, neutral, height);
            }
            catch (ArgumentOutOfRangeException)
            {
                return false;
            }

            if (!double.IsFinite(deltaA) || !double.IsFinite(deltaB))
            {
                return false;
            }

            var difference = Math.Abs(deltaA - deltaB);
            if (difference > error)
            {
                error = difference;
            }
        }

        return true;
    }

    private static bool TryPlaceOpposite(
        Point3d p0,
        Point3d p1,
        Point3d opposite,
        double length,
        double sign,
        out Point2d local)
    {
        local = default;
        var d0 = opposite.DistanceTo(p0);
        var d1 = opposite.DistanceTo(p1);
        if (!double.IsFinite(d0) || !double.IsFinite(d1))
        {
            return false;
        }

        var x = (d0 * d0 + length * length - d1 * d1) / (2.0 * length);
        var ySquared = d0 * d0 - x * x;
        if (!double.IsFinite(x) || !double.IsFinite(ySquared) || ySquared <= 0.0)
        {
            // A degenerate or non-real hinge cannot be unfolded; fail closed rather than admit an unchecked edge.
            return false;
        }

        var y = Math.Sqrt(ySquared);
        if (!double.IsFinite(y) || y <= 0.0)
        {
            return false;
        }

        local = new Point2d(x, sign * y);
        return true;
    }

    private static bool TryAffineUvMap(
        Point2d origin,
        Point2d far,
        Point2d opposite,
        SeamSide side,
        out Func<Point2d, UvPair> map)
    {
        map = static _ => default;
        var dx1 = far.X - origin.X;
        var dy1 = far.Y - origin.Y;
        var dx2 = opposite.X - origin.X;
        var dy2 = opposite.Y - origin.Y;
        var determinant = dx1 * dy2 - dx2 * dy1;
        if (!double.IsFinite(determinant) || determinant == 0.0)
        {
            return false;
        }

        var du1 = side.SharedUvB.U - side.SharedUvA.U;
        var dv1 = side.SharedUvB.V - side.SharedUvA.V;
        var du2 = side.OppositeUv.U - side.SharedUvA.U;
        var dv2 = side.OppositeUv.V - side.SharedUvA.V;

        var gux = (dy2 * du1 - dy1 * du2) / determinant;
        var guy = (dx1 * du2 - dx2 * du1) / determinant;
        var gvx = (dy2 * dv1 - dy1 * dv2) / determinant;
        var gvy = (dx1 * dv2 - dx2 * dv1) / determinant;
        if (!double.IsFinite(gux) || !double.IsFinite(guy) ||
            !double.IsFinite(gvx) || !double.IsFinite(gvy))
        {
            return false;
        }

        var originU = side.SharedUvA.U;
        var originV = side.SharedUvA.V;
        map = point => new UvPair(
            originU + (gux * (point.X - origin.X)) + (guy * (point.Y - origin.Y)),
            originV + (gvx * (point.X - origin.X)) + (gvy * (point.Y - origin.Y)));
        return true;
    }

    private static bool IsFinite(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    private readonly struct SeamSide
    {
        internal SeamSide(
            int sharedActualA,
            int sharedActualB,
            int oppositeActual,
            UvPair sharedUvA,
            UvPair sharedUvB,
            UvPair oppositeUv)
        {
            SharedActualA = sharedActualA;
            SharedActualB = sharedActualB;
            OppositeActual = oppositeActual;
            SharedUvA = sharedUvA;
            SharedUvB = sharedUvB;
            OppositeUv = oppositeUv;
        }

        internal int SharedActualA { get; }

        internal int SharedActualB { get; }

        internal int OppositeActual { get; }

        internal UvPair SharedUvA { get; }

        internal UvPair SharedUvB { get; }

        internal UvPair OppositeUv { get; }
    }

}

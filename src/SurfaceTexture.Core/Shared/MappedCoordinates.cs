using System;
using System.Collections.Generic;
using System.Linq;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct UvPair(double U, double V);

internal readonly record struct TriangleUvs(UvPair A, UvPair B, UvPair C);

internal sealed class MappedCoordinates
{
    private readonly IReadOnlyList<TriangleUvs> _triangles;

    internal MappedCoordinates(IEnumerable<TriangleUvs> triangles)
    {
        ArgumentNullException.ThrowIfNull(triangles);
        _triangles = Array.AsReadOnly(triangles.ToArray());
    }

    internal IReadOnlyList<TriangleUvs> Triangles => _triangles;
}

using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// The one owner of the canonical triangle view of a prepared mesh. A production face is a triangle or a quad; a quad
/// is viewed as two triangles whose split follows the shorter diagonal, which is a geometric choice and not a
/// topological one. W5, the trial and the final report all consume triangles through this type, so the mapping and the
/// identity strings exist once instead of being re-derived by every consumer.
/// </summary>
internal static class WholeMeshTrianglePreparation
{
    internal readonly record struct FacetTriangle(int FaceIndex, string FacetIdentity, int A, int B, int C);

    /// <summary>
    /// The prepared triangles of one mesh, keyed so a consumer that asks for a facet pays a lookup instead of
    /// re-deriving the face. Built once per pass; it holds no mesh reference, so it cannot silently outlive the mesh it
    /// describes.
    /// </summary>
    internal sealed class FacetTriangleTable
    {
        private readonly Dictionary<(int FaceIndex, string FacetIdentity), FacetTriangle> _byFacet;
        private readonly Dictionary<int, string[]> _identitiesByFace;

        internal FacetTriangleTable(IReadOnlyList<FacetTriangle> triangles)
        {
            ArgumentNullException.ThrowIfNull(triangles);
            _byFacet = new Dictionary<(int, string), FacetTriangle>(triangles.Count);
            var identitiesByFace = new Dictionary<int, List<string>>();
            Triangles = triangles;

            foreach (FacetTriangle triangle in triangles)
            {
                _byFacet[(triangle.FaceIndex, triangle.FacetIdentity)] = triangle;
                if (!identitiesByFace.TryGetValue(triangle.FaceIndex, out List<string>? identities))
                {
                    identities = new List<string>(2);
                    identitiesByFace[triangle.FaceIndex] = identities;
                }

                identities.Add(triangle.FacetIdentity);
            }

            _identitiesByFace = new Dictionary<int, string[]>(identitiesByFace.Count);
            foreach (KeyValuePair<int, List<string>> entry in identitiesByFace)
            {
                _identitiesByFace[entry.Key] = entry.Value.ToArray();
            }
        }

        internal IReadOnlyList<FacetTriangle> Triangles { get; }

        internal bool TryGetTriangle(int faceIndex, string? facetIdentity, out FacetTriangle triangle)
        {
            triangle = default;
            return facetIdentity is not null && _byFacet.TryGetValue((faceIndex, facetIdentity), out triangle);
        }

        internal bool TryGetIdentities(int faceIndex, out string[] identities) =>
            _identitiesByFace.TryGetValue(faceIndex, out identities!);
    }

    /// <summary>
    /// The pure rule: given a face's kind, its corner indices and the lengths of the two diagonals, name the canonical
    /// triangles. A triangle has one. A quad splits on the shorter diagonal, so a quad whose diagonals are equal splits
    /// on the AC diagonal. A non-finite diagonal is refused rather than guessed.
    /// </summary>
    internal static bool TryDescribe(
        bool isTriangle,
        bool isQuad,
        double diagonalAC,
        double diagonalBD,
        int a,
        int b,
        int c,
        int d,
        out FacetTriangle[] triangles)
    {
        triangles = Array.Empty<FacetTriangle>();

        if (isTriangle)
        {
            triangles = new[] { new FacetTriangle(-1, "ABC", a, b, c) };
            return true;
        }

        if (!isQuad || !double.IsFinite(diagonalAC) || !double.IsFinite(diagonalBD))
        {
            return false;
        }

        triangles = diagonalAC <= diagonalBD
            ? new[] { new FacetTriangle(-1, "ABC", a, b, c), new FacetTriangle(-1, "ACD", a, c, d) }
            : new[] { new FacetTriangle(-1, "BCD", b, c, d), new FacetTriangle(-1, "BDA", b, d, a) };
        return true;
    }

    /// <summary>The canonical triangles of one face of a real mesh, with the face index filled in.</summary>
    internal static bool TryDescribeFace(Mesh mesh, int faceIndex, out FacetTriangle[] triangles)
    {
        triangles = Array.Empty<FacetTriangle>();
        if (mesh is null || faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        MeshFace face = mesh.Faces[faceIndex];
        if (!face.IsTriangle && !face.IsQuad)
        {
            return false;
        }

        double diagonalAC = 0.0;
        double diagonalBD = 0.0;
        if (face.IsQuad)
        {
            diagonalAC = mesh.Vertices.Point3dAt(face.A).DistanceTo(mesh.Vertices.Point3dAt(face.C));
            diagonalBD = mesh.Vertices.Point3dAt(face.B).DistanceTo(mesh.Vertices.Point3dAt(face.D));
        }

        if (!TryDescribe(face.IsTriangle, face.IsQuad, diagonalAC, diagonalBD,
                face.A, face.B, face.C, face.D, out FacetTriangle[] described))
        {
            return false;
        }

        triangles = new FacetTriangle[described.Length];
        for (int index = 0; index < described.Length; index++)
        {
            triangles[index] = described[index] with { FaceIndex = faceIndex };
        }

        return true;
    }

    /// <summary>The canonical triangles of every production face, as a lookup table built once per pass.</summary>
    internal static FacetTriangleTable PrepareTable(Mesh mesh) => new(Prepare(mesh));

    /// <summary>The canonical triangles of every production face, built once per mesh.</summary>
    internal static IReadOnlyList<FacetTriangle> Prepare(Mesh mesh)
    {
        if (mesh is null || mesh.Faces.Count == 0)
        {
            return Array.Empty<FacetTriangle>();
        }

        var triangles = new List<FacetTriangle>(mesh.Faces.Count);
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (TryDescribeFace(mesh, faceIndex, out FacetTriangle[] described))
            {
                triangles.AddRange(described);
            }
        }

        return triangles;
    }

    /// <summary>The canonical triangle of one facet, or false when that facet is not a production triangle of this mesh.</summary>
    internal static bool TryGetFacetTriangle(
        Mesh mesh, int faceIndex, string? facetIdentity, out FacetTriangle triangle)
    {
        triangle = default;
        if (facetIdentity is null || !TryDescribeFace(mesh, faceIndex, out FacetTriangle[] described))
        {
            return false;
        }

        foreach (FacetTriangle candidate in described)
        {
            if (string.Equals(candidate.FacetIdentity, facetIdentity, StringComparison.Ordinal))
            {
                triangle = candidate;
                return true;
            }
        }

        return false;
    }

    /// <summary>The corner indices of one facet, in the order its identity names them.</summary>
    internal static bool TryGetFacetCorners(
        Mesh mesh, int faceIndex, string? facetIdentity, out int[] corners)
    {
        corners = Array.Empty<int>();
        if (!TryGetFacetTriangle(mesh, faceIndex, facetIdentity, out FacetTriangle triangle))
        {
            return false;
        }

        corners = new[] { triangle.A, triangle.B, triangle.C };
        return true;
    }

    /// <summary>The facet identities of one face, in canonical order.</summary>
    internal static bool TryGetFacetIdentities(Mesh mesh, int faceIndex, out string[] identities)
    {
        identities = Array.Empty<string>();
        if (!TryDescribeFace(mesh, faceIndex, out FacetTriangle[] described) || described.Length == 0)
        {
            return false;
        }

        identities = new string[described.Length];
        for (int index = 0; index < described.Length; index++)
        {
            identities[index] = described[index].FacetIdentity;
        }

        return true;
    }
}

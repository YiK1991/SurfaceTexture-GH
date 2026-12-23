using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// The one owner of a demand's impact region: which faces a split of one face would touch, and whether that region is
/// still free to plan into. It decides only that. It never mutates a mesh, never marks an edge and never admits a
/// candidate, so a change to the conflict rule can be made here without touching construction.
/// </summary>
internal static class RefinementPlanner
{
    /// <summary>Faces grouped by topology vertex, built once per pass.</summary>
    internal sealed class FaceAdjacency
    {
        private readonly List<int>?[] _facesByVertex;

        internal FaceAdjacency(List<int>?[] facesByVertex)
        {
            _facesByVertex = facesByVertex;
        }


        internal IReadOnlyList<int>? FacesAt(int topologyVertex) =>
            topologyVertex >= 0 && topologyVertex < _facesByVertex.Length ? _facesByVertex[topologyVertex] : null;
    }

    /// <summary>
    /// Builds the adjacency, or refuses. A face corner that maps to a negative topology vertex is an unrecognised
    /// topology relation: two faces could then share a vertex that this index cannot name, so a conflict test over the
    /// index would silently call them unrelated. Refusing is the only safe answer - skipping the vertex would let two
    /// conflicting demands be planned into the same pass.
    /// </summary>
    internal static bool TryBuildFaceAdjacency(Mesh mesh, out FaceAdjacency? adjacency, out string? refusal)
    {
        adjacency = null;
        refusal = null;
        if (mesh is null || !mesh.IsValid || mesh.Faces.Count == 0)
        {
            refusal = "UnsafeAdjacency: the mesh has no faces to index.";
            return false;
        }

        int topologyVertexCount = mesh.TopologyVertices.Count;
        if (topologyVertexCount <= 0)
        {
            refusal = "UnsafeAdjacency: the mesh has no topology vertices to index.";
            return false;
        }

        var buckets = new List<int>?[topologyVertexCount];
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            MeshFace face = mesh.Faces[faceIndex];
            int cornerCount = face.IsQuad ? 4 : 3;
            for (int corner = 0; corner < cornerCount; corner++)
            {
                int raw = corner switch
                {
                    0 => face.A,
                    1 => face.B,
                    2 => face.C,
                    _ => face.D
                };
                int vertex = mesh.TopologyVertices.TopologyVertexIndex(raw);
                if (vertex < 0)
                {
                    // Unrecognised topology: refuse the whole index rather than pretend the vertex is unrelated.
                    refusal = "UnsafeAdjacency: face " + faceIndex.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                        " corner " + corner.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                        " has no topology vertex, so face conflicts cannot be decided for this mesh.";
                    return false;
                }

                if (vertex >= topologyVertexCount)
                {
                    refusal = "UnsafeAdjacency: face " + faceIndex.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                        " maps a corner outside the topology vertex range.";
                    return false;
                }

                (buckets[vertex] ??= new List<int>(4)).Add(faceIndex);
            }
        }

        adjacency = new FaceAdjacency(buckets);
        return true;
    }

    /// <summary>
    /// The impact region of one face: the face itself plus every face sharing one of its topology vertices. Returns the
    /// region and whether it is free of the faces already accepted in this pass.
    /// </summary>
    internal sealed class Region
    {
        internal Region(int[] faces, bool isFree)
        {
            Faces = faces;
            IsFree = isFree;
        }

        internal int[] Faces { get; }

        internal bool IsFree { get; }
    }

    internal static bool TryGetImpactRegion(
        Mesh mesh,
        FaceAdjacency adjacency,
        int faceIndex,
        IReadOnlySet<int> acceptedFaces,
        out Region? region,
        out string? refusal)
    {
        region = null;
        refusal = null;
        if (mesh is null || adjacency is null || faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            refusal = "UnsafeAdjacency: the demand face is outside this mesh.";
            return false;
        }

        MeshFace face = mesh.Faces[faceIndex];
        int cornerCount = face.IsQuad ? 4 : 3;
        var faceTopologyVertices = new int[cornerCount];
        for (int corner = 0; corner < cornerCount; corner++)
        {
            int raw = corner switch
            {
                0 => face.A,
                1 => face.B,
                2 => face.C,
                _ => face.D
            };
            int vertex = mesh.TopologyVertices.TopologyVertexIndex(raw);
            if (vertex < 0)
            {
                refusal = "UnsafeAdjacency: demand face " + faceIndex.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                    " has a corner with no topology vertex.";
                return false;
            }

            faceTopologyVertices[corner] = vertex;
        }

        region = CollectRegion(adjacency, faceIndex, faceTopologyVertices, acceptedFaces);
        return true;
    }

    /// <summary>
    /// The region rule without a mesh: given a face's own index, the topology vertices its corners carry and the faces
    /// already accepted, decide the region and whether it is free. Split out so the conflict rule is testable without
    /// Rhino, since the mesh overload only resolves vertices and then calls this.
    /// </summary>
    internal static Region CollectRegion(
        FaceAdjacency adjacency, int faceIndex, int[] faceTopologyVertices, IReadOnlySet<int> acceptedFaces)
    {
        ArgumentNullException.ThrowIfNull(adjacency);
        ArgumentNullException.ThrowIfNull(faceTopologyVertices);
        ArgumentNullException.ThrowIfNull(acceptedFaces);

        var faces = new HashSet<int> { faceIndex };
        foreach (int vertex in faceTopologyVertices)
        {
            IReadOnlyList<int>? sharing = adjacency.FacesAt(vertex);
            if (sharing is null)
            {
                continue;
            }

            foreach (int other in sharing)
            {
                faces.Add(other);
            }
        }

        // Overlaps on the accepted set asks the same question without copying it, and this runs once per demand per
        // pass on meshes of tens of thousands of faces.
        return new Region(System.Linq.Enumerable.ToArray(faces), !acceptedFaces.Overlaps(faces));
    }
}

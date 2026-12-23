using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

internal readonly struct ObservationMeshData
{
    internal ObservationMeshData(
        int faceCount,
        int vertexCount,
        int[] faceCornersFlat,
        bool[] faceIsQuad,
        Point3d[] vertices)
    {
        FaceCount = faceCount;
        VertexCount = vertexCount;
        FaceCornersFlat = faceCornersFlat;
        FaceIsQuad = faceIsQuad;
        Vertices = vertices;
    }

    internal int FaceCount { get; }
    internal int VertexCount { get; }
    internal int[] FaceCornersFlat { get; }
    internal bool[] FaceIsQuad { get; }
    internal Point3d[] Vertices { get; }
}

internal static class ObservationMeshReader
{
internal static ObservationMeshData ReadObservationMeshData(Mesh mesh)
{
int faceCount = mesh.Faces.Count;
int vertexCount = mesh.Vertices.Count;
var flatCorners = new int[faceCount * 4];
var isQuad = new bool[faceCount];
for (int f = 0; f < faceCount; f++)
{
    MeshFace mf = mesh.Faces[f];
    int offset = f * 4;
    flatCorners[offset] = mf.A;
    flatCorners[offset + 1] = mf.B;
    flatCorners[offset + 2] = mf.C;
    flatCorners[offset + 3] = mf.IsQuad ? mf.D : -1;
    isQuad[f] = mf.IsQuad;
}

var vertices = new Point3d[vertexCount];
for (int v = 0; v < vertexCount; v++)
{
    vertices[v] = mesh.Vertices.Point3dAt(v);
}

return new ObservationMeshData(faceCount, vertexCount, flatCorners, isQuad, vertices);
}
}

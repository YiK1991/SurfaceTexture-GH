using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Solve-local W3 input identity and exact read-only snapshot. Reference identity binds the processed field and
/// mapping; the copied native channels detect mutation of the same Mesh instance after certification.
/// </summary>
internal sealed class DisplaceSpatialInputBinding
{
    private readonly Point3d[] _vertices;
    private readonly MeshFace[] _faces;
    private readonly Vector3f[] _normals;
    private readonly Vector3f[] _faceNormals;
    private readonly Point2f[] _textureCoordinates;
    private readonly bool _doublePrecisionVertices;
    private readonly bool _closed;

    private DisplaceSpatialInputBinding(
        Mesh mesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        string contentIdentity,
        Point3d[] vertices,
        MeshFace[] faces,
        Vector3f[] normals,
        Vector3f[] faceNormals,
        Point2f[] textureCoordinates,
        bool doublePrecisionVertices,
        bool closed)
    {
        BoundInputMesh = mesh;
        BoundSpatial = spatial;
        BoundDecodedField = decodedField;
        BoundProcessedField = processedField;
        BoundNeutral = neutral;
        BoundHeight = height;
        BoundDocumentTolerance = documentTolerance;
        BoundNumericalMargin = numericalMargin;
        BoundContentIdentity = contentIdentity;
        _vertices = vertices;
        _faces = faces;
        _normals = normals;
        _faceNormals = faceNormals;
        _textureCoordinates = textureCoordinates;
        _doublePrecisionVertices = doublePrecisionVertices;
        _closed = closed;
    }

    internal Mesh BoundInputMesh { get; }

    internal AutoSpatialMappingDefinition BoundSpatial { get; }

    internal TextureField BoundDecodedField { get; }

    internal SpatialProjectionField BoundProcessedField { get; }

    internal TextureNeutral BoundNeutral { get; }

    internal double BoundHeight { get; }

    internal double BoundDocumentTolerance { get; }

    internal double BoundNumericalMargin { get; }

    internal string BoundContentIdentity { get; }

    internal bool TryEstimateSnapshotPayloadUpperBytes(out long bytes)
    {
        bytes = 0;
        try
        {
            bytes = checked(((long)_vertices.Length * 24L) + ((long)_faces.Length * 16L) +
                ((long)_normals.Length * 12L) + ((long)_faceNormals.Length * 12L) +
                ((long)_textureCoordinates.Length * 8L));
            return true;
        }
        catch (OverflowException)
        {
            return false;
        }
    }

    internal static bool TryCreate(
        Mesh mesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        string contentIdentity,
        out DisplaceSpatialInputBinding? binding)
    {
        binding = null;
        try
        {
            int vertexCount = mesh.Vertices.Count;
            int faceCount = mesh.Faces.Count;
            int normalCount = mesh.Normals.Count;
            int faceNormalCount = mesh.FaceNormals.Count;
            int textureCoordinateCount = mesh.TextureCoordinates.Count;
            _ = checked(((long)vertexCount * 24L) + ((long)faceCount * 16L) +
                ((long)normalCount * 12L) + ((long)faceNormalCount * 12L) +
                ((long)textureCoordinateCount * 8L));

            var vertices = new Point3d[vertexCount];
            for (int index = 0; index < vertexCount; index++)
            {
                vertices[index] = mesh.Vertices.Point3dAt(index);
            }

            var faces = new MeshFace[faceCount];
            for (int index = 0; index < faceCount; index++)
            {
                faces[index] = mesh.Faces[index];
            }

            var normals = new Vector3f[normalCount];
            for (int index = 0; index < normalCount; index++)
            {
                normals[index] = mesh.Normals[index];
            }

            var faceNormals = new Vector3f[faceNormalCount];
            for (int index = 0; index < faceNormalCount; index++)
            {
                faceNormals[index] = mesh.FaceNormals[index];
            }

            var textureCoordinates = new Point2f[textureCoordinateCount];
            for (int index = 0; index < textureCoordinateCount; index++)
            {
                textureCoordinates[index] = mesh.TextureCoordinates[index];
            }

            binding = new DisplaceSpatialInputBinding(
                mesh, spatial, decodedField, processedField, neutral, height, documentTolerance,
                numericalMargin, contentIdentity, vertices, faces, normals, faceNormals,
                textureCoordinates, mesh.Vertices.UseDoublePrecisionVertices, mesh.IsClosed);
            return true;
        }
        catch (OverflowException)
        {
            return false;
        }
        catch (ArgumentOutOfRangeException)
        {
            return false;
        }
    }

    internal bool Matches(
        Mesh mesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        string? contentIdentity)
    {
        if (!ReferenceEquals(BoundInputMesh, mesh) || !ReferenceEquals(BoundSpatial, spatial) ||
            !ReferenceEquals(BoundDecodedField, decodedField) || !ReferenceEquals(BoundProcessedField, processedField) ||
            BoundNeutral != neutral || BoundHeight != height || BoundDocumentTolerance != documentTolerance ||
            BoundNumericalMargin != numericalMargin || !string.Equals(BoundContentIdentity, contentIdentity,
                StringComparison.Ordinal) || mesh is null ||
            mesh.Vertices.Count != _vertices.Length || mesh.Faces.Count != _faces.Length ||
            mesh.Normals.Count != _normals.Length || mesh.FaceNormals.Count != _faceNormals.Length ||
            mesh.TextureCoordinates.Count != _textureCoordinates.Length ||
            mesh.Vertices.UseDoublePrecisionVertices != _doublePrecisionVertices || mesh.IsClosed != _closed)
        {
            return false;
        }

        for (int index = 0; index < _vertices.Length; index++)
        {
            Point3d value = mesh.Vertices.Point3dAt(index);
            if (value.X != _vertices[index].X || value.Y != _vertices[index].Y || value.Z != _vertices[index].Z)
            {
                return false;
            }
        }

        for (int index = 0; index < _faces.Length; index++)
        {
            MeshFace value = mesh.Faces[index];
            MeshFace expected = _faces[index];
            if (value.A != expected.A || value.B != expected.B || value.C != expected.C || value.D != expected.D)
            {
                return false;
            }
        }

        for (int index = 0; index < _normals.Length; index++)
        {
            Vector3f value = mesh.Normals[index];
            Vector3f expected = _normals[index];
            if (value.X != expected.X || value.Y != expected.Y || value.Z != expected.Z)
            {
                return false;
            }
        }

        for (int index = 0; index < _faceNormals.Length; index++)
        {
            Vector3f value = mesh.FaceNormals[index];
            Vector3f expected = _faceNormals[index];
            if (value.X != expected.X || value.Y != expected.Y || value.Z != expected.Z)
            {
                return false;
            }
        }

        for (int index = 0; index < _textureCoordinates.Length; index++)
        {
            Point2f value = mesh.TextureCoordinates[index];
            Point2f expected = _textureCoordinates[index];
            if (value.X != expected.X || value.Y != expected.Y)
            {
                return false;
            }
        }

        return true;
    }
}

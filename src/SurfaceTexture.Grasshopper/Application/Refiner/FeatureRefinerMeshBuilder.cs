using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Final Rhino Mesh construction, cliff snapping and topology state.</summary>
internal static class FeatureRefinerMeshBuilder
{
    internal static Mesh BuildFinalMesh(
        int origFaceCount,
        List<Point3d> pos,
        List<Point2d> uv,
        List<bool> placed,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        bool includeSourceMetadata,
        int passes,
        out W5RefinementBirth birth)
    {
        int rawVertCount = pos.Count;
        int triCount = tris.Count;
        var remap = new int[rawVertCount];
        Array.Fill(remap, -1);

        int denseCount = 0;
        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            if (remap[tri.V0] < 0)
            {
                remap[tri.V0] = denseCount++;
            }

            if (remap[tri.V1] < 0)
            {
                remap[tri.V1] = denseCount++;
            }

            if (remap[tri.V2] < 0)
            {
                remap[tri.V2] = denseCount++;
            }
        }

        var mesh = new Mesh();
        mesh.Vertices.UseDoublePrecisionVertices = true;
        Point2d[]? sourceUvByVertex = includeSourceMetadata ? new Point2d[denseCount] : null;
        bool[]? sourcePlacedByVertex = includeSourceMetadata ? new bool[denseCount] : null;
        var reverseMap = new int[denseCount];
        for (int v = 0; v < rawVertCount; v++)
        {
            int dst = remap[v];
            if (dst >= 0)
            {
                reverseMap[dst] = v;
            }
        }

        for (int dst = 0; dst < denseCount; dst++)
        {
            int src = reverseMap[dst];
            mesh.Vertices.Add(pos[src]);
            if (sourceUvByVertex is not null)
            {
                sourceUvByVertex[dst] = uv[src];
            }

            if (sourcePlacedByVertex is not null)
            {
                sourcePlacedByVertex[dst] = placed[src];
            }
        }

        var origFaceByCurrentFace = new int[triCount];
        var sourceFaceByCurrentFace = new int[triCount];
        var sourceSideByCurrentFace = new GeometrySourceSide[triCount];
        var origQuadDiagCorner = new int[triCount];
        var lambdaFlat = new double[checked(triCount * 4 * 4)];

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            mesh.Faces.AddFace(remap[tri.V0], remap[tri.V1], remap[tri.V2]);
            origFaceByCurrentFace[t] = tri.OrigFace;
            sourceFaceByCurrentFace[t] = tri.SourceFace;
            sourceSideByCurrentFace[t] = tri.SourceSide;
            origQuadDiagCorner[t] = tri.QuadDiagCorner;

            int baseOffset = t * 16;
            WriteVec4(lambdaFlat, baseOffset + 0, tri.L0);
            WriteVec4(lambdaFlat, baseOffset + 4, tri.L1);
            WriteVec4(lambdaFlat, baseOffset + 8, tri.L2);
            WriteVec4(lambdaFlat, baseOffset + 12, tri.L2);
        }

        mesh.FaceNormals.ComputeFaceNormals();
        mesh.Normals.ComputeNormals();

        birth = new W5RefinementBirth(
            origFaceCount,
            origFaceByCurrentFace,
            sourceFaceByCurrentFace,
            sourceUvByVertex,
            origQuadDiagCorner,
            lambdaFlat,
            passes,
            sourcePlacedByVertex,
            sourceSideByCurrentFace);

        return mesh;
    }

    internal static void WriteVec4(double[] dst, int offset, FeatureAwareAdaptiveRefiner.Vec4 w)
    {
        dst[offset] = w.W0;
        dst[offset + 1] = w.W1;
        dst[offset + 2] = w.W2;
        dst[offset + 3] = w.W3;
    }

    internal static void AddTri(
        List<FeatureAwareAdaptiveRefiner.Tri> dst,
        FeatureAwareAdaptiveRefiner.Tri parent,
        int v0,
        int v1,
        int v2,
        FeatureAwareAdaptiveRefiner.Vec4 l0,
        FeatureAwareAdaptiveRefiner.Vec4 l1,
        FeatureAwareAdaptiveRefiner.Vec4 l2)
    {
        dst.Add(new FeatureAwareAdaptiveRefiner.Tri
        {
            V0 = v0,
            V1 = v1,
            V2 = v2,
            OrigFace = parent.OrigFace,
            SourceFace = parent.SourceFace,
            SourceSide = parent.SourceSide,
            QuadDiagCorner = parent.QuadDiagCorner,
            L0 = l0,
            L1 = l1,
            L2 = l2,
        });
    }

    internal static int RegisterEdge(
        ulong key,
        bool degenerate,
        Dictionary<ulong, int> edgeKeyToId,
        List<ulong> edgeIdToKey)
    {
        if (degenerate)
        {
            return -1;
        }

        if (!edgeKeyToId.TryGetValue(key, out int id))
        {
            id = edgeIdToKey.Count;
            edgeKeyToId[key] = id;
            edgeIdToKey.Add(key);
        }

        return id;
    }

    internal static int SelectLongestEdgeIndex(
        double l0Sq,
        ulong k0,
        double l1Sq,
        ulong k1,
        double l2Sq,
        ulong k2)
    {
        const double tieRel = 1e-12;
        double maxLen = Math.Max(l0Sq, Math.Max(l1Sq, l2Sq));
        double tol = maxLen * tieRel;

        int bestIdx = 0;
        double bestLen = l0Sq;
        ulong bestKey = k0;

        if (l1Sq > bestLen + tol || (Math.Abs(l1Sq - bestLen) <= tol && k1 > bestKey))
        {
            bestIdx = 1;
            bestLen = l1Sq;
            bestKey = k1;
        }

        if (l2Sq > bestLen + tol || (Math.Abs(l2Sq - bestLen) <= tol && k2 > bestKey))
        {
            bestIdx = 2;
        }

        return bestIdx;
    }

    internal static ulong CanonicalKey(int a, int b)
    {
        uint lo = (uint)Math.Min(a, b);
        uint hi = (uint)Math.Max(a, b);
        return ((ulong)hi << 32) | lo;
    }

    internal static double TriangleArea(Point3d a, Point3d b, Point3d c)
    {
        return 0.5 * Vector3d.CrossProduct(b - a, c - a).Length;
    }

    internal static int SnapAndAlignSteepCliffs(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double nativeTexelPitch,
        double documentTolerance)
    {
        int vertCount = pos.Count;
        int triCount = tris.Count;
        if (vertCount == 0 || triCount == 0)
        {
            return 0;
        }

        var vertSamples = new double[vertCount];
        var vertValid = new bool[vertCount];
        for (int v = 0; v < vertCount; v++)
        {
            if (FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pos[v], norm[v], out double s))
            {
                vertSamples[v] = s;
                vertValid[v] = true;
            }
        }

        int passesExecuted = 0;

        // Two passes of plateau quad diagonal flipping.
        bool anyFlipped = false;
        for (int flipPass = 0; flipPass < 2; flipPass++)
        {
            int flipped = FeatureRefinerRimTopology.RunPlateauDiagonalFlipPass(
                tris,
                pos,
                norm,
                topoGroup,
                vertSamples,
                vertValid);
            if (flipped == 0)
            {
                break;
            }

            anyFlipped = true;
        }

        if (anyFlipped)
        {
            passesExecuted++;
        }

        // Build vertex eligibility mask and CSR vertex->tri adjacency once before rim smoothing.
        BuildVertexTopologyState(
            tris,
            pos,
            norm,
            topoGroup,
            out int[] vTriOffsets,
            out int[] vTriFlat,
            out bool[] vEligible);

        // Whole-chain contour rim fitting (corner segmentation + line/Taubin fairing + iso-contour Newton snap).
        bool anySmoothed = false;
        for (int smoothPass = 0; smoothPass < 2; smoothPass++)
        {
            int smoothed = FeatureRefinerRimTopology.RunContourRimSmoothPass(
                tris,
                pos,
                norm,
                uv,
                placed,
                sourceProbe,
                placement,
                processedField,
                nativeTexelPitch,
                documentTolerance,
                vertSamples,
                vertValid,
                vTriOffsets,
                vTriFlat,
                vEligible);
            if (smoothed == 0)
            {
                break;
            }

            anySmoothed = true;
        }

        if (anySmoothed)
        {
            passesExecuted++;
        }

        return passesExecuted;
    }

    internal static void BuildVertexTopologyState(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<int> topoGroup,
        out int[] vTriOffsets,
        out int[] vTriFlat,
        out bool[] vEligible)
    {
        int vertCount = pos.Count;
        int triCount = tris.Count;

        int maxTg = 0;
        for (int v = 0; v < vertCount; v++)
        {
            if (topoGroup[v] > maxTg)
            {
                maxTg = topoGroup[v];
            }
        }

        var tgCount = new int[maxTg + 1];
        for (int v = 0; v < vertCount; v++)
        {
            int tg = topoGroup[v];
            if (tg >= 0)
            {
                tgCount[tg]++;
            }
        }

        var vDegree = new int[vertCount];
        var edgeIncCount = new Dictionary<ulong, int>(triCount * 2, EdgeKeyComparer.Instance);
        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            vDegree[tri.V0]++;
            vDegree[tri.V1]++;
            vDegree[tri.V2]++;
            IncrementUndirectedEdge(edgeIncCount, tri.V0, tri.V1);
            IncrementUndirectedEdge(edgeIncCount, tri.V1, tri.V2);
            IncrementUndirectedEdge(edgeIncCount, tri.V2, tri.V0);
        }

        var onBoundary = new bool[vertCount];
        foreach (KeyValuePair<ulong, int> kv in edgeIncCount)
        {
            if (kv.Value != 2)
            {
                int va = (int)(kv.Key & 0xFFFFFFFF);
                int vb = (int)(kv.Key >> 32);
                onBoundary[va] = true;
                onBoundary[vb] = true;
            }
        }

        vTriOffsets = new int[vertCount + 1];
        for (int v = 0; v < vertCount; v++)
        {
            vTriOffsets[v + 1] = vTriOffsets[v] + vDegree[v];
        }

        vTriFlat = new int[vTriOffsets[vertCount]];
        var cursor = new int[vertCount];
        Array.Copy(vTriOffsets, cursor, vertCount);
        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            vTriFlat[cursor[tri.V0]++] = t;
            vTriFlat[cursor[tri.V1]++] = t;
            vTriFlat[cursor[tri.V2]++] = t;
        }

        vEligible = new bool[vertCount];
        for (int v = 0; v < vertCount; v++)
        {
            int tg = topoGroup[v];
            if (tg < 0 || tgCount[tg] != 1 || onBoundary[v])
            {
                continue;
            }

            int start = vTriOffsets[v];
            int end = vTriOffsets[v + 1];
            if (end - start < 3)
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri first = tris[vTriFlat[start]];
            int origFace = first.OrigFace;
            int srcFace = first.SourceFace;
            Vector3d refN = norm[v];
            bool ok = true;
            for (int k = start; k < end; k++)
            {
                FeatureAwareAdaptiveRefiner.Tri tr = tris[vTriFlat[k]];
                if (tr.OrigFace != origFace || tr.SourceFace != srcFace)
                {
                    ok = false;
                    break;
                }

                if ((norm[tr.V0] * refN) < 0.9995 ||
                    (norm[tr.V1] * refN) < 0.9995 ||
                    (norm[tr.V2] * refN) < 0.9995)
                {
                    ok = false;
                    break;
                }
            }

            vEligible[v] = ok;
        }
    }

    internal static void IncrementUndirectedEdge(Dictionary<ulong, int> counts, int a, int b)
    {
        ulong key = CanonicalKey(a, b);
        counts[key] = counts.TryGetValue(key, out int c) ? c + 1 : 1;
    }
}

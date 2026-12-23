using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal static class FinalMeshErrorReport
{
    internal static readonly (double A, double B, double C)[] FacetSampleWeights =
    {
        (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
        (0.6, 0.2, 0.2),
        (0.2, 0.6, 0.2),
        (0.2, 0.2, 0.6),
    };

    internal static void ClassifySpatialProjection(
        in SpatialProjectionCoordinates coordinates,
        int width,
        int height,
        out string direction,
        out bool nearSeam,
        out bool nearBlend)
    {
        static bool NearIntegerPhase(double phase, int dimension)
        {
            double fraction = phase - Math.Floor(phase);
            return Math.Min(fraction, 1.0 - fraction) <= 1.0 / dimension;
        }

        nearSeam = (width > 0 && height > 0) &&
            ((coordinates.Wz > 0.1 &&
                    (NearIntegerPhase(coordinates.Uxy, width) || NearIntegerPhase(coordinates.Vxy, height))) ||
                (coordinates.Wy > 0.1 &&
                    (NearIntegerPhase(coordinates.Uxz, width) || NearIntegerPhase(coordinates.Vxz, height))) ||
                (coordinates.Wx > 0.1 &&
                    (NearIntegerPhase(coordinates.Uyz, width) || NearIntegerPhase(coordinates.Vyz, height))));
        double largest = Math.Max(coordinates.Wz, Math.Max(coordinates.Wy, coordinates.Wx));
        double second = Math.Max(Math.Min(coordinates.Wz, coordinates.Wy),
            Math.Max(Math.Min(coordinates.Wz, coordinates.Wx), Math.Min(coordinates.Wy, coordinates.Wx)));
        nearBlend = largest - second <= 0.1;
        direction = coordinates.Wz >= coordinates.Wy && coordinates.Wz >= coordinates.Wx
            ? "XY" : coordinates.Wy >= coordinates.Wx ? "XZ" : "YZ";
    }

    internal static bool TryComputeSpatialTexelSpan(
        AutoSpatialMappingDefinition? spatial,
        TextureField? decodedField,
        Point3d pt0, Vector3d n0,
        Point3d pt1, Vector3d n1,
        Point3d pt2, Vector3d n2,
        out double texelsU,
        out double texelsV)
    {
        texelsU = 0.0;
        texelsV = 0.0;
        if (spatial is null || decodedField is null || decodedField.Width <= 0 || decodedField.Height <= 0 ||
            !spatial.TryProject(pt0.X, pt0.Y, pt0.Z, n0.X, n0.Y, n0.Z, out SpatialProjectionCoordinates p0) ||
            !spatial.TryProject(pt1.X, pt1.Y, pt1.Z, n1.X, n1.Y, n1.Z, out SpatialProjectionCoordinates p1) ||
            !spatial.TryProject(pt2.X, pt2.Y, pt2.Z, n2.X, n2.Y, n2.Z, out SpatialProjectionCoordinates p2))
        {
            return false;
        }

        static double Span(double a, double b, double c) =>
            Math.Max(a, Math.Max(b, c)) - Math.Min(a, Math.Min(b, c));
        double u = Math.Max(Span(p0.Uxy, p1.Uxy, p2.Uxy),
            Math.Max(Span(p0.Uxz, p1.Uxz, p2.Uxz), Span(p0.Uyz, p1.Uyz, p2.Uyz)));
        double v = Math.Max(Span(p0.Vxy, p1.Vxy, p2.Vxy),
            Math.Max(Span(p0.Vxz, p1.Vxz, p2.Vxz), Span(p0.Vyz, p1.Vyz, p2.Vyz)));
        texelsU = u * decodedField.Width;
        texelsV = v * decodedField.Height;
        return double.IsFinite(texelsU) && double.IsFinite(texelsV);
    }

    internal struct FacetSampleErrorTracker
    {
        internal double Maximum;
        internal double MaxNormal;
        internal double MaxTangent;
        internal double HotspotNormal;
        internal double HotspotTangent;
        internal string? Direction;
        internal bool Seam;
        internal bool Edge;
        internal bool Blend;
        internal int SampleCount;

        internal void Record(
            double errorLength,
            double normalError,
            double tangentLength,
            string direction,
            bool nearSeam,
            bool nearEdge,
            bool nearBlend)
        {
            if (normalError > MaxNormal)
            {
                MaxNormal = normalError;
            }

            if (tangentLength > MaxTangent)
            {
                MaxTangent = tangentLength;
            }

            if (errorLength > Maximum)
            {
                Maximum = errorLength;
                HotspotNormal = normalError;
                HotspotTangent = tangentLength;
                Direction = direction;
                Seam = nearSeam;
                Edge = nearEdge;
                Blend = nearBlend;
            }

            SampleCount++;
        }

        internal readonly double WarningMetric(bool onSharpCrease) =>
            onSharpCrease ? MaxNormal : Maximum;
    }

    internal static DisplaceFinalMeshErrorReport Build(
        Mesh sourceMesh,
        Mesh finalMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        if (sourceMesh is null || finalMesh is null || spatial is null || decodedField is null ||
            processedField is null || !double.IsFinite(height) || !double.IsFinite(documentTolerance) ||
            documentTolerance <= 0.0 || decodedField.Width <= 0 || decodedField.Height <= 0 ||
            !sourceMesh.IsValid || !finalMesh.IsValid || sourceMesh.Vertices.Count != finalMesh.Vertices.Count ||
            sourceMesh.Faces.Count == 0 || sourceMesh.Faces.Count != finalMesh.Faces.Count)
        {
            return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                sourceMesh: sourceMesh,
                finalMesh: finalMesh,
                sourcePts: null,
                sampleNormals: null,
                isCreaseVertex: null,
                earlyFailureNote: "The source-to-final facet and frozen texture correspondence could not be established; an independent in-triangle comparison against the frozen decoded image and final facets would establish it.",
                spatial: spatial,
                decodedField: decodedField,
                processedField: processedField,
                neutral: neutral,
                height: height,
                documentTolerance: documentTolerance,
                contentIdentity: contentIdentity,
                modelUnits: modelUnits);
        }

        if (!DisplaceQuality.TryGetSpatialFrames(sourceMesh, out int[] vertexGroups, out _,
                out double[] angleTotals, out Vector3d[] weightedNormals))
        {
            return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                sourceMesh: sourceMesh,
                finalMesh: finalMesh,
                sourcePts: null,
                sampleNormals: null,
                isCreaseVertex: null,
                earlyFailureNote: "Source continuity frames were unavailable, so no error samples were established; recompute source normals and compare the frozen decoded image at interior facet points.",
                spatial: spatial,
                decodedField: decodedField,
                processedField: processedField,
                neutral: neutral,
                height: height,
                documentTolerance: documentTolerance,
                contentIdentity: contentIdentity,
                modelUnits: modelUnits);
        }

        var groupNormals = new Vector3d[weightedNormals.Length];
        for (int group = 0; group < weightedNormals.Length; group++)
        {
            double length = weightedNormals[group].Length;
            if (!double.IsFinite(length) || length <= 0.0 || !double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0)
            {
                return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                    sourceMesh: sourceMesh,
                    finalMesh: finalMesh,
                    sourcePts: null,
                    sampleNormals: null,
                    isCreaseVertex: null,
                    earlyFailureNote: "A source continuity normal was unavailable, so no error samples were established; recompute source normals and compare the frozen decoded image at interior facet points.",
                    spatial: spatial,
                    decodedField: decodedField,
                    processedField: processedField,
                    neutral: neutral,
                    height: height,
                    documentTolerance: documentTolerance,
                    contentIdentity: contentIdentity,
                    modelUnits: modelUnits);
            }

            groupNormals[group] = weightedNormals[group] / length;
        }

        // Sharp-crease vertices are split into one mesh vertex per incident source face, each holding its own
        // face normal in sourceMesh.Normals while DisplaceQuality.TryGetSpatialFrames averages those normals across
        // the shared TopologyVertex. Using the per-vertex normal avoids projecting crease-incident facets through
        // an averaged bisector normal and distinguishes miter tangential slide from normal surface error.
        var groupVertexCounts = new int[groupNormals.Length];
        for (int vertex = 0; vertex < sourceMesh.Vertices.Count; vertex++)
        {
            groupVertexCounts[vertexGroups[vertex]]++;
        }

        var sampleNormals = new Vector3d[sourceMesh.Vertices.Count];
        var isCreaseVertex = new bool[sourceMesh.Vertices.Count];
        bool hasPerVertexNormals = sourceMesh.Normals.Count == sourceMesh.Vertices.Count;
        const double SharpCreaseNormalAlignmentCos = 0.999;
        for (int vertex = 0; vertex < sourceMesh.Vertices.Count; vertex++)
        {
            Vector3d groupNormal = groupNormals[vertexGroups[vertex]];
            if (hasPerVertexNormals)
            {
                Rhino.Geometry.Vector3f rawNormal = sourceMesh.Normals[vertex];
                var perVertex = new Vector3d(rawNormal.X, rawNormal.Y, rawNormal.Z);
                double len = perVertex.Length;
                if (double.IsFinite(len) && len > 1e-12)
                {
                    perVertex /= len;
                    sampleNormals[vertex] = perVertex;
                    isCreaseVertex[vertex] = groupVertexCounts[vertexGroups[vertex]] >= 2 &&
                        Vector3d.Multiply(perVertex, groupNormal) < SharpCreaseNormalAlignmentCos;
                    continue;
                }
            }

            sampleNormals[vertex] = groupNormal;
        }

        return FinalMeshErrorAccumulator.BuildFromSampleArrays(
            sourceMesh: sourceMesh,
            finalMesh: finalMesh,
            sourcePts: sourceMesh.Vertices.ToPoint3dArray(),
            sampleNormals: sampleNormals,
            isCreaseVertex: isCreaseVertex,
            earlyFailureNote: null,
            spatial: spatial,
            decodedField: decodedField,
            processedField: processedField,
            neutral: neutral,
            height: height,
            documentTolerance: documentTolerance,
            contentIdentity: contentIdentity,
            modelUnits: modelUnits);
    }

    internal static DisplaceFinalMeshErrorReport BuildForFrozenPlanar(
        FrozenMeshSource source,
        in FrozenPlanarDomain domain,
        IReadOnlyList<Point2d> sourceUvByFinalVertex,
        Mesh finalMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        if (source is null || sourceUvByFinalVertex is null || finalMesh is null || spatial is null ||
            decodedField is null || processedField is null || !double.IsFinite(height) ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            decodedField.Width <= 0 || decodedField.Height <= 0 ||
            domain.DomainId < 0 || domain.DomainId >= source.DomainCount ||
            !finalMesh.IsValid || finalMesh.Faces.Count == 0 ||
            sourceUvByFinalVertex.Count != finalMesh.Vertices.Count)
        {
            return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                sourceMesh: null,
                finalMesh: finalMesh,
                sourcePts: null,
                sampleNormals: null,
                isCreaseVertex: null,
                earlyFailureNote: "The frozen planar domain and final vertex UV correspondence could not be established; an independent in-triangle comparison against the frozen decoded image and final facets would establish it.",
                spatial: spatial!,
                decodedField: decodedField!,
                processedField: processedField!,
                neutral: neutral,
                height: height,
                documentTolerance: documentTolerance,
                contentIdentity: contentIdentity,
                modelUnits: modelUnits);
        }

        int vCount = finalMesh.Vertices.Count;
        var sourcePts = new Point3d[vCount];
        var sampleNormals = new Vector3d[vCount];
        var isCreaseVertex = new bool[vCount];
        double uvBoundTol = Math.Max(1e-7, 1e-6 * Math.Max(domain.AMax - domain.AMin, domain.BMax - domain.BMin));
        Vector3d normal = domain.Normal;
        double nLen = normal.Length;
        if (!double.IsFinite(nLen) || nLen <= 1e-12)
        {
            return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                sourceMesh: null,
                finalMesh: finalMesh,
                sourcePts: null,
                sampleNormals: null,
                isCreaseVertex: null,
                earlyFailureNote: "The frozen planar domain normal was unavailable; an independent in-triangle comparison against the frozen decoded image and final facets would establish it.",
                spatial: spatial,
                decodedField: decodedField,
                processedField: processedField,
                neutral: neutral,
                height: height,
                documentTolerance: documentTolerance,
                contentIdentity: contentIdentity,
                modelUnits: modelUnits);
        }

        normal /= nLen;
        for (int i = 0; i < vCount; i++)
        {
            Point2d uv = sourceUvByFinalVertex[i];
            if (!domain.ContainsPlaneUv(spatial.Placement, uv, uvBoundTol))
            {
                return FinalMeshErrorAccumulator.BuildFromSampleArrays(
                    sourceMesh: null,
                    finalMesh: finalMesh,
                    sourcePts: null,
                    sampleNormals: null,
                    isCreaseVertex: null,
                    earlyFailureNote: $"Final vertex {i} pre-displacement UV lies outside the qualified planar domain; no in-triangle error samples were established.",
                    spatial: spatial,
                    decodedField: decodedField,
                    processedField: processedField,
                    neutral: neutral,
                    height: height,
                    documentTolerance: documentTolerance,
                    contentIdentity: contentIdentity,
                    modelUnits: modelUnits);
            }

            sourcePts[i] = domain.WorldFromPlaneUv(uv);
            sampleNormals[i] = normal;
        }

        return FinalMeshErrorAccumulator.BuildFromSampleArrays(
            sourceMesh: null,
            finalMesh: finalMesh,
            sourcePts: sourcePts,
            sampleNormals: sampleNormals,
            isCreaseVertex: isCreaseVertex,
            earlyFailureNote: null,
            spatial: spatial,
            decodedField: decodedField,
            processedField: processedField,
            neutral: neutral,
            height: height,
            documentTolerance: documentTolerance,
            contentIdentity: contentIdentity,
            modelUnits: modelUnits);
    }

    internal static DisplaceFinalMeshErrorReport BuildForFacetDomainEvaluator(
        Mesh? finalMesh,
        IFacetErrorDomainEvaluator? evaluator,
        AutoSpatialMappingDefinition? spatial,
        TextureField? decodedField,
        SpatialProjectionField? processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        var acc = new FinalMeshErrorAccumulator.ReportAccumulators(decodedField, spatial, neutral, height, documentTolerance, contentIdentity, modelUnits);
        try
        {
            acc.CountFinalTriangles(finalMesh);
            if (finalMesh is null || !finalMesh.IsValid || finalMesh.Faces.Count == 0 ||
                evaluator is null || spatial is null || decodedField is null || processedField is null ||
                !double.IsFinite(height) || !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
                decodedField.Width <= 0 || decodedField.Height <= 0)
            {
                acc.Report.MeasurementNote =
                    "The per-facet domain evaluator and frozen texture correspondence could not be established; an independent in-triangle comparison against the frozen decoded image and final facets would establish it.";
                return acc.Report;
            }

            Point3d[] finalPts = finalMesh.Vertices.ToPoint3dArray();
            long uncoveredFacets = 0;

            void EvaluateTriangle(int faceIndex, string facetLabel, int ia, int ib, int ic)
            {
                Point3d fa = finalPts[ia];
                Point3d fb = finalPts[ib];
                Point3d fc = finalPts[ic];
                var tracker = new FacetSampleErrorTracker { Direction = "unknown" };
                bool facetCrease = false;

                if (evaluator.TryPrepareFacet(faceIndex, out PreparedFacetDomain preparedFacet))
                {
                    facetCrease = preparedFacet.IsCreaseFacet;
                    if (facetCrease)
                    {
                        acc.ObservedCreaseFacet = true;
                    }

                    if (preparedFacet.HasTexelSpan)
                    {
                        acc.RecordFacetTexelSpan(preparedFacet.TexelsU, preparedFacet.TexelsV);
                    }
                }

                int okSamples = 0;
                foreach (var w in FacetSampleWeights)
                {
                    if (!evaluator.TryEvaluateSample(
                            faceIndex, w.A, w.B, w.C,
                            out Point3d sourcePoint,
                            out Vector3d sampleNormal,
                            out double expectedDisplacement,
                            out FacetSampleDiagnostics diag))
                    {
                        acc.Notes.Add($"Domain evaluator unavailable at face {faceIndex}:{facetLabel}.");
                        continue;
                    }

                    double normalLength = sampleNormal.Length;
                    if (!double.IsFinite(normalLength) || normalLength <= 0.0 ||
                        !sourcePoint.IsValid || !double.IsFinite(expectedDisplacement))
                    {
                        acc.Notes.Add($"Source sample invalid at face {faceIndex}:{facetLabel}.");
                        continue;
                    }

                    sampleNormal /= normalLength;
                    Point3d finalPoint = new(
                        (fa.X * w.A) + (fb.X * w.B) + (fc.X * w.C),
                        (fa.Y * w.A) + (fb.Y * w.B) + (fc.Y * w.C),
                        (fa.Z * w.A) + (fb.Z * w.B) + (fc.Z * w.C));
                    if (acc.RecordEvaluatedSampleWithDiagnostics(
                            faceIndex, facetLabel, w, sourcePoint, finalPoint, sampleNormal,
                            expectedDisplacement, in diag, ref tracker))
                    {
                        okSamples++;
                    }
                }

                if (okSamples < FacetSampleWeights.Length)
                {
                    uncoveredFacets++;
                }

                acc.CompleteFacet(faceIndex, facetLabel, facetCrease, in tracker);
            }

            for (int faceIndex = 0; faceIndex < finalMesh.Faces.Count; faceIndex++)
            {
                MeshFace ff = finalMesh.Faces[faceIndex];
                if (ff.IsTriangle)
                {
                    EvaluateTriangle(faceIndex, "ABC", ff.A, ff.B, ff.C);
                }
                else if (ff.IsQuad)
                {
                    Point3d a = finalPts[ff.A], b = finalPts[ff.B], c = finalPts[ff.C], d = finalPts[ff.D];
                    double ac = a.DistanceTo(c);
                    double bd = b.DistanceTo(d);
                    if (!double.IsFinite(ac) || !double.IsFinite(bd))
                    {
                        acc.Notes.Add($"Quad diagonal unavailable at face {faceIndex}; later facets were not sampled.");
                        break;
                    }

                    if (ac <= bd)
                    {
                        EvaluateTriangle(faceIndex, "ABC", ff.A, ff.B, ff.C);
                        EvaluateTriangle(faceIndex, "ACD", ff.A, ff.C, ff.D);
                    }
                    else
                    {
                        EvaluateTriangle(faceIndex, "BCD", ff.B, ff.C, ff.D);
                        EvaluateTriangle(faceIndex, "BDA", ff.B, ff.D, ff.A);
                    }
                }
                else
                {
                    acc.Notes.Add($"Face {faceIndex} cannot be represented as triangles; later facets were not sampled.");
                    break;
                }
            }

            if (uncoveredFacets > 0)
            {
                acc.Notes.Add($"{uncoveredFacets} facet(s) had uncovered domain evaluation samples.");
            }

            acc.AppendFinalNotes();
            return acc.Report;
        }
        catch (Exception exception)
        {
            acc.Report.MeasurementNote = "Sampled error report stopped early: " + exception.GetType().Name + ". Complete the independent in-triangle comparison against the frozen decoded image and final facets to establish the missing measurements.";
            return acc.Report;
        }
        finally
        {
            acc.FinalizeAndStopTimer();
        }
    }

}

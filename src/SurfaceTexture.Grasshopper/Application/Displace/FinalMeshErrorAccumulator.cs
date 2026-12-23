using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Distribution percentile accumulators and facet-sample report builder backing <see cref="FinalMeshErrorReport"/>.
/// </summary>
internal static class FinalMeshErrorAccumulator
{
    internal sealed class ErrorDistributionAccumulator
    {
        private const int MinimumExponent = -256;
        private const int MaximumExponent = 256;
        private const int MantissaBins = 16;
        private readonly long[] _bins = new long[(MaximumExponent - MinimumExponent + 1) * MantissaBins];
        private long _count;
        private double _maximum;

        internal long Count => _count;

        internal void Add(double value)
        {
            if (!double.IsFinite(value) || value < 0.0) return;
            _count++;
            _maximum = Math.Max(_maximum, value);
            int index;
            if (value == 0.0)
            {
                index = 0;
            }
            else
            {
                int exponent = Math.ILogB(value);
                int boundedExponent = Math.Clamp(exponent, MinimumExponent, MaximumExponent);
                double mantissa = Math.ScaleB(value, -exponent) - 1.0;
                int mantissaBin = Math.Clamp((int)(mantissa * MantissaBins), 0, MantissaBins - 1);
                index = ((boundedExponent - MinimumExponent) * MantissaBins) + mantissaBin;
            }

            _bins[index]++;
        }

        internal DisplaceErrorDistribution Snapshot()
        {
            return new DisplaceErrorDistribution(_count, _maximum,
                Quantile(0.99), Quantile(0.95), Quantile(0.50));
        }

        private double Quantile(double fraction)
        {
            if (_count == 0) return 0.0;
            long rank = Math.Max(1L, (long)Math.Ceiling(_count * fraction));
            long seen = 0;
            for (int index = 0; index < _bins.Length; index++)
            {
                seen += _bins[index];
                if (seen < rank) continue;
                if (index == 0) return 0.0;
                int exponent = (index / MantissaBins) + MinimumExponent;
                int mantissaBin = index % MantissaBins;
                double edge = Math.ScaleB(1.0 + ((mantissaBin + 1.0) / MantissaBins), exponent);
                return double.IsFinite(edge) ? Math.Min(edge, _maximum) : _maximum;
            }

            return _maximum;
        }
    }

    internal sealed class ReportAccumulators
    {
        private readonly AutoSpatialMappingDefinition? _spatial;
        private readonly TextureField? _decodedField;
        private readonly System.Diagnostics.Stopwatch _timer;
        private readonly ErrorDistributionAccumulator _absolute = new();
        private readonly ErrorDistributionAccumulator _normal = new();
        private readonly ErrorDistributionAccumulator _tangential = new();
        private readonly ErrorDistributionAccumulator _seamErrors = new();
        private readonly ErrorDistributionAccumulator _edgeErrors = new();
        private readonly ErrorDistributionAccumulator _blendErrors = new();
        private readonly Dictionary<string, ErrorDistributionAccumulator> _directionErrors = new(StringComparer.Ordinal);
        private readonly List<DisplaceFacetErrorHotspot> _hotspots = new(5);
        private long _trianglesAboveReference;
        private double _creaseTangentialMax;
        private bool _haveTexelSpan;
        private double _maximumTexelsU;
        private double _maximumTexelsV;

        internal ReportAccumulators(
            TextureField? decodedField,
            AutoSpatialMappingDefinition? spatial,
            TextureNeutral _,
            double height,
            double documentTolerance,
            string? contentIdentity,
            string modelUnits)
        {
            _timer = System.Diagnostics.Stopwatch.StartNew();
            _decodedField = decodedField;
            _spatial = spatial;
            Report = new DisplaceFinalMeshErrorReport
            {
                ReliefHeight = height,
                ModelUnits = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits,
                TextureContentIdentity = contentIdentity,
                ImageTilePeriodU = decodedField?.Width ?? 0,
                ImageTilePeriodV = decodedField?.Height ?? 0,
                ShortestExactMotifPeriodTexelsU = decodedField?.ShortestExactRepeatPeriodU,
                ShortestExactMotifPeriodTexelsV = decodedField?.ShortestExactRepeatPeriodV,
            };

            if (double.IsFinite(height) && double.IsFinite(documentTolerance) && documentTolerance > 0.0)
            {
                const double warningHeightFraction = 0.1;
                Report.WarningReference = Math.Max(Math.Abs(height) * warningHeightFraction, documentTolerance);
            }
        }

        internal DisplaceFinalMeshErrorReport Report { get; }

        internal List<string> Notes { get; } = new();

        internal bool ObservedCreaseFacet { get; set; }

        internal void CountFinalTriangles(Mesh? finalMesh)
        {
            if (finalMesh is null)
            {
                return;
            }

            for (int face = 0; face < finalMesh.Faces.Count; face++)
            {
                Report.TriangleCount += finalMesh.Faces[face].IsQuad ? 2 : 1;
            }
        }

        internal bool TryRecordFacetTexelSpan(
            Point3d pt0, Vector3d n0,
            Point3d pt1, Vector3d n1,
            Point3d pt2, Vector3d n2)
        {
            if (!FinalMeshErrorReport.TryComputeSpatialTexelSpan(_spatial, _decodedField, pt0, n0, pt1, n1, pt2, n2, out double texelsU, out double texelsV))
            {
                return false;
            }

            RecordFacetTexelSpan(texelsU, texelsV);
            return true;
        }

        internal void RecordFacetTexelSpan(double texelsU, double texelsV)
        {
            if (!double.IsFinite(texelsU) || !double.IsFinite(texelsV))
            {
                return;
            }

            _maximumTexelsU = Math.Max(_maximumTexelsU, texelsU);
            _maximumTexelsV = Math.Max(_maximumTexelsV, texelsV);
            _haveTexelSpan = true;
            if (_decodedField is not null && _decodedField.Width > 0 && texelsU >= _decodedField.Width)
            {
                Report.FacetsAtLeastOneRepeatU++;
            }

            if (_decodedField is not null && _decodedField.Height > 0 && texelsV >= _decodedField.Height)
            {
                Report.FacetsAtLeastOneRepeatV++;
            }
        }

        internal bool RecordEvaluatedSample(
            int faceIndex,
            string facet,
            (double A, double B, double C) w,
            Point3d sourcePoint,
            Point3d finalPoint,
            Vector3d sampleNormal,
            double expectedDisplacement,
            bool forceSeamOrBlend,
            ref FinalMeshErrorReport.FacetSampleErrorTracker tracker)
        {
            string direction = "unknown";
            bool nearSeam = forceSeamOrBlend;
            bool nearBlend = false;
            if (_spatial is not null && _decodedField is not null &&
                _spatial.TryProject(sourcePoint.X, sourcePoint.Y, sourcePoint.Z,
                    sampleNormal.X, sampleNormal.Y, sampleNormal.Z, out SpatialProjectionCoordinates coordinates))
            {
                FinalMeshErrorReport.ClassifySpatialProjection(
                    in coordinates, _decodedField.Width, _decodedField.Height,
                    out direction, out bool spatialSeam, out nearBlend);
                nearSeam |= spatialSeam;
            }

            var diagnostics = new FacetSampleDiagnostics(direction, nearSeam, nearBlend);
            return RecordEvaluatedSampleWithDiagnostics(
                faceIndex, facet, w, sourcePoint, finalPoint, sampleNormal,
                expectedDisplacement, in diagnostics, ref tracker);
        }

        internal bool RecordEvaluatedSampleWithDiagnostics(
            int faceIndex,
            string facet,
            (double A, double B, double C) w,
            Point3d sourcePoint,
            Point3d finalPoint,
            Vector3d sampleNormal,
            double expectedDisplacement,
            in FacetSampleDiagnostics diagnostics,
            ref FinalMeshErrorReport.FacetSampleErrorTracker tracker)
        {
            Point3d expectedPoint = sourcePoint + (sampleNormal * expectedDisplacement);
            Vector3d error = finalPoint - expectedPoint;
            double signedNormal = Vector3d.Multiply(error, sampleNormal);
            Vector3d tangentError = error - (sampleNormal * signedNormal);
            double errorLength = error.Length;
            double normalError = Math.Abs(signedNormal);
            double tangentLength = tangentError.Length;
            if (!double.IsFinite(errorLength) || !double.IsFinite(normalError) || !double.IsFinite(tangentLength))
            {
                Notes.Add($"Non-finite deviation at face {faceIndex}:{facet}.");
                return false;
            }

            string direction = string.IsNullOrWhiteSpace(diagnostics.Direction) ? "unknown" : diagnostics.Direction;
            bool nearSeam = diagnostics.NearSeam;
            bool nearBlend = diagnostics.NearBlend;

            _absolute.Add(errorLength);
            _normal.Add(normalError);
            _tangential.Add(tangentLength);
            Report.InTriangleSampleCount++;
            bool nearEdge = Math.Min(w.A, Math.Min(w.B, w.C)) <= 0.2;
            tracker.Record(errorLength, normalError, tangentLength, direction, nearSeam, nearEdge, nearBlend);

            if (!_directionErrors.TryGetValue(direction, out ErrorDistributionAccumulator? directionAccumulator))
            {
                directionAccumulator = new ErrorDistributionAccumulator();
                _directionErrors.Add(direction, directionAccumulator);
            }

            directionAccumulator.Add(errorLength);
            if (nearSeam) _seamErrors.Add(errorLength);
            if (nearEdge) _edgeErrors.Add(errorLength);
            if (nearBlend) _blendErrors.Add(errorLength);
            return true;
        }

        internal void CompleteFacet(int faceIndex, string facet, bool facetOnSharpCrease, in FinalMeshErrorReport.FacetSampleErrorTracker tracker)
        {
            double warningMetric = tracker.WarningMetric(facetOnSharpCrease);
            if (tracker.SampleCount > 0 && Report.WarningReference is double reference && warningMetric > reference)
            {
                _trianglesAboveReference++;
            }

            if (facetOnSharpCrease && tracker.SampleCount > 0 && tracker.MaxTangent > _creaseTangentialMax)
            {
                _creaseTangentialMax = tracker.MaxTangent;
            }

            if (tracker.Maximum > 0.0)
            {
                var hotspot = new DisplaceFacetErrorHotspot(faceIndex, facet, tracker.Direction ?? "unknown",
                    tracker.Maximum, tracker.HotspotNormal, tracker.HotspotTangent, tracker.Seam, tracker.Edge, tracker.Blend);
                if (_hotspots.Count < 5) _hotspots.Add(hotspot);
                else
                {
                    int minimumIndex = 0;
                    for (int i = 1; i < _hotspots.Count; i++)
                        if (_hotspots[i].MaximumDeviation < _hotspots[minimumIndex].MaximumDeviation) minimumIndex = i;
                    if (hotspot.MaximumDeviation > _hotspots[minimumIndex].MaximumDeviation)
                        _hotspots[minimumIndex] = hotspot;
                }
            }
        }

        internal void AppendFinalNotes()
        {
            if (ObservedCreaseFacet && Report.WarningReference is double creaseWarningRef &&
                _normal.Count > 0 && _tangential.Count > 0)
            {
                double normalMax = _normal.Snapshot().Maximum;
                double creaseTangentialMax = _creaseTangentialMax;
                if (creaseTangentialMax > creaseWarningRef)
                {
                    if (normalMax <= creaseWarningRef)
                    {
                        Notes.Add("Surface normal error stayed within the reference while sharp-crease facets exhibited tangential deviation relative to single-face targets; shared-edge miter positions and adjacent-facet transitions require per-station verification.");
                    }
                    else if (creaseTangentialMax > normalMax * 2.0)
                    {
                        Notes.Add("Sharp-crease facets exhibited tangential deviation exceeding surface normal error relative to single-face targets; shared-edge miter positions and adjacent-facet transitions require per-station verification.");
                    }
                }
            }

            if (Report.InTriangleSampleCount != (long)Report.TriangleCount * 4L)
                Notes.Add($"Observed {Report.InTriangleSampleCount} of {(long)Report.TriangleCount * 4L} planned deterministic interior samples.");
        }

        internal void FinalizeAndStopTimer()
        {
            Report.PlannedInTriangleSampleCount = (long)Report.TriangleCount * 4L;
            Report.InTriangleSampleCount = _absolute.Count;
            bool distributionCountsAgree = _normal.Count == _absolute.Count &&
                _tangential.Count == _absolute.Count;
            Report.MeasurementStatus = _absolute.Count == 0 || Report.PlannedInTriangleSampleCount == 0
                ? DisplaceFinalMeshErrorReport.NotMeasured
                : !distributionCountsAgree || _absolute.Count > Report.PlannedInTriangleSampleCount
                    ? DisplaceFinalMeshErrorReport.Inconsistent
                    : _absolute.Count == Report.PlannedInTriangleSampleCount
                        ? DisplaceFinalMeshErrorReport.SampledOnly
                        : DisplaceFinalMeshErrorReport.Partial;
            Report.AbsoluteDeviation = _absolute.Count > 0 ? _absolute.Snapshot() : null;
            Report.NormalDeviation = _normal.Count > 0 ? _normal.Snapshot() : null;
            Report.TangentialDeviation = _tangential.Count > 0 ? _tangential.Snapshot() : null;
            Report.NearRepeatSeam = _seamErrors.Count > 0
                ? new DisplaceErrorRegion(_seamErrors.Count, _seamErrors.Snapshot().Maximum)
                : null;
            Report.NearTriangleEdge = _edgeErrors.Count > 0
                ? new DisplaceErrorRegion(_edgeErrors.Count, _edgeErrors.Snapshot().Maximum)
                : null;
            Report.NearProjectionBlendBoundary = _blendErrors.Count > 0
                ? new DisplaceErrorRegion(_blendErrors.Count, _blendErrors.Snapshot().Maximum)
                : null;
            Report.ProjectionDirections = _directionErrors.ToDictionary(
                pair => pair.Key,
                pair => new DisplaceErrorRegion(pair.Value.Count, pair.Value.Snapshot().Maximum),
                StringComparer.Ordinal);
            Report.Hotspots = _hotspots.OrderByDescending(item => item.MaximumDeviation).ToArray();
            Report.SampledFacetsExceedingWarningReference = _trianglesAboveReference;
            Report.TrianglesExceedingWarningReference =
                Report.MeasurementStatus == DisplaceFinalMeshErrorReport.SampledOnly &&
                Report.WarningReference is not null
                    ? _trianglesAboveReference
                    : null;
            Report.MaximumTexelsPerFacetU = _haveTexelSpan ? _maximumTexelsU : null;
            Report.MaximumTexelsPerFacetV = _haveTexelSpan ? _maximumTexelsV : null;
            if (Notes.Count > 0)
            {
                string noteText = string.Join(" ", Notes.Distinct());
                Report.MeasurementNote = string.IsNullOrWhiteSpace(Report.MeasurementNote)
                    ? noteText
                    : Report.MeasurementNote + " " + noteText;
            }

            if (Report.MeasurementStatus != DisplaceFinalMeshErrorReport.SampledOnly &&
                string.IsNullOrWhiteSpace(Report.MeasurementNote))
            {
                Report.MeasurementNote = Report.MeasurementStatus switch
                {
                    DisplaceFinalMeshErrorReport.NotMeasured =>
                        "No valid in-triangle samples were collected; complete the independent comparison against the frozen decoded image and final facets.",
                    DisplaceFinalMeshErrorReport.Inconsistent =>
                        "The observed sample and distribution counts disagree; complete the independent comparison against the frozen decoded image and final facets.",
                    _ => "The in-triangle sample set stopped before all planned samples were collected; complete the independent comparison against the frozen decoded image and final facets."
                };
            }

            _timer.Stop();
            Report.ElapsedMilliseconds = _timer.Elapsed.TotalMilliseconds;
        }
    }

    internal static DisplaceFinalMeshErrorReport BuildFromSampleArrays(
        Mesh? sourceMesh,
        Mesh? finalMesh,
        Point3d[]? sourcePts,
        Vector3d[]? sampleNormals,
        bool[]? isCreaseVertex,
        string? earlyFailureNote,
        AutoSpatialMappingDefinition? spatial,
        TextureField? decodedField,
        SpatialProjectionField? processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        var acc = new ReportAccumulators(decodedField, spatial, neutral, height, documentTolerance, contentIdentity, modelUnits);
        try
        {
            acc.CountFinalTriangles(finalMesh);
            if (earlyFailureNote is not null ||
                finalMesh is null || sourcePts is null || sampleNormals is null || isCreaseVertex is null ||
                spatial is null || decodedField is null || processedField is null)
            {
                acc.Report.MeasurementNote = earlyFailureNote ??
                    "The source-to-final facet and frozen texture correspondence could not be established; an independent in-triangle comparison against the frozen decoded image and final facets would establish it.";
                return acc.Report;
            }

            Point3d[] finalPts = finalMesh.Vertices.ToPoint3dArray();

            bool TrySampleFacet(int faceIndex, string facet, int ia, int ib, int ic)
            {
                if (!acc.TryRecordFacetTexelSpan(
                        sourcePts[ia], sampleNormals[ia],
                        sourcePts[ib], sampleNormals[ib],
                        sourcePts[ic], sampleNormals[ic]))
                {
                    acc.Notes.Add($"Projected texel span unavailable at face {faceIndex}:{facet}.");
                }

                Point3d sa = sourcePts[ia], sb = sourcePts[ib], sc = sourcePts[ic];
                Point3d fa = finalPts[ia], fb = finalPts[ib], fc = finalPts[ic];
                Vector3d na = sampleNormals[ia], nb = sampleNormals[ib], nc = sampleNormals[ic];
                bool facetOnSharpCrease = isCreaseVertex[ia] || isCreaseVertex[ib] || isCreaseVertex[ic];
                if (facetOnSharpCrease) acc.ObservedCreaseFacet = true;
                var tracker = new FinalMeshErrorReport.FacetSampleErrorTracker { Direction = "unknown" };

                foreach (var w in FinalMeshErrorReport.FacetSampleWeights)
                {
                    Point3d sourcePoint = new(
                        (sa.X * w.A) + (sb.X * w.B) + (sc.X * w.C),
                        (sa.Y * w.A) + (sb.Y * w.B) + (sc.Y * w.C),
                        (sa.Z * w.A) + (sb.Z * w.B) + (sc.Z * w.C));
                    Point3d finalPoint = new(
                        (fa.X * w.A) + (fb.X * w.B) + (fc.X * w.C),
                        (fa.Y * w.A) + (fb.Y * w.B) + (fc.Y * w.C),
                        (fa.Z * w.A) + (fb.Z * w.B) + (fc.Z * w.C));
                    Vector3d sampleNormal = (na * w.A) + (nb * w.B) + (nc * w.C);
                    double normalLength = sampleNormal.Length;
                    if (!double.IsFinite(normalLength) || normalLength <= 0.0)
                    {
                        acc.Notes.Add($"Source normal interpolation unavailable at face {faceIndex}:{facet}.");
                        continue;
                    }

                    sampleNormal /= normalLength;
                    if (!spatial.TryProject(sourcePoint.X, sourcePoint.Y, sourcePoint.Z,
                            sampleNormal.X, sampleNormal.Y, sampleNormal.Z, out SpatialProjectionCoordinates coordinates) ||
                        !processedField.TryDisplacement(coordinates, neutral, height, out double expectedDisplacement))
                    {
                        acc.Notes.Add($"Frozen image mapping could not be sampled at face {faceIndex}:{facet}.");
                        continue;
                    }

                    acc.RecordEvaluatedSample(
                        faceIndex, facet, w, sourcePoint, finalPoint, sampleNormal,
                        expectedDisplacement, forceSeamOrBlend: false, ref tracker);
                }

                acc.CompleteFacet(faceIndex, facet, facetOnSharpCrease, in tracker);
                return true;
            }

            Mesh topologySource = sourceMesh ?? finalMesh;
            int faceCount = topologySource.Faces.Count;
            if (topologySource.Faces.TriangleCount == faceCount && finalMesh.Faces.TriangleCount == faceCount)
            {
                int[] sourceTriIndices = topologySource.Faces.ToIntArray(true);
                int[] finalTriIndices = sourceMesh is null ? sourceTriIndices : finalMesh.Faces.ToIntArray(true);
                for (int faceIndex = 0; faceIndex < faceCount; faceIndex++)
                {
                    int baseIdx = faceIndex * 3;
                    int sa = sourceTriIndices[baseIdx];
                    int sb = sourceTriIndices[baseIdx + 1];
                    int sc = sourceTriIndices[baseIdx + 2];
                    if (sa != finalTriIndices[baseIdx] ||
                        sb != finalTriIndices[baseIdx + 1] ||
                        sc != finalTriIndices[baseIdx + 2])
                    {
                        acc.Notes.Add($"Source-to-final facet identity changed at face {faceIndex}; later facets were not sampled.");
                        break;
                    }

                    TrySampleFacet(faceIndex, "ABC", sa, sb, sc);
                }
            }
            else
            {
                for (int faceIndex = 0; faceIndex < faceCount; faceIndex++)
                {
                    MeshFace sf = topologySource.Faces[faceIndex];
                    MeshFace ff = sourceMesh is null ? sf : finalMesh.Faces[faceIndex];
                    if (sf.IsTriangle != ff.IsTriangle || sf.IsQuad != ff.IsQuad ||
                        sf.A != ff.A || sf.B != ff.B || sf.C != ff.C || sf.D != ff.D)
                    {
                        acc.Notes.Add($"Source-to-final facet identity changed at face {faceIndex}; later facets were not sampled.");
                        break;
                    }

                    if (sf.IsTriangle)
                    {
                        TrySampleFacet(faceIndex, "ABC", sf.A, sf.B, sf.C);
                    }
                    else if (sf.IsQuad)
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
                            TrySampleFacet(faceIndex, "ABC", sf.A, sf.B, sf.C);
                            TrySampleFacet(faceIndex, "ACD", sf.A, sf.C, sf.D);
                        }
                        else
                        {
                            TrySampleFacet(faceIndex, "BCD", sf.B, sf.C, sf.D);
                            TrySampleFacet(faceIndex, "BDA", sf.B, sf.D, sf.A);
                        }
                    }
                    else
                    {
                        acc.Notes.Add($"Face {faceIndex} cannot be represented as triangles; later facets were not sampled.");
                        break;
                    }
                }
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

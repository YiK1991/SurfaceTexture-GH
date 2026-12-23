using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Threading.Tasks;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;


internal readonly record struct BlendedRefinementSummary(
    int InitialTriangleCount,
    int FinalTriangleCount,
    int PassesExecuted,
    int CertifiedTriangleCount,
    int UncertifiedTriangleCount,
    int AboveThresholdTriangleCount,
    double MaxObservedResidualMm,
    double? MaxCertifiedBoundMm,
    double MaxErrorOrBoundMm,
    string? StopReason);

internal readonly record struct TiltedTriangleAssessment(
    bool Assessed,
    bool Certified,
    double ObservedMm,
    double BoundMm);

/// <summary>
/// Independent final-mesh planar accuracy evaluation, upper-bound certification, and limitation
/// reporting owner extracted from <see cref="PlanarDemandWholePilot"/> (Doc 46 §3 P-AUD).
/// </summary>
internal static class PlanarMeshAccuracyAudit
{
    internal static DisplaceAccuracyReport AuditPublishedPlanarAccuracyReport(
        in SpatialProjectionPlacement placement,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        string modelUnits,
        double absoluteTolerance,
        Mesh preMesh,
        Mesh? postMesh,
        UntrimmedPlanarSourceDomain[] domains,
        ReconciledDemandResult[] reconciledByFace,
        double[] secondaryAmpByFace,
        BlendedRefinementSummary?[] blendedByFace,
        int[]? localFaceByTri,
        List<bool>[] preservedByFace,
        List<TiltedTriangleAssessment>?[] tiltedByFace,
        DemandFieldIndex? precomputedIndex = null)
    {
        Mesh measureMesh = postMesh is not null &&
                           postMesh.Vertices.Count == preMesh.Vertices.Count &&
                           postMesh.Faces.Count == preMesh.Faces.Count
            ? postMesh
            : preMesh;
        double? effectiveEdge = DisplaceQuality.TryGetMaximumSurfaceEdge(measureMesh, out double maxEdge)
            ? maxEdge
            : null;

        int totalTris = preMesh.Faces.Count;
        int totalVerts = preMesh.Vertices.Count;
        bool hasPostMesh = postMesh is not null &&
                           postMesh.Vertices.Count == totalVerts &&
                           postMesh.Faces.Count == totalTris;

        if (!hasPostMesh || totalTris == 0 || totalVerts == 0)
        {
            return new DisplaceAccuracyReport(
                observedResidual: null,
                certifiedUpperBound: null,
                partialUpperBound: null,
                partialUpperBoundFacetCount: 0,
                examinedFacetCount: totalTris,
                coverageRowCount: totalTris,
                unestablishedIntervalFacetCount: totalTris,
                productionResolutionEndedAboveThresholdFacetCount: 0,
                threshold: allowanceModelUnits,
                normalizedObservedResidual: null,
                normalizedUpperBound: null,
                remainingUncertifiedFacets: totalTris,
                effectiveEdge: effectiveEdge,
                certifiedToThreshold: false,
                limitation: "Final displaced planar Mesh was unavailable; published accuracy remains unverified.");
        }

        var faceMetrics = new DemandMeshMetrics[domains.Length];
        for (int fi = 0; fi < domains.Length; fi++)
        {
            faceMetrics[fi] = reconciledByFace[fi].Mesh.Metrics;
        }

        Point3d[] prePts = preMesh.Vertices.ToPoint3dArray();
        Point3d[] postPts = postMesh!.Vertices.ToPoint3dArray();
        int[] preTriIndices = ExtractTriangleIndices(preMesh, totalTris);

        return AuditPlanarTriangleArrays(
            placement,
            field,
            neutral,
            height,
            allowanceModelUnits,
            modelUnits,
            prePts,
            postPts,
            preTriIndices,
            domains,
            faceMetrics,
            secondaryAmpByFace,
            blendedByFace,
            localFaceByTri,
            preservedByFace,
            tiltedByFace,
            effectiveEdge,
            precomputedIndex);
    }

    private static int[] ExtractTriangleIndices(Mesh mesh, int totalTris)
    {
        if (mesh.Faces.TriangleCount == totalTris)
        {
            return mesh.Faces.ToIntArray(true);
        }

        var indices = new int[totalTris * 3];
        for (int ti = 0; ti < totalTris; ti++)
        {
            MeshFace f = mesh.Faces[ti];
            int baseIdx = ti * 3;
            indices[baseIdx] = f.A;
            indices[baseIdx + 1] = f.B;
            indices[baseIdx + 2] = f.C;
        }

        return indices;
    }

    private struct AuditTriAccumulator
    {
        public int CertifiedTris;
        public int UncertifiedTris;
        public int AboveThresholdTris;
        public int MiterOrAlteredUncertTris;
        public double MaxObservedResidual;
        public double MaxCertifiedBound;
        public double MaxUncertError;
        public bool SampleEvalFailed;

        public void MergeFrom(in AuditTriAccumulator other)
        {
            CertifiedTris += other.CertifiedTris;
            UncertifiedTris += other.UncertifiedTris;
            AboveThresholdTris += other.AboveThresholdTris;
            MiterOrAlteredUncertTris += other.MiterOrAlteredUncertTris;
            if (other.MaxObservedResidual > MaxObservedResidual) MaxObservedResidual = other.MaxObservedResidual;
            if (other.MaxCertifiedBound > MaxCertifiedBound) MaxCertifiedBound = other.MaxCertifiedBound;
            if (other.MaxUncertError > MaxUncertError) MaxUncertError = other.MaxUncertError;
            SampleEvalFailed |= other.SampleEvalFailed;
        }
    }

    internal static DisplaceAccuracyReport AuditPlanarTriangleArrays(
        in SpatialProjectionPlacement placement,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        string modelUnits,
        Point3d[] prePts,
        Point3d[] postPts,
        int[] preTriIndices,
        UntrimmedPlanarSourceDomain[] domains,
        DemandMeshMetrics[] faceMetrics,
        double[] secondaryAmpByFace,
        BlendedRefinementSummary?[] blendedByFace,
        int[]? localFaceByTri,
        List<bool>[] preservedByFace,
        List<TiltedTriangleAssessment>?[] tiltedByFace,
        double? effectiveEdge,
        DemandFieldIndex? precomputedIndex = null,
        int parallelThreshold = 4096)
    {
        int totalVerts = prePts.Length;
        int totalTris = preTriIndices.Length / 3;
        int faceCount = domains.Length;

        int[]? vertFace = faceCount > 1 ? new int[totalVerts] : null;
        bool[]? vertMultiFace = faceCount > 1 ? new bool[totalVerts] : null;
        if (faceCount > 1)
        {
            Array.Fill(vertFace!, -1);
            for (int ti = 0; ti < totalTris; ti++)
            {
                int fi = localFaceByTri is not null ? localFaceByTri[ti] : 0;
                int baseIdx = ti * 3;
                for (int k = 0; k < 3; k++)
                {
                    int vi = preTriIndices[baseIdx + k];
                    int prev = vertFace![vi];
                    if (prev >= 0 && prev != fi)
                    {
                        vertMultiFace![vi] = true;
                    }

                    vertFace[vi] = fi;
                }
            }
        }

        double cornerAlterTol = Math.Min(1e-8, 1e-4 * Math.Max(1e-12, allowanceModelUnits));
        var vertAltered = new bool[totalVerts];
        var vertSampleOk = new bool[totalVerts];
        var vertCoords = new SpatialProjectionCoordinates[totalVerts];
        var vertDNom = new double[totalVerts];
        double maxUnalteredCornerErr = 0.0;

        SpatialProjectionPlacement capturedPlacement = placement;
        double EvalVertexRange(int start, int endExclusive)
        {
            double localMax = 0.0;
            for (int vi = start; vi < endExclusive; vi++)
            {
                int fi = vertFace is not null ? vertFace[vi] : 0;
                Vector3d n = domains[fi].UnitNormal;
                Point3d p0 = prePts[vi];
                if (!PlanarTriangleErrorBounds.TrySampleBlendedAtPoint(capturedPlacement, n, field, neutral, height, p0, out SpatialProjectionCoordinates coords, out double dNom))
                {
                    vertAltered[vi] = true;
                    continue;
                }

                vertSampleOk[vi] = true;
                vertCoords[vi] = coords;
                vertDNom[vi] = dNom;

                Point3d phi = p0 + (dNom * n);
                double cornerErr = postPts[vi].DistanceTo(phi);
                if (!double.IsFinite(cornerErr) || cornerErr > cornerAlterTol)
                {
                    vertAltered[vi] = true;
                }
                else if (cornerErr > localMax)
                {
                    localMax = cornerErr;
                }
            }

            return localMax;
        }

        if (totalVerts >= parallelThreshold)
        {
            object cornerLock = new();
            Parallel.ForEach(
                Partitioner.Create(0, totalVerts),
                () => 0.0,
                (range, _, localMax) =>
                {
                    double rangeMax = EvalVertexRange(range.Item1, range.Item2);
                    return rangeMax > localMax ? rangeMax : localMax;
                },
                localMax =>
                {
                    lock (cornerLock)
                    {
                        if (localMax > maxUnalteredCornerErr)
                        {
                            maxUnalteredCornerErr = localMax;
                        }
                    }
                });
        }
        else
        {
            maxUnalteredCornerErr = EvalVertexRange(0, totalVerts);
        }

        var demandFaceCleanCert = new bool[faceCount];
        var demandFaceScalarBound = new double[faceCount];
        var demandFaceScalarObs = new double[faceCount];
        bool needLocalTriIndex = false;
        for (int fi = 0; fi < faceCount; fi++)
        {
            DemandMeshMetrics metrics = faceMetrics[fi];
            double sec = secondaryAmpByFace[fi];
            bool ok = blendedByFace[fi] is null &&
                      metrics.UncertifiedRegionCount == 0 &&
                      metrics.MergedRegionCount > 0 &&
                      double.IsFinite(metrics.MaxCertifiedBoundMm) &&
                      double.IsFinite(sec) &&
                      (metrics.MaxCertifiedBoundMm + sec) <= allowanceModelUnits;
            demandFaceCleanCert[fi] = ok;
            demandFaceScalarBound[fi] = ok ? metrics.MaxCertifiedBoundMm + sec : double.PositiveInfinity;
            demandFaceScalarObs[fi] = double.IsFinite(metrics.MaxObservedResidualMm) && double.IsFinite(sec)
                ? metrics.MaxObservedResidualMm + sec
                : 0.0;
            if (preservedByFace[fi].Count > 0 || tiltedByFace[fi] is not null)
            {
                needLocalTriIndex = true;
            }
        }

        int[]? localTriIndexByGlobal = null;
        if (faceCount > 1 && needLocalTriIndex)
        {
            localTriIndexByGlobal = new int[totalTris];
            var localTriByFace = new int[faceCount];
            for (int ti = 0; ti < totalTris; ti++)
            {
                int fi = localFaceByTri is not null ? localFaceByTri[ti] : 0;
                localTriIndexByGlobal[ti] = localTriByFace[fi]++;
            }
        }

        TextureField processedTexture = field.ProcessedTexture;
        DemandFieldIndex.ValidateForField(precomputedIndex, processedTexture, nameof(precomputedIndex));
        bool isConstantOrZeroHeight = Math.Abs(height) <= 1e-15;
        if (!isConstantOrZeroHeight && precomputedIndex is null)
        {
            processedTexture.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax);
            if (gMax <= gMin)
            {
                isConstantOrZeroHeight = true;
            }
        }

        DemandFieldIndex? fieldIndex = isConstantOrZeroHeight
            ? precomputedIndex
            : (precomputedIndex ?? new DemandFieldIndex(processedTexture));

        AuditTriAccumulator EvalTriRange(int start, int endExclusive)
        {
            AuditTriAccumulator acc = default;
            for (int ti = start; ti < endExclusive; ti++)
            {
                int fi = localFaceByTri is not null ? localFaceByTri[ti] : 0;
                int localTri = faceCount == 1
                    ? ti
                    : (localTriIndexByGlobal is not null ? localTriIndexByGlobal[ti] : 0);
                int baseIdx = ti * 3;
                int a = preTriIndices[baseIdx];
                int b = preTriIndices[baseIdx + 1];
                int c = preTriIndices[baseIdx + 2];

                bool cornerModified = vertAltered[a] || vertAltered[b] || vertAltered[c];
                bool preserved = localTri < preservedByFace[fi].Count && preservedByFace[fi][localTri];
                List<TiltedTriangleAssessment>? tiltedArr = tiltedByFace[fi];

                if (preserved && !cornerModified)
                {
                    if (tiltedArr is not null && localTri < tiltedArr.Count && tiltedArr[localTri].Assessed)
                    {
                        TiltedTriangleAssessment ta = tiltedArr[localTri];
                        double obs = Math.Max(ta.ObservedMm, maxUnalteredCornerErr);
                        if (obs > acc.MaxObservedResidual) acc.MaxObservedResidual = obs;

                        double vecBound = double.IsFinite(ta.BoundMm)
                            ? Math.Sqrt((maxUnalteredCornerErr * maxUnalteredCornerErr) +
                                        ((ta.BoundMm + maxUnalteredCornerErr) * (ta.BoundMm + maxUnalteredCornerErr)))
                            : double.PositiveInfinity;
                        if (ta.Certified && double.IsFinite(vecBound) && vecBound <= allowanceModelUnits && obs <= allowanceModelUnits)
                        {
                            acc.CertifiedTris++;
                            if (vecBound > acc.MaxCertifiedBound) acc.MaxCertifiedBound = vecBound;
                            continue;
                        }

                        acc.UncertifiedTris++;
                        if (obs > allowanceModelUnits || (double.IsFinite(vecBound) && vecBound > allowanceModelUnits))
                        {
                            acc.AboveThresholdTris++;
                        }

                        double err = double.IsFinite(vecBound) ? Math.Max(obs, vecBound) : obs;
                        if (err > acc.MaxUncertError) acc.MaxUncertError = err;
                        continue;
                    }

                    if (demandFaceCleanCert[fi])
                    {
                        double obs = Math.Max(demandFaceScalarObs[fi], maxUnalteredCornerErr);
                        if (obs > acc.MaxObservedResidual) acc.MaxObservedResidual = obs;

                        double scalarBound = demandFaceScalarBound[fi];
                        double vecBound = Math.Sqrt((maxUnalteredCornerErr * maxUnalteredCornerErr) +
                                                    ((scalarBound + maxUnalteredCornerErr) * (scalarBound + maxUnalteredCornerErr)));
                        if (vecBound <= allowanceModelUnits && obs <= allowanceModelUnits)
                        {
                            acc.CertifiedTris++;
                            if (vecBound > acc.MaxCertifiedBound) acc.MaxCertifiedBound = vecBound;
                            continue;
                        }
                    }
                }

                if (!PlanarTriangleErrorBounds.TryEvaluateModifiedPlanarTriangle(
                        capturedPlacement, domains[fi].UnitNormal, field, fieldIndex, isConstantOrZeroHeight, neutral, height, allowanceModelUnits,
                        prePts, postPts, vertSampleOk, vertMultiFace, vertCoords, vertDNom,
                        a, b, c, cornerAlterTol,
                        out double triObsMm, out double triBoundMm, out bool triCertified, out bool cornerShifted))
                {
                    acc.SampleEvalFailed = true;
                    acc.UncertifiedTris++;
                    continue;
                }

                if (triObsMm > acc.MaxObservedResidual) acc.MaxObservedResidual = triObsMm;
                if (triCertified)
                {
                    acc.CertifiedTris++;
                    if (triBoundMm > acc.MaxCertifiedBound) acc.MaxCertifiedBound = triBoundMm;
                }
                else
                {
                    acc.UncertifiedTris++;
                    if (cornerShifted) acc.MiterOrAlteredUncertTris++;
                    if (triObsMm > allowanceModelUnits || (double.IsFinite(triBoundMm) && triBoundMm > allowanceModelUnits))
                    {
                        acc.AboveThresholdTris++;
                    }

                    double err = double.IsFinite(triBoundMm) ? Math.Max(triObsMm, triBoundMm) : triObsMm;
                    if (err > acc.MaxUncertError) acc.MaxUncertError = err;
                }
            }

            return acc;
        }

        AuditTriAccumulator totalAcc = default;
        if (totalTris >= parallelThreshold)
        {
            object triLock = new();
            Parallel.ForEach(
                Partitioner.Create(0, totalTris),
                () => default(AuditTriAccumulator),
                (range, _, localAcc) =>
                {
                    AuditTriAccumulator rangeAcc = EvalTriRange(range.Item1, range.Item2);
                    localAcc.MergeFrom(rangeAcc);
                    return localAcc;
                },
                localAcc =>
                {
                    lock (triLock)
                    {
                        totalAcc.MergeFrom(localAcc);
                    }
                });
        }
        else
        {
            totalAcc = EvalTriRange(0, totalTris);
        }

        int certifiedTris = totalAcc.CertifiedTris;
        int uncertifiedTris = totalAcc.UncertifiedTris;
        int aboveThresholdTris = totalAcc.AboveThresholdTris;
        int miterOrAlteredUncertTris = totalAcc.MiterOrAlteredUncertTris;
        double maxObservedResidual = totalAcc.MaxObservedResidual;
        double maxCertifiedBound = totalAcc.MaxCertifiedBound;
        double maxUncertError = totalAcc.MaxUncertError;
        bool sampleEvalFailed = totalAcc.SampleEvalFailed;

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        bool allCertified = !sampleEvalFailed &&
                            totalTris > 0 &&
                            uncertifiedTris == 0 &&
                            certifiedTris == totalTris &&
                            maxCertifiedBound <= allowanceModelUnits;

        double? observedReport = totalTris > 0 && double.IsFinite(maxObservedResidual) ? maxObservedResidual : null;
        double? partialBoundReport = certifiedTris > 0 && double.IsFinite(maxCertifiedBound) ? maxCertifiedBound : null;
        double? certifiedUpperReport = allCertified ? partialBoundReport : null;
        double? normObserved = observedReport is double o && allowanceModelUnits > 0.0 ? o / allowanceModelUnits : null;
        double? normUpper = certifiedUpperReport is double u && allowanceModelUnits > 0.0 ? u / allowanceModelUnits : null;

        string? limitation = null;
        if (!allCertified)
        {
            if (sampleEvalFailed)
            {
                limitation = FormattableString.Invariant(
                    $"{uncertifiedTris} of {totalTris} planar triangles remain uncertified (field evaluation failed on audited vertices/midpoints; threshold {allowanceModelUnits:R} {units})");
            }
            else if (miterOrAlteredUncertTris > 0)
            {
                limitation = FormattableString.Invariant(
                    $"{uncertifiedTris} of {totalTris} planar triangles remain uncertified (including {miterOrAlteredUncertTris} Miter/altered-corner triangle(s); max observed residual {maxObservedResidual:R} {units}, threshold {allowanceModelUnits:R} {units})");
            }
            else
            {
                limitation = FormattableString.Invariant(
                    $"{uncertifiedTris} of {totalTris} planar triangles remain uncertified (max error {maxUncertError:R} {units}, threshold {allowanceModelUnits:R} {units})");
            }
        }

        return new DisplaceAccuracyReport(
            observedReport,
            certifiedUpperReport,
            partialBoundReport,
            certifiedTris,
            totalTris,
            totalTris,
            uncertifiedTris,
            aboveThresholdTris,
            allowanceModelUnits,
            normObserved,
            normUpper,
            uncertifiedTris,
            effectiveEdge,
            allCertified,
            limitation);
    }

}

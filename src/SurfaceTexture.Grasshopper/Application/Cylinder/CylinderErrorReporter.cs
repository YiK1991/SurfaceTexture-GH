using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Produces sampled error reports, accuracy summaries and decision narratives for cylinder demand solves.</summary>
internal static class CylinderErrorReporter
{
    internal static readonly (double A, double B, double C)[] FacetSampleWeights =
    {
        (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
        (0.6, 0.2, 0.2),
        (0.2, 0.6, 0.2),
        (0.2, 0.2, 0.6),
    };


    internal static DisplaceFinalMeshErrorReport DescribeCylinderFinalMeshError(
        CylinderDemandWholePilot.CylinderSourceDomain domain,
        Mesh finalMesh,
        CylinderDemandMeshResult demandResult,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        var timer = Stopwatch.StartNew();
        var report = new DisplaceFinalMeshErrorReport
        {
            ReliefHeight = height,
            ModelUnits = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits,
            TextureContentIdentity = contentIdentity,
            ImageTilePeriodU = decodedField.Width,
            ImageTilePeriodV = decodedField.Height,
            ShortestExactMotifPeriodTexelsU = decodedField.ShortestExactRepeatPeriodU,
            ShortestExactMotifPeriodTexelsV = decodedField.ShortestExactRepeatPeriodV,
            TriangleCount = finalMesh.Faces.Count,
            PlannedInTriangleSampleCount = (long)finalMesh.Faces.Count * 4L,
        };

        if (double.IsFinite(height) && documentTolerance > 0.0)
        {
            report.WarningReference = Math.Max(Math.Abs(height) * 0.1, documentTolerance);
        }

        IReadOnlyList<CylinderDemandVertex> demandVertices = demandResult.Vertices;
        if (finalMesh.Vertices.Count != demandVertices.Count ||
            finalMesh.Faces.Count != demandResult.Triangles.Count)
        {
            report.MeasurementStatus = DisplaceFinalMeshErrorReport.NotMeasured;
            report.MeasurementNote = "Cylinder demand mesh vertex/triangle count changed before error measurement.";
            timer.Stop();
            report.ElapsedMilliseconds = timer.Elapsed.TotalMilliseconds;
            return report;
        }

        var absSamples = new List<double>(finalMesh.Faces.Count * 4);
        var normSamples = new List<double>(finalMesh.Faces.Count * 4);
        var tangSamples = new List<double>(finalMesh.Faces.Count * 4);
        var hotspots = new List<DisplaceFacetErrorHotspot>(5);
        long trianglesAboveReference = 0;
        long seamCount = 0;
        double seamMax = 0.0;
        long edgeCount = 0;
        double edgeMax = 0.0;
        double maxTexelsU = 0.0;
        double maxTexelsV = 0.0;
        bool haveTexelSpan = false;

        CylinderMappingFrame frame = domain.Frame;
        double normalSign = domain.InwardNormal ? -1.0 : 1.0;

        static bool NearIntegerPhase(double phase, int dimension)
        {
            double frac = phase - Math.Floor(phase);
            return Math.Min(frac, 1.0 - frac) <= 1.0 / dimension;
        }

        for (int faceIndex = 0; faceIndex < finalMesh.Faces.Count; faceIndex++)
        {
            MeshFace mf = finalMesh.Faces[faceIndex];
            if (!mf.IsTriangle)
            {
                continue;
            }

            CylinderDemandVertex va = demandVertices[mf.A];
            CylinderDemandVertex vb = demandVertices[mf.B];
            CylinderDemandVertex vc = demandVertices[mf.C];
            Point3d fa = finalMesh.Vertices.Point3dAt(mf.A);
            Point3d fb = finalMesh.Vertices.Point3dAt(mf.B);
            Point3d fc = finalMesh.Vertices.Point3dAt(mf.C);

            double thetaA = va.Coordinates.Theta;
            double thetaB = CylinderMappingFrame.UnwrapThetaNear(vb.Coordinates.Theta, thetaA);
            double thetaC = CylinderMappingFrame.UnwrapThetaNear(vc.Coordinates.Theta, thetaA);
            if (frame.TryProjectThetaAxial(thetaA, va.Coordinates.AxialMm, out CylinderUnrolledCoordinates uwA) &&
                frame.TryProjectThetaAxial(thetaB, vb.Coordinates.AxialMm, out CylinderUnrolledCoordinates uwB) &&
                frame.TryProjectThetaAxial(thetaC, vc.Coordinates.AxialMm, out CylinderUnrolledCoordinates uwC))
            {
                double uSpan = Math.Max(uwA.U, Math.Max(uwB.U, uwC.U)) - Math.Min(uwA.U, Math.Min(uwB.U, uwC.U));
                double vSpan = Math.Max(uwA.V, Math.Max(uwB.V, uwC.V)) - Math.Min(uwA.V, Math.Min(uwB.V, uwC.V));
                double texelsU = uSpan * decodedField.Width;
                double texelsV = vSpan * decodedField.Height;
                if (double.IsFinite(texelsU) && double.IsFinite(texelsV))
                {
                    haveTexelSpan = true;
                    maxTexelsU = Math.Max(maxTexelsU, texelsU);
                    maxTexelsV = Math.Max(maxTexelsV, texelsV);
                    if (texelsU >= decodedField.Width) report.FacetsAtLeastOneRepeatU++;
                    if (texelsV >= decodedField.Height) report.FacetsAtLeastOneRepeatV++;
                }
            }

            var tracker = new FinalMeshErrorReport.FacetSampleErrorTracker { Direction = "CylinderIsometric" };
            foreach ((double wA, double wB, double wC) in FacetSampleWeights)
            {
                double theta = (wA * thetaA) + (wB * thetaB) + (wC * thetaC);
                double axial = (wA * va.Coordinates.AxialMm) + (wB * vb.Coordinates.AxialMm) + (wC * vc.Coordinates.AxialMm);
                if (!frame.TryProjectThetaAxial(theta, axial, out CylinderUnrolledCoordinates coords) ||
                    !CylinderMappingFrame.TryEvaluateSample(
                        processedField.ProcessedTexture, coords.U, coords.V, neutral, height, out double expectedDisp))
                {
                    continue;
                }

                double ct = Math.Cos(theta);
                double st = Math.Sin(theta);
                var rad = new Vector3d(
                    (ct * frame.XcX) + (st * frame.YcX),
                    (ct * frame.XcY) + (st * frame.YcY),
                    (ct * frame.XcZ) + (st * frame.YcZ));
                Vector3d n0 = normalSign * rad;
                double wAx = axial + frame.AxialOriginZ;
                var p0 = new Point3d(
                    frame.CenterX + (frame.Radius * rad.X) + (wAx * frame.AxisX),
                    frame.CenterY + (frame.Radius * rad.Y) + (wAx * frame.AxisY),
                    frame.CenterZ + (frame.Radius * rad.Z) + (wAx * frame.AxisZ));
                Point3d expectedPt = p0 + (expectedDisp * n0);
                var finalPt = new Point3d(
                    (wA * fa.X) + (wB * fb.X) + (wC * fc.X),
                    (wA * fa.Y) + (wB * fb.Y) + (wC * fc.Y),
                    (wA * fa.Z) + (wB * fb.Z) + (wC * fc.Z));

                Vector3d err = finalPt - expectedPt;
                double absErr = err.Length;
                double signedNormal = err * n0;
                double normalErr = Math.Abs(signedNormal);
                double tangentErr = (err - (signedNormal * n0)).Length;
                if (!double.IsFinite(absErr) || !double.IsFinite(normalErr) || !double.IsFinite(tangentErr))
                {
                    continue;
                }

                absSamples.Add(absErr);
                normSamples.Add(normalErr);
                tangSamples.Add(tangentErr);

                bool nearSeam = NearIntegerPhase(coords.U, decodedField.Width) || NearIntegerPhase(coords.V, decodedField.Height);
                bool nearEdge = Math.Min(wA, Math.Min(wB, wC)) <= 0.2;
                if (nearSeam)
                {
                    seamCount++;
                    if (absErr > seamMax) seamMax = absErr;
                }

                if (nearEdge)
                {
                    edgeCount++;
                    if (absErr > edgeMax) edgeMax = absErr;
                }

                tracker.Record(absErr, normalErr, tangentErr, "CylinderIsometric", nearSeam, nearEdge, nearBlend: false);
            }

            if (tracker.SampleCount > 0 && report.WarningReference is double warningRef && tracker.Maximum > warningRef)
            {
                trianglesAboveReference++;
            }

            if (tracker.Maximum > 0.0)
            {
                var hotspot = new DisplaceFacetErrorHotspot(
                    faceIndex, "ABC", "CylinderIsometric",
                    tracker.Maximum, tracker.HotspotNormal, tracker.HotspotTangent,
                    tracker.Seam, tracker.Edge, tracker.Blend);
                if (hotspots.Count < 5)
                {
                    hotspots.Add(hotspot);
                }
                else
                {
                    int minIdx = 0;
                    for (int h = 1; h < hotspots.Count; h++)
                    {
                        if (hotspots[h].MaximumDeviation < hotspots[minIdx].MaximumDeviation) minIdx = h;
                    }

                    if (hotspot.MaximumDeviation > hotspots[minIdx].MaximumDeviation)
                    {
                        hotspots[minIdx] = hotspot;
                    }
                }
            }
        }

        report.InTriangleSampleCount = absSamples.Count;
        report.MeasurementStatus = absSamples.Count == 0 || report.PlannedInTriangleSampleCount == 0
            ? DisplaceFinalMeshErrorReport.NotMeasured
            : absSamples.Count == report.PlannedInTriangleSampleCount
                ? DisplaceFinalMeshErrorReport.SampledOnly
                : DisplaceFinalMeshErrorReport.Partial;
        report.AbsoluteDeviation = SummarizeSamples(absSamples);
        report.NormalDeviation = SummarizeSamples(normSamples);
        report.TangentialDeviation = SummarizeSamples(tangSamples);
        report.NearRepeatSeam = seamCount > 0 ? new DisplaceErrorRegion(seamCount, seamMax) : null;
        report.NearTriangleEdge = edgeCount > 0 ? new DisplaceErrorRegion(edgeCount, edgeMax) : null;
        report.NearProjectionBlendBoundary = null;
        report.ProjectionDirections = absSamples.Count > 0 && report.AbsoluteDeviation is { } absDist
            ? new Dictionary<string, DisplaceErrorRegion>(StringComparer.Ordinal)
            {
                ["CylinderIsometric"] = new DisplaceErrorRegion(absSamples.Count, absDist.Maximum)
            }
            : new Dictionary<string, DisplaceErrorRegion>(StringComparer.Ordinal);
        hotspots.Sort(static (a, b) => b.MaximumDeviation.CompareTo(a.MaximumDeviation));
        report.Hotspots = hotspots.ToArray();
        report.SampledFacetsExceedingWarningReference = trianglesAboveReference;
        report.TrianglesExceedingWarningReference =
            report.MeasurementStatus == DisplaceFinalMeshErrorReport.SampledOnly && report.WarningReference is not null
                ? trianglesAboveReference
                : null;
        report.MaximumTexelsPerFacetU = haveTexelSpan ? maxTexelsU : null;
        report.MaximumTexelsPerFacetV = haveTexelSpan ? maxTexelsV : null;

        timer.Stop();
        report.ElapsedMilliseconds = timer.Elapsed.TotalMilliseconds;
        return report;
    }

    internal static DisplaceAccuracyReport CreateCylinderAccuracyReport(
        CylinderDemandMeshResult demandResult,
        Mesh mesh,
        double allowanceModelUnits,
        bool isConstantField,
        double? observedMax3DError,
        string modelUnits,
        SourceTargetCoverage sourceCoverage)
    {
        double? effectiveEdge = DisplaceQuality.TryGetMaximumSurfaceEdge(mesh, out double maxEdge)
            ? maxEdge
            : null;
        int faceCount = mesh.Faces.Count;
        double? observed = observedMax3DError is double obs && double.IsFinite(obs) ? obs : null;
        double? normObserved = observed is double o && allowanceModelUnits > 0.0 ? o / allowanceModelUnits : null;

        bool sourceClean = sourceCoverage.ApproximatedLocations == 0 &&
                           sourceCoverage.FellBackLocations == 0 &&
                           sourceCoverage.UnavailableReason is null;
        if (isConstantField && sourceClean)
        {
            double chordSag = demandResult.Fidelity.WorstCaseRadialChordSagBoundMm;
            bool certified = faceCount > 0 && double.IsFinite(chordSag) && chordSag <= allowanceModelUnits;
            double? upper = certified ? chordSag : null;
            double? normUpper = upper is double u && allowanceModelUnits > 0.0 ? u / allowanceModelUnits : null;
            return new DisplaceAccuracyReport(
                observed,
                upper,
                double.IsFinite(chordSag) ? chordSag : null,
                certified ? faceCount : 0,
                faceCount,
                faceCount,
                certified ? 0 : faceCount,
                certified ? 0 : faceCount,
                allowanceModelUnits,
                normObserved,
                normUpper,
                certified ? 0 : faceCount,
                effectiveEdge,
                certified,
                certified
                    ? null
                    : FormattableString.Invariant(
                        $"Constant open cylinder radial chord sagitta {chordSag:R} {modelUnits} exceeded threshold {allowanceModelUnits:R} {modelUnits}."));
        }

        // Non-constant curved cylinders combine circular curvature with texture derivatives; 2D planar demand
        // bounds do not constitute a model-wide 3D vector-Hessian upper bound, so report missing model bound honestly.
        string obsText = observed is double measured
            ? measured.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
            : "unavailable";
        string limitation = FormattableString.Invariant(
            $"Curved open cylinder 3D vector error was sampled only (max observed {obsText}, radial chord sag bound {demandResult.Fidelity.WorstCaseRadialChordSagBoundMm:R} {modelUnits}); model-wide coupled vector-Hessian certification is not established for non-constant cylindrical textures.");

        return new DisplaceAccuracyReport(
            observed,
            certifiedUpperBound: null,
            partialUpperBound: null,
            partialUpperBoundFacetCount: 0,
            examinedFacetCount: faceCount,
            coverageRowCount: faceCount,
            unestablishedIntervalFacetCount: faceCount,
            productionResolutionEndedAboveThresholdFacetCount: 0,
            threshold: allowanceModelUnits,
            normalizedObservedResidual: normObserved,
            normalizedUpperBound: null,
            remainingUncertifiedFacets: faceCount,
            effectiveEdge: effectiveEdge,
            certifiedToThreshold: false,
            limitation: limitation);
    }

    internal static string DescribeCylinderDemandDecision(
        CylinderDemandMeshResult demandResult,
        CylinderDemandWholePilot.CylinderSourceDomain domain,
        double allowanceModelUnits,
        int vertexCount,
        int faceCount,
        string modelUnits,
        string? contentIdentity,
        SourceTargetCoverage sourceCoverage,
        SourceTargetBasePointOffset basePointOffset,
        double requestedHeight,
        bool isExplicitAllowance = false,
        double? manualRequestedEdge = null,
        double? actualMaxEdge = null)
    {
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string identity = string.IsNullOrWhiteSpace(contentIdentity) ? "unavailable" : contentIdentity;
        CylinderMeshFidelityDiagnostics f = demandResult.Fidelity;
        DemandMeshMetrics m = f.TextureDemandMetrics;
        string Number(double value) => value.ToString("R", CultureInfo.InvariantCulture);
        string Int(int value) => value.ToString(CultureInfo.InvariantCulture);
        string allowanceLabel = isExplicitAllowance ? "explicit" : "candidate";
        string edgeModeClause = manualRequestedEdge is double reqEdge
            ? FormattableString.Invariant(
                $"Manual Target Edge {reqEdge:R} {units} (achieved final max edge {(actualMaxEdge is double a && double.IsFinite(a) ? Number(a) + " " + units : "unavailable")}, splits={Int(f.ManualEdgeSplitCount)}, budgetLimited={f.ManualEdgeBudgetLimited})")
            : "Auto Target Edge";

        string topologyDescription = $"{(domain.Frame.IsClosedCircumference ? "closed" : "open")} {(domain.IsTrimmed ? "trimmed" : "untrimmed")}";
        string decision = FormattableString.Invariant(
            $"{edgeModeClause} routed {topologyDescription} cylindrical source (R={domain.Frame.Radius:R} {units}, theta=[{domain.ThetaMin:R},{domain.ThetaMax:R}] rad, z=[{domain.AxialMinMm:R},{domain.AxialMaxMm:R}] {units}, side={domain.ActualSide}, inwardNormal={domain.InwardNormal}) through CylinderIsometric [{f.PrimaryTextureFamily}] ({allowanceLabel} {allowanceModelUnits:R} {units} = curvature {f.CurvatureAllowanceMm:R} + texture {f.TextureAllowanceMm:R}; image identity {identity}): {Int(f.CurvatureSliceCount)} circumferential slice(s), max deltaTheta={Number(f.ActualMaxTriangleDeltaThetaRad)} rad, chord sag bound {Number(f.WorstCaseRadialChordSagBoundMm)} {units}, {Int(m.MergedRegionCount)} texture region(s) ({Int(m.UncertifiedRegionCount)} uncertified), single-pass mesh {Int(vertexCount)} vertices / {Int(faceCount)} triangles, Float32 collapses={Int(f.Float32CollapsedEdgeCount)}, timing {Number(f.TotalElapsedMs)} ms.");

        if (DisplaceWholeCompute.DescribeSourceTargetCoverage(sourceCoverage) is { } coverageText)
        {
            decision += " " + coverageText;
        }

        if (DisplaceWholeCompute.DescribeSourceTargetBasePointOffset(basePointOffset, requestedHeight, units) is { } offsetText)
        {
            decision += " " + offsetText;
        }

        return decision;
    }

    internal static bool IsConstantTextureField(TextureField processedField, double height)
    {
        if (height == 0.0)
        {
            return true;
        }

        ReadOnlySpan<double> samples = processedField.SamplesSpan;
        if (samples.Length == 0)
        {
            return true;
        }

        double first = samples[0];
        for (int i = 1; i < samples.Length; i++)
        {
            if (samples[i] != first)
            {
                return false;
            }
        }

        return true;
    }

    internal static DisplaceErrorDistribution? SummarizeSamples(List<double> samples)
    {
        if (samples.Count == 0)
        {
            return null;
        }

        samples.Sort();
        int count = samples.Count;
        double Quantile(double f)
        {
            int idx = Math.Clamp((int)Math.Ceiling(count * f) - 1, 0, count - 1);
            return samples[idx];
        }

        return new DisplaceErrorDistribution(
            count,
            samples[count - 1],
            Quantile(0.99),
            Quantile(0.95),
            Quantile(0.50));
    }

}

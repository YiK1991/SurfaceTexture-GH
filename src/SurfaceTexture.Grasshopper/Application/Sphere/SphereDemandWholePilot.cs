using System;
using System.Diagnostics;
using System.Globalization;
using Rhino;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Wave 4-S (S1c / S-01 / S-02 / S-03) vertical-slice and production Auto + Manual entry for closed analytic spheres
/// using pure Core <c>CubeSphereAdaptiveChartBuilder.TryBuildClosedSixChartSphere</c>,
/// the approved Triplanar <see cref="AutoSpatialMappingDefinition"/> texture field (using exact
/// <see cref="SpatialProjectionPlacement"/> local axes, exact fourth-power blend weights, analytic
/// spherical-triangle UV envelopes, in-triangle + texel-space bilinear-support boundary witness
/// evaluation), and <see cref="FinalMeshErrorReport.BuildForFacetDomainEvaluator"/>.
/// Smooth chart seams share exact canonical great-circle stations without artificial Miter.
/// </summary>
internal static class SphereDemandWholePilot
{
    internal static bool TryQualifyClosedUntrimmedSphereBrep(
        Brep? brep,
        double tolerance,
        out Point3d center,
        out double radius)
    {
        center = Point3d.Unset;
        radius = 0.0;
        if (brep is null || !brep.IsValid || !brep.IsSolid || brep.Faces.Count != 1 ||
            !double.IsFinite(tolerance) || !(tolerance > 0.0))
        {
            return false;
        }

        BrepFace face = brep.Faces[0];
        if (!face.IsSurface || face.OrientationIsReversed ||
            !face.TryGetSphere(out Sphere sphere, tolerance) ||
            !sphere.IsValid || !sphere.Center.IsValid ||
            !double.IsFinite(sphere.Radius) || !(sphere.Radius > tolerance))
        {
            return false;
        }

        Interval uDom = face.Domain(0);
        Interval vDom = face.Domain(1);
        Point3d midPt = face.PointAt(uDom.Mid, vDom.Mid);
        Vector3d midNormal = face.NormalAt(uDom.Mid, vDom.Mid);
        if (!midPt.IsValid || !midNormal.Unitize() ||
            Vector3d.Multiply(midPt - sphere.Center, midNormal) <= 0.0)
        {
            return false;
        }

        center = sphere.Center;
        radius = sphere.Radius;
        return true;
    }

    /// <summary>
    /// Wave 4-S (S-02 #1782 / S-03 #1783) production Auto and Manual entry point for full closed
    /// single-face analytic outward spheres (<see cref="GeometrySourceKind.Brep"/> or
    /// <see cref="GeometrySourceKind.Surface"/>). Reuses the shared <see cref="AutoSpatialMappingDefinition"/>
    /// Triplanar field, <see cref="DemandConstructionOptions.Default"/> triangle budget,
    /// <see cref="WholeDisplacement.ValidateAndTransfer"/> (eager and lazy entry points), and
    /// <see cref="DisplaceWholeCompute.AttachReportEvidence"/> in a single joint Rivara LEPP pass without
    /// double-decoding, double-displacing, <see cref="SharedCreaseAssembler"/>, or
    /// <see cref="SharedCreaseManualEdgeRefiner"/>.
    /// </summary>
    internal static bool TryExecute(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem? prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        out GeometryItemResult? pilotResult,
        int? maxOutputTriangles = null,
        RawGeometrySource? rawSource = null)
    {
        pilotResult = null;
        // Exactly one of the two source forms must carry this solve: the eager prepared Mesh (observation path /
        // fallback) or the lazily resolved raw source (public Execute with no observer). Identity, source kind,
        // expectation, settings and tolerance therefore come from whichever one the caller supplied.
        if (inputs is null || inputs.Geometry is not { } geometryInput || spatial is null || decoded is null || field is null)
        {
            return false;
        }

        GeometryItemIdentity identity = prepared?.Identity ?? rawSource?.Identity ?? default;
        GeometrySourceKind sourceKind = prepared?.SourceKind ?? rawSource?.SourceKind ?? GeometrySourceKind.Mesh;
        GeometryExpectation expectation = prepared?.Expectation ?? rawSource?.Expectation ?? GeometryExpectation.Open;
        GeometryDocumentSettings documentSettings = prepared?.DocumentSettings ?? rawSource?.DocumentSettings ?? default;
        if ((prepared is null) == (rawSource is null))
        {
            return false;
        }

        if ((!inputs.AutoTargetEdge &&
             (inputs.RequestedEdge is not { } reqEdge || !double.IsFinite(reqEdge) || !(reqEdge > 0.0))) ||
            expectation != GeometryExpectation.Closed ||
            sourceKind is not (GeometrySourceKind.Brep or GeometrySourceKind.Surface) ||
            decoded.Width <= 0 || decoded.Height <= 0 ||
            !double.IsFinite(spatial.PeriodU) || !(spatial.PeriodU > 0.0) ||
            !double.IsFinite(spatial.PeriodV) || !(spatial.PeriodV > 0.0) ||
            !double.IsFinite(spatial.RotationRadians) ||
            !double.IsFinite(spatial.OffsetU) || !double.IsFinite(spatial.OffsetV) ||
            !double.IsFinite(inputs.Height) ||
            !double.IsFinite(documentSettings.AbsoluteTolerance) ||
            !(documentSettings.AbsoluteTolerance > 0.0) ||
            !EngineeringAllowanceUnits.TryConvertToModelUnits(
                documentSettings.ModelUnits,
                inputs.ResolvedEngineeringAllowanceMm,
                out double allowanceModelUnits))
        {
            return false;
        }

        int resolvedMaxTriangles = maxOutputTriangles ?? DemandConstructionOptions.Default.MaxOutputTriangles;
        if (resolvedMaxTriangles < 12)
        {
            return false;
        }

        if (!TryQualifyAnalyticSphereInput(
                geometryInput, sourceKind, documentSettings.AbsoluteTolerance,
                rawSource, out Point3d sphereCenter, out double sphereRadius))
        {
            return false;
        }

        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;
        bool isExplicitAllowance = inputs.EngineeringAllowanceMm.HasValue;
        string modeName = manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto";
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            attempted: false,
            attemptedReason: $"No native rebuild was attempted because the qualified closed analytic sphere {modeName} solve routed directly through 6-chart CubeSphere adaptive vector-error construction.",
            generated: false,
            generatedReason: $"No native candidate was generated because the qualified closed analytic sphere {modeName} solve bypassed PrepareAutoNativeSeed.",
            adopted: false,
            adoptedReason: $"No Auto native candidate was adopted because the qualified closed analytic sphere {modeName} solve constructed its working Mesh directly from CubeSphereAdaptiveChartBuilder.",
            fellBack: false,
            fellBackReason: $"No fallback occurred because the qualified closed analytic sphere {modeName} solve bypassed NativeSeed cleanly."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
            $"Native seeding was bypassed cleanly by the qualified closed analytic sphere {modeName} solve.");

        var spatialScopeTimer = Stopwatch.StartNew();
        var buildAndReportTimer = Stopwatch.StartNew();
        string modelUnits = documentSettings.ModelUnits.ToString();

        bool built = TryBuildDisplacedSphereMeshAndReport(
            sphereCenter,
            sphereRadius,
            spatial,
            decoded,
            field,
            inputs.Neutral,
            inputs.Height,
            allowanceModelUnits,
            manualRequestedEdge,
            documentSettings.AbsoluteTolerance,
            resolvedMaxTriangles,
            inputs.Texture?.ContentIdentity,
            modelUnits,
            out Mesh? displaced,
            out DisplaceFinalMeshErrorReport? finalError,
            out CubeSphereClosedMesh? closedSpec,
            out string? failureDetail);
        buildAndReportTimer.Stop();

        if (!built || displaced is null || finalError is null || closedSpec is null)
        {
            displaced?.Dispose();
            string reason = string.IsNullOrWhiteSpace(failureDetail)
                ? "Closed analytic sphere 6-chart CubeSphere construction failed."
                : failureDetail;
            observation?.MarkUnmeasured(WholeComputeStage.M1,
                "Closed analytic sphere CubeSphere construction failed: " + reason);
            pilotResult = GeometryItemResult.Failed(
                identity,
                GeometryPreparationFailure.DisplacementFailed,
                failureDetail: reason);
            return true;
        }

        // WholeDisplacement.ValidateAndTransfer takes ownership of `displaced` and disposes it on failure.
        // The eager path keeps its original Mesh-orientation comparison; the lazy path compares against the
        // analytic sphere qualification's outward orientation (1) because there is no M0 Mesh to read from.
        var transferTimer = Stopwatch.StartNew();
        PreparedGeometryItem transferPrepared;
        GeometryItemResult transfer;
        if (prepared is not null)
        {
            transferPrepared = new PreparedGeometryItem(
                prepared.Identity,
                prepared.SourceKind,
                prepared.Expectation,
                prepared.DocumentSettings,
                prepared.Mesh,
                sourceEvaluationMap: null);
            transfer = WholeDisplacement.ValidateAndTransfer(transferPrepared, displaced);
        }
        else
        {
            transferPrepared = new PreparedGeometryItem(
                identity, sourceKind, expectation, documentSettings, displaced);
            transfer = WholeDisplacement.ValidateAndTransferLazy(
                identity,
                sourceKind,
                expectation,
                documentSettings,
                expectedSolidOrientation: 1,
                sourceEvaluationMap: null,
                displaced);
        }

        transferTimer.Stop();
        if (transfer.State == GeometryResultState.Failure || transfer.Mesh is null)
        {
            observation?.MarkUnmeasured(WholeComputeStage.M1,
                "Closed analytic sphere displacement did not validate: " + transfer.Failure + ".");
            pilotResult = transfer;
            return true;
        }

        observation?.ObserveMesh(
            WholeComputeStage.M1,
            transfer.Mesh,
            transfer.SourceEvaluationMap,
            transferPrepared,
            WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED,
            evaluatingMap: null,
            evaluatingOwner: prepared);

        spatialScopeTimer.Stop();

        double? actualMaxEdge = manualRequestedEdge.HasValue &&
            DisplaceQuality.TryGetMaximumSurfaceEdge(transfer.Mesh, out double measuredEdge)
            ? measuredEdge
            : null;
        double geometryConstructionMs = finalError.RefinementElapsedMilliseconds > 0.0
            ? finalError.RefinementElapsedMilliseconds
            : Math.Max(0.0, buildAndReportTimer.Elapsed.TotalMilliseconds - finalError.ElapsedMilliseconds);
        finalError.RefinementElapsedMilliseconds = geometryConstructionMs;
        finalError.RefinementPassCount = 1;
        finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;
        finalError.AutoTargetEdgeDecision = DescribeSphereDemandDecision(
            sphereCenter,
            sphereRadius,
            inputs.ResolvedEngineeringAllowanceMm,
            allowanceModelUnits,
            resolvedMaxTriangles,
            closedSpec,
            transfer.Mesh.Vertices.Count,
            transfer.Mesh.Faces.Count,
            modelUnits,
            inputs.Texture?.ContentIdentity,
            inputs.Height,
            isExplicitAllowance,
            geometryConstructionMs,
            finalError.ElapsedMilliseconds,
            transferTimer.Elapsed.TotalMilliseconds,
            spatialScopeTimer.Elapsed.TotalMilliseconds,
            manualRequestedEdge,
            actualMaxEdge);

        if (manualRequestedEdge is double manualReq)
        {
            double absTol = documentSettings.AbsoluteTolerance;
            bool approxUnconverged = closedSpec.MaxMeasuredVectorError > allowanceModelUnits ||
                                     closedSpec.HasUnresolvedDemandHint;
            string? reqLimitation = DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                manualReq, actualMaxEdge, absTol, modelUnits);
            double effectiveMaxEdge = actualMaxEdge is double a && double.IsFinite(a)
                ? Math.Max(a, closedSpec.FinalMaxEdgeLength)
                : closedSpec.FinalMaxEdgeLength;
            bool maxEdgeUnmet = reqLimitation is not null ||
                                (closedSpec.BudgetLimited && effectiveMaxEdge > manualReq) ||
                                closedSpec.FinalMaxEdgeLength - manualReq > absTol;

            if (approxUnconverged && maxEdgeUnmet)
            {
                string approxDetail = closedSpec.HasUnresolvedDemandHint && closedSpec.MaxMeasuredVectorError <= allowanceModelUnits
                    ? "unresolved texture demand hints"
                    : FormattableString.Invariant(
                        $"unconverged 3D geometric approximation (max measured 3D vector error {closedSpec.MaxMeasuredVectorError:R} {modelUnits} vs allowance {allowanceModelUnits:R} {modelUnits}, unresolvedHint={closedSpec.HasUnresolvedDemandHint})");
                string baseNote = FormattableString.Invariant(
                    $"Closed analytic sphere Manual Target Edge CubeSphere joint LEPP construction reached the triangle budget ({resolvedMaxTriangles} triangles) with both {approxDetail} and unmet Manual target maximum edge length (requested {manualReq:R} {modelUnits}, achieved final 3D max edge {effectiveMaxEdge:R} {modelUnits}, published {transfer.Mesh.Faces.Count} triangles). The safe current-resolution Mesh remains the published Result.");
                finalError.RefinementLimitation = reqLimitation is not null ? baseNote + " " + reqLimitation : baseNote;
            }
            else if (approxUnconverged)
            {
                string approxDetail = closedSpec.HasUnresolvedDemandHint && closedSpec.MaxMeasuredVectorError <= allowanceModelUnits
                    ? "unresolved texture demand hints"
                    : FormattableString.Invariant(
                        $"unconverged 3D geometric approximation (max measured 3D vector error {closedSpec.MaxMeasuredVectorError:R} {modelUnits} vs allowance {allowanceModelUnits:R} {modelUnits}, unresolvedHint={closedSpec.HasUnresolvedDemandHint})");
                string stopReason = closedSpec.BudgetLimited
                    ? FormattableString.Invariant($"reached the triangle budget ({resolvedMaxTriangles} triangles) with {approxDetail}")
                    : $"exited with {approxDetail}";
                finalError.RefinementLimitation = FormattableString.Invariant(
                    $"Closed analytic sphere Manual Target Edge CubeSphere joint LEPP construction {stopReason}, while Manual target maximum edge length was satisfied (requested {manualReq:R} {modelUnits}, achieved final 3D max edge {effectiveMaxEdge:R} {modelUnits}, published {transfer.Mesh.Faces.Count} triangles). The safe current-resolution Mesh remains the published Result.");
            }
            else if (maxEdgeUnmet || closedSpec.BudgetLimited)
            {
                string baseNote = FormattableString.Invariant(
                    $"Closed analytic sphere Manual Target Edge CubeSphere joint LEPP construction reached the triangle budget ({resolvedMaxTriangles} triangles) with unmet Manual target maximum edge length (requested {manualReq:R} {modelUnits}, achieved final 3D max edge {effectiveMaxEdge:R} {modelUnits}), while 3D geometric approximation converged within allowance (max measured 3D vector error {closedSpec.MaxMeasuredVectorError:R} {modelUnits} <= {allowanceModelUnits:R} {modelUnits}, published {transfer.Mesh.Faces.Count} triangles). The safe current-resolution Mesh remains the published Result.");
                finalError.RefinementLimitation = reqLimitation is not null ? baseNote + " " + reqLimitation : baseNote;
            }
        }
        else if (closedSpec.BudgetLimited || closedSpec.HasUnresolvedDemandHint)
        {
            string cause = closedSpec.BudgetLimited && closedSpec.HasUnresolvedDemandHint
                ? $"reached the triangle budget ({resolvedMaxTriangles.ToString(CultureInfo.InvariantCulture)} triangles) with unresolved texture demand hints"
                : closedSpec.BudgetLimited
                    ? $"reached the triangle budget ({resolvedMaxTriangles.ToString(CultureInfo.InvariantCulture)} triangles)"
                    : "exited with unresolved texture demand hints";
            finalError.RefinementLimitation = FormattableString.Invariant(
                $"Closed analytic sphere CubeSphere adaptive construction {cause} (max measured 3D vector error {closedSpec.MaxMeasuredVectorError:R} {modelUnits}, allowance {allowanceModelUnits:R} {modelUnits}, published {transfer.Mesh.Faces.Count} triangles). The safe current-resolution Mesh remains the published Result.");
        }

        pilotResult = DisplaceWholeCompute.AttachReportEvidence(transfer, certification: null, finalError);
        return true;
    }

    private static bool TryQualifyAnalyticSphereInput(
        GeometryItemInput geometryInput,
        GeometrySourceKind sourceKind,
        double absoluteTolerance,
        RawGeometrySource? rawSource,
        out Point3d center,
        out double radius)
    {
        center = Point3d.Unset;
        radius = 0.0;
        if (geometryInput is null)
        {
            return false;
        }

        // The lazy path already owns the single duplicate of this exact source, so qualify straight off it
        // with no further DuplicateGeometry()/UnderlyingSurface() extraction.
        if (rawSource is not null)
        {
            // A GH_Surface delivery retains a single-face sphere Brep, and so does a Brep delivery: both qualify
            // directly, with no extra DuplicateGeometry()/CreateFromSurface() work. A native Surface source is
            // wrapped once into a temporary Brep that this frame owns.
            if (rawSource.Brep is { } rawBrep)
            {
                return sourceKind is GeometrySourceKind.Brep or GeometrySourceKind.Surface &&
                       rawBrep.Faces.Count == 1 &&
                       !rawBrep.Faces[0].OrientationIsReversed &&
                       TryQualifyClosedUntrimmedSphereBrep(rawBrep, absoluteTolerance, out center, out radius);
            }

            if (sourceKind == GeometrySourceKind.Surface && rawSource.Surface is { } rawSurface)
            {
                using Brep? fromSurface = Brep.CreateFromSurface(rawSurface);
                return TryQualifyClosedUntrimmedSphereBrep(fromSurface, absoluteTolerance, out center, out radius);
            }

            return false;
        }

        double tol = absoluteTolerance;
        switch (geometryInput.TryDuplicateBrepOrSurface(out Brep? dupBrep, out Surface? dupSurface))
        {
            case DuplicatedGeometryPayloadKind.SurfaceBrep:
            {
                Brep surfaceBrep = dupBrep!;
                try
                {
                    return sourceKind == GeometrySourceKind.Surface &&
                           TryQualifyClosedUntrimmedSphereBrep(surfaceBrep, tol, out center, out radius);
                }
                finally
                {
                    surfaceBrep.Dispose();
                }
            }
            case DuplicatedGeometryPayloadKind.Brep:
            {
                Brep brep = dupBrep!;
                try
                {
                    return sourceKind == GeometrySourceKind.Brep &&
                           TryQualifyClosedUntrimmedSphereBrep(brep, tol, out center, out radius);
                }
                finally
                {
                    brep.Dispose();
                }
            }
            case DuplicatedGeometryPayloadKind.Surface:
            {
                Surface surface = dupSurface!;
                try
                {
                    if (sourceKind != GeometrySourceKind.Surface || !surface.IsValid)
                    {
                        return false;
                    }

                    using Brep? tempBrep = Brep.CreateFromSurface(surface);
                    return TryQualifyClosedUntrimmedSphereBrep(tempBrep, tol, out center, out radius);
                }
                finally
                {
                    surface.Dispose();
                }
            }
            default:
                return false;
        }
    }


    private static string DescribeSphereDemandDecision(
        Point3d center, double radius, double resolvedAllowanceMm, double allowanceModelUnits,
        int maxTriangles, CubeSphereClosedMesh closedSpec, int vertexCount, int faceCount,
        string modelUnits, string? contentIdentity, double height, bool isExplicitAllowance,
        double geometryConstructionElapsedMs, double reportElapsedMs, double transferElapsedMs,
        double spatialSolveElapsedMs, double? manualRequestedEdge = null, double? actualMaxEdge = null) =>
        SphereCubeChartMeshBuilder.DescribeSphereDemandDecision(
            center, radius, resolvedAllowanceMm, allowanceModelUnits, maxTriangles, closedSpec,
            vertexCount, faceCount, modelUnits, contentIdentity, height, isExplicitAllowance,
            geometryConstructionElapsedMs, reportElapsedMs, transferElapsedMs, spatialSolveElapsedMs,
            manualRequestedEdge, actualMaxEdge);

    internal static bool TryBuildDisplacedSphereMeshAndReport(
        Point3d sphereCenter,
        double sphereRadius,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        double documentTolerance,
        int maxTriangles,
        string? contentIdentity,
        string modelUnits,
        out Mesh? sphereMesh,
        out DisplaceFinalMeshErrorReport? finalError,
        out CubeSphereClosedMesh? closedSpec,
        out string? failureDetail) =>
        TryBuildDisplacedSphereMeshAndReport(
            sphereCenter,
            sphereRadius,
            spatial,
            decodedField,
            processedField,
            neutral,
            height,
            allowanceModelUnits,
            maxEdgeLength: null,
            documentTolerance,
            maxTriangles,
            contentIdentity,
            modelUnits,
            out sphereMesh,
            out finalError,
            out closedSpec,
            out failureDetail);

    /// <summary>
    /// Builds a closed watertight displaced sphere <see cref="Mesh"/> driven jointly by real 3D vector
    /// error, exact placement-local Triplanar spherical-triangle demand witnesses, and an optional
    /// post-displacement 3D <paramref name="maxEdgeLength"/> bound in a single unified Rivara LEPP pass,
    /// and computes an independent <see cref="DisplaceFinalMeshErrorReport"/>.
    /// </summary>
    internal static bool TryBuildDisplacedSphereMeshAndReport(
        Point3d sphereCenter,
        double sphereRadius,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        double? maxEdgeLength,
        double documentTolerance,
        int maxTriangles,
        string? contentIdentity,
        string modelUnits,
        out Mesh? sphereMesh,
        out DisplaceFinalMeshErrorReport? finalError,
        out CubeSphereClosedMesh? closedSpec,
        out string? failureDetail)
    {
        sphereMesh = null;
        finalError = null;
        closedSpec = null;
        failureDetail = null;

        if (!sphereCenter.IsValid || !double.IsFinite(sphereRadius) || !(sphereRadius > 0.0) ||
            spatial is null || decodedField is null || processedField is null ||
            (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray) ||
            !double.IsFinite(height) || !double.IsFinite(allowanceModelUnits) || !(allowanceModelUnits > 0.0) ||
            (maxEdgeLength is double req && (!double.IsFinite(req) || !(req > 0.0))) ||
            !double.IsFinite(documentTolerance) || !(documentTolerance > 0.0) ||
            maxTriangles < 12)
        {
            failureDetail = "Sphere vertical-slice pilot received invalid geometry, texture field, neutral, or allowance inputs.";
            return false;
        }

        double EvaluateDisplacementAtPositionNormal(CubeSpherePoint3 pos, CubeSpherePoint3 unitN)
        {
            if (height == 0.0)
            {
                return 0.0;
            }

            if (!spatial.TryProject(
                    pos.X, pos.Y, pos.Z,
                    unitN.X, unitN.Y, unitN.Z,
                    out SpatialProjectionCoordinates coords) ||
                !processedField.TryDisplacement(coords, neutral, height, out double disp) ||
                !double.IsFinite(disp))
            {
                return double.NaN;
            }

            return disp;
        }

        var geometryConstructionTimer = Stopwatch.StartNew();
        var coreCenter = new CubeSpherePoint3(sphereCenter.X, sphereCenter.Y, sphereCenter.Z);
        if (!SphereTriplanarDemandEvaluator.TryCreate(
                coreCenter, sphereRadius, allowanceModelUnits, spatial.Placement, EvaluateDisplacementAtPositionNormal,
                processedField.ProcessedTexture, neutral, height,
                out CubeSphereTriangleDemandEvaluator? demandEvaluator, out failureDetail))
        {
            return false;
        }
        return SphereCubeChartMeshBuilder.TryBuildMeshAndReport(
            coreCenter, sphereRadius, EvaluateDisplacementAtPositionNormal, allowanceModelUnits,
            maxEdgeLength, maxTriangles, demandEvaluator, spatial, decodedField, processedField,
            neutral, height, documentTolerance, contentIdentity, modelUnits, geometryConstructionTimer,
            out sphereMesh, out finalError, out closedSpec, out failureDetail);
    }

    /// <summary>
    /// Converts a millimeter engineering allowance via <see cref="EngineeringAllowanceUnits"/> and builds a
    /// closed watertight displaced sphere <see cref="Mesh"/> plus <see cref="DisplaceFinalMeshErrorReport"/>
    /// without coupling sphere orchestration to <see cref="PlanarDemandWholePilot"/>.
    /// </summary>
    internal static bool TryBuildDisplacedSphereMeshAndReport(
        Point3d sphereCenter,
        double sphereRadius,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        UnitSystem modelUnits,
        double engineeringAllowanceMm,
        double documentTolerance,
        int maxTriangles,
        string? contentIdentity,
        out Mesh? sphereMesh,
        out DisplaceFinalMeshErrorReport? finalError,
        out CubeSphereClosedMesh? closedSpec,
        out string? failureDetail)
    {
        sphereMesh = null;
        finalError = null;
        closedSpec = null;

        if (!EngineeringAllowanceUnits.TryConvertToModelUnits(
                modelUnits,
                engineeringAllowanceMm,
                out double allowanceModelUnits))
        {
            failureDetail = "Sphere vertical-slice pilot received an invalid engineering allowance or unsupported Rhino unit system.";
            return false;
        }

        return TryBuildDisplacedSphereMeshAndReport(
            sphereCenter,
            sphereRadius,
            spatial,
            decodedField,
            processedField,
            neutral,
            height,
            allowanceModelUnits,
            documentTolerance,
            maxTriangles,
            contentIdentity,
            modelUnits.ToString(),
            out sphereMesh,
            out finalError,
            out closedSpec,
            out failureDetail);
    }
}

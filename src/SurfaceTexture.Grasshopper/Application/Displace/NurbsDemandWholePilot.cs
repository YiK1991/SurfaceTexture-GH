using System;
using System.Diagnostics;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// C1.6b host adapter: routes a regular, untrimmed, single-loop smooth parametric surface through the coupled
/// Core demand builder. Geometry comes from <see cref="GeometrySourcePreparer.ResolveRawSource"/> so this
/// Application file never touches any UI component assembly type, and analytic primitive shapes return <c>false</c>.
/// </summary>
internal static class NurbsDemandWholePilot
{
    internal static bool TryExecute(
        DisplaceWholeComputeInputs inputs, PreparedGeometryItem? prepared,
        AutoSpatialMappingDefinition spatial, TextureField decoded, SpatialProjectionField field,
        WholeComputeObservationBuilder? observation, out GeometryItemResult? pilotResult,
        int? maxOutputTriangles = null, RawGeometrySource? rawSource = null)
    {
        pilotResult = null;
        if (inputs is null || spatial is null || decoded is null || field is null ||
            inputs.Geometry is not { } geometryInput || (prepared is null && rawSource is null))
            return false;

        GeometrySourceKind preKind = prepared?.SourceKind ?? rawSource!.SourceKind;
        GeometryExpectation preExpectation = prepared?.Expectation ?? rawSource!.Expectation;
        if (preKind is not (GeometrySourceKind.Brep or GeometrySourceKind.Surface) ||
            preExpectation != GeometryExpectation.Open)
            return false;

        GeometryDocumentSettings settings = prepared?.DocumentSettings ?? rawSource!.DocumentSettings;
        double absoluteTolerance = settings.AbsoluteTolerance;
        if (!double.IsFinite(inputs.Height) ||
            decoded.Width <= 0 || decoded.Height <= 0 ||
            !(absoluteTolerance > 0.0) || !double.IsFinite(absoluteTolerance) ||
            (!inputs.AutoTargetEdge && !(inputs.RequestedEdge is double requested && double.IsFinite(requested) && requested > 0.0)) ||
            !EngineeringAllowanceUnits.TryConvertToModelUnits(
                settings.ModelUnits, inputs.ResolvedEngineeringAllowanceMm, out double allowanceModelUnits))
            return false;

        RawGeometrySource? owned = null;
        try
        {
            RawGeometrySource? source = rawSource;
            if (source is null)
            {
                GeometryRawSourceOutcome outcome = GeometrySourcePreparer.ResolveRawSource(geometryInput);
                if (outcome.RawSource is null) return false;
                owned = outcome.RawSource;
                source = owned;
            }

            bool qualifiedOk = TryQualifySurface(
                source, absoluteTolerance, out Surface? qualified, out double orientationSign, out Surface? ownedFaceSurface);
            try
            {
                return qualifiedOk && qualified is not null && TryBuildAndPublish(
                    inputs, prepared, source, qualified, orientationSign, spatial, decoded, field, observation,
                    absoluteTolerance, allowanceModelUnits, maxOutputTriangles, out pilotResult);
            }
            finally { ownedFaceSurface?.Dispose(); }
        }
        finally { owned?.Dispose(); }
    }

    private static bool TryBuildAndPublish(
        DisplaceWholeComputeInputs inputs, PreparedGeometryItem? prepared, RawGeometrySource source,
        Surface qualified, double orientationSign, AutoSpatialMappingDefinition spatial,
        TextureField decoded, SpatialProjectionField field, WholeComputeObservationBuilder? observation,
        double absoluteTolerance, double allowanceModelUnits, int? maxOutputTriangles,
        out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        int cap = WholeItemTriangleBudget.DefaultWholeItemMaxTriangles;
        int budget = maxOutputTriangles.HasValue ? Math.Min(maxOutputTriangles.Value, cap) : cap;
        if (budget < WholeItemBudgetMath.MinTrianglesPerFace) return false;

        var spatialScopeTimer = Stopwatch.StartNew();
        TextureField texture = field.ProcessedTexture;
        double height = inputs.Height;
        double? relFraction = inputs.EngineeringAllowanceMm.HasValue ? null : DemandConstructionOptions.Default.RelativeFeatureAllowanceFraction;
        if (height != 0.0 && texture.GlobalAmplitude > 0.0)
            allowanceModelUnits = DemandFieldIndex.ComputeGlobalBaseAllowance(texture.GlobalAmplitude, Math.Abs(height), allowanceModelUnits, relFraction);

        TextureNeutral neutral = inputs.Neutral;
        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;

        ParametricSurfaceSample EvaluateSurface(double u, double v) => SampleSurface(qualified, orientationSign, u, v);

        bool EvaluateDisplacement(in ParametricSurfaceSample sample, out double displacementMm)
        {
            displacementMm = 0.0;
            if (!sample.Valid) return false;
            if (height == 0.0) return true;
            return spatial.TryProject(
                       sample.Px, sample.Py, sample.Pz, sample.Nx, sample.Ny, sample.Nz,
                       out SpatialProjectionCoordinates coords) &&
                   field.TryDisplacement(coords, neutral, height, out displacementMm) &&
                   double.IsFinite(displacementMm);
        }

        bool ProbeDemand(
            ReadOnlySpan<ParametricSurfaceSample> samples, double baseChordDevMm,
            double baseLongestEdgeMm, double sampledErrorMm, out double requiredAllowanceMm)
        {
            _ = sampledErrorMm;
            requiredAllowanceMm = 0.0;
            int count = samples.Length;
            if (height == 0.0 || count == 0 || !(texture.GlobalAmplitude > 0.0)) return false;

            Span<SpatialProjectionCoordinates> coords = count <= 16 ? stackalloc SpatialProjectionCoordinates[count] : new SpatialProjectionCoordinates[count];

            double n0x = samples[0].Nx, n0y = samples[0].Ny, n0z = samples[0].Nz;
            double minLnx = double.PositiveInfinity, maxLnx = double.NegativeInfinity;
            double minLny = double.PositiveInfinity, maxLny = double.NegativeInfinity;
            double minLnz = double.PositiveInfinity, maxLnz = double.NegativeInfinity;
            double minDot = 1.0;

            for (int i = 0; i < count; i++)
            {
                ref readonly ParametricSurfaceSample s = ref samples[i];
                if (!s.Valid ||
                    !SpatialProjection.TryWorldToLocalNormal(
                        spatial.Placement, s.Nx, s.Ny, s.Nz, out double lnx, out double lny, out double lnz) ||
                    !spatial.TryProject(s.Px, s.Py, s.Pz, s.Nx, s.Ny, s.Nz, out coords[i]))
                    return false;
                if (lnx < minLnx) minLnx = lnx; if (lnx > maxLnx) maxLnx = lnx;
                if (lny < minLny) minLny = lny; if (lny > maxLny) maxLny = lny;
                if (lnz < minLnz) minLnz = lnz; if (lnz > maxLnz) maxLnz = lnz;
                double dot = Math.Clamp((s.Nx * n0x) + (s.Ny * n0y) + (s.Nz * n0z), -1.0, 1.0);
                if (dot < minDot) minDot = dot;
            }

            double sinTurn = minDot <= 0.0 ? 1.0 : Math.Sqrt(Math.Max(0.0, 1.0 - (minDot * minDot)));
            NormalAxisBounds(minLnx, maxLnx, sinTurn, out double loX, out double hiX, out double loXp, out double hiXp);
            NormalAxisBounds(minLny, maxLny, sinTurn, out double loY, out double hiY, out double loYp, out double hiYp);
            NormalAxisBounds(minLnz, maxLnz, sinTurn, out double loZ, out double hiZ, out double loZp, out double hiZp);

            double denomYz = hiXp + loYp + loZp, denomXz = loXp + hiYp + loZp, denomXy = loXp + loYp + hiZp;
            double wMaxYz = denomYz > 0.0 ? hiXp / denomYz : 0.0;
            double wMaxXz = denomXz > 0.0 ? hiYp / denomXz : 0.0;
            double wMaxXy = denomXy > 0.0 ? hiZp / denomXy : 0.0;

            double fallbackPad = (2.0 * Math.Max(0.0, baseChordDevMm)) + (0.25 * Math.Max(0.0, baseLongestEdgeMm) * sinTurn);
            double fbPadU = fallbackPad / spatial.PeriodU, fbPadV = fallbackPad / spatial.PeriodV;
            double absHeight = Math.Abs(height), bestRequiredMm = 0.0;

            for (int channel = 0; channel < 3; channel++)
            {
                (double wMaxCh, double loAxis, double hiAxis) = channel switch { 0 => (wMaxYz, loX, hiX), 1 => (wMaxXz, loY, hiY), _ => (wMaxXy, loZ, hiZ) };
                if (!(wMaxCh > 1e-12)) continue;

                double sampleWMax = 0.0;
                double rawMinU = double.PositiveInfinity, rawMaxU = double.NegativeInfinity;
                double rawMinV = double.PositiveInfinity, rawMaxV = double.NegativeInfinity;
                for (int i = 0; i < count; i++)
                {
                    (double cu, double cv, double cw) = SelectChannel(in coords[i], channel);
                    if (cw > sampleWMax) sampleWMax = cw;
                    if (cu < rawMinU) rawMinU = cu; if (cu > rawMaxU) rawMaxU = cu;
                    if (cv < rawMinV) rawMinV = cv; if (cv > rawMaxV) rawMaxV = cv;
                }

                double obsMin = double.PositiveInfinity, obsMax = double.NegativeInfinity;
                double wCut = 0.25 * sampleWMax;
                for (int i = 0; i < count; i++)
                {
                    (double cu, double cv, double cw) = SelectChannel(in coords[i], channel);
                    if (cw < wCut) continue;
                    double observed = texture.SampleRepeatSmooth(cu, cv);
                    if (!double.IsFinite(observed)) continue;
                    if (observed < obsMin) obsMin = observed; if (observed > obsMax) obsMax = observed;
                }

                if (!(obsMin <= obsMax)) continue;

                bool mirrorFlip = loAxis < 0.0 && hiAxis > 0.0;
                (double u0, double v0, _) = SelectChannel(in coords[0], channel);
                (double u1, double v1, _) = SelectChannel(in coords[Math.Min(1, count - 1)], channel);
                (double u2, double v2, _) = SelectChannel(in coords[Math.Min(2, count - 1)], channel);
                ComputePerAxisUvPad(coords, count, channel, texture.Width, texture.Height, fbPadU, fbPadV, out double padU, out double padV);

                double minU = rawMinU - padU, maxU = rawMaxU + padU;
                double minV = rawMinV - padV, maxV = rawMaxV + padV;
                if (!mirrorFlip && (maxU - minU) * texture.Width < 0.5 && (maxV - minV) * texture.Height < 0.5) continue;

                double bMin, bMax;
                if (!mirrorFlip) { QueryChannelRange(texture, minU, maxU, minV, maxV, out bMin, out bMax); }
                else
                {
                    var posSigns = new SpatialProjectionBranchSigns(1, 1, 1);
                    SpatialProjectionBranchSigns negSigns = channel switch { 0 => new(-1, 1, 1), 1 => new(1, -1, 1), _ => new(1, 1, -1) };
                    if (!TryQueryBranchRange(texture, spatial.Placement, samples, channel, posSigns, fbPadU, fbPadV, out double posMin, out double posMax) ||
                        !TryQueryBranchRange(texture, spatial.Placement, samples, channel, negSigns, fbPadU, fbPadV, out double negMin, out double negMax))
                        return false;

                    bMin = Math.Min(posMin, negMin);
                    bMax = Math.Max(posMax, negMax);
                }

                double spanMm = wMaxCh * absHeight * Math.Max(0.0, bMax - bMin);
                double unseenMm = wMaxCh * absHeight * Math.Max(0.0, Math.Max(bMax - obsMax, obsMin - bMin));
                if (!(unseenMm > allowanceModelUnits) && !(spanMm > allowanceModelUnits)) continue;
                if (!mirrorFlip && TryComputeTriangleCurvatureBound(
                        texture, u0, v0, u1, v1, u2, v2, padU, padV,
                        out double triMinS, out double triMaxS, out double nonlinearBound))
                {
                    // A rim whose probes already saw the full range has zero unseen demand, but the cell still bends:
                    // the smaller of the covered span and the curvature bound is what the facet has to resolve.
                    double triSpanMm = wMaxCh * absHeight * Math.Max(0.0, triMaxS - triMinS);
                    double demandMm = Math.Min(triSpanMm, wMaxCh * absHeight * nonlinearBound);
                    if (!(demandMm > allowanceModelUnits)) continue;
                    bestRequiredMm = Math.Max(bestRequiredMm, demandMm);
                    continue;
                }

                if (!(unseenMm > allowanceModelUnits)) continue;
                bestRequiredMm = Math.Max(bestRequiredMm, unseenMm);
            }

            requiredAllowanceMm = bestRequiredMm;
            return requiredAllowanceMm > allowanceModelUnits;
        }

        var refinementTimer = Stopwatch.StartNew();
        bool builtOk = ParametricSurfaceAdaptiveBuilder.TryBuild(
            EvaluateSurface, EvaluateDisplacement, allowanceModelUnits, budget,
            out ParametricSurfaceMesh? built, initialQuads: 8, maxEdgeLengthMm: manualRequestedEdge, demandProbe: ProbeDemand);
        refinementTimer.Stop();
        if (!builtOk || built is null || built.Triangles.Count == 0) return false;

        Mesh? mesh = null;
        try
        {
            mesh = new Mesh();
            mesh.Vertices.UseDoublePrecisionVertices = true;
            foreach ((double px, double py, double pz, double u, double v) in built.Vertices)
            {
                mesh.Vertices.Add(px, py, pz);
                mesh.TextureCoordinates.Add(u, v);
            }

            bool reversed = orientationSign < 0.0;
            foreach ((int a, int b, int c) in built.Triangles) mesh.Faces.AddFace(a, reversed ? c : b, reversed ? b : c);

            mesh.Normals.ComputeNormals();
            mesh.Compact();
            if (mesh.Faces.Count != built.Triangles.Count || mesh.Vertices.Count != built.Vertices.Count) return false;
            if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(mesh, budget, out _)) return false;

            string modeName = manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto";
            string bypass = $"The qualified regular parametric surface {modeName} solve constructed its working Mesh directly from the shared Core coupled demand builder and bypassed PrepareAutoNativeSeed and NativeSeed cleanly.";
            observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
                attempted: false, attemptedReason: bypass, generated: false, generatedReason: bypass,
                adopted: false, adoptedReason: bypass, fellBack: false, fellBackReason: bypass));
            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, bypass);

            GeometryItemResult transfer = WholeDisplacement.ValidateAndTransferLazy(
                prepared is not null ? prepared.Identity : source.Identity,
                prepared is not null ? prepared.SourceKind : source.SourceKind,
                prepared is not null ? prepared.Expectation : source.Expectation,
                prepared is not null ? prepared.DocumentSettings : source.DocumentSettings,
                expectedSolidOrientation: 0, sourceEvaluationMap: null, mesh);
            mesh = null;

            if (transfer.State == GeometryResultState.Failure || transfer.Mesh is null)
            {
                observation?.MarkUnmeasured(
                    WholeComputeStage.M1, "Regular parametric displacement did not validate: " + transfer.Failure + ".");
                pilotResult = transfer;
                return true;
            }

            bool isEager = prepared is not null;
            observation?.ObserveMesh(
                WholeComputeStage.M1, transfer.Mesh, transfer.SourceEvaluationMap, isEager ? prepared : null,
                WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED, evaluatingMap: null, evaluatingOwner: isEager ? prepared : null);
            spatialScopeTimer.Stop();

            string modelUnits = (prepared?.DocumentSettings ?? source.DocumentSettings).ModelUnits.ToString();
            double? actualMaxEdge = manualRequestedEdge.HasValue &&
                DisplaceQuality.TryGetMaximumSurfaceEdge(transfer.Mesh, out double measuredEdge)
                ? measuredEdge
                : null;

            var evaluator = new NurbsFacetDomainEvaluator(qualified, reversed, spatial, decoded, field, neutral, height, built);
            DisplaceFinalMeshErrorReport finalError = FinalMeshErrorReport.BuildForFacetDomainEvaluator(
                transfer.Mesh, evaluator, spatial, decoded, field, neutral, height, absoluteTolerance,
                inputs.Texture?.ContentIdentity, modelUnits);
            finalError.RefinementElapsedMilliseconds = refinementTimer.Elapsed.TotalMilliseconds;
            finalError.RefinementPassCount = built.RefinementPasses;
            finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;

            string route = inputs.AutoTargetEdge ? "Auto Target Edge" : "Manual Target Edge";
            finalError.AutoTargetEdgeDecision = string.Create(
                CultureInfo.InvariantCulture,
                $"{route} routed regular untrimmed parametric surface through the shared Core coupled demand builder (vertices={built.Vertices.Count}, triangles={built.Triangles.Count}, allowance={allowanceModelUnits:R}, budgetLimited={built.BudgetLimited}, passLimitReached={built.PassLimitReached}, unresolvedDemandHint={built.HasUnresolvedDemandHint}, maxMeasuredVectorError={built.MaxMeasuredVectorError:R}, refinementSplits={built.RefinementSplits}, refinementPasses={built.RefinementPasses}).");
            if (built.BudgetLimited || built.HasUnresolvedDemandHint)
            {
                string stopReason = built.PassLimitReached
                    ? "reached the refinement pass limit"
                    : (built.BudgetLimited ? "reached the triangle budget" : "exited");
                finalError.RefinementLimitation = string.Create(
                    CultureInfo.InvariantCulture,
                    $"Regular parametric demand {stopReason}{(built.HasUnresolvedDemandHint ? " with unresolved texture demand hints" : string.Empty)} (max measured 3D vector error {built.MaxMeasuredVectorError:R}, allowance {allowanceModelUnits:R}). The safe current-resolution Mesh remains the published Result.");
            }

            if (manualRequestedEdge is double manualReq &&
                DisplaceWholeCompute.DescribeRequestedEdgeLimitation(manualReq, actualMaxEdge, absoluteTolerance, modelUnits) is { } limitation)
                finalError.RefinementLimitation = finalError.RefinementLimitation is { } existing ? existing + " " + limitation : limitation;
            if (built.BudgetLimited && !built.PassLimitReached)
                finalError.RefinementLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(finalError.RefinementLimitation);

            pilotResult = DisplaceWholeCompute.AttachReportEvidence(transfer, certification: null, finalError);
            return pilotResult is not null;
        }
        finally { mesh?.Dispose(); }
    }

    private static void NormalAxisBounds(
        double minLn, double maxLn, double pad, out double loSigned, out double hiSigned, out double loP4, out double hiP4)
    {
        loSigned = minLn - pad;
        hiSigned = maxLn + pad;
        double loAbs = loSigned <= 0.0 && hiSigned >= 0.0 ? 0.0 : Math.Min(Math.Abs(loSigned), Math.Abs(hiSigned));
        double hiAbs = Math.Max(Math.Abs(loSigned), Math.Abs(hiSigned));
        double lo2 = loAbs * loAbs, hi2 = hiAbs * hiAbs;
        loP4 = lo2 * lo2;
        hiP4 = hi2 * hi2;
    }

    private static (double U, double V, double W) SelectChannel(in SpatialProjectionCoordinates c, int channel) =>
        channel switch { 0 => (c.Uyz, c.Vyz, c.Wx), 1 => (c.Uxz, c.Vxz, c.Wy), _ => (c.Uxy, c.Vxy, c.Wz) };

    private static void QueryChannelRange(
        TextureField texture, double minU, double maxU, double minV, double maxV, out double bMin, out double bMax)
    {
        texture.SampleRepeatRangeExact(minU, maxU, minV, maxV, out bMin, out bMax, out _);
    }

    private static readonly (double W0, double W1, double W2)[] InteriorProbeWeights =
    {
        (2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0), (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0), (1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0),
        (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5), (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
    };

    private static void ComputePerAxisUvPad(
        ReadOnlySpan<SpatialProjectionCoordinates> coords, int count, int channel, int tw, int th,
        double fbPadU, double fbPadV, out double padU, out double padV)
    {
        if (count < 10) { padU = fbPadU; padV = fbPadV; return; }
        (double u0, double v0, _) = SelectChannel(in coords[0], channel);
        (double u1, double v1, _) = SelectChannel(in coords[1], channel);
        (double u2, double v2, _) = SelectChannel(in coords[2], channel);
        double devU = 0.0, devV = 0.0;
        for (int k = 0; k < 7; k++)
        {
            (double w0, double w1, double w2) = InteriorProbeWeights[k];
            (double cu, double cv, _) = SelectChannel(in coords[3 + k], channel);
            devU = Math.Max(devU, Math.Abs(cu - ((w0 * u0) + (w1 * u1) + (w2 * u2))));
            devV = Math.Max(devV, Math.Abs(cv - ((w0 * v0) + (w1 * v1) + (w2 * v2))));
        }
        padU = (2.0 * devU) + (1e-6 / Math.Max(1, tw));
        padV = (2.0 * devV) + (1e-6 / Math.Max(1, th));
    }

    /// <summary>
    /// Catmull-Rom endpoint curvature over one row or column of the 4x4 stencil: the second difference at both window
    /// ends, so a clamped Catmull-Rom surface cannot bend more than this inside the cell. Exactly zero for any affine
    /// sample sequence, which is what keeps flat and linear textures at zero splits.
    /// </summary>
    private static double CatmullRomCurvature(ReadOnlySpan<double> s, int iM, int i0, int i1, int i2)
    {
        double d20 = s[iM] - (2.0 * s[i0]) + s[i1];
        double d21 = s[i0] - (2.0 * s[i1]) + s[i2];
        return Math.Max(Math.Abs((2.0 * d20) - d21), Math.Abs((2.0 * d21) - d20));
    }

    internal static bool TryComputeTriangleCurvatureBound(
        TextureField texture, double u0, double v0, double u1, double v1, double u2, double v2,
        double padU, double padV, out double triMinS, out double triMaxS, out double nonlinearBound)
    {
        triMinS = double.NaN; triMaxS = double.NaN; nonlinearBound = double.PositiveInfinity;
        int tw = texture.Width, th = texture.Height;
        if (tw <= 0 || th <= 0) return false;
        double texPadX = (padU * tw) + 1e-6, texPadY = (padV * th) + 1e-6;
        // True un-clamped spans: the quadratic form needs the real sub-texel extent, otherwise a facet narrower than one
        // texel gets a bound as if it covered a whole texel and refines far past the allowance.
        double spanX = ((Math.Max(u0, Math.Max(u1, u2)) - Math.Min(u0, Math.Min(u1, u2))) * tw) + (2.0 * texPadX);
        double spanY = ((Math.Max(v0, Math.Max(v1, v2)) - Math.Min(v0, Math.Min(v1, v2))) * th) + (2.0 * texPadY);
        // Only the enumerated-cell budget stays floored, so the stack buffer is never over-read.
        if (Math.Max(1.0, spanX) * Math.Max(1.0, spanY) > 512.0) return false;
        Span<(long Ix, long Iy)> scratch = stackalloc (long, long)[256];
        ReadOnlySpan<double> s = texture.SamplesSpan;
        int n = StructuredTexelCellRange.EnumerateTriangleCells(
            new Vec2((u0 * tw) - 0.5, (v0 * th) - 0.5), new Vec2((u1 * tw) - 0.5, (v1 * th) - 0.5),
            new Vec2((u2 * tw) - 0.5, (v2 * th) - 0.5), scratch, s, tw, th, out triMinS, out triMaxS, texPadX, texPadY);
        if (n <= 0 || n > scratch.Length || !double.IsFinite(triMinS) || !double.IsFinite(triMaxS)) return false;
        double maxC2u = 0.0, maxC2v = 0.0, maxCuv = 0.0;
        for (int i = 0; i < n; i++)
        {
            (long ix, long iy) = scratch[i];
            int xm = WrapIdx(ix - 1L, tw), x0 = WrapIdx(ix, tw), x1 = WrapIdx(ix + 1L, tw), x2 = WrapIdx(ix + 2L, tw);
            int ym = WrapIdx(iy - 1L, th), y0 = WrapIdx(iy, th), y1 = WrapIdx(iy + 1L, th), y2 = WrapIdx(iy + 2L, th);
            int rM = ym * tw, r0 = y0 * tw, r1 = y1 * tw, r2 = y2 * tw;
            maxC2u = Math.Max(maxC2u, Math.Max(
                Math.Max(CatmullRomCurvature(s, rM + xm, rM + x0, rM + x1, rM + x2), CatmullRomCurvature(s, r0 + xm, r0 + x0, r0 + x1, r0 + x2)),
                Math.Max(CatmullRomCurvature(s, r1 + xm, r1 + x0, r1 + x1, r1 + x2), CatmullRomCurvature(s, r2 + xm, r2 + x0, r2 + x1, r2 + x2))));
            maxC2v = Math.Max(maxC2v, Math.Max(
                Math.Max(CatmullRomCurvature(s, rM + xm, r0 + xm, r1 + xm, r2 + xm), CatmullRomCurvature(s, rM + x0, r0 + x0, r1 + x0, r2 + x0)),
                Math.Max(CatmullRomCurvature(s, rM + x1, r0 + x1, r1 + x1, r2 + x1), CatmullRomCurvature(s, rM + x2, r0 + x2, r1 + x2, r2 + x2))));
            maxCuv = Math.Max(maxCuv, Math.Abs(s[r1 + x1] - s[r1 + x0] - s[r0 + x1] + s[r0 + x0]));
        }
        nonlinearBound = 0.125 * ((spanX * spanX * maxC2u) + (2.0 * spanX * spanY * maxCuv) + (spanY * spanY * maxC2v));
        return double.IsFinite(nonlinearBound);
    }

    private static int WrapIdx(long idx, int dim) { int r = (int)(idx % dim); return r < 0 ? r + dim : r; }

    private static bool TryQueryBranchRange(
        TextureField texture, in SpatialProjectionPlacement placement, ReadOnlySpan<ParametricSurfaceSample> samples,
        int channel, SpatialProjectionBranchSigns branch, double fbPadU, double fbPadV, out double bMin, out double bMax)
    {
        bMin = 0.0; bMax = 1.0;
        int n = samples.Length;
        Span<SpatialProjectionCoordinates> bc = n <= 16 ? stackalloc SpatialProjectionCoordinates[n] : new SpatialProjectionCoordinates[n];
        double minU = double.PositiveInfinity, maxU = double.NegativeInfinity, minV = double.PositiveInfinity, maxV = double.NegativeInfinity;
        for (int i = 0; i < n; i++)
        {
            ref readonly ParametricSurfaceSample s = ref samples[i];
            if (!SpatialProjection.TryProjectWithBranch(placement, s.Px, s.Py, s.Pz, s.Nx, s.Ny, s.Nz, branch, out bc[i])) return false;
            (double cu, double cv, _) = SelectChannel(in bc[i], channel);
            if (cu < minU) minU = cu; if (cu > maxU) maxU = cu;
            if (cv < minV) minV = cv; if (cv > maxV) maxV = cv;
        }
        ComputePerAxisUvPad(bc, n, channel, texture.Width, texture.Height, fbPadU, fbPadV, out double padU, out double padV);
        QueryChannelRange(texture, minU - padU, maxU + padU, minV - padV, maxV + padV, out bMin, out bMax);
        return true;
    }

    private sealed class NurbsFacetDomainEvaluator : IFacetErrorDomainEvaluator
    {
        private readonly Surface _surface;
        private readonly bool _reversed;
        private readonly AutoSpatialMappingDefinition _spatial;
        private readonly TextureField _decodedField;
        private readonly SpatialProjectionField _field;
        private readonly TextureNeutral _neutral;
        private readonly double _height;
        private readonly ParametricSurfaceMesh _built;

        internal NurbsFacetDomainEvaluator(
            Surface surface, bool reversed, AutoSpatialMappingDefinition spatial, TextureField decodedField,
            SpatialProjectionField field, TextureNeutral neutral, double height, ParametricSurfaceMesh built) =>
            (_surface, _reversed, _spatial, _decodedField, _field, _neutral, _height, _built) =
            (surface, reversed, spatial, decodedField, field, neutral, height, built);

        public bool TryPrepareFacet(int finalFaceIndex, out PreparedFacetDomain facet)
        {
            facet = default;
            if (!TryCorners(finalFaceIndex, out int a, out int b, out int c)) return false;
            double texelsU = 0.0, texelsV = 0.0;
            bool hasSpan = TrySampleCorner(a, out Point3d p0, out Vector3d n0) &&
                           TrySampleCorner(b, out Point3d p1, out Vector3d n1) &&
                           TrySampleCorner(c, out Point3d p2, out Vector3d n2) &&
                           FinalMeshErrorReport.TryComputeSpatialTexelSpan(
                               _spatial, _decodedField, p0, n0, p1, n1, p2, n2, out texelsU, out texelsV);
            facet = new PreparedFacetDomain(hasSpan ? texelsU : 0.0, hasSpan ? texelsV : 0.0, HasTexelSpan: hasSpan, IsCreaseFacet: false);
            return true;
        }

        public bool TryEvaluateSample(
            int finalFaceIndex, double b0, double b1, double b2,
            out Point3d sourceP0, out Vector3d sourceN0, out double expectedDisplacementD,
            out FacetSampleDiagnostics diagnostics)
        {
            sourceP0 = Point3d.Unset;
            sourceN0 = Vector3d.Zero;
            expectedDisplacementD = 0.0;
            diagnostics = default;
            if (!TryCorners(finalFaceIndex, out int a, out int b, out int c)) return false;

            double u = (b0 * _built.Vertices[a].U) + (b1 * _built.Vertices[b].U) + (b2 * _built.Vertices[c].U);
            double v = (b0 * _built.Vertices[a].V) + (b1 * _built.Vertices[b].V) + (b2 * _built.Vertices[c].V);
            ParametricSurfaceSample sample = SampleSurface(_surface, _reversed ? -1.0 : 1.0, u, v);
            if (!sample.Valid) return false;

            sourceP0 = new Point3d(sample.Px, sample.Py, sample.Pz);
            sourceN0 = new Vector3d(sample.Nx, sample.Ny, sample.Nz);
            if (!_spatial.TryProject(sample.Px, sample.Py, sample.Pz, sample.Nx, sample.Ny, sample.Nz, out SpatialProjectionCoordinates coords) ||
                (_height != 0.0 && !_field.TryDisplacement(coords, _neutral, _height, out expectedDisplacementD)))
                return false;

            FinalMeshErrorReport.ClassifySpatialProjection(
                in coords, _decodedField.Width, _decodedField.Height, out string direction, out bool nearSeam, out bool nearBlend);
            diagnostics = new FacetSampleDiagnostics(direction, nearSeam, nearBlend);
            return true;
        }

        private bool TryCorners(int finalFaceIndex, out int a, out int b, out int c)
        {
            a = b = c = 0;
            if ((uint)finalFaceIndex >= (uint)_built.Triangles.Count) return false;
            (int A, int B, int C) triangle = _built.Triangles[finalFaceIndex];
            (a, b, c) = _reversed ? (triangle.A, triangle.C, triangle.B) : triangle;
            return true;
        }

        private bool TrySampleCorner(int index, out Point3d point, out Vector3d normal)
        {
            point = Point3d.Unset;
            normal = Vector3d.Zero;
            ParametricSurfaceSample sample = SampleSurface(
                _surface, _reversed ? -1.0 : 1.0, _built.Vertices[index].U, _built.Vertices[index].V);
            if (!sample.Valid) return false;
            point = new Point3d(sample.Px, sample.Py, sample.Pz);
            normal = new Vector3d(sample.Nx, sample.Ny, sample.Nz);
            return true;
        }
    }

    private static bool TryQualifySurface(
        RawGeometrySource source, double absoluteTolerance,
        out Surface? surface, out double orientationSign, out Surface? ownedFaceSurface)
    {
        surface = null;
        ownedFaceSurface = null;
        orientationSign = 1.0;
        if (source.Expectation != GeometryExpectation.Open) return false;

        if (source.Brep is { } brep)
        {
            if (brep.Faces.Count != 1) return false;
            BrepFace face = brep.Faces[0];
            if (!face.IsSurface ||
                face.Loops.Count != 1 ||
                face.OuterLoop is not { IsValid: true, LoopType: BrepLoopType.Outer } ||
                face.IsClosed(0) || face.IsClosed(1) ||
                face.IsSingular(0) || face.IsSingular(1) || face.IsSingular(2) || face.IsSingular(3) ||
                face.UnderlyingSurface() is not { } faceSurface)
                return false;

            if (!IsQualifiedShape(faceSurface, absoluteTolerance)) { faceSurface.Dispose(); return false; }

            surface = faceSurface;
            ownedFaceSurface = faceSurface;
            orientationSign = face.OrientationIsReversed ? -1.0 : 1.0;
            return true;
        }

        if (source.Surface is not { } loose || loose.IsClosed(0) || loose.IsClosed(1) ||
            loose.IsSingular(0) || loose.IsSingular(1) || loose.IsSingular(2) || loose.IsSingular(3) ||
            !IsQualifiedShape(loose, absoluteTolerance))
            return false;

        surface = loose;
        return true;
    }

    private static bool IsQualifiedShape(Surface surface, double absoluteTolerance) =>
        surface.IsValid && !surface.IsPeriodic(0) && !surface.IsPeriodic(1) &&
        surface.Domain(0).Length > 0.0 && surface.Domain(1).Length > 0.0 &&
        !surface.TryGetPlane(out _, absoluteTolerance) &&
        !surface.TryGetCylinder(out _, absoluteTolerance) &&
        !surface.TryGetCone(out _, absoluteTolerance) &&
        !surface.TryGetTorus(out _, absoluteTolerance) &&
        !surface.TryGetSphere(out _, absoluteTolerance) &&
        !HasInteriorKink(surface, 0) &&
        !HasInteriorKink(surface, 1);

    private static bool HasInteriorKink(Surface surface, int direction)
    {
        Interval domain = surface.Domain(direction);
        if (!double.IsFinite(domain.Min) || !double.IsFinite(domain.Max) || !(domain.Length > 0.0)) return true;
        double margin = 1e-9 * domain.Length, lo = domain.Min + margin, hi = domain.Max - margin;
        return lo < hi &&
               surface.GetNextDiscontinuity(direction, Continuity.G1_continuous, lo, hi, out double t) &&
               t > lo && t < hi;
    }

    private static ParametricSurfaceSample SampleSurface(Surface surface, double orientationSign, double u, double v)
    {
        double uu = surface.Domain(0).ParameterAt(Math.Clamp(u, 0.0, 1.0));
        double vv = surface.Domain(1).ParameterAt(Math.Clamp(v, 0.0, 1.0));
        if (!surface.FrameAt(uu, vv, out Plane frame)) return default;
        Vector3d normal = frame.ZAxis * orientationSign;
        if (!normal.Unitize()) return default;
        Point3d origin = frame.Origin;
        return new ParametricSurfaceSample(origin.X, origin.Y, origin.Z, normal.X, normal.Y, normal.Z, true);
    }
}

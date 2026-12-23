using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Unwrapped cylindrical demand mesh construction and coupled curvature step sizing.</summary>
internal static class CylinderUnwrappedBuilder
{
    internal static CylinderDemandMesh.UnwrappedBuildState ConstructUnwrappedCore(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double? axialStartMm,
        double? axialEndMm,
        double? thetaStart,
        double? thetaEnd,
        bool inwardNormal,
        CylinderDemandOptions? options,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(processedField);
        TextureGeometryDemand.ValidateNeutral(neutral);
        TextureGeometryDemand.ValidateHeightAndAllowance(height, errorAllowanceMm);

        CylinderDemandOptions resolvedOptions = options ?? CylinderDemandOptions.Default;
        CylinderDemandMesh.ValidateOptions(resolvedOptions);

        CylinderDemandMesh.ResolveRange(
            frame,
            axialStartMm,
            axialEndMm,
            thetaStart,
            thetaEnd,
            out double resolvedAxialStart,
            out double resolvedAxialEnd,
            out double resolvedThetaStart,
            out double resolvedThetaEnd);

        double thetaSpan = resolvedThetaEnd - resolvedThetaStart;
        bool isFullClosed = frame.IsClosedCircumference && Math.Abs(thetaSpan - CylinderDemandMesh.TwoPi) <= 1e-9;

        // Validate inward radial safety across exact field sample bounds before allocating mesh structures.
        ReadOnlySpan<double> samples = processedField.SamplesSpan;
        double minSample = samples[0];
        double maxSample = samples[0];
        for (int i = 1; i < samples.Length; i++)
        {
            double sv = samples[i];
            if (sv < minSample) minSample = sv;
            if (sv > maxSample) maxSample = sv;
        }

        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        double normalSign = inwardNormal ? -1.0 : 1.0;
        double d0 = normalSign * height * (minSample - neutralShift);
        double d1 = normalSign * height * (maxSample - neutralShift);
        double minSignedRadial = Math.Min(d0, d1);
        double maxOutwardDisp = Math.Max(0.0, Math.Max(d0, d1));
        if (!double.IsFinite(minSignedRadial) || frame.Radius + minSignedRadial <= 1e-6 * frame.Radius)
        {
            throw new ArgumentOutOfRangeException(
                nameof(height),
                height,
                "Inward texture displacement exceeds cylinder radius safety margin and would invert across the axis.");
        }

        var watch = Stopwatch.StartNew();
        double rEff = frame.Radius + maxOutwardDisp;
        bool isConstantField = height == 0.0 || maxSample == minSample;

        double curvatureAllowance = isConstantField
            ? errorAllowanceMm
            : resolvedOptions.CurvatureBudgetFraction * errorAllowanceMm;
        double textureAllowance = isConstantField
            ? 0.0
            : errorAllowanceMm - curvatureAllowance;

        double sMin = frame.Radius * resolvedThetaStart;
        double sMax = frame.Radius * resolvedThetaEnd;

        var unrolledPlacement = new SpatialProjectionPlacement(
            frame.SizeU,
            frame.SizeV,
            frame.RotationRadians,
            frame.OffsetU,
            frame.OffsetV);

        double demandAllowance = isConstantField ? errorAllowanceMm : textureAllowance;
        ReconciledDemandResult planarResult = RegionMeshReconciler.ConstructPlanarBox(
            processedField,
            unrolledPlacement,
            neutral,
            height,
            demandAllowance,
            sMin,
            sMax,
            resolvedAxialStart,
            resolvedAxialEnd,
            resolvedOptions.DemandOptions,
            resolvedOptions.DirectionalOptions,
            precomputedIndex,
            canonicalMotifCache);

        double sagMaxAllowedDeltaTheta = Math.Min(
            Math.PI / 3.0,
            2.0 * Math.Acos(1.0 - Math.Clamp(curvatureAllowance / rEff, 1e-12, 0.5)));
        double maxAllowedDeltaTheta = isConstantField
            ? sagMaxAllowedDeltaTheta
            : ComputeCoupledMaxDeltaThetaRad(
                frame.Radius,
                normalSign,
                curvatureAllowance,
                Math.Max(curvatureAllowance, 0.5 * errorAllowanceMm),
                sagMaxAllowedDeltaTheta,
                planarResult.Mesh.Vertices,
                planarResult.Mesh.Triangles);

        int sliceCount = Math.Max(isFullClosed ? 6 : 1, (int)Math.Ceiling(thetaSpan / maxAllowedDeltaTheta));
        while ((thetaSpan / sliceCount) > maxAllowedDeltaTheta)
        {
            sliceCount++;
        }

        var cuts = CylinderCurvatureSlicer.BuildSliceCuts(sMin, sMax, sliceCount);

        double snapEpsS = Math.Min(BoxClipper2D.ComputeSnapEpsilon2D(sMin, sMax), 1e-4 * ((sMax - sMin) / sliceCount));
        double snapEpsZ = BoxClipper2D.ComputeSnapEpsilon2D(resolvedAxialStart, resolvedAxialEnd);
        double maxWorldUlp = ComputeMaxWorldFloat32Ulp(
            frame, resolvedAxialStart, resolvedAxialEnd,
            Math.Max(Math.Abs(d0), Math.Abs(d1)));
        double safeCutSnapS = Math.Max(snapEpsS, Math.Min(Math.Sqrt(3.0) * maxWorldUlp, 0.05 * ((sMax - sMin) / sliceCount)));

        List<(double S, double Z)> coords2D;
        List<(int A, int B, int C)> tris2D;
        int curvatureSplitTriangleCount = 0;
        int seamSplitTriangleCount = 0;
        int float32CollapsedEdgeCount = 0;
        double[]? seamZs = null;

        if (isConstantField)
        {
            CylinderCurvatureSlicer.BuildConstantStrip2D(cuts, resolvedAxialStart, resolvedAxialEnd, out coords2D, out tris2D);
            if (isFullClosed)
            {
                seamZs = new[] { resolvedAxialStart, resolvedAxialEnd };
            }
        }
        else
        {
            CylinderCurvatureSlicer.SlicePlanarMeshAlongCurvatureCuts(
                planarResult.Mesh.Vertices,
                planarResult.Mesh.Triangles,
                cuts,
                resolvedAxialStart,
                resolvedAxialEnd,
                snapEpsS,
                safeCutSnapS,
                snapEpsZ,
                out coords2D,
                out tris2D,
                out curvatureSplitTriangleCount);

            bool SyncVerticalStations()
            {
                if (isFullClosed)
                {
                    CylinderSeamStationMatcher.MatchClosedSeamAndVerticalStations(
                        cuts,
                        resolvedAxialStart,
                        resolvedAxialEnd,
                        snapEpsS,
                        snapEpsZ,
                        coords2D,
                        tris2D,
                        ref seamSplitTriangleCount,
                        out seamZs,
                        out bool anyChanges);
                    return anyChanges;
                }
                else if (sliceCount > 1)
                {
                    int splitsBefore = seamSplitTriangleCount;
                    CylinderSeamStationMatcher.ReconcileVerticalStations(
                        cuts,
                        seamZs: null,
                        isFullClosed: false,
                        canonicalVertexStart: int.MaxValue,
                        snapEpsS,
                        snapEpsZ,
                        coords2D,
                        tris2D,
                        ref seamSplitTriangleCount);
                    return seamSplitTriangleCount != splitsBefore;
                }

                return false;
            }

            SyncVerticalStations();

            for (int iter = 0; iter < 4; iter++)
            {
                int collapsed = CylinderMicroEdgeCollapser.CollapseFloat32MicroEdges(
                    frame,
                    processedField,
                    neutral,
                    height,
                    inwardNormal,
                    resolvedThetaStart,
                    resolvedThetaEnd,
                    isFullClosed,
                    cuts,
                    resolvedAxialStart,
                    resolvedAxialEnd,
                    snapEpsS,
                    coords2D,
                    tris2D,
                    out bool modifiedCutOrSeam);
                if (collapsed == 0)
                {
                    break;
                }

                float32CollapsedEdgeCount += collapsed;
                if (!modifiedCutOrSeam || iter >= 3 || !SyncVerticalStations())
                {
                    break;
                }
            }
        }

        // Compact active vertices before optional A2.1 conformal trim clipping and 3D lifting.
        CylinderSurfaceLifter.Compact2DMesh(coords2D, tris2D);

        if (resolvedOptions.TrimOuterLoopSz is { Length: >= 3 } rawTrimOuter)
        {
            double clipClampTolS = Math.Max(snapEpsS, 1e-6 * (sMax - sMin));
            double clipClampTolZ = Math.Max(snapEpsZ, 1e-6 * Math.Max(1.0, resolvedAxialEnd - resolvedAxialStart));

            (double S, double Z)[] NormalizeTrimLoop((double S, double Z)[] loop)
            {
                var norm = new (double S, double Z)[loop.Length];
                for (int i = 0; i < loop.Length; i++)
                {
                    double ls = loop[i].S;
                    double lz = loop[i].Z;
                    if (isFullClosed)
                    {
                        if (Math.Abs(ls - sMin) <= clipClampTolS) ls = sMin;
                        else if (Math.Abs(ls - sMax) <= clipClampTolS) ls = sMax;
                    }
                    else
                    {
                        if (ls < sMin && sMin - ls <= clipClampTolS) ls = sMin;
                        else if (ls > sMax && ls - sMax <= clipClampTolS) ls = sMax;
                    }

                    if (lz < resolvedAxialStart && resolvedAxialStart - lz <= clipClampTolZ) lz = resolvedAxialStart;
                    else if (lz > resolvedAxialEnd && lz - resolvedAxialEnd <= clipClampTolZ) lz = resolvedAxialEnd;

                    norm[i] = (ls, lz);
                }

                return norm;
            }

            (double S, double Z)[] normOuter = NormalizeTrimLoop(rawTrimOuter);
            List<(double S, double Z)[]>? normHoles = null;
            if (resolvedOptions.TrimHoleLoopsSz is { Count: > 0 } rawHoles)
            {
                normHoles = new List<(double S, double Z)[]>(rawHoles.Count);
                for (int hi = 0; hi < rawHoles.Count; hi++)
                {
                    normHoles.Add(NormalizeTrimLoop(rawHoles[hi]));
                }
            }

            if (!ConformalPolygonClip2D.TryClip(
                    coords2D.ToArray(),
                    tris2D.ToArray(),
                    normOuter,
                    normHoles,
                    out ConformalPolygonClip2DResult? clipRes) ||
                clipRes is null)
            {
                throw new InvalidOperationException("ConformalPolygonClip2D failed to clip the cylindrical domain.");
            }

            coords2D = new List<(double S, double Z)>(clipRes.Vertices);
            tris2D = new List<(int A, int B, int C)>(clipRes.Triangles);
            if (isFullClosed)
            {
                for (int i = 0; i < coords2D.Count; i++)
                {
                    (double cs, double cz) = coords2D[i];
                    if (Math.Abs(cs - sMin) <= snapEpsS) coords2D[i] = (sMin, cz);
                    else if (Math.Abs(cs - sMax) <= snapEpsS) coords2D[i] = (sMax, cz);
                }
            }

            CylinderSurfaceLifter.Compact2DMesh(coords2D, tris2D);
        }

        var liftedList = new List<CylinderDemandMesh.LiftedPoint>(coords2D.Count);
        for (int i = 0; i < coords2D.Count; i++)
        {
            liftedList.Add(CylinderSurfaceLifter.LiftVertex2D(
                frame,
                processedField,
                neutral,
                height,
                inwardNormal,
                resolvedThetaStart,
                resolvedThetaEnd,
                isFullClosed,
                sMin,
                sMax,
                coords2D[i].S,
                coords2D[i].Z));
        }

        int manualSplitCount = 0;
        bool manualBudgetLimited = false;
        int maxFinalTriangles = resolvedOptions.MaxFinalTriangles ??
            (resolvedOptions.DemandOptions?.MaxOutputTriangles ?? DemandConstructionOptions.Default.MaxOutputTriangles);
        if (resolvedOptions.ManualMaxEdgeModelUnits is { } manualMaxEdge)
        {
            CylinderEdgeSubdivider3D.SubdivideOverlongEdges3D(
                frame,
                processedField,
                neutral,
                height,
                inwardNormal,
                resolvedThetaStart,
                resolvedThetaEnd,
                isFullClosed,
                sMin,
                sMax,
                snapEpsS,
                snapEpsZ,
                manualMaxEdge,
                maxFinalTriangles,
                coords2D,
                tris2D,
                liftedList,
                ref manualSplitCount,
                out manualBudgetLimited);
        }

        var liftedPoints = liftedList.ToArray();

        if (!isConstantField)
        {
            CylinderSurfaceLifter.FixCurvedNormalInvertedSlivers(
                liftedPoints,
                coords2D,
                tris2D,
                cuts,
                resolvedAxialStart,
                resolvedAxialEnd,
                snapEpsS,
                maxAllowedDeltaTheta,
                inwardNormal);

            if (resolvedOptions.ManualMaxEdgeModelUnits is { } postFlipMaxEdge &&
                !manualBudgetLimited &&
                CylinderEdgeSubdivider3D.HasOverlongEdge3D(liftedList, tris2D, postFlipMaxEdge))
            {
                CylinderEdgeSubdivider3D.SubdivideOverlongEdges3D(
                    frame,
                    processedField,
                    neutral,
                    height,
                    inwardNormal,
                    resolvedThetaStart,
                    resolvedThetaEnd,
                    isFullClosed,
                    sMin,
                    sMax,
                    snapEpsS,
                    snapEpsZ,
                    postFlipMaxEdge,
                    maxFinalTriangles,
                    coords2D,
                    tris2D,
                    liftedList,
                    ref manualSplitCount,
                    out manualBudgetLimited);
                liftedPoints = liftedList.ToArray();
            }
        }

        // Compute pre-weld maximum Δθ across all unwrapped triangles and return unwrapped build state.
        return new CylinderDemandMesh.UnwrappedBuildState
        {
            Watch = watch,
            ResolvedOptions = resolvedOptions,
            ResolvedAxialStart = resolvedAxialStart,
            ResolvedAxialEnd = resolvedAxialEnd,
            ResolvedThetaStart = resolvedThetaStart,
            ResolvedThetaEnd = resolvedThetaEnd,
            IsFullClosed = isFullClosed,
            EffectiveRadius = rEff,
            CurvatureAllowance = curvatureAllowance,
            TextureAllowance = textureAllowance,
            SMin = sMin,
            SMax = sMax,
            PlanarResult = planarResult,
            MaxAllowedDeltaTheta = maxAllowedDeltaTheta,
            SliceCount = sliceCount,
            SnapEpsS = snapEpsS,
            SnapEpsZ = snapEpsZ,
            Coords2D = coords2D,
            Tris2D = tris2D,
            CurvatureSplitTriangleCount = curvatureSplitTriangleCount,
            SeamSplitTriangleCount = seamSplitTriangleCount,
            Float32CollapsedEdgeCount = float32CollapsedEdgeCount,
            SeamZs = seamZs,
            LiftedPoints = liftedPoints,
            ManualSplitCount = manualSplitCount,
            ManualBudgetLimited = manualBudgetLimited,
        };
    }

    private static double ComputeCoupledMaxDeltaThetaRad(
        double radius,
        double normalSign,
        double curvatureAllowance,
        double radialCouplingAllowance,
        double sagMaxAllowedDeltaTheta,
        IReadOnlyList<DemandMeshVertex> srcVerts,
        IReadOnlyList<DemandMeshTriangle> srcTris)
    {
        double bestDeltaTheta = sagMaxAllowedDeltaTheta;
        double minAllowedRadius = 1e-6 * radius;
        const double minCoupledDeltaTheta = 1e-4;

        for (int t = 0; t < srcTris.Count; t++)
        {
            DemandMeshTriangle tri = srcTris[t];
            DemandMeshVertex va = srcVerts[tri.A];
            DemandMeshVertex vb = srcVerts[tri.B];
            DemandMeshVertex vc = srcVerts[tri.C];

            double sa = va.X, da = normalSign * va.Z;
            double sb = vb.X, db = normalSign * vb.Z;
            double sc = vc.X, dc = normalSign * vc.Z;

            double rMin = Math.Max(minAllowedRadius, radius + Math.Min(da, Math.Min(db, dc)));
            double rMax = Math.Max(rMin, radius + Math.Max(da, Math.Max(db, dc)));
            double rTriEff = Math.Max(radius, rMax);

            // Evaluate each edge for combined radial-sag + tangential/normal-rotation coupling error.
            for (int e = 0; e < 3; e++)
            {
                double s0, d0, s1, d1;
                if (e == 0) { s0 = sa; d0 = da; s1 = sb; d1 = db; }
                else if (e == 1) { s0 = sb; d0 = db; s1 = sc; d1 = dc; }
                else { s0 = sc; d0 = dc; s1 = sa; d1 = da; }

                double dtEdge = Math.Abs(s1 - s0) / radius;
                if (dtEdge <= 1e-12) continue;

                double gEdge = Math.Abs(d1 - d0) / dtEdge;
                if (gEdge <= 1e-12) continue;

                double dtCheck = Math.Min(bestDeltaTheta, dtEdge);
                double delta = 0.5 * dtCheck;
                double eSag = rTriEff * (1.0 - Math.Cos(delta));
                double eTang = gEdge * delta * Math.Sin(delta);
                double e3D = Math.Sqrt((eSag * eSag) + (eTang * eTang));
                double eRad = eSag + (gEdge * Math.Atan2(eTang, rMin * Math.Cos(delta)));

                if (e3D <= curvatureAllowance && eRad <= radialCouplingAllowance)
                {
                    continue;
                }

                double halfR = 0.5 * rTriEff;
                double denom3D = Math.Sqrt((halfR * halfR) + (gEdge * gEdge));
                double deltaSq3D = denom3D > 0.0 ? curvatureAllowance / denom3D : double.PositiveInfinity;

                double cosFloor = Math.Cos(0.5 * bestDeltaTheta);
                double denomRad = halfR + (cosFloor > 0.0 ? (gEdge * gEdge) / (rMin * cosFloor) : 0.0);
                double deltaSqRad = denomRad > 0.0 ? radialCouplingAllowance / denomRad : double.PositiveInfinity;

                double reqDeltaTheta = 2.0 * Math.Sqrt(Math.Min(deltaSq3D, deltaSqRad));
                if (reqDeltaTheta < bestDeltaTheta)
                {
                    bestDeltaTheta = Math.Max(minCoupledDeltaTheta, reqDeltaTheta);
                }
            }
        }

        return bestDeltaTheta;
    }

    private static double ComputeMaxWorldFloat32Ulp(
        CylinderMappingFrame frame,
        double axialStart,
        double axialEnd,
        double maxAbsDisplacement)
    {
        double maxWorldAxial = Math.Max(
            Math.Abs(axialStart + frame.AxialOriginZ),
            Math.Abs(axialEnd + frame.AxialOriginZ));
        double radialBound = frame.Radius + maxAbsDisplacement;

        double maxAbsX = Math.Abs(frame.CenterX) + radialBound + (maxWorldAxial * Math.Abs(frame.AxisX));
        double maxAbsY = Math.Abs(frame.CenterY) + radialBound + (maxWorldAxial * Math.Abs(frame.AxisY));
        double maxAbsZ = Math.Abs(frame.CenterZ) + radialBound + (maxWorldAxial * Math.Abs(frame.AxisZ));

        static double Ulp(double mag)
        {
            float f = (float)Math.Min(Math.Max(1.0, mag), 1e30);
            return MathF.BitIncrement(f) - f;
        }

        return Math.Max(Ulp(maxAbsX), Math.Max(Ulp(maxAbsY), Ulp(maxAbsZ)));
    }
}

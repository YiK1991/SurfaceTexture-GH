using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Stage 2b for closed capped cylinders: exact union rim verification, single rebuild, station injection and collars.</summary>
internal static class CappedCylinderRimRetreatReconciler
{
    internal static bool TryReconcile(CappedCylinderStageState st, out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        var inputs = st.Inputs; var prepared = st.Prepared; var spatial = st.Spatial; var field = st.Field;
        var observation = st.Observation; var qual = st.Qual; var cylDomain = st.CylDomain;
        var demandOptions = st.DemandOptions; var cylOptions = st.CylOptions;
        var sharedIndex = st.SharedIndex; var motifCache = st.MotifCache;
        double allowanceModelUnits = st.AllowanceModelUnits; double radius = st.Radius;
        double zMin = st.ZMin; double zMax = st.ZMax; double axialSpan = st.AxialSpan;
        double absTol = st.AbsTol; double minCapTexPitchMm = st.MinCapTexPitchMm;
        double rimMergeTolS = st.RimMergeTolS; double botOutSign = st.BotOutSign; double topOutSign = st.TopOutSign;
        int cappedCylinderTotalTriangleBudget = st.CappedCylinderTotalTriangleBudget; int perRimStationBudget = st.PerRimStationBudget;
        bool TrySampleLatDispAtRim(double s, double axialMm, out double disp) { var r = st.SampleLat(s, axialMm); disp = r.Disp; return r.Ok; }
        double zBotInner = st.ZBotInner; double zTopInner = st.ZTopInner;
        double botCapClipRadius = st.BotCapClipRadius; double topCapClipRadius = st.TopCapClipRadius;
        bool needBotCollar = st.NeedBotCollar; bool needTopCollar = st.NeedTopCollar;
        bool needBotCapCollar = st.NeedBotCapCollar; bool needTopCapCollar = st.NeedTopCapCollar;
        List<double> initialBottomSeedS = st.InitialBottomSeedS; List<double> initialTopSeedS = st.InitialTopSeedS;
        var unwrapped = st.Unwrapped; double sMin = st.SMin; double sMax = st.SMax;
        var latCoords = st.LatCoords; var latTris = st.LatTris; var latBottomS = st.LatBottomS; var latTopS = st.LatTopS;
        var bottomCap = st.BottomCap; var topCap = st.TopCap;
        var bottomUnionS = st.BottomUnionS; var topUnionS = st.TopUnionS;
        string? rimBudgetFailure = null; string? capFailure = null;
            // Evaluate exact cap and lateral displacements on every union rim station to confirm both axial and
            // radial collar bounds strictly clear every mitered rim vertex (rebuilding the trimmed interior once
            // if a fine union station overshot the pre-scan).
            var botRimAxialZ = new double[bottomUnionS.Length];
            var topRimAxialZ = new double[topUnionS.Length];
            double exactMaxInwardBotZ = 0.0;
            double exactMaxInwardTopZ = 0.0;
            double exactMaxInwardBotR = 0.0;
            double exactMaxInwardTopR = 0.0;
            double exactBotMinDisp = double.PositiveInfinity;
            double exactBotMaxDisp = double.NegativeInfinity;
            double exactTopMinDisp = double.PositiveInfinity;
            double exactTopMaxDisp = double.NegativeInfinity;
            double exactBotLatMinDisp = double.PositiveInfinity;
            double exactBotLatMaxDisp = double.NegativeInfinity;
            double exactTopLatMinDisp = double.PositiveInfinity;
            double exactTopLatMaxDisp = double.NegativeInfinity;

            bool SampleUnionRimDisplacements()
            {
                exactMaxInwardBotZ = 0.0;
                exactMaxInwardTopZ = 0.0;
                exactMaxInwardBotR = 0.0;
                exactMaxInwardTopR = 0.0;
                exactBotMinDisp = double.PositiveInfinity;
                exactBotMaxDisp = double.NegativeInfinity;
                exactTopMinDisp = double.PositiveInfinity;
                exactTopMaxDisp = double.NegativeInfinity;
                exactBotLatMinDisp = double.PositiveInfinity;
                exactBotLatMaxDisp = double.NegativeInfinity;
                exactTopLatMinDisp = double.PositiveInfinity;
                exactTopLatMaxDisp = double.NegativeInfinity;

                double[] botCapDisps = inputs.Height != 0.0
                    ? CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                        BuildRimPoints(bottomUnionS, zMin), qual.BottomCapDomain.UnitNormal,
                        spatial.Placement, field, inputs.Neutral, inputs.Height)
                    : new double[bottomUnionS.Length];
                double[] topCapDisps = inputs.Height != 0.0
                    ? CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                        BuildRimPoints(topUnionS, zMax), qual.TopCapDomain.UnitNormal,
                        spatial.Placement, field, inputs.Neutral, inputs.Height)
                    : new double[topUnionS.Length];
                for (int i = 0; i < bottomUnionS.Length; i++)
                {
                    // A non-commensurate seam has different lateral displacement at sMax (last station) than at
                    // sMin, so the closing station must be sampled at its own S instead of being folded onto
                    // bottomUnionS[0]; otherwise exactMaxInwardBotR misses the real seam-side inward retreat.
                    double sStation = bottomUnionS[i];
                    double bDisp = botCapDisps[i];
                    if (!double.IsFinite(bDisp) || !TrySampleLatDispAtRim(sStation, zMin, out double bLatDisp))
                    {
                        return false;
                    }

                    exactMaxInwardBotZ = Math.Max(exactMaxInwardBotZ, Math.Max(0.0, -(botOutSign * bDisp)));
                    exactMaxInwardBotR = Math.Max(exactMaxInwardBotR, Math.Max(0.0, -(cylDomain.InwardNormal ? -bLatDisp : bLatDisp)));
                    if (bDisp < exactBotMinDisp) exactBotMinDisp = bDisp;
                    if (bDisp > exactBotMaxDisp) exactBotMaxDisp = bDisp;
                    if (bLatDisp < exactBotLatMinDisp) exactBotLatMinDisp = bLatDisp;
                    if (bLatDisp > exactBotLatMaxDisp) exactBotLatMaxDisp = bLatDisp;
                    botRimAxialZ[i] = zMin - (botOutSign * bDisp);
                }

                for (int i = 0; i < topUnionS.Length; i++)
                {
                    double sStation = topUnionS[i];
                    double tDisp = topCapDisps[i];
                    if (!double.IsFinite(tDisp) || !TrySampleLatDispAtRim(sStation, zMax, out double tLatDisp))
                    {
                        return false;
                    }

                    exactMaxInwardTopZ = Math.Max(exactMaxInwardTopZ, Math.Max(0.0, -(topOutSign * tDisp)));
                    exactMaxInwardTopR = Math.Max(exactMaxInwardTopR, Math.Max(0.0, -(cylDomain.InwardNormal ? -tLatDisp : tLatDisp)));
                    if (tDisp < exactTopMinDisp) exactTopMinDisp = tDisp;
                    if (tDisp > exactTopMaxDisp) exactTopMaxDisp = tDisp;
                    if (tLatDisp < exactTopLatMinDisp) exactTopLatMinDisp = tLatDisp;
                    if (tLatDisp > exactTopLatMaxDisp) exactTopLatMaxDisp = tLatDisp;
                    topRimAxialZ[i] = zMax + (topOutSign * tDisp);
                }

                return true;
            }

            if (!SampleUnionRimDisplacements())
            {
                string detail = "Concave inward rim displacement evaluation failed on bottom/top rim station.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (exactMaxInwardBotZ + exactMaxInwardTopZ >= 0.9 * axialSpan)
            {
                string detail = "Concave inward cap miter exceeds cylinder axial span.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (exactMaxInwardBotR >= 0.9 * radius || exactMaxInwardTopR >= 0.9 * radius)
            {
                string detail = "Concave inward lateral miter exceeds cylinder radius.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            double exactBotSpread = double.IsFinite(exactBotMinDisp) ? exactBotMaxDisp - exactBotMinDisp : 0.0;
            double exactTopSpread = double.IsFinite(exactTopMinDisp) ? exactTopMaxDisp - exactTopMinDisp : 0.0;
            double exactBotLatSpread = double.IsFinite(exactBotLatMinDisp) ? exactBotLatMaxDisp - exactBotLatMinDisp : 0.0;
            double exactTopLatSpread = double.IsFinite(exactTopLatMinDisp) ? exactTopLatMaxDisp - exactTopLatMinDisp : 0.0;
            bool exactNeedBotCollar = inputs.Height != 0.0 && (exactMaxInwardBotZ > 0.0 || exactBotSpread > 1e-6);
            bool exactNeedTopCollar = inputs.Height != 0.0 && (exactMaxInwardTopZ > 0.0 || exactTopSpread > 1e-6);
            bool exactNeedBotCapCollar = inputs.Height != 0.0 && (exactMaxInwardBotR > 0.0 || exactBotLatSpread > 1e-6);
            bool exactNeedTopCapCollar = inputs.Height != 0.0 && (exactMaxInwardTopR > 0.0 || exactTopLatSpread > 1e-6);
            bool botOvershot = exactNeedBotCollar && (!needBotCollar || (zMin + exactMaxInwardBotZ) >= zBotInner - 1e-6);
            bool topOvershot = exactNeedTopCollar && (!needTopCollar || (zMax - exactMaxInwardTopZ) <= zTopInner + 1e-6);
            bool botCapOvershot = exactNeedBotCapCollar && (!needBotCapCollar || (radius - exactMaxInwardBotR) <= botCapClipRadius + 1e-6);
            bool topCapOvershot = exactNeedTopCapCollar && (!needTopCapCollar || (radius - exactMaxInwardTopR) <= topCapClipRadius + 1e-6);
            if (botOvershot || topOvershot || botCapOvershot || topCapOvershot)
            {
                if (botOvershot || topOvershot)
                {
                    double exactRemSpan = Math.Max(0.0, axialSpan - exactMaxInwardBotZ - exactMaxInwardTopZ);
                    double exactMargin = Math.Min(0.02 * exactRemSpan, Math.Max(1e-3, 0.25 * allowanceModelUnits));
                    needBotCollar = exactNeedBotCollar;
                    needTopCollar = exactNeedTopCollar;
                    zBotInner = needBotCollar ? zMin + exactMaxInwardBotZ + exactMargin : zMin;
                    zTopInner = needTopCollar ? zMax - exactMaxInwardTopZ - exactMargin : zMax;
                    try
                    {
                        unwrapped = CylinderDemandMesh.ConstructUnwrapped(
                            cylDomain.Frame,
                            field.ProcessedTexture,
                            inputs.Neutral,
                            inputs.Height,
                            allowanceModelUnits,
                            axialStartMm: zBotInner,
                            axialEndMm: zTopInner,
                            thetaStart: cylDomain.ThetaMin,
                            thetaEnd: cylDomain.ThetaMax,
                            inwardNormal: cylDomain.InwardNormal,
                            options: cylOptions,
                            precomputedIndex: sharedIndex,
                            canonicalMotifCache: motifCache);
                    }
                    catch (ArgumentOutOfRangeException ex)
                    {
                        pilotResult = GeometryItemResult.Failed(
                            prepared.Identity,
                            GeometryPreparationFailure.DisplacementFailed,
                            failureDetail: ex.Message);
                        return true;
                    }

                    latCoords = new List<(double S, double Z)>(unwrapped.UnwrappedCoords2D);
                    latTris = new List<(int A, int B, int C)>(unwrapped.UnwrappedTriangles2D);
                    sMin = unwrapped.SMin;
                    sMax = unwrapped.SMax;
                    latBottomS = CappedCylinderQualifier.CollectLateralRimStations(latCoords, zBotInner, unwrapped.SnapEpsZ);
                    latTopS = CappedCylinderQualifier.CollectLateralRimStations(latCoords, zTopInner, unwrapped.SnapEpsZ);
                }

                if (botCapOvershot)
                {
                    needBotCapCollar = true;
                    double m = Math.Min(0.02 * Math.Max(0.0, radius - exactMaxInwardBotR), Math.Max(1e-3, 0.25 * allowanceModelUnits));
                    botCapClipRadius = radius - exactMaxInwardBotR - m;
                    int committedForBotRebuild = latTris.Count + (topCapOvershot ? 0 : topCap.Tris2D.Count);
                    if (!CappedCylinderSeamAndRimHelpers.TryBuildRimSeedStationsWithinBudget(
                            latBottomS, qual.BottomCorners, sMin, sMax, rimMergeTolS, radius, allowanceModelUnits, minCapTexPitchMm,
                            perRimStationBudget, cappedCylinderTotalTriangleBudget, alreadyCommittedTriangles: committedForBotRebuild,
                            out initialBottomSeedS, out rimBudgetFailure))
                    {
                        string detail = rimBudgetFailure ?? "Bottom end-cap circular rim pre-expansion budget gate failed on collar rebuild.";
                        observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                        pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.DisplacementFailed, failureDetail: detail);
                        return true;
                    }

                    if (!CylinderEndCapClipper.TryBuildClipAndUpliftCap(
                            cylDomain.Frame, zMin, botCapClipRadius, qual.BottomCapDomain, qual.BottomCapMapping,
                            spatial.Placement, field, inputs.Neutral, inputs.Height, allowanceModelUnits, absTol,
                            rimMergeTolS, demandOptions, unwrapped.ResolvedThetaStart, sMin, sMax, initialBottomSeedS,
                            Math.Max(0, cappedCylinderTotalTriangleBudget - committedForBotRebuild),
                            out bottomCap, out capFailure, precomputedIndex: sharedIndex, canonicalMotifCache: motifCache))
                    {
                        string detail = capFailure ?? "Bottom end-cap rebuild after radial collar update failed.";
                        observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                        pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: detail);
                        return true;
                    }
                }

                if (topCapOvershot)
                {
                    needTopCapCollar = true;
                    double m = Math.Min(0.02 * Math.Max(0.0, radius - exactMaxInwardTopR), Math.Max(1e-3, 0.25 * allowanceModelUnits));
                    topCapClipRadius = radius - exactMaxInwardTopR - m;
                    if (!CappedCylinderSeamAndRimHelpers.TryBuildRimSeedStationsWithinBudget(
                            latTopS, qual.TopCorners, sMin, sMax, rimMergeTolS, radius, allowanceModelUnits, minCapTexPitchMm,
                            perRimStationBudget, cappedCylinderTotalTriangleBudget,
                            alreadyCommittedTriangles: latTris.Count + bottomCap.Tris2D.Count,
                            out initialTopSeedS, out rimBudgetFailure))
                    {
                        string detail = rimBudgetFailure ?? "Top end-cap circular rim pre-expansion budget gate failed on collar rebuild.";
                        observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                        pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.DisplacementFailed, failureDetail: detail);
                        return true;
                    }

                    if (!CylinderEndCapClipper.TryBuildClipAndUpliftCap(
                            cylDomain.Frame, zMax, topCapClipRadius, qual.TopCapDomain, qual.TopCapMapping,
                            spatial.Placement, field, inputs.Neutral, inputs.Height, allowanceModelUnits, absTol,
                            rimMergeTolS, demandOptions, unwrapped.ResolvedThetaStart, sMin, sMax, initialTopSeedS,
                            Math.Max(0, cappedCylinderTotalTriangleBudget - latTris.Count - bottomCap.Tris2D.Count),
                            out topCap, out capFailure, precomputedIndex: sharedIndex, canonicalMotifCache: motifCache))
                    {
                        string detail = capFailure ?? "Top end-cap rebuild after radial collar update failed.";
                        observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                        pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: detail);
                        return true;
                    }
                }

                if (!CylinderRimCollarBuilder.TryFormSortedRimUnion(latBottomS, qual.BottomCorners, bottomCap, cylDomain.Frame, unwrapped.ResolvedThetaStart, sMin, sMax, rimMergeTolS, out bottomUnionS) ||
                    !CylinderRimCollarBuilder.TryFormSortedRimUnion(latTopS, qual.TopCorners, topCap, cylDomain.Frame, unwrapped.ResolvedThetaStart, sMin, sMax, rimMergeTolS, out topUnionS))
                {
                    string detail = "Capped cylinder shared rim station union failed after collar update.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.InvalidWorkingMesh,
                        failureDetail: detail);
                    return true;
                }

                botRimAxialZ = new double[bottomUnionS.Length];
                topRimAxialZ = new double[topUnionS.Length];
                if (!SampleUnionRimDisplacements())
                {
                    string detail = "Concave inward rim displacement evaluation failed on updated rim union.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: detail);
                    return true;
                }

                if (exactMaxInwardBotZ + exactMaxInwardTopZ >= 0.9 * axialSpan)
                {
                    string detail = "Concave inward cap miter exceeds cylinder axial span.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: detail);
                    return true;
                }

                if (exactMaxInwardBotR >= 0.9 * radius || exactMaxInwardTopR >= 0.9 * radius)
                {
                    string detail = "Concave inward lateral miter exceeds cylinder radius.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: detail);
                    return true;
                }

                bool updatedCollarBreached =
                    (!needBotCollar && exactMaxInwardBotZ > 0.0) ||
                    (!needTopCollar && exactMaxInwardTopZ > 0.0) ||
                    (!needBotCapCollar && exactMaxInwardBotR > 0.0) ||
                    (!needTopCapCollar && exactMaxInwardTopR > 0.0) ||
                    (needBotCollar && (zMin + exactMaxInwardBotZ) >= zBotInner - 1e-9) ||
                    (needTopCollar && (zMax - exactMaxInwardTopZ) <= zTopInner + 1e-9) ||
                    (needBotCapCollar && (radius - exactMaxInwardBotR) <= botCapClipRadius + 1e-9) ||
                    (needTopCapCollar && (radius - exactMaxInwardTopR) <= topCapClipRadius + 1e-9);
                if (updatedCollarBreached)
                {
                    string detail = "Concave inward rim displacement exceeded collar clearance after rim union update.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: detail);
                    return true;
                }
            }

            if (!CylinderRimStationInjector.TryInjectRimStations2D(
                    sMin, sMax, zBotInner, zTopInner,
                    rimMergeTolS * 2.0, unwrapped.SnapEpsZ,
                    bottomUnionS, topUnionS,
                    latCoords, latTris) ||
                !CylinderRimCollarBuilder.TryPropagateMissingRimStationsToCap(
                    cylDomain.Frame, zMin, botCapClipRadius, unwrapped.ResolvedThetaStart, sMin, sMax,
                    qual.BottomCapDomain, qual.BottomCapMapping, bottomUnionS, rimMergeTolS, bottomCap) ||
                !CylinderRimCollarBuilder.TryPropagateMissingRimStationsToCap(
                    cylDomain.Frame, zMax, topCapClipRadius, unwrapped.ResolvedThetaStart, sMin, sMax,
                    qual.TopCapDomain, qual.TopCapMapping, topUnionS, rimMergeTolS, topCap))
            {
                string detail = "Capped cylinder rim station synchronization between lateral face and planar end caps failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            // Attach radial-edge (dtheta = 0) collar strips on end caps whenever the lateral rim retreats inward
            // or varies radially, avoiding post-meshing radial shrink of mixed rim-interior cap triangles.
            double capTexPitch = Math.Min(
                field.ProcessedTexture.Width > 0 ? Math.Abs(cylDomain.Frame.SizeU) / field.ProcessedTexture.Width : 1.0,
                field.ProcessedTexture.Height > 0 ? Math.Abs(cylDomain.Frame.SizeV) / field.ProcessedTexture.Height : 1.0);
            int botCapRings = needBotCapCollar && sharedIndex is not null && exactMaxInwardBotR > 1e-6
                ? Math.Clamp((int)Math.Ceiling((radius - botCapClipRadius) / Math.Max(0.20, 0.5 * capTexPitch)), 1, 8)
                : 1;
            int topCapRings = needTopCapCollar && sharedIndex is not null && exactMaxInwardTopR > 1e-6
                ? Math.Clamp((int)Math.Ceiling((radius - topCapClipRadius) / Math.Max(0.20, 0.5 * capTexPitch)), 1, 8)
                : 1;

            int RemainingBudgetForCollar() =>
                Math.Max(0, cappedCylinderTotalTriangleBudget - (latTris.Count + bottomCap.Tris2D.Count + topCap.Tris2D.Count));

            // At a split seam the two sides retreat differently, so the collar samples both and keeps the larger
            // inward retreat; taking one side blindly flips the cap ring when rRight < rLeft.
            bool TrySampleCollarLatDisp(double s, double axialMm, out double disp)
            {
                disp = 0.0;
                if (!TrySampleLatDispAtRim(s, axialMm, out double primary))
                {
                    return false;
                }

                disp = primary;
                double partnerS;
                if (Math.Abs(s - unwrapped.SMin) <= rimMergeTolS)
                {
                    partnerS = unwrapped.SMax;
                }
                else if (Math.Abs(s - unwrapped.SMax) <= rimMergeTolS)
                {
                    partnerS = unwrapped.SMin;
                }
                else
                {
                    return true;
                }

                // A swallowed failure here would silently keep one side and flip the collar on a MidGray seam.
                if (!TrySampleLatDispAtRim(partnerS, axialMm, out double partner))
                {
                    return false;
                }

                double primaryInward = cylDomain.InwardNormal ? disp : -disp;
                double partnerInward = cylDomain.InwardNormal ? partner : -partner;
                if (partnerInward > primaryInward)
                {
                    disp = partner;
                }

                return true;
            }

            if ((needBotCapCollar && !CylinderRimCollarBuilder.TryAttachRadialEdgeCapCollar(
                    cylDomain.Frame, zMin, botCapClipRadius, qual.BottomCapDomain, qual.BottomCapMapping,
                    cylDomain.InwardNormal, TrySampleCollarLatDisp, botCapRings, bottomCap, RemainingBudgetForCollar())) ||
                (needTopCapCollar && !CylinderRimCollarBuilder.TryAttachRadialEdgeCapCollar(
                    cylDomain.Frame, zMax, topCapClipRadius, qual.TopCapDomain, qual.TopCapMapping,
                    cylDomain.InwardNormal, TrySampleCollarLatDisp, topCapRings, topCap, RemainingBudgetForCollar())))
            {
                string detail = "Capped cylinder radial-edge end-cap collar attachment failed or exceeded whole-item triangle budget.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            // Attach vertical-edge (ds = 0) multi-ring collar strips connecting rim stations (zMin / zMax) to
            // matching same-azimuth interior boundary stations (zBotInner / zTopInner). Because every collar edge
            // between rings has ds = 0, the sloped-rim term (z_rim_{i+1} - z_rim_i)*(s2 - s1) vanishes identically
            // and every rim-adjacent triangle stays strictly positive-determinant in 3D for any non-uniform rim slope.
            double texPitchZ = field.ProcessedTexture.Height > 0
                ? Math.Abs(cylDomain.Frame.SizeV) / field.ProcessedTexture.Height
                : 1.0;
            int botRings = needBotCollar && sharedIndex is not null && exactMaxInwardBotZ > 1e-6
                ? Math.Clamp((int)Math.Ceiling((zBotInner - zMin) / Math.Max(0.15, 0.5 * texPitchZ)), 1, 16)
                : 1;
            int topRings = needTopCollar && sharedIndex is not null && exactMaxInwardTopZ > 1e-6
                ? Math.Clamp((int)Math.Ceiling((zMax - zTopInner) / Math.Max(0.15, 0.5 * texPitchZ)), 1, 16)
                : 1;

            if ((needBotCollar && !CylinderRimCollarBuilder.TryAttachVerticalEdgeRimCollar(
                    isBottom: true,
                    zRimPlane: zMin,
                    zInnerPlane: zBotInner,
                    rimStationsS: bottomUnionS,
                    rimMiteredZs: botRimAxialZ,
                    ringCount: botRings,
                    sMin: sMin,
                    sMax: sMax,
                    sTol: rimMergeTolS * 4.0,
                    zTol: Math.Max(1e-9, unwrapped.SnapEpsZ),
                    latCoords: latCoords,
                    latTris: latTris,
                    maxAdditionalTriangles: RemainingBudgetForCollar())) ||
                (needTopCollar && !CylinderRimCollarBuilder.TryAttachVerticalEdgeRimCollar(
                    isBottom: false,
                    zRimPlane: zMax,
                    zInnerPlane: zTopInner,
                    rimStationsS: topUnionS,
                    rimMiteredZs: topRimAxialZ,
                    ringCount: topRings,
                    sMin: sMin,
                    sMax: sMax,
                    sTol: rimMergeTolS * 4.0,
                    zTol: Math.Max(1e-9, unwrapped.SnapEpsZ),
                    latCoords: latCoords,
                    latTris: latTris,
                    maxAdditionalTriangles: RemainingBudgetForCollar())))
            {
                string detail = "Capped cylinder vertical-edge rim collar attachment failed or exceeded whole-item triangle budget.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }
        st.Unwrapped = unwrapped; st.LatCoords = latCoords; st.LatTris = latTris;
        st.BottomCap = bottomCap; st.TopCap = topCap;
        st.BottomUnionS = bottomUnionS; st.TopUnionS = topUnionS;
        st.BotRimAxialZ = botRimAxialZ; st.TopRimAxialZ = topRimAxialZ;
        return false;

        Point3d[] BuildRimPoints(double[] stations, double axialMm)
        {
            var pts = new Point3d[stations.Length];
            for (int i = 0; i < stations.Length; i++)
                pts[i] = CappedCylinderQualifier.EvaluateCircleWorldPoint(cylDomain.Frame, stations[i] / radius, axialMm);
            return pts;
        }

    }
}

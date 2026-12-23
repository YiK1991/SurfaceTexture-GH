using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class CappedCylinderStageState
{
    internal DisplaceWholeComputeInputs Inputs = null!;
    internal PreparedGeometryItem Prepared = null!;
    internal AutoSpatialMappingDefinition Spatial = null!;
    internal SpatialProjectionField Field = null!;
    internal WholeComputeObservationBuilder? Observation;
    internal CappedCylinderQualifier.CappedCylinderQualification Qual;
    internal CylinderDemandWholePilot.CylinderSourceDomain CylDomain = null!;
    internal DemandConstructionOptions DemandOptions;
    internal CylinderDemandOptions CylOptions;
    internal DemandFieldIndex? SharedIndex;
    internal CanonicalPeriodicMotifCache MotifCache = null!;
    internal double AllowanceModelUnits;
    internal double Radius;
    internal double ZMin;
    internal double ZMax;
    internal double AxialSpan;
    internal double AbsTol;
    internal double MinCapTexPitchMm;
    internal double RimMergeTolS;
    internal double BotOutSign;
    internal double TopOutSign;
    internal int CappedCylinderTotalTriangleBudget;
    internal int PerRimStationBudget;
    internal Func<double, double, Vector3d, (bool Ok, double Disp)> SampleCap = null!;
    internal Func<double, double, (bool Ok, double Disp)> SampleLat = null!;

    // Stage 2a outputs consumed by Stage 2b / Stage 3
    internal double ZBotInner;
    internal double ZTopInner;
    internal double BotCapClipRadius;
    internal double TopCapClipRadius;
    internal bool NeedBotCollar;
    internal bool NeedTopCollar;
    internal bool NeedBotCapCollar;
    internal bool NeedTopCapCollar;
    internal List<double> InitialBottomSeedS = null!;
    internal List<double> InitialTopSeedS = null!;
    internal CylinderUnwrappedMeshResult Unwrapped = null!;
    internal double SMin;
    internal double SMax;
    internal List<(double S, double Z)> LatCoords = null!;
    internal List<(int A, int B, int C)> LatTris = null!;
    internal List<double> LatBottomS = null!;
    internal List<double> LatTopS = null!;
    internal CappedCylinderQualifier.CapMeshingData BottomCap = null!;
    internal CappedCylinderQualifier.CapMeshingData TopCap = null!;
    internal double[] BottomUnionS = null!;
    internal double[] TopUnionS = null!;
    internal double[] BotRimAxialZ = null!;
    internal double[] TopRimAxialZ = null!;
    internal double[] BotRimRadialR = null!;
    internal double[] TopRimRadialR = null!;
}

/// <summary>Stage 2a for closed capped cylinders: pre-scan retreats, trimmed lateral build, end-cap clipping and rim union.</summary>
internal static class CappedCylinderDomainAndCapBuilder
{
    internal static bool TryBuild(CappedCylinderStageState st, out GeometryItemResult? pilotResult)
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
            // Pre-estimate concave inward axial/radial retreats and rim displacement variations BEFORE constructing
            // the lateral and cap interior meshes so interior vertices are adaptively built directly on the
            // concave-trimmed domains ([zBotInner, zTopInner] and r <= capClipRadius) with zero post-meshing drift.
            double preMaxInwardBotZ = 0.0;
            double preMaxInwardTopZ = 0.0;
            double preMaxInwardBotR = 0.0;
            double preMaxInwardTopR = 0.0;
            double preBotMinDisp = double.PositiveInfinity;
            double preBotMaxDisp = double.NegativeInfinity;
            double preTopMinDisp = double.PositiveInfinity;
            double preTopMaxDisp = double.NegativeInfinity;
            double preBotLatMinDisp = double.PositiveInfinity;
            double preBotLatMaxDisp = double.NegativeInfinity;
            double preTopLatMinDisp = double.PositiveInfinity;
            double preTopLatMaxDisp = double.NegativeInfinity;
            if (inputs.Height != 0.0)
            {
                double texPitchU = field.ProcessedTexture.Width > 0
                    ? Math.Abs(cylDomain.Frame.SizeU) / field.ProcessedTexture.Width
                    : 1.0;
                int preSampleCount = Math.Clamp(
                    (int)Math.Ceiling((2.0 * Math.PI * radius) / Math.Max(0.25, texPitchU)) * 2,
                    128,
                    1024);
                double thetaSpan = cylDomain.ThetaMax - cylDomain.ThetaMin;
                double neutralShift = inputs.Neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
                var botCapPts = new Point3d[preSampleCount];
                var topCapPts = new Point3d[preSampleCount];
                for (int i = 0; i < preSampleCount; i++)
                {
                    double theta = cylDomain.ThetaMin + ((i / (double)preSampleCount) * thetaSpan);
                    botCapPts[i] = CappedCylinderQualifier.EvaluateCircleWorldPoint(cylDomain.Frame, theta, zMin);
                    topCapPts[i] = CappedCylinderQualifier.EvaluateCircleWorldPoint(cylDomain.Frame, theta, zMax);
                }

                double[] botCapDisps = CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                    botCapPts, qual.BottomCapDomain.UnitNormal, spatial.Placement, field, inputs.Neutral, inputs.Height);
                double[] topCapDisps = CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                    topCapPts, qual.TopCapDomain.UnitNormal, spatial.Placement, field, inputs.Neutral, inputs.Height);
                for (int i = 0; i < preSampleCount; i++)
                {
                    double theta = cylDomain.ThetaMin + ((i / (double)preSampleCount) * thetaSpan);
                    double thetaNext = cylDomain.ThetaMin + (((i + 1) / (double)preSampleCount) * thetaSpan);
                    double sSample = radius * theta;
                    double bDisp = botCapDisps[i];
                    double tDisp = topCapDisps[i];
                    if (!double.IsFinite(bDisp) || !double.IsFinite(tDisp) ||
                        !TrySampleLatDispAtRim(sSample, zMin, out double bLatDisp) ||
                        !TrySampleLatDispAtRim(sSample, zMax, out double tLatDisp))
                    {
                        string detail = "Concave inward rim displacement evaluation failed on bottom/top rim pre-scan.";
                        observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                        pilotResult = GeometryItemResult.Failed(
                            prepared.Identity,
                            GeometryPreparationFailure.DisplacementFailed,
                            failureDetail: detail);
                        return true;
                    }

                    preMaxInwardBotZ = Math.Max(preMaxInwardBotZ, Math.Max(0.0, -(botOutSign * bDisp)));
                    preMaxInwardTopZ = Math.Max(preMaxInwardTopZ, Math.Max(0.0, -(topOutSign * tDisp)));
                    preMaxInwardBotR = Math.Max(preMaxInwardBotR, Math.Max(0.0, -(cylDomain.InwardNormal ? -bLatDisp : bLatDisp)));
                    preMaxInwardTopR = Math.Max(preMaxInwardTopR, Math.Max(0.0, -(cylDomain.InwardNormal ? -tLatDisp : tLatDisp)));
                    if (bDisp < preBotMinDisp) preBotMinDisp = bDisp;
                    if (bDisp > preBotMaxDisp) preBotMaxDisp = bDisp;
                    if (tDisp < preTopMinDisp) preTopMinDisp = tDisp;
                    if (tDisp > preTopMaxDisp) preTopMaxDisp = tDisp;
                    if (bLatDisp < preBotLatMinDisp) preBotLatMinDisp = bLatDisp;
                    if (bLatDisp > preBotLatMaxDisp) preBotLatMaxDisp = bLatDisp;
                    if (tLatDisp < preTopLatMinDisp) preTopLatMinDisp = tLatDisp;
                    if (tLatDisp > preTopLatMaxDisp) preTopLatMaxDisp = tLatDisp;

                    // Full-arc exact UV range bound on [theta, thetaNext] so narrow inward lateral pits between
                    // discrete pre-scan stations cannot breach the radial end-cap collar clearance.
                    if (cylDomain.Frame.TryProjectThetaAxial(theta, zMin, out CylinderUnrolledCoordinates bUv0) &&
                        cylDomain.Frame.TryProjectThetaAxial(thetaNext, zMin, out CylinderUnrolledCoordinates bUv1))
                    {
                        field.ProcessedTexture.SampleRepeatRangeExact(
                            Math.Min(bUv0.U, bUv1.U), Math.Max(bUv0.U, bUv1.U),
                            Math.Min(bUv0.V, bUv1.V), Math.Max(bUv0.V, bUv1.V),
                            out double sLo, out double sHi, out _);
                        double dLo = inputs.Height * (sLo - neutralShift), dHi = inputs.Height * (sHi - neutralShift);
                        double arcMin = Math.Min(dLo, dHi), arcMax = Math.Max(dLo, dHi);
                        preMaxInwardBotR = Math.Max(preMaxInwardBotR, Math.Max(0.0, -(cylDomain.InwardNormal ? -arcMax : arcMin)));
                        if (arcMin < preBotLatMinDisp) preBotLatMinDisp = arcMin;
                        if (arcMax > preBotLatMaxDisp) preBotLatMaxDisp = arcMax;
                    }
                    if (cylDomain.Frame.TryProjectThetaAxial(theta, zMax, out CylinderUnrolledCoordinates tUv0) &&
                        cylDomain.Frame.TryProjectThetaAxial(thetaNext, zMax, out CylinderUnrolledCoordinates tUv1))
                    {
                        field.ProcessedTexture.SampleRepeatRangeExact(
                            Math.Min(tUv0.U, tUv1.U), Math.Max(tUv0.U, tUv1.U),
                            Math.Min(tUv0.V, tUv1.V), Math.Max(tUv0.V, tUv1.V),
                            out double sLo, out double sHi, out _);
                        double dLo = inputs.Height * (sLo - neutralShift), dHi = inputs.Height * (sHi - neutralShift);
                        double arcMin = Math.Min(dLo, dHi), arcMax = Math.Max(dLo, dHi);
                        preMaxInwardTopR = Math.Max(preMaxInwardTopR, Math.Max(0.0, -(cylDomain.InwardNormal ? -arcMax : arcMin)));
                        if (arcMin < preTopLatMinDisp) preTopLatMinDisp = arcMin;
                        if (arcMax > preTopLatMaxDisp) preTopLatMaxDisp = arcMax;
                    }
                }
            }

            if (preMaxInwardBotZ + preMaxInwardTopZ >= 0.9 * axialSpan)
            {
                string detail = "Concave inward cap miter exceeds cylinder axial span.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (preMaxInwardBotR >= 0.9 * radius || preMaxInwardTopR >= 0.9 * radius)
            {
                string detail = "Concave inward lateral miter exceeds cylinder radius.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            double preBotSpread = double.IsFinite(preBotMinDisp) ? preBotMaxDisp - preBotMinDisp : 0.0;
            double preTopSpread = double.IsFinite(preTopMinDisp) ? preTopMaxDisp - preTopMinDisp : 0.0;
            double preBotLatSpread = double.IsFinite(preBotLatMinDisp) ? preBotLatMaxDisp - preBotLatMinDisp : 0.0;
            double preTopLatSpread = double.IsFinite(preTopLatMinDisp) ? preTopLatMaxDisp - preTopLatMinDisp : 0.0;
            bool needBotCollar = inputs.Height != 0.0 && (preMaxInwardBotZ > 0.0 || preBotSpread > 1e-6);
            bool needTopCollar = inputs.Height != 0.0 && (preMaxInwardTopZ > 0.0 || preTopSpread > 1e-6);
            bool needBotCapCollar = inputs.Height != 0.0 && (preMaxInwardBotR > 0.0 || preBotLatSpread > 1e-6);
            bool needTopCapCollar = inputs.Height != 0.0 && (preMaxInwardTopR > 0.0 || preTopLatSpread > 1e-6);
            double preRemainingSpan = Math.Max(0.0, axialSpan - preMaxInwardBotZ - preMaxInwardTopZ);
            double collarMargin = Math.Min(0.02 * preRemainingSpan, Math.Max(1e-3, 0.25 * allowanceModelUnits));
            double zBotInner = needBotCollar ? zMin + preMaxInwardBotZ + collarMargin : zMin;
            double zTopInner = needTopCollar ? zMax - preMaxInwardTopZ - collarMargin : zMax;
            double botCapMargin = Math.Min(0.02 * Math.Max(0.0, radius - preMaxInwardBotR), Math.Max(1e-3, 0.25 * allowanceModelUnits));
            double topCapMargin = Math.Min(0.02 * Math.Max(0.0, radius - preMaxInwardTopR), Math.Max(1e-3, 0.25 * allowanceModelUnits));
            double botCapClipRadius = needBotCapCollar ? radius - preMaxInwardBotR - botCapMargin : radius;
            double topCapClipRadius = needTopCapCollar ? radius - preMaxInwardTopR - topCapMargin : radius;

            CylinderUnwrappedMeshResult unwrapped;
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

            var latCoords = new List<(double S, double Z)>(unwrapped.UnwrappedCoords2D);
            var latTris = new List<(int A, int B, int C)>(unwrapped.UnwrappedTriangles2D);
            double sMin = unwrapped.SMin;
            double sMax = unwrapped.SMax;

            List<double> latBottomS = CappedCylinderQualifier.CollectLateralRimStations(latCoords, zBotInner, unwrapped.SnapEpsZ);
            List<double> latTopS = CappedCylinderQualifier.CollectLateralRimStations(latCoords, zTopInner, unwrapped.SnapEpsZ);
            if (!CappedCylinderSeamAndRimHelpers.TryBuildRimSeedStationsWithinBudget(
                    latBottomS, qual.BottomCorners, sMin, sMax, rimMergeTolS, radius, allowanceModelUnits, minCapTexPitchMm,
                    perRimStationBudget, cappedCylinderTotalTriangleBudget, alreadyCommittedTriangles: latTris.Count,
                    out List<double> initialBottomSeedS, out string? rimBudgetFailure))
            {
                string detail = rimBudgetFailure ?? "Bottom circular rim pre-expansion budget gate failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (!CylinderEndCapClipper.TryBuildClipAndUpliftCap(
                    cylDomain.Frame,
                    zMin,
                    botCapClipRadius,
                    qual.BottomCapDomain,
                    qual.BottomCapMapping,
                    spatial.Placement,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    allowanceModelUnits,
                    absTol,
                    rimMergeTolS,
                    demandOptions,
                    unwrapped.ResolvedThetaStart,
                    sMin,
                    sMax,
                    initialBottomSeedS,
                    Math.Max(0, cappedCylinderTotalTriangleBudget - latTris.Count),
                    out CappedCylinderQualifier.CapMeshingData bottomCap,
                    out string? capFailure,
                    precomputedIndex: sharedIndex,
                    canonicalMotifCache: motifCache))
            {
                string detail = capFailure ?? "Capped cylinder bottom planar end-cap construction or chord-to-arc uplift failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            if (!CappedCylinderSeamAndRimHelpers.TryBuildRimSeedStationsWithinBudget(
                    latTopS, qual.TopCorners, sMin, sMax, rimMergeTolS, radius, allowanceModelUnits, minCapTexPitchMm,
                    perRimStationBudget, cappedCylinderTotalTriangleBudget,
                    alreadyCommittedTriangles: latTris.Count + bottomCap.Tris2D.Count,
                    out List<double> initialTopSeedS, out rimBudgetFailure))
            {
                string detail = rimBudgetFailure ?? "Top circular rim pre-expansion budget gate failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (!CylinderEndCapClipper.TryBuildClipAndUpliftCap(
                    cylDomain.Frame,
                    zMax,
                    topCapClipRadius,
                    qual.TopCapDomain,
                    qual.TopCapMapping,
                    spatial.Placement,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    allowanceModelUnits,
                    absTol,
                    rimMergeTolS,
                    demandOptions,
                    unwrapped.ResolvedThetaStart,
                    sMin,
                    sMax,
                    initialTopSeedS,
                    Math.Max(0, cappedCylinderTotalTriangleBudget - latTris.Count - bottomCap.Tris2D.Count),
                    out CappedCylinderQualifier.CapMeshingData topCap,
                    out capFailure,
                    precomputedIndex: sharedIndex,
                    canonicalMotifCache: motifCache))
            {
                string detail = capFailure ?? "Capped cylinder top planar end-cap construction or chord-to-arc uplift failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            if (!CylinderRimCollarBuilder.TryFormSortedRimUnion(latBottomS, qual.BottomCorners, bottomCap, cylDomain.Frame, unwrapped.ResolvedThetaStart, sMin, sMax, rimMergeTolS, out double[] bottomUnionS) ||
                !CylinderRimCollarBuilder.TryFormSortedRimUnion(latTopS, qual.TopCorners, topCap, cylDomain.Frame, unwrapped.ResolvedThetaStart, sMin, sMax, rimMergeTolS, out double[] topUnionS))
            {
                string detail = "Capped cylinder shared rim station union failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }
        st.ZBotInner = zBotInner; st.ZTopInner = zTopInner;
        st.BotCapClipRadius = botCapClipRadius; st.TopCapClipRadius = topCapClipRadius;
        st.NeedBotCollar = needBotCollar; st.NeedTopCollar = needTopCollar;
        st.NeedBotCapCollar = needBotCapCollar; st.NeedTopCapCollar = needTopCapCollar;
        st.InitialBottomSeedS = initialBottomSeedS; st.InitialTopSeedS = initialTopSeedS;
        st.Unwrapped = unwrapped; st.SMin = sMin; st.SMax = sMax;
        st.LatCoords = latCoords; st.LatTris = latTris; st.LatBottomS = latBottomS; st.LatTopS = latTopS;
        st.BottomCap = bottomCap; st.TopCap = topCap;
        st.BottomUnionS = bottomUnionS; st.TopUnionS = topUnionS;
        return false;
    }
}

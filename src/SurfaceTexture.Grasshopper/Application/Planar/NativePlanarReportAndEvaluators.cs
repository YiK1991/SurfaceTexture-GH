using System;
using System.Collections.Generic;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Reporting, bypass observation and facet/edge-midpoint evaluators for native planar demand pilots.</summary>
internal static class NativePlanarReportAndEvaluators
{
    internal static void PopulateSinglePlanarReport(
        DisplaceFinalMeshErrorReport finalError, ReconciledDemandResult reconciled, in FrozenPlanarDomain domain,
        DisplaceWholeComputeInputs inputs, DemandMeshResult demand, double allowanceModelUnits, double chordTol,
        bool isExplicitAllowance, double? manualRequestedEdge, in SharedCreaseEdgeRefinementStats manualStats,
        Mesh transferMesh, string modelUnits, string shapeLabel, double constructMs, double scopeMs)
    {
        double? actualMaxEdge = manualRequestedEdge.HasValue &&
            DisplaceQuality.TryGetMaximumSurfaceEdge(transferMesh, out double measuredEdge)
            ? measuredEdge
            : null;
        finalError.RefinementElapsedMilliseconds = constructMs;
        finalError.RefinementPassCount = 1;
        finalError.SpatialSolveElapsedMilliseconds = scopeMs;
        finalError.AutoTargetEdgeDecision = DescribeDecision(
            reconciled, in domain, inputs.ResolvedEngineeringAllowanceMm, allowanceModelUnits,
            transferMesh.Vertices.Count, transferMesh.Faces.Count, modelUnits, inputs.Texture?.ContentIdentity,
            inputs.Height, isExplicitAllowance, manualRequestedEdge, actualMaxEdge, in manualStats);

        if (demand.Metrics.UncertifiedRegionCount > 0)
        {
            finalError.RefinementLimitation = FormattableString.Invariant(
                $"Native exact-coplanar {shapeLabel} G2 demand left {demand.Metrics.UncertifiedRegionCount} uncertified region(s) (max unresolved demand {demand.Metrics.MaxUnresolvedDemandMm:R} {modelUnits}, threshold {allowanceModelUnits:R} {modelUnits}). The current-resolution Mesh remains the published Result.");
        }

        if (manualRequestedEdge is double reqLimit)
        {
            bool exceeded = actualMaxEdge is not double actual ||
                            !double.IsFinite(actual) ||
                            actual - reqLimit > chordTol;
            if (manualStats.BudgetLimited && exceeded)
            {
                string actualText = actualMaxEdge is double a && double.IsFinite(a)
                    ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                    : "unavailable";
                string budgetNote = FormattableString.Invariant(
                    $"Native exact-coplanar {shapeLabel} Manual Target Edge reached triangle limit before all overlong edges resolved (requested {reqLimit:R} {modelUnits}; achieved final max edge {actualText}; splits={manualStats.SplitCount}). The safe current Mesh remains published.");
                finalError.RefinementLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(finalError.RefinementLimitation, budgetNote);
            }

            if (DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                    reqLimit, actualMaxEdge, chordTol, modelUnits) is { } reqLimitation)
            {
                finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                    ? reqLimitation
                    : finalError.RefinementLimitation + " " + reqLimitation;
            }
        }
    }

    internal static void PopulateMultiPlanarReport(
        DisplaceFinalMeshErrorReport finalError, DisplaceWholeComputeInputs inputs, PreparedGeometryItem prepared,
        int patchCount, string closureLabel, string? firstFamilyText, int totalUncertified, double maxUnresolvedMm,
        WholeItemTriangleBudget budget, double allowanceModelUnits, double chordTol, bool isExplicitAllowance,
        double? manualRequestedEdge, in SharedCreaseEdgeRefinementStats manualStats,
        Mesh transferMesh, string modelUnits, double constructMs, double scopeMs)
    {
            double? actualMaxEdge = manualRequestedEdge.HasValue &&
                DisplaceQuality.TryGetMaximumSurfaceEdge(transferMesh, out double measuredEdge)
                ? measuredEdge
                : null;
            finalError.RefinementElapsedMilliseconds = constructMs;
            finalError.RefinementPassCount = 1;
            finalError.SpatialSolveElapsedMilliseconds = scopeMs;
            string allowanceMode = isExplicitAllowance ? "explicit" : "auto";
            string identityText = string.IsNullOrWhiteSpace(inputs.Texture?.ContentIdentity) ? "unidentified" : inputs.Texture!.ContentIdentity!;
            string familyText = firstFamilyText ?? "Structured";
            if (manualRequestedEdge is double manualReq)
            {
                string actualText = actualMaxEdge is double a && double.IsFinite(a)
                    ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                    : "unavailable";
                finalError.AutoTargetEdgeDecision = FormattableString.Invariant(
                    $"Manual Target Edge {manualReq:R} {modelUnits} routed qualified exact-coplanar multi-patch Native Mesh ({patchCount} patches, {closureLabel}, sourceTris={prepared.Mesh.Faces.Count}) through {familyText} G2 demand and post-miter edge refinement (achieved final max edge {actualText}, splits={manualStats.SplitCount}, budgetLimited={manualStats.BudgetLimited}, {allowanceMode} allowance={inputs.ResolvedEngineeringAllowanceMm:R} mm -> {allowanceModelUnits:R} {modelUnits}, height={inputs.Height:R} {modelUnits}, texture={identityText}, vertices={transferMesh.Vertices.Count}, faces={transferMesh.Faces.Count}).");
            }
            else
            {
                finalError.AutoTargetEdgeDecision = FormattableString.Invariant(
                    $"Auto Target Edge routed qualified exact-coplanar multi-patch Native Mesh ({patchCount} patches, {closureLabel}, sourceTris={prepared.Mesh.Faces.Count}) through {familyText} G2 demand ({allowanceMode} allowance={inputs.ResolvedEngineeringAllowanceMm:R} mm -> {allowanceModelUnits:R} {modelUnits}, height={inputs.Height:R} {modelUnits}, texture={identityText}, vertices={transferMesh.Vertices.Count}, faces={transferMesh.Faces.Count}).");
            }

            if (totalUncertified > 0)
            {
                finalError.RefinementLimitation = FormattableString.Invariant(
                    $"Native multi-patch exact-planar G2 demand left {totalUncertified} uncertified region(s) (max unresolved demand {maxUnresolvedMm:R} {modelUnits}, threshold {allowanceModelUnits:R} {modelUnits}). The current-resolution Mesh remains the published Result.");
            }

            if (budget.WasBudgetLimited)
            {
                finalError.RefinementLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(finalError.RefinementLimitation);
            }

            if (manualRequestedEdge is double reqLimit)
            {
                bool exceeded = actualMaxEdge is not double actual || !double.IsFinite(actual) || actual - reqLimit > chordTol;
                if (manualStats.BudgetLimited && exceeded)
                {
                    string actualText = actualMaxEdge is double a && double.IsFinite(a)
                        ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                        : "unavailable";
                    string budgetNote = FormattableString.Invariant(
                        $"Native multi-patch Manual Target Edge reached triangle limit before all overlong edges resolved (requested {reqLimit:R} {modelUnits}; achieved final max edge {actualText}; splits={manualStats.SplitCount}). The safe current Mesh remains published.");
                    finalError.RefinementLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(finalError.RefinementLimitation, budgetNote);
                }

                if (DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                        reqLimit, actualMaxEdge, chordTol, modelUnits) is { } reqLimitation)
                {
                    finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                        ? reqLimitation
                        : finalError.RefinementLimitation + " " + reqLimitation;
                }
            }
    }

    internal static string DescribeDecision(
        ReconciledDemandResult reconciled,
        in FrozenPlanarDomain domain,
        double resolvedAllowanceMm,
        double allowanceModelUnits,
        int vertexCount,
        int faceCount,
        string modelUnits,
        string? textureIdentity,
        double height,
        bool isExplicitAllowance,
        double? manualRequestedEdge,
        double? actualMaxEdge,
        in SharedCreaseEdgeRefinementStats manualStats)
    {
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string allowanceMode = isExplicitAllowance ? "explicit" : "auto";
        string identityText = string.IsNullOrWhiteSpace(textureIdentity) ? "unidentified" : textureIdentity;
        string shapeClause = domain.IsExactRectangle
            ? "rectangular"
            : domain.HoleLoopsChart.Length > 0
                ? $"polygon (holes={domain.HoleLoopsChart.Length})"
                : "polygon";
        if (manualRequestedEdge is double manualReq)
        {
            string actualText = actualMaxEdge is double a && double.IsFinite(a)
                ? a.ToString("R", CultureInfo.InvariantCulture) + " " + units
                : "unavailable";
            return FormattableString.Invariant(
                $"Manual Target Edge {manualReq:R} {units} routed qualified exact-coplanar {shapeClause} Native Mesh ({domain.Axis}, mirror={domain.MirrorSign:0}, sourceTris={domain.SourceFacetCount}) through {reconciled.PrimaryFamily} G2 demand and post-displacement edge refinement (achieved final max edge {actualText}, splits={manualStats.SplitCount}, budgetLimited={manualStats.BudgetLimited}, {allowanceMode} allowance={resolvedAllowanceMm:R} mm -> {allowanceModelUnits:R} {units}, height={height:R} {units}, texture={identityText}, vertices={vertexCount}, faces={faceCount}).");
        }

        return FormattableString.Invariant(
            $"Auto Target Edge routed qualified exact-coplanar {shapeClause} Native Mesh ({domain.Axis}, mirror={domain.MirrorSign:0}, sourceTris={domain.SourceFacetCount}) through {reconciled.PrimaryFamily} G2 demand ({allowanceMode} allowance={resolvedAllowanceMm:R} mm -> {allowanceModelUnits:R} {units}, height={height:R} {units}, texture={identityText}, vertices={vertexCount}, faces={faceCount}).");
    }

    internal static void RecordPilotBypassObservation(
        WholeComputeObservationBuilder? observation,
        string routeDesc,
        string modeLabel = "Auto")
    {
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            attempted: false,
            attemptedReason: $"No native rebuild was attempted because the {routeDesc} Native Mesh {modeLabel} solve routed directly through G2 demand mesh construction.",
            generated: false,
            generatedReason: $"No native candidate was generated because the {routeDesc} Native Mesh {modeLabel} solve bypassed PrepareAutoNativeSeed.",
            adopted: false,
            adoptedReason: $"No Auto native candidate was adopted because the {routeDesc} Native Mesh {modeLabel} solve constructed its working Mesh directly from G2 demand RegionMeshReconciler.",
            fellBack: false,
            fellBackReason: $"No fallback occurred because the {routeDesc} Native Mesh {modeLabel} solve bypassed NativeSeed cleanly."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
            $"Native seeding was bypassed cleanly by the {routeDesc} Native Mesh {modeLabel} solve.");
    }


    internal static bool TryEvaluateEdgeMidpointDisplacement(
        AutoSpatialMappingDefinition spatial, SpatialProjectionField field, TextureNeutral neutral,
        double height, Point3d basePt, Vector3d unitNormal, string contextLabel,
        out double displacement, out string? failureDetail)
    {
        displacement = 0.0;
        failureDetail = null;
        if (height == 0.0) return true;

        if (!spatial.TryProject(basePt.X, basePt.Y, basePt.Z, unitNormal.X, unitNormal.Y, unitNormal.Z, out SpatialProjectionCoordinates coords) ||
            !field.TryDisplacement(coords, neutral, height, out displacement) ||
            !double.IsFinite(displacement))
        {
            failureDetail = $"Triplanar displacement evaluation failed on {contextLabel}.";
            return false;
        }

        return true;
    }

}

    internal sealed class FrozenMultiPlanarFacetEvaluator : IFacetErrorDomainEvaluator
    {
        private readonly FrozenMultiPlanarAssembly _assembly;
        private readonly int[] _facePatchIds;
        private readonly (int A, int B, int C)[] _faceLocalTris;
        private readonly Point2d[][] _planeUvsByPatch;
        private readonly bool[] _faceIsCrease;
        private readonly AutoSpatialMappingDefinition _spatial;
        private readonly TextureField _decodedField;
        private readonly SpatialProjectionField _processedField;
        private readonly TextureNeutral _neutral;
        private readonly double _height;
        private int _preparedFaceIndex = -1;
        private bool _preparedValid;
        private FrozenPlanarDomain _preparedDomain;
        private Point2d _preparedUv0, _preparedUv1, _preparedUv2;

        internal FrozenMultiPlanarFacetEvaluator(
            FrozenMultiPlanarAssembly assembly, int[] facePatchIds, (int A, int B, int C)[] faceLocalTris,
            Point2d[][] planeUvsByPatch, bool[] faceIsCrease, AutoSpatialMappingDefinition spatial,
            TextureField decodedField, SpatialProjectionField processedField, TextureNeutral neutral, double height) =>
            (_assembly, _facePatchIds, _faceLocalTris, _planeUvsByPatch, _faceIsCrease, _spatial, _decodedField, _processedField, _neutral, _height) =
            (assembly, facePatchIds, faceLocalTris, planeUvsByPatch, faceIsCrease, spatial, decodedField, processedField, neutral, height);

        public bool TryPrepareFacet(int finalFaceIndex, out PreparedFacetDomain facet)
        {
            facet = default;
            _preparedFaceIndex = finalFaceIndex;
            _preparedValid = false;
            if ((uint)finalFaceIndex >= (uint)_facePatchIds.Length) return false;

            int pid = _facePatchIds[finalFaceIndex];
            _preparedDomain = _assembly.Patches[pid].Domain;
            (int la, int lb, int lc) = _faceLocalTris[finalFaceIndex];
            Point2d[] uvs = _planeUvsByPatch[pid];
            _preparedUv0 = uvs[la]; _preparedUv1 = uvs[lb]; _preparedUv2 = uvs[lc];
            _preparedValid = true;

            Point3d p0 = _preparedDomain.WorldFromPlaneUv(_preparedUv0);
            Point3d p1 = _preparedDomain.WorldFromPlaneUv(_preparedUv1);
            Point3d p2 = _preparedDomain.WorldFromPlaneUv(_preparedUv2);
            bool hasSpan = FinalMeshErrorReport.TryComputeSpatialTexelSpan(
                _spatial, _decodedField, p0, _preparedDomain.Normal, p1, _preparedDomain.Normal, p2, _preparedDomain.Normal,
                out double texelsU, out double texelsV);
            facet = new PreparedFacetDomain(texelsU, texelsV, hasSpan, _faceIsCrease[finalFaceIndex]);
            return true;
        }

        public bool TryEvaluateSample(
            int finalFaceIndex, double b0, double b1, double b2,
            out Point3d sourceP0, out Vector3d sourceN0, out double expectedDisplacementD, out FacetSampleDiagnostics diagnostics)
        {
            sourceP0 = Point3d.Unset; sourceN0 = Vector3d.Zero; expectedDisplacementD = 0.0; diagnostics = default;
            if ((finalFaceIndex != _preparedFaceIndex && !TryPrepareFacet(finalFaceIndex, out _)) || !_preparedValid) return false;

            Point2d uv = new(
                (_preparedUv0.X * b0) + (_preparedUv1.X * b1) + (_preparedUv2.X * b2),
                (_preparedUv0.Y * b0) + (_preparedUv1.Y * b1) + (_preparedUv2.Y * b2));
            sourceP0 = _preparedDomain.WorldFromPlaneUv(uv);
            sourceN0 = _preparedDomain.Normal;
            if (!_spatial.TryProject(sourceP0.X, sourceP0.Y, sourceP0.Z, sourceN0.X, sourceN0.Y, sourceN0.Z, out SpatialProjectionCoordinates coords) ||
                !_processedField.TryDisplacement(coords, _neutral, _height, out expectedDisplacementD))
                return false;

            FinalMeshErrorReport.ClassifySpatialProjection(in coords, _decodedField.Width, _decodedField.Height, out string direction, out bool nearSeam, out bool nearBlend);
            diagnostics = new FacetSampleDiagnostics(direction, nearSeam, nearBlend);
            return true;
        }
    }

    internal sealed class FrozenMultiPlanarEdgeMidpointEvaluator : ISharedCreaseEdgeMidpointEvaluator
    {
        private readonly FrozenMultiPlanarAssembly _assembly;
        private readonly List<Point2d>[] _planeUvsByPatch;
        private readonly AutoSpatialMappingDefinition _spatial;
        private readonly SpatialProjectionField _field;
        private readonly TextureNeutral _neutral;
        private readonly double _height;

        internal FrozenMultiPlanarEdgeMidpointEvaluator(
            FrozenMultiPlanarAssembly assembly, List<Point2d>[] planeUvsByPatch, AutoSpatialMappingDefinition spatial,
            SpatialProjectionField field, TextureNeutral neutral, double height) =>
            (_assembly, _planeUvsByPatch, _spatial, _field, _neutral, _height) =
            (assembly, planeUvsByPatch, spatial, field, neutral, height);

        public bool TryCreateInteriorEdgeMidpoint(int patchId, int localU, int localV, out int localMid, out Point3d displacedMid, out string? failureDetail)
        {
            localMid = -1; displacedMid = Point3d.Unset;
            if ((uint)patchId >= (uint)_assembly.Patches.Length) { failureDetail = $"Out-of-range multi-planar patch id {patchId}."; return false; }
            List<Point2d> uvs = _planeUvsByPatch[patchId];
            if ((uint)localU >= (uint)uvs.Count || (uint)localV >= (uint)uvs.Count) { failureDetail = $"Out-of-range patch {patchId} local vertex index ({localU}, {localV})."; return false; }

            FrozenPlanarDomain dom = _assembly.Patches[patchId].Domain;
            Point2d uvMid = new(0.5 * (uvs[localU].X + uvs[localV].X), 0.5 * (uvs[localU].Y + uvs[localV].Y));
            Point3d p0 = dom.WorldFromPlaneUv(uvMid);
            if (!NativePlanarReportAndEvaluators.TryEvaluateEdgeMidpointDisplacement(_spatial, _field, _neutral, _height, p0, dom.Normal, $"patch {patchId} Manual midpoint", out double disp, out failureDetail))
                return false;

            uvs.Add(uvMid);
            localMid = uvs.Count - 1;
            displacedMid = p0 + (dom.Normal * disp);
            return true;
        }

        public bool TryCreateSharedEdgeMidpoint(
            int patchId0, int localU0, int localV0, int patchId1, int localU1, int localV1,
            out int localMid0, out int localMid1, out PatchSideConstraint side0, out PatchSideConstraint side1, out string? failureDetail)
        {
            localMid0 = -1; localMid1 = -1; side0 = default; side1 = default;
            if ((uint)patchId0 >= (uint)_assembly.Patches.Length || (uint)patchId1 >= (uint)_assembly.Patches.Length)
            {
                failureDetail = $"Out-of-range shared crease patch ids ({patchId0}, {patchId1}).";
                return false;
            }

            List<Point2d> uvs0 = _planeUvsByPatch[patchId0], uvs1 = _planeUvsByPatch[patchId1];
            if ((uint)localU0 >= (uint)uvs0.Count || (uint)localV0 >= (uint)uvs0.Count ||
                (uint)localU1 >= (uint)uvs1.Count || (uint)localV1 >= (uint)uvs1.Count)
            {
                failureDetail = "Out-of-range local vertex index on shared multi-planar crease edge.";
                return false;
            }

            FrozenPlanarDomain dom0 = _assembly.Patches[patchId0].Domain, dom1 = _assembly.Patches[patchId1].Domain;
            Point3d p0 = dom0.WorldFromPlaneUv(new Point2d(0.5 * (uvs0[localU0].X + uvs0[localV0].X), 0.5 * (uvs0[localU0].Y + uvs0[localV0].Y)));
            Point3d p1 = dom1.WorldFromPlaneUv(new Point2d(0.5 * (uvs1[localU1].X + uvs1[localV1].X), 0.5 * (uvs1[localU1].Y + uvs1[localV1].Y)));
            Point3d pMid = 0.5 * (p0 + p1);
            if (!NativePlanarReportAndEvaluators.TryEvaluateEdgeMidpointDisplacement(_spatial, _field, _neutral, _height, pMid, dom0.Normal, $"patch {patchId0} Manual midpoint", out double disp0, out failureDetail) ||
                !NativePlanarReportAndEvaluators.TryEvaluateEdgeMidpointDisplacement(_spatial, _field, _neutral, _height, pMid, dom1.Normal, $"patch {patchId1} Manual midpoint", out double disp1, out failureDetail))
                return false;

            Vector3d rel0 = pMid - dom0.Origin, rel1 = pMid - dom1.Origin;
            uvs0.Add(new Point2d(Vector3d.Multiply(rel0, dom0.AxisU), Vector3d.Multiply(rel0, dom0.AxisV)));
            localMid0 = uvs0.Count - 1;
            uvs1.Add(new Point2d(Vector3d.Multiply(rel1, dom1.AxisU), Vector3d.Multiply(rel1, dom1.AxisV)));
            localMid1 = uvs1.Count - 1;
            side0 = new PatchSideConstraint(patchId0, pMid, dom0.Normal, disp0);
            side1 = new PatchSideConstraint(patchId1, pMid, dom1.Normal, disp1);
            return true;
        }
    }

    internal sealed class FrozenSinglePlanarEdgeMidpointEvaluator : ISharedCreaseEdgeMidpointEvaluator
    {
        private readonly FrozenPlanarDomain _domain;
        private readonly List<Point2d> _planeUvs;
        private readonly AutoSpatialMappingDefinition _spatial;
        private readonly SpatialProjectionField _field;
        private readonly TextureNeutral _neutral;
        private readonly double _height;

        internal FrozenSinglePlanarEdgeMidpointEvaluator(
            in FrozenPlanarDomain domain, List<Point2d> planeUvs, AutoSpatialMappingDefinition spatial,
            SpatialProjectionField field, TextureNeutral neutral, double height) =>
            (_domain, _planeUvs, _spatial, _field, _neutral, _height) =
            (domain, planeUvs, spatial, field, neutral, height);

        public bool TryCreateInteriorEdgeMidpoint(int patchId, int localU, int localV, out int localMid, out Point3d displacedMid, out string? failureDetail)
        {
            localMid = -1; displacedMid = Point3d.Unset;
            if (patchId != 0) { failureDetail = $"Unexpected single-planar patch id {patchId} in Manual edge refinement."; return false; }
            if ((uint)localU >= (uint)_planeUvs.Count || (uint)localV >= (uint)_planeUvs.Count) { failureDetail = $"Out-of-range single-planar local vertex index ({localU}, {localV})."; return false; }

            Point2d uvMid = new(0.5 * (_planeUvs[localU].X + _planeUvs[localV].X), 0.5 * (_planeUvs[localU].Y + _planeUvs[localV].Y));
            Point3d p0 = _domain.WorldFromPlaneUv(uvMid);
            if (!NativePlanarReportAndEvaluators.TryEvaluateEdgeMidpointDisplacement(_spatial, _field, _neutral, _height, p0, _domain.Normal, "single-planar Manual midpoint", out double disp, out failureDetail))
                return false;

            _planeUvs.Add(uvMid);
            localMid = _planeUvs.Count - 1;
            displacedMid = p0 + (_domain.Normal * disp);
            return true;
        }

        public bool TryCreateSharedEdgeMidpoint(
            int patchId0, int localU0, int localV0, int patchId1, int localU1, int localV1,
            out int localMid0, out int localMid1, out PatchSideConstraint side0, out PatchSideConstraint side1, out string? failureDetail)
        {
            localMid0 = -1; localMid1 = -1; side0 = default; side1 = default;
            failureDetail = "Single-planar Native Mesh has no shared multi-patch crease edges.";
            return false;
        }
    }

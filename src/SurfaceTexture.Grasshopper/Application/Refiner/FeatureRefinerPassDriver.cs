using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Entrypoint and multi-pass refinement orchestration.</summary>
internal static class FeatureRefinerPassDriver
{
    internal static bool TryRefine(
        Mesh workingMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        BrepSourceEvaluationMap? sourceMap,
        double? requestedMaximumEdge,
        PreparedGeometryItem? sourcePrepared,
        out DisplaceRefinementResult result)
    {
        result = default!;
        if (workingMesh is null || !workingMesh.IsValid || workingMesh.Faces.Count == 0 ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            spatial is null || decodedField is null || processedField is null)
        {
            return false;
        }

        // Initialize topological and per-face vertex tables preserving crease separations.
        int origVertCount = workingMesh.Vertices.Count;
        int origFaceCount = workingMesh.Faces.Count;
        var pos = new List<Point3d>(origVertCount * 4);
        var norm = new List<Vector3d>(origVertCount * 4);
        var uv = new List<Point2d>(origVertCount * 4);
        var topoGroup = new List<int>(origVertCount * 4);
        var placed = new List<bool>(origVertCount * 4);

        IReadOnlyList<Point2d>? mapUvs = sourceMap?.SurfaceParameterByMeshVertex;
        IReadOnlyList<Vector3d>? mapNormals = sourceMap?.OriginalNormalByMeshVertex;
        IReadOnlyList<int>? mapSourceFaces = sourceMap?.SourceFaceIndexByMeshFace;
        IReadOnlyList<GeometrySourceSide>? mapSides = sourceMap?.SourceSideByMeshFace;

        bool hasVertexNormals = workingMesh.Normals.Count == origVertCount;
        for (int v = 0; v < origVertCount; v++)
        {
            pos.Add(workingMesh.Vertices.Point3dAt(v));

            Vector3d n = mapNormals is not null && v < mapNormals.Count
                ? mapNormals[v]
                : (hasVertexNormals ? (Vector3d)workingMesh.Normals[v] : Vector3d.ZAxis);
            if (!FeatureRefinerStarCommit.TryUnitize(ref n))
            {
                n = Vector3d.ZAxis;
            }

            norm.Add(n);
            uv.Add(mapUvs is not null && v < mapUvs.Count ? mapUvs[v] : Point2d.Unset);
            int tg = workingMesh.TopologyVertices.TopologyVertexIndex(v);
            topoGroup.Add(tg >= 0 ? tg : v);
            placed.Add(false);
        }

        int nextTgGroup = workingMesh.TopologyVertices.Count > 0 ? workingMesh.TopologyVertices.Count : origVertCount;
        SourcePointEvaluator? sourceEvaluator = sourcePrepared is not null
            ? SourcePointEvaluator.TryCreate(sourcePrepared)
            : null;

        // The commit path also needs the source normal, so it asks the same prepared item through one probe. A probe
        // is present exactly when a source evaluation is: a null probe is the same "not source-evaluable" fact.
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe = sourceEvaluator is not null && sourcePrepared is not null
            ? FeatureRefinerStarCommit.CreateSourceProbe(sourcePrepared)
            : null;

        // Build initial triangle list from M0 without collapsing crease vertices.
        var tris = new List<FeatureAwareAdaptiveRefiner.Tri>(origFaceCount * 2);
        double totalSurfaceArea = 0.0;
        if (workingMesh.FaceNormals.Count != origFaceCount)
        {
            workingMesh.FaceNormals.ComputeFaceNormals();
        }

        for (int f = 0; f < origFaceCount; f++)
        {
            MeshFace face = workingMesh.Faces[f];
            int srcFace = mapSourceFaces is not null && f < mapSourceFaces.Count ? mapSourceFaces[f] : -1;
            GeometrySourceSide side = mapSides is not null && f < mapSides.Count
                ? mapSides[f]
                : GeometrySourceSide.Front;

            if (face.IsTriangle)
            {
                Point3d p0 = pos[face.A];
                Point3d p1 = pos[face.B];
                Point3d p2 = pos[face.C];
                totalSurfaceArea += FeatureRefinerMeshBuilder.TriangleArea(p0, p1, p2);
                tris.Add(new FeatureAwareAdaptiveRefiner.Tri
                {
                    V0 = face.A,
                    V1 = face.B,
                    V2 = face.C,
                    OrigFace = f,
                    SourceFace = srcFace,
                    SourceSide = side,
                    QuadDiagCorner = -1,
                    L0 = new FeatureAwareAdaptiveRefiner.Vec4(1, 0, 0, 0),
                    L1 = new FeatureAwareAdaptiveRefiner.Vec4(0, 1, 0, 0),
                    L2 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 1, 0),
                });
            }
            else
            {
                Point3d pA = pos[face.A];
                Point3d pB = pos[face.B];
                Point3d pC = pos[face.C];
                Point3d pD = pos[face.D];
                double dAC = pA.DistanceToSquared(pC);
                double dBD = pB.DistanceToSquared(pD);
                if (dAC <= dBD)
                {
                    totalSurfaceArea += FeatureRefinerMeshBuilder.TriangleArea(pA, pB, pC) + FeatureRefinerMeshBuilder.TriangleArea(pA, pC, pD);
                    tris.Add(new FeatureAwareAdaptiveRefiner.Tri
                    {
                        V0 = face.A,
                        V1 = face.B,
                        V2 = face.C,
                        OrigFace = f,
                        SourceFace = srcFace,
                        SourceSide = side,
                        QuadDiagCorner = 0,
                        L0 = new FeatureAwareAdaptiveRefiner.Vec4(1, 0, 0, 0),
                        L1 = new FeatureAwareAdaptiveRefiner.Vec4(0, 1, 0, 0),
                        L2 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 1, 0),
                    });
                    tris.Add(new FeatureAwareAdaptiveRefiner.Tri
                    {
                        V0 = face.A,
                        V1 = face.C,
                        V2 = face.D,
                        OrigFace = f,
                        SourceFace = srcFace,
                        SourceSide = side,
                        QuadDiagCorner = 0,
                        L0 = new FeatureAwareAdaptiveRefiner.Vec4(1, 0, 0, 0),
                        L1 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 1, 0),
                        L2 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 0, 1),
                    });
                }
                else
                {
                    totalSurfaceArea += FeatureRefinerMeshBuilder.TriangleArea(pA, pB, pD) + FeatureRefinerMeshBuilder.TriangleArea(pB, pC, pD);
                    tris.Add(new FeatureAwareAdaptiveRefiner.Tri
                    {
                        V0 = face.A,
                        V1 = face.B,
                        V2 = face.D,
                        OrigFace = f,
                        SourceFace = srcFace,
                        SourceSide = side,
                        QuadDiagCorner = 1,
                        L0 = new FeatureAwareAdaptiveRefiner.Vec4(1, 0, 0, 0),
                        L1 = new FeatureAwareAdaptiveRefiner.Vec4(0, 1, 0, 0),
                        L2 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 0, 1),
                    });
                    tris.Add(new FeatureAwareAdaptiveRefiner.Tri
                    {
                        V0 = face.B,
                        V1 = face.C,
                        V2 = face.D,
                        OrigFace = f,
                        SourceFace = srcFace,
                        SourceSide = side,
                        QuadDiagCorner = 1,
                        L0 = new FeatureAwareAdaptiveRefiner.Vec4(0, 1, 0, 0),
                        L1 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 1, 0),
                        L2 = new FeatureAwareAdaptiveRefiner.Vec4(0, 0, 0, 1),
                    });
                }
            }
        }

        double zeroHeightCutoff = Math.Max(numericalMargin, documentTolerance * 1e-6);
        if (!double.IsFinite(height) || Math.Abs(height) <= zeroHeightCutoff)
        {
            Mesh unchanged = FeatureRefinerMeshBuilder.BuildFinalMesh(origFaceCount, pos, uv, placed, tris, sourceMap is not null, 0, out W5RefinementBirth trivialBirth);
            result = DisplaceRefinementResult.Succeeded(unchanged, 0, trivialBirth);
            return true;
        }

        // Measurement only, and only on the Auto path: Whole Auto passes no requested edge, while Manual always
        // carries the user's edge. A null ledger is the Manual case, so every assessment call site is a no-op there
        // and Manual output stays byte-identical.
        var refineClock = Stopwatch.StartNew();
        Dictionary<string, int>? assessmentLedger = requestedMaximumEdge is null
            ? new Dictionary<string, int>(StringComparer.Ordinal)
            : null;
        // The feature-first invocation reads the ORIGINAL M0 faces; the working Mesh is the prepared M0 topology the
        // source map's per-face provenance already describes. No pass, budget formula, ceiling constant or decision
        // rule is read differently here; each insertion is charged its exact +2 triangles against the hard ceiling.
        List<FeatureRefinerSchedulerModels.M0Face>? m0Faces = mapSourceFaces is null || mapUvs is null ? null : new List<FeatureRefinerSchedulerModels.M0Face>(origFaceCount);
        if (m0Faces is not null)
        {
            for (int f = 0; f < origFaceCount; f++)
            {
                MeshFace face = workingMesh.Faces[f];
                m0Faces.Add(face.IsTriangle
                    ? FeatureRefinerSchedulerModels.M0Face.Triangle(face.A, face.B, face.C)
                    : FeatureRefinerSchedulerModels.M0Face.Quad(face.A, face.B, face.C, face.D));
            }
        }

        // R7b1/R7b3: on the Auto path the verified source feature demands are evaluated BEFORE the legacy Phase-1
        // Rivara loop; the source-demand scheduler is the sole owner of that feature class. Manual keeps its current
        // post-core order: its requested-edge class is not migrated in this round.
        bool featureFirst = requestedMaximumEdge is null;
        if (featureFirst)
        {
            _ = FeatureRefinerScheduler.RunLocalFeatureInsertion(
                tris,
                pos,
                norm,
                uv,
                topoGroup,
                placed,
                ref nextTgGroup,
                FeatureRefinerRivaraPasses.CreateSplitSourceProbe(sourceEvaluator),
                spatial.Placement,
                processedField,
                neutral,
                height,
                documentTolerance,
                FeatureAwareAdaptiveRefiner.HardTriangleCeiling,
                m0Faces,
                mapUvs,
                mapSourceFaces,
                mapSides,
                assessmentLedger);
        }

        int totalPasses = RunRefinementCore(
            ref tris,
            pos,
            norm,
            uv,
            topoGroup,
            placed,
            ref nextTgGroup,
            totalSurfaceArea,
            sourceEvaluator,
            sourceProbe,
            spatial.Placement,
            processedField,
            height,
            documentTolerance,
            requestedMaximumEdge,
            assessmentLedger);

        if (!featureFirst)
        {
            _ = FeatureRefinerScheduler.RunLocalFeatureInsertion(
                tris,
                pos,
                norm,
                uv,
                topoGroup,
                placed,
                ref nextTgGroup,
                FeatureRefinerRivaraPasses.CreateSplitSourceProbe(sourceEvaluator),
                spatial.Placement,
                processedField,
                neutral,
                height,
                documentTolerance,
                FeatureAwareAdaptiveRefiner.HardTriangleCeiling,
                m0Faces,
                mapUvs,
                mapSourceFaces,
                mapSides,
                assessmentLedger);
        }

        Mesh refinedMesh = FeatureRefinerMeshBuilder.BuildFinalMesh(origFaceCount, pos, uv, placed, tris, sourceMap is not null, totalPasses, out W5RefinementBirth birth);
        if (!refinedMesh.IsValid)
        {
            return false;
        }

        if (assessmentLedger is not null)
        {
            assessmentLedger["refinement/refineTotalMilliseconds"] =
                (int)Math.Round(refineClock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);
        }

        result = DisplaceRefinementResult.Succeeded(refinedMesh, totalPasses, birth);
        if (assessmentLedger is { Count: > 0 })
        {
            // The existing Auto ledger sentence, formatted by its one owner; no new message channel is opened.
            result = result.WithDropLedger(DisplaceQuality.DescribeDropLedger(assessmentLedger));
        }

        return true;
    }

    internal static int RunRefinementCore(
        ref List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        double totalSurfaceArea,
        SourcePointEvaluator? sourceEvaluator,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double height,
        double documentTolerance,
        double? requestedMaximumEdge,
        Dictionary<string, int>? assessmentLedger = null)
    {
        TextureField tex = processedField.ProcessedTexture;
        int texW = Math.Max(1, tex.Width);
        int texH = Math.Max(1, tex.Height);
        int srcW = Math.Max(1, tex.SourceWidth);
        int srcH = Math.Max(1, tex.SourceHeight);
        double minPeriod = Math.Max(1e-6, Math.Min(placement.PeriodU, placement.PeriodV));
        double nativeTexelPitch = Math.Max(documentTolerance, Math.Min(placement.PeriodU / srcW, placement.PeriodV / srcH));
        FeatureRefinerTextureAnalysis.AnalyzeTexture(tex, out double activeAreaFraction, out double[] contourThresholds);

        // Decouple physical target edge from ConditionForGeometry upsampling scale:
        // anchor autoFloor to 0.55x original source texel pitch rather than upsampled sub-pixels.
        double autoFloor = nativeTexelPitch * 0.55;
        double safeTexelFloor = Math.Max(documentTolerance * 2.0, requestedMaximumEdge ?? autoFloor);
        double estActiveArea = Math.Max(totalSurfaceArea * Math.Max(0.06, activeAreaFraction), 1.0);
        double budgetEdge = Math.Sqrt(estActiveArea / (0.4330127 * FeatureAwareAdaptiveRefiner.TargetAdaptiveBudgetTriangles * 1.8));
        double effectiveFeatureEdge = Math.Max(safeTexelFloor, budgetEdge);

        double absHeight = Math.Abs(height);
        double padU = 1.0 / texW;
        double padV = 1.0 / texH;
        double chordHeightTol = Math.Max(absHeight * 0.004, documentTolerance * 0.5);
        double captureEdgeScale = Math.Max(effectiveFeatureEdge * 3.0, Math.Min(minPeriod * 0.125, effectiveFeatureEdge * 8.0));

        int totalPasses = 0;

        // Phase 1: Texture-feature-aware conforming longest-edge bisection (Rivara).
        // The 20% left above Phase 1's stop is Phase 2's headroom; no Phase-1 pass may cross it.
        int phase1Ceiling = FeatureAwareAdaptiveRefiner.PhaseOnePassCeiling();
        var phaseOneClock = Stopwatch.StartNew();

        for (int pass = 0; pass < FeatureAwareAdaptiveRefiner.MaxAdaptivePasses; pass++)
        {
            if (FeatureAwareAdaptiveRefiner.PhaseOneMustBreak(tris.Count))
            {
                break;
            }

            if (!FeatureRefinerRivaraPasses.RunAdaptiveRivaraPass(
                    tris,
                    pos,
                    norm,
                    uv,
                    topoGroup,
                    placed,
                    ref nextTgGroup,
                    sourceEvaluator,
                    placement,
                    processedField,
                    tex,
                    padU,
                    padV,
                    effectiveFeatureEdge,
                    captureEdgeScale,
                    minPeriod,
                    chordHeightTol,
                    absHeight,
                    documentTolerance,
                    phase1Ceiling,
                    assessmentLedger,
                    out List<FeatureAwareAdaptiveRefiner.Tri> nextTris))
            {
                break;
            }

            tris = nextTris;
            totalPasses++;
        }

        phaseOneClock.Stop();

        // Reclaim flat interior triangles from early coarse Rivara sweeps when a multi-face CAD solid
        // nears Phase 2 headroom so contour snapping still runs cleanly on every contour threshold.
        if (contourThresholds.Length > 0 && tris.Count > (FeatureAwareAdaptiveRefiner.HardTriangleCeiling * 3) / 4)
        {
            totalPasses += FeatureRefinerRimCollapse.RunFeaturePreservingCollapsePass(
                tris,
                pos,
                norm,
                topoGroup,
                placement,
                processedField,
                absHeight,
                minPeriod,
                documentTolerance,
                allowBevelStripCollapse: false,
                maxPasses: 2);
        }

        // Phase 2: Iso-contour rim/step splitting along plateau and narrow-feature boundaries.
        var phaseTwoClock = Stopwatch.StartNew();

        // One texture sample per vertex, shared by every contour threshold and extended after each split, exactly
        // as the rim stage below samples once for its passes: each threshold reads the same vertex, so re-deriving
        // it per threshold would repeat identical texture work and cannot change a single crossing.
        double[] contourVertSamples = Array.Empty<double>();
        bool[] contourVertSampleValid = Array.Empty<bool>();
        int contourVertSampled = 0;
        if (contourThresholds.Length > 0)
        {
            FeatureRefinerRivaraPasses.EnsureContourVertexSamples(
                pos, norm, placement, processedField, ref contourVertSamples, ref contourVertSampleValid, ref contourVertSampled);
        }

        for (int c = 0; c < contourThresholds.Length; c++)
        {
            if (tris.Count >= FeatureAwareAdaptiveRefiner.HardTriangleCeiling)
            {
                break;
            }

            double threshold = contourThresholds[c];
            if (FeatureRefinerRivaraPasses.RunContourAlignedPass(
                    tris,
                    pos,
                    norm,
                    uv,
                    topoGroup,
                    placed,
                    ref nextTgGroup,
                    sourceEvaluator,
                    placement,
                    processedField,
                    contourVertSamples,
                    contourVertSampleValid,
                    threshold,
                    effectiveFeatureEdge,
                    documentTolerance,
                    FeatureAwareAdaptiveRefiner.HardTriangleCeiling,
                    out List<FeatureAwareAdaptiveRefiner.Tri> nextTris))
            {
                tris = nextTris;
                totalPasses++;
                FeatureRefinerRivaraPasses.EnsureContourVertexSamples(
                    pos, norm, placement, processedField, ref contourVertSamples, ref contourVertSampleValid, ref contourVertSampled);
            }
        }

        phaseTwoClock.Stop();

        if (assessmentLedger is not null)
        {
            assessmentLedger["refinement/phaseOneMilliseconds"] =
                (int)Math.Round(phaseOneClock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);
            assessmentLedger["refinement/phaseTwoMilliseconds"] =
                (int)Math.Round(phaseTwoClock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);
        }

        // Phase 3: Align cross-cliff quad diagonals and run whole-chain rim fitting / iso-contour projection.
        if (contourThresholds.Length > 0)
        {
            totalPasses += FeatureRefinerMeshBuilder.SnapAndAlignSteepCliffs(
                tris,
                pos,
                norm,
                uv,
                topoGroup,
                placed,
                sourceProbe,
                placement,
                processedField,
                nativeTexelPitch,
                documentTolerance);
        }

        // Phase 4: Feature-preserving coplanar plateau & collinear bevel edge collapse.
        totalPasses += FeatureRefinerRimCollapse.RunFeaturePreservingCollapsePass(
            tris,
            pos,
            norm,
            topoGroup,
            placement,
            processedField,
            absHeight,
            minPeriod,
            documentTolerance,
            allowBevelStripCollapse: true,
            maxPasses: 6);

        return totalPasses;
    }
}

using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Local feature insertion scheduler loop.</summary>
internal static class FeatureRefinerScheduler
{
    /// <summary>
    /// The processed-field displacement at one approximate physical point on the patch: the chart's own corner
    /// barycentric interpolated position and normal, projected with the production placement and sampled once from the
    /// production processed field. No original-Source evaluation, no geometry proof and no owner lookup are paid, so
    /// this is the cheap evidence the bounded discovery may afford for every nominated site.
    /// </summary>
    internal static bool TryPatchPointDisplacement(
        FeatureRefinerSchedulerModels.MaterialPatch patch,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double weight1,
        double weight2,
        out double displacement)
    {
        displacement = 0.0;
        int v0 = patch.V0;
        int v1 = patch.V1;
        int v2 = patch.V2;
        if (v0 < 0 || v1 < 0 || v2 < 0 || v0 >= pos.Count || v1 >= pos.Count || v2 >= pos.Count ||
            v0 >= norm.Count || v1 >= norm.Count || v2 >= norm.Count)
        {
            return false;
        }

        double weight0 = 1.0 - weight1 - weight2;
        Point3d p0 = pos[v0];
        Point3d p1 = pos[v1];
        Point3d p2 = pos[v2];
        Point3d point = new Point3d(
            (p0.X * weight0) + (p1.X * weight1) + (p2.X * weight2),
            (p0.Y * weight0) + (p1.Y * weight1) + (p2.Y * weight2),
            (p0.Z * weight0) + (p1.Z * weight1) + (p2.Z * weight2));
        Vector3d n0 = norm[v0];
        Vector3d n1 = norm[v1];
        Vector3d n2 = norm[v2];
        Vector3d normal = new Vector3d(
            (n0.X * weight0) + (n1.X * weight1) + (n2.X * weight2),
            (n0.Y * weight0) + (n1.Y * weight1) + (n2.Y * weight2),
            (n0.Z * weight0) + (n1.Z * weight1) + (n2.Z * weight2));
        if (!point.IsValid || !FeatureRefinerStarCommit.TryUnitize(ref normal) ||
            !SpatialProjection.TryProject(
                placement, point.X, point.Y, point.Z, normal.X, normal.Y, normal.Z,
                out SpatialProjectionCoordinates coordinates))
        {
            return false;
        }

        return processedField.TryDisplacement(coordinates, neutral, height, out displacement) &&
            double.IsFinite(displacement);
    }

    /// <summary>
    /// The cheap, field-only depth proxy of one candidate site: its own processed displacement against the patch's own
    /// centroid displacement, in model units. It costs one projection and one field sample - no Source evaluation and
    /// no proof. This is what orders the bounded evaluation: a texel that merely sits on a level boundary measures
    /// about zero even when the index's variation is large, while the centre of a one-texel pit measures its full
    /// depth, so a tight sample budget still spends its samples on the deepest sites rather than on a ring around them.
    /// </summary>
    internal static double SiteDepthProxy(
        FeatureRefinerSchedulerModels.MaterialPatch patch,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double weight1,
        double weight2,
        double referenceDisplacement,
        bool hasReference)
    {
        if (!hasReference ||
            !TryPatchPointDisplacement(
                patch, pos, norm, placement, processedField, neutral, height, weight1, weight2,
                out double displacement))
        {
            return 0.0;
        }

        return Math.Abs(displacement - referenceDisplacement);
    }

    /// <summary>
    /// The R7a feature-first invocation. It iterates the ORIGINAL prepared M0 sub-triangle patches (never the refined
    /// triangles): each patch resolves one placement chart from its corners, enumerates the integer repeat tiles its
    /// coverage intersects, and asks the existing R4a index ONCE per patch/tile. Every candidate texel is mapped back
    /// through the patch chart to its material parameter, evaluated once on the original Source (P0, N0, native face,
    /// side) and once on the processed field (D), and resolved to the current triangle that owns it through a reverse
    /// material-UV index built once per solve. The existing <see cref="FeatureRefinerLocalInserter.TryInsertLocalizedFeature"/> operator commits
    /// one candidate as three children and one vertex.
    /// <para>
    /// The commit keeps every existing triangle's index: the split triangle's slot is inherited by its first child and
    /// the other two are appended. A commit therefore replaces only the parent's reverse-index entry with its three
    /// children's and re-resolves only the demands that were owned by that parent: each is mapped back through the
    /// index, re-measured against the updated displaced geometry, kept while it still beats the document tolerance, and
    /// ordered with the other pending demands by residual. No patch is re-queried, no whole index is rebuilt and no
    /// feature dies because its triangle was replaced or because it was not the largest residual at that moment.
    /// </para>
    /// <para>
    /// A <see cref="FeatureRefinerSchedulerModels.DemandKey"/> is inserted at most once. An original quad is consumed through the SAME prepared
    /// diagonal its descendant triangles carry in <c>Tri.QuadDiagCorner</c>, together with the existing L0/L1/L2 corner
    /// correspondence, and is never re-split from freshly evaluated corner points. The candidate inversion proves the
    /// full unwrapped tile phase <c>k + (i + 0.5)/W</c>, tile index included, so a whole-tile offset can never pass the
    /// fractional-phase comparison. A patch whose M0 corners blend placement charts keeps its existing
    /// patch-local, per-triangle localization for its own triangles; that triangle localization now qualifies and
    /// inverts every chart the triangle's own normals actually participate in, so a curved patch is no longer
    /// feature-blind. The flag is stated per patch.
    /// </para>
    /// <para>
    /// Cost: one chart projection set per M0 patch, one query per intersected patch/tile, one source evaluation and
    /// one field sample per candidate, and one displaced-corner resolution per first-seen corner. The previous
    /// invocation paid three corner source evaluations plus three field samples for EVERY refined triangle; this one
    /// pays them only for the triangles that actually own a candidate.
    /// </para>
    /// </summary>
    internal static FeatureRefinerSchedulerModels.FeatureSchedulerReport RunLocalFeatureInsertion(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe? sourceSampleProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        int triangleCeiling,
        IReadOnlyList<FeatureRefinerSchedulerModels.M0Face>? originalFaces,
        IReadOnlyList<Point2d>? mapUvs,
        IReadOnlyList<int>? mapSourceFaces,
        IReadOnlyList<GeometrySourceSide>? mapSides,
        Dictionary<string, int>? assessmentLedger)
    {
        var clock = Stopwatch.StartNew();
        var discoveryClock = Stopwatch.StartNew();
        var work = new FeatureRefinerSchedulerModels.FeatureSchedulerWork();
        if (sourceSampleProbe is null || tris.Count == 0 || originalFaces is null ||
            originalFaces.Count == 0 || mapUvs is null || mapSourceFaces is null)
        {
            return FeatureRefinerPatchDiscovery.FinishFeatureScheduler(work, 0, 0, FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.NoRemainingDemand, clock, discoveryClock, null, assessmentLedger);
        }

        TextureField tex = processedField.ProcessedTexture;
        if (tex.FeatureIndexBuildCount == 0 &&
            !FeatureRefinerFeatureLocalizer.TryAdmitFeatureIndex(tex.Width, tex.Height, out _, out string? admissionReason))
        {
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstIndexNotAdmitted");
            return FeatureRefinerPatchDiscovery.FinishFeatureScheduler(work, 0, 0, FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.IndexNotAdmitted, clock, discoveryClock, null, assessmentLedger);
        }

        // PHASE 0 — the original M0 patches, built once. An original quad is consumed through the SAME prepared
        // diagonal its descendant triangles carry in QuadDiagCorner (the production split decision), never re-decided
        // from freshly evaluated corner points; the patch therefore keeps the prepared material sub-triangle and its
        // existing L0/L1/L2 corner correspondence.
        int faceCount = originalFaces.Count;
        var preparedDiagonalByFace = new int[faceCount];
        Array.Fill(preparedDiagonalByFace, -1);
        for (int t = 0; t < tris.Count; t++)
        {
            int faceIndex = tris[t].OrigFace;
            if (faceIndex >= 0 && faceIndex < faceCount && preparedDiagonalByFace[faceIndex] < 0 &&
                (tris[t].QuadDiagCorner == 0 || tris[t].QuadDiagCorner == 1))
            {
                preparedDiagonalByFace[faceIndex] = tris[t].QuadDiagCorner;
            }
        }

        var patches = new List<FeatureRefinerSchedulerModels.MaterialPatch>(faceCount * 2);
        var patchStartByFace = new int[faceCount + 1];
        for (int f = 0; f < faceCount; f++)
        {
            patchStartByFace[f] = patches.Count;
            int sourceFace = mapSourceFaces[f];
            GeometrySourceSide side = mapSides is not null && f < mapSides.Count
                ? mapSides[f]
                : GeometrySourceSide.Front;
            if (sourceFace < 0)
            {
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstPatchSkipped/SourceUnproven");
                continue;
            }

            FeatureRefinerSchedulerModels.M0Face face = originalFaces[f];
            if (face.IsTriangle)
            {
                FeatureRefinerPatchDiscovery.AddMaterialPatch(
                    patches, f, sourceFace, side, face.A, face.B, face.C, pos, norm, uv, placement, assessmentLedger);
            }
            else if (preparedDiagonalByFace[f] == 0)
            {
                FeatureRefinerPatchDiscovery.AddMaterialPatch(
                    patches, f, sourceFace, side, face.A, face.B, face.C, pos, norm, uv, placement, assessmentLedger);
                FeatureRefinerPatchDiscovery.AddMaterialPatch(
                    patches, f, sourceFace, side, face.A, face.C, face.D, pos, norm, uv, placement, assessmentLedger);
            }
            else if (preparedDiagonalByFace[f] == 1)
            {
                FeatureRefinerPatchDiscovery.AddMaterialPatch(
                    patches, f, sourceFace, side, face.A, face.B, face.D, pos, norm, uv, placement, assessmentLedger);
                FeatureRefinerPatchDiscovery.AddMaterialPatch(
                    patches, f, sourceFace, side, face.B, face.C, face.D, pos, norm, uv, placement, assessmentLedger);
            }
            else
            {
                // No descendant of this original face survives to tell the prepared diagonal, so there is no current
                // material triangle to localize on it.
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstPatchSkipped/NoPreparedDiagonal");
            }
        }

        patchStartByFace[faceCount] = patches.Count;
        if (patches.Count == 0)
        {
            return FeatureRefinerPatchDiscovery.FinishFeatureScheduler(work, 0, 0, FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.NoRemainingDemand, clock, discoveryClock, null, assessmentLedger);
        }

        // PHASE 1 — the reverse material index, built once per solve: each patch owns the stable current-list indices
        // of its own triangles. Triangle indices never drift, so the index needs only the split triangle's entry
        // replaced by its three children's on a commit; no renumbering and no rebuild of any other patch entries.
        var patchTriangles = new List<int>[patches.Count];
        for (int p = 0; p < patches.Count; p++)
        {
            patchTriangles[p] = new List<int>(4);
        }

        for (int t = 0; t < tris.Count; t++)
        {
            int origFace = tris[t].OrigFace;
            if (origFace < 0 || origFace >= faceCount)
            {
                continue;
            }

            int first = patchStartByFace[origFace];
            int end = patchStartByFace[origFace + 1];
            if (first >= end)
            {
                continue;
            }

            int patchIndex = first;
            if (end - first > 1)
            {
                // The AC diagonal's second sub-triangle carries a D corner weight; the BD diagonal's first carries
                // an A corner weight. A child's rows are convex combinations of its own sub-triangle's rows, so this
                // assigns every descendant to the original triangle it was born in.
                bool hasW3 = tris[t].L0.W3 > 0.0 || tris[t].L1.W3 > 0.0 || tris[t].L2.W3 > 0.0;
                bool hasW0 = tris[t].L0.W0 > 0.0 || tris[t].L1.W0 > 0.0 || tris[t].L2.W0 > 0.0;
                patchIndex = tris[t].QuadDiagCorner == 0
                    ? (hasW3 ? first + 1 : first)
                    : (hasW0 ? first : first + 1);
            }

            patchTriangles[patchIndex].Add(t);
        }

        // PHASE 2 — one whole-patch discovery, BOUNDED so it cannot dominate the solve. Discovery enumerates every
        // nominated texel cheaply, orders the sites by the index's own local variation, and only the area-and-budget
        // derived K of them pay the full source/field/closure evaluation; the rest are deferred, never dropped.
        Dictionary<ulong, List<int>> edgeAdjacency = FeatureRefinerLocalInserter.BuildPhysicalEdgeAdjacency(tris, topoGroup);
        var demands = new List<FeatureRefinerSchedulerModels.LocalFeatureDemand>();
        var insertedKeys = new HashSet<FeatureRefinerSchedulerModels.DemandKey>();
        var deferred = new List<FeatureRefinerSchedulerModels.PatchCandidateSite>();

        // The cap and the discovery budget are the SAME arithmetic: an insertion emits at least two triangles, so the
        // pass can afford floor((ceiling - triangles)/2) inserts, and discovery may spend at most two samples per
        // further insert (a site can be refused). The budget is floored at ONE sample per charted patch — every patch
        // must be able to pay its best-proxy site, otherwise a tight solve would silently never look at a patch — and
        // its deferred post-pass may spend one more per remaining commit slot. Both are reported.
        long headroom = ((long)triangleCeiling - tris.Count) / 2L;
        int cap = headroom <= 0L ? 0 : headroom > int.MaxValue ? int.MaxValue : (int)headroom;
        if (cap > FeatureAwareAdaptiveRefiner.ExplicitSolveInsertionBound)
        {
            cap = FeatureAwareAdaptiveRefiner.ExplicitSolveInsertionBound;
        }

        work.DiscoverySampleBudget = Math.Max(cap * 2, patches.Count);
        work.DeferredSampleBudget = Math.Max(cap * 2, patches.Count);
        double totalPatchArea = 0.0;
        for (int p = 0; p < patches.Count; p++)
        {
            if (!patches[p].HasChart)
            {
                continue;
            }

            double area = FeatureRefinerMeshBuilder.TriangleArea(pos[patches[p].V0], pos[patches[p].V1], pos[patches[p].V2]);
            if (double.IsFinite(area) && area > 0.0)
            {
                totalPatchArea += area;
            }
        }

        work.TotalPatchArea = totalPatchArea;

        for (int p = 0; p < patches.Count; p++)
        {
            if (patchTriangles[p].Count > 0)
            {
                FeatureRefinerPatchDiscovery.DiscoverPatchDemands(
                    p, patches[p], patchTriangles[p],
                    tris, pos, norm, uv, topoGroup, placement, processedField, neutral, height, documentTolerance,
                    sourceSampleProbe, insertedKeys, work, demands, deferred, assessmentLedger, edgeAdjacency);
            }
        }

        discoveryClock.Stop();

        if (assessmentLedger is not null)
        {
            assessmentLedger["refinement/localFeatureCap"] = cap;
            assessmentLedger["refinement/featureFirstDiscoverySampleBudget"] = work.DiscoverySampleBudget;
            assessmentLedger["refinement/featureFirstDeferredSampleBudget"] = work.DeferredSampleBudget;
            assessmentLedger["refinement/featureFirstDiscoverySamples"] = work.DiscoverySamples;
            assessmentLedger["refinement/featureFirstCandidateSites"] = work.CandidateSites;
            assessmentLedger["refinement/featureFirstCandidatesDeferred"] = work.CandidatesDeferred;
            assessmentLedger["refinement/featureFirstDiscoveryKMin"] = work.DiscoveryKMin;
            assessmentLedger["refinement/featureFirstDiscoveryKMax"] = work.DiscoveryKMax;
        }

        var insertionClock = Stopwatch.StartNew();

        // PHASE 3 — commit repeatedly, always the highest measured benefit first: the area-weighted witness excess the
        // closure resolves per ACTUALLY added face, with each proposal's deepest local witness error beside it. The
        // pass headroom bounds the cap and ExplicitSolveInsertionBound keeps a pathological texture from spending all of
        // it. After a commit only the split triangle's demands are re-resolved into its children and re-measured; every
        // other demand keeps its measured values. When the proven demands run out, the deferred sites are evaluated
        // lazily in the same proxy order while the deferred sample budget lasts.
        demands.Sort(FeatureRefinerDemandEvaluator.CompareDemands);
        var refusalCounts = new Dictionary<FeatureRefinerSchedulerModels.DemandKey, int>();
        int deferredCursor = 0;
        int committed = 0;
        FeatureRefinerSchedulerModels.FeatureSchedulerStopReason stopReason;
        while (true)
        {
            if (committed >= cap)
            {
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localFeatureSkipped/capReached");
                stopReason = FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.HeadroomExhausted;
                break;
            }

            if (demands.Count == 0)
            {
                // DEFERRED POST-PASS: the sites the discovery bound could not afford are still alive. Each is now
                // evaluated exactly like a freshly discovered one; the post-pass stops on its own sample budget or when
                // the pool is empty, and both outcomes are typed.
                bool found = false;
                while (deferredCursor < deferred.Count && work.DeferredSamples < work.DeferredSampleBudget)
                {
                    FeatureRefinerSchedulerModels.PatchCandidateSite site = deferred[deferredCursor];
                    deferredCursor++;
                    work.DeferredSamples++;
                    if (FeatureRefinerPatchDiscovery.TryCreatePatchDemand(
                            site.PatchIndex, patches[site.PatchIndex], patchTriangles[site.PatchIndex], site,
                            tris, pos, uv, topoGroup, placement, processedField, neutral, height, documentTolerance,
                            sourceSampleProbe, insertedKeys, work, demands, assessmentLedger, edgeAdjacency))
                    {
                        found = true;
                        break;
                    }
                }

                if (found)
                {
                    demands.Sort(FeatureRefinerDemandEvaluator.CompareDemands);
                    continue;
                }

                stopReason = deferredCursor < deferred.Count && work.DeferredSamples >= work.DeferredSampleBudget
                    ? FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.DiscoveryBudgetReached
                    : FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.NoRemainingDemand;
                break;
            }

            FeatureRefinerSchedulerModels.LocalFeatureDemand demand = demands[0];
            demands.RemoveAt(0);
            work.Iterations++;
            if (work.Iterations > FeatureAwareAdaptiveRefiner.FeatureFirstIterationBound)
            {
                stopReason = FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.IterationBoundReached;
                break;
            }

            if (insertedKeys.Contains(demand.Key))
            {
                work.DedupeHits++;
                continue;
            }

            int globalIndex = demand.TriangleIndex;
            if (globalIndex < 0 || globalIndex >= tris.Count ||
                tris[globalIndex].V0 != demand.Candidate.Triangle.V0 ||
                tris[globalIndex].V1 != demand.Candidate.Triangle.V1 ||
                tris[globalIndex].V2 != demand.Candidate.Triangle.V2)
            {
                // The stable-slot contract failed: the index no longer names this triangle. Re-resolve the site
                // through the patch's own reverse index rather than replaying a stale demand.
                if (!FeatureRefinerDemandEvaluator.TryReevaluateDemand(
                        demand, tris, pos, uv, topoGroup, placement, processedField, neutral, height, documentTolerance,
                        sourceSampleProbe, patchTriangles, edgeAdjacency, work, assessmentLedger))
                {
                    refusalCounts.TryGetValue(demand.Key, out int staleRefusals);
                    refusalCounts[demand.Key] = staleRefusals + 1;
                    if (staleRefusals + 1 >= 2)
                    {
                        stopReason = FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.RepeatedRefusal;
                        break;
                    }
                }
                else
                {
                    demands.Add(demand);
                }

                demands.Sort(FeatureRefinerDemandEvaluator.CompareDemands);
                continue;
            }

            // CLOSURE: the full compatible closure is computed from the incremental edge relation before anything is
            // written, so the headroom charge, the benefit denominator and the T-junction/multi-side proof are the
            // closure's real numbers and not an assumed +2.
            if (!FeatureRefinerLocalInserter.TryPlanLocalClosure(
                    globalIndex, demand.Candidate, tris, pos, topoGroup, edgeAdjacency, documentTolerance,
                    out FeatureRefinerLocalInserter.LocalClosurePlan closure, out FeatureRefinerLocalInserter.LocalInsertionRejectReason closureReason))
            {
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localClosureRejected/" + closureReason);
                work.ClosureRejects++;
                refusalCounts.TryGetValue(demand.Key, out int closureRefusals);
                refusalCounts[demand.Key] = closureRefusals + 1;
                if (closureRefusals + 1 >= 2)
                {
                    stopReason = FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.RepeatedRefusal;
                    break;
                }

                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri splitParent = tris[globalIndex];
            int oldTriangleCount = tris.Count;
            if (!FeatureRefinerLocalInserter.TryInsertLocalizedFeature(
                    tris,
                    globalIndex,
                    demand.Candidate,
                    pos,
                    norm,
                    uv,
                    topoGroup,
                    placed,
                    ref nextTgGroup,
                    sourceSampleProbe,
                    documentTolerance,
                    triangleCeiling,
                    out _,
                    out FeatureRefinerLocalInserter.LocalInsertionRejectReason reason,
                    closure.DeltaFaces))
            {
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localFeatureSkipped/" + reason);
                refusalCounts.TryGetValue(demand.Key, out int refusals);
                refusalCounts[demand.Key] = refusals + 1;
                if (refusals + 1 >= 2)
                {
                    stopReason = FeatureRefinerSchedulerModels.FeatureSchedulerStopReason.RepeatedRefusal;
                    break;
                }

                continue;
            }

            insertedKeys.Add(demand.Key);
            committed++;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localFeatureInserted");

            // INDEX UPDATE: the split parent's entry is inherited by its first child; the other two children are
            // appended. No other triangle index moved, so no other patch entry and no other demand is invalidated.
            List<int> splitPatch = patchTriangles[demand.Patch];
            int slot = splitPatch.IndexOf(globalIndex);
            if (slot >= 0)
            {
                splitPatch[slot] = globalIndex;
            }
            else
            {
                splitPatch.Add(globalIndex);
            }

            splitPatch.Add(oldTriangleCount);
            splitPatch.Add(oldTriangleCount + 1);

            // CLOSURE COMMIT: the closure's actual added faces are charged, and the physical-edge relation is updated
            // for exactly the dirty region - the split slot is inherited by its first child (same three edges) and the
            // two appended children add theirs. No other entry is touched and no whole relation is rebuilt.
            work.ClosureFaces += closure.DeltaFaces;
            FeatureRefinerLocalInserter.RemovePhysicalEdges(edgeAdjacency, splitParent, topoGroup, globalIndex);
            FeatureRefinerLocalInserter.AddPhysicalEdges(edgeAdjacency, tris[globalIndex], topoGroup, globalIndex);
            FeatureRefinerLocalInserter.AddPhysicalEdges(edgeAdjacency, tris[oldTriangleCount], topoGroup, oldTriangleCount);
            FeatureRefinerLocalInserter.AddPhysicalEdges(edgeAdjacency, tris[oldTriangleCount + 1], topoGroup, oldTriangleCount + 1);

            // DEMAND LIFETIME: re-resolve exactly the demands the split triangle owned into its children and re-measure
            // their residuals against the updated displaced geometry. A demand below the tolerance now is satisfied
            // and is dropped; every other demand keeps waiting, whatever its rank.
            for (int d = demands.Count - 1; d >= 0; d--)
            {
                FeatureRefinerSchedulerModels.LocalFeatureDemand pending = demands[d];
                if (pending.TriangleIndex != globalIndex)
                {
                    continue;
                }

                if (!FeatureRefinerDemandEvaluator.TryReevaluateDemand(
                        pending, tris, pos, uv, topoGroup, placement, processedField, neutral, height, documentTolerance,
                        sourceSampleProbe, patchTriangles, edgeAdjacency, work, assessmentLedger))
                {
                    demands.RemoveAt(d);
                }
            }

            demands.Sort(FeatureRefinerDemandEvaluator.CompareDemands);
        }

        return FeatureRefinerPatchDiscovery.FinishFeatureScheduler(work, patches.Count, committed, stopReason, clock, discoveryClock, insertionClock, assessmentLedger);
    }
}

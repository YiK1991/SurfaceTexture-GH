using System;
using System.Collections.Generic;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Telemetry snapshot produced by <see cref="NativePlanarStreamAssembler"/> after streaming multi-patch assembly.</summary>
internal readonly record struct StreamingAssemblyMetrics(
    int PatchCount,
    int HaloSiteCount,
    int InteriorVertexCount,
    long EstimatedPeakUpperBytes,
    int BatchChunkSize);

/// <summary>
/// Wave 4A Slice 4A-2 bounded-memory streaming materializer for multi-patch exact-planar assemblies.
/// Pre-extracts and solves only shared crease/corner halo sites across patches, then materializes each patch's
/// interior vertices in <c>O(1)</c> scratch chunks via <see cref="SpatialDisplacementBatchEvaluator.EvaluateStreaming{TState}"/>
/// directly into the single output <see cref="Mesh"/> while immediately releasing per-patch buffers.
/// </summary>
internal static class NativePlanarStreamAssembler
{
    private const double SitePositionMatchMinTol = 1e-6;
    private const long HaloEntryBytesUpper = 96L;
    private const long PerPatchVertexTransientBytesUpper = 80L;
    private const long PerPatchFaceTransientBytesUpper = 36L;

    private static readonly SpatialDisplacementBatchEvaluator.ChunkFillDelegate<PatchInteriorStreamState> FillInteriorChunkDelegate = FillInteriorChunk;
    private static readonly SpatialDisplacementBatchEvaluator.ChunkConsumeDelegate<PatchInteriorStreamState> ConsumeInteriorChunkDelegate = ConsumeInteriorChunk;

    /// <summary>
    /// Computes a conservative upper bound for streaming multi-patch assembly peak memory and verifies
    /// both the 4M whole-item face cap and the <c>2x</c> admission headroom guard.
    /// </summary>
    internal static bool TryEstimateStreamingPeakUpperBytes(
        int patchCount, int totalVertices, int totalTriangles, int maxPatchVertices, int maxPatchTriangles,
        int haloSiteCount, int batchChunkSize, int textureWidth, int textureHeight,
        out long peakUpperBytes, out string? failureDetail,
        long? headroomBytesOverride = null, ISpatialDisplacementBatchBackend? batchBackend = null)
    {
        peakUpperBytes = 0;
        failureDetail = null;
        if (patchCount <= 0 || totalVertices < 3 || totalTriangles <= 0 ||
            maxPatchVertices < 0 || maxPatchTriangles < 0 || haloSiteCount < 0)
        {
            failureDetail = "Streaming peak memory admission received invalid non-positive mesh counts.";
            return false;
        }

        if (textureWidth <= 0 || textureHeight <= 0)
        {
            failureDetail = "Streaming peak memory admission requires positive texture dimensions.";
            return false;
        }

        if (totalTriangles > WholeItemTriangleBudget.DefaultWholeItemMaxTriangles)
        { failureDetail = string.Create(CultureInfo.InvariantCulture, $"Streaming multi-patch assembly triangle count ({totalTriangles:N0}) exceeds whole-item hard cap ({WholeItemTriangleBudget.DefaultWholeItemMaxTriangles:N0})."); return false; }

        int effectiveChunk = SpatialDisplacementBatchOptions.ClampChunkSize(batchChunkSize);
        long headroomBytes = headroomBytesOverride ?? DisplaceQuality.NativeAdmissionHeadroomBytes;
        if (headroomBytes <= 0) { failureDetail = "Streaming admission headroom must be positive."; return false; }

        try
        {
            long bytesPerVertex = checked(DisplaceQuality.NativePositionAndNormalBytesPerVertex + DisplaceQuality.NativeUvBytesPerVertex);
            long bytesPerFace = checked(
                DisplaceQuality.NativeTriangleFaceIndexBytes +
                DisplaceQuality.NativeFaceNormalBytesPerFace +
                DisplaceQuality.NativeFaceRelationBytesPerFace);
            long finalMeshUpper = checked(
                DisplaceQuality.NativeMeshTopologyFixedOverheadBytes +
                ((long)totalVertices * bytesPerVertex) +
                ((long)totalTriangles * bytesPerFace));
            long maxSinglePatchTransientUpper = checked(
                ((long)maxPatchVertices * PerPatchVertexTransientBytesUpper) +
                ((long)maxPatchTriangles * PerPatchFaceTransientBytesUpper));
            long haloTableUpper = checked((long)haloSiteCount * HaloEntryBytesUpper);
            ISpatialDisplacementBatchBackend effectiveBackend = batchBackend ?? SpatialDisplacementBatchEvaluator.ResolveBackend(totalVertices);
            long batchScratchUpper = effectiveBackend.EstimateScratchBytes(effectiveChunk, textureWidth, textureHeight);
            long peak = checked(finalMeshUpper + maxSinglePatchTransientUpper + haloTableUpper + batchScratchUpper);

            peakUpperBytes = peak;
            if (checked(peak * 2L) > headroomBytes)
            { failureDetail = string.Create(CultureInfo.InvariantCulture, $"Streaming multi-patch assembly peak upper bound ({peak:N0} B; 2x={checked(peak * 2L):N0} B) exceeds native admission headroom ({headroomBytes:N0} B)."); return false; }

            return true;
        }
        catch (OverflowException)
        {
            peakUpperBytes = 0;
            failureDetail = "Streaming multi-patch peak memory upper bound overflowed 64-bit integer range.";
            return false;
        }
    }

    /// <summary>
    /// Materializes a crease-synchronized multi-patch planar assembly into one watertight output <see cref="Mesh"/>
    /// using Halo pre-extraction + per-patch chunked streaming interior evaluation + immediate buffer release.
    /// </summary>
    internal static bool TryAssembleStreaming(
        AutoSpatialMappingDefinition spatial, FrozenMultiPlanarAssembly assembly,
        SpatialProjectionField field, TextureNeutral neutral, double height,
        List<(double X, double Y)>[] chartVertsByPatch, List<(int A, int B, int C)>[] trisByPatch,
        List<int>[] tagsByPatch, List<(int EdgeIndex, double S)?>[] stationsByPatch,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>[] segsByPatch,
        Dictionary<(int Lo, int Hi), int>[]? boundaryTriByEdgePerPatch,
        Dictionary<int, List<(int Lo, int Hi)>>[]? segsByChainPerPatch,
        double[]?[] orderedInteriorStationsByChain,
        out Mesh? assembledMesh, out int[] facePatchIds, out (int A, int B, int C)[] faceLocalTris,
        out Point2d[][] planeUvsByPatch, out bool[] faceIsCrease, out StreamingAssemblyMetrics metrics,
        out string? failureDetail, SpatialDisplacementBatchOptions? batchOptions = null,
        ISpatialDisplacementBatchBackend? batchBackend = null)
    {
        assembledMesh = null;
        facePatchIds = Array.Empty<int>();
        faceLocalTris = Array.Empty<(int, int, int)>();
        planeUvsByPatch = Array.Empty<Point2d[]>();
        faceIsCrease = Array.Empty<bool>();
        metrics = default;
        failureDetail = null;

        if (spatial is null || assembly is null || field is null ||
            chartVertsByPatch is null || trisByPatch is null || tagsByPatch is null ||
            stationsByPatch is null || segsByPatch is null || orderedInteriorStationsByChain is null ||
            !double.IsFinite(height))
        {
            failureDetail = "Invalid null or non-finite input supplied to NativePlanarStreamAssembler.";
            return false;
        }

        int patchCount = assembly.Patches.Length;
        if (patchCount == 0 || chartVertsByPatch.Length != patchCount || trisByPatch.Length != patchCount ||
            tagsByPatch.Length != patchCount || stationsByPatch.Length != patchCount || segsByPatch.Length != patchCount)
        {
            failureDetail = "Patch array lengths did not match FrozenMultiPlanarAssembly patch count.";
            return false;
        }

        SpatialProjectionPlacement placement = spatial.Placement;
        int effectiveChunkSize = SpatialDisplacementBatchOptions.ClampChunkSize(
            (batchOptions ?? SpatialDisplacementBatchOptions.Default).ChunkSize);
        var effectiveBatchOptions = new SpatialDisplacementBatchOptions(effectiveChunkSize);

        // Phase A: Halo pre-extraction & single deterministic miter solve.
        var haloConstraints = new Dictionary<CanonicalSiteKey, List<PatchSideConstraint>>();
        long totalTrisLong = 0;
        int totalReferencedInterior = 0, maxPatchVerts = 0, maxPatchTris = 0;

        for (int pid = 0; pid < patchCount; pid++)
        {
            FrozenMultiPlanarPatch patch = assembly.Patches[pid];
            List<(double X, double Y)> pVerts = chartVertsByPatch[pid];
            List<(int A, int B, int C)> pTris = trisByPatch[pid];
            List<int> pTags = tagsByPatch[pid];
            List<(int EdgeIndex, double S)?> pStations = stationsByPatch[pid];
            Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs = segsByPatch[pid];
            if (pVerts is null || pTris is null || pTags is null || pStations is null || pSegs is null ||
                pTags.Count != pVerts.Count || pStations.Count != pVerts.Count)
            {
                failureDetail = $"Patch {pid} buffers were null or inconsistent prior to streaming Phase A.";
                return false;
            }

            int vCount = pVerts.Count;
            if (vCount > maxPatchVerts) maxPatchVerts = vCount;
            if (pTris.Count > maxPatchTris) maxPatchTris = pTris.Count;
            checked { totalTrisLong += pTris.Count; }
            if (!TryMarkReferencedVertices(vCount, pTris, pid, out bool[] referenced, out failureDetail)) return false;

            (int ChainId, double S)?[] boundChainVertex = BuildBoundChainVertices(vCount, assembly, pStations, pSegs);
            for (int vi = 0; vi < vCount; vi++)
            {
                if (!referenced[vi]) continue;
                if (!TryClassifyVertex(placement, assembly, patch, orderedInteriorStationsByChain, pVerts[vi], pTags[vi], boundChainVertex[vi], pid, vi, out CanonicalSiteKey site, out Point3d p0, out Point2d _, out failureDetail)) return false;

                if (site.Kind == CanonicalSiteKind.Interior) { totalReferencedInterior++; continue; }

                double disp = 0.0;
                if (height != 0.0 && (!spatial.TryProject(p0.X, p0.Y, p0.Z, patch.Domain.Normal.X, patch.Domain.Normal.Y, patch.Domain.Normal.Z, out SpatialProjectionCoordinates coords) || !field.TryDisplacement(coords, neutral, height, out disp)))
                { failureDetail = $"Triplanar projection or displacement evaluation failed at halo patch {pid} vertex {vi}."; return false; }

                if (!p0.IsValid || !double.IsFinite(disp)) { failureDetail = $"Non-finite halo vertex evaluation on patch {pid} vertex {vi}."; return false; }

                if (!haloConstraints.TryGetValue(site, out List<PatchSideConstraint>? constraints))
                {
                    constraints = new List<PatchSideConstraint>(2);
                    haloConstraints.Add(site, constraints);
                }
                else if (constraints.Count > 0)
                {
                    double posTol = Math.Max(SitePositionMatchMinTol, 1e-6 * Math.Max(1.0, p0.DistanceTo(Point3d.Origin)));
                    if (constraints[0].BaseP0.DistanceTo(p0) > posTol) { failureDetail = $"Canonical halo site {site} base position mismatch ({constraints[0].BaseP0.DistanceTo(p0):E3})."; return false; }
                }

                constraints.Add(new PatchSideConstraint(pid, p0, patch.Domain.Normal, disp));
            }
        }

        if (totalTrisLong > WholeItemTriangleBudget.DefaultWholeItemMaxTriangles)
        { failureDetail = string.Create(CultureInfo.InvariantCulture, $"Streaming multi-patch assembly triangle count ({totalTrisLong:N0}) exceeds whole-item hard cap ({WholeItemTriangleBudget.DefaultWholeItemMaxTriangles:N0})."); return false; }

        int totalTris = checked((int)totalTrisLong);
        int haloCount = haloConstraints.Count;
        int expectedOutVertCount = haloCount + totalReferencedInterior;
        ISpatialDisplacementBatchBackend effectiveBackend = batchBackend ?? SpatialDisplacementBatchEvaluator.ResolveBackend(expectedOutVertCount);
        if (!TryEstimateStreamingPeakUpperBytes(patchCount, expectedOutVertCount, totalTris, maxPatchVerts, maxPatchTris, haloCount, effectiveChunkSize, field.ProcessedTexture.Width, field.ProcessedTexture.Height, out long peakUpperBytes, out failureDetail, batchBackend: effectiveBackend)) return false;

        var sortedHaloKeys = new List<CanonicalSiteKey>(haloCount);
        foreach (CanonicalSiteKey key in haloConstraints.Keys) sortedHaloKeys.Add(key);
        sortedHaloKeys.Sort(CompareCanonicalSiteKeys);

        var haloOutputVertexByKey = new Dictionary<CanonicalSiteKey, int>(haloCount);
        var haloIsCrease = new bool[haloCount];
        double maxAbsHeight = Math.Abs(height);

        var mesh = new Mesh();
        try
        {
            mesh.Vertices.UseDoublePrecisionVertices = true;
            for (int hi = 0; hi < haloCount; hi++)
            {
                CanonicalSiteKey key = sortedHaloKeys[hi];
                if (!SharedCreaseAssembler.TrySolveBoundarySiteDisplacedPosition(haloConstraints[key], maxAbsHeight, out Point3d displacedPt, out bool isCrease, out string? siteFailure))
                { failureDetail = siteFailure is null ? $"Failed halo boundary site {hi} resolution." : $"Halo boundary site {hi}: {siteFailure}"; return false; }

                haloIsCrease[hi] = isCrease;
                haloOutputVertexByKey.Add(key, hi);
                mesh.Vertices.Add(displacedPt.X, displacedPt.Y, displacedPt.Z);
            }

            haloConstraints.Clear();

            // Phase B: Sequential per-patch streaming materialization & immediate buffer release.
            var outPatchIds = new int[totalTris];
            var outLocalTris = new (int A, int B, int C)[totalTris];
            var outCreaseFlags = new bool[totalTris];
            var outPlaneUvsByPatch = new Point2d[patchCount][];
            int writeIdx = 0;

            for (int pid = 0; pid < patchCount; pid++)
            {
                FrozenMultiPlanarPatch patch = assembly.Patches[pid];
                List<(double X, double Y)> pVerts = chartVertsByPatch[pid];
                List<(int A, int B, int C)> pTris = trisByPatch[pid];
                List<int> pTags = tagsByPatch[pid];
                List<(int EdgeIndex, double S)?> pStations = stationsByPatch[pid];
                Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs = segsByPatch[pid];

                int vCount = pVerts.Count;
                if (!TryMarkReferencedVertices(vCount, pTris, pid, out bool[] referenced, out failureDetail)) return false;

                (int ChainId, double S)?[] boundChainVertex = BuildBoundChainVertices(vCount, assembly, pStations, pSegs);
                var basePts = new Point3d[vCount];
                var planeUvs = new Point2d[vCount];
                var localToGlobal = new int[vCount];
                Array.Fill(localToGlobal, -1);
                var interiorLocalIndices = new List<int>(vCount);

                for (int vi = 0; vi < vCount; vi++)
                {
                    if (!TryClassifyVertex(placement, assembly, patch, orderedInteriorStationsByChain, pVerts[vi], pTags[vi], boundChainVertex[vi], pid, vi, out CanonicalSiteKey site, out Point3d p0, out Point2d uv, out failureDetail)) return false;

                    if (!p0.IsValid || !double.IsFinite(uv.X) || !double.IsFinite(uv.Y)) { failureDetail = $"Non-finite base point or plane UV on patch {pid} vertex {vi}."; return false; }

                    basePts[vi] = p0;
                    planeUvs[vi] = uv;
                    if (!referenced[vi]) continue;

                    if (site.Kind == CanonicalSiteKind.Interior) interiorLocalIndices.Add(vi);
                    else if (!haloOutputVertexByKey.TryGetValue(site, out int haloVertexIdx)) { failureDetail = $"Patch {pid} vertex {vi} missed pre-extracted halo site {site}."; return false; }
                    else localToGlobal[vi] = haloVertexIdx;
                }

                if (interiorLocalIndices.Count > 0)
                {
                    if (height == 0.0)
                    {
                        for (int ii = 0; ii < interiorLocalIndices.Count; ii++)
                        {
                            int lv = interiorLocalIndices[ii];
                            Point3d pt = basePts[lv];
                            int gv = mesh.Vertices.Count;
                            mesh.Vertices.Add(pt.X, pt.Y, pt.Z);
                            localToGlobal[lv] = gv;
                        }
                    }
                    else
                    {
                        var streamState = new PatchInteriorStreamState(pid, patch.Domain.Normal, basePts, interiorLocalIndices, localToGlobal, mesh);
                        SpatialDisplacementBatchEvaluator.EvaluateStreaming(
                            interiorLocalIndices.Count, placement, field, neutral, height, streamState,
                            FillInteriorChunkDelegate, ConsumeInteriorChunkDelegate, effectiveBatchOptions, effectiveBackend);
                        if (streamState.FailureDetail is not null) { failureDetail = streamState.FailureDetail; return false; }
                    }
                }

                for (int ti = 0; ti < pTris.Count; ti++)
                {
                    (int a, int b, int c) = pTris[ti];
                    double dot = Vector3d.Multiply(Vector3d.CrossProduct(basePts[b] - basePts[a], basePts[c] - basePts[a]), patch.Domain.Normal);
                    if (!double.IsFinite(dot) || Math.Abs(dot) <= 1e-18) { failureDetail = $"Degenerate triangle {ti} on patch {pid} during streaming winding verification."; return false; }

                    (int la, int lb, int lc) = dot >= 0.0 ? (a, b, c) : (a, c, b);
                    int ga = localToGlobal[la], gb = localToGlobal[lb], gc = localToGlobal[lc];
                    if (ga < 0 || gb < 0 || gc < 0 || ga == gb || gb == gc || gc == ga) { failureDetail = $"Patch {pid} triangle {ti} collapsed or referenced an unmapped vertex."; return false; }

                    if (!HasNonZeroPoint3fArea(mesh, ga, gb, gc)) { failureDetail = $"Patch {pid} streaming triangle {ti} collapsed to zero area under world-space Point3f quantization."; return false; }

                    mesh.Faces.AddFace(ga, gb, gc);
                    outPatchIds[writeIdx] = pid;
                    outLocalTris[writeIdx] = (la, lb, lc);
                    outCreaseFlags[writeIdx] = IsHaloCrease(ga, haloIsCrease) || IsHaloCrease(gb, haloIsCrease) || IsHaloCrease(gc, haloIsCrease);
                    writeIdx++;
                }

                outPlaneUvsByPatch[pid] = planeUvs;
                chartVertsByPatch[pid] = null!;
                trisByPatch[pid] = null!;
                tagsByPatch[pid] = null!;
                stationsByPatch[pid] = null!;
                segsByPatch[pid] = null!;
                if (boundaryTriByEdgePerPatch is not null && pid < boundaryTriByEdgePerPatch.Length) boundaryTriByEdgePerPatch[pid] = null!;
                if (segsByChainPerPatch is not null && pid < segsByChainPerPatch.Length) segsByChainPerPatch[pid] = null!;
            }

            // Phase C: Single output mesh finalization & manifold/closure validation.
            mesh.FaceNormals.ComputeFaceNormals();
            mesh.Normals.ComputeNormals();
            if (!mesh.IsValid || mesh.Vertices.Count != expectedOutVertCount || mesh.Faces.Count != totalTris) { failureDetail = "Streaming assembled multi-patch mesh failed validity or vertex/face count checks."; return false; }

            if (!mesh.IsManifold(true, out bool isOriented, out bool _) || !isOriented) { failureDetail = "Streaming assembled multi-patch mesh failed manifold or consistent orientation check."; return false; }

            if (assembly.IsClosed && (!mesh.IsClosed || (mesh.GetNakedEdges()?.Length ?? 0) != 0)) { failureDetail = "Streaming assembled closed multi-patch mesh failed watertight closure or naked-edge check."; return false; }

            assembledMesh = mesh;
            facePatchIds = outPatchIds;
            faceLocalTris = outLocalTris;
            planeUvsByPatch = outPlaneUvsByPatch;
            faceIsCrease = outCreaseFlags;
            metrics = new StreamingAssemblyMetrics(patchCount, haloCount, totalReferencedInterior, peakUpperBytes, effectiveChunkSize);
            mesh = null!;
            return true;
        }
        finally
        {
            mesh?.Dispose();
        }
    }

    private static bool TryMarkReferencedVertices(
        int vCount, List<(int A, int B, int C)> tris, int pid, out bool[] referenced, out string? failureDetail)
    {
        referenced = new bool[vCount];
        failureDetail = null;
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            if ((uint)a >= (uint)vCount || (uint)b >= (uint)vCount || (uint)c >= (uint)vCount) { failureDetail = $"Patch {pid} triangle {ti} has out-of-range vertex index."; return false; }

            referenced[a] = true;
            referenced[b] = true;
            referenced[c] = true;
        }

        return true;
    }

    private static (int ChainId, double S)?[] BuildBoundChainVertices(
        int vCount, FrozenMultiPlanarAssembly assembly, List<(int EdgeIndex, double S)?> pStations,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs)
    {
        var boundChainVertex = new (int ChainId, double S)?[vCount];
        for (int vi = 0; vi < vCount; vi++)
        {
            if (pStations[vi] is { } st && assembly.EdgeChains[st.EdgeIndex].PatchB >= 0) boundChainVertex[vi] = st;
        }

        foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in pSegs)
        {
            int eid = kvp.Value.EdgeIndex;
            if (assembly.EdgeChains[eid].PatchB < 0) continue;
            boundChainVertex[kvp.Key.Lo] ??= (eid, kvp.Value.SLo);
            boundChainVertex[kvp.Key.Hi] ??= (eid, kvp.Value.SHi);
        }

        return boundChainVertex;
    }

    private static bool TryClassifyVertex(
        in SpatialProjectionPlacement placement, FrozenMultiPlanarAssembly assembly, FrozenMultiPlanarPatch patch,
        double[]?[] orderedInteriorStationsByChain, (double X, double Y) chartPt, int tag,
        (int ChainId, double S)? boundChain, int pid, int vi,
        out CanonicalSiteKey site, out Point3d p0, out Point2d uv, out string? failureDetail)
    {
        failureDetail = null;
        if (tag >= 0)
        {
            site = new CanonicalSiteKey(CanonicalSiteKind.SharedCorner, tag, 0);
            p0 = patch.Domain.WorldFromChart(placement, chartPt.X, chartPt.Y);
            uv = patch.Domain.PlaneUvFromChart(placement, chartPt.X, chartPt.Y);
            return true;
        }

        if (boundChain is { } cbv)
        {
            double[]? chainStations = orderedInteriorStationsByChain[cbv.ChainId];
            int orderedIdx = chainStations is null ? -1 : NativePlanarBoundaryChainGeometry.FindOrderedStationIndex(chainStations, cbv.S, 1e-11);
            if (chainStations is null || orderedIdx < 0)
            {
                site = default;
                p0 = Point3d.Unset;
                uv = Point2d.Unset;
                failureDetail = $"Shared chain {cbv.ChainId} on patch {pid} missed ordered station mapping at s={cbv.S:R}.";
                return false;
            }

            FrozenMultiPlanarEdgeChain ch = assembly.EdgeChains[cbv.ChainId];
            double exactS = chainStations[orderedIdx];
            site = new CanonicalSiteKey(CanonicalSiteKind.SharedEdgeStation, cbv.ChainId, orderedIdx);
            p0 = ch.StartWorld + (exactS * (ch.EndWorld - ch.StartWorld));
            Vector3d rel = p0 - patch.Domain.Origin;
            uv = new Point2d(Vector3d.Multiply(rel, patch.Domain.AxisU), Vector3d.Multiply(rel, patch.Domain.AxisV));
            return true;
        }

        site = new CanonicalSiteKey(CanonicalSiteKind.Interior, pid, vi);
        p0 = patch.Domain.WorldFromChart(placement, chartPt.X, chartPt.Y);
        uv = patch.Domain.PlaneUvFromChart(placement, chartPt.X, chartPt.Y);
        return true;
    }

    private static int CompareCanonicalSiteKeys(CanonicalSiteKey left, CanonicalSiteKey right)
    {
        int cmp = left.Kind.CompareTo(right.Kind);
        if (cmp != 0) return cmp;
        cmp = left.SourceId.CompareTo(right.SourceId);
        return cmp != 0 ? cmp : left.LocalIndex.CompareTo(right.LocalIndex);
    }

    private static bool IsHaloCrease(int gv, bool[] haloIsCrease) =>
        (uint)gv < (uint)haloIsCrease.Length && haloIsCrease[gv];

    private static bool HasNonZeroPoint3fArea(Mesh mesh, int ga, int gb, int gc)
    {
        Point3f pa32 = mesh.Vertices[ga], pb32 = mesh.Vertices[gb], pc32 = mesh.Vertices[gc];
        double ux32 = (double)pb32.X - pa32.X, uy32 = (double)pb32.Y - pa32.Y, uz32 = (double)pb32.Z - pa32.Z;
        double vx32 = (double)pc32.X - pa32.X, vy32 = (double)pc32.Y - pa32.Y, vz32 = (double)pc32.Z - pa32.Z;
        double cx32 = (uy32 * vz32) - (uz32 * vy32);
        double cy32 = (uz32 * vx32) - (ux32 * vz32);
        double cz32 = (ux32 * vy32) - (uy32 * vx32);
        double areaSq32 = (cx32 * cx32) + (cy32 * cy32) + (cz32 * cz32);
        return double.IsFinite(areaSq32) && areaSq32 != 0.0;
    }

    private static void FillInteriorChunk(PatchInteriorStreamState state, int offset, Span<SpatialGroupSampleInput> destination)
    {
        Vector3d normal = state.Normal;
        Point3d[] basePts = state.BasePts;
        List<int> interiorIndices = state.InteriorLocalIndices;
        for (int i = 0; i < destination.Length; i++)
        {
            Point3d p0 = basePts[interiorIndices[offset + i]];
            destination[i] = new SpatialGroupSampleInput(p0.X, p0.Y, p0.Z, normal.X, normal.Y, normal.Z);
        }
    }

    private static void ConsumeInteriorChunk(
        PatchInteriorStreamState state, int offset, ReadOnlySpan<double> displacement, ReadOnlySpan<SpatialBatchSampleStatus> status)
    {
        if (state.FailureDetail is not null) return;
        Vector3d normal = state.Normal;
        Point3d[] basePts = state.BasePts;
        List<int> interiorIndices = state.InteriorLocalIndices;
        int[] localToGlobal = state.LocalToGlobal;
        Mesh mesh = state.Mesh;
        for (int i = 0; i < status.Length; i++)
        {
            int lv = interiorIndices[offset + i];
            double disp = displacement[i];
            if (status[i] != SpatialBatchSampleStatus.Ok || !double.IsFinite(disp))
            {
                state.FailureDetail = $"Streaming interior displacement failed on patch {state.PatchId} vertex {lv} ({status[i]}).";
                return;
            }

            Point3d displacedPt = basePts[lv] + (normal * disp);
            if (!displacedPt.IsValid || !double.IsFinite(displacedPt.X) || !double.IsFinite(displacedPt.Y) || !double.IsFinite(displacedPt.Z))
            {
                state.FailureDetail = $"Computed streaming interior vertex on patch {state.PatchId} vertex {lv} is non-finite.";
                return;
            }

            int gv = mesh.Vertices.Count;
            mesh.Vertices.Add(displacedPt.X, displacedPt.Y, displacedPt.Z);
            localToGlobal[lv] = gv;
        }
    }

    private sealed class PatchInteriorStreamState
    {
        internal PatchInteriorStreamState(int patchId, Vector3d normal, Point3d[] basePts, List<int> interiorLocalIndices, int[] localToGlobal, Mesh mesh)
        {
            PatchId = patchId; Normal = normal; BasePts = basePts;
            InteriorLocalIndices = interiorLocalIndices; LocalToGlobal = localToGlobal; Mesh = mesh;
        }

        internal int PatchId { get; }
        internal Vector3d Normal { get; }
        internal Point3d[] BasePts { get; }
        internal List<int> InteriorLocalIndices { get; }
        internal int[] LocalToGlobal { get; }
        internal Mesh Mesh { get; }
        internal string? FailureDetail { get; set; }
    }
}

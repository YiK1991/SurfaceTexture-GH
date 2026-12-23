#pragma warning disable CS1591

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

internal readonly record struct PeriodicDensityProbeSpec(
    TextureField Field, SpatialProjectionPlacement Placement, TextureNeutral Neutral,
    double Height, double AllowanceModelUnits, DemandConstructionOptions? Options, DemandFieldIndex? PrecomputedIndex,
    CanonicalPeriodicMotifCache? MotifCache = null, bool EnablePostDrainSubCellPolish = false);

internal readonly record struct FaceTileSpanEstimate(double ActiveTileArea, long EstimatedPaddedTiles, bool IsRotated);

internal readonly record struct ScopedFaceDemandReservation(
    DemandConstructionOptions DemandOptions, DirectionalDemandOptions? DirectionalOptions,
    long ReservedRawTriangles, long ReservedEstimatedPayloadBytes);

/// <summary>
/// Solve-local whole-item triangle and pre-allocation raw-workspace budget ledger (S1-A, Ref 788).
/// Enforces A_actual &lt;= R_reserved and sum(R_live) &lt;= MaxLiveRawWorkspaceTriangles before per-face G2 allocation,
/// while keeping heuristic managed-array payload bytes distinct from OS physical free-RAM / process working-set guards.
/// </summary>
internal sealed class WholeItemTriangleBudget
{
    internal const int DefaultWholeItemMaxTriangles = WholeItemBudgetMath.DefaultWholeItemMaxTriangles;
    internal const int MinTrianglesPerFace = WholeItemBudgetMath.MinTrianglesPerFace;
    internal const int MinConstructibleTrianglesPerTile = WholeItemBudgetMath.MinConstructibleTrianglesPerTile;
    internal const int DefaultSingleTileLeafTriUpperBound = WholeItemBudgetMath.DefaultSingleTileLeafTriUpperBound;
    internal const long DefaultRawWorkspaceMultiplier = WholeItemBudgetMath.DefaultRawWorkspaceMultiplier;
    internal const long MaxSafeLiveRawWorkspaceTriangles = WholeItemBudgetMath.MaxSafeLiveRawWorkspaceTriangles;
    internal const long MaxLiveEstimatedRawPayloadBytes = WholeItemBudgetMath.MaxLiveEstimatedRawPayloadBytes;
    internal const long MinHostFreePhysicalMemoryBytes = WholeItemBudgetMath.MinHostFreePhysicalMemoryBytes;
    internal const long EstimatedBytesPerRawVertex = WholeItemBudgetMath.EstimatedBytesPerRawVertex;
    internal const long EstimatedBytesPerRawTriangle = WholeItemBudgetMath.EstimatedBytesPerRawTriangle;
    internal const long RotatedBoxClipMaxTrianglesPerSource = WholeItemBudgetMath.RotatedBoxClipMaxTrianglesPerSource;
    internal const double MaxAxisTileSpan = WholeItemBudgetMath.MaxAxisTileSpan;
    internal const double PeriodicTargetBudgetFactor = WholeItemBudgetMath.PeriodicTargetBudgetFactor;
    internal const string BudgetLimitedTag = "[BUDGET_LIMITED_NOT_FIDELITY_CERTIFIED]";
    internal const string BudgetLimitedDefaultNote =
        "Whole-item periodic motif resolution was proportionally clamped to stay within the 4,000,000-triangle resource budget.";

    private readonly List<FaceTileSpanEstimate> _faceSpans;
    private readonly long[] _reservedRawTrisByFace;
    private readonly long[] _liveRawTrisByFace;
    private readonly long[] _liveRawPayloadBytesByFace;
    private long _maxEstimatedPaddedTiles = 1L;
    private bool _isTrivialZeroDemand;

    private WholeItemTriangleBudget(int faceCount, int wholeItemMaxTriangles, int seamReserveTriangles, long maxLiveRawWorkspaceTriangles)
    {
        FaceCount = faceCount;
        WholeItemMaxTriangles = wholeItemMaxTriangles;
        SeamReserveTriangles = seamReserveTriangles;
        MaxCommittedBeforeSeamSync = wholeItemMaxTriangles - seamReserveTriangles;
        MaxLiveRawWorkspaceTriangles = maxLiveRawWorkspaceTriangles;
        _faceSpans = new List<FaceTileSpanEstimate>(faceCount);
        _reservedRawTrisByFace = new long[faceCount];
        _liveRawTrisByFace = new long[faceCount];
        _liveRawPayloadBytesByFace = new long[faceCount];
    }

    internal int FaceCount { get; }
    internal int WholeItemMaxTriangles { get; }
    internal int SeamReserveTriangles { get; }
    internal int MaxCommittedBeforeSeamSync { get; }
    internal long MaxLiveRawWorkspaceTriangles { get; }
    internal double TotalActiveTileArea { get; private set; }
    internal int UnitMotifTriangles { get; private set; }
    internal int TargetTrianglesPerTile { get; private set; }
    internal int CommittedTriangles { get; private set; }
    internal long LiveRawWorkspaceTriangles { get; private set; }
    internal long PeakLiveRawWorkspaceTriangles { get; private set; }
    internal long LiveEstimatedRawPayloadBytes { get; private set; }
    internal long PeakLiveEstimatedRawPayloadBytes { get; private set; }
    internal bool WasBudgetLimited { get; private set; }

    private static bool Fail(string detail, out string? failureDetail)
    {
        failureDetail = detail;
        return false;
    }

    internal static long ComputePlanarPolygonEulerTriangleFloor(int boundaryVertexCount, int holeCount, int interiorVertexCount = 0) =>
        WholeItemBudgetMath.ComputePlanarPolygonEulerTriangleFloor(boundaryVertexCount, holeCount, interiorVertexCount);

    internal static bool TryApportionTrianglesWebster(
        ReadOnlySpan<double> weights, ReadOnlySpan<int> floors, int totalBudget, Span<int> allocations, out string? failureDetail) =>
        WholeItemBudgetMath.TryApportionTrianglesWebster(weights, floors, totalBudget, allocations, out failureDetail);

    internal static int ComputeSeamReserveTriangles(int faceCount, int wholeItemMaxTriangles) =>
        WholeItemBudgetMath.ComputeSeamReserveTriangles(faceCount, wholeItemMaxTriangles);

    internal static long ComputeMaxLiveRawWorkspaceTriangles(int faceCount, int wholeItemMaxTriangles) =>
        WholeItemBudgetMath.ComputeMaxLiveRawWorkspaceTriangles(faceCount, wholeItemMaxTriangles);

    internal static long EstimateRawPayloadBytes(long vertexCount, long triangleCount) =>
        WholeItemBudgetMath.EstimateRawPayloadBytes(vertexCount, triangleCount);

    internal static long ComputeReservedRawUpperBound(int scopedMaxOutputTriangles, bool isRotated) =>
        isRotated
            ? checked((long)Math.Max(0, scopedMaxOutputTriangles) * RotatedBoxClipMaxTrianglesPerSource)
            : Math.Max(0, scopedMaxOutputTriangles);

    internal static int ComputeMaxAllowedOutputCap(int baseMaxOutputTriangles, long availRawTriangles, bool isRotated)
    {
        long rawCap = isRotated ? availRawTriangles / RotatedBoxClipMaxTrianglesPerSource : availRawTriangles;
        return rawCap < MinTrianglesPerFace ? 0 : (int)Math.Min(baseMaxOutputTriangles, rawCap);
    }

    internal static bool TryCreate(int faceCount, int wholeItemMaxTriangles, out WholeItemTriangleBudget? budget, out string? failureDetail)
    {
        budget = null;
        failureDetail = null;
        if (faceCount < 1 || wholeItemMaxTriangles < MinTrianglesPerFace)
            return Fail(FormattableString.Invariant($"Invalid whole-item triangle budget parameters (faces={faceCount}, maxTriangles={wholeItemMaxTriangles})."), out failureDetail);

        int seamReserve = ComputeSeamReserveTriangles(faceCount, wholeItemMaxTriangles);
        long irreducibleFloor = checked((long)faceCount * MinTrianglesPerFace);
        if (irreducibleFloor > wholeItemMaxTriangles - seamReserve)
            return Fail(FormattableString.Invariant(
                $"Whole-item triangle budget ({wholeItemMaxTriangles}) cannot accommodate irreducible multi-face topology ({faceCount} faces require >= {irreducibleFloor} triangles plus {seamReserve} seam reserve)."), out failureDetail);

        if (EstimateRawPayloadBytes(irreducibleFloor + (4L * faceCount), irreducibleFloor) > MaxLiveEstimatedRawPayloadBytes)
            return Fail(FormattableString.Invariant(
                $"Whole-item estimated raw payload ceiling ({MaxLiveEstimatedRawPayloadBytes:N0} bytes) cannot accommodate {faceCount} faces."), out failureDetail);

        budget = new WholeItemTriangleBudget(faceCount, wholeItemMaxTriangles, seamReserve, ComputeMaxLiveRawWorkspaceTriangles(faceCount, wholeItemMaxTriangles));
        return true;
    }

    internal bool TryRegisterFaceTileBounds(
        in SpatialProjectionPlacement placement,
        (double AMin, double AMax, double BMin, double BMax) bounds,
        out string? failureDetail)
    {
        failureDetail = null;
        if (!double.IsFinite(bounds.AMin) || !double.IsFinite(bounds.AMax) ||
            !double.IsFinite(bounds.BMin) || !double.IsFinite(bounds.BMax) ||
            bounds.AMax < bounds.AMin || bounds.BMax < bounds.BMin)
            return Fail("Non-finite or inverted planar face projection bounds rejected before tile demand allocation.", out failureDetail);

        (double u00, double v00) = TextureGeometryMapping.PhysicalToTile(placement, bounds.AMin, bounds.BMin);
        (double u10, double v10) = TextureGeometryMapping.PhysicalToTile(placement, bounds.AMax, bounds.BMin);
        (double u11, double v11) = TextureGeometryMapping.PhysicalToTile(placement, bounds.AMax, bounds.BMax);
        (double u01, double v01) = TextureGeometryMapping.PhysicalToTile(placement, bounds.AMin, bounds.BMax);
        if (!double.IsFinite(u00) || !double.IsFinite(v00) || !double.IsFinite(u10) || !double.IsFinite(v10) ||
            !double.IsFinite(u11) || !double.IsFinite(v11) || !double.IsFinite(u01) || !double.IsFinite(v01))
            return Fail("Non-finite tile-domain coordinates rejected before periodic span expansion.", out failureDetail);

        double uMin = Math.Min(Math.Min(u00, u10), Math.Min(u11, u01));
        double uMax = Math.Max(Math.Max(u00, u10), Math.Max(u11, u01));
        double vMin = Math.Min(Math.Min(v00, v10), Math.Min(v11, v01));
        double vMax = Math.Max(Math.Max(v00, v10), Math.Max(v11, v01));
        if ((uMax - uMin) > MaxAxisTileSpan || (vMax - vMin) > MaxAxisTileSpan)
            return Fail(FormattableString.Invariant(
                $"Planar face tile span ({uMax - uMin:G6} x {vMax - vMin:G6}) exceeds safe integer periodic indexing bound ({MaxAxisTileSpan:G3})."), out failureDetail);

        double faceTileArea = Math.Abs(((u10 - u00) * (v01 - v00)) - ((v10 - v00) * (u01 - u00)));
        double nextTotal = TotalActiveTileArea + faceTileArea;
        if (!double.IsFinite(faceTileArea) || !double.IsFinite(nextTotal))
            return Fail("Overflow in whole-item tile-domain area preflight.", out failureDetail);

        bool isRotated = placement.RotationRadians != 0.0;
        double padU = isRotated ? 1e-5 * (uMax - uMin) : 0.0;
        double padV = isRotated ? 1e-5 * (vMax - vMin) : 0.0;
        long spanU = Math.Max(1L, ((long)Math.Ceiling((uMax + padU) - 1e-12) - 1L) - (long)Math.Floor((uMin - padU) + 1e-12) + 1L);
        long spanV = Math.Max(1L, ((long)Math.Ceiling((vMax + padV) - 1e-12) - 1L) - (long)Math.Floor((vMin - padV) + 1e-12) + 1L);
        long estPadded = ((double)spanU * spanV) >= long.MaxValue / 2.0 ? long.MaxValue / 2L : spanU * spanV;

        TotalActiveTileArea = nextTotal;
        if (estPadded > _maxEstimatedPaddedTiles) _maxEstimatedPaddedTiles = estPadded;
        _faceSpans.Add(new FaceTileSpanEstimate(faceTileArea, estPadded, isRotated));
        return true;
    }

    internal bool TryConfigurePeriodicTileDensity(in PeriodicDensityProbeSpec spec, out int unitMotifTriangles, out string? failureDetail)
    {
        unitMotifTriangles = 0;
        failureDetail = null;
        if (spec.PrecomputedIndex is null || spec.Height == 0.0 || !(TotalActiveTileArea > 0.0))
        {
            _isTrivialZeroDemand = true;
            return true;
        }

        _isTrivialZeroDemand = false;
        DemandConstructionOptions resolved = spec.Options ?? DemandConstructionOptions.Default;
        int singleTileUpper = Math.Max(MinTrianglesPerFace, Math.Min(resolved.MaxOutputTriangles, DefaultSingleTileLeafTriUpperBound));
        if (TotalActiveTileArea <= 8.0 && ((double)singleTileUpper * TotalActiveTileArea) <= MaxCommittedBeforeSeamSync) return true;

        ReconciledDemandResult probe = RegionMeshReconciler.ConstructTileDomain(
            spec.Field, spec.Placement, spec.Neutral, spec.Height, spec.AllowanceModelUnits,
            0.0, 1.0, 0.0, 1.0, options: resolved, precomputedIndex: spec.PrecomputedIndex,
            canonicalMotifCache: spec.MotifCache, enablePostDrainSubCellPolish: spec.EnablePostDrainSubCellPolish);
        unitMotifTriangles = probe.Mesh.Triangles.Count;
        UnitMotifTriangles = Math.Max(1, unitMotifTriangles);

        int targetWholePeriodic = Math.Max(FaceCount * MinTrianglesPerFace, (int)Math.Floor(MaxCommittedBeforeSeamSync * PeriodicTargetBudgetFactor));
        double projected = (double)UnitMotifTriangles * TotalActiveTileArea;
        if (double.IsFinite(projected) && projected <= targetWholePeriodic)
        {
            TargetTrianglesPerTile = 0;
            return true;
        }

        double rawPerTile = Math.Floor(targetWholePeriodic / TotalActiveTileArea);
        if (!double.IsFinite(rawPerTile) || rawPerTile < MinConstructibleTrianglesPerTile)
        {
            failureDetail = FormattableString.Invariant(
                $"Whole-item triangle budget ({WholeItemMaxTriangles:N0}) cannot construct periodic texture across {TotalActiveTileArea:F2} active tiles (< {MinConstructibleTrianglesPerTile} triangles/tile available; unit motif={UnitMotifTriangles:N0}).");
            return false;
        }

        TargetTrianglesPerTile = (int)Math.Min(resolved.MaxOutputTriangles, (long)rawPerTile);
        WasBudgetLimited = true;
        return true;
    }

    private (long MinFloorAfter, long MinBytesAfter, long AvailFinal, long EffAvailRaw) ComputeWorkspaceHeadroomAfter(int faceIndex)
    {
        int remAfter = FaceCount - 1 - faceIndex;
        long minFloorAfter = checked((long)remAfter * MinTrianglesPerFace);
        long minBytesAfter = EstimateRawPayloadBytes(minFloorAfter + (4L * remAfter), minFloorAfter);
        long availFinal = (long)MaxCommittedBeforeSeamSync - CommittedTriangles - minFloorAfter;
        long availRawTris = MaxLiveRawWorkspaceTriangles - LiveRawWorkspaceTriangles - minFloorAfter;
        long availRawBytes = MaxLiveEstimatedRawPayloadBytes - LiveEstimatedRawPayloadBytes - minBytesAfter;
        long fixedVertBytes = 4L * EstimatedBytesPerRawVertex;
        long maxTrisByBytes = availRawBytes <= fixedVertBytes
            ? 0L
            : (availRawBytes - fixedVertBytes) / (EstimatedBytesPerRawVertex + EstimatedBytesPerRawTriangle);
        return (minFloorAfter, minBytesAfter, availFinal, Math.Min(availRawTris, maxTrisByBytes));
    }

    internal bool TryBeginFaceRawWorkspace(
        int faceIndex,
        DemandConstructionOptions baseOptions,
        out ScopedFaceDemandReservation reservation,
        out string? failureDetail,
        long minRawTriangleReservation = 0L)
    {
        reservation = default;
        failureDetail = null;
        if ((uint)faceIndex >= (uint)FaceCount)
            return Fail(FormattableString.Invariant($"Out-of-range planar face index {faceIndex} (faceCount={FaceCount})."), out failureDetail);

        ReleaseFaceRawWorkspace(faceIndex);
        (_, _, long availFinal, long effAvailRaw) = ComputeWorkspaceHeadroomAfter(faceIndex);
        long reqFloor = Math.Max(MinTrianglesPerFace, minRawTriangleReservation);
        if (availFinal < MinTrianglesPerFace || effAvailRaw < reqFloor)
            return Fail(FormattableString.Invariant(
                $"Whole-item budget exhausted before face {faceIndex} allocation (availFinal={availFinal:N0}, availRawTris={effAvailRaw:N0}, reqRawFloor={reqFloor:N0}, liveRawTris={LiveRawWorkspaceTriangles:N0}/{MaxLiveRawWorkspaceTriangles:N0})."), out failureDetail);

        FaceTileSpanEstimate span = faceIndex < _faceSpans.Count ? _faceSpans[faceIndex] : new FaceTileSpanEstimate(1.0, 1L, false);
        if (!TryBuildScopedReservation(baseOptions, span, (availFinal, effAvailRaw, reqFloor), out reservation, out failureDetail)) return false;

        _reservedRawTrisByFace[faceIndex] = reservation.ReservedRawTriangles;
        ApplyFaceRawWorkspaceDelta(faceIndex, reservation.ReservedRawTriangles, reservation.ReservedEstimatedPayloadBytes);
        return true;
    }

    private bool TryBuildScopedReservation(
        DemandConstructionOptions baseOptions,
        FaceTileSpanEstimate span,
        (long AvailFinal, long AvailRaw, long ReqFloor) limits,
        out ScopedFaceDemandReservation reservation,
        out string? failureDetail)
    {
        if (TargetTrianglesPerTile > 0) return TryBuildPeriodicReservation(baseOptions, span, limits, out reservation, out failureDetail);

        reservation = default;
        failureDetail = null;
        if (_isTrivialZeroDemand)
        {
            int trivialCap = Math.Min(baseOptions.MaxOutputTriangles, MinTrianglesPerFace);
            long trivialRes = Math.Max(limits.ReqFloor, ComputeReservedRawUpperBound(trivialCap, span.IsRotated));
            if (trivialCap < MinTrianglesPerFace || trivialRes > limits.AvailRaw)
                return Fail("Insufficient raw workspace for trivial flat planar face reservation.", out failureDetail);

            DemandConstructionOptions trivialOpts = baseOptions with { MaxOutputTriangles = trivialCap, MaxLeafRegions = 1 };
            reservation = CreateReservation(trivialOpts, CreateScopedDirectionalOptions(baseOptions, trivialCap, 1), trivialRes);
            return true;
        }

        int maxAllowedCap = ComputeMaxAllowedOutputCap(baseOptions.MaxOutputTriangles, limits.AvailRaw, span.IsRotated);
        if (maxAllowedCap < MinTrianglesPerFace)
            return Fail(FormattableString.Invariant(
                $"Whole-item raw workspace budget ({MaxLiveRawWorkspaceTriangles:N0}) cannot accommodate face pre-allocation ceiling (availRaw={limits.AvailRaw:N0})."), out failureDetail);

        DemandConstructionOptions scoped = baseOptions;
        DirectionalDemandOptions? scopedDir = null;
        if (maxAllowedCap < baseOptions.MaxOutputTriangles)
        {
            int structLeaf = Math.Min(baseOptions.MaxLeafRegions, Math.Max(1, maxAllowedCap / 8));
            int dirLeaf = Math.Min(DirectionalDemandOptions.Default.MaxLeafRegions - 1, Math.Max(2, maxAllowedCap));
            scoped = baseOptions with { MaxOutputTriangles = maxAllowedCap, MaxLeafRegions = structLeaf };
            scopedDir = CreateScopedDirectionalOptions(baseOptions, maxAllowedCap, dirLeaf);
        }

        long resTris = Math.Max(limits.ReqFloor, ComputeReservedRawUpperBound(scoped.MaxOutputTriangles, span.IsRotated));
        if (resTris > limits.AvailRaw)
            return Fail(FormattableString.Invariant(
                $"Face pre-allocation reservation ({resTris:N0} triangles) exceeds remaining raw workspace ({limits.AvailRaw:N0})."), out failureDetail);

        reservation = CreateReservation(scoped, scopedDir, resTris);
        return true;
    }

    private bool TryBuildPeriodicReservation(
        DemandConstructionOptions baseOptions,
        FaceTileSpanEstimate span,
        (long AvailFinal, long AvailRaw, long ReqFloor) limits,
        out ScopedFaceDemandReservation reservation,
        out string? failureDetail)
    {
        reservation = default;
        failureDetail = null;
        WasBudgetLimited = true;
        double effActive = Math.Max(1.0, span.ActiveTileArea);
        int effPerTile = (double)TargetTrianglesPerTile * effActive > limits.AvailFinal
            ? Math.Max(MinTrianglesPerFace, (int)Math.Floor(limits.AvailFinal / effActive))
            : TargetTrianglesPerTile;

        int maxFaceCap = Math.Min(MaxCommittedBeforeSeamSync, ComputeMaxAllowedOutputCap(baseOptions.MaxOutputTriangles, limits.AvailRaw, span.IsRotated));
        if (maxFaceCap < MinTrianglesPerFace)
            return Fail(FormattableString.Invariant(
                $"Whole-item raw workspace budget ({MaxLiveRawWorkspaceTriangles:N0} triangles) exhausted before periodic face construction (availRaw={limits.AvailRaw:N0})."), out failureDetail);

        double uniformDesired = (double)effPerTile * Math.Max(1L, _maxEstimatedPaddedTiles);
        int periodicCap;
        int tileBudget = effPerTile;
        if (uniformDesired <= maxFaceCap)
        {
            periodicCap = Math.Max(MinTrianglesPerFace, (int)Math.Ceiling(uniformDesired));
        }
        else
        {
            long facePadded = Math.Max(1L, span.EstimatedPaddedTiles);
            double faceDesired = (double)effPerTile * facePadded;
            periodicCap = faceDesired >= maxFaceCap ? maxFaceCap : Math.Max(MinTrianglesPerFace, (int)Math.Ceiling(faceDesired));
            long perPadded = periodicCap / facePadded;
            if (perPadded < MinConstructibleTrianglesPerTile)
                return Fail(FormattableString.Invariant(
                    $"Face periodic padded cap ({periodicCap:N0} across {facePadded:N0} padded tiles) leaves < {MinConstructibleTrianglesPerTile} triangles/tile."), out failureDetail);

            if (perPadded < tileBudget) tileBudget = (int)perPadded;
        }

        long resTris = Math.Max(limits.ReqFloor, ComputeReservedRawUpperBound(periodicCap, span.IsRotated));
        if (resTris > limits.AvailRaw)
            return Fail(FormattableString.Invariant(
                $"Periodic padded pre-allocation reservation ({resTris:N0} triangles) exceeds remaining raw workspace ({limits.AvailRaw:N0})."), out failureDetail);

        int structLeafCap = Math.Min(baseOptions.MaxLeafRegions, Math.Max(2, tileBudget / 2));
        int dirLeafCap = Math.Min(DirectionalDemandOptions.Default.MaxLeafRegions - 1, Math.Max(2, tileBudget));
        DemandConstructionOptions scoped = baseOptions with { MaxOutputTriangles = periodicCap, MaxLeafRegions = structLeafCap };
        reservation = CreateReservation(scoped, CreateScopedDirectionalOptions(baseOptions, periodicCap, dirLeafCap), resTris);
        return true;
    }

    private static ScopedFaceDemandReservation CreateReservation(
        DemandConstructionOptions scoped,
        DirectionalDemandOptions? dir,
        long resTris) =>
        new(scoped, dir, resTris, EstimateRawPayloadBytes(resTris + 4L, resTris));

    private static DirectionalDemandOptions CreateScopedDirectionalOptions(
        DemandConstructionOptions baseOptions,
        int maxOutputTriangles,
        int maxLeafRegions) =>
        DirectionalDemandOptions.Default with
        {
            RelativeFeatureAllowanceFraction = baseOptions.RelativeFeatureAllowanceFraction,
            MinSubTexelSpan = baseOptions.MinSubTexelSpan,
            MaxLeafRegions = maxLeafRegions,
            MaxOutputTriangles = maxOutputTriangles,
            MaxResidualRefinementOps = baseOptions.MaxResidualRefinementOps,
        };

    internal bool TryCommitFaceRawWorkspace(int faceIndex, int actualRawVertices, int actualRawTriangles, out string? failureDetail)
    {
        failureDetail = null;
        if ((uint)faceIndex >= (uint)FaceCount || actualRawVertices < 0 || actualRawTriangles < 0)
            return Fail(FormattableString.Invariant($"Invalid planar face raw workspace commit on face {faceIndex}."), out failureDetail);

        long reservedTris = _reservedRawTrisByFace[faceIndex];
        if (reservedTris <= 0L)
            return Fail(FormattableString.Invariant($"Face {faceIndex} raw workspace committed without active pre-allocation reservation."), out failureDetail);

        if (actualRawTriangles > reservedTris)
            return Fail(FormattableString.Invariant(
                $"Face {faceIndex} raw demand allocation ({actualRawTriangles:N0} triangles) exceeded pre-allocation reservation ({reservedTris:N0} triangles)."), out failureDetail);

        ApplyFaceRawWorkspaceDelta(faceIndex, actualRawTriangles, EstimateRawPayloadBytes(actualRawVertices, actualRawTriangles));
        (long minFloorAfter, long minBytesAfter, _, _) = ComputeWorkspaceHeadroomAfter(faceIndex);
        if (checked(LiveRawWorkspaceTriangles + minFloorAfter) > MaxLiveRawWorkspaceTriangles ||
            checked(LiveEstimatedRawPayloadBytes + minBytesAfter) > MaxLiveEstimatedRawPayloadBytes)
            return Fail(FormattableString.Invariant(
                $"Whole-item live raw workspace ({LiveRawWorkspaceTriangles:N0} triangles / {LiveEstimatedRawPayloadBytes:N0} estimated bytes) exceeded ceiling."), out failureDetail);

        return true;
    }

    internal void ReleaseFaceRawWorkspace(int faceIndex)
    {
        if ((uint)faceIndex >= (uint)FaceCount) return;
        _reservedRawTrisByFace[faceIndex] = 0L;
        ApplyFaceRawWorkspaceDelta(faceIndex, 0L, 0L);
    }

    internal void ReleaseAllRawWorkspace()
    {
        for (int i = 0; i < FaceCount; i++) ReleaseFaceRawWorkspace(i);
    }

    private void ApplyFaceRawWorkspaceDelta(int faceIndex, long newTris, long newBytes)
    {
        long prevTris = _liveRawTrisByFace[faceIndex];
        long prevBytes = _liveRawPayloadBytesByFace[faceIndex];
        _liveRawTrisByFace[faceIndex] = newTris;
        _liveRawPayloadBytesByFace[faceIndex] = newBytes;
        LiveRawWorkspaceTriangles = checked(LiveRawWorkspaceTriangles - prevTris + newTris);
        LiveEstimatedRawPayloadBytes = checked(LiveEstimatedRawPayloadBytes - prevBytes + newBytes);
        if (LiveRawWorkspaceTriangles > PeakLiveRawWorkspaceTriangles) PeakLiveRawWorkspaceTriangles = LiveRawWorkspaceTriangles;
        if (LiveEstimatedRawPayloadBytes > PeakLiveEstimatedRawPayloadBytes) PeakLiveEstimatedRawPayloadBytes = LiveEstimatedRawPayloadBytes;
    }

    internal void NoteFaceDemandOutcome(
        ReconciledDemandResult reconciled,
        DemandConstructionOptions baseOptions,
        DemandConstructionOptions scopedOptions)
    {
        if (_isTrivialZeroDemand || WasBudgetLimited || scopedOptions.MaxOutputTriangles >= baseOptions.MaxOutputTriangles) return;
        DemandMeshMetrics m = reconciled.Mesh.Metrics;
        if ((m.TinStop & TinStopReason.TriangleLimit) != 0 ||
            m.UncertifiedRegionCount > 0 ||
            reconciled.Mesh.Triangles.Count + 4 >= scopedOptions.MaxOutputTriangles)
        {
            WasBudgetLimited = true;
        }
    }

    internal bool TryCommitFaceTriangles(int faceTriangles, int remainingFacesAfterCurrent, out string? failureDetail)
    {
        failureDetail = null;
        if (faceTriangles < 1)
            return Fail("Clipped planar face produced zero triangles.", out failureDetail);

        long nextCommitted = checked((long)CommittedTriangles + faceTriangles);
        long reserveAfter = checked((long)Math.Max(0, remainingFacesAfterCurrent) * MinTrianglesPerFace);
        if (checked(nextCommitted + reserveAfter) > MaxCommittedBeforeSeamSync || nextCommitted > WholeItemMaxTriangles)
            return Fail(FormattableString.Invariant(
                $"Whole-item triangle budget ({WholeItemMaxTriangles:N0}) exceeded after face clipping (committed={nextCommitted:N0}, reserved={reserveAfter + SeamReserveTriangles:N0})."), out failureDetail);

        CommittedTriangles = (int)nextCommitted;
        return true;
    }

    internal int ComputeTiltedFaceTriangleCap(int currentFaceTriangles, int remainingFacesIncludingCurrent, int requestedGlobalTiltedCap)
    {
        int effectiveGlobalCap = Math.Min(Math.Max(MinTrianglesPerFace, requestedGlobalTiltedCap), MaxCommittedBeforeSeamSync);
        long totalAllowedDelta = Math.Max(0L, (long)effectiveGlobalCap - CommittedTriangles);
        int shareDelta = (int)Math.Min(int.MaxValue - currentFaceTriangles, totalAllowedDelta / Math.Max(1, remainingFacesIncludingCurrent));
        return currentFaceTriangles + shareDelta;
    }

    internal void NoteTiltedFaceOutcome(int uncertifiedTriangles, int finalFaceTriangles, int maxTrisPerTiltedFace)
    {
        if (uncertifiedTriangles > 0 && finalFaceTriangles >= maxTrisPerTiltedFace) WasBudgetLimited = true;
    }

    internal bool TryAdjustCommittedTriangles(int deltaTriangles, out string? failureDetail)
    {
        failureDetail = null;
        long nextCommitted = checked((long)CommittedTriangles + deltaTriangles);
        if (nextCommitted < 0 || nextCommitted > MaxCommittedBeforeSeamSync)
            return Fail(FormattableString.Invariant(
                $"Whole-item triangle budget ({WholeItemMaxTriangles:N0}) exceeded during tilted refinement (committed={nextCommitted:N0} > pre-seam limit {MaxCommittedBeforeSeamSync:N0})."), out failureDetail);

        CommittedTriangles = (int)nextCommitted;
        return true;
    }

    internal static int SumTriangles(List<(int A, int B, int C)>[] trisByPart)
    {
        long sum = 0;
        for (int i = 0; i < trisByPart.Length; i++)
        {
            if (trisByPart[i] is { } list) sum += list.Count;
        }

        return sum > int.MaxValue ? int.MaxValue : (int)sum;
    }

    internal static bool CanSplitSeamTriangles(int currentTotalTriangles, int additionalTriangles, int wholeItemMaxTriangles) =>
        additionalTriangles >= 0 && ((long)currentTotalTriangles + additionalTriangles) <= wholeItemMaxTriangles;

    internal static bool TryComputeManualRefinementCap(
        int currentTriangles,
        long requestedMaxTriangles,
        int wholeItemMaxTriangles,
        out int effectiveCap,
        out string? failureDetail)
    {
        effectiveCap = 0;
        failureDetail = null;
        if (currentTriangles > wholeItemMaxTriangles)
            return Fail(FormattableString.Invariant(
                $"Pre-refinement Mesh ({currentTriangles:N0} triangles) already exceeds whole-item triangle budget ({wholeItemMaxTriangles:N0})."), out failureDetail);

        effectiveCap = (int)Math.Clamp(requestedMaxTriangles, currentTriangles, wholeItemMaxTriangles);
        return true;
    }

    internal static bool ValidateFinalMeshFaceCount(Mesh mesh, int wholeItemMaxTriangles, out string? failureDetail)
    {
        failureDetail = null;
        if (mesh.Faces.Count <= wholeItemMaxTriangles) return true;
        failureDetail = FormattableString.Invariant(
            $"Assembled whole-item Mesh ({mesh.Faces.Count:N0} triangles) exceeds hard triangle budget ({wholeItemMaxTriangles:N0}).");
        return false;
    }

    internal static string AppendBudgetLimitedLimitation(string? existingLimitation, string? note = null)
    {
        string body = string.IsNullOrWhiteSpace(existingLimitation)
            ? (string.IsNullOrWhiteSpace(note) ? BudgetLimitedDefaultNote : note)
            : (string.IsNullOrWhiteSpace(note) ? existingLimitation : existingLimitation + " " + note);
        return body.Contains(BudgetLimitedTag, StringComparison.Ordinal) ? body : body + " " + BudgetLimitedTag;
    }

    internal static bool TryQueryHostMemoryStatus(out long workingSetBytes, out long peakWorkingSetBytes, out long availablePhysicalBytes)
    {
        using Process proc = Process.GetCurrentProcess();
        workingSetBytes = proc.WorkingSet64;
        peakWorkingSetBytes = proc.PeakWorkingSet64;
        availablePhysicalBytes = 0L;
        MemoryStatusEx status = new() { Length = (uint)Marshal.SizeOf(typeof(MemoryStatusEx)) };
        if (!GlobalMemoryStatusEx(ref status) || status.AvailPhys == 0UL) return false;
        availablePhysicalBytes = status.AvailPhys > (ulong)long.MaxValue ? long.MaxValue : (long)status.AvailPhys;
        return true;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct MemoryStatusEx
    {
        internal uint Length, MemoryLoad;
        internal ulong TotalPhys, AvailPhys, TotalPageFile, AvailPageFile, TotalVirtual, AvailVirtual, AvailExtendedVirtual;
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GlobalMemoryStatusEx(ref MemoryStatusEx buffer);
}

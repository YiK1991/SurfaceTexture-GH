using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;


/// <summary>
/// Wave 2 C2-Pilot constructor coupling <see cref="CylinderMappingFrame"/> isometric coordinates
/// <c>(s = R * theta, z)</c> with <see cref="RegionMeshReconciler"/> 2D demand meshes, curvature-budget
/// circumferential slab slicing, seam station matching, Float32 micro-edge collapse, and seam-aware 3D lifting.
/// </summary>
internal static class CylinderDemandMesh
{
    internal const double TwoPi = 2.0 * Math.PI;
    internal const int MinSeamJumpSampleCount = 128;

    internal readonly record struct LiftedPoint(
        double Px,
        double Py,
        double Pz,
        double BaseX,
        double BaseY,
        double BaseZ,
        double Nx,
        double Ny,
        double Nz,
        double Displacement,
        CylinderUnrolledCoordinates Coordinates);

    /// <summary>
    /// Constructs a cylinder surface displacement mesh directly from an analytical <see cref="CylinderMappingFrame"/>
    /// and a processed <see cref="TextureField"/> without mutating <c>D(q)</c> or growing uniform grids.
    /// </summary>
    internal static CylinderDemandMeshResult Construct(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double? axialStartMm = null,
        double? axialEndMm = null,
        double? thetaStart = null,
        double? thetaEnd = null,
        bool inwardNormal = false,
        CylinderDemandOptions? options = null)
    {
        UnwrappedBuildState state = CylinderUnwrappedBuilder.ConstructUnwrappedCore(
            frame,
            processedField,
            neutral,
            height,
            errorAllowanceMm,
            axialStartMm,
            axialEndMm,
            thetaStart,
            thetaEnd,
            inwardNormal,
            options);

        double actualMaxDeltaTheta = ComputeMaxDeltaTheta(state.LiftedPoints, state.Tris2D);
        double worstChordSag = state.EffectiveRadius * (1.0 - Math.Cos(0.5 * actualMaxDeltaTheta));

        // Measure closed-seam continuity honestly across all seam stations and >=128 uniform seam samples.
        CylinderSeamAssessment seamAssessment = frame.AssessSeam(state.ResolvedOptions.SeamTolerance);
        int seamStationCount = 0;
        double seamDispJumpMaxMm = 0.0;
        double seamPosJumpMaxMm = 0.0;
        bool seamWelded = false;

        var leftSeamVerts = new List<(double Z, int Idx)>();
        var rightSeamVerts = new List<(double Z, int Idx)>();
        if (state.IsFullClosed)
        {
            for (int i = 0; i < state.Coords2D.Count; i++)
            {
                if (state.Coords2D[i].S == state.SMin)
                {
                    leftSeamVerts.Add((state.Coords2D[i].Z, i));
                }
                else if (state.Coords2D[i].S == state.SMax)
                {
                    rightSeamVerts.Add((state.Coords2D[i].Z, i));
                }
            }

            leftSeamVerts.Sort(static (a, b) => a.Z.CompareTo(b.Z));
            rightSeamVerts.Sort(static (a, b) => a.Z.CompareTo(b.Z));
            seamStationCount = state.ManualSplitCount > 0 ? leftSeamVerts.Count : (state.SeamZs?.Length ?? leftSeamVerts.Count);

            int matchedStations = Math.Min(leftSeamVerts.Count, rightSeamVerts.Count);
            for (int i = 0; i < matchedStations; i++)
            {
                LiftedPoint lp = state.LiftedPoints[leftSeamVerts[i].Idx];
                LiftedPoint rp = state.LiftedPoints[rightSeamVerts[i].Idx];
                double dJump = Math.Abs(rp.Displacement - lp.Displacement);
                double pJump = Distance3D(lp.Px, lp.Py, lp.Pz, rp.Px, rp.Py, rp.Pz);
                if (dJump > seamDispJumpMaxMm) seamDispJumpMaxMm = dJump;
                if (pJump > seamPosJumpMaxMm) seamPosJumpMaxMm = pJump;
            }

            for (int i = 0; i <= MinSeamJumpSampleCount; i++)
            {
                double t = i / (double)MinSeamJumpSampleCount;
                double zSample = state.ResolvedAxialStart + ((state.ResolvedAxialEnd - state.ResolvedAxialStart) * t);
                LiftedPoint ls = CylinderSurfaceLifter.LiftVertex2D(
                    frame, processedField, neutral, height, inwardNormal,
                    state.ResolvedThetaStart, state.ResolvedThetaEnd, isFullClosed: true,
                    state.SMin, state.SMax, state.SMin, zSample);
                LiftedPoint rs = CylinderSurfaceLifter.LiftVertex2D(
                    frame, processedField, neutral, height, inwardNormal,
                    state.ResolvedThetaStart, state.ResolvedThetaEnd, isFullClosed: true,
                    state.SMin, state.SMax, state.SMax, zSample);
                double dJump = Math.Abs(rs.Displacement - ls.Displacement);
                double pJump = Distance3D(ls.Px, ls.Py, ls.Pz, rs.Px, rs.Py, rs.Pz);
                if (dJump > seamDispJumpMaxMm) seamDispJumpMaxMm = dJump;
                if (pJump > seamPosJumpMaxMm) seamPosJumpMaxMm = pJump;
            }
        }

        // Build final vertex and triangle lists; closed circumferences route through single-authority CylinderSeamClosure.
        var finalVertices = new List<CylinderDemandVertex>(state.Coords2D.Count);
        var finalTriangles = new List<CylinderDemandTriangle>(state.Tris2D.Count);

        if (state.IsFullClosed)
        {
            double seamZMatchTol = Math.Max(state.SnapEpsZ, 1e-9);
            double seamWeldEps = Math.Max(1e-9, state.EffectiveRadius * 1e-12);
            int stepWallTris = CylinderSeamClosure.AppendClosedCircumferenceMesh(
                state.Coords2D,
                state.Tris2D,
                state.LiftedPoints,
                leftSeamVerts,
                rightSeamVerts,
                state.SMin,
                state.SMax,
                forceWeldAll: seamAssessment.Mode == CylinderSeamMode.Commensurate,
                seamZMatchTol,
                seamWeldEps,
                inwardNormal,
                finalVertices,
                finalTriangles);
            seamWelded = stepWallTris == 0;
        }
        else
        {
            for (int i = 0; i < state.Coords2D.Count; i++)
            {
                LiftedPoint lp = state.LiftedPoints[i];
                bool onSeam = state.IsFullClosed && (state.Coords2D[i].S == state.SMin || state.Coords2D[i].S == state.SMax);
                finalVertices.Add(ToDemandVertex(lp, onSeam));
            }

            for (int t = 0; t < state.Tris2D.Count; t++)
            {
                (int ia, int ib, int ic) = state.Tris2D[t];
                finalTriangles.Add(inwardNormal
                    ? new CylinderDemandTriangle(ia, ic, ib)
                    : new CylinderDemandTriangle(ia, ib, ic));
            }
        }

        state.Watch.Stop();

        CylinderIsometricMetric isometricMetric = frame.ComputeIsometricMetricCheck(state.ResolvedThetaStart);
        var mappingDiagnostics = new CylinderMappingDiagnostics(
            seamAssessment,
            isometricMetric,
            frame.IsClosedCircumference,
            seamWelded,
            seamStationCount,
            seamDispJumpMaxMm,
            seamPosJumpMaxMm,
            ClosedCurvedSurfaceProductionComplete: false);

        var fidelityDiagnostics = new CylinderMeshFidelityDiagnostics(
            errorAllowanceMm,
            state.CurvatureAllowance,
            state.TextureAllowance,
            state.EffectiveRadius,
            state.MaxAllowedDeltaTheta,
            actualMaxDeltaTheta,
            worstChordSag,
            state.SliceCount,
            state.PlanarResult.PrimaryFamily,
            state.PlanarResult.Breakdown,
            state.PlanarResult.Mesh.Metrics,
            finalVertices.Count,
            finalTriangles.Count,
            state.CurvatureSplitTriangleCount,
            state.SeamSplitTriangleCount,
            state.Float32CollapsedEdgeCount,
            state.Watch.Elapsed.TotalMilliseconds,
            state.ResolvedOptions.ManualMaxEdgeModelUnits,
            state.ManualSplitCount,
            state.ManualBudgetLimited);

        return new CylinderDemandMeshResult(finalVertices, finalTriangles, mappingDiagnostics, fidelityDiagnostics);
    }

    internal static CylinderUnwrappedMeshResult ConstructUnwrapped(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double? axialStartMm = null,
        double? axialEndMm = null,
        double? thetaStart = null,
        double? thetaEnd = null,
        bool inwardNormal = false,
        CylinderDemandOptions? options = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
    {
        UnwrappedBuildState state = CylinderUnwrappedBuilder.ConstructUnwrappedCore(
            frame,
            processedField,
            neutral,
            height,
            errorAllowanceMm,
            axialStartMm,
            axialEndMm,
            thetaStart,
            thetaEnd,
            inwardNormal,
            options,
            precomputedIndex,
            canonicalMotifCache);

        double actualMaxDeltaTheta = ComputeMaxDeltaTheta(state.LiftedPoints, state.Tris2D);
        double worstChordSag = state.EffectiveRadius * (1.0 - Math.Cos(0.5 * actualMaxDeltaTheta));
        CylinderSeamAssessment seamAssessment = frame.AssessSeam(state.ResolvedOptions.SeamTolerance);
        state.Watch.Stop();

        CylinderIsometricMetric isometricMetric = frame.ComputeIsometricMetricCheck(state.ResolvedThetaStart);
        var mappingDiagnostics = new CylinderMappingDiagnostics(
            seamAssessment,
            isometricMetric,
            frame.IsClosedCircumference,
            SeamWelded: false,
            SeamStationCount: state.SeamZs?.Length ?? 0,
            SeamDisplacementJumpMaxMm: 0.0,
            SeamPositionJumpMaxMm: 0.0,
            ClosedCurvedSurfaceProductionComplete: false);

        var fidelityDiagnostics = new CylinderMeshFidelityDiagnostics(
            errorAllowanceMm,
            state.CurvatureAllowance,
            state.TextureAllowance,
            state.EffectiveRadius,
            state.MaxAllowedDeltaTheta,
            actualMaxDeltaTheta,
            worstChordSag,
            state.SliceCount,
            state.PlanarResult.PrimaryFamily,
            state.PlanarResult.Breakdown,
            state.PlanarResult.Mesh.Metrics,
            state.Coords2D.Count,
            state.Tris2D.Count,
            state.CurvatureSplitTriangleCount,
            state.SeamSplitTriangleCount,
            state.Float32CollapsedEdgeCount,
            state.Watch.Elapsed.TotalMilliseconds,
            state.ResolvedOptions.ManualMaxEdgeModelUnits,
            state.ManualSplitCount,
            state.ManualBudgetLimited);

        return new CylinderUnwrappedMeshResult(
            frame,
            state.ResolvedAxialStart,
            state.ResolvedAxialEnd,
            state.ResolvedThetaStart,
            state.ResolvedThetaEnd,
            state.IsFullClosed,
            inwardNormal,
            state.SMin,
            state.SMax,
            state.SnapEpsS,
            state.SnapEpsZ,
            mappingDiagnostics,
            fidelityDiagnostics,
            state.Coords2D.ToArray(),
            state.Tris2D.ToArray());
    }

    internal static bool TryLiftUnwrappedVertex(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        bool inwardNormal,
        double thetaStart,
        double thetaEnd,
        bool isFullClosed,
        double sMin,
        double sMax,
        double s,
        double z,
        out CylinderDemandVertex vertex)
    {
        vertex = default;
        if (frame is null || processedField is null || !double.IsFinite(s) || !double.IsFinite(z))
        {
            return false;
        }

        LiftedPoint lp = CylinderSurfaceLifter.LiftVertex2D(
            frame, processedField, neutral, height, inwardNormal,
            thetaStart, thetaEnd, isFullClosed, sMin, sMax, s, z);
        bool onSeam = isFullClosed && (s == sMin || s == sMax);
        vertex = ToDemandVertex(lp, onSeam);
        return true;
    }

    /// <summary>
    /// Injects missing sorted rim <c>S</c> stations along <c>Z == zMin</c> and <c>Z == zMax</c>
    /// into an unwrapped 2D cylinder triangulation via single-pass boundary triangle fan splits,
    /// preserving 2D CCW winding and periodic seam endpoints.
    /// </summary>

    internal sealed class UnwrappedBuildState
    {
        internal Stopwatch Watch = null!;
        internal CylinderDemandOptions ResolvedOptions;
        internal double ResolvedAxialStart;
        internal double ResolvedAxialEnd;
        internal double ResolvedThetaStart;
        internal double ResolvedThetaEnd;
        internal bool IsFullClosed;
        internal double EffectiveRadius;
        internal double CurvatureAllowance;
        internal double TextureAllowance;
        internal double SMin;
        internal double SMax;
        internal ReconciledDemandResult PlanarResult = null!;
        internal double MaxAllowedDeltaTheta;
        internal int SliceCount;
        internal double SnapEpsS;
        internal double SnapEpsZ;
        internal List<(double S, double Z)> Coords2D = null!;
        internal List<(int A, int B, int C)> Tris2D = null!;
        internal int CurvatureSplitTriangleCount;
        internal int SeamSplitTriangleCount;
        internal int Float32CollapsedEdgeCount;
        internal double[]? SeamZs;
        internal LiftedPoint[] LiftedPoints = null!;
        internal int ManualSplitCount;
        internal bool ManualBudgetLimited;
    }

    internal static CylinderDemandVertex ToDemandVertex(in LiftedPoint lp, bool onSeam) =>
        new(lp.Px, lp.Py, lp.Pz,
            lp.BaseX, lp.BaseY, lp.BaseZ,
            lp.Nx, lp.Ny, lp.Nz,
            lp.Displacement,
            lp.Coordinates,
            onSeam);

    internal static double ComputeMaxDeltaTheta(LiftedPoint[] liftedPoints, List<(int A, int B, int C)> tris2D)
    {
        double actualMaxDeltaTheta = 0.0;
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            double ta = liftedPoints[ia].Coordinates.Theta;
            double tb = liftedPoints[ib].Coordinates.Theta;
            double tc = liftedPoints[ic].Coordinates.Theta;
            double triDelta = Math.Max(Math.Abs(ta - tb), Math.Max(Math.Abs(tb - tc), Math.Abs(tc - ta)));
            if (triDelta > actualMaxDeltaTheta)
            {
                actualMaxDeltaTheta = triDelta;
            }
        }

        return actualMaxDeltaTheta;
    }


    internal static void ResolveRange(
        CylinderMappingFrame frame,
        double? axialStartMm,
        double? axialEndMm,
        double? thetaStart,
        double? thetaEnd,
        out double resolvedAxialStart,
        out double resolvedAxialEnd,
        out double resolvedThetaStart,
        out double resolvedThetaEnd)
    {
        ResolvePair(axialStartMm, axialEndMm, frame.AxialMinMm, frame.AxialMaxMm, "axial", out resolvedAxialStart, out resolvedAxialEnd);

        if (thetaStart.HasValue || thetaEnd.HasValue || (frame.ThetaMin.HasValue && frame.ThetaMax.HasValue))
        {
            ResolvePair(thetaStart, thetaEnd, frame.ThetaMin, frame.ThetaMax, "theta", out resolvedThetaStart, out resolvedThetaEnd);
        }
        else if (frame.IsClosedCircumference)
        {
            resolvedThetaStart = -Math.PI;
            resolvedThetaEnd = Math.PI;
        }
        else
        {
            throw new ArgumentException("Angular bounds (thetaStart/thetaEnd or frame ThetaMin/ThetaMax) are required on an open trimmed cylinder.");
        }

        double thetaSpan = resolvedThetaEnd - resolvedThetaStart;
        if (thetaSpan > TwoPi + 1e-9)
        {
            throw new ArgumentOutOfRangeException(nameof(thetaEnd), thetaSpan, "Cylinder angular span must not exceed 2*pi.");
        }

        if (frame.IsClosedCircumference && thetaSpan < TwoPi - 1e-9)
        {
            throw new ArgumentOutOfRangeException(
                nameof(thetaEnd),
                thetaSpan,
                "Closed circumference cylinder requires full 2*pi angular span.");
        }
    }

    internal static void ResolvePair(
        double? overrideStart,
        double? overrideEnd,
        double? frameMin,
        double? frameMax,
        string label,
        out double start,
        out double end)
    {
        if (overrideStart.HasValue != overrideEnd.HasValue)
        {
            throw new ArgumentException($"Both {label} start and end bounds must be provided together.");
        }

        if (overrideStart.HasValue)
        {
            start = overrideStart.Value;
            end = overrideEnd!.Value;
        }
        else if (frameMin.HasValue && frameMax.HasValue)
        {
            start = frameMin.Value;
            end = frameMax.Value;
        }
        else
        {
            throw new ArgumentException($"Cylinder {label} bounds must be provided.");
        }

        if (!double.IsFinite(start) || !double.IsFinite(end) || !(end > start))
        {
            throw new ArgumentOutOfRangeException(label, $"Cylinder {label} bounds must be finite with end > start.");
        }
    }

    internal static void ValidateOptions(CylinderDemandOptions options)
    {
        if (!double.IsFinite(options.CurvatureBudgetFraction) ||
            options.CurvatureBudgetFraction <= 0.0 ||
            options.CurvatureBudgetFraction >= 1.0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(options),
                options.CurvatureBudgetFraction,
                "CurvatureBudgetFraction must be finite and strictly in (0, 1).");
        }

        if (!double.IsFinite(options.SeamTolerance) || options.SeamTolerance < 0.0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(options),
                options.SeamTolerance,
                "SeamTolerance must be finite and non-negative.");
        }

        if (options.ManualMaxEdgeModelUnits is { } manualMaxEdge &&
            (!double.IsFinite(manualMaxEdge) || !(manualMaxEdge > 0.0)))
        {
            throw new ArgumentOutOfRangeException(
                nameof(options),
                options.ManualMaxEdgeModelUnits,
                "ManualMaxEdgeModelUnits must be finite and strictly greater than zero.");
        }

        if (options.MaxFinalTriangles is { } maxFinal && maxFinal < 1)
        {
            throw new ArgumentOutOfRangeException(
                nameof(options),
                options.MaxFinalTriangles,
                "MaxFinalTriangles must be at least 1.");
        }

        if (options.TrimOuterLoopSz is { } trimOuter)
        {
            if (trimOuter.Length < 3)
            {
                throw new ArgumentException("TrimOuterLoopSz must have at least 3 vertices.", nameof(options));
            }

            for (int i = 0; i < trimOuter.Length; i++)
            {
                if (!double.IsFinite(trimOuter[i].S) || !double.IsFinite(trimOuter[i].Z))
                {
                    throw new ArgumentOutOfRangeException(nameof(options), "TrimOuterLoopSz contains non-finite coordinates.");
                }
            }
        }

        if (options.TrimHoleLoopsSz is { } trimHoles)
        {
            if (options.TrimOuterLoopSz is null)
            {
                throw new ArgumentException("TrimHoleLoopsSz requires TrimOuterLoopSz.", nameof(options));
            }

            for (int hi = 0; hi < trimHoles.Count; hi++)
            {
                (double S, double Z)[] hole = trimHoles[hi];
                if (hole is null || hole.Length < 3)
                {
                    throw new ArgumentException("Each TrimHoleLoopsSz entry must have at least 3 vertices.", nameof(options));
                }

                for (int vi = 0; vi < hole.Length; vi++)
                {
                    if (!double.IsFinite(hole[vi].S) || !double.IsFinite(hole[vi].Z))
                    {
                        throw new ArgumentOutOfRangeException(nameof(options), "TrimHoleLoopsSz contains non-finite coordinates.");
                    }
                }
            }
        }

        if (options.DemandOptions is { } demandOpts)
        {
            TextureGeometryDemand.ValidateOptions(demandOpts);
        }

        if (options.DirectionalOptions is { } dirOpts)
        {
            if (!double.IsFinite(dirOpts.CoherenceThreshold) || dirOpts.CoherenceThreshold < 0.0 || dirOpts.CoherenceThreshold > 1.0 ||
                !double.IsFinite(dirOpts.CurvedLocalCoherenceThreshold) || dirOpts.CurvedLocalCoherenceThreshold < 0.0 || dirOpts.CurvedLocalCoherenceThreshold > 1.0 ||
                dirOpts.MaxLeafRegions <= 0 ||
                (dirOpts.RelativeFeatureAllowanceFraction is { } dirRelFrac &&
                 (!double.IsFinite(dirRelFrac) || dirRelFrac <= 0.0 || dirRelFrac > 1.0)) ||
                !double.IsFinite(dirOpts.MinSubTexelSpan) || dirOpts.MinSubTexelSpan <= 0.0 || dirOpts.MinSubTexelSpan > 1.0)
            {
                throw new ArgumentOutOfRangeException(nameof(options), "Invalid DirectionalOptions provided.");
            }
        }
    }

    internal static double Cross2D((double S, double Z) a, (double S, double Z) b, (double S, double Z) c) =>
        ((b.S - a.S) * (c.Z - a.Z)) - ((b.Z - a.Z) * (c.S - a.S));

    internal static double Distance3D(double ax, double ay, double az, double bx, double by, double bz)
    {
        double dx = bx - ax;
        double dy = by - ay;
        double dz = bz - az;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }
}

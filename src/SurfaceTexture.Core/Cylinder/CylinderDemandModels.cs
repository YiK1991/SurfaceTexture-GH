using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct CylinderDemandOptions(
    double CurvatureBudgetFraction = 0.35,
    DemandConstructionOptions? DemandOptions = null,
    DirectionalDemandOptions? DirectionalOptions = null,
    double SeamTolerance = CylinderMappingFrame.DefaultSeamTolerance)
{
    public CylinderDemandOptions()
        : this(0.35, null, null, CylinderMappingFrame.DefaultSeamTolerance)
    {
    }

    internal double? ManualMaxEdgeModelUnits { get; init; }

    internal int? MaxFinalTriangles { get; init; }

    internal (double S, double Z)[]? TrimOuterLoopSz { get; init; }

    internal IReadOnlyList<(double S, double Z)[]>? TrimHoleLoopsSz { get; init; }

    internal static CylinderDemandOptions Default => new(0.35, null, null, CylinderMappingFrame.DefaultSeamTolerance);
}

internal readonly record struct CylinderDemandVertex(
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
    CylinderUnrolledCoordinates Coordinates,
    bool IsOnSeam);

internal readonly record struct CylinderDemandTriangle(int A, int B, int C);

internal readonly record struct CylinderMappingDiagnostics(
    CylinderSeamAssessment SeamAssessment,
    CylinderIsometricMetric IsometricMetric,
    bool IsClosedCircumference,
    bool SeamWelded,
    int SeamStationCount,
    double SeamDisplacementJumpMaxMm,
    double SeamPositionJumpMaxMm,
    bool ClosedCurvedSurfaceProductionComplete);

internal readonly record struct CylinderMeshFidelityDiagnostics(
    double TotalErrorAllowanceMm,
    double CurvatureAllowanceMm,
    double TextureAllowanceMm,
    double EffectiveCurvatureRadiusMm,
    double MaxAllowedDeltaThetaRad,
    double ActualMaxTriangleDeltaThetaRad,
    double WorstCaseRadialChordSagBoundMm,
    int CurvatureSliceCount,
    DemandRegionFamily PrimaryTextureFamily,
    ReconciledFamilyBreakdown TextureBreakdown,
    DemandMeshMetrics TextureDemandMetrics,
    int VertexCount,
    int TriangleCount,
    int CurvatureSplitTriangleCount,
    int SeamSplitTriangleCount,
    int Float32CollapsedEdgeCount,
    double TotalElapsedMs,
    double? RequestedMaxEdgeMm = null,
    int ManualEdgeSplitCount = 0,
    bool ManualEdgeBudgetLimited = false);

internal sealed class CylinderDemandMeshResult
{
    internal CylinderDemandMeshResult(
        IReadOnlyList<CylinderDemandVertex> vertices,
        IReadOnlyList<CylinderDemandTriangle> triangles,
        CylinderMappingDiagnostics mapping,
        CylinderMeshFidelityDiagnostics fidelity)
    {
        Vertices = vertices;
        Triangles = triangles;
        Mapping = mapping;
        Fidelity = fidelity;
    }

    internal IReadOnlyList<CylinderDemandVertex> Vertices { get; }

    internal IReadOnlyList<CylinderDemandTriangle> Triangles { get; }

    internal CylinderMappingDiagnostics Mapping { get; }

    internal CylinderMeshFidelityDiagnostics Fidelity { get; }
}

internal sealed class CylinderUnwrappedMeshResult
{
    internal CylinderUnwrappedMeshResult(
        CylinderMappingFrame frame,
        double resolvedAxialStart,
        double resolvedAxialEnd,
        double resolvedThetaStart,
        double resolvedThetaEnd,
        bool isFullClosed,
        bool inwardNormal,
        double sMin,
        double sMax,
        double snapEpsS,
        double snapEpsZ,
        CylinderMappingDiagnostics mapping,
        CylinderMeshFidelityDiagnostics fidelity,
        (double S, double Z)[] unwrappedCoords2D,
        (int A, int B, int C)[] unwrappedTriangles2D)
    {
        Frame = frame;
        ResolvedAxialStart = resolvedAxialStart;
        ResolvedAxialEnd = resolvedAxialEnd;
        ResolvedThetaStart = resolvedThetaStart;
        ResolvedThetaEnd = resolvedThetaEnd;
        IsFullClosed = isFullClosed;
        InwardNormal = inwardNormal;
        SMin = sMin;
        SMax = sMax;
        SnapEpsS = snapEpsS;
        SnapEpsZ = snapEpsZ;
        Mapping = mapping;
        Fidelity = fidelity;
        UnwrappedCoords2D = unwrappedCoords2D;
        UnwrappedTriangles2D = unwrappedTriangles2D;
    }

    internal CylinderMappingFrame Frame { get; }

    internal double ResolvedAxialStart { get; }

    internal double ResolvedAxialEnd { get; }

    internal double ResolvedThetaStart { get; }

    internal double ResolvedThetaEnd { get; }

    internal bool IsFullClosed { get; }

    internal bool InwardNormal { get; }

    internal double SMin { get; }

    internal double SMax { get; }

    internal double SnapEpsS { get; }

    internal double SnapEpsZ { get; }

    internal CylinderMappingDiagnostics Mapping { get; }

    internal CylinderMeshFidelityDiagnostics Fidelity { get; }

    internal (double S, double Z)[] UnwrappedCoords2D { get; }

    internal (int A, int B, int C)[] UnwrappedTriangles2D { get; }
}

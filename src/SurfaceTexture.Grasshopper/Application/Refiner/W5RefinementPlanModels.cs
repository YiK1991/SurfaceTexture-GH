using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal enum W5PlanningFailure
{
    None,
    InvalidSource,
    UnqualifiedProjection,
    FeatureCoverageMissing,
    UnsafeAdjacency,
    NoGeometricProgress,
    PlanningWorkLimit
}

internal sealed class W5PlanningDiagnostic
{
    internal const int MaxAttemptsWithoutMeshProgress = 64;

    internal int AttemptsWithoutMeshProgress { get; private set; }

    internal bool TryBeginPlanningAttempt()
    {
        if (AttemptsWithoutMeshProgress >= MaxAttemptsWithoutMeshProgress)
        {
            return false;
        }

        AttemptsWithoutMeshProgress++;
        return true;
    }

    internal void MeshAdvanced()
    {
        AttemptsWithoutMeshProgress = 0;
        Detail = null;
        Context = null;
    }

    internal string? Detail { get; private set; }

    internal string? Context { get; private set; }

    internal void SetContext(string context) => Context = context;

    internal void Record(string detail)
    {
        if (Detail is not null)
        {
            return;
        }

        Detail = string.IsNullOrWhiteSpace(Context) ? detail : detail + "; witness=" + Context;
    }

    internal void RecordPlanningLimit(int attempts, string facets) =>
        Detail = $"Refinement stopped because planning made no mesh progress after {attempts} non-advancing planning attempts (demand selections and support trials); facets={facets}. Change the source mesh density or texture period to change the planning demands.";
}

internal sealed class W5PlannedChild
{
    internal W5PlannedChild(
        int parentCurrentFace,
        int originalPreparedFace,
        string w7FacetIdentity,
        Point3d[] worldVertices,
        int[] vertexTokens,
        double[] parentLambdaFlat,
        double[] originalLambdaFlat,
        int? sourceFaceIndex,
        Point2d[]? sourceUv,
        DisplaceSpatialFeatureResult.CoverageRow coverageBound)
    {
        ParentCurrentFace = parentCurrentFace;
        OriginalPreparedFace = originalPreparedFace;
        W7FacetIdentity = w7FacetIdentity;
        WorldVertices = Array.AsReadOnly((Point3d[])worldVertices.Clone());
        VertexTokens = Array.AsReadOnly((int[])vertexTokens.Clone());
        ParentLambdaFlat = Array.AsReadOnly((double[])parentLambdaFlat.Clone());
        OriginalLambdaFlat = Array.AsReadOnly((double[])originalLambdaFlat.Clone());
        SourceFaceIndex = sourceFaceIndex;
        SourceUv = sourceUv is null ? null : Array.AsReadOnly((Point2d[])sourceUv.Clone());
        CoverageBound = coverageBound;
    }

    internal int ParentCurrentFace { get; }

    internal int OriginalPreparedFace { get; }

    internal string W7FacetIdentity { get; }

    internal IReadOnlyList<Point3d> WorldVertices { get; }

    /// <summary>The three immutable source vertex identities for this final planned child.</summary>
    internal IReadOnlyList<int> VertexTokens { get; }

    /// <summary>Three exact current-facet barycentric coordinates for each child corner.</summary>
    internal IReadOnlyList<double> ParentLambdaFlat { get; }

    /// <summary>Four original-face lambda slots for each of the child's three corners.</summary>
    internal IReadOnlyList<double> OriginalLambdaFlat { get; }

    internal int? SourceFaceIndex { get; }

    internal IReadOnlyList<Point2d>? SourceUv { get; }

    internal DisplaceSpatialFeatureResult.CoverageRow CoverageBound { get; }
}

internal sealed class W5EdgeMark
{
    internal W5EdgeMark(
        int parentCurrentFace,
        int vertexA,
        int vertexB,
        double t,
        Point3d sourceMaterialPoint,
        int originalPreparedFace,
        string w7FacetIdentity,
        double[] originalLambda,
        double[] parentLambda,
        int? sourceFaceIndex,
        Point2d? sourceUv)
    {
        ParentCurrentFace = parentCurrentFace;
        VertexA = vertexA;
        VertexB = vertexB;
        T = t;
        SourceMaterialPoint = sourceMaterialPoint;
        OriginalPreparedFace = originalPreparedFace;
        W7FacetIdentity = w7FacetIdentity;
        OriginalLambda = Array.AsReadOnly((double[])originalLambda.Clone());
        ParentLambda = Array.AsReadOnly((double[])parentLambda.Clone());
        SourceFaceIndex = sourceFaceIndex;
        SourceUv = sourceUv;
    }

    internal int ParentCurrentFace { get; }

    internal int VertexA { get; }

    internal int VertexB { get; }

    internal double T { get; }

    internal Point3d SourceMaterialPoint { get; }

    internal int OriginalPreparedFace { get; }

    internal string W7FacetIdentity { get; }

    internal IReadOnlyList<double> OriginalLambda { get; }

    internal IReadOnlyList<double> ParentLambda { get; }

    internal int? SourceFaceIndex { get; }

    internal Point2d? SourceUv { get; }
}

internal sealed class W5InteriorMark
{
    internal W5InteriorMark(
        int parentCurrentFace,
        int originalPreparedFace,
        string w7FacetIdentity,
        Point3d sourceMaterialPoint,
        double[] originalLambda,
        double[] parentLambda,
        int? sourceFaceIndex,
        Point2d? sourceUv)
    {
        ParentCurrentFace = parentCurrentFace;
        OriginalPreparedFace = originalPreparedFace;
        W7FacetIdentity = w7FacetIdentity;
        SourceMaterialPoint = sourceMaterialPoint;
        OriginalLambda = Array.AsReadOnly((double[])originalLambda.Clone());
        ParentLambda = Array.AsReadOnly((double[])parentLambda.Clone());
        SourceFaceIndex = sourceFaceIndex;
        SourceUv = sourceUv;
    }

    internal int ParentCurrentFace { get; }

    internal int OriginalPreparedFace { get; }

    internal string W7FacetIdentity { get; }

    internal Point3d SourceMaterialPoint { get; }

    internal IReadOnlyList<double> OriginalLambda { get; }

    internal IReadOnlyList<double> ParentLambda { get; }

    internal int? SourceFaceIndex { get; }

    internal Point2d? SourceUv { get; }
}

internal sealed class W5PassCandidate
{
    internal W5PassCandidate(
        Mesh originalPreparedMesh,
        Mesh boundMesh,
        W5RefinementBirth? currentBirth,
        W5NativeLineage? currentNativeLineage,
        BrepSourceEvaluationMap? originalSourceMap,
        DisplaceSpatialFeatureResult coverage,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        long planningWorkLimit,
        string contentIdentity,
        int vertexCountBefore,
        int faceCountBefore,
        int edgeCountBefore,
        int vertexCountAfter,
        int faceCountAfter,
        int edgeCountAfter,
        int sourceCopies,
        long planningTrialCount,
        long evaluatedVirtualChildCount,
        long planningCandidateCellCount,
        long planningWorkCount,
        W5EdgeMark[] edgeMarks,
        W5PlannedChild[] plannedChildren,
        W5InteriorMark[] interiorMarks)
    {
        OriginalPreparedMesh = originalPreparedMesh;
        BoundMesh = boundMesh;
        CurrentBirth = currentBirth;
        CurrentNativeLineage = currentNativeLineage;
        OriginalSourceMap = originalSourceMap;
        Coverage = coverage;
        Spatial = spatial;
        DecodedField = decodedField;
        ProcessedField = processedField;
        Neutral = neutral;
        Height = height;
        DocumentTolerance = documentTolerance;
        NumericalMargin = numericalMargin;
        PlanningWorkLimit = planningWorkLimit;
        ContentIdentity = contentIdentity;
        VertexCountBefore = vertexCountBefore;
        FaceCountBefore = faceCountBefore;
        EdgeCountBefore = edgeCountBefore;
        VertexCountAfter = vertexCountAfter;
        FaceCountAfter = faceCountAfter;
        EdgeCountAfter = edgeCountAfter;
        SourceCopies = sourceCopies;
        PlanningTrialCount = planningTrialCount;
        EvaluatedVirtualChildCount = evaluatedVirtualChildCount;
        PlanningCandidateCellCount = planningCandidateCellCount;
        PlanningWorkCount = planningWorkCount;
        EdgeMarks = Array.AsReadOnly((W5EdgeMark[])edgeMarks.Clone());
        PlannedChildren = Array.AsReadOnly((W5PlannedChild[])plannedChildren.Clone());
        InteriorMarks = Array.AsReadOnly((W5InteriorMark[])interiorMarks.Clone());
        PlanningPassIdentity = new object();
    }

    internal Mesh BoundMesh { get; }

    internal Mesh OriginalPreparedMesh { get; }

    internal W5RefinementBirth? CurrentBirth { get; }

    internal W5NativeLineage? CurrentNativeLineage { get; }

    internal BrepSourceEvaluationMap? OriginalSourceMap { get; }

    internal DisplaceSpatialFeatureResult Coverage { get; }

    internal AutoSpatialMappingDefinition Spatial { get; }

    internal TextureField DecodedField { get; }

    internal SpatialProjectionField ProcessedField { get; }

    internal TextureNeutral Neutral { get; }

    internal double Height { get; }

    internal double DocumentTolerance { get; }

    internal double NumericalMargin { get; }

    internal long PlanningWorkLimit { get; }

    internal string ContentIdentity { get; }

    internal int VertexCountBefore { get; }

    internal int FaceCountBefore { get; }

    internal int EdgeCountBefore { get; }

    internal int VertexCountAfter { get; }

    internal int FaceCountAfter { get; }

    internal int EdgeCountAfter { get; }

    internal int SourceCopies { get; }

    internal long PlanningTrialCount { get; }

    internal long EvaluatedVirtualChildCount { get; }

    internal long PlanningCandidateCellCount { get; }

    internal long PlanningWorkCount { get; }

    internal IReadOnlyList<W5EdgeMark> EdgeMarks { get; }

    internal IReadOnlyList<W5PlannedChild> PlannedChildren { get; }

    internal IReadOnlyList<W5InteriorMark> InteriorMarks { get; }

    internal object PlanningPassIdentity { get; }
}

internal sealed class W5FacetTrialResult
{
    internal W5FacetTrialResult(
        int originalPreparedFace,
        string w7FacetIdentity,
        double parentLowerBound,
        double parentUpperBound,
        double maximumChildUpperBound,
        bool noRegression,
        bool strictImprovement,
        bool algebraicallyUnchanged,
        long candidateCellCount,
        long cellsVisited,
        long cumulativeCandidateCellCount,
        long cumulativeCellsVisited,
        IReadOnlyList<DisplaceSpatialFeatureResult.CoverageRow> childBounds)
    {
        OriginalPreparedFace = originalPreparedFace;
        W7FacetIdentity = w7FacetIdentity;
        ParentLowerBound = parentLowerBound;
        ParentUpperBound = parentUpperBound;
        MaximumChildUpperBound = maximumChildUpperBound;
        NoRegression = noRegression;
        StrictImprovement = strictImprovement;
        AlgebraicallyUnchanged = algebraicallyUnchanged;
        CandidateCellCount = candidateCellCount;
        CellsVisited = cellsVisited;
        CumulativeCandidateCellCount = cumulativeCandidateCellCount;
        CumulativeCellsVisited = cumulativeCellsVisited;
        ChildBounds = Array.AsReadOnly(childBounds.ToArray());
    }

    internal int OriginalPreparedFace { get; }

    internal string W7FacetIdentity { get; }

    internal double ParentLowerBound { get; }

    internal double ParentUpperBound { get; }

    internal double MaximumChildUpperBound { get; }

    internal bool NoRegression { get; }

    internal bool StrictImprovement { get; }

    internal bool AlgebraicallyUnchanged { get; }

    internal long CandidateCellCount { get; }

    internal long CellsVisited { get; }

    internal long CumulativeCandidateCellCount { get; }

    internal long CumulativeCellsVisited { get; }

    internal IReadOnlyList<DisplaceSpatialFeatureResult.CoverageRow> ChildBounds { get; }
}

internal sealed class W5PlanVertex
{
    internal W5PlanVertex(
        Point3d world,
        double[] parentLambda,
        double[] originalLambda,
        Point2d? sourceUv,
        int vertexToken)
    {
        World = world;
        ParentLambda = (double[])parentLambda.Clone();
        OriginalLambda = (double[])originalLambda.Clone();
        SourceUv = sourceUv;
        VertexToken = vertexToken;
    }

    internal Point3d World { get; }

    internal double[] ParentLambda { get; }

    internal double[] OriginalLambda { get; }

    internal Point2d? SourceUv { get; }

    internal int VertexToken { get; }
}

internal sealed class W5PlanTriangle
{
    internal W5PlanTriangle(W5PlanVertex a, W5PlanVertex b, W5PlanVertex c, string path)
    {
        Vertices = new[] { a, b, c };
        Path = path;
    }

    internal W5PlanVertex[] Vertices { get; }

    internal string Path { get; }
}

internal readonly record struct W5FacetKey(int FaceIndex, string FacetIdentity);


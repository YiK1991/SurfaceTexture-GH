using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Exact barycentric triangle coverage bound solver state, projection helpers and directed rounding.</summary>
internal static class DisplaceTriangleBoundSolver
{
    internal sealed class BoundState
    {
        internal required int FaceIndex; internal required string FacetIdentity; internal required string ContentIdentity;
        internal required Point3d A; internal required Point3d B; internal required Point3d C;
        internal required Point3d MapA; internal required Point3d MapB; internal required Point3d MapC;
        internal required Vector3d NormalA; internal required Vector3d NormalB; internal required Vector3d NormalC;
        internal required double TargetA; internal required double TargetB; internal required double TargetC;
        internal required AutoSpatialMappingDefinition Spatial; internal required SpatialProjectionField ProcessedField;
        internal required TextureNeutral Neutral; internal required double Height; internal required int Width; internal required int TextureHeight;
        internal required double Threshold; internal required double NumericalMargin; internal required long TestOnlyWorkLimit;
        internal required Dictionary<string, int>? DropLedger;
        internal long TotalFieldEvaluationCount; internal long TotalCellsVisited; internal long TotalCandidateCells;
        internal bool ReachedWorkLimit; internal string? LocalFailure;
        internal double MaximumFacetEdge; internal int CoverageWidth; internal int CoverageHeight;
        internal double[]? CoarseSampleMinimums; internal double[]? CoarseSampleMaximums;
        internal double CoarseSampleAllowance; internal double CoarseChartUAllowance; internal double CoarseChartVAllowance;
        internal Vector3d Reference; internal readonly int[] NormalBranches = new int[3]; internal double MinimumNormalProjection;
        internal int PositiveClippedPolygonVertexCount; internal int NegativeClippedPolygonVertexCount;
        internal long BoundedCells; internal long RowCellsVisited; internal long RowCandidateCells;
        internal double MaximumUpperBound; internal string? MaximumBoundDetail;
        internal readonly long[] SelectedX = new long[3];
        internal readonly long[] SelectedY = new long[3];
        internal readonly DisplaceQuality.CoveragePoint[][] RowFirstByPlane =
            { new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32] };
        internal readonly DisplaceQuality.CoveragePoint[][] RowSecondByPlane =
            { new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32] };
        internal readonly DisplaceQuality.CoveragePoint[][] CellFirstByPlane =
            { new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32] };
        internal readonly DisplaceQuality.CoveragePoint[][] CellSecondByPlane =
            { new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32], new DisplaceQuality.CoveragePoint[32] };
        internal DisplaceQuality.CoarseCoverageRangeCache? CoarseCoverageRangeCache;
        internal double MaximumObservedResidual = -1.0; internal DisplaceSpatialFeatureResult.Witness? MaximumWitness;
    }

    internal static bool TryBoundTriangle(
        int faceIndex,
        string facetIdentity,
        string contentIdentity,
        Point3d a,
        Point3d b,
        Point3d c,
        Point3d mapA,
        Point3d mapB,
        Point3d mapC,
        Vector3d normalA,
        Vector3d normalB,
        Vector3d normalC,
        double targetA,
        double targetB,
        double targetC,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        int width,
        int textureHeight,
        double threshold,
        double numericalMargin,
        long testOnlyWorkLimit,
        ref long cellsVisited,
        ref long candidateCellCount,
        out DisplaceSpatialFeatureResult.CoverageRow? row,
        out int positiveClippedPolygonVertexCount,
        out int negativeClippedPolygonVertexCount,
        out bool workLimitReached,
        out string? failure,
        DisplaceQuality.CoarseCoverageRangeCache? coarseCoverageRangeCache = null,
        Dictionary<string, int>? dropLedger = null)
    {
        long totalFieldEvaluationCount = 0;
        row = null;
        positiveClippedPolygonVertexCount = 0;
        negativeClippedPolygonVertexCount = 0;
        workLimitReached = false;
        failure = null;
        long totalCellsVisited = cellsVisited;
        long totalCandidateCells = candidateCellCount;
        bool reachedWorkLimit = false;
        string? localFailure = null;
        BoundState? state = null;
        try
        {
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c) ||
            !DisplaceFacetMetrics.IsFinite(mapA) || !DisplaceFacetMetrics.IsFinite(mapB) || !DisplaceFacetMetrics.IsFinite(mapC) ||
            !DisplaceFacetMetrics.IsFinite(normalA) || !DisplaceFacetMetrics.IsFinite(normalB) || !DisplaceFacetMetrics.IsFinite(normalC) ||
            width <= 0 || textureHeight <= 0 || !double.IsFinite(height) ||
            !double.IsFinite(threshold) || threshold <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 || testOnlyWorkLimit < 0)
        {
            localFailure = "InvalidBarycentricCoverageInput";
            return false;
        }

        double maximumFacetEdge = Math.Max(a.DistanceTo(b), Math.Max(b.DistanceTo(c), c.DistanceTo(a)));
        if (!double.IsFinite(maximumFacetEdge) || maximumFacetEdge <= 0.0)
        {
            localFailure = "ResidualTargetEdgeNotResolvable";
            return false;
        }

        int coverageWidth = DisplacePartitionMath.CoverageDimension(spatial.PeriodU, maximumFacetEdge, width);
        int coverageHeight = DisplacePartitionMath.CoverageDimension(spatial.PeriodV, maximumFacetEdge, textureHeight);
        double[]? coarseSampleMinimums = null;
        double[]? coarseSampleMaximums = null;
        double coarseSampleAllowance = Math.Abs(height) == 0.0
            ? 0.0
            : Math.Min(1.0, numericalMargin / Math.Abs(height));
        double coarseChartUAllowance = coarseSampleAllowance / (4.0 * width);
        double coarseChartVAllowance = coarseSampleAllowance / (4.0 * textureHeight);
        if (coverageWidth != width || coverageHeight != textureHeight)
        {
            coarseCoverageRangeCache ??= new DisplaceQuality.CoarseCoverageRangeCache(
                processedField, width, textureHeight, coarseChartUAllowance, coarseChartVAllowance);
            if (!coarseCoverageRangeCache.TryGet(coverageWidth, coverageHeight,
                    out coarseSampleMinimums, out coarseSampleMaximums))
            {
                localFailure = "CoarseCoverageTextureRangeNotQualified";
                return false;
            }
        }

        Vector3d reference = normalA + normalB + normalC;
        double referenceLength = reference.Length;
        if (!double.IsFinite(referenceLength) || referenceLength <= 0.0)
        {
            localFailure = "NormalInterpolationNotQualified";
            return false;
        }

        reference /= referenceLength;
        double minimumNormalProjection = Math.Min(
            Vector3d.Multiply(reference, normalA),
            Math.Min(Vector3d.Multiply(reference, normalB), Vector3d.Multiply(reference, normalC)));
        if (!double.IsFinite(minimumNormalProjection) || minimumNormalProjection <= 0.0)
        {
            localFailure = "NormalInterpolationNotQualified";
            return false;
        }
        state = new BoundState
        {
            FaceIndex = faceIndex, FacetIdentity = facetIdentity, ContentIdentity = contentIdentity,
            A = a, B = b, C = c, MapA = mapA, MapB = mapB, MapC = mapC,
            NormalA = normalA, NormalB = normalB, NormalC = normalC,
            TargetA = targetA, TargetB = targetB, TargetC = targetC,
            Spatial = spatial, ProcessedField = processedField, Neutral = neutral, Height = height,
            Width = width, TextureHeight = textureHeight, Threshold = threshold, NumericalMargin = numericalMargin,
            TestOnlyWorkLimit = testOnlyWorkLimit, DropLedger = dropLedger,
            TotalFieldEvaluationCount = totalFieldEvaluationCount, TotalCellsVisited = totalCellsVisited,
            TotalCandidateCells = totalCandidateCells, ReachedWorkLimit = reachedWorkLimit, LocalFailure = localFailure,
            MaximumFacetEdge = maximumFacetEdge, CoverageWidth = coverageWidth, CoverageHeight = coverageHeight,
            CoarseSampleMinimums = coarseSampleMinimums, CoarseSampleMaximums = coarseSampleMaximums,
            CoarseSampleAllowance = coarseSampleAllowance, CoarseChartUAllowance = coarseChartUAllowance,
            CoarseChartVAllowance = coarseChartVAllowance, Reference = reference,
            MinimumNormalProjection = minimumNormalProjection, CoarseCoverageRangeCache = coarseCoverageRangeCache,
        };
        return DisplaceTriangleBoundRunner.Run(state, out row);
        }
        finally
        {
            if (state is not null)
            {
                cellsVisited = state.TotalCellsVisited;
                candidateCellCount = state.TotalCandidateCells;
                workLimitReached = state.ReachedWorkLimit;
                failure = state.LocalFailure;
                positiveClippedPolygonVertexCount = state.PositiveClippedPolygonVertexCount;
                negativeClippedPolygonVertexCount = state.NegativeClippedPolygonVertexCount;
            }
            else
            {
                cellsVisited = totalCellsVisited;
                candidateCellCount = totalCandidateCells;
                workLimitReached = reachedWorkLimit;
                failure = localFailure;
            }
        }
    }

    internal static bool TryCoverageCoordinates(BoundState s, 
            Point3d mappingPoint,
            Vector3d normal,
            SpatialProjectionCoordinates production,
            SpatialProjectionBranchSigns branch,
            out SpatialProjectionCoordinates coverage)
        {
            if (!DisplacePartitionMath.TrySelectRegionChart(
                    s.Spatial.Placement,
                    mappingPoint.X, mappingPoint.Y, mappingPoint.Z,
                    normal.X, normal.Y, normal.Z,
                    production,
                    branch,
                    out coverage))
            {
                s.LocalFailure = "CoverageBranchProjectionFailed";
                return false;
            }

            return true;
        }

    internal static bool TryMake(BoundState s, 
            double lambdaA,
            double lambdaB,
            double lambdaC,
            SpatialProjectionBranchSigns branch,
            out DisplaceQuality.CoveragePoint point)
        {
            point = default;
            if (!double.IsFinite(lambdaA) || !double.IsFinite(lambdaB) || !double.IsFinite(lambdaC) ||
                lambdaA < -1e-12 || lambdaB < -1e-12 || lambdaC < -1e-12 ||
                Math.Abs((lambdaA + lambdaB + lambdaC) - 1.0) > 1e-10)
            {
                return false;
            }

            var sourcePoint = new Point3d(
                (lambdaA * s.A.X) + (lambdaB * s.B.X) + (lambdaC * s.C.X),
                (lambdaA * s.A.Y) + (lambdaB * s.B.Y) + (lambdaC * s.C.Y),
                (lambdaA * s.A.Z) + (lambdaB * s.B.Z) + (lambdaC * s.C.Z));
            var mappingPoint = new Point3d(
                (lambdaA * s.MapA.X) + (lambdaB * s.MapB.X) + (lambdaC * s.MapC.X),
                (lambdaA * s.MapA.Y) + (lambdaB * s.MapB.Y) + (lambdaC * s.MapC.Y),
                (lambdaA * s.MapA.Z) + (lambdaB * s.MapB.Z) + (lambdaC * s.MapC.Z));
            Vector3d rawNormal = (lambdaA * s.NormalA) + (lambdaB * s.NormalB) + (lambdaC * s.NormalC);
            double normalLength = rawNormal.Length;
            if (!DisplaceFacetMetrics.IsFinite(sourcePoint) || !DisplaceFacetMetrics.IsFinite(mappingPoint) || !DisplaceFacetMetrics.IsFinite(rawNormal) ||
                !double.IsFinite(normalLength) || normalLength <= 0.0)
            {
                return false;
            }

            Vector3d normal = rawNormal / normalLength;
            if (!DisplaceFacetMetrics.IsFinite(normal) ||
                !SpatialProjection.TryWorldToLocalNormal(
                    s.Spatial.Placement, rawNormal.X, rawNormal.Y, rawNormal.Z,
                    out double localNx, out double localNy, out double localNz) ||
                !s.Spatial.TryProject(mappingPoint.X, mappingPoint.Y, mappingPoint.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates coordinates))
            {
                return false;
            }

            var localRawNormal = new Vector3d(localNx, localNy, localNz);
            Vector3d localNormal = localRawNormal / normalLength;
            if (!DisplaceFacetMetrics.IsFinite(localRawNormal) || !DisplaceFacetMetrics.IsFinite(localNormal))
            {
                return false;
            }

            if (!DisplaceTriangleBoundSolver.TryCoverageCoordinates(s, mappingPoint, normal, coordinates, branch,
                    out SpatialProjectionCoordinates coverageCoordinates))
            {
                return false;
            }

            point = new DisplaceQuality.CoveragePoint(
                lambdaA, lambdaB, lambdaC, sourcePoint, mappingPoint, rawNormal,
                localNormal, localRawNormal, coordinates, coverageCoordinates);
            return true;
        }

    internal static double CoordinateValue(DisplaceQuality.CoveragePoint point, int coordinate) => coordinate switch
        {
            0 => point.LocalNormal.X,
            1 => point.LocalNormal.Y,
            2 => point.LocalNormal.Z,
            3 => point.CoverageCoordinates.Uxy,
            4 => point.CoverageCoordinates.Vxy,
            5 => point.CoverageCoordinates.Uxz,
            6 => point.CoverageCoordinates.Vxz,
            7 => point.CoverageCoordinates.Uyz,
            _ => point.CoverageCoordinates.Vyz
        };

    internal static double ClipCoordinateValue(DisplaceQuality.CoveragePoint point, int coordinate) => coordinate switch
        {
            0 => point.LocalRawNormal.X,
            1 => point.LocalRawNormal.Y,
            2 => point.LocalRawNormal.Z,
            _ => DisplaceTriangleBoundSolver.CoordinateValue(point, coordinate)
        };


    internal static string PartitionFailureDetail(BoundState s, 
            string failure,
            string failedClip,
            DisplaceQuality.CoveragePoint[] clip,
            int clipCount,
            DisplaceQuality.CoveragePoint[] region,
            int regionCount,
            int splitComponent)
        {
            static string D(double value) =>
                value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
            string FormatPoints(DisplaceQuality.CoveragePoint[] points, int count) =>
                string.Join("|", Enumerable.Range(0, count).Select(index =>
                    $"({D(points[index].LambdaA)},{D(points[index].LambdaB)},{D(points[index].LambdaC)})"));
            string ExactArea(DisplaceQuality.CoveragePoint[] points, int count) => count >= 3 &&
                Enumerable.Range(0, count).All(index =>
                    double.IsFinite(points[index].LambdaA) && double.IsFinite(points[index].LambdaB))
                ? DisplacePartitionMath.BarycentricPartitionSignedTwiceArea(points, count).ToString(
                    System.Globalization.CultureInfo.InvariantCulture)
                : "unavailable";

            string nearCoincidentLambdaAbPair = "none";
            for (int first = 0; first < clipCount; first++)
            {
                if (nearCoincidentLambdaAbPair != "none")
                {
                    break;
                }

                for (int second = first + 1; second < clipCount; second++)
                {
                    DisplaceQuality.CoveragePoint aPoint = clip[first];
                    DisplaceQuality.CoveragePoint bPoint = clip[second];
                    bool lambdaABBitIdentical =
                        BitConverter.DoubleToInt64Bits(aPoint.LambdaA) ==
                            BitConverter.DoubleToInt64Bits(bPoint.LambdaA) &&
                        BitConverter.DoubleToInt64Bits(aPoint.LambdaB) ==
                            BitConverter.DoubleToInt64Bits(bPoint.LambdaB);
                    bool lambdaABWithinOneUlp =
                        WithinOneUlp(aPoint.LambdaA, bPoint.LambdaA) &&
                        WithinOneUlp(aPoint.LambdaB, bPoint.LambdaB);
                    if (lambdaABBitIdentical || lambdaABWithinOneUlp)
                    {
                        bool lambdaCBitIdentical = BitConverter.DoubleToInt64Bits(aPoint.LambdaC) ==
                            BitConverter.DoubleToInt64Bits(bPoint.LambdaC);
                        bool fullTripleBitIdentical = lambdaABBitIdentical && lambdaCBitIdentical;
                        nearCoincidentLambdaAbPair =
                            $"{first}:{second}:lambdaABBitIdentical={lambdaABBitIdentical}:" +
                            $"lambdaABWithinOneUlp={lambdaABWithinOneUlp}:" +
                            $"fullTripleBitIdentical={fullTripleBitIdentical}:" +
                            $"deltaLambdaA={D(bPoint.LambdaA - aPoint.LambdaA)}:" +
                            $"deltaLambdaB={D(bPoint.LambdaB - aPoint.LambdaB)}:" +
                            $"deltaLambdaC={D(bPoint.LambdaC - aPoint.LambdaC)}";
                        break;
                    }
                }
            }

            return string.Concat(
                failure,
                ";face=", s.FaceIndex.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";facet=", s.FacetIdentity,
                ";splitComponent=", splitComponent.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";failedClip=", failedClip,
                ";count=", clipCount.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";signedTwiceArea=", ExactArea(clip, clipCount),
                ";clipInputLambdaABC=[", FormatPoints(region, regionCount),
                "];clipOutputLambdaABC=[", FormatPoints(clip, clipCount),
                "];nearCoincidentLambdaABPair=", nearCoincidentLambdaAbPair);

            static bool WithinOneUlp(double first, double second) =>
                first == second || (first < second
                    ? Math.BitIncrement(first) >= second
                    : Math.BitIncrement(second) >= first);
        }

    internal static bool TryTarget(BoundState s, DisplaceQuality.CoveragePoint point, out double target)
        {
            target = 0.0;
            s.TotalFieldEvaluationCount = checked(s.TotalFieldEvaluationCount + 1L);
            return s.ProcessedField.TryDisplacement(point.Coordinates, s.Neutral, s.Height, out target) &&
                double.IsFinite(target);
        }

    internal static double LinearTarget(BoundState s, DisplaceQuality.CoveragePoint point) =>
            (point.LambdaA * s.TargetA) + (point.LambdaB * s.TargetB) + (point.LambdaC * s.TargetC);

    internal static double AddLower(double first, double second)
        {
            if (first == 0.0) return second;
            if (second == 0.0) return first;
            double sum = first + second;
            return double.IsFinite(sum) ? Math.BitDecrement(sum) : sum;
        }

    internal static double AddUpper(double first, double second)
        {
            if (first == 0.0) return second;
            if (second == 0.0) return first;
            double sum = first + second;
            return double.IsFinite(sum) ? Math.BitIncrement(sum) : sum;
        }

    internal static double MultiplyLower(double value, double positiveFactor)
        {
            if (value == 0.0 || positiveFactor == 0.0) return 0.0;
            double product = value * positiveFactor;
            return double.IsFinite(product) ? Math.BitDecrement(product) : product;
        }

    internal static double MultiplyUpper(double value, double positiveFactor)
        {
            if (value == 0.0 || positiveFactor == 0.0) return 0.0;
            double product = value * positiveFactor;
            return double.IsFinite(product) ? Math.BitIncrement(product) : product;
        }

    internal static double SubtractLower(double first, double second)
        {
            double difference = first - second;
            return double.IsFinite(difference) ? Math.BitDecrement(difference) : difference;
        }

    internal static double SubtractUpper(double first, double second)
        {
            double difference = first - second;
            return double.IsFinite(difference) ? Math.BitIncrement(difference) : difference;
        }

    internal static SpatialProjectionBranchSigns BranchAt(
            SpatialProjectionBranchSigns branch, int component, int sign) =>
            component switch
            {
                0 => new SpatialProjectionBranchSigns(sign, branch.Y, branch.Z),
                1 => new SpatialProjectionBranchSigns(branch.X, sign, branch.Z),
                _ => new SpatialProjectionBranchSigns(branch.X, branch.Y, sign)
            };
}

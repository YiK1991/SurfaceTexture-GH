#pragma warning disable CS1591

using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Pure host-free scalar budget constants, planar Euler polygon triangle floor, and strictly monotone
/// Webster/Sainte-Laguë apportionment shared by whole-item budget consumers (S4 / #1749 B01, Ref 788).
/// </summary>
internal static class WholeItemBudgetMath
{
    internal const int DefaultWholeItemMaxTriangles = 4_000_000;
    internal const int MinTrianglesPerFace = 2;
    internal const int MinConstructibleTrianglesPerTile = 8;
    internal const int DefaultSingleTileLeafTriUpperBound = 131_072;
    internal const long DefaultRawWorkspaceMultiplier = 3L;
    internal const long MaxSafeLiveRawWorkspaceTriangles = 12_000_000L;
    internal const long MaxLiveEstimatedRawPayloadBytes = 1_073_741_824L;
    internal const long MinHostFreePhysicalMemoryBytes = 4L * 1024L * 1024L * 1024L;
    internal const long EstimatedBytesPerRawVertex = 32L;
    internal const long EstimatedBytesPerRawTriangle = 24L;
    internal const long RotatedBoxClipMaxTrianglesPerSource = 5L;
    internal const double MaxAxisTileSpan = 1.0e12;
    internal const double PeriodicTargetBudgetFactor = 0.90;

    internal static long ComputePlanarPolygonEulerTriangleFloor(int boundaryVertexCount, int holeCount, int interiorVertexCount = 0) =>
        boundaryVertexCount < 3 || holeCount < 0 || interiorVertexCount < 0
            ? throw new ArgumentOutOfRangeException(nameof(boundaryVertexCount), "Planar Euler floor requires V_b >= 3, h >= 0, V_i >= 0.")
            : (2L * interiorVertexCount) + boundaryVertexCount + (2L * holeCount) - 2L;

    internal static bool TryApportionTrianglesWebster(
        ReadOnlySpan<double> weights,
        ReadOnlySpan<int> floors,
        int totalBudget,
        Span<int> allocations,
        out string? failureDetail)
    {
        failureDetail = null;
        int n = weights.Length;
        if (n == 0 || floors.Length != n || allocations.Length != n || totalBudget < 0)
        {
            failureDetail = "Invalid Webster apportionment dimensions or budget.";
            return false;
        }

        long floorSum = 0;
        double weightSum = 0.0;
        for (int i = 0; i < n; i++)
        {
            if (floors[i] < 0 || !double.IsFinite(weights[i]) || weights[i] < 0.0)
            {
                failureDetail = "Invalid negative/non-finite floor or weight in Webster apportionment.";
                return false;
            }

            floorSum += floors[i];
            weightSum += weights[i];
            allocations[i] = floors[i];
        }

        if (floorSum > totalBudget)
        {
            failureDetail = FormattableString.Invariant($"Total budget ({totalBudget:N0}) is below Euler floor sum ({floorSum:N0}).");
            return false;
        }

        int rem = totalBudget - (int)floorSum;
        if (rem == 0)
        {
            return true;
        }

        if (!(weightSum > 0.0))
        {
            failureDetail = "Webster apportionment requires positive total weight.";
            return false;
        }

        int assigned = 0;
        if (rem > 4 * n)
        {
            double dSafe = weightSum / (rem - n);
            for (int i = 0; i < n; i++)
            {
                int k = Math.Max(0, (int)Math.Floor((weights[i] / dSafe) - 0.5));
                allocations[i] += k;
                assigned += k;
            }
        }

        for (; assigned < rem; assigned++)
        {
            int best = 0;
            double bestScore = -1.0;
            for (int i = 0; i < n; i++)
            {
                double score = weights[i] / ((2.0 * (allocations[i] - floors[i])) + 1.0);
                if (score > bestScore)
                {
                    bestScore = score;
                    best = i;
                }
            }

            allocations[best]++;
        }

        return true;
    }

    internal static int ComputeSeamReserveTriangles(int faceCount, int wholeItemMaxTriangles) =>
        faceCount <= 1 || wholeItemMaxTriangles <= 0
            ? 0
            : (int)Math.Min(wholeItemMaxTriangles / 10L, Math.Clamp((long)faceCount * 4_096L, 16_384L, 200_000L));

    internal static long ComputeMaxLiveRawWorkspaceTriangles(int faceCount, int wholeItemMaxTriangles) =>
        Math.Max(
            checked((long)Math.Max(1, faceCount) * MinTrianglesPerFace),
            Math.Min(MaxSafeLiveRawWorkspaceTriangles, checked((long)wholeItemMaxTriangles * DefaultRawWorkspaceMultiplier)));

    internal static long EstimateRawPayloadBytes(long vertexCount, long triangleCount) =>
        checked((Math.Max(0L, vertexCount) * EstimatedBytesPerRawVertex) + (Math.Max(0L, triangleCount) * EstimatedBytesPerRawTriangle));
}

using System;
using System.Numerics;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Barycentric partition math, production resolution policy and coverage range setup.</summary>
internal static class DisplacePartitionMath
{
    /// <summary>True when every coordinate of the side is finite, i.e. the side is a real polygon or a sliver.</summary>
    internal static bool PartitionSideIsFinite(DisplaceQuality.CoveragePoint[] vertices, int count)
    {
        if (vertices is null || count < 0 || count > vertices.Length)
        {
            return false;
        }

        for (int index = 0; index < count; index++)
        {
            if (!double.IsFinite(vertices[index].LambdaA) || !double.IsFinite(vertices[index].LambdaB))
            {
                return false;
            }
        }

        return true;
    }

    internal static string? BarycentricPartitionAreaFailure(DisplaceQuality.CoveragePoint[] vertices, int count)
    {
        const string failure = "DegenerateBarycentricPartitionRegion";
        if (vertices is null || count < 3 || count > vertices.Length)
        {
            return failure;
        }

        double originX = vertices[0].LambdaA;
        double originY = vertices[0].LambdaB;
        if (!double.IsFinite(originX) || !double.IsFinite(originY))
        {
            return failure;
        }

        for (int index = 1; index < count; index++)
        {
            if (!double.IsFinite(vertices[index].LambdaA) ||
                !double.IsFinite(vertices[index].LambdaB))
            {
                return failure;
            }
        }

        return BarycentricPartitionSignedTwiceArea(vertices, count).IsZero ? failure : null;
    }

    // Finite binary64 coordinates are exact integer units of 2^-1074; this sum is exact in 2^-2148 units.
    internal static BigInteger BarycentricPartitionSignedTwiceArea(DisplaceQuality.CoveragePoint[] vertices, int count)
    {
        BigInteger originX = ToScaledBarycentricInteger(vertices[0].LambdaA);
        BigInteger originY = ToScaledBarycentricInteger(vertices[0].LambdaB);
        BigInteger twiceArea = BigInteger.Zero;
        for (int index = 1; index + 1 < count; index++)
        {
            BigInteger firstX = ToScaledBarycentricInteger(vertices[index].LambdaA) - originX;
            BigInteger firstY = ToScaledBarycentricInteger(vertices[index].LambdaB) - originY;
            BigInteger secondX = ToScaledBarycentricInteger(vertices[index + 1].LambdaA) - originX;
            BigInteger secondY = ToScaledBarycentricInteger(vertices[index + 1].LambdaB) - originY;
            twiceArea += firstX * secondY - firstY * secondX;
        }

        return twiceArea;
    }

    internal static BigInteger ToScaledBarycentricInteger(double value)
    {
        ulong bits = (ulong)BitConverter.DoubleToInt64Bits(value);
        bool isNegative = (bits & 0x8000_0000_0000_0000UL) != 0;
        ulong magnitude = bits & 0x7fff_ffff_ffff_ffffUL;
        int exponent = (int)((magnitude >> 52) & 0x7ffUL);
        ulong fraction = magnitude & 0x000f_ffff_ffff_ffffUL;
        ulong significand = exponent == 0 ? fraction : (1UL << 52) | fraction;
        BigInteger scaled = new BigInteger(significand);
        if (exponent > 0)
        {
            scaled <<= exponent - 1;
        }

        return isNegative ? -scaled : scaled;
    }


    /// <summary>
    /// The physical production resolution for the current texture and placement: one texel of the decoded field expressed
    /// in model units, or the explicitly requested target edge when the user supplied one. This is the L2 authority 鈥?it
    /// is derived from the texture and the placement, never from the Rhino document tolerance, which only governs
    /// geometric computation and must not decide how finely texture geometry is produced.
    /// </summary>
    internal static double ProductionTargetEdge(
        double periodU, double periodV, int textureWidth, int textureHeight, double? requestedEdge)
    {
        if (requestedEdge is double requested && double.IsFinite(requested) && requested > 0.0)
        {
            return requested;
        }

        if (textureWidth <= 0 || textureHeight <= 0 || !double.IsFinite(periodU) || !double.IsFinite(periodV) ||
            periodU <= 0.0 || periodV <= 0.0)
        {
            return double.NaN;
        }

        double uTexel = periodU / textureWidth;
        double vTexel = periodV / textureHeight;
        return Math.Min(uTexel, vTexel);
    }

    /// <summary>What the production resolution asks of one facet, independent of any geometry.</summary>
    internal enum ProductionResolutionAction
    {
        /// <summary>Keep the row exactly as the error test and the requested-edge pass produced it.</summary>
        Keep = 0,

        /// <summary>The facet meets production and only its measured error raised the demand: the demand ends here.</summary>
        EndDemand = 1
    }

    /// <summary>
    /// Decides how the production resolution applies to one facet. The requested-edge pass already raises a demand for
    /// every facet whose displaced edge exceeds the production target, so this only ever ends a demand the error test
    /// raised: production resolution decides whether geometry keeps being produced, while the measured error is still
    /// reported. A facet whose interval was never established keeps its own row untouched.
    /// </summary>
    internal static ProductionResolutionAction DecideProductionResolution(
        bool boundEstablished, bool requestedEdgeDemand, string state)
    {
        if (!boundEstablished || requestedEdgeDemand || state != "REQUIRES_REFINEMENT")
        {
            return ProductionResolutionAction.Keep;
        }

        return ProductionResolutionAction.EndDemand;
    }

    /// <summary>
    /// States, in the report, that the published Mesh does not reach the production resolution the texture asks for.
    /// Production resolution and measured error are separate: the Mesh is still published because it is structurally
    /// safe, and this sentence prevents the result from reading as if every texture feature were resolved.
    /// </summary>
    internal static string? DescribeProductionResolution(
        double productionTargetEdge, double? actualMaximumEdge, string modelUnits,
        bool fromRequestedEdge = false)
    {
        if (!double.IsFinite(productionTargetEdge) || productionTargetEdge <= 0.0)
        {
            return null;
        }

        if (actualMaximumEdge is not double actual || !double.IsFinite(actual) || actual <= 0.0 ||
            actual <= productionTargetEdge)
        {
            return null;
        }

        static string Format(double value) =>
            value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

        return "Production resolution not reached: the production target edge is " + Format(productionTargetEdge) +
            " " + modelUnits + " (" + (fromRequestedEdge
                ? "the explicitly requested target edge"
                : "one texel of the decoded texture at the current placement periods") + ")" +
            " and the published Mesh's longest edge is " + Format(actual) + " " + modelUnits +
            ", so features finer than that edge are not resolved at the production scale. The measured error above " +
            "reports what was actually sampled.";
    }

    internal static int CoverageDimension(double period, double meshTargetEdge, int sampleCount)
    {
        // The current Mesh is already tessellated to its active Target Edge. One phase cell per
        // mesh-edge footprint keeps enumeration tied to that geometric resolution; decoded texels
        // only cap the number of cells when the requested density is finer.
        int maximumDensity = sampleCount <= 4 ? sampleCount : Math.Max(1, sampleCount / 2);
        double requestedDensity = period / meshTargetEdge;
        if (!double.IsFinite(requestedDensity) || requestedDensity >= maximumDensity)
        {
            return maximumDensity;
        }

        return Math.Clamp((int)Math.Ceiling(requestedDensity), 1, maximumDensity);
    }

    internal static int WrapCoverageIndex(long index, int dimension)
    {
        long wrapped = index % dimension;
        return (int)(wrapped < 0 ? wrapped + dimension : wrapped);
    }

    internal static bool TryCoverageCellRange(
        double minimum,
        double maximum,
        int dimension,
        out long first,
        out long last)
    {
        first = last = 0;
        double scaledMinimum = (minimum * dimension) - 0.5;
        double scaledMaximum = (maximum * dimension) - 0.5;
        const double MaxExactInteger = 9007199254740991.0;
        if (!double.IsFinite(scaledMinimum) || !double.IsFinite(scaledMaximum) ||
            Math.Abs(scaledMinimum) >= MaxExactInteger || Math.Abs(scaledMaximum) >= MaxExactInteger)
        {
            return false;
        }

        try
        {
            first = checked((long)Math.Floor(Math.BitDecrement(scaledMinimum)));
            last = checked((long)Math.Floor(Math.BitIncrement(scaledMaximum)));
        }
        catch (OverflowException)
        {
            return false;
        }

        return last >= first;
    }

    internal static bool TryBuildProcessedCoverageSamples(
        SpatialProjectionField processedField,
        int width,
        int height,
        ref long sampleReads,
        out double[] samples)
    {
        samples = Array.Empty<double>();
        if (processedField is null || width <= 0 || height <= 0 || width > Array.MaxLength / height)
        {
            return false;
        }

        samples = new double[width * height];
        for (int sampleY = 0; sampleY < height; sampleY++)
        {
            double v = ((double)sampleY + 0.5) / height;
            for (int sampleX = 0; sampleX < width; sampleX++)
            {
                double u = ((double)sampleX + 0.5) / width;
                var coordinates = new SpatialProjectionCoordinates(u, v, u, v, u, v, 0.0, 0.0, 1.0);
                sampleReads = checked(sampleReads + 1L);
                if (!processedField.TrySample(coordinates, out double sample) ||
                    !double.IsFinite(sample) || sample < 0.0 || sample > 1.0)
                {
                    samples = Array.Empty<double>();
                    return false;
                }

                samples[(sampleY * width) + sampleX] = sample;
            }
        }

        return true;
    }

    internal static bool TryBuildCoarseCoverageRanges(
        double[] processedSamples,
        int width,
        int height,
        int coarseWidth,
        int coarseHeight,
        double chartUAllowance,
        double chartVAllowance,
        ref long sampleReads,
        out double[] minimums,
        out double[] maximums)
    {
        minimums = Array.Empty<double>();
        maximums = Array.Empty<double>();
        if (processedSamples is null || width <= 0 || height <= 0 ||
            width > Array.MaxLength / height || processedSamples.Length != width * height ||
            coarseWidth <= 0 || coarseHeight <= 0 || coarseWidth > Array.MaxLength / coarseHeight)
        {
            return false;
        }

        minimums = new double[coarseWidth * coarseHeight];
        maximums = new double[minimums.Length];
        for (int coarseY = 0; coarseY < coarseHeight; coarseY++)
        {
            double v0 = (((double)coarseY + 0.5) / coarseHeight) - chartVAllowance;
            double v1 = (((double)coarseY + 0.5) / coarseHeight) +
                (1.0 / coarseHeight) + chartVAllowance;
            long firstSampleY = (long)Math.Floor(Math.BitDecrement((v0 * height) - 0.5));
            long lastSampleY = (long)Math.Ceiling(Math.BitIncrement((v1 * height) - 0.5));
            for (int coarseX = 0; coarseX < coarseWidth; coarseX++)
            {
                double u0 = (((double)coarseX + 0.5) / coarseWidth) - chartUAllowance;
                double u1 = (((double)coarseX + 0.5) / coarseWidth) +
                    (1.0 / coarseWidth) + chartUAllowance;
                long firstSampleX = (long)Math.Floor(Math.BitDecrement((u0 * width) - 0.5));
                long lastSampleX = (long)Math.Ceiling(Math.BitIncrement((u1 * width) - 0.5));
                double minimumSample = double.PositiveInfinity;
                double maximumSample = double.NegativeInfinity;
                for (long sampleY = firstSampleY; sampleY <= lastSampleY; sampleY++)
                {
                    int wrappedY = WrapCoverageIndex(sampleY, height);
                    for (long sampleX = firstSampleX; sampleX <= lastSampleX; sampleX++)
                    {
                        sampleReads = checked(sampleReads + 1L);
                        double sample = processedSamples[
                            (wrappedY * width) + WrapCoverageIndex(sampleX, width)];
                        minimumSample = Math.Min(minimumSample, sample);
                        maximumSample = Math.Max(maximumSample, sample);
                    }
                }

                int coarseIndex = (coarseY * coarseWidth) + coarseX;
                minimums[coarseIndex] = minimumSample;
                maximums[coarseIndex] = maximumSample;
            }
        }

        return true;
    }

    internal static bool TryGetCoarseCoverageRange(
        double[] minimums,
        double[] maximums,
        int coarseWidth,
        int coarseHeight,
        double minimumU,
        double maximumU,
        double minimumV,
        double maximumV,
        out double minimumSample,
        out double maximumSample)
    {
        minimumSample = double.PositiveInfinity;
        maximumSample = double.NegativeInfinity;
        if (!TryCoverageCellRange(minimumU, maximumU, coarseWidth,
                out long firstX, out long lastX) ||
            !TryCoverageCellRange(minimumV, maximumV, coarseHeight,
                out long firstY, out long lastY))
        {
            return false;
        }

        int xCount = lastX - firstX >= coarseWidth - 1L ? coarseWidth : (int)(lastX - firstX + 1L);
        int yCount = lastY - firstY >= coarseHeight - 1L ? coarseHeight : (int)(lastY - firstY + 1L);
        long startX = xCount == coarseWidth ? 0L : firstX;
        long startY = yCount == coarseHeight ? 0L : firstY;
        for (int yOffset = 0; yOffset < yCount; yOffset++)
        {
            int y = WrapCoverageIndex(startY + yOffset, coarseHeight);
            for (int xOffset = 0; xOffset < xCount; xOffset++)
            {
                int x = WrapCoverageIndex(startX + xOffset, coarseWidth);
                int index = (y * coarseWidth) + x;
                minimumSample = Math.Min(minimumSample, minimums[index]);
                maximumSample = Math.Max(maximumSample, maximums[index]);
            }
        }

        return double.IsFinite(minimumSample) && double.IsFinite(maximumSample) &&
            minimumSample <= maximumSample;
    }

    /// <summary>
    /// Selects the chart one W3 coverage point uses: the region's fixed branch on every axis it has been
    /// assigned and <paramref name="openAxisChart"/> on an axis the partition never opened. The per-cell remap
    /// and the no-crossing region re-projection both call this one rule, so a region's stored points and its
    /// clipped polygons cannot disagree about the chart.
    /// </summary>
    internal static bool TrySelectRegionChart(
        SpatialProjectionPlacement placement,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        SpatialProjectionCoordinates openAxisChart,
        SpatialProjectionBranchSigns branch,
        out SpatialProjectionCoordinates coverage)
    {
        coverage = openAxisChart;
        if (!SpatialProjection.TryWorldToLocalNormal(
                placement, nx, ny, nz,
                out double unitLocalX, out double unitLocalY, out double unitLocalZ))
        {
            return false;
        }

        int ownX = unitLocalX >= 0.0 ? 1 : -1;
        int ownY = unitLocalY >= 0.0 ? 1 : -1;
        int ownZ = unitLocalZ >= 0.0 ? 1 : -1;
        int x = branch.X != 0 ? branch.X : ownX;
        int y = branch.Y != 0 ? branch.Y : ownY;
        int z = branch.Z != 0 ? branch.Z : ownZ;
        if (x == ownX && y == ownY && z == ownZ)
        {
            // The region's fixed branch is this point's own sign on every partitioned axis, so production
            // already is the region chart; an unpartitioned axis keeps today's per-point behaviour here.
            return true;
        }

        if (!SpatialProjection.TryProjectWithBranch(
                placement, px, py, pz, nx, ny, nz,
                new SpatialProjectionBranchSigns(x, y, z),
                out SpatialProjectionCoordinates fixedCoordinates))
        {
            return false;
        }

        // Only a partitioned axis takes the region's fixed chart. An axis the region never partitioned
        // (branch 0) keeps the given pair, so the selection never invents a sign for an open axis.
        coverage = SpatialProjection.SelectCoverageChart(openAxisChart, fixedCoordinates, branch);
        return true;
    }
}

using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Spatial frame snapshots, target evaluation, phase bounds and numerical margins.</summary>
internal static class DisplaceSpatialFrames
{
    /// <summary>
    /// The per-vertex grouping and frames of one Mesh, produced once so that a planning pass can reuse them instead of
    /// recomputing them for every facet trial. The routine that fills it walks every face and vertex, so calling it
    /// inside a loop over the affected facets makes the pass cost O(trials * (faces + vertices)).
    /// </summary>
    internal sealed class SpatialFrameSnapshot
    {
        internal SpatialFrameSnapshot(int[] vertexGroups, Point3d[] groupPositions, double[] angleTotals,
            Vector3d[] weightedNormals)
        {
            VertexGroups = vertexGroups;
            GroupPositions = groupPositions;
            AngleTotals = angleTotals;
            WeightedNormals = weightedNormals;
        }

        internal int[] VertexGroups { get; }

        internal Point3d[] GroupPositions { get; }

        internal double[] AngleTotals { get; }

        internal Vector3d[] WeightedNormals { get; }
    }

    internal static bool TryGetSpatialFrames(
        Mesh source,
        out int[] vertexGroups,
        out Point3d[] positions,
        out double[] angleTotals,
        out Vector3d[] weightedNormals)
    {
        vertexGroups = Array.Empty<int>();
        positions = Array.Empty<Point3d>();
        angleTotals = Array.Empty<double>();
        weightedNormals = Array.Empty<Vector3d>();
        if (source is null || !source.IsValid || source.Vertices.Count == 0 || source.Faces.Count == 0)
        {
            return false;
        }

        var topology = source.TopologyVertices;
        int groupCount = topology.Count;
        if (groupCount <= 0)
        {
            return false;
        }

        vertexGroups = new int[source.Vertices.Count];
        var positionSums = new Vector3d[groupCount];
        var positionCounts = new int[groupCount];
        for (int vertexIndex = 0; vertexIndex < source.Vertices.Count; vertexIndex++)
        {
            int group = topology.TopologyVertexIndex(vertexIndex);
            Point3d point = source.Vertices.Point3dAt(vertexIndex);
            if (group < 0 || group >= groupCount || !DisplaceFacetMetrics.IsFinite(point))
            {
                return false;
            }

            vertexGroups[vertexIndex] = group;
            positionSums[group] += new Vector3d(point.X, point.Y, point.Z);
            positionCounts[group]++;
        }

        angleTotals = new double[groupCount];
        weightedNormals = new Vector3d[groupCount];
        if (!MeshDisplacement.TryAccumulateAngleWeightedNormals(
                source, vertexGroups, angleTotals, weightedNormals))
        {
            return false;
        }

        positions = new Point3d[groupCount];
        for (int group = 0; group < groupCount; group++)
        {
            if (positionCounts[group] == 0)
            {
                return false;
            }

            Vector3d average = positionSums[group] / positionCounts[group];
            positions[group] = new Point3d(average.X, average.Y, average.Z);
        }

        return true;
    }

    internal static bool TryTarget(
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        Point3d point,
        Vector3d normal,
        out double target,
        out string? failure)
    {
        target = 0.0;
        failure = null;
        if (!spatial.TryProject(point.X, point.Y, point.Z,
                normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates coordinates))
        {
            failure = "ProjectionFailed";
            return false;
        }

        if (!processedField.TryDisplacement(coordinates, neutral, height, out target))
        {
            failure = "DisplacementFailed";
            return false;
        }

        return double.IsFinite(target);
    }
    /// <summary>
    /// Upper bound on the phase magnitude the placement can produce. Place computes U = (cos*a + sin*b)/PeriodU +
    /// OffsetU, so BOTH rotated terms are normalised by PeriodU; the earlier bound divided the sine term by PeriodV,
    /// which underestimates U by the period ratio and costs roughly a hundred times on PeriodU 1 against PeriodV 100
    /// with a quarter turn. V is symmetric.
    /// </summary>
    internal static (double MaximumPhaseU, double MaximumPhaseV) ComputePhaseBounds(
        double maximumLocalCoordinate,
        double periodU,
        double periodV,
        double rotationRadians,
        double offsetU,
        double offsetV)
    {
        double cosine = Math.Abs(Math.Cos(rotationRadians));
        double sine = Math.Abs(Math.Sin(rotationRadians));
        double maximumPhaseU = (maximumLocalCoordinate * ((cosine + sine) / periodU)) + Math.Abs(offsetU);
        double maximumPhaseV = (maximumLocalCoordinate * ((sine + cosine) / periodV)) + Math.Abs(offsetV);
        return (maximumPhaseU, maximumPhaseV);
    }

    /// <summary>
    /// Bounds the height-value discrepancy between the direct witness sample and the bilinear-cell
    /// polynomial used by <see cref="DisplaceTriangleBoundSolver.TryBoundTriangle"/>. A normalized gray change of one per adjacent
    /// texel is the conservative field gradient; the resulting margin is in the same height units as
    /// maximumSignedPolynomial, never world-point distance or source-birth lambda error.
    /// </summary>
    internal static bool TryComputeSpatialNumericalMargin(
        Mesh preparedMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        double height,
        double documentAbsoluteTolerance,
        out double numericalMargin,
        out string dominantTerm,
        out double dominantTermValue)
    {
        numericalMargin = 0.0;
        dominantTerm = string.Empty;
        dominantTermValue = 0.0;
        if (preparedMesh is null || spatial is null || decodedField is null || !preparedMesh.IsValid ||
            preparedMesh.Vertices.Count == 0 || preparedMesh.Faces.Count == 0 ||
            decodedField.Width <= 0 || decodedField.Height <= 0 || !double.IsFinite(height) ||
            !double.IsFinite(documentAbsoluteTolerance) || documentAbsoluteTolerance <= 0.0 ||
            !TryGetSpatialFrames(preparedMesh,
                out _, out Point3d[] positions, out double[] angleTotals, out Vector3d[] weightedNormals) ||
            positions.Length == 0 || positions.Length != angleTotals.Length ||
            positions.Length != weightedNormals.Length)
        {
            return false;
        }

        const double UnitRoundoff = 1.1102230246251565e-16;
        const double MaximumAdjacentGrayDelta = 1.0;
        static double Gamma(int operations)
        {
            double product = operations * UnitRoundoff;
            return product < 1.0 ? product / (1.0 - product) : double.PositiveInfinity;
        }

        SpatialProjectionPlacement placement = spatial.Placement;
        double maximumLocalCoordinate = 0.0;
        for (int group = 0; group < positions.Length; group++)
        {
            Point3d point = positions[group];
            Vector3d normal = weightedNormals[group];
            double normalLength = normal.Length;
            if (!DisplaceFacetMetrics.IsFinite(point) || !double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !DisplaceFacetMetrics.IsFinite(normal) || !double.IsFinite(normalLength) || normalLength <= 0.0)
            {
                return false;
            }

            normal /= normalLength;
            if (!DisplaceFacetMetrics.IsFinite(normal))
            {
                return false;
            }

            // The projection places the point in the placement frame first, so the bound must use the local coordinates
            // that Place actually receives, not the world coordinates.
            double dx = point.X - placement.OriginX;
            double dy = point.Y - placement.OriginY;
            double dz = point.Z - placement.OriginZ;
            double localX = Math.Abs((dx * placement.XAxisX) + (dy * placement.XAxisY) + (dz * placement.XAxisZ));
            double localY = Math.Abs((dx * placement.YAxisX) + (dy * placement.YAxisY) + (dz * placement.YAxisZ));
            double localZ = Math.Abs((dx * placement.ZAxisX) + (dy * placement.ZAxisY) + (dz * placement.ZAxisZ));
            maximumLocalCoordinate = Math.Max(maximumLocalCoordinate,
                Math.Max(localX, Math.Max(localY, localZ)));
        }

        (double maximumPhaseU, double maximumPhaseV) = ComputePhaseBounds(
            maximumLocalCoordinate, spatial.PeriodU, spatial.PeriodV,
            spatial.RotationRadians, spatial.OffsetU, spatial.OffsetV);
        const double MaxExactInteger = 9007199254740991.0;
        if (!double.IsFinite(maximumPhaseU) || !double.IsFinite(maximumPhaseV) ||
            Math.Abs(maximumPhaseU * decodedField.Width) >= MaxExactInteger ||
            Math.Abs(maximumPhaseV * decodedField.Height) >= MaxExactInteger)
        {
            return false;
        }

        // Every IP-04 plane is a forward world-coordinate evaluation. These bounds cover the two
        // divisions, rotated products, phase addition, and one absolute subnormal rounding unit per
        // operation; no projected chart is inverted. A unit normal has sum(n_i^4) >= 1/3, so the
        // normalized fourth-power blend remains conditioned even when individual fourth powers
        // underflow. The absolute terms below cover those subnormal powers rather than assuming a
        // relative-error model for them.
        double phaseUError = Gamma(12) * maximumPhaseU + (12.0 * double.Epsilon);
        double phaseVError = Gamma(12) * maximumPhaseV + (12.0 * double.Epsilon);
        double projectionHeightError = 2.0 * Math.Abs(height) * MaximumAdjacentGrayDelta *
            ((decodedField.Width * phaseUError) + (decodedField.Height * phaseVError));

        double powerError = Gamma(3) + (4.0 * double.Epsilon);
        double denominatorError = (3.0 * powerError) +
            (Gamma(2) * (1.0 + (3.0 * powerError)));
        double denominatorFloor = 0.25 - denominatorError;
        if (!double.IsFinite(denominatorFloor) || denominatorFloor <= 0.0)
        {
            return false;
        }

        double weightError = (powerError / denominatorFloor) +
            (denominatorError / (0.25 * denominatorFloor)) +
            (Gamma(1) / denominatorFloor);
        double blendHeightError = Math.Abs(height) * Math.Min(2.0, 3.0 * weightError);
        double imageCoordinateHeightError = 2.0 * Math.Abs(height) * MaximumAdjacentGrayDelta *
            ((Gamma(4) * (decodedField.Width + 0.5)) +
             (Gamma(4) * (decodedField.Height + 0.5)));
        double polynomialHeightValueError = Gamma(128) * 16.0 * Math.Abs(height);
        numericalMargin = projectionHeightError + blendHeightError +
            imageCoordinateHeightError + polynomialHeightValueError;
        // R145: this gate asks whether the interval arithmetic is usable at all, not whether the result is accurate enough.
        // Comparing the margin against the document tolerance conflated the two and skipped production refinement entirely
        // whenever they were comparable; production resolution is decided by the texture's target edge, so only a margin
        // that cannot be computed disqualifies the bound. A large-but-finite margin widens the bound, which the report
        // already states, instead of silently stopping geometry.
        if (!double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            numericalMargin = 0.0;
            return false;
        }

        dominantTerm = "threePlaneProjectionHeightValue";
        dominantTermValue = projectionHeightError;
        if (blendHeightError > dominantTermValue)
        {
            dominantTerm = "normalPowerBlendHeightValue";
            dominantTermValue = blendHeightError;
        }

        if (imageCoordinateHeightError > dominantTermValue)
        {
            dominantTerm = "threePlaneImageCoordinateHeightValue";
            dominantTermValue = imageCoordinateHeightError;
        }

        if (polynomialHeightValueError > dominantTermValue)
        {
            dominantTerm = "barycentricPolynomialHeightValueRoundoff";
            dominantTermValue = polynomialHeightValueError;
        }

        return double.IsFinite(dominantTermValue);
    }

    internal const double MinimumNormalMagnitude = 2.2250738585072014e-308;

    internal static bool TryComputeNormalPowerWeightIntervals(
        double[] minimumQ,
        double[] maximumQ,
        double minimumNormalProjection,
        out double[] minimumWeights,
        out double[] maximumWeights,
        out string? failure)
    {
        minimumWeights = new double[3];
        maximumWeights = new double[3];
        failure = null;
        if (minimumQ is null || maximumQ is null || minimumQ.Length != 3 || maximumQ.Length != 3 ||
            !double.IsFinite(minimumNormalProjection) || minimumNormalProjection <= 0.0)
        {
            failure = "NormalBlendBoundNotQualified";
            return false;
        }

        bool TryFourthPowerBounds(double value, out double lower, out double upper)
        {
            lower = 0.0;
            upper = 0.0;
            if (!double.IsFinite(value) || value < 0.0)
            {
                return false;
            }

            if (value == 0.0)
            {
                return true;
            }

            lower = value;
            upper = value;
            for (int factor = 1; factor < 4; factor++)
            {
                double lowerProduct = lower * value;
                double upperProduct = upper * value;
                if (!double.IsFinite(lowerProduct) || !double.IsFinite(upperProduct))
                {
                    return false;
                }

                lower = lowerProduct > 0.0
                    ? Math.Max(0.0, Math.BitDecrement(lowerProduct))
                    : 0.0;
                upper = Math.BitIncrement(upperProduct);
                if (!double.IsFinite(upper))
                {
                    return false;
                }
            }

            // A low endpoint at or within one ULP of the normal boundary is not used to prove a
            // positive power. Keep the directed high endpoint, which remains tight even for subnormals.
            if (lower < Math.BitIncrement(MinimumNormalMagnitude))
            {
                lower = 0.0;
            }

            return true;
        }

        static double AddLower(double first, double second)
        {
            if (second == 0.0)
            {
                return first;
            }

            double sum = first + second;
            return sum > 0.0 ? Math.Max(0.0, Math.BitDecrement(sum)) : 0.0;
        }

        static double AddUpper(double first, double second)
        {
            if (second == 0.0)
            {
                return first;
            }

            return Math.BitIncrement(first + second);
        }

        double[] minimumAbsPower = new double[3];
        double[] maximumAbsPower = new double[3];
        double sumMinimumPower = 0.0;
        double sumMaximumPower = 0.0;
        for (int component = 0; component < 3; component++)
        {
            if (!double.IsFinite(minimumQ[component]) || !double.IsFinite(maximumQ[component]) ||
                minimumQ[component] > maximumQ[component])
            {
                failure = "NormalBlendBoundNotQualified";
                return false;
            }

            double minimumAbs = minimumQ[component] <= 0.0 && maximumQ[component] >= 0.0
                ? 0.0
                : Math.Min(Math.Abs(minimumQ[component]), Math.Abs(maximumQ[component]));
            double maximumAbs = Math.Max(Math.Abs(minimumQ[component]), Math.Abs(maximumQ[component]));
            if (!TryFourthPowerBounds(minimumAbs, out minimumAbsPower[component], out _) ||
                !TryFourthPowerBounds(maximumAbs, out _, out maximumAbsPower[component]))
            {
                failure = "NormalBlendBoundNotQualified";
                return false;
            }

            sumMinimumPower = AddLower(sumMinimumPower, minimumAbsPower[component]);
            sumMaximumPower = AddUpper(sumMaximumPower, maximumAbsPower[component]);
        }

        if (!TryFourthPowerBounds(minimumNormalProjection,
                out double projectionFourthPowerLower, out double projectionFourthPowerUpper))
        {
            failure = "NormalBlendBoundNotQualified";
            return false;
        }

        double projectionDenominatorFloor = projectionFourthPowerLower > 0.0
            ? Math.Max(0.0, Math.BitDecrement(projectionFourthPowerLower / 3.0))
            : 0.0;
        double minimumDenominator = Math.Max(sumMinimumPower, projectionDenominatorFloor);
        if (!double.IsFinite(minimumDenominator) || minimumDenominator <= 0.0 ||
            minimumDenominator < MinimumNormalMagnitude ||
            !double.IsFinite(sumMaximumPower) || sumMaximumPower <= 0.0)
        {
            failure = minimumDenominator < MinimumNormalMagnitude &&
                (sumMaximumPower > 0.0 || projectionFourthPowerUpper > 0.0)
                ? "NormalBlendSubnormalIntervalNotQualified"
                : "NormalBlendBoundNotQualified";
            return false;
        }

        for (int component = 0; component < 3; component++)
        {
            double otherMaximum = 0.0;
            double otherMinimum = 0.0;
            for (int other = 0; other < 3; other++)
            {
                if (other == component)
                {
                    continue;
                }

                otherMaximum = AddUpper(otherMaximum, maximumAbsPower[other]);
                otherMinimum = AddLower(otherMinimum, minimumAbsPower[other]);
            }

            double lowDenominator = AddUpper(minimumAbsPower[component], otherMaximum);
            double highDenominator = AddLower(maximumAbsPower[component], otherMinimum);
            if (!double.IsFinite(lowDenominator) || !double.IsFinite(highDenominator) ||
                lowDenominator < MinimumNormalMagnitude || highDenominator < MinimumNormalMagnitude)
            {
                failure = "NormalBlendSubnormalIntervalNotQualified";
                return false;
            }

            double lowerRatio = minimumAbsPower[component] == 0.0
                ? 0.0
                : minimumAbsPower[component] / lowDenominator;
            double upperRatio = maximumAbsPower[component] == 0.0
                ? 0.0
                : maximumAbsPower[component] / highDenominator;
            if (!double.IsFinite(lowerRatio) || !double.IsFinite(upperRatio))
            {
                failure = "NormalBlendBoundNotQualified";
                return false;
            }

            minimumWeights[component] = Math.Clamp(
                lowerRatio > 0.0 ? Math.BitDecrement(lowerRatio) : 0.0, 0.0, 1.0);
            maximumWeights[component] = Math.Clamp(
                maximumAbsPower[component] > 0.0 ? Math.BitIncrement(upperRatio) : 0.0, 0.0, 1.0);
        }

        return true;
    }
}

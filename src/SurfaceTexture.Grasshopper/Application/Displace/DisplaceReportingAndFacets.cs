using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Drop ledger, error reporting and W7 facet reconstruction helpers.</summary>
internal static class DisplaceReportingAndFacets
{
    /// <summary>
    /// Counts one stage event into the local measurement ledger: a demand or candidate dropped, a demand ended, or a
    /// pass committed. A null ledger is the normal Manual case, so every call site is a no-op there; the count is
    /// clamped instead of allowed to overflow so a long pathological run can never throw from a counter.
    /// </summary>
    internal static void CountDrop(Dictionary<string, int>? dropLedger, string key, int count = 1)
    {
        if (dropLedger is null || count <= 0)
        {
            return;
        }

        long total = (dropLedger.TryGetValue(key, out int current) ? current : 0L) + count;
        dropLedger[key] = total > int.MaxValue ? int.MaxValue : (int)total;
    }

    /// <summary>
    /// The one culture-invariant sentence an Auto limitation carries: non-zero stage-event counts in ordinal key order,
    /// stating that these are demands or candidates dropped, ended, or committed per refinement stage - not error
    /// bounds and not a fidelity verdict. When an observed residual contradicted its computed region bound, the same
    /// sentence also counts that row as a facet evaluation: it fires once per facet per certification, certification
    /// repeats every pass and on every isolation retry of an unchanged mesh, so the total is an occurrence tally, not
    /// a distinct-facet count. Such a row carries no interval, and no bound was raised to the observation.
    /// </summary>
    internal static string DescribeDropLedger(Dictionary<string, int> dropLedger)
    {
        string entries = dropLedger.Count == 0
            ? "none"
            : string.Join("; ", dropLedger
                .Where(pair => pair.Value > 0)
                .OrderBy(pair => pair.Key, StringComparer.Ordinal)
                .Select(pair => pair.Key + "=" +
                    pair.Value.ToString(System.Globalization.CultureInfo.InvariantCulture)));
        // The count is read from the existing ratio buckets, so no counter is added; zero observations emit no clause
        // and a null ledger never reaches this method, which keeps Manual text byte-identical. The unit is facet
        // evaluations, not facets, because one facet records the contradiction again on every repeated certification.
        long unestablishedBoundFacetEvaluations = 0L;
        foreach (KeyValuePair<string, int> pair in dropLedger)
        {
            if (pair.Key.StartsWith("observedResidualAboveBound/", StringComparison.Ordinal))
            {
                unestablishedBoundFacetEvaluations += pair.Value;
            }
        }

        string unestablishedClause = unestablishedBoundFacetEvaluations > 0L
            ? "; region bounds contradicted by the observed residual: " +
              unestablishedBoundFacetEvaluations.ToString(System.Globalization.CultureInfo.InvariantCulture) +
              (unestablishedBoundFacetEvaluations == 1L ? " facet evaluation" : " facet evaluations") +
              "; those rows carry no interval and are not interval proofs"
            : string.Empty;
        return "W5 refinement stage events: demands or candidates dropped, ended, or committed per refinement " +
            "stage; not error bounds and not a fidelity verdict: " + entries + unestablishedClause;
    }

    internal static bool TryValidateCoveredOriginalFacets(
        DisplaceSpatialFeatureResult coverage,
        Mesh mesh,
        string? contentIdentity,
        double numericalMargin)
    {
        if (coverage is null || mesh is null || !mesh.IsValid || mesh.Faces.Count == 0 ||
            string.IsNullOrWhiteSpace(contentIdentity) || coverage.State != "COVERED" ||
            coverage.ContentIdentity != contentIdentity || coverage.InputBinding is null ||
            coverage.UnqualifiedFacetCount != 0 || coverage.CoverageRows.Count == 0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        var rowsByFace = new Dictionary<int, List<DisplaceSpatialFeatureResult.CoverageRow>>();
        foreach (DisplaceSpatialFeatureResult.CoverageRow row in coverage.CoverageRows)
        {
            if (row is null || row.OriginalFaceIndex < 0 || row.OriginalFaceIndex >= mesh.Faces.Count ||
                row.ContentIdentity != contentIdentity || row.State != "COVERED" ||
                row.NumericalMargin != numericalMargin || !row.LowerBound.HasValue ||
                !double.IsFinite(row.LowerBound.Value) || row.LowerBound.Value < 0.0 ||
                !row.UpperBound.HasValue || !double.IsFinite(row.UpperBound.Value) ||
                row.UpperBound.Value < row.LowerBound.Value || !row.Threshold.HasValue ||
                !double.IsFinite(row.Threshold.Value) || row.Threshold.Value <= 0.0 ||
                // Production resolution and error magnitude are separate: a facet that already meets its production
                // target edge may legitimately carry a measured error above the reporting reference. The error is still
                // measured, bounded and published; it just no longer withholds the production certificate.
                (!row.ProductionResolutionReached && row.UpperBound.Value > row.Threshold.Value))
            {
                return false;
            }

            if (!rowsByFace.TryGetValue(row.OriginalFaceIndex,
                    out List<DisplaceSpatialFeatureResult.CoverageRow>? rows))
            {
                rows = new List<DisplaceSpatialFeatureResult.CoverageRow>();
                rowsByFace.Add(row.OriginalFaceIndex, rows);
            }

            rows.Add(row);
        }

        if (rowsByFace.Count != mesh.Faces.Count)
        {
            return false;
        }

        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            MeshFace face = mesh.Faces[faceIndex];
            if (!rowsByFace.TryGetValue(faceIndex, out List<DisplaceSpatialFeatureResult.CoverageRow>? rows))
            {
                return false;
            }

            if (face.IsTriangle)
            {
                if (rows.Count != 1 || rows[0].W7FacetIdentity != "ABC")
                {
                    return false;
                }

                continue;
            }

            if (!face.IsQuad || rows.Count != 2)
            {
                return false;
            }

            // The owner decides the split; this check asks it for the two identities instead of re-deriving them.
            if (!WholeMeshTrianglePreparation.TryDescribeFace(
                    mesh, faceIndex, out WholeMeshTrianglePreparation.FacetTriangle[] describedFacets) ||
                describedFacets.Length != 2)
            {
                return false;
            }

            if (rows.Count(row => row.W7FacetIdentity == describedFacets[0].FacetIdentity) != 1 ||
                rows.Count(row => row.W7FacetIdentity == describedFacets[1].FacetIdentity) != 1)
            {
                return false;
            }
        }

        return true;
    }

    internal static DisplaceFinalMeshErrorReport DescribeFinalMeshError(
        Mesh sourceMesh,
        Mesh finalMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        string? contentIdentity,
        string modelUnits)
    {
        return FinalMeshErrorReport.Build(
            sourceMesh, finalMesh, spatial, decodedField, processedField, neutral, height,
            documentTolerance, contentIdentity, modelUnits);
    }
    internal static DisplaceAccuracyReport CreateAccuracyReport(
        Mesh mesh,
        DisplaceSpatialFeatureResult coverage,
        string? limitation)
    {
        DisplaceSpatialFeatureResult.CoverageRow[] rows = coverage.CoverageRows.ToArray();
        double[] observedValues = rows.Where(row => row.MaximumPolynomialResidual.HasValue &&
                double.IsFinite(row.MaximumPolynomialResidual.Value))
            .Select(row => row.MaximumPolynomialResidual!.Value).ToArray();
        double[] upperValues = rows.Where(row => row.UpperBound.HasValue &&
                double.IsFinite(row.UpperBound.Value))
            .Select(row => row.UpperBound!.Value).ToArray();
        double[] thresholds = rows.Where(row => row.Threshold.HasValue &&
                double.IsFinite(row.Threshold.Value) && row.Threshold.Value > 0.0)
            .Select(row => row.Threshold!.Value).ToArray();
        double[] normalizedObserved = rows.Where(row => row.MaximumPolynomialResidual.HasValue &&
                double.IsFinite(row.MaximumPolynomialResidual.Value) && row.Threshold.HasValue &&
                double.IsFinite(row.Threshold.Value) && row.Threshold.Value > 0.0)
            .Select(row => row.MaximumPolynomialResidual!.Value / row.Threshold!.Value)
            .Where(double.IsFinite).ToArray();
        double[] normalizedUpper = rows.Where(row => row.UpperBound.HasValue &&
                double.IsFinite(row.UpperBound.Value) && row.Threshold.HasValue &&
                double.IsFinite(row.Threshold.Value) && row.Threshold.Value > 0.0)
            .Select(row => row.UpperBound!.Value / row.Threshold!.Value)
            .Where(double.IsFinite).ToArray();
        // An established interval is the lower and upper bound of the facet's own region, and nothing else. A facet
        // whose certification is not established by that interval and its threshold is uncertified even when the
        // production-resolution ending marked it COVERED, because that ending says "produced as far as asked" and
        // never says the measured residual is small.
        static bool IntervalEstablished(DisplaceSpatialFeatureResult.CoverageRow row) =>
            row.UpperBound.HasValue && double.IsFinite(row.UpperBound.Value) &&
            row.LowerBound.HasValue && double.IsFinite(row.LowerBound.Value);
        static bool Certified(DisplaceSpatialFeatureResult.CoverageRow row) =>
            row.State == "COVERED" && IntervalEstablished(row) &&
            row.Reason != "ResidualBoundNotEstablished" &&
            row.Threshold.HasValue && row.UpperBound.HasValue && row.UpperBound.Value <= row.Threshold.Value;

        // The accuracy condition the solve decided on is the same aggregate rule as before this report change.
        bool certified = coverage.State == "COVERED" && coverage.UnqualifiedFacetCount == 0 && rows.Length > 0 &&
            rows.All(row => row.State == "COVERED" && row.UpperBound.HasValue && row.LowerBound.HasValue &&
                            row.Reason != "ResidualBoundNotEstablished" &&
                            row.Threshold.HasValue && row.UpperBound.Value <= row.Threshold.Value);
        // A model-wide bound exists only when the certification state itself is acceptable, it examined every facet,
        // every examined facet produced a coverage row with an established interval, and no facet was left unqualified.
        // An aborted certification leaves fewer rows than examined facets, and the maximum over the rows that happen to
        // have an interval describes only those facets, so it must stay a partial maximum. A complete row pass that the
        // binding check then invalidated keeps the counts equal and every interval established but is not a certificate.
        bool modelBoundEstablished = coverage.State is "COVERED" or "REQUIRES_REFINEMENT" &&
            rows.Length > 0 && rows.Length == coverage.ExaminedFacetCount &&
            coverage.UnqualifiedFacetCount == 0 && rows.All(IntervalEstablished);
        int unestablishedIntervals = rows.Count(row => !IntervalEstablished(row));
        int productionEndedAboveThreshold = rows.Count(row =>
            row.ProductionResolutionReached && IntervalEstablished(row) && row.Threshold.HasValue &&
            row.UpperBound.HasValue && row.UpperBound.Value > row.Threshold.Value);
        // Count from the examined facets, so a facet that produced no coverage row at all is still uncertified.
        int remaining = Math.Max(coverage.UnqualifiedFacetCount,
            coverage.ExaminedFacetCount - rows.Count(Certified));

        double? effectiveEdge = mesh is not null && DisplaceFacetMetrics.TryMaxSurfaceEdge(mesh, out double maxEdge)
            ? maxEdge
            : null;

        return new DisplaceAccuracyReport(
            observedValues.Length == 0 ? null : observedValues.Max(),
            modelBoundEstablished ? upperValues.Max() : null,
            upperValues.Length == 0 ? null : upperValues.Max(),
            upperValues.Length,
            coverage.ExaminedFacetCount,
            rows.Length,
            unestablishedIntervals,
            productionEndedAboveThreshold,
            thresholds.Length == 0 ? null : thresholds.Max(),
            normalizedObserved.Length == 0 ? null : normalizedObserved.Max(),
            modelBoundEstablished && normalizedUpper.Length == rows.Length ? normalizedUpper.Max() : null,
            remaining,
            effectiveEdge,
            certified,
            certified ? null : limitation ?? "ThresholdNotCertified");
    }

    /// <summary>
    /// The coverage decision in one line: the aggregate state, how many rows share it, and the most common
    /// per-row reasons. It describes what the certifier decided; it never changes that decision.
    /// </summary>
    internal static string DescribeCoverageDecision(DisplaceSpatialFeatureResult coverage)
    {
        ArgumentNullException.ThrowIfNull(coverage);
        DisplaceSpatialFeatureResult.CoverageRow[] rows = coverage.CoverageRows.ToArray();
        if (rows.Length == 0)
        {
            return "state=" + coverage.State + "; no coverage rows";
        }

        int requiresRefinement = rows.Count(row => row.State == "REQUIRES_REFINEMENT");
        int covered = rows.Count(row => row.State == "COVERED");
        string[] reasons = rows
            .Select(row => row.Reason ?? row.State)
            .GroupBy(reason => reason, StringComparer.Ordinal)
            .OrderByDescending(group => group.Count())
            .ThenBy(group => group.Key, StringComparer.Ordinal)
            .Take(3)
            .Select(group => group.Key + " x" + group.Count().ToString(System.Globalization.CultureInfo.InvariantCulture))
            .ToArray();

        return "state=" + coverage.State +
            "; failure=" + (coverage.Failure ?? "none") +
            "; rows=" + rows.Length.ToString(System.Globalization.CultureInfo.InvariantCulture) +
            "; covered=" + covered.ToString(System.Globalization.CultureInfo.InvariantCulture) +
            "; requiresRefinement=" + requiresRefinement.ToString(System.Globalization.CultureInfo.InvariantCulture) +
            "; reasons=" + string.Join(" | ", reasons);
    }

    internal static bool TryGetW7FacetIdentities(Mesh mesh, int faceIndex, out string[] identities) =>
        WholeMeshTrianglePreparation.TryGetFacetIdentities(mesh, faceIndex, out identities);

    /// <summary>
    /// The canonical triangle view of a prepared mesh is owned by <see cref="WholeMeshTrianglePreparation"/>; this
    /// forwards so every existing caller keeps its entry point while the mapping has one owner.
    /// </summary>
    internal static bool TryGetW7FacetCorners(
        Mesh mesh,
        int faceIndex,
        string facetIdentity,
        out int[] corners) =>
        WholeMeshTrianglePreparation.TryGetFacetCorners(mesh, faceIndex, facetIdentity, out corners);

    /// <summary>
    /// The point to create for a refinement mark. When the item that owns the original surface is available and the
    /// mark carries its source parameter, the surface is evaluated there and that point is used; otherwise the
    /// chord is the only answer a coarse mesh can give.
    /// </summary>
    /// <summary>Which of the two placements a mark received; only Evaluated is read now.</summary>
    internal enum SourceBirthOutcome
    {
        Evaluated,
        NoMarkParameter,
        MapUnavailable,
        EvaluationFailed
    }

    /// <summary>
    /// The point to create for a refinement mark, asked through the one seam that knows where the original
    /// surface is. The chord is returned whenever the mark has no parameter, the source cannot be evaluated, or the
    /// evaluation fails - each of those is a distinct outcome, so a caller that keeps the chord knows why.
    /// </summary>
    internal static Point3d TrySelectSurfaceBirthPoint(
        SourcePointEvaluator? evaluator,
        int originalPreparedFace,
        Point2d? sourceUv,
        Point3d chordPoint,
        out SourceBirthOutcome outcome)
    {
        outcome = SourceBirthOutcome.MapUnavailable;
        if (sourceUv is not { } uv || !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
        {
            outcome = SourceBirthOutcome.NoMarkParameter;
            return chordPoint;
        }

        if (evaluator is null)
        {
            return chordPoint;
        }

        if (!evaluator.TryEvaluate(originalPreparedFace, uv, out Point3d point) || !DisplaceFacetMetrics.IsFinite(point))
        {
            outcome = SourceBirthOutcome.EvaluationFailed;
            return chordPoint;
        }

        outcome = SourceBirthOutcome.Evaluated;
        return point;
    }

    internal static bool TryReconstructFacePoint(Mesh mesh, int faceIndex, double[] faceLambda, out Point3d point)
    {
        point = Point3d.Unset;
        if (mesh is null || faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        MeshFace face = mesh.Faces[faceIndex];
        int cornerCount = face.IsQuad ? 4 : 3;
        Span<int> corners = stackalloc int[4];
        corners[0] = face.A;
        corners[1] = face.B;
        corners[2] = face.C;
        corners[3] = face.D;
        return TryReconstructFacePointFromCorners(
            corners[..cornerCount],
            corner => mesh.Vertices.Point3dAt(corner),
            faceLambda,
            out point);
    }

    internal static bool TryReconstructFacePoint(
        ObservationMeshData mesh,
        int faceIndex,
        IReadOnlyList<double> faceLambda,
        out Point3d point)
    {
        point = Point3d.Unset;
        if (faceIndex < 0 || faceIndex >= mesh.FaceCount)
        {
            return false;
        }

        int offset = faceIndex * 4;
        int cornerCount = mesh.FaceIsQuad[faceIndex] ? 4 : 3;
        Span<int> corners = stackalloc int[4];
        corners[0] = mesh.FaceCornersFlat[offset];
        corners[1] = mesh.FaceCornersFlat[offset + 1];
        corners[2] = mesh.FaceCornersFlat[offset + 2];
        corners[3] = mesh.FaceCornersFlat[offset + 3];
        return TryReconstructFacePointFromCorners(
            corners[..cornerCount],
            corner => corner >= 0 && corner < mesh.VertexCount ? mesh.Vertices[corner] : Point3d.Unset,
            faceLambda,
            out point);
    }

    internal static bool TryReconstructFacePointFromCorners(
        ReadOnlySpan<int> corners,
        Func<int, Point3d> vertexLookup,
        IReadOnlyList<double> faceLambda,
        out Point3d point)
    {
        point = Point3d.Unset;
        if (faceLambda is null || faceLambda.Count != DisplaceQuality.LambdaComponents ||
            corners.Length is not (3 or 4))
        {
            return false;
        }

        double lambdaSum = 0.0;
        for (int component = 0; component < DisplaceQuality.LambdaComponents; component++)
        {
            double w = faceLambda[component];
            if (!double.IsFinite(w) || w < 0.0 || (component >= corners.Length && w != 0.0))
            {
                return false;
            }

            lambdaSum += w;
        }

        if (Math.Abs(lambdaSum - 1.0) > 1.0e-12)
        {
            return false;
        }

        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        for (int corner = 0; corner < corners.Length; corner++)
        {
            Point3d vertex = vertexLookup(corners[corner]);
            if (!DisplaceFacetMetrics.IsFinite(vertex))
            {
                return false;
            }

            x += faceLambda[corner] * vertex.X;
            y += faceLambda[corner] * vertex.Y;
            z += faceLambda[corner] * vertex.Z;
        }

        point = new Point3d(x, y, z);
        return DisplaceFacetMetrics.IsFinite(point);
    }

    /// <summary>
    /// Whether a current vertex was created by evaluating the original surface. Such a vertex is validated against
    /// the surface it was placed on, not against the coarse chord: requiring a surface point to sit on the chord is
    /// exactly the constraint that keeps a curved source from being followed.
    /// </summary>
    internal static bool IsSourcePlacedVertex(W5RefinementBirth? birth, int vertexIndex) =>
        birth?.SourcePlacedByCurrentVertex is { } placed &&
        vertexIndex >= 0 && vertexIndex < placed.Length && placed[vertexIndex];

    internal static bool IsLambdaInsideW7Facet(Mesh mesh, int faceIndex, string facetIdentity, double[] faceLambda)
    {
        if (!TryGetW7FacetCorners(mesh, faceIndex, facetIdentity, out int[] facetCorners) ||
            faceLambda is null || faceLambda.Length != DisplaceQuality.LambdaComponents)
        {
            return false;
        }

        int[] faceCorners = DisplaceBirthSeeding.FaceCorners(mesh.Faces[faceIndex]);
        var used = new HashSet<int>(facetCorners);
        for (int corner = 0; corner < faceCorners.Length; corner++)
        {
            if (!used.Contains(faceCorners[corner]) && faceLambda[corner] != 0.0)
            {
                return false;
            }
        }

        return Enumerable.Range(faceCorners.Length, DisplaceQuality.LambdaComponents - faceCorners.Length)
            .All(component => faceLambda[component] == 0.0);
    }

    internal static bool TryGetCommonW7FacetIdentity(
        Mesh mesh,
        int faceIndex,
        IReadOnlyList<double[]> faceLambdas,
        out string facetIdentity)
    {
        facetIdentity = string.Empty;
        if (faceLambdas is null || faceLambdas.Count == 0 ||
            !TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
        {
            return false;
        }

        string[] matches = identities.Where(identity => faceLambdas.All(lambda =>
            IsLambdaInsideW7Facet(mesh, faceIndex, identity, lambda))).ToArray();
        if (matches.Length != 1)
        {
            return false;
        }

        facetIdentity = matches[0];
        return true;
    }

    internal static bool TryGetW7FacetCount(Mesh mesh, out int facetCount)
    {
        facetCount = 0;
        if (mesh is null || mesh.Faces.Count == 0)
        {
            return false;
        }

        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (!TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
            {
                facetCount = 0;
                return false;
            }

            facetCount = checked(facetCount + identities.Length);
        }

        return true;
    }
}

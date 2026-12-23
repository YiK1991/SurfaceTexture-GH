using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Budget admission, face-law reverse-solve and native-seed selection policy for Whole Compute.</summary>
internal static class DisplaceWholeNativeSeedPlanner
{
    internal static bool NativeSeedFitsAdmissionBudget(Mesh baselineMesh, double seedEdge, out string? refusal)
    {
        if (baselineMesh is null || !baselineMesh.IsValid ||
            !double.IsFinite(seedEdge) || seedEdge <= 0.0)
        {
            refusal = "Native seed refused: no valid baseline mesh or seed edge to project from.";
            return false;
        }

        // A native source build allocates no Local construction, so the Local term must not be charged for it.
        double projectedBytes = DisplaceQuality.ProjectedCost(
            baselineMesh, seedEdge, DisplaceQualityScope.Whole);
        return NativeSeedProjectionFits(projectedBytes, DisplaceQuality.AdmissionCostLimit, seedEdge, out refusal);
    }

    /// <summary>The numeric half of <see cref="NativeSeedFitsAdmissionBudget"/>, so the rule is testable without a Mesh.</summary>
    internal static bool NativeSeedProjectionFits(
        double projectedBytes, double admissionLimit, double seedEdge, out string? refusal)
    {
        refusal = null;
        if (double.IsFinite(projectedBytes) && projectedBytes > 0.0 &&
            double.IsFinite(admissionLimit) && admissionLimit > 0.0 &&
            projectedBytes <= admissionLimit)
        {
            return true;
        }

        string projected = double.IsFinite(projectedBytes)
            ? projectedBytes.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
            : "an unbounded payload";
        refusal = "Native seed refused: a " +
            seedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
            " mm seed projects " + projected + " bytes, above the " +
            admissionLimit.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
            "-byte admission limit. The validated resident mesh is kept instead; raise the target edge or reduce the source.";
        return false;
    }

    /// <summary>Keep the validated resident Mesh when its optional native density rebuild is unavailable.</summary>
    internal static PreparedGeometryItem SelectManualNativeSeedOrBaseline(
        PreparedGeometryItem baseline,
        GeometryPreparationOutcome nativePreparation,
        out string? limitation)
    {
        ArgumentNullException.ThrowIfNull(baseline);
        if (nativePreparation.Prepared is { } native && !ReferenceEquals(native, baseline))
        {
            limitation = null;
            return native;
        }

        if (nativePreparation.Prepared is { } samePrepared && ReferenceEquals(samePrepared, baseline))
        {
            limitation = null;
            return baseline;
        }

        limitation = DescribeManualNativeSeedLimitation(nativePreparation.Failure?.ToString() ??
            "Native preparation returned no result");
        return baseline;
    }

    internal static string DescribeManualNativeSeedLimitation(string detail) =>
        "FEATURE_UNMET: Native density seed unavailable (" + detail +
        "); PNG displacement continued from the retained legal baseline.";

    /// <summary>Only a base-topology floor over the existing resource limit withholds the current source Mesh.</summary>
    internal static GeometryItemResult? ApplySourceBudgetGuard(
        GeometryItemIdentity identity,
        DisplaceQualityGuardResult guard)
    {
        if (guard.State != DisplaceQualityGuardState.BaseTopologyBlocked)
        {
            return null;
        }

        // Only an actual resource refusal is reported as one. An invalid or unmeasurable source Mesh tells the user
        // something they can act on, instead of advice to free memory for a problem memory cannot fix.
        GeometryPreparationFailure failure = guard.BlockReason switch
        {
            DisplaceQualityBlockReason.InvalidMesh => GeometryPreparationFailure.InvalidWorkingMesh,
            DisplaceQualityBlockReason.UnmeasurableEdge => GeometryPreparationFailure.QualityGuardEdgeUnmeasurable,
            DisplaceQualityBlockReason.InvalidRequest => GeometryPreparationFailure.DisplaceTargetEdgeInvalid,
            DisplaceQualityBlockReason.InternalContractViolation => GeometryPreparationFailure.QualityGuardContractViolation,
            _ => GeometryPreparationFailure.SourceResourceLimitExceeded,
        };
        return GeometryItemResult.Failed(identity, failure);
    }

    /// <summary>
    /// The face budget the Auto target reverse-solves its edge from. It is the measured ~50 s interactive budget,
    /// fitted on a 100 mm Box host series: 25 mm -> 738 faces / 20.1 s, 12.5 mm -> 2954 faces / 32.1 s and
    /// 6.25 mm -> 12662 faces / 172.5 s, which bracket ~5000 faces at roughly 50 s and place the superlinear
    /// wall-clock knee just above that count. The budget edge is used two ways: as the seed hint where the image has
    /// no exact repeat (seed = max(one-texel need, budget edge)), and as the refinement target floor on every Auto run
    /// (target = max(one-texel need, budget edge), including exact-repeat images). The law over-predicts on the Auto
    /// target path: the Auto run at target 9.606 mm published 3284 faces, about 0.66x the 5000 faces this constant
    /// predicts. This constant is therefore a conservative budget, not a face guarantee.
    /// </summary>
    internal const double SeedFaceBudget = 5000.0;

    /// <summary>
    /// The measured faces per model-unit area from the same 100 mm Box host series (25, 12.5 and 6.25 mm):
    /// 7.69 * surfaceArea / edge^2 fits 738, 2954 and 12662 faces within 7%. It turns the face budget into an edge.
    /// It is fitted on that host series, not on the Auto target path: at the Auto target 9.606 mm it predicts
    /// ~5000 faces while the run published 3284, so the reverse-solved edge is a conservative budget, not a face
    /// guarantee.
    /// </summary>
    internal const double AutoNativeSeedFacesPerArea = 7.69;

    internal const double AutoNativeSeedSamplesPerMotif = 2.72;
    internal const double AutoNativeSeedMesherOvershoot = 1.24;


    /// <summary>
    /// The true area of the prepared baseline Mesh: the sum of its triangle areas, with quads split along their
    /// stored diagonal. It is not a bounding-box estimate or a face count.
    /// </summary>
    internal static double MeasureSurfaceArea(Mesh mesh)
    {
        double area = 0.0;
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            MeshFace face = mesh.Faces[faceIndex];
            Point3d a = mesh.Vertices.Point3dAt(face.A);
            Point3d b = mesh.Vertices.Point3dAt(face.B);
            Point3d c = mesh.Vertices.Point3dAt(face.C);
            area += TriangleArea(a, b, c);

            if (face.IsQuad)
            {
                area += TriangleArea(a, c, mesh.Vertices.Point3dAt(face.D));
            }
        }

        return area;
    }

    private static double TriangleArea(Point3d a, Point3d b, Point3d c)
    {
        Vector3d ab = b - a;
        Vector3d ac = c - a;
        return 0.5 * Vector3d.CrossProduct(ab, ac).Length;
    }

    /// <summary>
    /// Turns the measured face law into the finest edge the face budget can afford, then takes the coarser of that
    /// edge and the image's one-texel edge: the texel edge is how fine the texture needs the mesh to be, the budget
    /// edge is how fine this Solve can afford, and the seed must satisfy both. <paramref name="reverseSolvedEdge"/>
    /// is returned separately for the measurement text, so the selected edge is never mistaken for the budget edge.
    /// </summary>
    internal static double? ReverseSolveAutoNativeSeedEdge(
        double surfaceArea,
        double oneTexelEdge,
        out double reverseSolvedEdge)
    {
        reverseSolvedEdge = double.NaN;
        if (!double.IsFinite(surfaceArea) || surfaceArea <= 0.0 ||
            !double.IsFinite(oneTexelEdge) || oneTexelEdge <= 0.0)
        {
            return null;
        }

        double budgetEdge = Math.Sqrt(AutoNativeSeedFacesPerArea * surfaceArea / SeedFaceBudget);
        if (!double.IsFinite(budgetEdge) || budgetEdge <= 0.0)
        {
            return null;
        }

        reverseSolvedEdge = budgetEdge;
        return Math.Max(budgetEdge, oneTexelEdge);
    }

    internal static double? ScaleAutoNativeSeedHint(double projectedMotifPeriod)
    {
        if (!double.IsFinite(projectedMotifPeriod) || projectedMotifPeriod <= 0.0)
        {
            return null;
        }

        double requestedEdge = projectedMotifPeriod / (AutoNativeSeedSamplesPerMotif * AutoNativeSeedMesherOvershoot);
        return double.IsFinite(requestedEdge) && requestedEdge > 0.0 ? requestedEdge : null;
    }

    /// <summary>Keep the valid current source when an optional Auto native seed cannot be prepared.</summary>
    internal static PreparedGeometryItem SelectAutoNativeSeedOrBaseline(
        PreparedGeometryItem baseline,
        GeometryPreparationOutcome densePreparation,
        out string? limitation)
    {
        ArgumentNullException.ThrowIfNull(baseline);
        if (densePreparation.Prepared is { } dense && !ReferenceEquals(dense, baseline))
        {
            DisplaceWholeCompute.ReleasePreparedSource(baseline);
            limitation = null;
            return dense;
        }

        if (densePreparation.Prepared is { } samePrepared && ReferenceEquals(samePrepared, baseline))
        {
            limitation = null;
            return baseline;
        }

        string failure = densePreparation.Failure?.ToString() ?? "inconsistent preparation state";
        limitation = "Dense native rebuild unavailable (" + failure +
            "); PNG displacement continued from the retained legal baseline.";
        return baseline;
    }

    internal static void RecordSeedDisabled(WholeComputeObservationBuilder? observation)
    {
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            false, "No native rebuild was attempted because Auto Target Edge and spatial mapping were not both active.",
            false, "No native candidate was generated because the Auto native-seed path was not active.",
            false, "No Auto native candidate was available to adopt.",
            false, "No failed rebuild required a fallback; the current baseline remained selected."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, "Auto Native seeding was not enabled for this Solve.");
    }

    internal static void RecordSeedUnavailable(WholeComputeObservationBuilder? observation, string seedEstimate)
    {
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            false, "No native rebuild was attempted because no usable seed edge was derived: " + seedEstimate,
            false, "No native candidate was generated because no usable seed edge was derived.",
            false, "No native candidate was available to adopt because no rebuild was attempted.",
            false, "No failed rebuild required a fallback; the baseline remained selected because no rebuild was attempted."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, "No Auto Native seed was selected: " + seedEstimate);
    }

    internal static void RecordSeedBudgetRefused(WholeComputeObservationBuilder? observation)
    {
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            false, "No native rebuild was attempted because W4 did not admit a safe seed edge.",
            false, "No native candidate was generated because W4 did not admit a seed edge.",
            false, "No native candidate was available to adopt because no rebuild was attempted.",
            false, "No failed rebuild required a fallback; W4 left the legal baseline selected."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, "W4 did not admit a Native seed; no rebuild ran.");
    }

    internal static void RecordSeedAdmissionRefused(WholeComputeObservationBuilder? observation, string refusal)
    {
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            false, "No native rebuild was attempted because the seed did not fit the admission envelope.",
            false, "No native candidate was generated because the seed was refused.",
            false, "No native candidate was available to adopt because no rebuild was attempted.",
            false, "No failed rebuild required a fallback; the legal baseline remained selected."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, refusal);
    }

    internal static void RecordSeedAttempted(
        WholeComputeObservationBuilder? observation,
        PreparedGeometryItem baseline,
        PreparedGeometryItem? nativeCandidate,
        PreparedGeometryItem selectedPrepared,
        GeometryPreparationOutcome densePreparation,
        double selectedSeedEdge,
        string? sourceRebuildLimitation)
    {
        bool generated = nativeCandidate is not null && !ReferenceEquals(nativeCandidate, baseline);
        if (generated && nativeCandidate is { } generatedCandidate)
            observation?.ObserveMesh(WholeComputeStage.NativeSeed, generatedCandidate.Mesh, generatedCandidate.SourceEvaluationMap, generatedCandidate);
        else
            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, "Auto Native seed preparation did not produce a candidate: " + densePreparation.Failure + ".");
        bool adopted = generated && ReferenceEquals(selectedPrepared, nativeCandidate);
        bool fellBack = !adopted;
        string failureReason = densePreparation.Failure?.ToString() ?? "no distinct prepared candidate was returned";
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            true, "GeometrySourcePreparer.Prepare ran for the Auto-selected seed edge " +
                selectedSeedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " " +
                baseline.DocumentSettings.ModelUnits + " because the non-Mesh baseline was coarser.",
            generated, generated ? "GeometrySourcePreparer.Prepare returned a distinct native-seed candidate."
                : "GeometrySourcePreparer.Prepare returned no distinct candidate: " + failureReason + ".",
            adopted, adopted ? "SelectAutoNativeSeedOrBaseline selected the generated native-seed candidate."
                : generated ? "The generated candidate was not selected; the legal baseline remained selected."
                : "No distinct candidate was generated and the legal baseline remained selected: " + failureReason + ".",
            fellBack, fellBack ? sourceRebuildLimitation ?? (generated
                ? "The generated candidate was not adopted; the legal baseline was retained."
                : "The Auto native-seed attempt returned no candidate: " + failureReason + "; the legal baseline was retained.")
                : "No baseline fallback occurred because the generated native-seed candidate was selected."));
    }

    internal static void RecordSeedSkipped(WholeComputeObservationBuilder? observation, GeometrySourceKind sourceKind)
    {
        string reason = sourceKind == GeometrySourceKind.Mesh
            ? "The source is already a Mesh; no native Brep rebuild ran."
            : "The legal baseline was already no coarser than the selected Native seed edge; no rebuild ran.";
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            false, reason, false, "No native candidate was generated because a rebuild was not needed.",
            false, "No new native candidate was available to adopt; the existing legal source remained selected.",
            false, "No failed rebuild required a fallback; the existing legal source remained selected."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, reason);
    }

    internal static double? FinalizeNonPeriodicSeed(
        Mesh sourceMesh, DisplaceTargetEdgeEstimate texelEstimate,
        int? motifTexelsU, int? motifTexelsV, out string measurement)
    {
        string u = motifTexelsU?.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "unknown";
        string v = motifTexelsV?.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "unknown";
        static string Num(double val) => val.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        if (texelEstimate.RequestedEdge is not { } texelEdge || !double.IsFinite(texelEdge) || texelEdge <= 0.0)
        {
            measurement = "Auto native seed UNMET: the exact repeat period is not fully known (U=" + u + ", V=" + v +
                " texels) and the projected physical footprint could not be measured (" + texelEstimate.Failure + ").";
            return null;
        }
        double surfaceArea = MeasureSurfaceArea(sourceMesh);
        if (!double.IsFinite(surfaceArea) || surfaceArea <= 0.0)
        {
            measurement = "Auto native seed UNMET: the exact repeat period is not fully known (U=" + u + ", V=" + v +
                " texels) and the prepared baseline's surface area could not be measured by summing its triangle areas.";
            return null;
        }
        double? selectedEdge = ReverseSolveAutoNativeSeedEdge(surfaceArea, texelEdge, out double reverseSolvedEdge);
        if (selectedEdge is not { } seedEdge || !double.IsFinite(seedEdge) || seedEdge <= 0.0)
        {
            measurement = "Auto native seed UNMET: the exact repeat period is not fully known (U=" + u + ", V=" + v +
                " texels) and the budget reverse solve did not yield a finite positive edge.";
            return null;
        }
        bool both = motifTexelsU is null && motifTexelsV is null;
        string boundText = texelEdge > reverseSolvedEdge ? "the texture's one-texel edge bound it" : "the affordable face budget bound it";
        string budgetText = "budget reverse solve used " + Num(SeedFaceBudget) +
            " faces (the measured ~50 s interactive budget, from host points 738 faces/20.1 s, 2954/32.1 s and 12662/172.5 s), " +
            Num(AutoNativeSeedFacesPerArea) + " faces per model-unit area and the prepared baseline's true triangle area " +
            Num(surfaceArea) + " model units^2 to reverse-solve edge " + Num(reverseSolvedEdge) +
            " model units; the seed is the coarser of the texture's one-texel need and the affordable budget edge, so selected edge " +
            Num(seedEdge) + " = max(reverse-solved " + Num(reverseSolvedEdge) + ", one-texel " + Num(texelEdge) + ") and " + boundText + ".";
        string sourceText = both
            ? "the exact repeat period is not known on either axis (U=" + u + ", V=" + v + " texels), so one sample per texel is the finest detail the image can carry: "
            : "the exact repeat period is not fully known (U=" + u + ", V=" + v + " texels), so the axis that has no period falls back to one sample per texel and the axis that has one keeps its own motif count: ";
        measurement = "Auto native seed derived a hint from the image's own pixel grid because " + sourceText +
            Num(texelEdge) + "; " + budgetText + " The published longest edge may still be set by facets whose coverage proof fails, so it need not equal this " +
            Num(seedEdge) + " target; structure finer than this " + Num(seedEdge) + " target edge is not established by this density.";
        return seedEdge;
    }

    internal static string FormatPeriodicSeedMeasurement(
        double requestedEdge, int periodU, int periodV, double physicalPeriodU, double physicalPeriodV, double motifEdge) =>
        "Auto native seed selected hint " + requestedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        " from exact decoded motif periods U=" + periodU.ToString(System.Globalization.CultureInfo.InvariantCulture) +
        " texels (" + physicalPeriodU.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        " mapping units), V=" + periodV.ToString(System.Globalization.CultureInfo.InvariantCulture) + " texels (" +
        physicalPeriodV.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        " mapping units), and W3's projected physical motif period " +
        motifEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        "; target density=" + AutoNativeSeedSamplesPerMotif.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        " samples per motif after the observed " + AutoNativeSeedMesherOvershoot.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
        "x native mesher overshoot; structure finer than this " +
        requestedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " target edge is not established by this density.";
}

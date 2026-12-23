using System;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Formats operator-facing Auto/Manual Target Edge, coverage and limitation reports for Whole Compute.</summary>
internal static class DisplaceWholeReportFormatter
{
    internal static string? DescribeAutoTargetEdgeDecision(
        DisplaceWholeComputeInputs inputs,
        DisplaceTargetEdgeEstimate estimate,
        DisplaceQualityGuardResult guard,
        double periodU,
        double periodV,
        TextureField decoded,
        string modelUnits,
        string? contentIdentity)
    {
        ArgumentNullException.ThrowIfNull(inputs);
        if (!inputs.AutoTargetEdge) return null;

        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string selected = guard.EffectiveEdge is double effective
            ? Number(effective) + " " + units
            : "unavailable";
        string estimateText = estimate.RequestedEdge is double requested
            ? Number(requested) + " " + units
            : "unavailable (" + estimate.Failure + ")";
        string identity = string.IsNullOrWhiteSpace(contentIdentity) ? "unavailable" : contentIdentity;
        string residentMemory = guard.ResidentMemoryBytes is double bytes
            ? Number(bytes) + " bytes"
            : "unavailable";
        string reason = estimate.RequestedEdge.HasValue
            ? "W4 retains the W3 edge request and W5 admits each real candidate from its W4 live-set facts"
            : "the W3 estimate was unavailable, so W5 continues coverage refinement without a pre-build edge hint";

        return "Auto Target Edge selected " + selected + " as the W4-admitted one-texel request; that request is not by itself the refinement target. " +
            reason + ". The Auto target rule uses max(one-texel need, affordable face-budget edge): the pixel-grid " +
            "seed and the refinement target both take it from the measured face law and the same SeedFaceBudget. " +
            "The coarser edge binds, and the refinement limitation names the budget edge when that one is coarser, " +
            "while the one-texel need is the binding edge when it is coarser. The periodic-image path keeps its " +
            "motif-derived seed hint, but its refinement target shares that same cap, so an exact-repeat image is " +
            "bounded and coarsened by it too. W3 one-texel world footprint estimate " +
            estimateText + " from the current decoded image " + decoded.Width.ToString(System.Globalization.CultureInfo.InvariantCulture) + " x " +
            decoded.Height.ToString(System.Globalization.CultureInfo.InvariantCulture) + " texels (content identity " + identity +
            ") and physical repeat periods U=" + Number(periodU) + ", V=" + Number(periodV) + " " + units +
            "; current resident Mesh memory estimate " + residentMemory +
            ". The W3 footprint uses image dimensions and mapping periods, not pixel intensity or Height; W5 coverage still uses the decoded image and current Height.";
    }

    internal static string? DescribeAutoTargetEdgeLimitation(
        DisplaceQualityGuardResult guard,
        string modelUnits)
    {
        if (guard.State != DisplaceQualityGuardState.AutoBudgetLimited)
        {
            return null;
        }

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string selected = guard.EffectiveEdge is double effective
            ? effective.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " " + units
            : "unavailable";
        return "W4 resource budget coarsened Auto Target Edge to " + selected +
            "; the current-resolution Mesh remains the published Result.";
    }

    /// <summary>
    /// When the measured face budget is coarser than the image's one-texel need, the report must name the edge the
    /// solve actually targeted and say that finer structure is not established, so a budget-bounded Mesh cannot read
    /// as a fully resolved one. The same cap applies to the periodic-image refinement, so that branch is disclosed
    /// as coarsened too instead of reading as fully resolved.
    /// </summary>
    internal static string? DescribeAutoRefinementBudgetLimitation(
        double? oneTexelEdge,
        double? refinementTargetEdge,
        double reverseSolvedEdge,
        string modelUnits)
    {
        if (oneTexelEdge is not { } texel || refinementTargetEdge is not { } target ||
            !double.IsFinite(texel) || !double.IsFinite(target) ||
            !double.IsFinite(reverseSolvedEdge) || reverseSolvedEdge <= texel)
        {
            return null;
        }

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        return "Auto refinement targeted the affordable face-budget edge " + Number(reverseSolvedEdge) + " " + units +
            " (" + Number(DisplaceWholeCompute.SeedFaceBudget) + " faces from the measured face law, the same face budget the seed uses), " +
            "not the texture's one-texel edge " + Number(texel) + " " + units + "; structure finer than the " +
            Number(target) + " " + units + " target is not established by this Solve. This cap applies to the " +
            "periodic-image refinement as well, so an exact-repeat image is bounded and coarsened by it too.";
    }

    internal static string? DescribeManualTargetEdgeBudgetLimitation(
        double? requestedEdge,
        DisplaceQualityGuardResult? preBuildGuard,
        string modelUnits)
    {
        if (requestedEdge is not { } requested ||
            preBuildGuard?.State != DisplaceQualityGuardState.ManualBlocked ||
            preBuildGuard.EffectiveEdge is not { } effective || !double.IsFinite(effective) || effective != requested)
        {
            return null;
        }

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        string projectedCost = preBuildGuard.ProjectedCost is double cost ? Number(cost) : "unavailable";
        string budgetEdge = preBuildGuard.BudgetEdge is double budget ? Number(budget) : "unavailable";
        return "W4 resource budget limited Manual refinement at requested edge " +
            Number(requested) + " " + units + " (budget edge " + budgetEdge + " " + units + ", projected source cost " +
            projectedCost + "). The requested edge remains the refinement target; W4 admits only candidates " +
            "within its bounds, and the final report gives the achieved maximum edge.";
    }

    /// <summary>
    /// The sentence a user reads about what the displacement actually used, so a run that silently fell back cannot
    /// pass as a source-driven one.
    /// </summary>
    internal static string? DescribeSourceTargetCoverage(SourceTargetCoverage coverage)
    {
        int total = coverage.SourceTargetLocations + coverage.ApproximatedLocations;
        if (total <= 0)
        {
            return null;
        }

        string sentence = "Displacement used the original source target at " + coverage.SourceTargetLocations +
                          " of " + total + " continuity locations; the remaining " + coverage.ApproximatedLocations +
                          " kept the refined-Mesh normal and working position as an approximation.";
        if (coverage.FellBackLocations > 0)
        {
            // These locations were counted as source-target hits when they qualified, then failed to sample there and
            // fell back. Without this sentence the degradation is silent, which is the one thing the coverage report
            // exists to prevent.
            sentence += " " + coverage.FellBackLocations +
                " of those fell back to the Mesh approximation after the source sample failed.";
        }

        if (coverage.UnavailableReason is { } reason)
        {
            sentence += " The source target was unavailable because " + reason + ".";
        }

        return sentence;
    }

    /// <summary>
    /// The measured gap between the refined-Mesh working position and the ORIGINAL source point that replaced it:
    /// production publishes Mpre + d(S, N) * N while the source-anchored target is S + d(S, N) * N. Stated as a
    /// distribution so the base-point offset is a number instead of an assumption. Auto only, and only when at
    /// least one vertex actually resolved against the source.
    /// </summary>
    internal static string? DescribeSourceTargetBasePointOffset(
        SourceTargetBasePointOffset? offset,
        double requestedHeight,
        string modelUnits)
    {
        if (offset is null || offset.ResolvedVertices <= 0 ||
            !double.IsFinite(offset.Max) || !double.IsFinite(offset.P95) || !double.IsFinite(offset.Mean))
        {
            return null;
        }

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        string fraction;
        if (!double.IsFinite(requestedHeight) || requestedHeight == 0.0)
        {
            fraction = "; the requested height is zero, so no fraction is defined";
        }
        else
        {
            double ratio = offset.Max / Math.Abs(requestedHeight);
            fraction = double.IsFinite(ratio)
                ? "; the maximum is " + Number(ratio) + " of the requested height (" +
                  Number(Math.Abs(requestedHeight)) + " " + units + ")"
                : "; the requested height is too small to express the maximum as a finite fraction";
        }

        return "The refined-Mesh working position sat at most " + Number(offset.Max) + " " + units +
               " from the original source point over the " + offset.ResolvedVertices +
               " resolved vertices (p95 " + Number(offset.P95) + " " + units + ", mean " + Number(offset.Mean) +
               " " + units + ")" + fraction + "; " + offset.FallbackVertices + " vertices had no source point.";
    }

    internal static GeometryItemResult AttachSourceRebuildLimitation(
        GeometryItemResult result,
        string? limitation,
        string? autoNativeSeedDecision = null)
    {
        if ((limitation is null && autoNativeSeedDecision is null) ||
            result.FinalMeshErrorReport is not { } accuracy)
        {
            return result;
        }

        if (limitation is not null)
        {
            accuracy.RefinementLimitation = string.IsNullOrWhiteSpace(accuracy.RefinementLimitation)
                ? limitation
                : accuracy.RefinementLimitation + " " + limitation;
        }

        if (autoNativeSeedDecision is not null)
        {
            accuracy.AutoTargetEdgeDecision = string.IsNullOrWhiteSpace(accuracy.AutoTargetEdgeDecision)
                ? autoNativeSeedDecision
                : accuracy.AutoTargetEdgeDecision + " " + autoNativeSeedDecision;
        }

        return result.WithFinalMeshErrorReport(accuracy);
    }

    /// <summary>
    /// Attaches the certification evidence and the sampled final-mesh error evidence to the published Result. They stay
    /// two separate reports with distinguishable scope: the certificate never widens a partial bound into a model-wide
    /// bound, and the sampled error never becomes a threshold verdict. Neither decides publication.
    /// </summary>
    internal static GeometryItemResult AttachReportEvidence(
        GeometryItemResult result,
        DisplaceAccuracyReport? certification,
        DisplaceFinalMeshErrorReport finalError)
    {
        finalError.CertificationReport = certification;
        return result.WithAccuracyReport(certification).WithFinalMeshErrorReport(finalError);
    }

    internal static string? DescribeRequestedEdgeLimitation(
        double? requestedEdge,
        double? actualMaximumEdge,
        double documentTolerance,
        string modelUnits)
    {
        if (requestedEdge is not { } requested || !double.IsFinite(requested) || requested <= 0.0)
        {
            return null;
        }

        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        if (actualMaximumEdge is not { } actual || !double.IsFinite(actual) || actual < 0.0)
        {
            return "Target Edge requested " + Number(requested) + " " + units +
                "; actual final maximum edge unavailable, so the upper bound is not established. " +
                "The current Result remains published.";
        }

        return actual - requested > documentTolerance
            ? "Target Edge requested " + Number(requested) + " " + units +
                "; actual final maximum edge " + Number(actual) + " " + units +
                ". The requested upper bound was not met; the current Result remains published."
            : null;
    }

    internal static GeometryItemResult FinalizeSpatialReport(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        DisplaceQualityGuardResult sourceBudget,
        DisplaceQualityGuardResult? manualPreBuildBudget,
        double? requestedEdge,
        double? refinementTargetEdge,
        DisplaceRefinementResult? refinement,
        bool coverageFallback,
        string? planningNote,
        SourceTargetCoverage sourceCoverage,
        SourceTargetBasePointOffset? basePointOffset,
        DisplaceFinalMeshErrorReport finalError,
        GeometryItemResult result,
        string? autoTargetLimitation,
        double? actualMaximumEdge)
    {
        string units = prepared.DocumentSettings.ModelUnits.ToString();
        if (coverageFallback || refinement?.QualityLimitation is not null || refinement is null)
            finalError.RefinementLimitation = (planningNote is null ? "Coverage-driven refinement was limited" : "Refinement note: " + planningNote) +
                " The current-resolution Mesh remains the published Result.";
        static string? Append(string? cur, string? add) => add is null ? cur : string.IsNullOrWhiteSpace(cur) ? add : cur + " " + add;
        finalError.RefinementLimitation = Append(finalError.RefinementLimitation, DescribeAutoTargetEdgeLimitation(sourceBudget, units));
        finalError.RefinementLimitation = Append(finalError.RefinementLimitation, autoTargetLimitation);
        finalError.RefinementLimitation = Append(finalError.RefinementLimitation, DescribeManualTargetEdgeBudgetLimitation(inputs.RequestedEdge, manualPreBuildBudget, units));
        finalError.RefinementLimitation = Append(finalError.RefinementLimitation, DescribeRequestedEdgeLimitation(inputs.RequestedEdge, actualMaximumEdge, prepared.DocumentSettings.AbsoluteTolerance, units));
        double? prodTarget = inputs.AutoTargetEdge ? requestedEdge : refinementTargetEdge;
        finalError.RefinementLimitation = Append(finalError.RefinementLimitation, DisplaceQuality.DescribeProductionResolution(
            DisplaceQuality.ProductionTargetEdge(spatial.PeriodU, spatial.PeriodV, decoded.Width, decoded.Height, prodTarget),
            actualMaximumEdge, units, fromRequestedEdge: !inputs.AutoTargetEdge && refinementTargetEdge.HasValue));
        string? coverageText = DescribeSourceTargetCoverage(sourceCoverage);
        GeometryItemResult published = AttachSourceRebuildLimitation(AttachReportEvidence(result, refinement?.AccuracyReport, finalError), coverageText, null);
        if (coverageText is not null)
            published = AttachSourceRebuildLimitation(published, DescribeSourceTargetBasePointOffset(basePointOffset, inputs.Height, units));
        if (refinement is { DropLedger: { } dropLedger, QualityLimitation: null } && !string.IsNullOrWhiteSpace(finalError.RefinementLimitation))
        {
            finalError.RefinementLimitation = finalError.RefinementLimitation + " " + dropLedger;
            published = published.WithFinalMeshErrorReport(finalError);
        }
        return published;
    }
}

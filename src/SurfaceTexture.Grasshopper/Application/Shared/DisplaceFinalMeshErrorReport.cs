using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

internal readonly record struct DisplaceErrorDistribution(
    long SampleCount, double Maximum, double P99, double P95, double Median);

internal readonly record struct DisplaceErrorRegion(long SampleCount, double Maximum);

internal sealed record DisplaceFacetErrorHotspot(
    int FaceIndex,
    string Facet,
    string ProjectionDirection,
    double MaximumDeviation,
    double NormalDeviation,
    double TangentialDeviation,
    bool NearRepeatSeam,
    bool NearTriangleEdge,
    bool NearProjectionBlendBoundary);

/// <summary>Informative sampled error measurements attached to a published Mesh result.</summary>
internal sealed class DisplaceFinalMeshErrorReport
{
    internal const string NotMeasured = "NOT_MEASURED";
    internal const string Partial = "PARTIAL";
    internal const string SampledOnly = "SAMPLED_ONLY";
    internal const string Inconsistent = "MEASUREMENT_INCONSISTENT";
    internal const string SourceProxyTag = "CURRENT_REFINED_SOURCE_PROXY_SAMPLED";
    internal const string OriginalWorldTag = "ORIGINAL_WORLD_NOT_MEASURED";
    internal const string SampleDistributionTag = "FINAL_FACET_SAMPLE_COUNT_DISTRIBUTION";
    internal const string NoRegionSamples = "NO_REGION_SAMPLES";

    internal string? TextureContentIdentity { get; set; }
    internal int TriangleCount { get; set; }
    internal long InTriangleSampleCount { get; set; }
    internal long PlannedInTriangleSampleCount { get; set; }
    internal string MeasurementStatus { get; set; } = NotMeasured;
    internal double ReliefHeight { get; set; }
    internal string ModelUnits { get; set; } = "unknown units";
    internal double? WarningReference { get; set; }
    internal long? TrianglesExceedingWarningReference { get; set; }
    internal long SampledFacetsExceedingWarningReference { get; set; }
    internal bool ExceedsWarningReference => TrianglesExceedingWarningReference is > 0;

    /// <summary>True unless every planned in-triangle sample was observed and consistent.</summary>
    internal bool MeasurementIncomplete => MeasurementStatus is NotMeasured or Partial or Inconsistent;

    /// <summary>The one non-blocking native-warning predicate; it never decides publication.</summary>
    internal bool RequiresWarning => MeasurementIncomplete || ExceedsWarningReference || RefinementLimitation is not null;
    internal string? RefinementLimitation { get; set; }
    internal string? AutoTargetEdgeDecision { get; set; }
    internal double RefinementElapsedMilliseconds { get; set; }
    internal DisplaceErrorDistribution? AbsoluteDeviation { get; set; }
    internal DisplaceErrorDistribution? NormalDeviation { get; set; }
    internal DisplaceErrorDistribution? TangentialDeviation { get; set; }
    internal int ImageTilePeriodU { get; set; }
    internal int ImageTilePeriodV { get; set; }
    internal int? ShortestExactMotifPeriodTexelsU { get; set; }
    internal int? ShortestExactMotifPeriodTexelsV { get; set; }
    internal double? MaximumTexelsPerFacetU { get; set; }
    internal double? MaximumTexelsPerFacetV { get; set; }
    internal long FacetsAtLeastOneRepeatU { get; set; }
    internal long FacetsAtLeastOneRepeatV { get; set; }
    internal DisplaceErrorRegion? NearRepeatSeam { get; set; }
    internal DisplaceErrorRegion? NearTriangleEdge { get; set; }
    internal DisplaceErrorRegion? NearProjectionBlendBoundary { get; set; }
    internal IReadOnlyDictionary<string, DisplaceErrorRegion> ProjectionDirections { get; set; } =
        new Dictionary<string, DisplaceErrorRegion>();
    internal IReadOnlyList<DisplaceFacetErrorHotspot> Hotspots { get; set; } =
        Array.Empty<DisplaceFacetErrorHotspot>();
    internal string MeasurementNote { get; set; } = "";
    internal double ElapsedMilliseconds { get; set; }

    /// <summary>
    /// The W3 threshold-certification evidence attached beside this sampled final-mesh error evidence. The two are
    /// separate reports: the certificate says what the accuracy condition established on the exact current Mesh, the
    /// sampled report says what that Mesh measures. Neither decides publication and neither is a fidelity verdict.
    /// </summary>
    internal DisplaceAccuracyReport? CertificationReport { get; set; }

    /// <summary>
    /// Time spent in the spatial solve itself, which starts after the image is decoded and the source prepared. It is
    /// deliberately not <see cref="ElapsedMilliseconds"/>, which measures building this report.
    /// </summary>
    internal double SpatialSolveElapsedMilliseconds { get; set; }

    /// <summary>How many refinement passes the solve actually ran, or zero when refinement did not run.</summary>
    internal int RefinementPassCount { get; set; }

    internal string ToNativeMessage()
    {
        double height = Math.Abs(ReliefHeight);
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        string Format(double value) => Number(value) + " " + ModelUnits + " (" +
            (height > 0.0 ? Number(value / height) : "n/a") + " of |Height|)";
        string Stats(string name, DisplaceErrorDistribution? value) => value is DisplaceErrorDistribution measured
            ? name + " max " + Format(measured.Maximum) + "; p99 " + Format(measured.P99) +
                "; p95 " + Format(measured.P95) + "; median " + Format(measured.Median) +
                " over " + measured.SampleCount.ToString(System.Globalization.CultureInfo.InvariantCulture) + " observed samples"
            : name + " " + NotMeasured;
        string Region(string name, DisplaceErrorRegion? value) => value is DisplaceErrorRegion measured
            ? name + ": " + measured.SampleCount.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                " samples, max " + Format(measured.Maximum)
            : name + ": " + NoRegionSamples;
        string directions = string.Join("; ", ProjectionDirections.Select(pair => pair.Key + ": " +
            pair.Value.SampleCount.ToString(System.Globalization.CultureInfo.InvariantCulture) +
            " samples, max " + Format(pair.Value.Maximum)));
        string hotspots = Hotspots.Count == 0
            ? "none sampled"
            : string.Join("; ", Hotspots.Select(item => "face " +
                item.FaceIndex.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" + item.Facet + " " +
                item.ProjectionDirection + ", max " + Format(item.MaximumDeviation) + " (normal " +
                Format(item.NormalDeviation) + ", tangent " + Format(item.TangentialDeviation) +
                "; seam=" + item.NearRepeatSeam + ", edge=" + item.NearTriangleEdge +
                ", blend-boundary=" + item.NearProjectionBlendBoundary + ")"));
        string tile = ImageTilePeriodU > 0 && ImageTilePeriodV > 0
            ? ImageTilePeriodU.ToString(System.Globalization.CultureInfo.InvariantCulture) + " x " +
                ImageTilePeriodV.ToString(System.Globalization.CultureInfo.InvariantCulture) + " texels"
            : "unavailable";
        string MotifPeriod(int? period, int tilePeriod) => period is int measured
            ? measured.ToString(System.Globalization.CultureInfo.InvariantCulture) + " texels"
            : "not measurable (no shorter exact decoded-pixel repeat; tile period is " +
                tilePeriod.ToString(System.Globalization.CultureInfo.InvariantCulture) + " texels)";
        string motif = "shortest exact decoded-image motif period: U=" +
            MotifPeriod(ShortestExactMotifPeriodTexelsU, ImageTilePeriodU) + "; V=" +
            MotifPeriod(ShortestExactMotifPeriodTexelsV, ImageTilePeriodV);
        string span = MaximumTexelsPerFacetU is double u && MaximumTexelsPerFacetV is double v
            ? Number(u) + " x " + Number(v) + " texels/facet; facets spanning a full repeat tile: U=" +
                FacetsAtLeastOneRepeatU.ToString(System.Globalization.CultureInfo.InvariantCulture) + ", V=" +
                FacetsAtLeastOneRepeatV.ToString(System.Globalization.CultureInfo.InvariantCulture)
            : "projected facet texel span unavailable";
        string identity = string.IsNullOrWhiteSpace(TextureContentIdentity) ? "unavailable" : TextureContentIdentity;
        string samples = InTriangleSampleCount.ToString(CultureInfo.InvariantCulture) + "/" +
            PlannedInTriangleSampleCount.ToString(CultureInfo.InvariantCulture);
        string warning = RequiresWarning
            ? "NON_BLOCKING warning: the current Result remains published; " +
                (MeasurementIncomplete
                    ? "the sampled-error evidence is " + MeasurementStatus + " (" + samples + "). "
                    : ExceedsWarningReference
                        ? "the sampled error exceeds the loose smoke-alarm reference. "
                        : "refinement stopped with a reported limitation. ")
            : "";
        string header = warning + SourceProxyTag + " / " + OriginalWorldTag +
            ": the current Result is the displaced refined-source Mesh proxy for the current Geometry; this report samples that proxy and does not establish fidelity to the original material surface. ";
        string coverageState = SampleDistributionTag + " " + samples + " (" + MeasurementStatus + ")" +
            " over " + TriangleCount.ToString(CultureInfo.InvariantCulture) + " final triangles; " +
            (MeasurementStatus == SampledOnly
                ? "every planned interior sample was observed; this is a sampled-only result, never a whole-domain guarantee. "
                : MeasurementStatus == Partial
                    ? "only the observed interior samples are summarised; this is not complete facet coverage. "
                    : MeasurementStatus == Inconsistent
                        ? "the observed sample and distribution counts disagree, so no distribution is reported. "
                        : "no valid in-triangle sample was observed, so no deviation statistic or reference comparison is reported. ");
        string note = string.IsNullOrWhiteSpace(MeasurementNote)
            ? MeasurementStatus == SampledOnly
                ? "Four deterministic interior samples were taken on each final triangle."
                : "The prescribed in-triangle sample set was not fully established."
            : MeasurementNote;
        if (RefinementLimitation is not null)
        {
            string passText = RefinementPassCount > 0
                ? " (" + RefinementPassCount.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                  " refinement passes)"
                : string.Empty;
            string totalText = SpatialSolveElapsedMilliseconds > 0.0
                ? " of " + Number(SpatialSolveElapsedMilliseconds) +
                  " ms of spatial work (image decode and source preparation are outside this figure)"
                : string.Empty;
            note = RefinementLimitation + " Refinement running time: " +
                Number(RefinementElapsedMilliseconds) + " ms" + passText + totalText + ". " + note;
        }
        string actionable = MeasurementIncomplete
            ? " Recompute with a valid current Geometry and Texture so the missing samples can be collected; nothing else is required to keep this Result published."
            : ExceedsWarningReference
                ? " If reducing the observed deviation is desired, change the Height or Texture you intend to use."
                : "";
        string statistics = MeasurementStatus == NotMeasured || MeasurementStatus == Inconsistent
            ? "No deviation statistic is reported for this Result. "
            : "Statistics over observed in-triangle samples only; percentiles are upper-bin estimates: " +
                Stats("absolute", AbsoluteDeviation) + "; " + Stats("normal", NormalDeviation) +
                "; " + Stats("tangential", TangentialDeviation) + ". ";
        string reference = MeasurementStatus != NotMeasured && MeasurementStatus != Inconsistent
            ? "Loose smoke-alarm reference (not a specification): " +
                (WarningReference is double tau ? Format(tau) : "unavailable") +
                "; facets above reference: " +
                (MeasurementStatus == SampledOnly && TrianglesExceedingWarningReference is long count
                    ? count.ToString(CultureInfo.InvariantCulture) + " of " +
                        TriangleCount.ToString(CultureInfo.InvariantCulture) + " final triangles"
                    : SampledFacetsExceedingWarningReference.ToString(CultureInfo.InvariantCulture) +
                        " observed facets; a whole-result count needs complete sampling") +
                " (reference only). "
            : "No reference comparison is made for this Result. ";

        string certification = CertificationReport is { } accuracyReport
            ? accuracyReport.ToNativeMessage() + " "
            : "";
        return certification + header + coverageState + "Frozen image identity " + identity +
            "; repeat tile " + tile + "; " + motif + "; " + span +
            ". Values use " + ModelUnits + " and fractions of |Height|. " + statistics + reference +
            "Projection directions: " + directions +
            ". " + Region("Near repeat seam", NearRepeatSeam) + "; " + Region("Near triangle edge", NearTriangleEdge) +
            "; " + Region("Near projected-branch boundary", NearProjectionBlendBoundary) +
            ". Largest sampled facet errors: " + hotspots + ". " + note + actionable +
            (MeasurementStatus is NotMeasured or Inconsistent
                ? string.Empty
                : " An independent comparison against the frozen decoded image and the final facets, " +
                    "covering the whole final surface rather than these samples, would establish physical fidelity.");
    }
}

internal readonly record struct PreparedFacetDomain(
    double TexelsU,
    double TexelsV,
    bool HasTexelSpan,
    bool IsCreaseFacet);

internal readonly record struct FacetSampleDiagnostics(
    string Direction,
    bool NearSeam,
    bool NearBlend);

internal interface IFacetErrorDomainEvaluator
{
    bool TryPrepareFacet(int finalFaceIndex, out PreparedFacetDomain facet);

    bool TryEvaluateSample(
        int finalFaceIndex,
        double b0, double b1, double b2,
        out Point3d sourceP0,
        out Vector3d sourceN0,
        out double expectedDisplacementD,
        out FacetSampleDiagnostics diagnostics);
}

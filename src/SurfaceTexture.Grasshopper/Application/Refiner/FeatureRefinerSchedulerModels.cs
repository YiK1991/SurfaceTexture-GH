using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Feature-first scheduler contracts, patch/demand models and comparisons.</summary>
internal static class FeatureRefinerSchedulerModels
{
    /// <summary>
    /// Why the feature-first insertion loop stopped. Every value is a typed termination state, never a silent
    /// truncation: the loop reports which bound it hit.
    /// </summary>
    internal enum FeatureSchedulerStopReason
    {
        None,
        NoRemainingDemand,
        HeadroomExhausted,
        IterationBoundReached,
        RepeatedRefusal,
        IndexNotAdmitted,

        /// <summary>The bounded discovery and its deferred post-pass spent their sample budget while sites remained.</summary>
        DiscoveryBudgetReached,
    }

    /// <summary>
    /// The measured cost and outcome of one feature-first solve. Every count is the same invocation's own work;
    /// elapsed is measured only and never read by a decision or a claim.
    /// </summary>
    internal readonly struct FeatureSchedulerReport
    {
        internal FeatureSchedulerReport(
            int patches,
            int indexQueries,
            int candidatesVisited,
            int sourceEvaluations,
            int fieldSamples,
            int insertions,
            int dedupeHits,
            int iterations,
            int trianglesLocalized,
            int candidatesOutsideCoverage,
            int candidatesWithoutOwner,
            int sourceIdentityRejects,
            int forwardPhaseRejects,
            int closureFaces,
            int closureRejects,
            FeatureSchedulerStopReason stopReason,
            double elapsedMilliseconds)
        {
            Patches = patches;
            IndexQueries = indexQueries;
            CandidatesVisited = candidatesVisited;
            SourceEvaluations = sourceEvaluations;
            FieldSamples = fieldSamples;
            Insertions = insertions;
            DedupeHits = dedupeHits;
            Iterations = iterations;
            TrianglesLocalized = trianglesLocalized;
            CandidatesOutsideCoverage = candidatesOutsideCoverage;
            CandidatesWithoutOwner = candidatesWithoutOwner;
            SourceIdentityRejects = sourceIdentityRejects;
            ForwardPhaseRejects = forwardPhaseRejects;
            ClosureFaces = closureFaces;
            ClosureRejects = closureRejects;
            StopReason = stopReason;
            ElapsedMilliseconds = elapsedMilliseconds;
        }

        /// <summary>The number of original M0 sub-triangle patches the solve charted.</summary>
        internal int Patches { get; }

        /// <summary>R4a <c>QueryFeatures</c> calls: one per patch/tile, never one per refined triangle.</summary>
        internal int IndexQueries { get; }

        /// <summary>Index candidate visits the per-patch queries examined, including the ones the tests rejected.</summary>
        internal int CandidatesVisited { get; }

        /// <summary>Original Source evaluations actually spent: one per candidate plus one per first-seen corner.</summary>
        internal int SourceEvaluations { get; }

        /// <summary>Processed height-field sample attempts actually spent.</summary>
        internal int FieldSamples { get; }

        internal int Insertions { get; }

        /// <summary>Candidates skipped because their <see cref="DemandKey"/> was already inserted.</summary>
        internal int DedupeHits { get; }

        internal int Iterations { get; }

        /// <summary>Candidate-to-current-triangle resolutions through the reverse material index.</summary>
        internal int TrianglesLocalized { get; }

        /// <summary>Candidates whose texel centre mapped outside the patch's material chart.</summary>
        internal int CandidatesOutsideCoverage { get; }

        /// <summary>Candidates inside the patch chart that the reverse index found no strictly interior triangle for.</summary>
        internal int CandidatesWithoutOwner { get; }

        /// <summary>Candidate or corner source samples that disagreed with the declared native face or side.</summary>
        internal int SourceIdentityRejects { get; }

        /// <summary>Candidate source points that projected back outside their own texel cell.</summary>
        internal int ForwardPhaseRejects { get; }

        /// <summary>Faces the committed compatible closures actually added, summed over every commit.</summary>
        internal int ClosureFaces { get; }

        /// <summary>Proposed insertions refused because their full closure could not be committed safely.</summary>
        internal int ClosureRejects { get; }

        internal FeatureSchedulerStopReason StopReason { get; }

        internal double ElapsedMilliseconds { get; }
    }

    /// <summary>
    /// The identity of one physical feature site: the M0 face it belongs to, the placement chart its texel was
    /// inverted through, its native source face and side, and the integer repeat tile plus texel that carry it. Two
    /// candidates with the same key are the same physical site, so at most one of them is ever inserted.
    /// </summary>
    internal readonly struct DemandKey : IEquatable<DemandKey>
    {
        internal readonly int M0Face;
        internal readonly int Chart;
        internal readonly int NativeFace;
        internal readonly GeometrySourceSide Side;
        internal readonly int TileU;
        internal readonly int TileV;
        internal readonly int TexelX;
        internal readonly int TexelY;

        internal DemandKey(
            int m0Face,
            int chart,
            int nativeFace,
            GeometrySourceSide side,
            int tileU,
            int tileV,
            int texelX,
            int texelY)
        {
            M0Face = m0Face;
            Chart = chart;
            NativeFace = nativeFace;
            Side = side;
            TileU = tileU;
            TileV = tileV;
            TexelX = texelX;
            TexelY = texelY;
        }

        public bool Equals(DemandKey other) =>
            M0Face == other.M0Face &&
            Chart == other.Chart &&
            NativeFace == other.NativeFace &&
            Side == other.Side &&
            TileU == other.TileU &&
            TileV == other.TileV &&
            TexelX == other.TexelX &&
            TexelY == other.TexelY;

        public override bool Equals(object? obj) => obj is DemandKey other && Equals(other);

        public override int GetHashCode() =>
            HashCode.Combine(M0Face, Chart, NativeFace, (int)Side, TileU, TileV, TexelX, TexelY);
    }

    /// <summary>
    /// One original prepared M0 face's corner indices, as the feature-first pass reads them. It is the Mesh face
    /// topology without the Mesh: the prepared working Mesh supplies it in production, and the host-free fixtures
    /// supply the same values without a live Rhino native Mesh (which the managed suite cannot construct).
    /// </summary>
    internal readonly struct M0Face
    {
        internal readonly int A;
        internal readonly int B;
        internal readonly int C;
        internal readonly int D;
        internal readonly bool IsTriangle;

        internal M0Face(int a, int b, int c, int d, bool isTriangle)
        {
            A = a;
            B = b;
            C = c;
            D = d;
            IsTriangle = isTriangle;
        }

        internal static M0Face Triangle(int a, int b, int c) => new(a, b, c, -1, true);

        internal static M0Face Quad(int a, int b, int c, int d) => new(a, b, c, d, false);
    }

    /// <summary>
    /// One original M0 sub-triangle patch: its declared source identity, its three corner material parameters, the
    /// authoritative single-chart projection of those corners, the affine phase-to-parameter inverse, and the integer
    /// repeat tiles its coverage really intersects. <see cref="HasChart"/> is false when the M0 corners blend
    /// placement charts (a curved source): that patch keeps its existing per-triangle localization instead.
    /// </summary>
    internal readonly struct MaterialPatch
    {
        internal readonly bool HasChart;
        internal readonly int OrigFace;
        internal readonly int SourceFace;
        internal readonly GeometrySourceSide SourceSide;
        internal readonly int V0;
        internal readonly int V1;
        internal readonly int V2;
        internal readonly Point2d Uv0;
        internal readonly Point2d Uv1;
        internal readonly Point2d Uv2;
        internal readonly int Chart;
        internal readonly double PhaseU0;
        internal readonly double PhaseV0;
        internal readonly double PhaseU1;
        internal readonly double PhaseV1;
        internal readonly double PhaseU2;
        internal readonly double PhaseV2;
        internal readonly double Det;
        internal readonly int TileUFirst;
        internal readonly int TileULast;
        internal readonly int TileVFirst;
        internal readonly int TileVLast;

        /// <summary>A patch whose M0 corners do not resolve one placement chart: no chart, per-triangle fallback.</summary>
        internal MaterialPatch(int origFace, int sourceFace, GeometrySourceSide sourceSide)
        {
            HasChart = false;
            OrigFace = origFace;
            SourceFace = sourceFace;
            SourceSide = sourceSide;
            V0 = -1;
            V1 = -1;
            V2 = -1;
            Uv0 = Point2d.Unset;
            Uv1 = Point2d.Unset;
            Uv2 = Point2d.Unset;
            Chart = -1;
            PhaseU0 = 0.0;
            PhaseV0 = 0.0;
            PhaseU1 = 0.0;
            PhaseV1 = 0.0;
            PhaseU2 = 0.0;
            PhaseV2 = 0.0;
            Det = 0.0;
            TileUFirst = 0;
            TileULast = -1;
            TileVFirst = 0;
            TileVLast = -1;
        }

        internal MaterialPatch(
            int origFace,
            int sourceFace,
            GeometrySourceSide sourceSide,
            int v0,
            int v1,
            int v2,
            Point2d uv0,
            Point2d uv1,
            Point2d uv2,
            int chart,
            double phaseU0,
            double phaseV0,
            double phaseU1,
            double phaseV1,
            double phaseU2,
            double phaseV2,
            double det,
            int tileUFirst,
            int tileULast,
            int tileVFirst,
            int tileVLast)
        {
            HasChart = true;
            OrigFace = origFace;
            SourceFace = sourceFace;
            SourceSide = sourceSide;
            V0 = v0;
            V1 = v1;
            V2 = v2;
            Uv0 = uv0;
            Uv1 = uv1;
            Uv2 = uv2;
            Chart = chart;
            PhaseU0 = phaseU0;
            PhaseV0 = phaseV0;
            PhaseU1 = phaseU1;
            PhaseV1 = phaseV1;
            PhaseU2 = phaseU2;
            PhaseV2 = phaseV2;
            Det = det;
            TileUFirst = tileUFirst;
            TileULast = tileULast;
            TileVFirst = tileVFirst;
            TileVLast = tileVLast;
        }

        /// <summary>
        /// Maps one projected repeat phase back through this patch's single 2x2 chart to the material parameter.
        /// This is the same inverse the previous per-triangle localization used, taken on the M0 patch corners.
        /// </summary>
        internal Point2d MapPhaseToSourceUv(double phaseU, double phaseV, out double alpha, out double beta)
        {
            double du = phaseU - PhaseU0;
            double dv = phaseV - PhaseV0;
            alpha = ((du * (PhaseV2 - PhaseV0)) - (dv * (PhaseU2 - PhaseU0))) / Det;
            beta = (((PhaseU1 - PhaseU0) * dv) - ((PhaseV1 - PhaseV0) * du)) / Det;
            return new Point2d(
                Uv0.X + (alpha * (Uv1.X - Uv0.X)) + (beta * (Uv2.X - Uv0.X)),
                Uv0.Y + (alpha * (Uv1.Y - Uv0.Y)) + (beta * (Uv2.Y - Uv0.Y)));
        }
    }

    /// <summary>
    /// One admissible insertion collected by the feature-first pass. Its owning triangle index is the stable current
    /// list slot, so a commit never invalidates the demand: when the owning triangle splits, the demand is re-resolved
    /// into its children and its residual is re-measured against the updated displaced geometry. It carries its own
    /// witness area and the actual face count of the closure it would commit, so its benefit is its own measured
    /// quantity rather than a rank inherited from the patch.
    /// </summary>
    internal sealed class LocalFeatureDemand
    {
        internal LocalFeatureDemand(
            int patch,
            int triangleIndex,
            FeatureLocalizationCandidate candidate,
            DemandKey key,
            double residual,
            double witnessArea,
            int deltaFaces,
            double tolerance)
        {
            Patch = patch;
            TriangleIndex = triangleIndex;
            Candidate = candidate;
            Key = key;
            Residual = residual;
            WitnessArea = witnessArea;
            DeltaFaces = deltaFaces;
            Tolerance = tolerance;
        }

        internal int Patch { get; }

        internal int TriangleIndex { get; set; }

        internal FeatureLocalizationCandidate Candidate { get; set; }

        internal DemandKey Key { get; }

        internal double Residual { get; set; }

        /// <summary>The physical area of this witness's own texel cell on its patch; never a grey-level value.</summary>
        internal double WitnessArea { get; }

        /// <summary>The actual number of faces the compatible closure of this insertion adds.</summary>
        internal int DeltaFaces { get; set; }

        /// <summary>The document tolerance this demand's error is measured against; never widened.</summary>
        internal double Tolerance { get; }

        /// <summary>The area-weighted excess per actually added closure face, recomputed after every re-measure.</summary>
        internal double Benefit => FeatureRefinerLocalInserter.LocalBenefit(WitnessArea, Residual, Tolerance, DeltaFaces);
    }

    /// <summary>The invocation's own mutable counters and the per-solve displaced-corner memo, never shared state.</summary>
    internal sealed class FeatureSchedulerWork
    {
        internal int IndexQueries;
        internal int IndexQueriesXy;
        internal int IndexQueriesXz;
        internal int IndexQueriesYz;
        internal int CandidatesVisited;
        internal int SourceEvaluations;
        internal int FieldSamples;
        internal int DedupeHits;
        internal int Iterations;
        internal int TrianglesLocalized;
        internal int CandidatesOutsideCoverage;
        internal int CandidatesWithoutOwner;
        internal int SourceIdentityRejects;
        internal int ForwardPhaseRejects;
        internal int AttributionRejects;

        /// <summary>Faces the committed compatible closures actually added, summed over every commit.</summary>
        internal int ClosureFaces;

        /// <summary>Proposed insertions refused because their closure could not be committed safely.</summary>
        internal int ClosureRejects;

        /// <summary>Total candidate sites the cheap discovery pass enumerated (evaluated and deferred alike).</summary>
        internal int CandidateSites;

        /// <summary>Full source/field/closure evaluations the bounded discovery pass spent.</summary>
        internal int DiscoverySamples;

        /// <summary>Full source/field/closure evaluations the deferred post-pass spent.</summary>
        internal int DeferredSamples;

        /// <summary>Candidate sites kept for the post-pass instead of being dropped by the discovery bound.</summary>
        internal int CandidatesDeferred;

        /// <summary>The derivation inputs the bounded discovery used; reported, never read by a decision.</summary>
        internal int DiscoverySampleBudget;
        internal int DeferredSampleBudget;
        internal double TotalPatchArea;
        internal int DiscoveryKMin;
        internal int DiscoveryKMax;

        /// <summary>
        /// The displaced corner <c>X_i = P0_i + D_i*N0_i</c> of one staged vertex, resolved once per solve. A corner
        /// belongs to one vertex, so a child triangle reuses its parent's corners for free; the cache is per solve.
        /// </summary>
        internal readonly Dictionary<int, Point3d> DisplacedCorners = new();
    }

    /// <summary>
    /// One candidate site the cheap discovery pass enumerated from a patch: its tile and texel, the material
    /// parameter the patch chart inverts to, its feature kind, and the field-only depth proxy the bounded evaluation
    /// orders by. Nothing expensive has been paid for it yet: no source evaluation, no geometric proof, no owner
    /// lookup and no closure. A site the bound could not afford stays in this form for the post-pass.
    /// </summary>
    internal readonly struct PatchCandidateSite
    {
        internal PatchCandidateSite(
            int patchIndex,
            int tileU,
            int tileV,
            int texelX,
            int texelY,
            TextureFeatureKind kind,
            Point2d sourceUv,
            double proxy)
        {
            PatchIndex = patchIndex;
            TileU = tileU;
            TileV = tileV;
            TexelX = texelX;
            TexelY = texelY;
            Kind = kind;
            SourceUv = sourceUv;
            Proxy = proxy;
        }

        internal int PatchIndex { get; }

        internal int TileU { get; }

        internal int TileV { get; }

        internal int TexelX { get; }

        internal int TexelY { get; }

        internal TextureFeatureKind Kind { get; }

        internal Point2d SourceUv { get; }

        internal double Proxy { get; }
    }

    /// <summary>
    /// The bounded discovery's own order: the cheap field-only depth proxy descending, then the exact deterministic
    /// (patch, tile U, tile V, texel X, texel Y) sequence. It is a total order, so which sites are evaluated first -
    /// and therefore which are deferred - never depends on the index's internal ordering.
    /// </summary>
    internal static int ComparePatchCandidateSites(PatchCandidateSite left, PatchCandidateSite right)
    {
        int byProxy = right.Proxy.CompareTo(left.Proxy);
        if (byProxy != 0)
        {
            return byProxy;
        }

        if (left.PatchIndex != right.PatchIndex)
        {
            return left.PatchIndex < right.PatchIndex ? -1 : 1;
        }

        if (left.TileU != right.TileU)
        {
            return left.TileU < right.TileU ? -1 : 1;
        }

        if (left.TileV != right.TileV)
        {
            return left.TileV < right.TileV ? -1 : 1;
        }

        if (left.TexelX != right.TexelX)
        {
            return left.TexelX < right.TexelX ? -1 : 1;
        }

        return left.TexelY < right.TexelY ? -1 : left.TexelY > right.TexelY ? 1 : 0;
    }

    /// <summary>
    /// How many of one patch's candidate sites the discovery pass may fully evaluate, derived — never fixed: the
    /// solve's discovery sample budget is shared across patches in proportion to each patch's share of the solved
    /// patch area, so a patch pays about one sample per area share and a dense texture cannot make discovery dominate
    /// the solve. The value is clamped to the sites actually enumerated and to the budget still unspent; the sites
    /// beyond it are kept for the post-pass, not dropped. Reported in the scheduler ledger.
    /// </summary>
    internal static int DiscoverySamplesForPatch(
        int siteCount,
        double patchArea,
        double totalPatchArea,
        int remainingBudget)
    {
        if (siteCount <= 0 || remainingBudget <= 0)
        {
            return 0;
        }

        int k;
        if (!(totalPatchArea > 0.0) || !double.IsFinite(totalPatchArea) || !(patchArea > 0.0) ||
            !double.IsFinite(patchArea))
        {
            // No resolvable area: the patch is bounded only by the shared budget.
            k = siteCount;
        }
        else
        {
            double allowance = remainingBudget * (patchArea / totalPatchArea);
            k = allowance < 1.0 ? 1 : (int)Math.Min((double)siteCount, Math.Ceiling(allowance));
        }

        if (k > remainingBudget)
        {
            k = remainingBudget;
        }

        if (k > siteCount)
        {
            k = siteCount;
        }

        return k < 0 ? 0 : k;
    }
}

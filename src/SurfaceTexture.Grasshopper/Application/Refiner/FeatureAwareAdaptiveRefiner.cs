using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;
/// <summary>
/// Texture-feature-aware adaptive conforming mesh refiner with contour alignment.
/// Keeps flat background planes mathematically flat, adapts density to texture curvature
/// and CAD curvature without T-junctions, and snaps edges along plateau contours.
/// </summary>
internal static class FeatureAwareAdaptiveRefiner
{
    internal const int MaxAdaptivePasses = 22;
    // Keeps Mpre + M1 duplicate + Rhino TopologyVertices + Brep source inside the 2 GiB Rhino Host working-set envelope.
    internal const int HardTriangleCeiling = 520_000;
    internal const int TargetAdaptiveBudgetTriangles = 260_000;
    internal const double MinEdgeSplitT = 0.14;
    internal const double MaxEdgeSplitT = 0.86;

    // The one shape-quality floor a vertex move may leave behind, applied to the candidate before the move and to
    // the position that is actually committed; a re-projected commit that turns a face into a sliver is refused.
    internal const double MinStarShapeQuality = 0.22;

    // The one iso-target admission band: the candidate sample rejects a hopeless move early, and the committed
    // sample — the value the vertex actually stores — is held to the same band before anything is written.
    internal const double IsoTargetAdmissionBand = 0.06;

    // The R5 invocation's explicit solve bound. The cap is budget-derived — floor((ceiling - triangles) / 2), i.e. the
    // exact number of +2-triangle insertions the pass's own headroom can still take — and this bound only stops the
    // budget from being spent on a pathological texture. Measured need on the accepted pit recipe: 6 faces x 9 texels
    // around one pit instance = 54 admissible candidates in one solve, and the host showed a fixed cap of 8 can never
    // reach the pit past the ring texels. 128 serves the measured 54 with a 2.4x margin (two pit instances per face,
    // or two features), and 128 insertions are +256 triangles = 0.049% of HardTriangleCeiling, so the geometry the
    // bound admits stays a local correction rather than a second global refiner.
    internal const int ExplicitSolveInsertionBound = 128;

    // One feature-first solve's loop guard. The insertion cap already bounds committed triangles; this bound only
    // stops a pathological refusal loop from replaying the same stale site, so it is an iteration bound, not a pass
    // budget, ceiling or decision rule.
    internal const int FeatureFirstIterationBound = ExplicitSolveInsertionBound * 2;

    /// <summary>
    /// The original-surface evaluation at one source face and parameter: the surface point and its normal, or false
    /// when the source cannot be evaluated. Production binds it to the prepared item's own evaluation; the commit
    /// tests bind it to a fixture, so a re-projected commit can be driven without a live Rhino surface.
    /// </summary>
    internal delegate bool SourceEvaluationProbe(
        int originalFaceIndex,
        Point2d sourceParameter,
        out Point3d point,
        out Vector3d normal);

    internal struct Vec4
    {
        public double W0;
        public double W1;
        public double W2;
        public double W3;

        public Vec4(double w0, double w1, double w2, double w3)
        {
            W0 = w0;
            W1 = w1;
            W2 = w2;
            W3 = w3;
        }

        public static Vec4 Lerp(Vec4 a, Vec4 b, double t)
        {
            double s = 1.0 - t;
            return new Vec4(
                (s * a.W0) + (t * b.W0),
                (s * a.W1) + (t * b.W1),
                (s * a.W2) + (t * b.W2),
                (s * a.W3) + (t * b.W3));
        }
    }

    internal struct Tri
    {
        public int V0;
        public int V1;
        public int V2;
        public int OrigFace;
        public int SourceFace;
        public GeometrySourceSide SourceSide;
        public int QuadDiagCorner;
        public Vec4 L0;
        public Vec4 L1;
        public Vec4 L2;
    }

    /// <summary>
    /// One physical split point staged by the conforming split. The split core keeps these local until every
    /// material-side sample and every child triangle has been validated, so a refusal leaves the mesh untouched.
    /// </summary>
    internal readonly struct SplitMidpoint
    {
        public readonly int TgMid;
        public readonly Point3d Position;
        public readonly bool Placed;

        public SplitMidpoint(int tgMid, Point3d position, bool placed)
        {
            TgMid = tgMid;
            Position = position;
            Placed = placed;
        }
    }

    /// <summary>
    /// One planned material midpoint: the physical position it shares with the other sides of its topology edge,
    /// its own source normal, the parametric sample it was evaluated at, and the staged topology group it joins.
    /// </summary>
    internal readonly struct PlannedVertex
    {
        public readonly Point3d Position;
        public readonly Vector3d Normal;
        public readonly Point2d Parameter;
        public readonly int TopoGroup;
        public readonly bool Placed;

        public PlannedVertex(Point3d position, Vector3d normal, Point2d parameter, int topoGroup, bool placed)
        {
            Position = position;
            Normal = normal;
            Parameter = parameter;
            TopoGroup = topoGroup;
            Placed = placed;
        }
    }

    /// <summary>
    /// Why a conforming split was refused. A refusal commits nothing: the caller keeps the mesh it already had.
    /// </summary>
    internal enum SplitRejectReason
    {
        None,
        SourceParameterInvalid,
        SourceEvaluationUnavailable,
        SourceNormalInvalid,
        SourceIdentityMismatch,
        SharedSourcePointMismatch,
        ReusedMaterialEdgeMismatch,
        InvalidCandidateTopology,
    }

    /// <summary>
    /// The conforming split's one source sample: the original point and normal of the prepared M0 face at one
    /// source parameter. Production adapts it to the bound <see cref="SourcePointEvaluator"/>; the tests inject
    /// an analytic fixture into the same split core.
    /// </summary>
    internal delegate bool SourceSampleProbe(
        int preparedMeshFaceIndex,
        Point2d sourceUv,
        out GeometrySourceEvaluation sample);

    internal readonly struct EdgeIncident
    {
        public readonly int TriIndex;
        public readonly int EdgeId;

        public EdgeIncident(int triIndex, int edgeId)
        {
            TriIndex = triIndex;
            EdgeId = edgeId;
        }
    }

    internal readonly struct MvEdgeKey : IEquatable<MvEdgeKey>
    {
        public readonly int Lo;
        public readonly int Hi;
        public readonly int SrcFace;

        public MvEdgeKey(int va, int vb, int srcFace)
        {
            if (va < vb)
            {
                Lo = va;
                Hi = vb;
            }
            else
            {
                Lo = vb;
                Hi = va;
            }

            SrcFace = srcFace >= 0 ? srcFace : -1;
        }

        public bool Equals(MvEdgeKey other) =>
            Lo == other.Lo && Hi == other.Hi && SrcFace == other.SrcFace;

        public override bool Equals(object? obj) => obj is MvEdgeKey other && Equals(other);

        public override int GetHashCode() => HashCode.Combine(Lo, Hi, SrcFace);
    }

    /// <summary>
    /// A conforming split turns one triangle into at most four (three marked edges), so the ceiling has to be
    /// checked against the pass's worst-case emission, never its starting count: one more pass started under
    /// the ceiling can still land four times past it and allocate the lambdaFlat payload that ceiling exists to
    /// bound. A refused pass leaves the current watertight Mesh publishable at its measured resolution (the
    /// production report states the remaining resolution shortfall); a partially split pass would not be
    /// conforming, so refusal is the only clean stop.
    /// </summary>
    internal static bool HasPassHeadroom(int startCount, int ceiling) =>
        (long)startCount * 4L <= ceiling;

    /// <summary>
    /// Phase 1's triangle stop and per-pass ceiling: the 20% above it is Phase 2's contour-alignment headroom,
    /// and no Phase-1 decision may spend it. The hard ceiling still bounds every pass.
    /// </summary>
    internal static int PhaseOnePassCeiling() => (HardTriangleCeiling * 4) / 5;

    /// <summary>
    /// Phase 1's one break: the loop and its test both read the decision here, so neither re-implements the stop.
    /// </summary>
    internal static bool PhaseOneMustBreak(int triangleCount) =>
        triangleCount >= PhaseOnePassCeiling();

    /// <summary>
    /// Computes the exact number of triangles emitted by a conforming split from the closed split-edge set:
    /// each triangle with k in {0,1,2,3} marked edges emits exactly 1 + k child triangles.
    /// Checking this exact count before allocation guarantees passes stay bounded without refusing sparse splits.
    /// </summary>
    internal static long PredictPostClosureTriangleCount<TValue>(
        IReadOnlyList<Tri> tris,
        IReadOnlyList<int> topoGroup,
        IReadOnlyDictionary<ulong, TValue> splitByTopoKey)
    {
        long predicted = tris.Count;
        for (int t = 0; t < tris.Count; t++)
        {
            Tri tri = tris[t];
            int tg0 = topoGroup[tri.V0];
            int tg1 = topoGroup[tri.V1];
            int tg2 = topoGroup[tri.V2];
            if (tg1 != tg2 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg1, tg2)))
            {
                predicted++;
            }

            if (tg2 != tg0 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg2, tg0)))
            {
                predicted++;
            }

            if (tg0 != tg1 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg0, tg1)))
            {
                predicted++;
            }
        }

        return predicted;
    }

    internal static bool HasExactPassHeadroom<TValue>(
        IReadOnlyList<Tri> tris,
        IReadOnlyList<int> topoGroup,
        IReadOnlyDictionary<ulong, TValue> splitByTopoKey,
        int ceiling) =>
        PredictPostClosureTriangleCount(tris, topoGroup, splitByTopoKey) <= ceiling;

    internal static ulong CanonicalEdgeKey(int a, int b) => FeatureRefinerMeshBuilder.CanonicalKey(a, b);
}

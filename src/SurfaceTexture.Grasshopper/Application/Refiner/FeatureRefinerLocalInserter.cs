using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Local feature insertion, closure planning and benefit ordering.</summary>
internal static class FeatureRefinerLocalInserter
{
    /// <summary>
    /// Why one local feature insertion was refused. A refusal commits nothing: the triangle list, the five vertex
    /// lists and the staged topology groups keep exactly the state they had, so the caller can continue with the Mesh
    /// it already had.
    /// </summary>
    internal enum LocalInsertionRejectReason
    {
        None,

        /// <summary>The index no longer names the triangle the candidate was localized on: that triangle was already split.</summary>
        AlreadySplit,

        /// <summary>The candidate's staged M0 face, native face or side disagrees with the triangle's own identity.</summary>
        ProvenanceMismatch,

        /// <summary>
        /// The candidate's own barycentric weights do not prove a point strictly inside this triangle: a weight is
        /// zero or negative (on or outside an edge) or the three weights miss one outside the document tolerance.
        /// </summary>
        NotStrictlyInterior,

        /// <summary>The original source cannot be re-evaluated at the candidate's parameter as the candidate claims it.</summary>
        SourceProofFailed,

        /// <summary>One of the three staged children has no finite, strictly positive 3D area.</summary>
        DegenerateChild,

        /// <summary>The pass's triangle ceiling cannot take this insertion's exact two extra triangles.</summary>
        InsufficientHeadroom,

        /// <summary>
        /// The compatible closure cannot be committed without a T-junction: the new source point lies within the
        /// document tolerance of a shared physical edge, so the neighbour on that edge would keep the unsplit edge
        /// beside a vertex that now exists.
        /// </summary>
        TeeJunction,

        /// <summary>The incremental physical-edge relation does not carry one of this triangle's edges.</summary>
        ClosureIncomplete,
    }

    /// <summary>
    /// The authorized R5 local operator: proves one localized candidate lies strictly inside the current triangle it
    /// was localized on, stages the new vertex's ORIGINAL source point (never its displaced point) with its own source
    /// normal, source parameter, provenance and topology group, builds exactly three child triangles from those staged
    /// corner weights, and commits the vertex, the three triangles and their Birth records in one step.
    /// <para>
    /// The interiority proof is the candidate's own barycentric correspondence, never a re-derived one. The corner
    /// weights compose the same original-facet barycentric the split's Birth records carry: a child corner's weight
    /// row is <c>w0*L0 + w1*L1 + w2*L2</c> through the same <see cref="FeatureAwareAdaptiveRefiner.Vec4.Lerp"/>, so every child row stays unit
    /// because the proven candidate weights sum to one and the parent rows are unit by construction.
    /// </para>
    /// <para>
    /// A refusal (already split, provenance, interiority, source proof, degenerate child, headroom) leaves the lists
    /// byte-identical. The insertion adds one vertex and two triangles and changes no other triangle, vertex, topology
    /// group or pass counter. The split triangle's slot is inherited by its first child and the other two are appended,
    /// so no existing triangle's index moves and a material-domain index stays valid across every commit. The height is
    /// not applied here: the Whole chain applies it once at every vertex, including this one.
    /// </para>
    /// </summary>
    internal static bool TryInsertLocalizedFeature(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        int triangleIndex,
        FeatureLocalizationCandidate candidate,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe? sourceSampleProbe,
        double documentTolerance,
        int triangleCeiling,
        out int insertedVertex,
        out LocalInsertionRejectReason rejectReason,
        int closureDeltaFaces = 2)
    {
        insertedVertex = -1;
        rejectReason = LocalInsertionRejectReason.None;

        // PLAN: every proof is taken on the current lists and only the commit below writes.
        if (triangleIndex < 0 || triangleIndex >= tris.Count)
        {
            rejectReason = LocalInsertionRejectReason.AlreadySplit;
            return false;
        }

        FeatureAwareAdaptiveRefiner.Tri tri = tris[triangleIndex];
        CurrentTriangleIdentity stagedIdentity = candidate.Triangle;
        if (tri.V0 != stagedIdentity.V0 || tri.V1 != stagedIdentity.V1 || tri.V2 != stagedIdentity.V2)
        {
            rejectReason = LocalInsertionRejectReason.AlreadySplit;
            return false;
        }

        if (tri.OrigFace != stagedIdentity.OrigFace ||
            tri.SourceFace != stagedIdentity.SourceFace ||
            tri.SourceSide != stagedIdentity.SourceSide ||
            candidate.NativeFace != tri.SourceFace ||
            candidate.Side != tri.SourceSide)
        {
            rejectReason = LocalInsertionRejectReason.ProvenanceMismatch;
            return false;
        }

        double w0 = candidate.BarycentricV0;
        double w1 = candidate.BarycentricV1;
        double w2 = candidate.BarycentricV2;
        if (!double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            !(w0 > 0.0) || !(w1 > 0.0) || !(w2 > 0.0) ||
            Math.Abs((w0 + w1 + w2) - 1.0) > documentTolerance)
        {
            rejectReason = LocalInsertionRejectReason.NotStrictlyInterior;
            return false;
        }

        // The stored point is the candidate's original source point P0, re-evaluated now: a stale or fabricated
        // candidate must not write a vertex the source cannot reproduce, and the sample must also carry the triangle's
        // own declared source identity — never a point from another native face or the other side of this one.
        if (sourceSampleProbe is null || !candidate.SourceUv.IsValid || !candidate.SourcePoint.IsValid ||
            !sourceSampleProbe(tri.OrigFace, candidate.SourceUv, out GeometrySourceEvaluation sample) ||
            !sample.Point.IsValid ||
            sample.SourceFaceIndex != candidate.NativeFace ||
            sample.Side != candidate.Side ||
            (tri.SourceFace >= 0 && sample.SourceFaceIndex != tri.SourceFace) ||
            sample.Side != tri.SourceSide ||
            sample.Point.DistanceToSquared(candidate.SourcePoint) > documentTolerance * documentTolerance)
        {
            rejectReason = LocalInsertionRejectReason.SourceProofFailed;
            return false;
        }

        Vector3d stagedNormal = sample.Normal;
        if (!FeatureRefinerStarCommit.TryUnitize(ref stagedNormal))
        {
            rejectReason = LocalInsertionRejectReason.SourceProofFailed;
            return false;
        }

        // STAGE: the one new vertex and its three children, before any list receives them.
        Point3d stagedPoint = sample.Point;
        int newVertexIndex = pos.Count;
        FeatureAwareAdaptiveRefiner.Vec4 rowNew = FeatureAwareAdaptiveRefiner.Vec4.Lerp(FeatureAwareAdaptiveRefiner.Vec4.Lerp(tri.L0, tri.L1, w1 / (w0 + w1)), tri.L2, w2);
        var stagedChildren = new List<FeatureAwareAdaptiveRefiner.Tri>(3);
        FeatureRefinerMeshBuilder.AddTri(stagedChildren, tri, tri.V0, tri.V1, newVertexIndex, tri.L0, tri.L1, rowNew);
        FeatureRefinerMeshBuilder.AddTri(stagedChildren, tri, tri.V1, tri.V2, newVertexIndex, tri.L1, tri.L2, rowNew);
        FeatureRefinerMeshBuilder.AddTri(stagedChildren, tri, tri.V2, tri.V0, newVertexIndex, tri.L2, tri.L0, rowNew);

        Point3d StagedPosition(int vertexIndex) => vertexIndex == newVertexIndex ? stagedPoint : pos[vertexIndex];

        for (int child = 0; child < stagedChildren.Count; child++)
        {
            FeatureAwareAdaptiveRefiner.Tri stagedChild = stagedChildren[child];
            if (stagedChild.V0 < 0 || stagedChild.V1 < 0 || stagedChild.V2 < 0 ||
                stagedChild.V0 > newVertexIndex || stagedChild.V1 > newVertexIndex ||
                stagedChild.V2 > newVertexIndex)
            {
                rejectReason = LocalInsertionRejectReason.DegenerateChild;
                return false;
            }

            Point3d a = StagedPosition(stagedChild.V0);
            Point3d b = StagedPosition(stagedChild.V1);
            Point3d c = StagedPosition(stagedChild.V2);
            double childDoubleArea = FeatureRefinerRivaraPasses.ManagedLength(FeatureRefinerRivaraPasses.ManagedCross(b - a, c - a));
            if (!double.IsFinite(childDoubleArea) || childDoubleArea <= 0.0)
            {
                rejectReason = LocalInsertionRejectReason.DegenerateChild;
                return false;
            }
        }

        // The charge is the closure's own ACTUAL added face count, never an assumed constant: the pass headroom must
        // cover the whole committed closure, so a closure that does not fit is refused before any list is written.
        if ((long)tris.Count + closureDeltaFaces > triangleCeiling)
        {
            rejectReason = LocalInsertionRejectReason.InsufficientHeadroom;
            return false;
        }

        // COMMIT: the vertex, its Birth data and the three triangles, together and only now. The split triangle's slot
        // is inherited by its first child and the other two are appended, so no existing triangle's index ever drifts:
        // a material-domain reverse index and a pending feature demand stay valid across every commit.
        pos.Add(stagedPoint);
        norm.Add(stagedNormal);
        uv.Add(candidate.SourceUv);
        topoGroup.Add(nextTgGroup);
        placed.Add(true);

        tris[triangleIndex] = stagedChildren[0];
        tris.Add(stagedChildren[1]);
        tris.Add(stagedChildren[2]);
        nextTgGroup++;
        insertedVertex = newVertexIndex;
        return true;
    }

    // ---- R7b: local compatible closure, its measured cost, and the benefit ordering --------------------------

    /// <summary>
    /// One local insertion's compatible closure: the split triangle's own three children plus, for every shared
    /// physical edge the new source point would land on, that neighbour's three children. It is computed before
    /// anything is committed, and <see cref="DeltaFaces"/> is the ACTUAL number of added faces rather than an assumed
    /// constant: it is the benefit denominator and the headroom charge.
    /// </summary>
    internal readonly struct LocalClosurePlan
    {
        internal LocalClosurePlan(int childFaces, int affectedNeighbours)
        {
            ChildFaces = childFaces;
            AffectedNeighbours = affectedNeighbours;
        }

        /// <summary>Every child triangle the closure would have to emit.</summary>
        internal int ChildFaces { get; }

        /// <summary>Shared-edge neighbours whose own physical edge the insertion would land on.</summary>
        internal int AffectedNeighbours { get; }

        /// <summary>The closure's children minus the parents it replaces: the faces actually added.</summary>
        internal int DeltaFaces => ChildFaces - (1 + AffectedNeighbours);
    }

    /// <summary>The managed point-to-segment distance the closure's T-junction test uses, so it costs no native call.</summary>
    internal static double PointSegmentDistance(Point3d point, Point3d a, Point3d b)
    {
        Vector3d ab = b - a;
        double lengthSquared = (ab.X * ab.X) + (ab.Y * ab.Y) + (ab.Z * ab.Z);
        if (!double.IsFinite(lengthSquared) || lengthSquared <= 0.0)
        {
            return point.DistanceTo(a);
        }

        Vector3d ap = point - a;
        double t = ((ap.X * ab.X) + (ap.Y * ab.Y) + (ap.Z * ab.Z)) / lengthSquared;
        t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
        double dx = ap.X - (ab.X * t);
        double dy = ap.Y - (ab.Y * t);
        double dz = ap.Z - (ab.Z * t);
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    /// <summary>
    /// The incremental physical-edge to adjacent-triangle relation: one entry per canonical topology-edge pair, holding
    /// the current triangle slots that carry that physical edge on every material side. It is built once per solve and
    /// then maintained by each commit - the split slot is inherited by its first child, which keeps the parent's three
    /// edges, and the two appended children add theirs - so no closure computation ever rescans the whole mesh.
    /// </summary>
    internal static Dictionary<ulong, List<int>> BuildPhysicalEdgeAdjacency(
        IReadOnlyList<FeatureAwareAdaptiveRefiner.Tri> tris,
        IReadOnlyList<int> topoGroup)
    {
        var adjacency = new Dictionary<ulong, List<int>>(tris.Count * 2, EdgeKeyComparer.Instance);
        for (int t = 0; t < tris.Count; t++)
        {
            AddPhysicalEdges(adjacency, tris[t], topoGroup, t);
        }

        return adjacency;
    }

    internal static void AddPhysicalEdges(
        Dictionary<ulong, List<int>> adjacency,
        FeatureAwareAdaptiveRefiner.Tri tri,
        IReadOnlyList<int> topoGroup,
        int triangleIndex)
    {
        RegisterPhysicalEdge(adjacency, topoGroup[tri.V0], topoGroup[tri.V1], triangleIndex);
        RegisterPhysicalEdge(adjacency, topoGroup[tri.V1], topoGroup[tri.V2], triangleIndex);
        RegisterPhysicalEdge(adjacency, topoGroup[tri.V2], topoGroup[tri.V0], triangleIndex);
    }

    internal static void RegisterPhysicalEdge(
        Dictionary<ulong, List<int>> adjacency,
        int tgA,
        int tgB,
        int triangleIndex)
    {
        if (tgA == tgB)
        {
            return;
        }

        ulong key = FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB);
        if (!adjacency.TryGetValue(key, out List<int>? slots))
        {
            slots = new List<int>(2);
            adjacency.Add(key, slots);
        }

        slots.Add(triangleIndex);
    }

    internal static void RemovePhysicalEdges(
        Dictionary<ulong, List<int>> adjacency,
        FeatureAwareAdaptiveRefiner.Tri tri,
        IReadOnlyList<int> topoGroup,
        int triangleIndex)
    {
        UnregisterPhysicalEdge(adjacency, topoGroup[tri.V0], topoGroup[tri.V1], triangleIndex);
        UnregisterPhysicalEdge(adjacency, topoGroup[tri.V1], topoGroup[tri.V2], triangleIndex);
        UnregisterPhysicalEdge(adjacency, topoGroup[tri.V2], topoGroup[tri.V0], triangleIndex);
    }

    internal static void UnregisterPhysicalEdge(
        Dictionary<ulong, List<int>> adjacency,
        int tgA,
        int tgB,
        int triangleIndex)
    {
        if (tgA == tgB)
        {
            return;
        }

        ulong key = FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB);
        if (!adjacency.TryGetValue(key, out List<int>? slots))
        {
            return;
        }

        slots.Remove(triangleIndex);
        if (slots.Count == 0)
        {
            adjacency.Remove(key);
        }
    }

    /// <summary>
    /// Computes one local insertion's full compatible closure before anything is committed: the split triangle's
    /// children, plus every shared physical edge the new source point would land on and the children its neighbour
    /// would therefore owe. The closure is legal exactly when the point is strictly inside the material triangle: no
    /// shared edge is split, both material sides of every shared edge keep their own material vertices, no T-junction
    /// appears and the Miter/topology-group grouping is untouched. A point within the document tolerance of a shared
    /// physical edge would strand the neighbour on the unsplit side of a vertex that now exists, so it is refused as
    /// <see cref="LocalInsertionRejectReason.TeeJunction"/>: this operator has no second split backend to emit that
    /// neighbour, and a half-applied edge split would be the T-junction the round forbids.
    /// </summary>
    internal static bool TryPlanLocalClosure(
        int triangleIndex,
        FeatureLocalizationCandidate candidate,
        IReadOnlyList<FeatureAwareAdaptiveRefiner.Tri> tris,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<int> topoGroup,
        IReadOnlyDictionary<ulong, List<int>> adjacency,
        double documentTolerance,
        out LocalClosurePlan plan,
        out LocalInsertionRejectReason rejectReason)
    {
        plan = new LocalClosurePlan(3, 0);
        rejectReason = LocalInsertionRejectReason.None;
        if (triangleIndex < 0 || triangleIndex >= tris.Count)
        {
            rejectReason = LocalInsertionRejectReason.AlreadySplit;
            return false;
        }

        if (!candidate.SourcePoint.IsValid || !double.IsFinite(documentTolerance) || documentTolerance <= 0.0)
        {
            rejectReason = LocalInsertionRejectReason.SourceProofFailed;
            return false;
        }

        FeatureAwareAdaptiveRefiner.Tri tri = tris[triangleIndex];
        int affected = 0;
        if (!TryPlanClosureEdge(tri.V0, tri.V1, pos, topoGroup, adjacency, triangleIndex, documentTolerance, candidate.SourcePoint, ref affected, ref rejectReason) ||
            !TryPlanClosureEdge(tri.V1, tri.V2, pos, topoGroup, adjacency, triangleIndex, documentTolerance, candidate.SourcePoint, ref affected, ref rejectReason) ||
            !TryPlanClosureEdge(tri.V2, tri.V0, pos, topoGroup, adjacency, triangleIndex, documentTolerance, candidate.SourcePoint, ref affected, ref rejectReason))
        {
            plan = new LocalClosurePlan(3 * (1 + affected), affected);
            return false;
        }

        plan = new LocalClosurePlan(3, 0);
        return true;
    }

    internal static bool TryPlanClosureEdge(
        int va,
        int vb,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<int> topoGroup,
        IReadOnlyDictionary<ulong, List<int>> adjacency,
        int triangleIndex,
        double documentTolerance,
        Point3d point,
        ref int affected,
        ref LocalInsertionRejectReason rejectReason)
    {
        int tgA = topoGroup[va];
        int tgB = topoGroup[vb];
        if (tgA == tgB)
        {
            return true;
        }

        if (!adjacency.TryGetValue(FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB), out List<int>? slots))
        {
            rejectReason = LocalInsertionRejectReason.ClosureIncomplete;
            return false;
        }

        int neighbours = 0;
        for (int s = 0; s < slots.Count; s++)
        {
            if (slots[s] != triangleIndex)
            {
                neighbours++;
            }
        }

        if (neighbours == 0)
        {
            // A boundary edge has no neighbour to strand, so a vertex on it introduces no T-junction.
            return true;
        }

        if (PointSegmentDistance(point, pos[va], pos[vb]) <= documentTolerance)
        {
            affected += neighbours;
            rejectReason = LocalInsertionRejectReason.TeeJunction;
            return false;
        }

        return true;
    }

    /// <summary>
    /// The R7b benefit of one proposed local closure: <c>Q_delta / ActualClosureDeltaFaces</c>. Every witness
    /// contributes its own physical area times <c>max(0, E^2 - epsilon^2)</c>, so a witness inside the document
    /// tolerance contributes nothing and epsilon is never widened. The sum is never divided by the patch area, so one
    /// deep witness keeps its full weight instead of being averaged into a broad shallow field.
    /// </summary>
    internal static double LocalBenefit(double witnessArea, double residual, double tolerance, int deltaFaces)
    {
        if (deltaFaces <= 0 || !double.IsFinite(witnessArea) || witnessArea <= 0.0 ||
            !double.IsFinite(residual) || !double.IsFinite(tolerance) || tolerance <= 0.0)
        {
            return 0.0;
        }

        double excess = (residual * residual) - (tolerance * tolerance);
        return excess > 0.0 ? (witnessArea * excess) / deltaFaces : 0.0;
    }

    /// <summary>
    /// The R7b two-key order: the area-weighted benefit per actually added closure face first, with each proposal's
    /// own largest local witness error beside it. The local term is the control that keeps a small deep pit from being
    /// averaged away: two closures with the same summed benefit are ordered by the deeper single witness, so a broad
    /// shallow field never outranks the pit it surrounds.
    /// </summary>
    internal static int CompareLocalBenefits(
        double leftBenefit,
        double leftLocalMaxError,
        double rightBenefit,
        double rightLocalMaxError)
    {
        int byBenefit = rightBenefit.CompareTo(leftBenefit);
        return byBenefit != 0 ? byBenefit : rightLocalMaxError.CompareTo(leftLocalMaxError);
    }

    /// <summary>
    /// The physical area of one witness texel cell on this patch: the patch's own 3D area divided by the number of
    /// texels its projected coverage spans. This is the <c>w_q</c> of the benefit sum; a patch whose area cannot be
    /// resolved ranks as one witness rather than by a fabricated physical area.
    /// </summary>
    internal static double PatchWitnessArea(FeatureRefinerSchedulerModels.MaterialPatch patch, TextureField tex, IReadOnlyList<Point3d> pos)
    {
        double texelCount = Math.Abs(patch.Det) * tex.Width * tex.Height;
        double area = FeatureRefinerMeshBuilder.TriangleArea(pos[patch.V0], pos[patch.V1], pos[patch.V2]);
        if (!double.IsFinite(area) || area <= 0.0 || !double.IsFinite(texelCount) || texelCount <= 0.0)
        {
            return 1.0;
        }

        return area / texelCount;
    }
}

using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Atomic conforming edge-split kernel.</summary>
internal static class FeatureRefinerConformingSplitter
{
    /// <summary>
    /// The one conforming split kernel that both refinement passes run. It stages one midpoint per canonical
    /// topology edge instant and one material vertex per (vertex pair, source face), samples the original surface
    /// per material side, then builds the split triangles. Nothing outside the staged lists is written until every
    /// candidate has been validated.
    /// <para>
    /// The split parameters are the marked topology edges; the value is the canonical cut parameter, not a distance.
    /// A null source sample is the source-less Mesh, which keeps the discrete chord fallback. The document absolute
    /// tolerance is the source correspondence budget. A refused split returns the caller's own triangle list and
    /// names its reason, having written nothing.
    /// </para>
    /// </summary>
    internal static bool TryExecuteConformingSplit(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        IReadOnlyDictionary<ulong, double> splitByTopoKey,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe? sourceSampleProbe,
        double documentTolerance,
        out List<FeatureAwareAdaptiveRefiner.Tri> splitTriangles,
        out FeatureAwareAdaptiveRefiner.SplitRejectReason rejectReason)
    {
        int triCount = tris.Count;
        int originalVertexCount = pos.Count;
        splitTriangles = tris;
        rejectReason = FeatureAwareAdaptiveRefiner.SplitRejectReason.None;

        // The document absolute tolerance is this round's source correspondence budget; nothing widens it.
        double correspondence = documentTolerance;
        if (sourceSampleProbe is not null && (!double.IsFinite(correspondence) || correspondence <= 0.0))
        {
            rejectReason = FeatureAwareAdaptiveRefiner.SplitRejectReason.InvalidCandidateTopology;
            return false;
        }

        // PLAN: every marked material-side midpoint is sampled and every shared physical midpoint is verified
        // before a single element is written. The staged plan is the only writer the commit below reads.
        var plannedByMaterialEdge = new Dictionary<FeatureAwareAdaptiveRefiner.MvEdgeKey, int>(splitByTopoKey.Count * 2);
        var physicalByTopoKey = new Dictionary<ulong, FeatureAwareAdaptiveRefiner.SplitMidpoint>(splitByTopoKey.Count + 128, EdgeKeyComparer.Instance);
        var planned = new List<FeatureAwareAdaptiveRefiner.PlannedVertex>(splitByTopoKey.Count * 2 + 4);
        var staged = new List<FeatureAwareAdaptiveRefiner.Tri>((int)(triCount * 1.45));
        int stagedNextTgGroup = nextTgGroup;

        FeatureAwareAdaptiveRefiner.SplitRejectReason PlanEdge(int va, int vb, FeatureAwareAdaptiveRefiner.Tri tri, out int virtualIndex)
        {
            virtualIndex = -1;
            int tgA = topoGroup[va];
            int tgB = topoGroup[vb];
            ulong tgKey = FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB);
            if (!splitByTopoKey.TryGetValue(tgKey, out double canonT))
            {
                return FeatureAwareAdaptiveRefiner.SplitRejectReason.InvalidCandidateTopology;
            }

            double tLocal = tgA < tgB ? canonT : (1.0 - canonT);
            if (!double.IsFinite(tLocal))
            {
                return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceParameterInvalid;
            }

            Point2d uvA = uv[va];
            Point2d uvB = uv[vb];
            Point2d uvMid = uvA.IsValid && uvB.IsValid
                ? new Point2d(((1.0 - tLocal) * uvA.X) + (tLocal * uvB.X), ((1.0 - tLocal) * uvA.Y) + (tLocal * uvB.Y))
                : Point2d.Unset;

            Point3d sidePosition;
            Vector3d sideNormal;
            bool sidePlaced;
            if (sourceSampleProbe is null)
            {
                // Source-less Mesh: the discrete chord and the endpoint-lerped normal, exactly as before.
                sidePosition = ((1.0 - tLocal) * pos[va]) + (tLocal * pos[vb]);
                sideNormal = ((1.0 - tLocal) * norm[va]) + (tLocal * norm[vb]);
                if (!FeatureRefinerStarCommit.TryUnitize(ref sideNormal))
                {
                    sideNormal = norm[va];
                }

                sidePlaced = false;
            }
            else
            {
                if (tri.OrigFace < 0 || !uvMid.IsValid ||
                    !double.IsFinite(uvMid.X) || !double.IsFinite(uvMid.Y))
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceParameterInvalid;
                }

                if (!sourceSampleProbe(tri.OrigFace, uvMid, out GeometrySourceEvaluation sample))
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceEvaluationUnavailable;
                }

                if (!sample.Point.IsValid ||
                    !double.IsFinite(sample.Point.X) || !double.IsFinite(sample.Point.Y) ||
                    !double.IsFinite(sample.Point.Z))
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceEvaluationUnavailable;
                }

                // The sample must belong to the triangle it is placed for, or the split would move a different face.
                if ((tri.SourceFace >= 0 && sample.SourceFaceIndex != tri.SourceFace) ||
                    sample.Side != tri.SourceSide)
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceIdentityMismatch;
                }

                sideNormal = sample.Normal;
                if (!FeatureRefinerStarCommit.TryUnitize(ref sideNormal))
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.SourceNormalInvalid;
                }

                sidePosition = sample.Point;
                sidePlaced = true;
            }

            // A reused material edge is verified against this parent before the vertex is borrowed: the
            // parametric sample of the same vertex pair is deterministic, the evaluated original point is not.
            var mvKey = new FeatureAwareAdaptiveRefiner.MvEdgeKey(va, vb, tri.SourceFace);
            if (plannedByMaterialEdge.TryGetValue(mvKey, out int existing))
            {
                FeatureAwareAdaptiveRefiner.PlannedVertex registered = planned[existing - originalVertexCount];
                if (sidePlaced && registered.Position.DistanceToSquared(sidePosition) > correspondence * correspondence)
                {
                    return FeatureAwareAdaptiveRefiner.SplitRejectReason.ReusedMaterialEdgeMismatch;
                }

                virtualIndex = existing;
                return FeatureAwareAdaptiveRefiner.SplitRejectReason.None;
            }

            // One physical midpoint per canonical topology edge, shared by every material side that meets it.
            if (!physicalByTopoKey.TryGetValue(tgKey, out FeatureAwareAdaptiveRefiner.SplitMidpoint physical))
            {
                physical = new FeatureAwareAdaptiveRefiner.SplitMidpoint(stagedNextTgGroup++, sidePosition, sidePlaced);
                physicalByTopoKey.Add(tgKey, physical);
            }
            else if (sidePlaced && physical.Position.DistanceToSquared(sidePosition) > correspondence * correspondence)
            {
                return FeatureAwareAdaptiveRefiner.SplitRejectReason.SharedSourcePointMismatch;
            }

            virtualIndex = originalVertexCount + planned.Count;
            plannedByMaterialEdge.Add(mvKey, virtualIndex);
            planned.Add(new FeatureAwareAdaptiveRefiner.PlannedVertex(physical.Position, sideNormal, uvMid, physical.TgMid, sidePlaced));
            return FeatureAwareAdaptiveRefiner.SplitRejectReason.None;
        }

        Point3d PositionAt(int index) =>
            index < originalVertexCount ? pos[index] : planned[index - originalVertexCount].Position;

        Point2d ParameterAt(int index) =>
            index < originalVertexCount ? uv[index] : planned[index - originalVertexCount].Parameter;

        int Midpoint(int va, int vb, int srcFace, FeatureAwareAdaptiveRefiner.Vec4 lamA, FeatureAwareAdaptiveRefiner.Vec4 lamB, out FeatureAwareAdaptiveRefiner.Vec4 lamMid)
        {
            int tgA = topoGroup[va];
            int tgB = topoGroup[vb];
            double canonT = splitByTopoKey[FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB)];
            lamMid = FeatureAwareAdaptiveRefiner.Vec4.Lerp(lamA, lamB, tgA < tgB ? canonT : (1.0 - canonT));
            return plannedByMaterialEdge[new FeatureAwareAdaptiveRefiner.MvEdgeKey(va, vb, srcFace)];
        }

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            int tg0 = topoGroup[tri.V0];
            int tg1 = topoGroup[tri.V1];
            int tg2 = topoGroup[tri.V2];

            // Opposite edges: e0=(v1,v2), e1=(v2,v0), e2=(v0,v1).
            bool m0 = tg1 != tg2 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg1, tg2));
            bool m1 = tg2 != tg0 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg2, tg0));
            bool m2 = tg0 != tg1 && splitByTopoKey.ContainsKey(FeatureRefinerMeshBuilder.CanonicalKey(tg0, tg1));

            int count = (m0 ? 1 : 0) + (m1 ? 1 : 0) + (m2 ? 1 : 0);
            if (count == 0)
            {
                staged.Add(tri);
                continue;
            }

            // Every marked edge of this triangle is planned before any of its children are built.
            if (m0)
            {
                FeatureAwareAdaptiveRefiner.SplitRejectReason reason = PlanEdge(tri.V1, tri.V2, tri, out _);
                if (reason != FeatureAwareAdaptiveRefiner.SplitRejectReason.None)
                {
                    rejectReason = reason;
                    return false;
                }
            }

            if (m1)
            {
                FeatureAwareAdaptiveRefiner.SplitRejectReason reason = PlanEdge(tri.V2, tri.V0, tri, out _);
                if (reason != FeatureAwareAdaptiveRefiner.SplitRejectReason.None)
                {
                    rejectReason = reason;
                    return false;
                }
            }

            if (m2)
            {
                FeatureAwareAdaptiveRefiner.SplitRejectReason reason = PlanEdge(tri.V0, tri.V1, tri, out _);
                if (reason != FeatureAwareAdaptiveRefiner.SplitRejectReason.None)
                {
                    rejectReason = reason;
                    return false;
                }
            }

            int childrenStart = staged.Count;

            if (count == 1)
            {
                if (m0)
                {
                    int mvM = Midpoint(tri.V1, tri.V2, tri.SourceFace, tri.L1, tri.L2, out FeatureAwareAdaptiveRefiner.Vec4 lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V0, tri.V1, mvM, tri.L0, tri.L1, lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V0, mvM, tri.V2, tri.L0, lm, tri.L2);
                }
                else if (m1)
                {
                    int mvM = Midpoint(tri.V2, tri.V0, tri.SourceFace, tri.L2, tri.L0, out FeatureAwareAdaptiveRefiner.Vec4 lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V1, tri.V2, mvM, tri.L1, tri.L2, lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V1, mvM, tri.V0, tri.L1, lm, tri.L0);
                }
                else
                {
                    int mvM = Midpoint(tri.V0, tri.V1, tri.SourceFace, tri.L0, tri.L1, out FeatureAwareAdaptiveRefiner.Vec4 lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V2, tri.V0, mvM, tri.L2, tri.L0, lm);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V2, mvM, tri.V1, tri.L2, lm, tri.L1);
                }
            }
            else if (count == 2)
            {
                // Rotate so the UNMARKED edge is opposite apex a (b-c is unmarked, a-b & a-c are marked).
                int a, b, c;
                FeatureAwareAdaptiveRefiner.Vec4 la, lb, lc;
                if (!m0)
                {
                    a = tri.V0;
                    b = tri.V1;
                    c = tri.V2;
                    la = tri.L0;
                    lb = tri.L1;
                    lc = tri.L2;
                }
                else if (!m1)
                {
                    a = tri.V1;
                    b = tri.V2;
                    c = tri.V0;
                    la = tri.L1;
                    lb = tri.L2;
                    lc = tri.L0;
                }
                else
                {
                    a = tri.V2;
                    b = tri.V0;
                    c = tri.V1;
                    la = tri.L2;
                    lb = tri.L0;
                    lc = tri.L1;
                }

                int mab = Midpoint(a, b, tri.SourceFace, la, lb, out FeatureAwareAdaptiveRefiner.Vec4 lmab);
                int mac = Midpoint(a, c, tri.SourceFace, la, lc, out FeatureAwareAdaptiveRefiner.Vec4 lmac);

                FeatureRefinerMeshBuilder.AddTri(staged, tri, a, mab, mac, la, lmab, lmac);

                // Split remaining quad (mab, b, c, mac) along shorter diagonal, using the staged positions.
                if (PositionAt(mab).DistanceToSquared(PositionAt(c)) <=
                    PositionAt(b).DistanceToSquared(PositionAt(mac)))
                {
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, mab, b, c, lmab, lb, lc);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, mab, c, mac, lmab, lc, lmac);
                }
                else
                {
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, mab, b, mac, lmab, lb, lmac);
                    FeatureRefinerMeshBuilder.AddTri(staged, tri, b, c, mac, lb, lc, lmac);
                }
            }
            else
            {
                // count == 3: regular 1-to-4 conforming subdivision.
                int m12 = Midpoint(tri.V1, tri.V2, tri.SourceFace, tri.L1, tri.L2, out FeatureAwareAdaptiveRefiner.Vec4 lm12);
                int m20 = Midpoint(tri.V2, tri.V0, tri.SourceFace, tri.L2, tri.L0, out FeatureAwareAdaptiveRefiner.Vec4 lm20);
                int m01 = Midpoint(tri.V0, tri.V1, tri.SourceFace, tri.L0, tri.L1, out FeatureAwareAdaptiveRefiner.Vec4 lm01);

                FeatureRefinerMeshBuilder.AddTri(staged, tri, tri.V0, m01, m20, tri.L0, lm01, lm20);
                FeatureRefinerMeshBuilder.AddTri(staged, tri, m01, tri.V1, m12, lm01, tri.L1, lm12);
                FeatureRefinerMeshBuilder.AddTri(staged, tri, m12, tri.V2, m20, lm12, tri.L2, lm20);
                FeatureRefinerMeshBuilder.AddTri(staged, tri, m01, m12, m20, lm01, lm12, lm20);
            }

            // STAGE CHECK: every child index must resolve, every child must keep the parent's parameter-domain
            // winding, and every child must have a finite, strictly positive 3D area. The parent's coarse chord
            // normal is deliberately not an orientation test: on a curved source a correctly wound child may
            // face away from it, so that predicate refused legal splits.
            Point2d parentUv0 = ParameterAt(tri.V0);
            Point2d parentUv1 = ParameterAt(tri.V1);
            Point2d parentUv2 = ParameterAt(tri.V2);
            bool hasParentUvArea = parentUv0.IsValid && parentUv1.IsValid && parentUv2.IsValid;
            double parentUvArea = hasParentUvArea ? FeatureRefinerRivaraPasses.ManagedUvArea(parentUv0, parentUv1, parentUv2) : 0.0;

            // A collapsed or non-finite parent chart defines no sign to compare; its children inherit that
            // collapse and are still refused by their own zero area, so this is a skip of the sign alone.
            bool hasParentUvSign = hasParentUvArea && double.IsFinite(parentUvArea) && parentUvArea != 0.0;
            int vertexLimit = originalVertexCount + planned.Count;
            for (int child = childrenStart; child < staged.Count; child++)
            {
                FeatureAwareAdaptiveRefiner.Tri candidate = staged[child];
                if (candidate.V0 < 0 || candidate.V1 < 0 || candidate.V2 < 0 ||
                    candidate.V0 >= vertexLimit || candidate.V1 >= vertexLimit || candidate.V2 >= vertexLimit)
                {
                    rejectReason = FeatureAwareAdaptiveRefiner.SplitRejectReason.InvalidCandidateTopology;
                    return false;
                }

                if (hasParentUvArea)
                {
                    Point2d childUv0 = ParameterAt(candidate.V0);
                    Point2d childUv1 = ParameterAt(candidate.V1);
                    Point2d childUv2 = ParameterAt(candidate.V2);
                    if (childUv0.IsValid && childUv1.IsValid && childUv2.IsValid)
                    {
                        double childUvArea = FeatureRefinerRivaraPasses.ManagedUvArea(childUv0, childUv1, childUv2);
                        if (!double.IsFinite(childUvArea) || childUvArea == 0.0 ||
                            (hasParentUvSign && (childUvArea > 0.0) != (parentUvArea > 0.0)))
                        {
                            rejectReason = FeatureAwareAdaptiveRefiner.SplitRejectReason.InvalidCandidateTopology;
                            return false;
                        }
                    }
                }

                Point3d pa = PositionAt(candidate.V0);
                Point3d pb = PositionAt(candidate.V1);
                Point3d pc = PositionAt(candidate.V2);
                Vector3d childCross = FeatureRefinerRivaraPasses.ManagedCross(pb - pa, pc - pa);
                double childLength = FeatureRefinerRivaraPasses.ManagedLength(childCross);
                if (!double.IsFinite(childLength) || childLength <= 0.0)
                {
                    rejectReason = FeatureAwareAdaptiveRefiner.SplitRejectReason.InvalidCandidateTopology;
                    return false;
                }
            }
        }

        // The plan holds the only numbers the five lists receive, so they are committed together and only now.
        if (planned.Count == 0)
        {
            splitTriangles = tris;
            return false;
        }

        int addedCount = planned.Count;
        pos.EnsureCapacity(pos.Count + addedCount);
        norm.EnsureCapacity(norm.Count + addedCount);
        uv.EnsureCapacity(uv.Count + addedCount);
        topoGroup.EnsureCapacity(topoGroup.Count + addedCount);
        placed.EnsureCapacity(placed.Count + addedCount);
        for (int i = 0; i < addedCount; i++)
        {
            FeatureAwareAdaptiveRefiner.PlannedVertex vertex = planned[i];
            pos.Add(vertex.Position);
            norm.Add(vertex.Normal);
            uv.Add(vertex.Parameter);
            topoGroup.Add(vertex.TopoGroup);
            placed.Add(vertex.Placed);
        }

        nextTgGroup = stagedNextTgGroup;
        splitTriangles = staged;
        return staged.Count > triCount;
    }
}

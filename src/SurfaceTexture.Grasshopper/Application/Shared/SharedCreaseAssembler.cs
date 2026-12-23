using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal enum CanonicalSiteKind : byte
{
    Interior = 0,
    SharedEdgeStation = 1,
    SharedCorner = 2,
}

internal readonly record struct CanonicalSiteKey(
    CanonicalSiteKind Kind,
    int SourceId,
    int LocalIndex);

internal readonly record struct PatchSideConstraint(
    int PatchId,
    Point3d BaseP0,
    Vector3d UnitNormalN0,
    double DisplacementD);

internal readonly record struct SharedCreasePatchInput(
    int PatchId,
    CanonicalSiteKey[] VertexSites,
    Point3d[] BasePositions,
    Vector3d[] UnitNormals,
    double[] Displacements,
    (int A, int B, int C)[] Triangles,
    bool EnforcePostMiterNormalOrientation = false);

/// <summary>
/// Shared multi-patch crease miter assembler consuming explicit canonical site identities
/// (interior, ordered shared-edge station, or topological corner). Interior vertices are placed
/// directly via <c>P0 + D * N0</c> without dictionary or constraint-list allocation; only shared
/// boundary stations and corners enter canonical identity resolution and per-side miter solving
/// via <c>MiterDisplacementSolver.TrySolveMiterPlanes</c>.
/// </summary>
internal static class SharedCreaseAssembler
{
    private const double SameNormalMinDot = 1.0 - 1e-10;
    private const double SitePositionMatchMinTol = 1e-6;

    internal static bool TryAssemblePatchesWithMiter(
        IReadOnlyList<SharedCreasePatchInput> patches,
        double maxAbsHeight,
        out Mesh? assembledMesh,
        out int[] facePatchIds,
        out (int A, int B, int C)[] faceLocalTris,
        out bool[] faceIsCrease,
        out string? failureDetail)
    {
        assembledMesh = null;
        facePatchIds = Array.Empty<int>();
        faceLocalTris = Array.Empty<(int A, int B, int C)>();
        faceIsCrease = Array.Empty<bool>();
        failureDetail = null;

        if (patches is null || patches.Count == 0 || !double.IsFinite(maxAbsHeight) || maxAbsHeight < 0.0)
        {
            failureDetail = "Shared crease assembly requires at least one valid patch and finite height magnitude.";
            return false;
        }

        int totalTris = 0;
        var seenPatchIds = new HashSet<int>(patches.Count);
        for (int pi = 0; pi < patches.Count; pi++)
        {
            SharedCreasePatchInput p = patches[pi];
            if (!seenPatchIds.Add(p.PatchId) ||
                p.VertexSites is null || p.BasePositions is null ||
                p.UnitNormals is null || p.Displacements is null ||
                p.Triangles is null || p.Triangles.Length == 0 ||
                p.BasePositions.Length != p.VertexSites.Length ||
                p.UnitNormals.Length != p.VertexSites.Length ||
                p.Displacements.Length != p.VertexSites.Length)
            {
                failureDetail = $"Patch {pi} supplied inconsistent vertex/triangle arrays or duplicate PatchId.";
                return false;
            }

            totalTris += p.Triangles.Length;
        }

        // Interior vertices bypass dictionary hashing and per-vertex constraint list allocation entirely.
        // Encoded localMap values:
        //   -1       => unbound
        //   >= 0     => direct interior global vertex index [0 .. interiorCount - 1]
        //   <= -2    => shared boundary site index bi = -(mapped + 2), mapped to global index (interiorCount + bi)
        var interiorDisplacedVerts = new List<Point3d>(Math.Max(16, totalTris / 2));
        var sharedSiteToBoundaryIdx = new Dictionary<CanonicalSiteKey, int>();
        var boundaryConstraints = new List<List<PatchSideConstraint>>();
        var patchLocalToMapped = new int[patches.Count][];

        for (int pi = 0; pi < patches.Count; pi++)
        {
            SharedCreasePatchInput p = patches[pi];
            int vCount = p.VertexSites.Length;
            var localMap = new int[vCount];
            Array.Fill(localMap, -1);

            for (int ti = 0; ti < p.Triangles.Length; ti++)
            {
                (int a, int b, int c) = p.Triangles[ti];
                if ((uint)a >= (uint)vCount || (uint)b >= (uint)vCount || (uint)c >= (uint)vCount ||
                    a == b || b == c || c == a)
                {
                    failureDetail = $"Patch {p.PatchId} triangle {ti} has invalid or degenerate indices.";
                    return false;
                }

                if (!TryBindLocalVertex(a) || !TryBindLocalVertex(b) || !TryBindLocalVertex(c))
                {
                    return false;
                }
            }

            patchLocalToMapped[pi] = localMap;

            string? localFailure = null;
            bool TryBindLocalVertex(int lv)
            {
                if (localMap[lv] != -1)
                {
                    return true;
                }

                Point3d basePt = p.BasePositions[lv];
                Vector3d n0 = p.UnitNormals[lv];
                double d0 = p.Displacements[lv];
                if (!basePt.IsValid || !double.IsFinite(basePt.X) || !double.IsFinite(basePt.Y) || !double.IsFinite(basePt.Z) ||
                    !n0.IsValid || !double.IsFinite(n0.X) || !double.IsFinite(n0.Y) || !double.IsFinite(n0.Z) ||
                    !double.IsFinite(d0) || !n0.Unitize())
                {
                    localFailure = $"Patch {p.PatchId} vertex {lv} has non-finite position, normal, or displacement.";
                    return false;
                }

                CanonicalSiteKey site = p.VertexSites[lv];
                if (site.Kind == CanonicalSiteKind.Interior)
                {
                    Point3d displacedPt = basePt + (n0 * d0);
                    if (!displacedPt.IsValid || !double.IsFinite(displacedPt.X) || !double.IsFinite(displacedPt.Y) || !double.IsFinite(displacedPt.Z))
                    {
                        localFailure = $"Computed displaced interior vertex on patch {p.PatchId} vertex {lv} is non-finite.";
                        return false;
                    }

                    int gv = interiorDisplacedVerts.Count;
                    interiorDisplacedVerts.Add(displacedPt);
                    localMap[lv] = gv;
                    return true;
                }

                if (!sharedSiteToBoundaryIdx.TryGetValue(site, out int bi))
                {
                    bi = boundaryConstraints.Count;
                    sharedSiteToBoundaryIdx.Add(site, bi);
                    boundaryConstraints.Add(new List<PatchSideConstraint>(2));
                }

                List<PatchSideConstraint> list = boundaryConstraints[bi];
                if (list.Count > 0)
                {
                    double posTol = Math.Max(SitePositionMatchMinTol, 1e-6 * Math.Max(1.0, basePt.DistanceTo(Point3d.Origin)));
                    if (list[0].BaseP0.DistanceTo(basePt) > posTol)
                    {
                        localFailure = $"Canonical site {site} base position mismatch ({list[0].BaseP0.DistanceTo(basePt):E3}).";
                        return false;
                    }
                }

                list.Add(new PatchSideConstraint(p.PatchId, basePt, n0, d0));
                localMap[lv] = -(bi + 2);
                return true;
            }

            if (localFailure is not null)
            {
                failureDetail = localFailure;
                return false;
            }
        }

        int interiorCount = interiorDisplacedVerts.Count;
        int boundaryCount = boundaryConstraints.Count;
        int outVertCount = interiorCount + boundaryCount;
        if (outVertCount < 3 || totalTris == 0)
        {
            failureDetail = "Shared crease assembly produced insufficient referenced vertices or triangles.";
            return false;
        }

        var boundaryIsCrease = new bool[boundaryCount];
        var mesh = new Mesh();
        try
        {
            mesh.Vertices.UseDoublePrecisionVertices = true;

            for (int iv = 0; iv < interiorCount; iv++)
            {
                Point3d pt = interiorDisplacedVerts[iv];
                mesh.Vertices.Add(pt.X, pt.Y, pt.Z);
            }

            for (int bi = 0; bi < boundaryCount; bi++)
            {
                if (!TrySolveBoundarySiteDisplacedPosition(
                        boundaryConstraints[bi],
                        maxAbsHeight,
                        out Point3d displacedPt,
                        out bool isCrease,
                        out string? siteFailure))
                {
                    failureDetail = siteFailure is null
                        ? $"Failed boundary site {bi} resolution."
                        : $"Boundary site {bi}: {siteFailure}";
                    return false;
                }

                boundaryIsCrease[bi] = isCrease;
                mesh.Vertices.Add(displacedPt.X, displacedPt.Y, displacedPt.Z);
            }

            var outPatchIds = new int[totalTris];
            var outLocalTris = new (int A, int B, int C)[totalTris];
            var outCreaseFlags = new bool[totalTris];
            int writeIdx = 0;

            for (int pi = 0; pi < patches.Count; pi++)
            {
                SharedCreasePatchInput p = patches[pi];
                int[] localMap = patchLocalToMapped[pi];
                for (int ti = 0; ti < p.Triangles.Length; ti++)
                {
                    (int la, int lb, int lc) = p.Triangles[ti];
                    int ga = ResolveGlobal(localMap[la], interiorCount);
                    int gb = ResolveGlobal(localMap[lb], interiorCount);
                    int gc = ResolveGlobal(localMap[lc], interiorCount);
                    if (ga == gb || gb == gc || gc == ga)
                    {
                        failureDetail = $"Patch {p.PatchId} triangle {ti} collapsed to duplicate canonical site vertices.";
                        return false;
                    }

                    Point3f pa32 = mesh.Vertices[ga];
                    Point3f pb32 = mesh.Vertices[gb];
                    Point3f pc32 = mesh.Vertices[gc];
                    double ux32 = (double)pb32.X - pa32.X, uy32 = (double)pb32.Y - pa32.Y, uz32 = (double)pb32.Z - pa32.Z;
                    double vx32 = (double)pc32.X - pa32.X, vy32 = (double)pc32.Y - pa32.Y, vz32 = (double)pc32.Z - pa32.Z;
                    double cx32 = (uy32 * vz32) - (uz32 * vy32);
                    double cy32 = (uz32 * vx32) - (ux32 * vz32);
                    double cz32 = (ux32 * vy32) - (uy32 * vx32);
                    double areaSq32 = (cx32 * cx32) + (cy32 * cy32) + (cz32 * cz32);
                    if (!double.IsFinite(areaSq32) || areaSq32 == 0.0)
                    {
                        failureDetail = $"Patch {p.PatchId} post-miter triangle {ti} collapsed to zero area under world-space Point3f quantization.";
                        return false;
                    }

                    if (p.EnforcePostMiterNormalOrientation)
                    {
                        Vector3d refN = p.UnitNormals[la];
                        double signedTwiceArea32 = (cx32 * refN.X) + (cy32 * refN.Y) + (cz32 * refN.Z);
                        if (!double.IsFinite(signedTwiceArea32) || signedTwiceArea32 <= 0.0)
                        {
                            failureDetail = $"Patch {p.PatchId} post-miter triangle {ti} inverted under world-space Point3f quantization.";
                            return false;
                        }
                    }

                    mesh.Faces.AddFace(ga, gb, gc);
                    outPatchIds[writeIdx] = p.PatchId;
                    outLocalTris[writeIdx] = (la, lb, lc);
                    outCreaseFlags[writeIdx] =
                        IsCreaseVertex(ga, interiorCount, boundaryIsCrease) ||
                        IsCreaseVertex(gb, interiorCount, boundaryIsCrease) ||
                        IsCreaseVertex(gc, interiorCount, boundaryIsCrease);
                    writeIdx++;
                }
            }

            mesh.FaceNormals.ComputeFaceNormals();
            mesh.Normals.ComputeNormals();
            if (!mesh.IsValid || mesh.Vertices.Count != outVertCount || mesh.Faces.Count != totalTris)
            {
                failureDetail = "Assembled multi-patch mesh failed basic validity or count checks.";
                return false;
            }

            assembledMesh = mesh;
            facePatchIds = outPatchIds;
            faceLocalTris = outLocalTris;
            faceIsCrease = outCreaseFlags;
            mesh = null!;
            return true;
        }
        finally
        {
            mesh?.Dispose();
        }
    }

    private static int ResolveGlobal(int mapped, int interiorCount) =>
        mapped >= 0 ? mapped : interiorCount + (-(mapped + 2));

    private static bool IsCreaseVertex(int gv, int interiorCount, bool[] boundaryIsCrease) =>
        gv >= interiorCount && boundaryIsCrease[gv - interiorCount];

    internal static bool TrySolveBoundarySiteDisplacedPosition(
        IReadOnlyList<PatchSideConstraint> constraints,
        double maxAbsHeight,
        out Point3d displacedPt,
        out bool isCrease,
        out string? failureDetail)
    {
        displacedPt = Point3d.Unset;
        isCrease = false;
        failureDetail = null;

        if (constraints is null || constraints.Count == 0 || !double.IsFinite(maxAbsHeight) || maxAbsHeight < 0.0)
        {
            failureDetail = "Boundary site resolution requires at least one valid constraint and finite height magnitude.";
            return false;
        }

        Point3d anchor = constraints[0].BaseP0;
        if (constraints.Count == 1)
        {
            displacedPt = anchor + (constraints[0].UnitNormalN0 * constraints[0].DisplacementD);
        }
        else
        {
            double dispAgreeTol = Math.Max(1e-9, 1e-7 * Math.Max(1.0, maxAbsHeight));
            var uniqueNormals = new List<Vector3d>(constraints.Count);
            var uniqueHeights = new List<double>(constraints.Count);

            for (int si = 0; si < constraints.Count; si++)
            {
                PatchSideConstraint sc = constraints[si];
                int existing = -1;
                for (int ui = 0; ui < uniqueNormals.Count; ui++)
                {
                    if (Vector3d.Multiply(uniqueNormals[ui], sc.UnitNormalN0) >= SameNormalMinDot)
                    {
                        existing = ui;
                        break;
                    }
                }

                if (existing >= 0)
                {
                    if (Math.Abs(uniqueHeights[existing] - sc.DisplacementD) > dispAgreeTol)
                    {
                        failureDetail = $"Conflicting displacements along matching normal: {uniqueHeights[existing]:R} vs {sc.DisplacementD:R}.";
                        return false;
                    }

                    continue;
                }

                uniqueNormals.Add(sc.UnitNormalN0);
                uniqueHeights.Add(sc.DisplacementD);
            }

            if (uniqueNormals.Count == 1)
            {
                displacedPt = anchor + (uniqueNormals[0] * uniqueHeights[0]);
            }
            else
            {
                isCrease = true;
                double[] heightArr = uniqueHeights.ToArray();
                if (!MiterDisplacementSolver.TrySolveMiterPlanes(uniqueNormals, heightArr, maxAbsHeight, out Vector3d miter) ||
                    !miter.IsValid)
                {
                    failureDetail = $"Miter plane intersection failed or exceeded residual tolerance ({uniqueNormals.Count} planes).";
                    return false;
                }

                displacedPt = anchor + miter;
            }
        }

        if (!displacedPt.IsValid ||
            !double.IsFinite(displacedPt.X) ||
            !double.IsFinite(displacedPt.Y) ||
            !double.IsFinite(displacedPt.Z))
        {
            failureDetail = "Computed displaced boundary vertex is non-finite.";
            return false;
        }

        return true;
    }

    /// <summary>
    /// Splits a single boundary triangle along edge <paramref name="lo"/>-<paramref name="hi"/> through
    /// ordered intermediate vertex indices <paramref name="newVertsFromLoToHi"/> (matching the edge direction
    /// lo -&gt; hi), updating <paramref name="boundaryTriByEdge"/> and returning the first and last created
    /// triangle indices.
    /// </summary>
    internal static bool TrySplitBoundaryEdgeFan(
        List<(int A, int B, int C)> tris,
        Dictionary<(int Lo, int Hi), int> boundaryTriByEdge,
        int lo,
        int hi,
        IReadOnlyList<int> newVertsFromLoToHi,
        out int firstTriIdx,
        out int lastTriIdx,
        out int v0,
        out int v1,
        out int opp,
        out bool reverseOrder)
    {
        firstTriIdx = -1;
        lastTriIdx = -1;
        v0 = -1;
        v1 = -1;
        opp = -1;
        reverseOrder = false;

        if (newVertsFromLoToHi is null || newVertsFromLoToHi.Count == 0 ||
            !boundaryTriByEdge.Remove((lo, hi), out int triIdx))
        {
            return false;
        }

        (int a, int b, int c) = tris[triIdx];
        if ((a == lo && b == hi) || (a == hi && b == lo))
        {
            v0 = a; v1 = b; opp = c;
        }
        else if ((b == lo && c == hi) || (b == hi && c == lo))
        {
            v0 = b; v1 = c; opp = a;
        }
        else if ((c == lo && a == hi) || (c == hi && a == lo))
        {
            v0 = c; v1 = a; opp = b;
        }
        else
        {
            return false;
        }

        reverseOrder = v0 != lo;

        int prevV = v0;
        firstTriIdx = triIdx;
        lastTriIdx = triIdx;

        int count = newVertsFromLoToHi.Count;
        for (int i = 0; i < count; i++)
        {
            int newV = newVertsFromLoToHi[reverseOrder ? (count - 1 - i) : i];
            int thisTriIdx;
            if (i == 0)
            {
                tris[firstTriIdx] = (prevV, newV, opp);
                thisTriIdx = firstTriIdx;
            }
            else
            {
                thisTriIdx = tris.Count;
                tris.Add((prevV, newV, opp));
            }

            (int Lo, int Hi) subKey = prevV < newV ? (prevV, newV) : (newV, prevV);
            boundaryTriByEdge[subKey] = thisTriIdx;
            lastTriIdx = thisTriIdx;
            prevV = newV;
        }

        lastTriIdx = tris.Count;
        tris.Add((prevV, v1, opp));
        (int Lo, int Hi) finalKey = prevV < v1 ? (prevV, v1) : (v1, prevV);
        boundaryTriByEdge[finalKey] = lastTriIdx;

        (int Lo, int Hi) v1OppKey = v1 < opp ? (v1, opp) : (opp, v1);
        if (boundaryTriByEdge.ContainsKey(v1OppKey))
        {
            boundaryTriByEdge[v1OppKey] = lastTriIdx;
        }

        (int Lo, int Hi) v0OppKey = v0 < opp ? (v0, opp) : (opp, v0);
        if (boundaryTriByEdge.ContainsKey(v0OppKey))
        {
            boundaryTriByEdge[v0OppKey] = firstTriIdx;
        }

        return true;
    }
}

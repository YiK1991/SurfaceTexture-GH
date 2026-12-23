using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Assembles lateral and cap patch inputs with pre-miter float32 orientation checks for capped cylinders.</summary>
internal static class CappedCylinderPatchAssembler
{
    internal static bool TryBuildCappedCylinderPatches(
        Brep brep,
        in CappedCylinderQualifier.CappedCylinderQualification qual,
        CylinderUnwrappedMeshResult unwrapped,
        List<(double S, double Z)> latCoords,
        List<(int A, int B, int C)> latTris,
        double[] bottomUnionS,
        double[] topUnionS,
        CappedCylinderQualifier.CapMeshingData bottomCap,
        CappedCylinderQualifier.CapMeshingData topCap,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double rimMergeTolS,
        double absTol,
        out SharedCreasePatchInput[] patchInputs,
        out CylinderUnrolledCoordinates[] latVertCoords,
        out double seamDisplacementJumpMaxMm,
        out string? failureDetail)
    {
        patchInputs = Array.Empty<SharedCreasePatchInput>();
        latVertCoords = Array.Empty<CylinderUnrolledCoordinates>();
        seamDisplacementJumpMaxMm = 0.0;
        failureDetail = null;

        CappedCylinderQualifier.CappedCylinderQualification qualCopy = qual;
        CylinderDemandWholePilot.CylinderSourceDomain cylDomain = qualCopy.CylinderDomain;
        CylinderMappingFrame frame = cylDomain.Frame;
        double sMin = unwrapped.SMin;
        double sMax = unwrapped.SMax;
        double zMin = Math.Min(cylDomain.AxialMinMm, cylDomain.AxialMaxMm);
        double zMax = Math.Max(cylDomain.AxialMinMm, cylDomain.AxialMaxMm);
        double zTol = Math.Max(1e-9, unwrapped.SnapEpsZ * 0.5);

        int FindRimEdgeId(List<int> edgeIds, double theta)
        {
            if (edgeIds.Count == 1)
            {
                return edgeIds[0];
            }

            double axialMm = ReferenceEquals(edgeIds, qualCopy.BottomRimEdgeIndices) ? zMin : zMax;
            Point3d testPt = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, theta, axialMm);
            int bestId = edgeIds[0];
            double bestDistSq = double.PositiveInfinity;
            for (int i = 0; i < edgeIds.Count; i++)
            {
                BrepEdge edge = brep.Edges[edgeIds[i]];
                if (edge.ClosestPoint(testPt, out double t))
                {
                    double d2 = edge.PointAt(t).DistanceToSquared(testPt);
                    if (d2 < bestDistSq)
                    {
                        bestDistSq = d2;
                        bestId = edge.EdgeIndex;
                    }
                }
            }

            return bestId;
        }

        CanonicalSiteKey ResolveRimSiteKey(
            double s,
            double[] unionS,
            List<int> rimEdgeIds,
            List<(double S, int BrepVertexIndex)> corners,
            out double canonicalS)
        {
            double wrappedS = (Math.Abs(s - sMin) <= rimMergeTolS || Math.Abs(s - sMax) <= rimMergeTolS)
                ? sMin
                : s;
            int idx = FindNearestStationIndex(unionS, wrappedS);
            canonicalS = (Math.Abs(s - sMax) <= rimMergeTolS) ? sMax : unionS[idx];
            if (idx == unionS.Length - 1)
            {
                idx = 0;
                wrappedS = sMin;
            }

            for (int c = 0; c < corners.Count; c++)
            {
                if (Math.Abs(corners[c].S - wrappedS) <= Math.Max(1e-9, 0.5e-6 * frame.Radius))
                {
                    return new CanonicalSiteKey(CanonicalSiteKind.SharedCorner, corners[c].BrepVertexIndex, 0);
                }
            }

            int edgeId = FindRimEdgeId(rimEdgeIds, wrappedS / frame.Radius);
            return new CanonicalSiteKey(CanonicalSiteKind.SharedEdgeStation, edgeId, idx);
        }

        // Collect sorted lateral seam interior Z stations cleanly so left and right seams share 1:1 CanonicalSiteKey.
        var rawSeamZ = new List<double>();
        for (int i = 0; i < latCoords.Count; i++)
        {
            (double s, double z) = latCoords[i];
            if ((Math.Abs(s - sMin) <= rimMergeTolS || Math.Abs(s - sMax) <= rimMergeTolS) &&
                z > zMin + zTol && z < zMax - zTol)
            {
                rawSeamZ.Add(z);
            }
        }

        rawSeamZ.Sort();
        var seamInteriorZs = new List<double>(rawSeamZ.Count);
        for (int i = 0; i < rawSeamZ.Count; i++)
        {
            if (seamInteriorZs.Count == 0 || rawSeamZ[i] - seamInteriorZs[^1] > zTol)
            {
                seamInteriorZs.Add(rawSeamZ[i]);
            }
        }

        int latVCount = latCoords.Count;
        var latSites = new CanonicalSiteKey[latVCount];
        var latBase = new Point3d[latVCount];
        var latNormals = new Vector3d[latVCount];
        var latDisps = new double[latVCount];
        latVertCoords = new CylinderUnrolledCoordinates[latVCount];

        // Fail-closed 0.9 axial/radial inward retreat guards over the final rim station union. Interior lateral
        // and cap domains are already built on their concave-trimmed bounds with vertical/radial collars, so no
        // post-meshing coordinate remapping is applied here.
        double maxInwardBotZ = 0.0;
        double maxInwardTopZ = 0.0;
        double maxInwardBotR = 0.0;
        double maxInwardTopR = 0.0;
        if (height != 0.0)
        {
            Vector3d botNormal = qualCopy.BottomCapDomain.UnitNormal;
            Vector3d topNormal = qualCopy.TopCapDomain.UnitNormal;
            double botOutSign = Vector3d.Multiply(botNormal, new Vector3d(frame.AxisX, frame.AxisY, frame.AxisZ)) < 0.0
                ? 1.0
                : -1.0;
            double topOutSign = Vector3d.Multiply(topNormal, new Vector3d(frame.AxisX, frame.AxisY, frame.AxisZ)) > 0.0
                ? 1.0
                : -1.0;

            double[] botCapDisps = StreamCapStations(bottomUnionS, zMin, botNormal);
            double[] topCapDisps = StreamCapStations(topUnionS, zMax, topNormal);
            for (int i = 0; i < bottomUnionS.Length; i++)
            {
                double s = bottomUnionS[i];
                double botCapDisp = botCapDisps[i];
                if (!double.IsFinite(botCapDisp) || !TrySampleLateralDisplacement(s, zMin, out double botLatDisp))
                {
                    failureDetail = "Concave inward rim displacement evaluation failed on bottom/top rim station.";
                    return false;
                }

                maxInwardBotZ = Math.Max(maxInwardBotZ, Math.Max(0.0, -(botOutSign * botCapDisp)));
                maxInwardBotR = Math.Max(maxInwardBotR, Math.Max(0.0, -(unwrapped.InwardNormal ? -botLatDisp : botLatDisp)));
            }

            for (int i = 0; i < topUnionS.Length; i++)
            {
                double s = topUnionS[i];
                double topCapDisp = topCapDisps[i];
                if (!double.IsFinite(topCapDisp) || !TrySampleLateralDisplacement(s, zMax, out double topLatDisp))
                {
                    failureDetail = "Concave inward rim displacement evaluation failed on bottom/top rim station.";
                    return false;
                }

                maxInwardTopZ = Math.Max(maxInwardTopZ, Math.Max(0.0, -(topOutSign * topCapDisp)));
                maxInwardTopR = Math.Max(maxInwardTopR, Math.Max(0.0, -(unwrapped.InwardNormal ? -topLatDisp : topLatDisp)));
            }
        }

        // A retreat that consumes >= 90% of the axial span (or of the radius) leaves no positive-Jacobian interior
        // domain to remap onto, so the solve must refuse rather than publish an inverted Mesh.
        if (maxInwardBotZ + maxInwardTopZ >= 0.9 * (zMax - zMin))
        {
            failureDetail = "Concave inward cap miter exceeds cylinder axial span.";
            return false;
        }

        if (maxInwardBotR >= 0.9 * frame.Radius || maxInwardTopR >= 0.9 * frame.Radius)
        {
            failureDetail = "Concave inward lateral miter exceeds cylinder radius.";
            return false;
        }

        // A non-commensurate closed seam carries different radial displacement at sMin and sMax. Both stations
        // must hold distinct CanonicalSiteKey identities, otherwise SharedCreaseAssembler reconciles two
        // different displacement constraints at one boundary site and the miter cannot be solved honestly.
        // A closed seam must stay welded wherever the two sides land on the same displaced 3D point and stay
        // split only where the radial displacement genuinely differs, so the right-hand seam stations get their
        // own identity here and are re-unified by an exact 3D check once every station has been lifted.
        const int RightRimSourceIdOffset = 100_000;
        static CanonicalSiteKey SeparateRightRimSite(CanonicalSiteKey left)
            => new(left.Kind, left.SourceId + RightRimSourceIdOffset, left.LocalIndex);

        for (int vi = 0; vi < latVCount; vi++)
        {
            (double s, double z) = latCoords[vi];
            double evalS = s;
            double evalZ = z;
            bool isSeamS = Math.Abs(s - sMin) <= rimMergeTolS || Math.Abs(s - sMax) <= rimMergeTolS;
            if (Math.Abs(s - sMin) <= rimMergeTolS) evalS = sMin;
            else if (Math.Abs(s - sMax) <= rimMergeTolS) evalS = sMax;

            if (Math.Abs(z - zMin) <= zTol)
            {
                evalZ = zMin;
                bool rimAtSMax = Math.Abs(evalS - sMax) <= rimMergeTolS;
                latSites[vi] = ResolveRimSiteKey(evalS, bottomUnionS, qual.BottomRimEdgeIndices, qual.BottomCorners, out evalS);
                if (rimAtSMax)
                {
                    latSites[vi] = SeparateRightRimSite(latSites[vi]);
                }
            }
            else if (Math.Abs(z - zMax) <= zTol)
            {
                evalZ = zMax;
                bool rimAtSMax = Math.Abs(evalS - sMax) <= rimMergeTolS;
                latSites[vi] = ResolveRimSiteKey(evalS, topUnionS, qual.TopRimEdgeIndices, qual.TopCorners, out evalS);
                if (rimAtSMax)
                {
                    latSites[vi] = SeparateRightRimSite(latSites[vi]);
                }
            }
            else if (isSeamS)
            {
                int seamIdx = FindNearestStationIndex(seamInteriorZs, z);
                evalZ = seamInteriorZs[seamIdx];
                bool rightSeamStation = Math.Abs(evalS - sMax) <= rimMergeTolS;
                latSites[vi] = new CanonicalSiteKey(
                    CanonicalSiteKind.SharedEdgeStation,
                    rightSeamStation ? qual.LateralSeamSourceId + RightRimSourceIdOffset : qual.LateralSeamSourceId,
                    seamIdx);
            }
            else
            {
                latSites[vi] = new CanonicalSiteKey(CanonicalSiteKind.Interior, 0, vi);
            }

            // Lateral interior vertices are already constructed directly on the concave-trimmed axial domain
            // [zBotInner, zTopInner] and stitched to the rim via vertical-edge collar rings, so no post-meshing
            // axial coordinate remap is applied here (zero interior material drift).
            latCoords[vi] = (evalS, evalZ);

            if (!CylinderDemandMesh.TryLiftUnwrappedVertex(
                    frame,
                    field.ProcessedTexture,
                    neutral,
                    height,
                    unwrapped.InwardNormal,
                    unwrapped.ResolvedThetaStart,
                    unwrapped.ResolvedThetaEnd,
                    unwrapped.IsFullClosed,
                    sMin,
                    sMax,
                    evalS,
                    evalZ,
                    out CylinderDemandVertex dv))
            {
                failureDetail = $"Failed to lift lateral cylinder vertex {vi}.";
                return false;
            }

            latBase[vi] = new Point3d(dv.BaseX, dv.BaseY, dv.BaseZ);
            latNormals[vi] = new Vector3d(dv.Nx, dv.Ny, dv.Nz);
            latDisps[vi] = dv.Displacement;
            latVertCoords[vi] = dv.Coordinates;
        }

        if (!CappedCylinderSeamAndRimHelpers.TryPairClosedSeamStations(
                latCoords, latVCount, latBase, latNormals, latDisps, latSites, seamInteriorZs,
                sMin, sMax, zMin, zMax, zTol, rimMergeTolS, frame.Radius,
                qual.CylinderDomain.Frame.AssessSeam().IsCommensurate,
                out int[] leftByStation,
                out int[] rightByStation,
                out bool[] isSplit,
                out double seamDispJumpMaxMmLocal,
                out string? pairFailure))
        {
            failureDetail = pairFailure ?? "Closed seam station pairing failed.";
            return false;
        }

        int stationTotal = isSplit.Length;

        var latOutTrisList = new List<(int A, int B, int C)>(latTris.Count + (2 * stationTotal));
        for (int ti = 0; ti < latTris.Count; ti++)
        {
            (int a, int b, int c) = latTris[ti];
            latOutTrisList.Add(unwrapped.InwardNormal ? (a, c, b) : (a, b, c));
        }

        // Single-authority radial step wall shared with CylinderSeamClosure.AppendClosedCircumferenceMesh.
        CylinderSeamClosure.AppendStepWallTriangles(
            leftByStation, rightByStation, isSplit, unwrapped.InwardNormal, latOutTrisList);

        seamDisplacementJumpMaxMm = seamDispJumpMaxMmLocal;
        var latOutTris = latOutTrisList.ToArray();

        string? capEarFailure = null;
        SharedCreasePatchInput? BuildCapPatchInput(
            int patchId,
            CappedCylinderQualifier.CapMeshingData cap,
            in UntrimmedPlanarSourceDomain capDomain,
            in AlignedPlaneMapping capMapping,
            double[] unionS,
            List<int> rimEdges,
            List<(double S, int BrepVertexIndex)> corners,
            double rimAxialMm,
            bool isBottomCap)
        {
            int nV = cap.Verts2D.Count;
            var sites = new CanonicalSiteKey[nV];
            var basePts = new Point3d[nV];
            var normals = new Vector3d[nV];

            for (int vi = 0; vi < nV; vi++)
            {
                Point3d p0 = AlignedPlaneMapping.SurfaceUvToWorld(capDomain, cap.SurfaceUvs[vi]);
                if (cap.RimSByVertex.TryGetValue(vi, out double rawS))
                {
                    sites[vi] = ResolveRimSiteKey(rawS, unionS, rimEdges, corners, out double snappedS);

                    p0 = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, snappedS / frame.Radius, rimAxialMm);
                }
                else
                {
                    sites[vi] = new CanonicalSiteKey(CanonicalSiteKind.Interior, patchId, vi);
                }

                basePts[vi] = p0;
                normals[vi] = capDomain.UnitNormal;
            }

            double[] disps = height != 0.0
                ? CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                    basePts, capDomain.UnitNormal, spatial.Placement, field, neutral, height)
                : new double[nV];

            var outTris = new (int A, int B, int C)[cap.Tris2D.Count];
            for (int ti = 0; ti < cap.Tris2D.Count; ti++)
            {
                (int a, int b, int c) = cap.Tris2D[ti];
                double dot = Vector3d.Multiply(
                    Vector3d.CrossProduct(basePts[b] - basePts[a], basePts[c] - basePts[a]),
                    capDomain.UnitNormal);
                outTris[ti] = dot >= 0.0 ? (a, b, c) : (a, c, b);
            }

            // thetaStart ear: the unrolled cap disc carries one seam vertex, so a split rim needs the extra
            // vertex and one ear triangle or three naked edges remain; equal displacement stays bit-identical.
            int rimStation = isBottomCap ? 0 : stationTotal - 1;
            if (isSplit[rimStation])
            {
                int v0 = -1;
                for (int vi = 0; vi < nV; vi++)
                {
                    if (cap.RimSByVertex.TryGetValue(vi, out double rimS) &&
                        Math.Abs(rimS - sMin) <= rimMergeTolS)
                    {
                        v0 = vi;
                        break;
                    }
                }

                if (v0 < 0)
                {
                    capEarFailure = $"Split {(isBottomCap ? "bottom" : "top")} cap rim has no thetaStart seam vertex for the ear.";
                    return null;
                }

                {
                    int vPrev = CappedCylinderSeamAndRimHelpers.FindRimVertexNearest(cap.RimSByVertex, unionS[^2]), vNext = CappedCylinderSeamAndRimHelpers.FindRimVertexNearest(cap.RimSByVertex, unionS[1]);
                    int latLeft = leftByStation[rimStation];
                    int latRight = rightByStation[rimStation];
                    double dLeft = latLeft >= 0 ? latDisps[latLeft] : 0.0, dRight = latRight >= 0 ? latDisps[latRight] : 0.0;
                    double rLeft = frame.Radius + (unwrapped.InwardNormal ? -dLeft : dLeft);
                    double rRight = frame.Radius + (unwrapped.InwardNormal ? -dRight : dRight);

                    int partner = rLeft < rRight ? vPrev : vNext;
                    if (partner < 0)
                    {
                        capEarFailure = "Split cap rim could not resolve the ear partner rim vertex.";
                        return null;
                    }
                    {
                        int earVertex = nV;
                        var grownSites = new CanonicalSiteKey[nV + 1];
                        var grownBase = new Point3d[nV + 1];
                        var grownNormals = new Vector3d[nV + 1];
                        var grownDisps = new double[nV + 1];
                        Array.Copy(sites, grownSites, nV);
                        Array.Copy(basePts, grownBase, nV);
                        Array.Copy(normals, grownNormals, nV);
                        Array.Copy(disps, grownDisps, nV);
                        grownBase[earVertex] = basePts[v0];
                        grownNormals[earVertex] = normals[v0];
                        grownDisps[earVertex] = disps[v0];
                        grownSites[earVertex] = rLeft < rRight ? SeparateRightRimSite(sites[v0]) : sites[v0];
                        if (rLeft >= rRight)
                        {
                            grownSites[v0] = SeparateRightRimSite(sites[v0]);
                        }


                        if (!CylinderSeamClosure.TryAppendCapEar(
                                outTris, v0, partner, earVertex, out List<(int A, int B, int C)> grownTris))
                        {
                            // Falling through here would publish a split cap with no ear, i.e. a hole.
                            capEarFailure = "Split cap rim has no directed boundary edge spanning the ear stations.";
                            return null;
                        }

                        // CappedCylinderFacetEvaluator indexes SurfaceUvs by the same vertex id, so the ear
                        // vertex must carry a UV entry or facet preparation throws IndexOutOfRange.
                        cap.SurfaceUvs.Add(cap.SurfaceUvs[v0]);
                        return new SharedCreasePatchInput(
                            patchId, grownSites, grownBase, grownNormals, grownDisps, grownTris.ToArray(),
                            EnforcePostMiterNormalOrientation: true);
                    }
                }
            }

            return new SharedCreasePatchInput(patchId, sites, basePts, normals, disps, outTris, EnforcePostMiterNormalOrientation: true);
        }

        SharedCreasePatchInput? bottomBuilt = BuildCapPatchInput(
            patchId: 1, bottomCap, qual.BottomCapDomain, qual.BottomCapMapping,
            bottomUnionS, qual.BottomRimEdgeIndices, qual.BottomCorners, zMin, isBottomCap: true);
        if (bottomBuilt is null)
        {
            failureDetail = capEarFailure ?? "Bottom cap patch assembly failed.";
            return false;
        }

        SharedCreasePatchInput? topBuilt = BuildCapPatchInput(
            patchId: 2, topCap, qual.TopCapDomain, qual.TopCapMapping,
            topUnionS, qual.TopRimEdgeIndices, qual.TopCorners, zMax, isBottomCap: false);
        if (topBuilt is null)
        {
            failureDetail = capEarFailure ?? "Top cap patch assembly failed.";
            return false;
        }

        SharedCreasePatchInput bottomInput = bottomBuilt.Value;
        SharedCreasePatchInput topInput = topBuilt.Value;

        for (int i = 0; i < bottomInput.Displacements.Length; i++)
        {
            if (!double.IsFinite(bottomInput.Displacements[i]))
            {
                failureDetail = $"Triplanar cap evaluation failed on bottom cap vertex {i}.";
                return false;
            }
        }

        for (int i = 0; i < topInput.Displacements.Length; i++)
        {
            if (!double.IsFinite(topInput.Displacements[i]))
            {
                failureDetail = $"Triplanar cap evaluation failed on top cap vertex {i}.";
                return false;
            }
        }

        // Pre-miter world-space Point3f orientation guard on uncoupled cap patch inputs (final post-miter
        // Point3f vertices are verified again inside SharedCreaseAssembler via EnforcePostMiterNormalOrientation).
        // Only the base cap triangles are checked here. The thetaStart ear deliberately collapses to zero area
        // before the shared miter separates the two radial stations, so its real orientation is validated after
        // mitering by SharedCreaseAssembler.EnforcePostMiterNormalOrientation instead.
        bool VerifyPreMiterCapWorldFloat32NonDegenerate(
            in SharedCreasePatchInput capInput,
            Vector3d unitNormal,
            string capLabel,
            int baseTriangleCount,
            out string? err)
        {
            var nTuple = (unitNormal.X, unitNormal.Y, unitNormal.Z);
            for (int ti = 0; ti < Math.Min(baseTriangleCount, capInput.Triangles.Length); ti++)
            {
                (int a, int b, int c) = capInput.Triangles[ti];
                Point3d pa = capInput.BasePositions[a] + (capInput.Displacements[a] * capInput.UnitNormals[a]);
                Point3d pb = capInput.BasePositions[b] + (capInput.Displacements[b] * capInput.UnitNormals[b]);
                Point3d pc = capInput.BasePositions[c] + (capInput.Displacements[c] * capInput.UnitNormals[c]);
                CapTriangleOrientation clsWorld32 = CylinderRimArcBuilder.ClassifyWorldFloat32CapTriangle(
                    (pa.X, pa.Y, pa.Z), (pb.X, pb.Y, pb.Z), (pc.X, pc.Y, pc.Z), in nTuple);
                if (clsWorld32 != CapTriangleOrientation.PositiveValid)
                {
                    err = $"{capLabel} pre-miter cap triangle {ti} became {clsWorld32} under world-space Point3f quantization.";
                    return false;
                }
            }

            err = null;
            return true;
        }

        if (!VerifyPreMiterCapWorldFloat32NonDegenerate(in bottomInput, qual.BottomCapDomain.UnitNormal, "Bottom", bottomCap.Tris2D.Count, out string? bot32Err))
        {
            failureDetail = bot32Err!;
            return false;
        }

        if (!VerifyPreMiterCapWorldFloat32NonDegenerate(in topInput, qual.TopCapDomain.UnitNormal, "Top", topCap.Tris2D.Count, out string? top32Err))
        {
            failureDetail = top32Err!;
            return false;
        }

        patchInputs = new[]
        {
            new SharedCreasePatchInput(0, latSites, latBase, latNormals, latDisps, latOutTris),
            bottomInput,
            topInput,
        };
        return true;

        // Cap displacement samples stream through the single canonical chunked evaluator.
        double[] StreamCapStations(double[] stations, double axialMm, Vector3d normal)
        {
            var pts = new Point3d[stations.Length];
            for (int i = 0; i < stations.Length; i++)
                pts[i] = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, stations[i] / frame.Radius, axialMm);
            return CappedCylinderSeamAndRimHelpers.EvaluateCapDisplacementsStreaming(
                pts, normal, spatial.Placement, field, neutral, height);
        }

        bool TrySampleLateralDisplacement(double s, double axialMm, out double displacement)
        {
            displacement = 0.0;
            if (!CylinderDemandMesh.TryLiftUnwrappedVertex(
                    frame, field.ProcessedTexture, neutral, height, unwrapped.InwardNormal,
                    unwrapped.ResolvedThetaStart, unwrapped.ResolvedThetaEnd, unwrapped.IsFullClosed,
                    sMin, sMax, s, axialMm, out CylinderDemandVertex v))
            {
                return false;
            }

            displacement = v.Displacement;
            return double.IsFinite(displacement);
        }

        static int FindNearestStationIndex(IReadOnlyList<double> sorted, double target)
        {
            int best = 0;
            double bestDiff = double.PositiveInfinity;
            for (int i = 0; i < sorted.Count; i++)
            {
                double d = Math.Abs(sorted[i] - target);
                if (d < bestDiff) { bestDiff = d; best = i; }
            }

            return best;
        }
    }
}

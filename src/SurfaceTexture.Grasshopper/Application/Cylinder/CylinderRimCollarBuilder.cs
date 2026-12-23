using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Lateral vertical-edge collars, radial cap collars and sorted rim station union builders.</summary>
internal static class CylinderRimCollarBuilder
{
    internal static bool TryAttachVerticalEdgeRimCollar(
        bool isBottom,
        double zRimPlane,
        double zInnerPlane,
        double[] rimStationsS,
        double[] rimMiteredZs,
        int ringCount,
        double sMin,
        double sMax,
        double sTol,
        double zTol,
        List<(double S, double Z)> latCoords,
        List<(int A, int B, int C)> latTris,
        int maxAdditionalTriangles)
    {
        int count = rimStationsS.Length;
        if (count < 4 || rimMiteredZs.Length != count || ringCount < 1 ||
            (2L * ringCount * (count - 1)) > maxAdditionalTriangles)
        {
            return false;
        }

        // Locate each existing interior boundary vertex at (rimStationsS[j], zInnerPlane).
        var innerIdx = new int[count];
        Array.Fill(innerIdx, -1);
        for (int vi = 0; vi < latCoords.Count; vi++)
        {
            (double s, double z) = latCoords[vi];
            if (Math.Abs(z - zInnerPlane) > zTol)
            {
                continue;
            }

            int lo = 0;
            int hi = count - 1;
            while (lo <= hi)
            {
                int mid = lo + ((hi - lo) >> 1);
                if (rimStationsS[mid] < s) lo = mid + 1;
                else hi = mid - 1;
            }

            int best = -1;
            double bestDiff = double.PositiveInfinity;
            if (lo < count)
            {
                double d = Math.Abs(rimStationsS[lo] - s);
                if (d < bestDiff) { bestDiff = d; best = lo; }
            }

            if (lo > 0)
            {
                double d = Math.Abs(rimStationsS[lo - 1] - s);
                if (d < bestDiff) { bestDiff = d; best = lo - 1; }
            }

            if (best >= 0 && bestDiff <= sTol && innerIdx[best] < 0)
            {
                innerIdx[best] = vi;
            }
        }

        for (int j = 0; j < count; j++)
        {
            if (innerIdx[j] < 0)
            {
                return false;
            }

            double zMiter = j == count - 1 ? rimMiteredZs[0] : rimMiteredZs[j];
            if (isBottom
                ? Math.Max(zRimPlane, zMiter) >= zInnerPlane - 1e-9
                : Math.Min(zRimPlane, zMiter) <= zInnerPlane + 1e-9)
            {
                return false;
            }
        }

        // Build ringCount + 1 concentric station rings ordered monotonically in increasing Z.
        // For bottom: ring 0 = rim (zRimPlane), ring ringCount = existing inner boundary (zInnerPlane).
        // For top:    ring 0 = existing inner boundary (zInnerPlane), ring ringCount = rim (zRimPlane).
        var rings = new int[ringCount + 1][];
        for (int k = 0; k <= ringCount; k++)
        {
            rings[k] = new int[count];
        }

        if (isBottom)
        {
            for (int j = 0; j < count; j++)
            {
                double s = j == 0 ? sMin : (j == count - 1 ? sMax : rimStationsS[j]);
                rings[0][j] = latCoords.Count;
                latCoords.Add((s, zRimPlane));
                rings[ringCount][j] = innerIdx[j];
            }

            for (int k = 1; k < ringCount; k++)
            {
                double t = k / (double)ringCount;
                for (int j = 0; j < count; j++)
                {
                    double s = j == 0 ? sMin : (j == count - 1 ? sMax : rimStationsS[j]);
                    double zMiter = j == count - 1 ? rimMiteredZs[0] : rimMiteredZs[j];
                    double zStart = Math.Max(zRimPlane, zMiter);
                    double zk = zStart + (t * (zInnerPlane - zStart));
                    rings[k][j] = latCoords.Count;
                    latCoords.Add((s, zk));
                }
            }
        }
        else
        {
            for (int j = 0; j < count; j++)
            {
                double s = j == 0 ? sMin : (j == count - 1 ? sMax : rimStationsS[j]);
                rings[0][j] = innerIdx[j];
                rings[ringCount][j] = latCoords.Count;
                latCoords.Add((s, zRimPlane));
            }

            for (int k = 1; k < ringCount; k++)
            {
                double t = k / (double)ringCount;
                for (int j = 0; j < count; j++)
                {
                    double s = j == 0 ? sMin : (j == count - 1 ? sMax : rimStationsS[j]);
                    double zMiter = j == count - 1 ? rimMiteredZs[0] : rimMiteredZs[j];
                    double zEnd = Math.Min(zRimPlane, zMiter);
                    double zk = zInnerPlane + (t * (zEnd - zInnerPlane));
                    rings[k][j] = latCoords.Count;
                    latCoords.Add((s, zk));
                }
            }
        }

        for (int k = 0; k < ringCount; k++)
        {
            int[] lower = rings[k];
            int[] upper = rings[k + 1];
            for (int j = 0; j < count - 1; j++)
            {
                int a = lower[j];
                int b = lower[j + 1];
                int c = upper[j + 1];
                int d = upper[j];
                latTris.Add((a, b, c));
                latTris.Add((a, c, d));
            }
        }

        return true;
    }

    internal static bool TryFormSortedRimUnion(
        List<double> lateralS,
        List<(double S, int BrepVertexIndex)> corners,
        CappedCylinderQualifier.CapMeshingData cap,
        CylinderMappingFrame frame,
        double thetaStart,
        double sMin,
        double sMax,
        double mergeTolS,
        out double[] sortedUnionS)
    {
        sortedUnionS = Array.Empty<double>();
        double radius = frame.Radius;

        var anchors = new List<double>(lateralS.Count + corners.Count);
        for (int i = 0; i < lateralS.Count; i++)
        {
            anchors.Add(lateralS[i]);
        }

        for (int i = 0; i < corners.Count; i++)
        {
            bool nearAnchor = false;
            for (int a = 0; a < anchors.Count; a++)
            {
                if (Math.Abs(anchors[a] - corners[i].S) <= mergeTolS)
                {
                    nearAnchor = true;
                    break;
                }
            }

            if (!nearAnchor)
            {
                anchors.Add(corners[i].S);
            }
        }

        var merged = new List<double>(anchors.Count + cap.BoundaryLoop.Count);
        merged.AddRange(anchors);
        for (int li = 0; li < cap.BoundaryLoop.Count; li++)
        {
            double cs = radius * cap.BoundaryThetas[li];
            bool nearExisting = false;
            for (int m = 0; m < merged.Count; m++)
            {
                if (Math.Abs(merged[m] - cs) <= mergeTolS)
                {
                    nearExisting = true;
                    break;
                }
            }

            if (!nearExisting && cs > sMin + mergeTolS && cs < sMax - mergeTolS)
            {
                merged.Add(cs);
            }
        }

        if (merged.IndexOf(sMin) < 0) merged.Add(sMin);
        if (merged.IndexOf(sMax) < 0) merged.Add(sMax);
        merged.Sort();

        var unique = new List<double>(merged.Count);
        for (int i = 0; i < merged.Count; i++)
        {
            if (unique.Count == 0 || merged[i] - unique[^1] > 1e-11)
            {
                unique.Add(merged[i]);
            }
        }

        unique[0] = sMin;
        unique[^1] = sMax;
        sortedUnionS = unique.ToArray();
        _ = thetaStart;
        return sortedUnionS.Length >= 4;
    }

    internal delegate bool RimLatDispSampler(double s, double axialMm, out double disp);

    internal static bool TryAttachRadialEdgeCapCollar(
        CylinderMappingFrame frame,
        double rimAxialMm,
        double innerRadius,
        in UntrimmedPlanarSourceDomain capDomain,
        in AlignedPlaneMapping capMapping,
        bool inwardNormal,
        RimLatDispSampler trySampleLatDisp,
        int ringCount,
        CappedCylinderQualifier.CapMeshingData cap,
        int maxAdditionalTriangles)
    {
        if (ringCount < 1 || innerRadius <= 0.0 || innerRadius >= frame.Radius ||
            !AlignedPlaneMapping.TryComputeOrthonormalBasis(capDomain, out Vector3d e1, out Vector3d e2) ||
            !CylinderCapPolygonRepair.TryExtractSingleCcwBoundaryLoop(cap.Tris2D, out List<int> innerLoop, out _) ||
            innerLoop.Count < 3 ||
            (2L * ringCount * innerLoop.Count) > maxAdditionalTriangles)
        {
            return false;
        }

        double radius = frame.Radius;
        int n = innerLoop.Count;
        var sStations = new double[n];
        var rMiterEnds = new double[n];
        for (int li = 0; li < n; li++)
        {
            if (!cap.RimSByVertex.TryGetValue(innerLoop[li], out double sRim) ||
                !trySampleLatDisp(sRim, rimAxialMm, out double latDisp))
            {
                return false;
            }

            sStations[li] = sRim;
            double rMiter = radius + (inwardNormal ? -latDisp : latDisp);
            if (rMiter <= innerRadius + 1e-9)
            {
                return false;
            }

            rMiterEnds[li] = Math.Min(radius, rMiter);
            cap.RimSByVertex.Remove(innerLoop[li]);
        }

        var rings = new int[ringCount + 1][];
        rings[0] = innerLoop.ToArray();
        for (int k = 1; k <= ringCount; k++)
        {
            rings[k] = new int[n];
            double t = k / (double)ringCount;
            for (int li = 0; li < n; li++)
            {
                double rk = k == ringCount
                    ? radius
                    : innerRadius + (t * (rMiterEnds[li] - innerRadius));
                double theta = sStations[li] / radius;
                Point3d wp = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, theta, rimAxialMm, rk);
                Vector3d d = wp - capDomain.Origin;
                int vi = cap.Verts2D.Count;
                cap.Verts2D.Add((Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2)));
                cap.SurfaceUvs.Add(capMapping.WorldToSurfaceUv(capDomain, wp));
                rings[k][li] = vi;
                if (k == ringCount)
                {
                    cap.RimSByVertex[vi] = sStations[li];
                }
            }
        }

        for (int k = 0; k < ringCount; k++)
        {
            int[] inner = rings[k];
            int[] outer = rings[k + 1];
            for (int li = 0; li < n; li++)
            {
                int next = (li + 1) % n;
                int a = inner[li];
                int b = inner[next];
                int c = outer[next];
                int d = outer[li];
                cap.Tris2D.Add((a, d, c));
                cap.Tris2D.Add((a, c, b));
            }
        }

        return true;
    }

    internal static bool TryPropagateMissingRimStationsToCap(
        CylinderMappingFrame frame,
        double rimAxialMm,
        double clipRadius,
        double thetaStart,
        double sMin,
        double sMax,
        in UntrimmedPlanarSourceDomain capDomain,
        in AlignedPlaneMapping capMapping,
        double[] sortedUnionS,
        double mergeTolS,
        CappedCylinderQualifier.CapMeshingData cap)
    {
        if (!AlignedPlaneMapping.TryComputeOrthonormalBasis(capDomain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        double radius = frame.Radius;
        double angMergeTol = mergeTolS / Math.Max(1e-9, radius);
        var boundaryTriByEdge = new Dictionary<(int Lo, int Hi), int>(cap.BoundaryLoop.Count * 2);
        var bSet = new HashSet<(int Lo, int Hi)>(cap.BoundaryLoop.Count);
        int loopCount = cap.BoundaryLoop.Count;
        for (int i = 0; i < loopCount; i++)
        {
            int u = cap.BoundaryLoop[i];
            int v = cap.BoundaryLoop[(i + 1) % loopCount];
            bSet.Add(u < v ? (u, v) : (v, u));
        }

        for (int ti = 0; ti < cap.Tris2D.Count; ti++)
        {
            (int a, int b, int c) = cap.Tris2D[ti];
            void RecordIfBoundary(int u, int v)
            {
                (int Lo, int Hi) k = u < v ? (u, v) : (v, u);
                if (bSet.Contains(k))
                {
                    boundaryTriByEdge[k] = ti;
                }
            }

            RecordIfBoundary(a, b);
            RecordIfBoundary(b, c);
            RecordIfBoundary(c, a);
        }

        static int FindNearestUnionIndex(double[] sorted, double target)
        {
            int lo = 0;
            int hi = sorted.Length - 1;
            while (lo <= hi)
            {
                int mid = lo + ((hi - lo) >> 1);
                if (sorted[mid] < target) lo = mid + 1;
                else hi = mid - 1;
            }

            if (lo <= 0) return 0;
            if (lo >= sorted.Length) return sorted.Length - 1;
            return (target - sorted[lo - 1]) <= (sorted[lo] - target) ? lo - 1 : lo;
        }

        int lastIdx = sortedUnionS.Length - 1;
        var missingLoToHi = new List<int>();
        for (int i = 0; i < loopCount; i++)
        {
            int nextIdx = (i + 1) % loopCount;
            int u = cap.BoundaryLoop[i];
            int v = cap.BoundaryLoop[nextIdx];
            double tu = cap.BoundaryThetas[i];
            double tv = cap.BoundaryThetas[nextIdx];
            double dTheta = CappedCylinderQualifier.WrapSignedMinusPiToPi(tv - tu);
            if (Math.Abs(dTheta) <= angMergeTol || Math.Abs(dTheta) >= Math.PI - 1e-6)
            {
                return false;
            }

            double su = u == cap.SeamVertexIndex
                ? (dTheta >= 0.0 ? sMin : sMax)
                : radius * tu;
            double sv = v == cap.SeamVertexIndex
                ? (dTheta >= 0.0 ? sMax : sMin)
                : su + (radius * dTheta);
            int idxU = u == cap.SeamVertexIndex
                ? (dTheta >= 0.0 ? 0 : lastIdx)
                : FindNearestUnionIndex(sortedUnionS, su);
            int idxV = v == cap.SeamVertexIndex
                ? (dTheta >= 0.0 ? lastIdx : 0)
                : FindNearestUnionIndex(sortedUnionS, sv);
            if (idxU == idxV)
            {
                return false;
            }

            int idxLo = Math.Min(idxU, idxV);
            int idxHi = Math.Max(idxU, idxV);

            int lo = u < v ? u : v;
            int hi = u < v ? v : u;
            bool loHasSmallerS = lo == u ? idxU <= idxV : idxV < idxU;

            missingLoToHi.Clear();
            for (int k = idxLo + 1; k < idxHi; k++)
            {
                double st = sortedUnionS[k];
                Point3d wp = CappedCylinderQualifier.EvaluateCircleWorldPoint(frame, st / radius, rimAxialMm, clipRadius);
                Vector3d d = wp - capDomain.Origin;
                cap.Verts2D.Add((Vector3d.Multiply(d, e1), Vector3d.Multiply(d, e2)));
                cap.SurfaceUvs.Add(capMapping.WorldToSurfaceUv(capDomain, wp));
                int newVi = cap.Verts2D.Count - 1;
                cap.RimSByVertex[newVi] = st;
                missingLoToHi.Add(newVi);
            }

            if (missingLoToHi.Count == 0)
            {
                continue;
            }

            if (!loHasSmallerS)
            {
                missingLoToHi.Reverse();
            }

            if (!SharedCreaseAssembler.TrySplitBoundaryEdgeFan(
                    cap.Tris2D,
                    boundaryTriByEdge,
                    lo,
                    hi,
                    missingLoToHi,
                    out _, out _, out _, out _, out _, out _))
            {
                return false;
            }
        }

        _ = thetaStart;
        return true;
    }

}

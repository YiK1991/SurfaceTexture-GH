using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>2D-to-3D cylindrical vertex lifting, sliver repair and mesh compaction.</summary>
internal static class CylinderSurfaceLifter
{
    internal static CylinderDemandMesh.LiftedPoint LiftVertex2D(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        bool inwardNormal,
        double thetaStart,
        double thetaEnd,
        bool isFullClosed,
        double sMin,
        double sMax,
        double s,
        double z)
    {
        double theta;
        if (s == sMin)
        {
            theta = thetaStart;
        }
        else if (s == sMax)
        {
            theta = isFullClosed ? thetaStart + CylinderDemandMesh.TwoPi : thetaEnd;
        }
        else
        {
            theta = s / frame.Radius;
        }

        double cosTheta;
        double sinTheta;
        if (isFullClosed && (s == sMin || s == sMax))
        {
            if (Math.Abs(thetaStart + Math.PI) <= 1e-12)
            {
                cosTheta = -1.0;
                sinTheta = 0.0;
            }
            else
            {
                cosTheta = Math.Cos(thetaStart);
                sinTheta = Math.Sin(thetaStart);
            }
        }
        else
        {
            cosTheta = Math.Cos(theta);
            sinTheta = Math.Sin(theta);
        }

        double radX = (cosTheta * frame.XcX) + (sinTheta * frame.YcX);
        double radY = (cosTheta * frame.XcY) + (sinTheta * frame.YcY);
        double radZ = (cosTheta * frame.XcZ) + (sinTheta * frame.YcZ);

        double normalSign = inwardNormal ? -1.0 : 1.0;
        double nx = normalSign * radX;
        double ny = normalSign * radY;
        double nz = normalSign * radZ;

        double worldAxial = z + frame.AxialOriginZ;
        double baseX = frame.CenterX + (frame.Radius * radX) + (worldAxial * frame.AxisX);
        double baseY = frame.CenterY + (frame.Radius * radY) + (worldAxial * frame.AxisY);
        double baseZ = frame.CenterZ + (frame.Radius * radZ) + (worldAxial * frame.AxisZ);

        if (!frame.TryProjectThetaAxial(theta, z, out CylinderUnrolledCoordinates coords) ||
            !CylinderMappingFrame.TryEvaluateSample(processedField, coords.U, coords.V, neutral, height, out double displacement))
        {
            throw new InvalidOperationException("Failed to evaluate cylindrical displacement at lifted mesh vertex.");
        }

        double px = baseX + (displacement * nx);
        double py = baseY + (displacement * ny);
        double pz = baseZ + (displacement * nz);

        return new CylinderDemandMesh.LiftedPoint(px, py, pz, baseX, baseY, baseZ, nx, ny, nz, displacement, coords);
    }

    internal static void FixCurvedNormalInvertedSlivers(
        CylinderDemandMesh.LiftedPoint[] lifted,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        double[] cuts,
        double axialStart,
        double axialEnd,
        double snapEpsS,
        double maxAllowedDeltaTheta,
        bool inwardNormal)
    {
        int sliceCount = cuts.Length - 1;
        double sMin = cuts[0];
        double sMax = cuts[sliceCount];
        double sSpan = sMax - sMin;
        double normalSign = inwardNormal ? -1.0 : 1.0;

        double DotNormal3D(int ia, int ib, int ic, bool baseSurface)
        {
            CylinderDemandMesh.LiftedPoint a = lifted[ia];
            CylinderDemandMesh.LiftedPoint b = lifted[ib];
            CylinderDemandMesh.LiftedPoint c = lifted[ic];
            double e1x = baseSurface ? b.BaseX - a.BaseX : b.Px - a.Px;
            double e1y = baseSurface ? b.BaseY - a.BaseY : b.Py - a.Py;
            double e1z = baseSurface ? b.BaseZ - a.BaseZ : b.Pz - a.Pz;
            double e2x = baseSurface ? c.BaseX - a.BaseX : c.Px - a.Px;
            double e2y = baseSurface ? c.BaseY - a.BaseY : c.Py - a.Py;
            double e2z = baseSurface ? c.BaseZ - a.BaseZ : c.Pz - a.Pz;
            double fx = (e1y * e2z) - (e1z * e2y);
            double fy = (e1z * e2x) - (e1x * e2z);
            double fz = (e1x * e2y) - (e1y * e2x);
            double ax = a.Nx + b.Nx + c.Nx;
            double ay = a.Ny + b.Ny + c.Ny;
            double az = a.Nz + b.Nz + c.Nz;
            return normalSign * ((fx * ax) + (fy * ay) + (fz * az));
        }

        bool IsValidOrientation3D(int ia, int ib, int ic)
            => DotNormal3D(ia, ib, ic, baseSurface: false) > 0.0 &&
               DotNormal3D(ia, ib, ic, baseSurface: true) > 0.0;

        bool IsEdgeFlipSafe(int u, int v)
        {
            (double su, double zu) = coords2D[u];
            (double sv, double zv) = coords2D[v];
            if ((su == sMin && sv == sMin) || (su == sMax && sv == sMax) ||
                (zu == axialStart && zv == axialStart) || (zu == axialEnd && zv == axialEnd))
            {
                return false;
            }

            return CylinderRimStationInjector.FindMatchingCutEdge(su, sv, cuts, sMin, sSpan, sliceCount, snapEpsS) < 0;
        }

        double EdgeLenSq2D(int u, int v)
        {
            double ds = coords2D[v].S - coords2D[u].S;
            double dz = coords2D[v].Z - coords2D[u].Z;
            return (ds * ds) + (dz * dz);
        }

        bool WithinDeltaTheta(int ia, int ib, int ic)
        {
            double ta = lifted[ia].Coordinates.Theta;
            double tb = lifted[ib].Coordinates.Theta;
            double tc = lifted[ic].Coordinates.Theta;
            double dt = Math.Max(Math.Abs(ta - tb), Math.Max(Math.Abs(tb - tc), Math.Abs(tc - ta)));
            return dt <= maxAllowedDeltaTheta + 1e-12;
        }

        var edgeToTri = new Dictionary<(int A, int B), int>(tris2D.Count * 3);
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int a, int b, int c) = tris2D[t];
            edgeToTri[(a, b)] = t;
            edgeToTri[(b, c)] = t;
            edgeToTri[(c, a)] = t;
        }

        for (int pass = 0; pass < 4; pass++)
        {
            bool anyFlipped = false;
            for (int t1 = 0; t1 < tris2D.Count; t1++)
            {
                (int a, int b, int c) = tris2D[t1];
                if (IsValidOrientation3D(a, b, c))
                {
                    continue;
                }

                // Try edges of inverted sliver longest-first (typically the obtuse diagonal).
                var candidates = new (int U, int V, int Opp1, double LenSq)[]
                {
                    (a, b, c, EdgeLenSq2D(a, b)),
                    (b, c, a, EdgeLenSq2D(b, c)),
                    (c, a, b, EdgeLenSq2D(c, a)),
                };
                Array.Sort(candidates, static (x, y) => y.LenSq.CompareTo(x.LenSq));

                for (int ci = 0; ci < 3; ci++)
                {
                    (int u, int v, int opp1, _) = candidates[ci];
                    if (!IsEdgeFlipSafe(u, v) || !edgeToTri.TryGetValue((v, u), out int t2) || t2 == t1)
                    {
                        continue;
                    }

                    (int ta, int tb, int tc) = tris2D[t2];
                    int opp2 = ta != u && ta != v ? ta : (tb != u && tb != v ? tb : tc);
                    if (opp1 == opp2)
                    {
                        continue;
                    }

                    // CCW quad (u, opp2, v, opp1) -> diagonals (opp1, u, opp2) and (opp1, opp2, v).
                    if (CylinderDemandMesh.Cross2D(coords2D[opp1], coords2D[u], coords2D[opp2]) <= 0.0 ||
                        CylinderDemandMesh.Cross2D(coords2D[opp1], coords2D[opp2], coords2D[v]) <= 0.0 ||
                        !WithinDeltaTheta(opp1, u, opp2) ||
                        !WithinDeltaTheta(opp1, opp2, v) ||
                        !IsValidOrientation3D(opp1, u, opp2) ||
                        !IsValidOrientation3D(opp1, opp2, v))
                    {
                        continue;
                    }

                    edgeToTri.Remove((a, b));
                    edgeToTri.Remove((b, c));
                    edgeToTri.Remove((c, a));
                    edgeToTri.Remove((ta, tb));
                    edgeToTri.Remove((tb, tc));
                    edgeToTri.Remove((tc, ta));

                    tris2D[t1] = (opp1, u, opp2);
                    tris2D[t2] = (opp1, opp2, v);

                    edgeToTri[(opp1, u)] = t1;
                    edgeToTri[(u, opp2)] = t1;
                    edgeToTri[(opp2, opp1)] = t1;
                    edgeToTri[(opp1, opp2)] = t2;
                    edgeToTri[(opp2, v)] = t2;
                    edgeToTri[(v, opp1)] = t2;

                    anyFlipped = true;
                    break;
                }
            }

            if (!anyFlipped)
            {
                break;
            }
        }
    }

    internal static void Compact2DMesh(
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D)
    {
        var used = new bool[coords2D.Count];
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            used[ia] = true;
            used[ib] = true;
            used[ic] = true;
        }

        var map = new int[coords2D.Count];
        var compact = new List<(double S, double Z)>(coords2D.Count);
        for (int i = 0; i < coords2D.Count; i++)
        {
            if (used[i])
            {
                map[i] = compact.Count;
                compact.Add(coords2D[i]);
            }
            else
            {
                map[i] = -1;
            }
        }

        if (compact.Count == coords2D.Count)
        {
            return;
        }

        coords2D.Clear();
        coords2D.AddRange(compact);
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            tris2D[t] = (map[ia], map[ib], map[ic]);
        }
    }
}

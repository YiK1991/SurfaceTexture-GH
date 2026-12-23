using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Rim seeding, closed-seam pairing, nearest-station lookup and ear-miter geometry helpers for capped cylinders.</summary>
internal static class CappedCylinderSeamAndRimHelpers
{
    internal static bool TryBuildRimSeedStationsWithinBudget(
        IReadOnlyList<double> lateralS,
        List<(double S, int BrepVertexIndex)> corners,
        double sMin,
        double sMax,
        double mergeTolS,
        double radius,
        double allowanceMm,
        double minTexPitchMm,
        int perRimStationBudget,
        int totalMeshTriangleBudget,
        int alreadyCommittedTriangles,
        out List<double> expandedStationsS,
        out string? failureDetail)
    {
        var cornerS = new double[corners.Count];
        for (int i = 0; i < corners.Count; i++)
        {
            cornerS[i] = corners[i].S;
        }

        var budget = new RimStationBudgetSpec(
            AbsoluteSafetyStationCeiling: CylinderRimArcBuilder.MaxConstructibleRimStations,
            PerRimAllocationBudget: perRimStationBudget,
            FinalMeshTotalTriangleBudget: totalMeshTriangleBudget,
            AlreadyCommittedMeshTriangles: Math.Max(0, alreadyCommittedTriangles),
            MinTrianglesPerRimStation: 2);
        return CylinderRimArcBuilder.TryExpandMergedRimStationsWithinBudget(
            lateralS,
            cornerS,
            sMin,
            sMax,
            mergeTolS,
            radius,
            allowanceMm,
            minTexPitchMm,
            in budget,
            out expandedStationsS,
            out _,
            out failureDetail);
    }


    internal static bool TryPairClosedSeamStations(
        IReadOnlyList<(double S, double Z)> latCoords,
        int latVCount,
        Point3d[] latBase,
        Vector3d[] latNormals,
        double[] latDisps,
        CanonicalSiteKey[] latSites,
        IReadOnlyList<double> seamInteriorZs,
        double sMin,
        double sMax,
        double zMin,
        double zMax,
        double zTol,
        double rimMergeTolS,
        double radius,
        bool forceWeldAll,
        out int[] leftByStationOut,
        out int[] rightByStationOut,
        out bool[] isSplitOut,
        out double seamJumpMmOut,
        out string? failureDetail)
    {
        leftByStationOut = Array.Empty<int>();
        rightByStationOut = Array.Empty<int>();
        isSplitOut = Array.Empty<bool>();
        seamJumpMmOut = 0.0;
        failureDetail = null;
        int stationTotal = seamInteriorZs.Count + 2;
        var leftByStation = new int[stationTotal];
        var rightByStation = new int[stationTotal];
        Array.Fill(leftByStation, -1);
        Array.Fill(rightByStation, -1);

        for (int vi = 0; vi < latVCount; vi++)
        {
            (double stationS, double stationZ) = (latCoords[vi].S, latCoords[vi].Z);
            bool atSMaxHere = Math.Abs(stationS - sMax) <= rimMergeTolS;
            bool atSMinHere = Math.Abs(stationS - sMin) <= rimMergeTolS;
            if (!atSMaxHere && !atSMinHere)
            {
                continue;
            }

            int station;
            if (stationZ <= zMin + zTol)
            {
                station = 0;
            }
            else if (stationZ >= zMax - zTol)
            {
                station = stationTotal - 1;
            }
            else
            {
                station = 1 + FindNearestStationIndexStatic(seamInteriorZs, stationZ);
            }

            int[] target = atSMaxHere ? rightByStation : leftByStation;
            if (target[station] != -1)
            {
                failureDetail = $"Closed seam station {station} received more than one {(atSMaxHere ? "right" : "left")} vertex.";
                return false;
            }

            target[station] = vi;
        }

        var isSplit = new bool[stationTotal];
        double seamWeldEps = Math.Max(1e-9, radius * 1e-12);
        double seamJumpMm = 0.0;
        for (int k = 0; k < stationTotal; k++)
        {
            int l = leftByStation[k];
            int r = rightByStation[k];
            if (l < 0 || r < 0)
            {
                failureDetail = $"Closed seam station {k} is missing its {(l < 0 ? "left" : "right")} vertex.";
                return false;
            }

            double lpx = latBase[l].X + (latNormals[l].X * latDisps[l]);
            double lpy = latBase[l].Y + (latNormals[l].Y * latDisps[l]);
            double lpz = latBase[l].Z + (latNormals[l].Z * latDisps[l]);
            double rpx = latBase[r].X + (latNormals[r].X * latDisps[r]);
            double rpy = latBase[r].Y + (latNormals[r].Y * latDisps[r]);
            double rpz = latBase[r].Z + (latNormals[r].Z * latDisps[r]);
            bool coincidesFloat32 =
                (float)lpx == (float)rpx && (float)lpy == (float)rpy && (float)lpz == (float)rpz;
            double dx = lpx - rpx;
            double dy = lpy - rpy;
            double dz = lpz - rpz;
            bool weld = forceWeldAll || coincidesFloat32 || (Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz)) <= seamWeldEps);
            if (weld)
            {
                latSites[r] = latSites[l];
            }
            else
            {
                isSplit[k] = true;
                seamJumpMm = Math.Max(seamJumpMm, Math.Abs(latDisps[l] - latDisps[r]));
            }
        }

        leftByStationOut = leftByStation;
        rightByStationOut = rightByStation;
        isSplitOut = isSplit;
        seamJumpMmOut = seamJumpMm;
        return true;
    }

    internal static int FindNearestStationIndexStatic(IReadOnlyList<double> stations, double z)
    {
        int best = 0;
        double bestDelta = double.PositiveInfinity;
        for (int i = 0; i < stations.Count; i++)
        {
            double delta = Math.Abs(stations[i] - z);
            if (delta < bestDelta)
            {
                bestDelta = delta;
                best = i;
            }
        }

        return best;
    }


    /// <summary>Finds the cap rim vertex whose own S is nearest the requested station S.</summary>
    internal static int FindRimVertexNearest(IReadOnlyDictionary<int, double> rimSByVertex, double targetS)
    {
        int best = -1;
        double bestDelta = double.PositiveInfinity;
        foreach (KeyValuePair<int, double> entry in rimSByVertex)
        {
            double delta = Math.Abs(entry.Value - targetS);
            if (delta < bestDelta)
            {
                bestDelta = delta;
                best = entry.Key;
            }
        }

        return best;
    }


    /// <summary>
    /// Recovers the mitered world positions of a cap ear's inner edge endpoints so Manual refinement can bisect
    /// that edge on the miter plane instead of the un-mitered base circle.
    /// </summary>
    internal static Dictionary<int, Point3d>? EarMiterPoints(
        SharedCreasePatchInput[] patches,
        Mesh assembledMesh,
        int[] facePatchIds,
        (int A, int B, int C)[] faceLocalTris,
        int capPid,
        UntrimmedPlanarSourceDomain capDomain,
        AlignedPlaneMapping capMapping,
        int baseCapTriCount)
    {
        if (patches.Length <= capPid || patches[capPid].Triangles.Length <= baseCapTriCount)
        {
            return null;
        }

        // The assembled vertex already carries the cap displacement, so it is projected back onto the cap base
        // plane before being stored; adding the displacement again would double it.
        Point3d OnBasePlane(Point3d p)
        {
            double along = Vector3d.Multiply(p - capDomain.Origin, capDomain.UnitNormal);
            return p - (capDomain.UnitNormal * along);
        }

        (int ea, int eb, _) = patches[capPid].Triangles[^1];

        for (int fi = 0; fi < faceLocalTris.Length && fi < assembledMesh.Faces.Count; fi++)
        {
            if (facePatchIds[fi] != capPid)
            {
                continue;
            }

            (int la, int lb, int lc) = faceLocalTris[fi];
            MeshFace face = assembledMesh.Faces[fi];
            var found = new Dictionary<int, Point3d>();
            if (la == ea || lb == ea || lc == ea)
            {
                found[ea] = OnBasePlane(assembledMesh.Vertices[la == ea ? face.A : (lb == ea ? face.B : face.C)]);
            }

            if (la == eb || lb == eb || lc == eb)
            {
                found[eb] = OnBasePlane(assembledMesh.Vertices[la == eb ? face.A : (lb == eb ? face.B : face.C)]);
            }

            if (found.Count == 2)
            {
                return found;
            }
        }

        return null;
    }

    internal static double[] EvaluateCapDisplacementsStreaming(
        Point3d[] points,
        Vector3d normal,
        in SpatialProjectionPlacement placement,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height)
    {
        var disps = new double[points.Length];
        var state = (Points: points, Disps: disps, Normal: normal);
        SpatialDisplacementBatchEvaluator.EvaluateStreaming(
            points.Length, placement, field, neutral, height, state,
            static (s, offset, dst) =>
            {
                for (int i = 0; i < dst.Length; i++)
                {
                    Point3d p = s.Points[offset + i];
                    dst[i] = new SpatialGroupSampleInput(p.X, p.Y, p.Z, s.Normal.X, s.Normal.Y, s.Normal.Z);
                }
            },
            static (s, offset, deltas, statuses) =>
            {
                for (int i = 0; i < statuses.Length; i++)
                    s.Disps[offset + i] = statuses[i] == SpatialBatchSampleStatus.Ok ? deltas[i] : double.NaN;
            },
            SpatialDisplacementBatchOptions.Default, CpuSpatialDisplacementBatchBackend.Instance);
        return disps;
    }
}

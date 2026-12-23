using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class CappedCylinderEdgeMidpointEvaluator : ISharedCreaseEdgeMidpointEvaluator
{
    private readonly CylinderMappingFrame _frame;
    private readonly CappedCylinderQualifier.CappedCylinderQualification _qual;
    private readonly CylinderUnwrappedMeshResult _unwrapped;
    private readonly List<(double S, double Z)> _latCoords;
    private readonly List<double> _latDisps;
    private readonly Dictionary<int, Point3d>? _bottomEarMiterPts;
    private readonly Dictionary<int, Point3d>? _topEarMiterPts;
    private readonly List<CylinderUnrolledCoordinates> _latVertCoords;
    private readonly List<Point2d> _bottomUvs;
    private readonly List<Point2d> _topUvs;
    private readonly AutoSpatialMappingDefinition _spatial;
    private readonly SpatialProjectionField _field;
    private readonly TextureNeutral _neutral;
    private readonly double _height;

    internal CappedCylinderEdgeMidpointEvaluator(
        CylinderMappingFrame frame,
        in CappedCylinderQualifier.CappedCylinderQualification qual,
        CylinderUnwrappedMeshResult unwrapped,
        List<(double S, double Z)> latCoords,
        List<double> latDisps,
        List<CylinderUnrolledCoordinates> latVertCoords,
        List<Point2d> bottomUvs,
        List<Point2d> topUvs,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        Dictionary<int, Point3d>? bottomEarMiterPts = null, Dictionary<int, Point3d>? topEarMiterPts = null)
    {
        _frame = frame;
        _qual = qual;
        _unwrapped = unwrapped;
        _latCoords = latCoords;
        _latDisps = latDisps;
        _latVertCoords = latVertCoords;
        _bottomUvs = bottomUvs;
        _topUvs = topUvs;
        _spatial = spatial;
        _field = field;
        _neutral = neutral;
        _height = height;
        _bottomEarMiterPts = bottomEarMiterPts;
        _topEarMiterPts = topEarMiterPts;
    }

    public bool TryCreateInteriorEdgeMidpoint(
        int patchId,
        int localU,
        int localV,
        out int localMid,
        out Point3d displacedMid,
        out string? failureDetail)
    {
        localMid = -1;
        displacedMid = Point3d.Unset;
        failureDetail = null;
        if (patchId == 0)
        {
            if ((uint)localU >= (uint)_latCoords.Count || (uint)localV >= (uint)_latCoords.Count)
            {
                failureDetail = $"Out-of-range lateral local vertex index ({localU}, {localV}).";
                return false;
            }

            double zMid = 0.5 * (_latCoords[localU].Z + _latCoords[localV].Z);
            if (!TryAppendSeamAwareMidVertex(
                    localU, localV, zMid,
                    out localMid, out CylinderDemandVertex dv, out failureDetail))
            {
                return false;
            }

            displacedMid = new Point3d(dv.Px, dv.Py, dv.Pz);
            return true;
        }
        if (patchId != 1 && patchId != 2)
        {
            failureDetail = $"Unexpected capped cylinder patch id {patchId} in Manual edge refinement.";
            return false;
        }

        List<Point2d> capUvs = patchId == 1 ? _bottomUvs : _topUvs;
        if ((uint)localU >= (uint)capUvs.Count || (uint)localV >= (uint)capUvs.Count)
        {
            failureDetail = $"Out-of-range cap {patchId} local vertex index ({localU}, {localV}).";
            return false;
        }

        UntrimmedPlanarSourceDomain capDom = patchId == 1 ? _qual.BottomCapDomain : _qual.TopCapDomain;
        AlignedPlaneMapping capMap = patchId == 1 ? _qual.BottomCapMapping : _qual.TopCapMapping;
        Dictionary<int, Point3d>? earMiterPts = patchId == 1 ? _bottomEarMiterPts : _topEarMiterPts;
        Point2d uvMid = new(0.5 * (capUvs[localU].X + capUvs[localV].X), 0.5 * (capUvs[localU].Y + capUvs[localV].Y));
        Point3d miterU = default, miterV = default;
        bool usedEarMiter = earMiterPts is not null &&
                            earMiterPts.TryGetValue(localU, out miterU) &&
                            earMiterPts.TryGetValue(localV, out miterV);
        Point3d p0 = usedEarMiter ? 0.5 * (miterU + miterV) : AlignedPlaneMapping.SurfaceUvToWorld(capDom, uvMid);
        if (usedEarMiter) { uvMid = capMap.WorldToSurfaceUv(capDom, p0); }
        if (!TryEvaluateCapDisplacement(p0, capDom.UnitNormal, out double disp, out failureDetail))
        {
            return false;
        }

        capUvs.Add(uvMid);
        localMid = capUvs.Count - 1;
        if (usedEarMiter) { earMiterPts![localMid] = p0; }

        displacedMid = p0 + (capDom.UnitNormal * disp);
        return true;
    }

    public bool TryCreateSharedEdgeMidpoint(
        int patchId0,
        int localU0,
        int localV0,
        int patchId1,
        int localU1,
        int localV1,
        out int localMid0,
        out int localMid1,
        out PatchSideConstraint side0,
        out PatchSideConstraint side1,
        out string? failureDetail)
    {
        localMid0 = -1;
        localMid1 = -1;
        side0 = default;
        side1 = default;
        failureDetail = null;

        if (patchId0 == 0 && patchId1 == 0)
        {
            if ((uint)localU0 >= (uint)_latCoords.Count || (uint)localV0 >= (uint)_latCoords.Count ||
                (uint)localU1 >= (uint)_latCoords.Count || (uint)localV1 >= (uint)_latCoords.Count)
            {
                failureDetail = "Out-of-range lateral seam local vertex indices during Manual refinement.";
                return false;
            }

            double z0 = 0.5 * (_latCoords[localU0].Z + _latCoords[localV0].Z);
            double z1 = 0.5 * (_latCoords[localU1].Z + _latCoords[localV1].Z);

            if (!TryAppendSeamAwareMidVertex(
                    localU0, localV0, z0,
                    out localMid0, out CylinderDemandVertex dv0, out failureDetail) ||
                !TryAppendSeamAwareMidVertex(
                    localU1, localV1, z1,
                    out localMid1, out CylinderDemandVertex dv1, out failureDetail))
            {
                return false;
            }

            // A welded axial edge on the same normal must present one constraint value; averaging keeps
            // SharedCreaseAssembler from reporting a same-normal conflict.
            double sharedDisp = Math.Abs(dv0.Displacement - dv1.Displacement) > 1e-9
                ? 0.5 * (dv0.Displacement + dv1.Displacement)
                : dv0.Displacement;
            dv0 = dv0 with { Displacement = sharedDisp };
            dv1 = dv1 with { Displacement = sharedDisp };

            side0 = new PatchSideConstraint(
                0,
                new Point3d(dv0.BaseX, dv0.BaseY, dv0.BaseZ),
                new Vector3d(dv0.Nx, dv0.Ny, dv0.Nz),
                dv0.Displacement);
            side1 = new PatchSideConstraint(
                0,
                new Point3d(dv1.BaseX, dv1.BaseY, dv1.BaseZ),
                new Vector3d(dv1.Nx, dv1.Ny, dv1.Nz),
                dv1.Displacement);
            return true;
        }

        if ((patchId0 == 0 && (patchId1 == 1 || patchId1 == 2)) ||
            (patchId1 == 0 && (patchId0 == 1 || patchId0 == 2)))
        {
            bool side0IsLat = patchId0 == 0;
            int latU = side0IsLat ? localU0 : localU1;
            int latV = side0IsLat ? localV0 : localV1;
            int capPid = side0IsLat ? patchId1 : patchId0;
            if ((uint)latU >= (uint)_latCoords.Count || (uint)latV >= (uint)_latCoords.Count)
            {
                failureDetail = $"Out-of-range lateral rim vertex index ({latU}, {latV}).";
                return false;
            }

            double zRim = capPid == 1
                ? Math.Min(_qual.CylinderDomain.AxialMinMm, _qual.CylinderDomain.AxialMaxMm)
                : Math.Max(_qual.CylinderDomain.AxialMinMm, _qual.CylinderDomain.AxialMaxMm);
            if (!TryAppendSeamAwareMidVertex(
                    latU, latV, zRim, out int latMid, out CylinderDemandVertex dvLat, out failureDetail))
            {
                return false;
            }

            Point3d qMid = new(dvLat.BaseX, dvLat.BaseY, dvLat.BaseZ);

            UntrimmedPlanarSourceDomain capDom = capPid == 1 ? _qual.BottomCapDomain : _qual.TopCapDomain;
            AlignedPlaneMapping capMap = capPid == 1 ? _qual.BottomCapMapping : _qual.TopCapMapping;
            List<Point2d> capUvs = capPid == 1 ? _bottomUvs : _topUvs;
            Point2d uvMid = capMap.WorldToSurfaceUv(capDom, qMid);
            if (!TryEvaluateCapDisplacement(qMid, capDom.UnitNormal, out double capDisp, out failureDetail))
            {
                return false;
            }

            capUvs.Add(uvMid);
            int capMid = capUvs.Count - 1;

            var latConstraint = new PatchSideConstraint(
                0,
                new Point3d(dvLat.BaseX, dvLat.BaseY, dvLat.BaseZ),
                new Vector3d(dvLat.Nx, dvLat.Ny, dvLat.Nz),
                dvLat.Displacement);
            var capConstraint = new PatchSideConstraint(capPid, qMid, capDom.UnitNormal, capDisp);

            if (side0IsLat)
            {
                localMid0 = latMid;
                localMid1 = capMid;
                side0 = latConstraint;
                side1 = capConstraint;
            }
            else
            {
                localMid0 = capMid;
                localMid1 = latMid;
                side0 = capConstraint;
                side1 = latConstraint;
            }

            return true;
        }

        failureDetail = $"Unsupported patch pair ({patchId0}, {patchId1}) on capped cylinder shared edge.";
        return false;
    }

    private bool TryAppendLiftedLateral(
        double s,
        double z,
        out int localIdx,
        out CylinderDemandVertex vertex,
        out string? failureDetail)
    {
        localIdx = -1;
        failureDetail = null;
        if (!CylinderDemandMesh.TryLiftUnwrappedVertex(
                _frame,
                _field.ProcessedTexture,
                _neutral,
                _height,
                _unwrapped.InwardNormal,
                _unwrapped.ResolvedThetaStart,
                _unwrapped.ResolvedThetaEnd,
                _unwrapped.IsFullClosed,
                _unwrapped.SMin,
                _unwrapped.SMax,
                s,
                z,
                out vertex))
        {
            failureDetail = $"Failed to lift lateral midpoint vertex at (s={s:R}, z={z:R}).";
            return false;
        }

        _latCoords.Add((s, z));
        _latDisps.Add(vertex.Displacement);
        _latVertCoords.Add(vertex.Coordinates);
        localIdx = _latVertCoords.Count - 1;
        return true;
    }

    /// <summary>True when the edge crosses the seam or was itself born on it (NaN S marks such a vertex).</summary>
    private bool IsStepWallEdge(int localU, int localV)
    {
        double su = _latCoords[localU].S, sv = _latCoords[localV].S, span = _unwrapped.SMax - _unwrapped.SMin;
        return double.IsNaN(su) || double.IsNaN(sv) || (span > 0.0 && Math.Abs(su - sv) > 0.5 * span);
    }

    private bool TryAppendSeamAwareMidVertex(
        int localU,
        int localV,
        double zMid,
        out int localIdx,
        out CylinderDemandVertex vertex,
        out string? failureDetail)
    {
        if (!IsStepWallEdge(localU, localV))
        {
            return TryAppendLiftedLateral(
                0.5 * (_latCoords[localU].S + _latCoords[localV].S), zMid, out localIdx, out vertex, out failureDetail);
        }

        if (!CylinderDemandMesh.TryLiftUnwrappedVertex(
                _frame, _field.ProcessedTexture, _neutral, _height, _unwrapped.InwardNormal,
                _unwrapped.ResolvedThetaStart, _unwrapped.ResolvedThetaEnd, _unwrapped.IsFullClosed,
                _unwrapped.SMin, _unwrapped.SMax, _unwrapped.SMin, zMid, out CylinderDemandVertex atSeam))
        {
            localIdx = -1;
            vertex = default;
            failureDetail = $"Failed to lift step-wall midpoint at z={zMid:R}.";
            return false;
        }

        // Both sides share the seam base point, so the radial midpoint is the averaged displacement along
        // the seam normal. The NaN S marks the vertex as born on the wall, so recursive bisection of this
        // edge stays on the seam instead of collapsing back onto one side.
        double dispMid = 0.5 * (_latDisps[localU] + _latDisps[localV]);
        vertex = atSeam with
        {
            Displacement = dispMid,
            Px = atSeam.BaseX + (atSeam.Nx * dispMid),
            Py = atSeam.BaseY + (atSeam.Ny * dispMid),
            Pz = atSeam.BaseZ + (atSeam.Nz * dispMid),
        };

        _latCoords.Add((double.NaN, zMid));
        _latDisps.Add(dispMid);
        _latVertCoords.Add(atSeam.Coordinates);
        localIdx = _latVertCoords.Count - 1;
        failureDetail = null;
        return true;
    }

    private bool TryEvaluateCapDisplacement(
        Point3d basePt,
        Vector3d unitNormal,
        out double displacement,
        out string? failureDetail)
    {
        displacement = 0.0;
        failureDetail = null;
        if (_height == 0.0)
        {
            return true;
        }

        if (!_spatial.TryProject(
                basePt.X, basePt.Y, basePt.Z,
                unitNormal.X, unitNormal.Y, unitNormal.Z,
                out SpatialProjectionCoordinates coords) ||
            !_field.TryDisplacement(coords, _neutral, _height, out displacement) ||
            !double.IsFinite(displacement))
        {
            failureDetail = "Triplanar cap midpoint displacement evaluation failed during Manual edge refinement.";
            return false;
        }

        return true;
    }
}


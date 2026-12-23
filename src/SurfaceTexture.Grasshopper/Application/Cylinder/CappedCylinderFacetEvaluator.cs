using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class CappedCylinderFacetEvaluator : IFacetErrorDomainEvaluator
{
    private readonly CappedCylinderQualifier.CappedCylinderQualification _qual;
    private readonly CylinderUnwrappedMeshResult _unwrapped;
    private readonly CylinderUnrolledCoordinates[] _latVertCoords;
    private readonly Point2d[] _bottomUvs;
    private readonly Point2d[] _topUvs;
    private readonly int[] _facePatchIds;
    private readonly (int A, int B, int C)[] _faceLocalTris;
    private readonly bool[] _faceIsCrease;
    private readonly AutoSpatialMappingDefinition _spatial;
    private readonly TextureField _decodedField;
    private readonly SpatialProjectionField _processedField;
    private readonly TextureNeutral _neutral;
    private readonly double _height;

    private int _preparedFaceIndex = -1;
    private bool _preparedValid;
    private int _preparedPatchId;
    private double _preparedThetaA;
    private double _preparedThetaB;
    private double _preparedThetaC;
    private double _preparedAxialA;
    private double _preparedAxialB;
    private double _preparedAxialC;
    private UntrimmedPlanarSourceDomain _preparedCapDomain;
    private AlignedPlaneMapping _preparedCapMap;
    private Point2d _preparedCapUv0;
    private Point2d _preparedCapUv1;
    private Point2d _preparedCapUv2;

    internal CappedCylinderFacetEvaluator(
        CappedCylinderQualifier.CappedCylinderQualification qual,
        CylinderUnwrappedMeshResult unwrapped,
        CylinderUnrolledCoordinates[] latVertCoords,
        Point2d[] bottomUvs,
        Point2d[] topUvs,
        int[] facePatchIds,
        (int A, int B, int C)[] faceLocalTris,
        bool[] faceIsCrease,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height)
    {
        _qual = qual;
        _unwrapped = unwrapped;
        _latVertCoords = latVertCoords;
        _bottomUvs = bottomUvs;
        _topUvs = topUvs;
        _facePatchIds = facePatchIds;
        _faceLocalTris = faceLocalTris;
        _faceIsCrease = faceIsCrease;
        _spatial = spatial;
        _decodedField = decodedField;
        _processedField = processedField;
        _neutral = neutral;
        _height = height;
    }

    public bool TryPrepareFacet(int finalFaceIndex, out PreparedFacetDomain facet)
    {
        facet = default;
        _preparedFaceIndex = finalFaceIndex;
        _preparedValid = false;

        if ((uint)finalFaceIndex >= (uint)_facePatchIds.Length)
        {
            return false;
        }

        _preparedPatchId = _facePatchIds[finalFaceIndex];
        (int la, int lb, int lc) = _faceLocalTris[finalFaceIndex];
        bool isCrease = _faceIsCrease[finalFaceIndex];

        if (_preparedPatchId == 0)
        {
            CylinderUnrolledCoordinates ca = _latVertCoords[la];
            CylinderUnrolledCoordinates cb = _latVertCoords[lb];
            CylinderUnrolledCoordinates cc = _latVertCoords[lc];
            _preparedThetaA = ca.Theta;
            _preparedThetaB = CylinderMappingFrame.UnwrapThetaNear(cb.Theta, _preparedThetaA);
            _preparedThetaC = CylinderMappingFrame.UnwrapThetaNear(cc.Theta, _preparedThetaA);
            _preparedAxialA = ca.AxialMm;
            _preparedAxialB = cb.AxialMm;
            _preparedAxialC = cc.AxialMm;
            _preparedValid = true;

            CylinderMappingFrame frame = _unwrapped.Frame;
            double texelsU = 0.0;
            double texelsV = 0.0;
            bool hasSpan = false;
            if (_decodedField.Width > 0 && _decodedField.Height > 0 &&
                frame.TryProjectThetaAxial(_preparedThetaA, _preparedAxialA, out CylinderUnrolledCoordinates uwA) &&
                frame.TryProjectThetaAxial(_preparedThetaB, _preparedAxialB, out CylinderUnrolledCoordinates uwB) &&
                frame.TryProjectThetaAxial(_preparedThetaC, _preparedAxialC, out CylinderUnrolledCoordinates uwC))
            {
                texelsU = (Math.Max(uwA.U, Math.Max(uwB.U, uwC.U)) - Math.Min(uwA.U, Math.Min(uwB.U, uwC.U))) * _decodedField.Width;
                texelsV = (Math.Max(uwA.V, Math.Max(uwB.V, uwC.V)) - Math.Min(uwA.V, Math.Min(uwB.V, uwC.V))) * _decodedField.Height;
                hasSpan = double.IsFinite(texelsU) && double.IsFinite(texelsV);
            }

            facet = new PreparedFacetDomain(texelsU, texelsV, hasSpan, isCrease);
            return true;
        }

        _preparedCapDomain = _preparedPatchId == 1 ? _qual.BottomCapDomain : _qual.TopCapDomain;
        _preparedCapMap = _preparedPatchId == 1 ? _qual.BottomCapMapping : _qual.TopCapMapping;
        Point2d[] uvs = _preparedPatchId == 1 ? _bottomUvs : _topUvs;
        _preparedCapUv0 = uvs[la];
        _preparedCapUv1 = uvs[lb];
        _preparedCapUv2 = uvs[lc];
        _preparedValid = true;

        double capTexelsU = 0.0;
        double capTexelsV = 0.0;
        bool hasCapSpan = _decodedField.Width > 0 && _decodedField.Height > 0;
        if (hasCapSpan)
        {
            Point3d pA = AlignedPlaneMapping.SurfaceUvToWorld(_preparedCapDomain, _preparedCapUv0);
            Point3d pB = AlignedPlaneMapping.SurfaceUvToWorld(_preparedCapDomain, _preparedCapUv1);
            Point3d pC = AlignedPlaneMapping.SurfaceUvToWorld(_preparedCapDomain, _preparedCapUv2);
            (double a0, double b0c) = _preparedCapMap.WorldToProjectionPlane(_spatial.Placement, pA);
            (double a1, double b1c) = _preparedCapMap.WorldToProjectionPlane(_spatial.Placement, pB);
            (double a2, double b2c) = _preparedCapMap.WorldToProjectionPlane(_spatial.Placement, pC);
            capTexelsU = ((Math.Max(a0, Math.Max(a1, a2)) - Math.Min(a0, Math.Min(a1, a2))) / _spatial.PeriodU) * _decodedField.Width;
            capTexelsV = ((Math.Max(b0c, Math.Max(b1c, b2c)) - Math.Min(b0c, Math.Min(b1c, b2c))) / _spatial.PeriodV) * _decodedField.Height;
            hasCapSpan = double.IsFinite(capTexelsU) && double.IsFinite(capTexelsV);
        }

        facet = new PreparedFacetDomain(capTexelsU, capTexelsV, hasCapSpan, isCrease);
        return true;
    }

    public bool TryEvaluateSample(
        int finalFaceIndex,
        double b0, double b1, double b2,
        out Point3d sourceP0,
        out Vector3d sourceN0,
        out double expectedDisplacementD,
        out FacetSampleDiagnostics diagnostics)
    {
        sourceP0 = Point3d.Unset;
        sourceN0 = Vector3d.Zero;
        expectedDisplacementD = 0.0;
        diagnostics = default;

        if (finalFaceIndex != _preparedFaceIndex && !TryPrepareFacet(finalFaceIndex, out _))
        {
            return false;
        }

        if (!_preparedValid)
        {
            return false;
        }

        if (_preparedPatchId == 0)
        {
            double theta = (b0 * _preparedThetaA) + (b1 * _preparedThetaB) + (b2 * _preparedThetaC);
            double axial = (b0 * _preparedAxialA) + (b1 * _preparedAxialB) + (b2 * _preparedAxialC);

            CylinderMappingFrame frame = _unwrapped.Frame;
            if (!frame.TryProjectThetaAxial(theta, axial, out CylinderUnrolledCoordinates coords) ||
                !CylinderMappingFrame.TryEvaluateSample(
                    _processedField.ProcessedTexture, coords.U, coords.V, _neutral, _height, out expectedDisplacementD))
            {
                return false;
            }

            double ct = Math.Cos(theta);
            double st = Math.Sin(theta);
            var rad = new Vector3d(
                (ct * frame.XcX) + (st * frame.YcX),
                (ct * frame.XcY) + (st * frame.YcY),
                (ct * frame.XcZ) + (st * frame.YcZ));
            sourceN0 = _unwrapped.InwardNormal ? -rad : rad;
            double wAx = axial + frame.AxialOriginZ;
            sourceP0 = new Point3d(
                frame.CenterX + (frame.Radius * rad.X) + (wAx * frame.AxisX),
                frame.CenterY + (frame.Radius * rad.Y) + (wAx * frame.AxisY),
                frame.CenterZ + (frame.Radius * rad.Z) + (wAx * frame.AxisZ));

            bool nearSeam = false;
            if (_decodedField.Width > 0 && _decodedField.Height > 0)
            {
                double fu = coords.U - Math.Floor(coords.U);
                double fv = coords.V - Math.Floor(coords.V);
                nearSeam = Math.Min(fu, 1.0 - fu) <= 1.0 / _decodedField.Width ||
                           Math.Min(fv, 1.0 - fv) <= 1.0 / _decodedField.Height;
            }

            diagnostics = new FacetSampleDiagnostics("Cylinder", nearSeam, NearBlend: false);
            return true;
        }

        var uv = new Point2d(
            (_preparedCapUv0.X * b0) + (_preparedCapUv1.X * b1) + (_preparedCapUv2.X * b2),
            (_preparedCapUv0.Y * b0) + (_preparedCapUv1.Y * b1) + (_preparedCapUv2.Y * b2));

        sourceP0 = AlignedPlaneMapping.SurfaceUvToWorld(_preparedCapDomain, uv);
        sourceN0 = _preparedCapDomain.UnitNormal;
        if (!_spatial.TryProject(sourceP0.X, sourceP0.Y, sourceP0.Z,
                sourceN0.X, sourceN0.Y, sourceN0.Z, out SpatialProjectionCoordinates spCoords) ||
            !_processedField.TryDisplacement(spCoords, _neutral, _height, out expectedDisplacementD))
        {
            return false;
        }

        FinalMeshErrorReport.ClassifySpatialProjection(
            in spCoords, _decodedField.Width, _decodedField.Height,
            out string direction, out bool capNearSeam, out bool capNearBlend);
        diagnostics = new FacetSampleDiagnostics(direction, capNearSeam || !_preparedCapMap.IsAxisAligned, capNearBlend);
        return true;
    }
}


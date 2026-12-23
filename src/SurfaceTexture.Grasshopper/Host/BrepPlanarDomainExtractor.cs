using System;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Extracts exact affine planar domains and topologies from a <see cref="BrepSourceEvaluationMap"/>.</summary>
internal static class BrepPlanarDomainExtractor
{
    internal static bool TryGetSingleUntrimmedPlanarDomain(BrepSourceEvaluationMap map, out UntrimmedPlanarSourceDomain domain)
    {
        domain = default;
        return TryGetSingleExactAffinePlaneDomain(map, out UntrimmedPlanarSourceDomain baseDomain, out BrepFace? trimmedFace) &&
               trimmedFace is null &&
               SetDomain(baseDomain, out domain);

        static bool SetDomain(in UntrimmedPlanarSourceDomain src, out UntrimmedPlanarSourceDomain dst)
        {
            dst = src;
            return true;
        }
    }

    internal static bool TryGetSinglePlanarDomain(BrepSourceEvaluationMap map, double chordTolerance, out PlanarSourceDomain domain)
    {
        domain = default;
        if (!double.IsFinite(chordTolerance) || !(chordTolerance > 0.0) ||
            !TryGetSingleExactAffinePlaneDomain(map, out UntrimmedPlanarSourceDomain baseDomain, out BrepFace? trimmedFace))
        {
            return false;
        }

        if (trimmedFace is null)
        {
            double uMin = baseDomain.DomainU.Min;
            double uMax = baseDomain.DomainU.Max;
            double vMin = baseDomain.DomainV.Min;
            double vMax = baseDomain.DomainV.Max;
            var outer = new Point2d[]
            {
                new(uMin, vMin),
                new(uMax, vMin),
                new(uMax, vMax),
                new(uMin, vMax),
            };
            domain = new PlanarSourceDomain(baseDomain, IsTrimmed: false, outer, Array.Empty<Point2d[]>());
            return true;
        }

        if (!PlanarBrepLoopTessellator.TryExtractFaceTrimLoopsUv(
                trimmedFace, baseDomain, chordTolerance,
                out Point2d[] outerLoopUv, out Point2d[][] holeLoopsUv))
        {
            return false;
        }

        domain = new PlanarSourceDomain(baseDomain, IsTrimmed: true, outerLoopUv, holeLoopsUv);
        return true;
    }

    internal static bool TryGetPlanarBrepTopology(BrepSourceEvaluationMap map, double chordTolerance, out PlanarBrepTopology? topology)
    {
        topology = null;
        if (map.IsDisposed || map.OwnedSourceBrep is not { } brep)
        {
            return false;
        }

        return PlanarBrepTopologyExtractor.TryBuildTopology(
            brep,
            chordTolerance,
            (int faceIndex, out UntrimmedPlanarSourceDomain domain) =>
                TryGetPlanarTopologyFaceDomain(map, brep, faceIndex, out domain),
            out topology);
    }

    private static bool TryGetPlanarTopologyFaceDomain(
        BrepSourceEvaluationMap map,
        Brep brep,
        int faceIndex,
        out UntrimmedPlanarSourceDomain domain)
    {
        domain = default;
        if (!map.TryGetBrepFaceMeta(brep, faceIndex, out BrepSourceEvaluationMap.CachedBrepFaceMeta meta) ||
            meta.ActualSide is not (GeometrySourceSide.Front or GeometrySourceSide.Back))
        {
            return false;
        }

        if (TryToUntrimmedDomain(meta, out domain))
        {
            return true;
        }

        // Box.ToBrep() in Rhino 8 uses degree-(1,1), single-span, non-rational 2x2 NurbsSurface faces
        // rather than PlaneSurface. Keep BuildBrepFaceMeta's PlaneSurface-only fast-path guard intact (#1672),
        // and verify exact affine planarity here so multi-face Box/planar NURBS qualify without admitting
        // warped, tapered/trapezoidal, rational, multi-span, or higher-degree NURBS faces.
        BrepFace face = brep.Faces[faceIndex];
        double spanU = meta.DomainU.Max - meta.DomainU.Min;
        double spanV = meta.DomainV.Max - meta.DomainV.Min;
        if (!double.IsFinite(spanU) || !(spanU > 0.0) ||
            !double.IsFinite(spanV) || !(spanV > 0.0))
        {
            return false;
        }

        using Surface? underlyingSurface = face.UnderlyingSurface();
        if (underlyingSurface is not NurbsSurface nurbs ||
            nurbs.IsRational ||
            nurbs.OrderU != 2 ||
            nurbs.OrderV != 2 ||
            nurbs.SpanCount(0) != 1 ||
            nurbs.SpanCount(1) != 1 ||
            nurbs.Points.CountU != 2 ||
            nurbs.Points.CountV != 2 ||
            !face.IsPlanar() ||
            !PlanarBrepTopologyExtractor.TryVerifyExactAffinePlane(
                face, meta.DomainU, meta.DomainV,
                out Point3d origin, out Vector3d du, out Vector3d dv, out Vector3d unitNormal))
        {
            return false;
        }

        domain = new UntrimmedPlanarSourceDomain(
            meta.DomainU,
            meta.DomainV,
            meta.ActualSide,
            meta.DomainU.Min,
            meta.DomainV.Min,
            origin,
            du,
            dv,
            unitNormal);
        return true;
    }

    private static bool TryToUntrimmedDomain(in BrepSourceEvaluationMap.CachedBrepFaceMeta meta, out UntrimmedPlanarSourceDomain domain)
    {
        if (!meta.Valid ||
            !meta.IsExactAffinePlane ||
            meta.ActualSide is not (GeometrySourceSide.Front or GeometrySourceSide.Back))
        {
            domain = default;
            return false;
        }

        domain = new UntrimmedPlanarSourceDomain(
            meta.DomainU,
            meta.DomainV,
            meta.ActualSide,
            meta.U0,
            meta.V0,
            meta.Origin,
            meta.Du,
            meta.Dv,
            meta.UnitNormal);
        return true;
    }

    private static bool TryGetSingleExactAffinePlaneDomain(
        BrepSourceEvaluationMap map,
        out UntrimmedPlanarSourceDomain baseDomain,
        out BrepFace? trimmedFace)
    {
        baseDomain = default;
        trimmedFace = null;
        if (map.IsDisposed)
        {
            return false;
        }

        try
        {
            if (map.OwnedSourceBrep is { } brep)
            {
                if (brep.Faces.Count != 1 || !map.TryGetBrepFaceMeta(brep, 0, out BrepSourceEvaluationMap.CachedBrepFaceMeta meta) || !TryGetPlanarTopologyFaceDomain(map, brep, 0, out baseDomain))
                {
                    return false;
                }

                trimmedFace = meta.IsUntrimmedSurface ? null : brep.Faces[0];
                return true;
            }

            if (map.OwnedSourceSurface is PlaneSurface surface)
            {
                return PlanarBrepTopologyExtractor.TryExtractPlanarSurfaceDomain(surface, out baseDomain);
            }

            if (map.OwnedSourceSurface is NurbsSurface nurbs && !nurbs.IsRational && nurbs.OrderU == 2 && nurbs.OrderV == 2 &&
                nurbs.SpanCount(0) == 1 && nurbs.SpanCount(1) == 1 && nurbs.Points.CountU == 2 && nurbs.Points.CountV == 2)
            {
                return PlanarBrepTopologyExtractor.TryExtractPlanarSurfaceDomain(nurbs, out baseDomain);
            }

            return false;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        catch (InvalidOperationException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

}

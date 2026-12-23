using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// IP06-W3 native source grounding shared by the Boundary and Area route probes. It owns only the accepted
/// RhinoCommon facts: <c>Brep.ClosestPoint</c> omitted out-value discovery, trim-aware BrepFace checks,
/// native curve/face/shell event parameters, MeshPolyline crossings and Mesh topology. It never projects or
/// pulls, never picks a nearest candidate, and never accepts a relation by itself: every count returned here
/// is a per-span / structural complete relation, and the owning <c>ModelAbsoluteTolerance</c> is the only
/// world-distance threshold.
/// </summary>
internal static class RegionNativeGrounding
{
    internal static void ValidateTolerance(double absoluteTolerance)
    {
        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(absoluteTolerance), absoluteTolerance, "Tolerance must be finite and positive.");
        }
    }

    /// <summary>
    /// The accepted omitted out-value discovery form of <c>Brep.ClosestPoint</c>. It narrows candidates
    /// only; the returned component is never itself an ownership verdict.
    /// </summary>
    internal static bool TryClosestComponent(
        Brep brep, Point3d point, double tolerance, out ComponentIndex component, out double distance)
    {
        var ok = brep.ClosestPoint(point, out var closest, out component, out _, out _, tolerance, out _);
        distance = ok ? point.DistanceTo(closest) : double.PositiveInfinity;
        return ok && distance <= tolerance;
    }

    internal static List<int> DiscoverBrepCandidateFaces(
        Curve curve, Brep brep, double tolerance, int sampleCount)
    {
        var faces = new List<int>();
        foreach (var point in SampleCurvePoints(curve, sampleCount))
        {
            if (TryClosestComponent(brep, point, tolerance, out var component, out _) &&
                component.ComponentIndexType == ComponentIndexType.BrepFace && !faces.Contains(component.Index))
            {
                faces.Add(component.Index);
            }
        }

        return faces;
    }

    /// <summary>Trim-aware acceptance check: the point is inside/boundary of the face's active region.</summary>
    internal static bool IsOnActiveFace(BrepFace face, Point3d point, double tolerance, out double distance)
    {
        distance = double.PositiveInfinity;
        if (!face.ClosestPoint(point, out var u, out var v))
        {
            return false;
        }

        if (face.IsPointOnFace(u, v, tolerance) == PointFaceRelation.Exterior)
        {
            return false;
        }

        distance = point.DistanceTo(face.PointAt(u, v));
        return distance <= tolerance;
    }

    internal static bool IsOnBrepShell(Brep brep, Point3d point, double tolerance, out double distance)
    {
        // The accepted omitted out-value form is the only Brep.ClosestPoint access: maximumDistance 0 is
        // the unconditional closest point, and the owning tolerance decides on-shell.
        var ok = brep.ClosestPoint(point, out var closest, out _, out _, out _, 0.0, out _);
        distance = ok ? point.DistanceTo(closest) : double.PositiveInfinity;
        return ok && distance <= tolerance;
    }

    /// <summary>
    /// One bounded native <c>Mesh.ClosestPoint(maximumDistance = tolerance)</c> query. The returned int is
    /// the exact face index the closest point lies on, or -1 when the point is off the Mesh.
    /// </summary>
    internal static bool IsOnMesh(Mesh mesh, Point3d point, double tolerance, out int faceIndex)
    {
        faceIndex = mesh.ClosestPoint(point, out var closest, tolerance);
        return faceIndex >= 0 && point.DistanceTo(closest) <= tolerance;
    }

    /// <summary>
    /// Partitions the original curve at real event parameters so each partition span can be witnessed
    /// independently. Spans are never merged or sampled into a majority.
    /// </summary>
    internal static List<(double Start, double End)> PartitionSpans(
        Interval domain, IEnumerable<double> eventParameters)
    {
        // The dedup/clip epsilon is measured in the actual positive parameter-domain length. A hard
        // floor in other units erased a short but fully valid domain (for example [0, 1e-10]) before
        // any span could be emitted; a non-finite length stays fail-closed with no spans.
        var length = Math.Abs(domain.Length);
        var epsilon = double.IsFinite(length) ? 1.0e-9 * length : double.PositiveInfinity;
        var cuts = new List<double> { domain.Min };
        var ordered = new List<double>(eventParameters);
        ordered.Sort();
        foreach (var parameter in ordered)
        {
            if (parameter < domain.Min - epsilon || parameter > domain.Max + epsilon)
            {
                continue;
            }

            var clamped = Math.Min(Math.Max(parameter, domain.Min), domain.Max);
            if (clamped - cuts[cuts.Count - 1] > epsilon)
            {
                cuts.Add(clamped);
            }
        }

        if (domain.Max - cuts[cuts.Count - 1] > epsilon)
        {
            cuts.Add(domain.Max);
        }

        var spans = new List<(double Start, double End)>();
        for (var index = 0; index < cuts.Count - 1; index++)
        {
            if (cuts[index + 1] - cuts[index] > epsilon)
            {
                spans.Add((cuts[index], cuts[index + 1]));
            }
        }

        return spans;
    }

    /// <summary>Maps 3D event points once onto the original curve parameter domain.</summary>
    internal static List<double> MapPointsToCurveParameters(Curve original, IEnumerable<Point3d> points)
    {
        var parameters = new List<double>();
        foreach (var point in points)
        {
            if (original.ClosestPoint(point, out var parameter))
            {
                parameters.Add(parameter);
            }
        }

        return parameters;
    }

    /// <summary>Maps each native overlap curve's start/end point once onto the original curve domain.</summary>
    internal static List<double> MapOverlapCurveEvents(Curve original, IReadOnlyList<Curve>? overlapCurves)
    {
        var parameters = new List<double>();
        if (overlapCurves is null)
        {
            return parameters;
        }

        foreach (var overlap in overlapCurves)
        {
            if (overlap is null)
            {
                continue;
            }

            var domain = overlap.Domain;
            if (original.ClosestPoint(overlap.PointAt(domain.Min), out var start))
            {
                parameters.Add(start);
            }

            if (original.ClosestPoint(overlap.PointAt(domain.Max), out var end))
            {
                parameters.Add(end);
            }
        }

        return parameters;
    }

    /// <summary>All real vertices of the qualified Polyline representation; no densification.</summary>
    internal static List<Point3d> PolylineVertices(PolylineCurve polyline)
    {
        var vertices = new List<Point3d>(polyline.PointCount);
        for (var index = 0; index < polyline.PointCount; index++)
        {
            vertices.Add(polyline.Point(index));
        }

        return vertices;
    }

    /// <summary>
    /// True only when the native source-overlap intervals exactly cover the whole original curve domain.
    /// Intervals are normalized to [min,max], then sorted and merged where they overlap or touch; a
    /// zero-length interval (a point contact) never contributes, and any uncovered parameter gap fails. No
    /// tolerance and no midpoint/ClosestPoint gap fill are used.
    /// </summary>
    internal static bool DomainFullyCovered(
        double domainMin, double domainMax, IReadOnlyList<(double Start, double End)> intervals)
    {
        if (!(domainMax > domainMin) || intervals.Count == 0)
        {
            return false;
        }

        var normalized = new List<(double Start, double End)>(intervals.Count);
        foreach (var interval in intervals)
        {
            var start = Math.Min(interval.Start, interval.End);
            var end = Math.Max(interval.Start, interval.End);
            if (end > start)
            {
                normalized.Add((start, end));
            }
        }

        if (normalized.Count == 0)
        {
            return false;
        }

        normalized.Sort((left, right) => left.Start.CompareTo(right.Start));
        var cursor = domainMin;
        foreach (var interval in normalized)
        {
            if (interval.Start > cursor)
            {
                return false;
            }

            if (interval.End > cursor)
            {
                cursor = interval.End;
                if (cursor >= domainMax)
                {
                    return true;
                }
            }
        }

        return cursor >= domainMax;
    }

    /// <summary>
    /// Acceptance from partition events. Every partition span of the original curve must be on-source
    /// within the owning tolerance; a curve with real native events never falls back to a whole-domain
    /// midpoint.
    /// </summary>
    internal static bool SpansCompletelyOn(
        Curve curve, IEnumerable<double> eventParameters, Func<Point3d, bool> onSource)
    {
        var spans = PartitionSpans(curve.Domain, eventParameters);
        if (spans.Count == 0)
        {
            return false;
        }

        foreach (var span in spans)
        {
            if (!onSource(curve.PointAt((span.Start + span.End) * 0.5)))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Accepted #378 structural source-part shape guard: exactly the face count, per-face <c>IsSurface</c>,
    /// loop count, per-loop <c>LoopType</c> and per-loop trim count must match. It is the structural
    /// conjunct next to the geometric <c>Brep.IsDuplicate(..., ModelAbsoluteTolerance)</c> check; no trim
    /// domains and no tolerance are used here.
    /// </summary>
    internal static bool HasAcceptedTrimShape(Brep left, Brep right)
    {
        if (left.Faces.Count != right.Faces.Count)
        {
            return false;
        }

        for (var faceIndex = 0; faceIndex < left.Faces.Count; faceIndex++)
        {
            var leftFace = left.Faces[faceIndex];
            var rightFace = right.Faces[faceIndex];
            if (leftFace.IsSurface != rightFace.IsSurface || leftFace.Loops.Count != rightFace.Loops.Count)
            {
                return false;
            }

            for (var loopIndex = 0; loopIndex < leftFace.Loops.Count; loopIndex++)
            {
                var leftLoop = leftFace.Loops[loopIndex];
                var rightLoop = rightFace.Loops[loopIndex];
                if (leftLoop.LoopType != rightLoop.LoopType || leftLoop.Trims.Count != rightLoop.Trims.Count)
                {
                    return false;
                }
            }
        }

        return true;
    }

    internal static List<Point3d> SampleCurvePoints(Curve curve, int sampleCount)
    {
        var points = new List<Point3d>(sampleCount + 1);
        var domain = curve.Domain;
        for (var index = 0; index <= sampleCount; index++)
        {
            points.Add(curve.PointAt(domain.ParameterAt((double)index / sampleCount)));
        }

        return points;
    }
}

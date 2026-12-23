using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Refined count projection, pass estimation and budget edge search.</summary>
internal static class DisplaceCostModel
{

    internal static bool TryProjectRefinedCounts(Mesh mesh, double edge, out DisplaceQuality.RefinedCounts counts)
    {
        counts = default;
        var triangles = (double)mesh.Faces.TriangleCount;
        var quads = (double)mesh.Faces.QuadCount;
        var faces = triangles + quads;
        if (faces <= 0.0)
        {
            return false;
        }

        var vertices = (double)mesh.Vertices.Count;
        var topologyVertices = (double)mesh.TopologyVertices.Count;
        var topologyEdges = (double)mesh.TopologyEdges.Count;

        if (!TryPasses(mesh, edge, out var passes))
        {
            return false;
        }

        if (passes > 0)
        {
            // The legacy preflight cost projection uses a conservative whole-topology growth envelope.
            // Native construction and admission use the exact W5 candidate counts above this helper.
            var firstFaces = 3.0 * triangles + 4.0 * quads;
            vertices += topologyEdges + faces;
            topologyVertices += topologyEdges + faces;
            topologyEdges = 2.0 * topologyEdges + 3.0 * triangles + 4.0 * quads;
            faces = firstFaces;

            for (var pass = 1; pass < passes; pass++)
            {
                vertices += topologyEdges + faces;
                topologyVertices += topologyEdges + faces;
                topologyEdges = 2.0 * topologyEdges + 4.0 * faces;
                faces *= 4.0;
                if (!IsRepresentable(faces) || !IsRepresentable(vertices) || !IsRepresentable(topologyEdges))
                {
                    return false;
                }
            }
        }

        var corners = 4.0 * faces;
        if (!IsRepresentable(faces) || !IsRepresentable(vertices) || !IsRepresentable(topologyVertices) ||
            !IsRepresentable(topologyEdges) || !IsRepresentable(corners))
        {
            return false;
        }

        counts = new DisplaceQuality.RefinedCounts(faces, vertices, topologyVertices, topologyEdges, corners);
        return true;
    }

    internal static bool TryPasses(Mesh mesh, double edge, out int passes)
    {
        passes = 0;
        if (!DisplaceFacetMetrics.TryMaxSurfaceEdge(mesh, out var maxEdge))
        {
            return false;
        }

        var projected = maxEdge;
        while (projected > edge)
        {
            projected *= 0.5;
            passes++;
            if (passes > DisplaceQuality.MaxRefinementPasses)
            {
                return false;
            }
        }

        return true;
    }

    internal static double ManagedMeshCost(DisplaceQuality.RefinedCounts counts)
    {
        var topologyVertices = counts.TopologyVertices;
        // Spatial execution allocates no legacy TriangleUvs arrays; charge only the IP-04 primitive arrays
        // and refined Mesh storage represented by the current production path.
        var primitive = 4.0 * counts.Vertices + 64.0 * counts.TopologyVertices;
        var meshStorage = 48.0 * counts.Vertices + 24.0 * counts.Corners + 8.0 * counts.TopologyEdges;
        return Add(primitive, meshStorage, 0.0);
    }

    internal static double LocalConstructionCost(DisplaceQuality.RefinedCounts counts)
    {
        // Conservative pre-mutation Local envelope from accepted IP-07 Owner bounds only (no resolver internals):
        // sidewall faces <= 2R and strict-local surface faces <= 2J, bounded by the current topology-edge count;
        // plus the extra displaced/sidewall vertex copies. The CostLimit safe band is measured with this term.
        var rimBound = counts.TopologyEdges;
        var extraFaces = 4.0 * rimBound;
        var extraVertices = 4.0 * rimBound;
        return Add(48.0 * extraVertices, 24.0 * extraFaces, 8.0 * extraFaces);
    }

    internal static double Add(double first, double second, double third)
    {
        var sum = first + second + third;
        return IsRepresentable(sum) ? sum : double.PositiveInfinity;
    }

    internal static double AddManagedFloor(double managed, double local, double fixedFloorBytes)
    {
        var sum = managed + local + fixedFloorBytes;
        return IsRepresentable(sum) ? sum : double.PositiveInfinity;
    }

    internal static bool IsRepresentable(double value) =>
        double.IsFinite(value) && value >= 0.0 && value < 1.0e300;

    internal static bool TryFindBudgetEdge(Mesh mesh, DisplaceQualityScope scope, double fixedFloorBytes, out double budgetEdge)
    {
        budgetEdge = 0.0;
        var feasible = 1.0;
        var guard = 0;
        while (DisplaceBirthSeeding.ProjectedCost(mesh, feasible, scope, fixedFloorBytes) > DisplaceQuality.CostLimit)
        {
            feasible *= 2.0;
            if (!double.IsFinite(feasible) || feasible > 1.0e12 || guard++ > 80)
            {
                return false;
            }
        }

        var infeasible = 0.0;
        for (var iteration = 0; iteration < 80; iteration++)
        {
            var mid = 0.5 * (infeasible + feasible);
            if (mid <= 0.0 || !double.IsFinite(mid) || mid == feasible || mid == infeasible)
            {
                break;
            }

            if (DisplaceBirthSeeding.ProjectedCost(mesh, mid, scope, fixedFloorBytes) <= DisplaceQuality.CostLimit)
            {
                feasible = mid;
            }
            else
            {
                infeasible = mid;
            }
        }

        budgetEdge = feasible;
        return double.IsFinite(budgetEdge) && budgetEdge > 0.0;
    }
}

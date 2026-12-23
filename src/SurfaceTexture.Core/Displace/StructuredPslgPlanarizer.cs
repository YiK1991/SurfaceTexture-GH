using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Planarizes extracted structural PSLG segments into a clean graph.</summary>
internal static class StructuredPslgPlanarizer
{
    internal static void PlanarizePslg(
        List<(Vec2 A, Vec2 B)> rawSegments,
        double xMin,
        double xMax,
        double yMin,
        double yMax,
        bool periodicBoundaries,
        out List<Vec2> vertices,
        out List<Segment2> segments)
    {
        double spanX = xMax - xMin;
        double spanY = yMax - yMin;
        double minDim = Math.Min(spanX, spanY);
        double vertexSnapTol = Math.Clamp(1e-3 * minDim, 1e-10, 1e-3);
        double bndSnapTolX = Math.Clamp(1e-3 * spanX, 1e-10, 1e-3);
        double bndSnapTolY = Math.Clamp(1e-3 * spanY, 1e-10, 1e-3);
        double hashScale = 1.0 / vertexSnapTol;

        var vertList = new List<Vec2>();
        var bucketMap = new Dictionary<(long X, long Y), List<int>>();

        void RegisterBucket(int idx, Vec2 p)
        {
            long bx = (long)Math.Round(p.X * hashScale);
            long by = (long)Math.Round(p.Y * hashScale);
            if (!bucketMap.TryGetValue((bx, by), out List<int>? cell))
            {
                cell = new List<int>(2);
                bucketMap.Add((bx, by), cell);
            }

            cell.Add(idx);
        }

        bool TryFindNearbyVert(Vec2 probe, bool matchXOnlyOnOppositeY, out Vec2 matchedCoord, out int existingIdx)
        {
            long bx = (long)Math.Round(probe.X * hashScale);
            long by = (long)Math.Round(probe.Y * hashScale);
            for (long dy = -1; dy <= 1; dy++)
            {
                for (long dx = -1; dx <= 1; dx++)
                {
                    if (!bucketMap.TryGetValue((bx + dx, by + dy), out List<int>? list))
                    {
                        continue;
                    }

                    for (int i = 0; i < list.Count; i++)
                    {
                        int vi = list[i];
                        Vec2 existing = vertList[vi];
                        if (Math.Abs(existing.X - probe.X) <= vertexSnapTol && Math.Abs(existing.Y - probe.Y) <= vertexSnapTol)
                        {
                            matchedCoord = existing;
                            existingIdx = vi;
                            return !matchXOnlyOnOppositeY || vi >= 4;
                        }
                    }
                }
            }

            matchedCoord = default;
            existingIdx = -1;
            return false;
        }

        Vec2 SnapPoint(Vec2 p)
        {
            double x = p.X;
            double y = p.Y;
            if (Math.Abs(x - xMin) <= bndSnapTolX) x = xMin;
            else if (Math.Abs(x - xMax) <= bndSnapTolX) x = xMax;
            if (Math.Abs(y - yMin) <= bndSnapTolY) y = yMin;
            else if (Math.Abs(y - yMax) <= bndSnapTolY) y = yMax;
            return new Vec2(Math.Clamp(x, xMin, xMax), Math.Clamp(y, yMin, yMax));
        }

        int GetOrAddVert(Vec2 rawP)
        {
            Vec2 p = SnapPoint(rawP);

            // On periodic tiles, snap boundary-edge coordinates to any already-registered mate on the opposite edge first.
            if (periodicBoundaries)
            {
                if (p.X == xMin && p.Y > yMin && p.Y < yMax &&
                    TryFindNearbyVert(new Vec2(xMax, p.Y), matchXOnlyOnOppositeY: true, out Vec2 oppR, out _))
                {
                    p = new Vec2(xMin, oppR.Y);
                }
                else if (p.X == xMax && p.Y > yMin && p.Y < yMax &&
                    TryFindNearbyVert(new Vec2(xMin, p.Y), matchXOnlyOnOppositeY: true, out Vec2 oppL, out _))
                {
                    p = new Vec2(xMax, oppL.Y);
                }

                if (p.Y == yMin && p.X > xMin && p.X < xMax &&
                    TryFindNearbyVert(new Vec2(p.X, yMax), matchXOnlyOnOppositeY: true, out Vec2 oppT, out _))
                {
                    p = new Vec2(oppT.X, yMin);
                }
                else if (p.Y == yMax && p.X > xMin && p.X < xMax &&
                    TryFindNearbyVert(new Vec2(p.X, yMin), matchXOnlyOnOppositeY: true, out Vec2 oppB, out _))
                {
                    p = new Vec2(oppB.X, yMax);
                }
            }

            if (TryFindNearbyVert(p, matchXOnlyOnOppositeY: false, out _, out int found))
            {
                return found;
            }

            int idx = vertList.Count;
            vertList.Add(p);
            RegisterBucket(idx, p);
            return idx;
        }

        // Seed 4 outer corners unconditionally so indices 0..3 are always distinct rectangle corners.
        int AddSeedCorner(double cx, double cy)
        {
            var cp = new Vec2(cx, cy);
            int idx = vertList.Count;
            vertList.Add(cp);
            RegisterBucket(idx, cp);
            return idx;
        }

        int c00 = AddSeedCorner(xMin, yMin);
        int c10 = AddSeedCorner(xMax, yMin);
        int c11 = AddSeedCorner(xMax, yMax);
        int c01 = AddSeedCorner(xMin, yMax);

        var segList = new List<(int A, int B)>();
        var uniqueEdges = new HashSet<(int Lo, int Hi)>();

        void AddEdge(int a, int b)
        {
            if (a == b)
            {
                return;
            }

            var key = a < b ? (a, b) : (b, a);
            if (uniqueEdges.Add(key))
            {
                segList.Add((key.Item1, key.Item2));
            }
        }

        for (int i = 0; i < rawSegments.Count; i++)
        {
            int a = GetOrAddVert(rawSegments[i].A);
            int b = GetOrAddVert(rawSegments[i].B);
            AddEdge(a, b);
        }

        bool MirrorPeriodicBoundaryVertices()
        {
            if (!periodicBoundaries)
            {
                return false;
            }

            int beforeCount = vertList.Count;
            for (int i = 4; i < beforeCount; i++)
            {
                Vec2 p = vertList[i];
                if (p.X == xMin && p.Y > yMin && p.Y < yMax) GetOrAddVert(new Vec2(xMax, p.Y));
                else if (p.X == xMax && p.Y > yMin && p.Y < yMax) GetOrAddVert(new Vec2(xMin, p.Y));

                if (p.Y == yMin && p.X > xMin && p.X < xMax) GetOrAddVert(new Vec2(p.X, yMax));
                else if (p.Y == yMax && p.X > xMin && p.X < xMax) GetOrAddVert(new Vec2(p.X, yMin));
            }

            return vertList.Count > beforeCount;
        }

        MirrorPeriodicBoundaryVertices();

        // Converging planarization passes: splitting at snapped intersections can bend segments onto nearby vertices.
        const double cellUnit = 2.0;
        var segGrid = new Dictionary<(int X, int Y), List<int>>();
        var vertGrid = new Dictionary<(int X, int Y), List<int>>();
        var splitParams = new List<List<double>>();
        var checkedPairs = new HashSet<long>();

        for (int pass = 0; pass < 4; pass++)
        {
            segGrid.Clear();
            splitParams.Clear();
            for (int i = 0; i < segList.Count; i++)
            {
                splitParams.Add(new List<double>());
                (int a, int b) = segList[i];
                Vec2 pa = vertList[a];
                Vec2 pb = vertList[b];
                int gx0 = (int)Math.Floor(Math.Min(pa.X, pb.X) / cellUnit);
                int gx1 = (int)Math.Floor(Math.Max(pa.X, pb.X) / cellUnit);
                int gy0 = (int)Math.Floor(Math.Min(pa.Y, pb.Y) / cellUnit);
                int gy1 = (int)Math.Floor(Math.Max(pa.Y, pb.Y) / cellUnit);
                for (int gy = gy0; gy <= gy1; gy++)
                {
                    for (int gx = gx0; gx <= gx1; gx++)
                    {
                        if (!segGrid.TryGetValue((gx, gy), out List<int>? list))
                        {
                            list = new List<int>(4);
                            segGrid.Add((gx, gy), list);
                        }

                        list.Add(i);
                    }
                }
            }

            checkedPairs.Clear();
            foreach (List<int> cellSegs in segGrid.Values)
            {
                for (int ii = 0; ii < cellSegs.Count; ii++)
                {
                    int i = cellSegs[ii];
                    for (int jj = ii + 1; jj < cellSegs.Count; jj++)
                    {
                        int j = cellSegs[jj];
                        long pairKey = i < j ? (((long)i << 32) | (uint)j) : (((long)j << 32) | (uint)i);
                        if (!checkedPairs.Add(pairKey))
                        {
                            continue;
                        }

                        (int a0, int b0) = segList[i];
                        (int a1, int b1) = segList[j];
                        if (a0 == a1 || a0 == b1 || b0 == a1 || b0 == b1)
                        {
                            continue;
                        }

                        if (DataDependentTinMesh.TryIntersectSegments(vertList[a0], vertList[b0], vertList[a1], vertList[b1], out double t, out double u))
                        {
                            if (t > 1e-7 && t < 1.0 - 1e-7) splitParams[i].Add(t);
                            if (u > 1e-7 && u < 1.0 - 1e-7) splitParams[j].Add(u);
                        }
                    }
                }
            }

            vertGrid.Clear();
            for (int v = 0; v < vertList.Count; v++)
            {
                Vec2 pv = vertList[v];
                var vKey = ((int)Math.Floor(pv.X / cellUnit), (int)Math.Floor(pv.Y / cellUnit));
                if (!vertGrid.TryGetValue(vKey, out List<int>? vBucket))
                {
                    vBucket = new List<int>(4);
                    vertGrid.Add(vKey, vBucket);
                }

                vBucket.Add(v);
            }

            for (int i = 0; i < segList.Count; i++)
            {
                (int a, int b) = segList[i];
                Vec2 pa = vertList[a];
                Vec2 pb = vertList[b];
                double dx = pb.X - pa.X;
                double dy = pb.Y - pa.Y;
                double len2 = (dx * dx) + (dy * dy);
                double len = Math.Sqrt(len2);
                if (len <= 1e-12)
                {
                    continue;
                }

                double tEndTol = Math.Min(0.1, 1e-8 / Math.Max(1.0, len));
                int gx0 = (int)Math.Floor((Math.Min(pa.X, pb.X) - vertexSnapTol) / cellUnit);
                int gx1 = (int)Math.Floor((Math.Max(pa.X, pb.X) + vertexSnapTol) / cellUnit);
                int gy0 = (int)Math.Floor((Math.Min(pa.Y, pb.Y) - vertexSnapTol) / cellUnit);
                int gy1 = (int)Math.Floor((Math.Max(pa.Y, pb.Y) + vertexSnapTol) / cellUnit);

                for (int gy = gy0; gy <= gy1; gy++)
                {
                    for (int gx = gx0; gx <= gx1; gx++)
                    {
                        if (!vertGrid.TryGetValue((gx, gy), out List<int>? vBucket))
                        {
                            continue;
                        }

                        for (int vi = 0; vi < vBucket.Count; vi++)
                        {
                            int v = vBucket[vi];
                            if (v == a || v == b)
                            {
                                continue;
                            }

                            Vec2 pv = vertList[v];
                            double tProj = (((pv.X - pa.X) * dx) + ((pv.Y - pa.Y) * dy)) / len2;
                            if (tProj <= tEndTol || tProj >= 1.0 - tEndTol)
                            {
                                continue;
                            }

                            double perp = Math.Abs(((pv.X - pa.X) * dy) - ((pv.Y - pa.Y) * dx)) / len;
                            if (perp <= vertexSnapTol)
                            {
                                splitParams[i].Add(tProj);
                            }
                        }
                    }
                }
            }

            bool anySplit = false;
            var nextEdges = new HashSet<(int Lo, int Hi)>();
            var nextSegs = new List<(int A, int B)>(segList.Count);

            void AddNextEdge(int u, int v)
            {
                if (u == v)
                {
                    return;
                }

                var key = u < v ? (u, v) : (v, u);
                if (nextEdges.Add(key))
                {
                    nextSegs.Add((key.Item1, key.Item2));
                }
            }

            for (int i = 0; i < segList.Count; i++)
            {
                (int a, int b) = segList[i];
                List<double> ts = splitParams[i];
                if (ts.Count == 0)
                {
                    AddNextEdge(a, b);
                    continue;
                }

                anySplit = true;
                Vec2 pa = vertList[a];
                Vec2 pb = vertList[b];
                ts.Sort();
                int prev = a;
                for (int k = 0; k < ts.Count; k++)
                {
                    double t = ts[k];
                    Vec2 ip = new(pa.X + (t * (pb.X - pa.X)), pa.Y + (t * (pb.Y - pa.Y)));
                    int mid = GetOrAddVert(ip);
                    if (mid != prev)
                    {
                        AddNextEdge(prev, mid);
                        prev = mid;
                    }
                }

                AddNextEdge(prev, b);
            }

            segList = nextSegs;
            bool mirroredNew = MirrorPeriodicBoundaryVertices();
            if (!anySplit && !mirroredNew)
            {
                break;
            }
        }

        // Remove any segment collinear with outer boundary edges (outer boundary is handled directly by CDT).
        var interiorSegments = new List<Segment2>(segList.Count);
        for (int i = 0; i < segList.Count; i++)
        {
            (int sa, int sb) = segList[i];
            Vec2 pa = vertList[sa];
            Vec2 pb = vertList[sb];
            bool onOuterEdge =
                (Math.Abs(pa.X - xMin) <= bndSnapTolX && Math.Abs(pb.X - xMin) <= bndSnapTolX) ||
                (Math.Abs(pa.X - xMax) <= bndSnapTolX && Math.Abs(pb.X - xMax) <= bndSnapTolX) ||
                (Math.Abs(pa.Y - yMin) <= bndSnapTolY && Math.Abs(pb.Y - yMin) <= bndSnapTolY) ||
                (Math.Abs(pa.Y - yMax) <= bndSnapTolY && Math.Abs(pb.Y - yMax) <= bndSnapTolY);
            if (!onOuterEdge)
            {
                interiorSegments.Add(new Segment2(sa, sb));
            }
        }

        _ = (c00, c10, c11, c01);
        vertices = vertList;
        segments = interiorSegments;
    }
}

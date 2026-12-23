using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>PSLG ingestion, sparse demand seeding and initial domain grid setup.</summary>
internal static class TinPslgAndGreedyRefiner
{
    internal static void BuildFromPslg(DataDependentTinMesh mesh, List<Vec2> pslgVertices, List<Segment2> pslgSegments, ref int sampleEvaluations)
    {
        // Indices 0..3 are guaranteed to be the 4 rectangle corners.
        for (int i = 0; i < pslgVertices.Count; i++)
        {
            mesh.AddVertex(pslgVertices[i].X, pslgVertices[i].Y, ref sampleEvaluations);
        }

        // Initialize domain [0, 1, 2] and [0, 2, 3].
        int t0 = mesh.AddTriangle(0, 1, 2);
        int t1 = mesh.AddTriangle(0, 2, 3);
        mesh.SetConstrained(t0, 2, true);
        mesh.SetConstrained(t0, 0, true);
        mesh.SetConstrained(t1, 0, true);
        mesh.SetConstrained(t1, 1, true);
        mesh.LinkPair(t0, 1, t1, 2, constrained: false);
        mesh._outerBoundaryTris.Add(t0);
        mesh._outerBoundaryTris.Add(t1);

        const int hintDim = 16;
        var hintGrid = new int[hintDim * hintDim];
        Array.Fill(hintGrid, t0);
        double spanX = Math.Max(1e-12, mesh._xDomMax - mesh._xDomMin);
        double spanY = Math.Max(1e-12, mesh._yDomMax - mesh._yDomMin);

        for (int vi = 4; vi < pslgVertices.Count; vi++)
        {
            Vec2 pv = pslgVertices[vi];
            int hx = Math.Clamp((int)(((pv.X - mesh._xDomMin) / spanX) * hintDim), 0, hintDim - 1);
            int hy = Math.Clamp((int)(((pv.Y - mesh._yDomMin) / spanY) * hintDim), 0, hintDim - 1);
            int bucket = (hy * hintDim) + hx;
            hintGrid[bucket] = TinMeshExportAndLocate.InsertExistingVertex(mesh, vi, hintGrid[bucket]);
        }

        if (pslgSegments.Count == 0)
        {
            return;
        }

        // Scope vertex-star adjacency strictly to PSLG constraint recovery; released automatically on return.
        List<int>[] vertexStars = TinGeometryPredicatesAndStars.BuildLocalVertexStars(mesh);
        for (int si = 0; si < pslgSegments.Count; si++)
        {
            Segment2 s = pslgSegments[si];
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, s.A, s.B, depth: 0, ref vertexStars, ref sampleEvaluations);
        }
    }

    internal static void FinalizeUncertifiedResidual(DataDependentTinMesh mesh, int t, TextureField field, double height, ref int sampleEvaluations)
    {
        DataDependentTinMesh.TriNode node = mesh._triangles[t];
        TinSite a = mesh._vertices[node.V0];
        TinSite b = mesh._vertices[node.V1];
        TinSite c = mesh._vertices[node.V2];
        double absHeight = Math.Abs(height);
        int w = field.Width;
        int h = field.Height;

        double maxErr = 0.0;
        const int steps = 6;
        for (int i = 0; i <= steps; i++)
        {
            for (int j = 0; j <= steps - i; j++)
            {
                int k = steps - i - j;
                double l0 = i / (double)steps;
                double l1 = j / (double)steps;
                double l2 = k / (double)steps;
                double x = (l0 * a.X) + (l1 * b.X) + (l2 * c.X);
                double y = (l0 * a.Y) + (l1 * b.Y) + (l2 * c.Y);
                double s = field.SampleRepeatSmooth((x + 0.5) / w, (y + 0.5) / h);
                sampleEvaluations++;
                double sLin = (l0 * a.S) + (l1 * b.S) + (l2 * c.S);
                double err = absHeight * Math.Abs(s - sLin);
                if (err > maxErr)
                {
                    maxErr = err;
                }
            }
        }

        node.ObservedResidualMm = maxErr;
        node.UnresolvedDemandMm = Math.Max(1e-12, Math.Max(maxErr, node.UnresolvedDemandMm));
        mesh._triangles[t] = node;
    }

    internal static int SeedSparseDemandSites(DataDependentTinMesh mesh, double errorAllowanceMm, int maxOutputTriangles, int maxSeedOps, ref int sampleEvaluations)
    {
        double absHeight = Math.Abs(mesh._height);
        double spanX = mesh._xDomMax - mesh._xDomMin;
        double spanY = mesh._yDomMax - mesh._yDomMin;
        if (absHeight <= 1e-15 || maxOutputTriangles < 32 || mesh._activeTriangles != 2 || maxSeedOps <= 0 ||
            (spanX <= 192.0 && spanY <= 192.0))
        {
            return 0;
        }

        TextureField seedField = mesh._tinField.Field;
        double minTargetAllowMm = 0.96 * Math.Max(1e-7, Math.Min(errorAllowanceMm, mesh._tinField.MinLookupAllowMm));
        int gridCols = Math.Clamp((int)Math.Ceiling(spanX / 64.0), 4, 24);
        int gridRows = Math.Clamp((int)Math.Ceiling(spanY / 64.0), 4, 24);
        int maxSeedVerts = Math.Min(maxSeedOps, Math.Min(gridCols * gridRows, Math.Max(0, (maxOutputTriangles - 16) / 4)));
        if (maxSeedVerts <= 0)
        {
            return 0;
        }

        ReadOnlySpan<double> raw = seedField.SamplesSpan;
        int w = seedField.Width;
        int h = seedField.Height;
        double minSubArea2 = Math.Max(mesh._minCrossTexel * 8.0, mesh._minFlipCrossTexel);
        int hintTri = mesh.FindAnyActive();
        int insertedCount = 0;

        for (int iy = 0; iy < gridRows && insertedCount < maxSeedVerts; iy++)
        {
            double v0 = mesh._vMin + ((iy / (double)gridRows) * (mesh._vMax - mesh._vMin));
            double v1 = iy == gridRows - 1 ? mesh._vMax : mesh._vMin + (((iy + 1) / (double)gridRows) * (mesh._vMax - mesh._vMin));
            double y0 = mesh._yDomMin + ((iy / (double)gridRows) * spanY);
            double y1 = mesh._yDomMin + (((iy + 1) / (double)gridRows) * spanY);
            int syMin = (int)Math.Ceiling(Math.Max(y0, mesh._yDomMin + 1.0));
            int syMax = (int)Math.Floor(Math.Min(y1, mesh._yDomMax - 1.0));
            if (syMax < syMin)
            {
                continue;
            }

            for (int ixStep = 0; ixStep < gridCols && insertedCount < maxSeedVerts; ixStep++)
            {
                int ix = (iy & 1) == 0 ? ixStep : (gridCols - 1 - ixStep);
                double u0 = mesh._uMin + ((ix / (double)gridCols) * (mesh._uMax - mesh._uMin));
                double u1 = ix == gridCols - 1 ? mesh._uMax : mesh._uMin + (((ix + 1) / (double)gridCols) * (mesh._uMax - mesh._uMin));
                if (u1 - u0 <= 1.0 && v1 - v0 <= 1.0)
                {
                    seedField.SampleRepeatRange(u0, u1, v0, v1, out double cLo, out double cHi);
                    if (absHeight * Math.Max(0.0, cHi - cLo) <= minTargetAllowMm)
                    {
                        continue;
                    }
                }

                double x0 = mesh._xDomMin + ((ix / (double)gridCols) * spanX);
                double x1 = mesh._xDomMin + (((ix + 1) / (double)gridCols) * spanX);
                int sxMin = (int)Math.Ceiling(Math.Max(x0, mesh._xDomMin + 1.0));
                int sxMax = (int)Math.Floor(Math.Min(x1, mesh._xDomMax - 1.0));
                if (sxMax < sxMin)
                {
                    continue;
                }

                int row0 = TextureField.WrapIndex(syMin, h) * w;
                int row1 = TextureField.WrapIndex(syMax, h) * w;
                int col0 = TextureField.WrapIndex(sxMin, w);
                int col1 = TextureField.WrapIndex(sxMax, w);
                double s00 = raw[row0 + col0];
                double s10 = raw[row0 + col1];
                double s01 = raw[row1 + col0];
                double s11 = raw[row1 + col1];

                int stepX = Math.Max(2, (sxMax - sxMin) / 8);
                int stepY = Math.Max(2, (syMax - syMin) / 8);
                double invDx = sxMax > sxMin ? 1.0 / (sxMax - sxMin) : 0.0;
                double invDy = syMax > syMin ? 1.0 / (syMax - syMin) : 0.0;
                double bestRatio = 0.0;
                int bestX = (sxMin + sxMax) / 2;
                int bestY = (syMin + syMax) / 2;

                for (int py = syMin; py <= syMax; py += stepY)
                {
                    double ty = (py - syMin) * invDy;
                    double sLeft = s00 + (ty * (s01 - s00));
                    double sRight = s10 + (ty * (s11 - s10));
                    int pyWrap = TextureField.WrapIndex(py, h);
                    int rOff = pyWrap * w;
                    for (int px = sxMin; px <= sxMax; px += stepX)
                    {
                        double tx = (px - sxMin) * invDx;
                        double sLin = sLeft + (tx * (sRight - sLeft));
                        int pxWrap = TextureField.WrapIndex(px, w);
                        double devMm = absHeight * Math.Abs(raw[rOff + pxWrap] - sLin);
                        if (devMm <= bestRatio * minTargetAllowMm)
                        {
                            continue;
                        }

                        double ratio = devMm / (0.96 * mesh._tinField.LocalAllowanceAtTexel(pxWrap, pyWrap));
                        if (ratio > bestRatio)
                        {
                            bestRatio = ratio;
                            bestX = px;
                            bestY = py;
                        }
                    }
                }

                if (bestRatio <= 1.0)
                {
                    continue;
                }

                if (!TinMeshExportAndLocate.TryLocateTriangle(mesh, bestX, bestY, hintTri, out int t, out int onEdge) || onEdge >= 0)
                {
                    continue;
                }

                DataDependentTinMesh.TriNode tri = mesh._triangles[t];
                double triArea2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
                if (triArea2 <= mesh._minCrossTexel ||
                    TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, bestX, bestY) <= minSubArea2 ||
                    TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, bestX, bestY) <= minSubArea2 ||
                    TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, bestX, bestY) <= minSubArea2)
                {
                    continue;
                }

                TinSite a = mesh._vertices[tri.V0], b = mesh._vertices[tri.V1], c = mesh._vertices[tri.V2];
                if ((((bestX - a.X) * (bestX - a.X)) + ((bestY - a.Y) * (bestY - a.Y)) <= 4.0) ||
                    (((bestX - b.X) * (bestX - b.X)) + ((bestY - b.Y) * (bestY - b.Y)) <= 4.0) ||
                    (((bestX - c.X) * (bestX - c.X)) + ((bestY - c.Y) * (bestY - c.Y)) <= 4.0))
                {
                    continue;
                }

                double w0 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, bestX, bestY) / triArea2;
                double w1 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, bestX, bestY) / triArea2;
                double w2 = 1.0 - w0 - w1;
                double triSLin = (w0 * a.S) + (w1 * b.S) + (w2 * c.S);
                int bxWrap = TextureField.WrapIndex(bestX, w);
                int byWrap = TextureField.WrapIndex(bestY, h);
                double triResidualMm = absHeight * Math.Abs(raw[(byWrap * w) + bxWrap] - triSLin);
                double siteTargetAllowMm = 0.96 * mesh._tinField.LocalAllowanceAtTexel(bxWrap, byWrap);
                if (triResidualMm <= siteTargetAllowMm)
                {
                    continue;
                }

                int vi = mesh.AddVertex(bestX, bestY, ref sampleEvaluations);
                hintTri = TinMeshExportAndLocate.InsertExistingVertex(mesh, vi, t);
                insertedCount++;
            }
        }

        return insertedCount;
    }

    internal static void InitializeDomainGrid(DataDependentTinMesh mesh, int cols, int rows, ref int sampleEvaluations)
    {
        int nxCols = Math.Max(1, cols);
        int nyRows = Math.Max(1, rows);
        int stride = nxCols + 1;
        for (int iy = 0; iy <= nyRows; iy++)
        {
            double y = iy == 0 ? mesh._yDomMin : (iy == nyRows ? mesh._yDomMax : mesh._yDomMin + ((iy / (double)nyRows) * (mesh._yDomMax - mesh._yDomMin)));
            for (int ix = 0; ix <= nxCols; ix++)
            {
                double x = ix == 0 ? mesh._xDomMin : (ix == nxCols ? mesh._xDomMax : mesh._xDomMin + ((ix / (double)nxCols) * (mesh._xDomMax - mesh._xDomMin)));
                mesh.AddVertex(x, y, ref sampleEvaluations);
            }
        }

        var cellTA = new int[nxCols * nyRows];
        var cellTB = new int[nxCols * nyRows];
        for (int iy = 0; iy < nyRows; iy++)
        {
            for (int ix = 0; ix < nxCols; ix++)
            {
                int v00 = (iy * stride) + ix;
                int v10 = v00 + 1;
                int v01 = v00 + stride;
                int v11 = v01 + 1;

                int tA = mesh.AddTriangle(v00, v10, v11);
                int tB = mesh.AddTriangle(v00, v11, v01);
                int cellIdx = (iy * nxCols) + ix;
                cellTA[cellIdx] = tA;
                cellTB[cellIdx] = tB;

                mesh.LinkPair(tA, 1, tB, 2, constrained: false);

                if (iy == 0)
                {
                    mesh.LinkOuter(tA, 2, -1, constrained: true);
                }
                else
                {
                    mesh.LinkPair(tA, 2, cellTB[((iy - 1) * nxCols) + ix], 0, constrained: false);
                }

                if (iy == nyRows - 1)
                {
                    mesh.LinkOuter(tB, 0, -1, constrained: true);
                }

                if (ix == 0)
                {
                    mesh.LinkOuter(tB, 1, -1, constrained: true);
                }
                else
                {
                    mesh.LinkPair(tB, 1, cellTA[(iy * nxCols) + (ix - 1)], 0, constrained: false);
                }

                if (ix == nxCols - 1)
                {
                    mesh.LinkOuter(tA, 0, -1, constrained: true);
                }
            }
        }
    }
}

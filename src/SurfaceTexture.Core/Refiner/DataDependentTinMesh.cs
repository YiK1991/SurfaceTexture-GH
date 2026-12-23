using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Shared conforming data-dependent TIN mesh builder extracted cleanly for <see cref="StructuredTextureRegions"/>
/// and <see cref="DirectionalTextureRegions"/>.
/// </summary>
internal sealed class DataDependentTinMesh
{

    /// <summary>
    /// Fused per-triangle refinement bookkeeping. One struct replaces the eight parallel
    /// <c>List</c>s this pass used to keep (err, certified bound, ratio, best x/y, edge hint,
    /// PQ stamp and stuck flag), so every refinement step touches one cache-friendly slot
    /// instead of eight separately-growing lists.
    /// </summary>
    internal struct TriRefineState
    {
        internal double ErrMm;
        internal double CertBoundMm;
        internal double Ratio;
        internal double BestX;
        internal double BestY;
        internal int Stamp;
        internal sbyte EdgeHint;
        internal bool Stuck;
    }

    internal struct TriNode
    {
        internal bool Active;
        internal int V0;
        internal int V1;
        internal int V2;
        internal int N0;
        internal int N1;
        internal int N2;
        internal bool C0;
        internal bool C1;
        internal bool C2;
        internal bool Evaluated;
        internal TextureDemandKind Kind;
        internal double CertifiedBoundMm;
        internal double ObservedResidualMm;
        internal double UnresolvedDemandMm;
        internal int ComponentId;
    }

    internal static bool HasSparseActiveCells(
        TextureField field,
        double absHeight,
        double targetAllowMm,
        double domUMin,
        double domUMax,
        double domVMin,
        double domVMax)
    {
        if (absHeight <= 1e-15)
        {
            return true;
        }

        const int ProbeDim = 8;
        int quietCells = 0;
        double du = (domUMax - domUMin) / ProbeDim;
        double dv = (domVMax - domVMin) / ProbeDim;
        for (int iy = 0; iy < ProbeDim; iy++)
        {
            double v0 = domVMin + (iy * dv);
            double v1 = iy == ProbeDim - 1 ? domVMax : domVMin + ((iy + 1) * dv);
            for (int ix = 0; ix < ProbeDim; ix++)
            {
                double u0 = domUMin + (ix * du);
                double u1 = ix == ProbeDim - 1 ? domUMax : domUMin + ((ix + 1) * du);
                field.SampleRepeatRange(u0, u1, v0, v1, out double cLo, out double cHi);
                if (absHeight * Math.Max(0.0, cHi - cLo) <= targetAllowMm)
                {
                    quietCells++;
                }
            }
        }

        return quietCells >= (ProbeDim * ProbeDim) / 2;
    }

    [ThreadStatic]
    internal static long _threadStage2InvocationCount;

    [ThreadStatic]
    internal static Stage2PolishStats _threadLastStage2Stats;

    internal static long ThreadStage2InvocationCount => _threadStage2InvocationCount;

    internal static Stage2PolishStats ThreadLastStage2Stats => _threadLastStage2Stats;

    internal readonly record struct SubCellScanlinePlan(
        bool UsePruning,
        int KyLo,
        int KyHi,
        double BaseDx,
        double Dx1,
        double Dy1,
        double Dx2,
        double Dy2,
        double InvDenom,
        double A0,
        double A1,
        double A2,
        double BarycentricPad)
    {
        internal static SubCellScanlinePlan Unpruned => new(
            UsePruning: false,
            KyLo: 0,
            KyHi: 8,
            BaseDx: 0.0,
            Dx1: 0.0,
            Dy1: 0.0,
            Dx2: 0.0,
            Dy2: 0.0,
            InvDenom: 0.0,
            A0: 0.0,
            A1: 0.0,
            A2: 0.0,
            BarycentricPad: 0.0);

        internal static SubCellScanlinePlan Empty => new(
            UsePruning: true,
            KyLo: 1,
            KyHi: 0,
            BaseDx: 0.0,
            Dx1: 0.0,
            Dy1: 0.0,
            Dx2: 0.0,
            Dy2: 0.0,
            InvDenom: 0.0,
            A0: 0.0,
            A1: 0.0,
            A2: 0.0,
            BarycentricPad: 0.0);
    }

    internal readonly record struct Stage2PolishStats(
        int RoundsExecuted,
        int LeafAssessments,
        int LeafRangeShortCircuits,
        int CellsVisited,
        int L0UnclippedHullCertifications,
        int CellPolygonClips,
        int ClippedHullCertifications,
        int Degree6BernsteinEvaluations,
        int Degree6BernsteinCertifications,
        int UncertifiedCellsProbed,
        long LatticeCandidatesVisited,
        int LatticeInteriorEvaluations,
        int WitnessSitesInserted);

    internal struct Stage2StatsAccumulator
    {
        internal int RoundsExecuted;
        internal int LeafAssessments;
        internal int LeafRangeShortCircuits;
        internal int CellsVisited;
        internal int L0UnclippedHullCertifications;
        internal int CellPolygonClips;
        internal int ClippedHullCertifications;
        internal int Degree6BernsteinEvaluations;
        internal int Degree6BernsteinCertifications;
        internal int UncertifiedCellsProbed;
        internal long LatticeCandidatesVisited;
        internal int LatticeInteriorEvaluations;
        internal int WitnessSitesInserted;

        internal readonly Stage2PolishStats Build() => new(
            RoundsExecuted,
            LeafAssessments,
            LeafRangeShortCircuits,
            CellsVisited,
            L0UnclippedHullCertifications,
            CellPolygonClips,
            ClippedHullCertifications,
            Degree6BernsteinEvaluations,
            Degree6BernsteinCertifications,
            UncertifiedCellsProbed,
            LatticeCandidatesVisited,
            LatticeInteriorEvaluations,
            WitnessSitesInserted);
    }


    internal enum BoundarySide
    {
        Left = 0,
        Right = 1,
        Bottom = 2,
        Top = 3,
    }

    internal readonly TinTextureField _tinField;
    internal readonly double _height;
    internal readonly double _xDomMin;
    internal readonly double _xDomMax;
    internal readonly double _yDomMin;
    internal readonly double _yDomMax;
    internal readonly double _uMin;
    internal readonly double _uMax;
    internal readonly double _vMin;
    internal readonly double _vMax;
    internal readonly bool _periodicBoundaries;
    internal readonly bool _directUvSampling;
    internal readonly double _minCrossTexel;
    internal readonly double _minFlipCrossTexel;
    internal readonly double _orientTol;

    internal readonly List<TinSite> _vertices = new();
    internal readonly List<TriNode> _triangles = new();
    internal readonly HashSet<int> _outerBoundaryTris = new();
    internal readonly Stack<(int Tri, int OppVert)> _flipStack = new();
    internal readonly Queue<int> _flipQueue = new();
    internal int _activeTriangles;
    internal Stage2PolishStats _lastStage2Stats;

    internal DataDependentTinMesh(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double xDomMin,
        double xDomMax,
        double yDomMin,
        double yDomMax,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        bool periodicBoundaries,
        bool directUvSampling = false)
    {
        double domTexelArea = Math.Max(1e-20, (xDomMax - xDomMin) * (yDomMax - yDomMin));
        double scaleAreaReference = (double)field.Width * field.Height;
        _minCrossTexel = Math.Min(Math.Max(1e-8, 2e-13 * scaleAreaReference), 1e-6 * domTexelArea);
        _minFlipCrossTexel = Math.Min(Math.Max(1e-5, 1e-9 * scaleAreaReference), 1e-3 * domTexelArea);
        _orientTol = Math.Min(1e-11, 1e-6 * domTexelArea);
        _tinField = new TinTextureField(
            field, placement, neutral, height,
            xDomMin, xDomMax, yDomMin, yDomMax, uMin, uMax, vMin, vMax,
            periodicBoundaries, directUvSampling, _minCrossTexel);
        _height = height;
        _xDomMin = xDomMin;
        _xDomMax = xDomMax;
        _yDomMin = yDomMin;
        _yDomMax = yDomMax;
        _uMin = uMin;
        _uMax = uMax;
        _vMin = vMin;
        _vMax = vMax;
        _periodicBoundaries = periodicBoundaries;
        _directUvSampling = directUvSampling;
    }

    internal TinTextureField TinField => _tinField;
    internal int TriangleCapacity => _triangles.Count;

    internal int ActiveTriangleCount => _activeTriangles;

    internal bool IsActive(int t) => t >= 0 && t < _triangles.Count && _triangles[t].Active;

    internal TextureDemandKind GetKind(int t) => _triangles[t].Kind;

    internal double GetUnresolvedMm(int t) => _triangles[t].UnresolvedDemandMm;

    internal void MarkCertified(int t, TextureDemandKind kind, double boundMm, double observedMm, int componentId)
    {
        TriNode node = _triangles[t];
        node.Evaluated = true;
        node.Kind = kind;
        node.CertifiedBoundMm = boundMm;
        node.ObservedResidualMm = Math.Min(boundMm, observedMm);
        node.UnresolvedDemandMm = 0.0;
        node.ComponentId = componentId;
        _triangles[t] = node;
    }

    internal void MarkUncertified(int t, double observedMm, double unresolvedMm)
    {
        TriNode node = _triangles[t];
        node.Evaluated = true;
        node.Kind = TextureDemandKind.Uncertified;
        node.CertifiedBoundMm = double.NaN;
        node.ObservedResidualMm = observedMm;
        node.UnresolvedDemandMm = Math.Max(1e-12, Math.Max(observedMm, unresolvedMm));
        node.ComponentId = -1;
        _triangles[t] = node;
    }

    internal void GetTriangleCoords(
        int t,
        out Vec2 p0,
        out Vec2 p1,
        out Vec2 p2,
        out double s0,
        out double s1,
        out double s2,
        out double uMin,
        out double uMax,
        out double vMin,
        out double vMax)
    {
        TriNode tri = _triangles[t];
        TinSite a = _vertices[tri.V0];
        TinSite b = _vertices[tri.V1];
        TinSite c = _vertices[tri.V2];
        p0 = new Vec2(a.X, a.Y);
        p1 = new Vec2(b.X, b.Y);
        p2 = new Vec2(c.X, c.Y);
        s0 = a.S;
        s1 = b.S;
        s2 = c.S;
        uMin = Math.Min(a.U, Math.Min(b.U, c.U));
        uMax = Math.Max(a.U, Math.Max(b.U, c.U));
        vMin = Math.Min(a.V, Math.Min(b.V, c.V));
        vMax = Math.Max(a.V, Math.Max(b.V, c.V));
    }

    internal double TriangleTexelArea(int t)
    {
        TriNode tri = _triangles[t];
        TinSite a = _vertices[tri.V0];
        TinSite b = _vertices[tri.V1];
        TinSite c = _vertices[tri.V2];
        return 0.5 * Math.Abs(((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X)));
    }



    internal int AddVertex(double x, double y, ref int sampleEvaluations)
    {
        int idx = _vertices.Count;
        _vertices.Add(_tinField.Sample(x, y, ref sampleEvaluations));
        return idx;
    }

    internal int AddTriangle(int v0, int v1, int v2)
    {
        int idx = _triangles.Count;
        _triangles.Add(new TriNode
        {
            Active = true,
            V0 = v0,
            V1 = v1,
            V2 = v2,
            N0 = -1,
            N1 = -1,
            N2 = -1,
        });
        _activeTriangles++;
        return idx;
    }

    internal void DeactivateTriangle(int t)
    {
        TriNode tri = _triangles[t];
        if (!tri.Active)
        {
            return;
        }

        _triangles[t] = tri with { Active = false };
        _outerBoundaryTris.Remove(t);
        _activeTriangles--;
    }



    internal int FindAnyActive()
    {
        for (int t = 0; t < _triangles.Count; t++)
        {
            if (_triangles[t].Active)
            {
                return t;
            }
        }

        return -1;
    }

    internal static void GetEdgeVertices(TriNode tri, int edge, out int va, out int vb)
    {
        switch (edge)
        {
            case 0: va = tri.V1; vb = tri.V2; break;
            case 1: va = tri.V2; vb = tri.V0; break;
            default: va = tri.V0; vb = tri.V1; break;
        }
    }

    internal static int GetOppositeVertex(TriNode tri, int edge) =>
        edge switch { 0 => tri.V0, 1 => tri.V1, _ => tri.V2 };

    internal static int GetEdgeOpposite(TriNode tri, int v)
    {
        if (tri.V0 == v) return 0;
        if (tri.V1 == v) return 1;
        if (tri.V2 == v) return 2;
        return -1;
    }

    internal int FindLocalEdge(int t, int va, int vb)
    {
        TriNode tri = _triangles[t];
        if (tri.V1 == va && tri.V2 == vb) return 0;
        if (tri.V2 == va && tri.V0 == vb) return 1;
        if (tri.V0 == va && tri.V1 == vb) return 2;
        return -1;
    }

    internal static int GetNeighbor(TriNode tri, int edge) =>
        edge switch { 0 => tri.N0, 1 => tri.N1, _ => tri.N2 };

    internal static bool GetConstrained(TriNode tri, int edge) =>
        edge switch { 0 => tri.C0, 1 => tri.C1, _ => tri.C2 };

    internal void SetNeighbor(int t, int edge, int nbr)
    {
        TriNode tri = _triangles[t];
        switch (edge)
        {
            case 0: tri.N0 = nbr; break;
            case 1: tri.N1 = nbr; break;
            default: tri.N2 = nbr; break;
        }

        _triangles[t] = tri;
    }

    internal void SetConstrained(int t, int edge, bool constrained)
    {
        TriNode tri = _triangles[t];
        switch (edge)
        {
            case 0: tri.C0 = constrained; break;
            case 1: tri.C1 = constrained; break;
            default: tri.C2 = constrained; break;
        }

        _triangles[t] = tri;
    }

    internal void LinkPair(int t1, int e1, int t2, int e2, bool constrained)
    {
        SetNeighbor(t1, e1, t2);
        SetNeighbor(t2, e2, t1);
        SetConstrained(t1, e1, constrained);
        SetConstrained(t2, e2, constrained);
    }

    internal void LinkOuter(int t, int e, int outerTri, bool constrained)
    {
        SetNeighbor(t, e, outerTri);
        SetConstrained(t, e, constrained);
        if (outerTri < 0 && constrained)
        {
            _outerBoundaryTris.Add(t);
        }
        if (outerTri >= 0 && IsActive(outerTri))
        {
            GetEdgeVertices(_triangles[t], e, out int va, out int vb);
            int oe = FindLocalEdge(outerTri, vb, va);
            if (oe >= 0)
            {
                SetNeighbor(outerTri, oe, t);
                SetConstrained(outerTri, oe, constrained);
            }
        }
    }

    internal static bool TryIntersectSegments(Vec2 a, Vec2 b, Vec2 c, Vec2 d, out double t, out double u)
    {
        t = 0.0;
        u = 0.0;
        double rX = b.X - a.X;
        double rY = b.Y - a.Y;
        double sX = d.X - c.X;
        double sY = d.Y - c.Y;

        double denom = (rX * sY) - (rY * sX);
        double scale = Math.Max(1.0, (Math.Abs(rX) + Math.Abs(rY)) * (Math.Abs(sX) + Math.Abs(sY)));
        if (Math.Abs(denom) <= 1e-12 * scale)
        {
            return false;
        }

        double qpx = c.X - a.X;
        double qpy = c.Y - a.Y;
        t = ((qpx * sY) - (qpy * sX)) / denom;
        u = ((qpx * rY) - (qpy * rX)) / denom;
        return t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9;
    }
}

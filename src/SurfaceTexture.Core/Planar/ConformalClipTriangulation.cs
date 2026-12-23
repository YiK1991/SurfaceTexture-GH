using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Half-edge 2D Delaunay triangulation state and legalization primitives for conformal polygon clipping.</summary>
internal sealed class ConformalClipTriangulation
{
    internal struct Tri
    {
        public int A, B, C;
        public int N0, N1, N2;
        public bool B0, B1, B2;
        public bool D0, D1, D2;
        public bool Active;
        public bool PreservedFromDemand;

        public readonly int GetV(int k) => k switch { 0 => A, 1 => B, _ => C };
        public readonly int GetN(int k) => k switch { 0 => N0, 1 => N1, _ => N2 };
        public readonly bool GetB(int k) => k switch { 0 => B0, 1 => B1, _ => B2 };
        public readonly bool GetD(int k) => k switch { 0 => D0, 1 => D1, _ => D2 };

        public void SetN(int k, int val)
        {
            if (k == 0) N0 = val;
            else if (k == 1) N1 = val;
            else N2 = val;
        }

        public void SetB(int k, bool val)
        {
            if (k == 0) B0 = val;
            else if (k == 1) B1 = val;
            else B2 = val;
        }

        public readonly int FindVertexSlot(int v) =>
            A == v ? 0 : B == v ? 1 : C == v ? 2 : -1;

        public readonly int FindOppositeEdgeSlot(int u, int v)
        {
            if ((B == u && C == v) || (C == u && B == v)) return 0;
            if ((C == u && A == v) || (A == u && C == v)) return 1;
            if ((A == u && B == v) || (B == u && A == v)) return 2;
            return -1;
        }
    }

    private readonly double _vertSnapTol;
    private readonly double _edgeSnapTol;
    private readonly double _hullSnapTol;
    private readonly bool _preserveAllLoopStations;
    private readonly Func<int, double, (double X, double Y, double U, double V)>? _evaluateCanonicalEdge;
    private readonly List<(double X, double Y, double U, double V)> _verts = new();
    private readonly List<bool> _isPinnedStation = new();
    private readonly List<int> _sourceLoopVertexTags = new();
    private readonly List<(int EdgeIndex, double S)?> _canonicalVertexStations = new();
    private readonly Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> _canonicalSegments = new();
    private readonly List<Tri> _tris = new();
    private readonly List<List<int>> _vertTris = new();
    private readonly Stack<(int Tri, int OppSlot)> _legalizeStack = new();
    private int _lastLocatedTri;

    internal double VertSnapTol => _vertSnapTol;
    internal double EdgeSnapTol => _edgeSnapTol;
    internal double HullSnapTol => _hullSnapTol;
    internal bool PreserveAllLoopStations => _preserveAllLoopStations;
    internal Func<int, double, (double X, double Y, double U, double V)>? EvaluateCanonicalEdge => _evaluateCanonicalEdge;
    internal List<(double X, double Y, double U, double V)> Verts => _verts;
    internal List<bool> IsPinnedStation => _isPinnedStation;
    internal List<int> SourceLoopVertexTags => _sourceLoopVertexTags;
    internal List<(int EdgeIndex, double S)?> CanonicalVertexStations => _canonicalVertexStations;
    internal Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> CanonicalSegments => _canonicalSegments;
    internal List<Tri> Tris => _tris;
    internal List<List<int>> VertTris => _vertTris;
    internal Stack<(int Tri, int OppSlot)> LegalizeStack => _legalizeStack;
    internal int LastLocatedTri { get => _lastLocatedTri; set => _lastLocatedTri = value; }

    internal ConformalClipTriangulation(
        double physScale,
        bool preserveAllLoopStations = false,
        Func<int, double, (double X, double Y, double U, double V)>? evaluateCanonicalEdge = null)
    {
        _vertSnapTol = 1e-9 * physScale;
        _edgeSnapTol = 1e-9 * physScale;
        _hullSnapTol = 1e-6 * physScale;
        _preserveAllLoopStations = preserveAllLoopStations;
        _evaluateCanonicalEdge = evaluateCanonicalEdge;
    }

    internal bool TryLoadDemandMesh(
        (double X, double Y)[] sourceVertices,
        (double U, double V)[]? sourceAuxCoords,
        (int A, int B, int C)[] sourceTris)
    {
        for (int i = 0; i < sourceVertices.Length; i++)
        {
            (double x, double y) = sourceVertices[i];
            (double u, double v) = sourceAuxCoords is not null ? sourceAuxCoords[i] : (x, y);
            if (!double.IsFinite(x) || !double.IsFinite(y) ||
                !double.IsFinite(u) || !double.IsFinite(v))
            {
                return false;
            }

            AddVertex(x, y, u, v);
        }

        var halfEdgeToTri = new Dictionary<(int U, int V), (int Tri, int OppSlot)>(sourceTris.Length * 3);
        for (int i = 0; i < sourceTris.Length; i++)
        {
            (int ia, int ib, int ic) = sourceTris[i];
            if (ia < 0 || ib < 0 || ic < 0 ||
                ia >= _verts.Count || ib >= _verts.Count || ic >= _verts.Count ||
                ia == ib || ib == ic || ia == ic)
            {
                return false;
            }

            double area2 = Orient2D(ia, ib, ic);
            if (!double.IsFinite(area2) || area2 == 0.0)
            {
                continue;
            }

            if (area2 < 0.0)
            {
                (ib, ic) = (ic, ib);
            }

            int ti = AddTri(
                ia, ib, ic, -1, -1, -1, false, false, false, true, true, true, preservedFromDemand: true);
            if (!TryBindHalfEdge(halfEdgeToTri, ti, 2, ia, ib) ||
                !TryBindHalfEdge(halfEdgeToTri, ti, 0, ib, ic) ||
                !TryBindHalfEdge(halfEdgeToTri, ti, 1, ic, ia))
            {
                return false;
            }
        }

        return _tris.Count > 0;
    }

    private bool TryBindHalfEdge(
        Dictionary<(int U, int V), (int Tri, int OppSlot)> halfEdgeToTri,
        int triIdx,
        int oppSlot,
        int u,
        int v)
    {
        if (halfEdgeToTri.TryGetValue((v, u), out (int Tri, int OppSlot) twin))
        {
            Tri t = _tris[triIdx];
            t.SetN(oppSlot, twin.Tri);
            _tris[triIdx] = t;

            Tri nb = _tris[twin.Tri];
            nb.SetN(twin.OppSlot, triIdx);
            _tris[twin.Tri] = nb;
            halfEdgeToTri.Remove((v, u));
            return true;
        }

        return halfEdgeToTri.TryAdd((u, v), (triIdx, oppSlot));
    }

    internal int AddVertex(
        double x,
        double y,
        double u,
        double v,
        bool pinStation = false,
        int sourceTag = -1)
    {
        int idx = _verts.Count;
        _verts.Add((x, y, u, v));
        _vertTris.Add(new List<int>(8));
        _isPinnedStation.Add(pinStation);
        _sourceLoopVertexTags.Add(sourceTag);
        _canonicalVertexStations.Add(null);
        return idx;
    }

    internal int AddTri(
        int a, int b, int c,
        int n0, int n1, int n2,
        bool b0, bool b1, bool b2,
        bool d0, bool d1, bool d2,
        bool preservedFromDemand = false)
    {
        int idx = _tris.Count;
        _tris.Add(new Tri
        {
            A = a, B = b, C = c,
            N0 = n0, N1 = n1, N2 = n2,
            B0 = b0, B1 = b1, B2 = b2,
            D0 = d0, D1 = d1, D2 = d2,
            Active = true,
            PreservedFromDemand = preservedFromDemand,
        });
        _vertTris[a].Add(idx);
        _vertTris[b].Add(idx);
        _vertTris[c].Add(idx);
        _lastLocatedTri = idx;
        return idx;
    }

    internal void DeactivateTri(int idx)
    {
        Tri t = _tris[idx];
        if (!t.Active)
        {
            return;
        }

        t.Active = false;
        _tris[idx] = t;
        _vertTris[t.A].Remove(idx);
        _vertTris[t.B].Remove(idx);
        _vertTris[t.C].Remove(idx);
    }

    internal void UpdateNeighborRef(int nbTri, int oldRef, int newRef, int edgeU, int edgeV)
    {
        if (nbTri < 0)
        {
            return;
        }

        Tri nb = _tris[nbTri];
        if (!nb.Active)
        {
            return;
        }

        for (int k = 0; k < 3; k++)
        {
            if (nb.GetN(k) == oldRef)
            {
                int a = nb.GetV((k + 1) % 3);
                int b = nb.GetV((k + 2) % 3);
                if ((a == edgeU && b == edgeV) || (a == edgeV && b == edgeU))
                {
                    nb.SetN(k, newRef);
                    _tris[nbTri] = nb;
                    return;
                }
            }
        }
    }

    internal double Orient2D(int a, int b, int c)
    {
        (double ax, double ay, _, _) = _verts[a];
        (double bx, double by, _, _) = _verts[b];
        (double cx, double cy, _, _) = _verts[c];
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    }

    internal double Orient2D(int a, int b, double px, double py)
    {
        (double ax, double ay, _, _) = _verts[a];
        (double bx, double by, _, _) = _verts[b];
        return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
    }

    private static bool IsStrictlyConvexFlip(double o0, double o1) => o0 > 0.0 && o1 > 0.0;

    private bool ShouldFlipDelaunay(int e0, int e1, int p, int d, double orientE0E1P)
    {
        (double ax, double ay, _, _) = _verts[e0];
        (double bx, double by, _, _) = _verts[e1];
        (double cx, double cy, _, _) = _verts[p];
        (double dx, double dy, _, _) = _verts[d];

        ax -= dx; ay -= dy;
        bx -= dx; by -= dy;
        cx -= dx; cy -= dy;

        double a2 = ax * ax + ay * ay;
        double b2 = bx * bx + by * by;
        double c2 = cx * cx + cy * cy;

        double det = ax * (by * c2 - cy * b2)
                   - ay * (bx * c2 - cx * b2)
                   + a2 * (bx * cy - cx * by);

        double maxR2 = Math.Max(a2, Math.Max(b2, c2));
        return det > 1e-12 * maxR2 * orientE0E1P;
    }

    internal void LegalizeFromStack()
    {
        int flips = 0;
        const int maxFlips = 4096;
        while (_legalizeStack.Count > 0 && flips < maxFlips)
        {
            (int triIdx, int oppSlot) = _legalizeStack.Pop();
            if (triIdx < 0 || !_tris[triIdx].Active)
            {
                continue;
            }

            Tri t0 = _tris[triIdx];
            if (t0.GetB(oppSlot) || t0.GetD(oppSlot))
            {
                continue;
            }

            int nbIdx = t0.GetN(oppSlot);
            if (nbIdx < 0 || !_tris[nbIdx].Active)
            {
                continue;
            }

            int p = t0.GetV(oppSlot);
            int k1 = (oppSlot + 1) % 3;
            int k2 = (oppSlot + 2) % 3;
            int e0 = t0.GetV(k1);
            int e1 = t0.GetV(k2);

            Tri t1 = _tris[nbIdx];
            int m = t1.FindOppositeEdgeSlot(e1, e0);
            if (m < 0)
            {
                continue;
            }

            int d = t1.GetV(m);
            double o0 = Orient2D(p, e0, d);
            double o1 = Orient2D(p, d, e1);
            double orientE0E1P = Orient2D(e0, e1, p);
            if (!IsStrictlyConvexFlip(o0, o1) || !(orientE0E1P > 0.0) ||
                !ShouldFlipDelaunay(e0, e1, p, d, orientE0E1P))
            {
                continue;
            }

            int m1 = (m + 1) % 3;
            int m2 = (m + 2) % 3;
            int nPe0 = t0.GetN(k2);
            bool bPe0 = t0.GetB(k2);
            bool dPe0 = t0.GetD(k2);
            int nE1p = t0.GetN(k1);
            bool bE1p = t0.GetB(k1);
            bool dE1p = t0.GetD(k1);

            int nE0d = t1.GetN(m1);
            bool bE0d = t1.GetB(m1);
            bool dE0d = t1.GetD(m1);
            int nDe1 = t1.GetN(m2);
            bool bDe1 = t1.GetB(m2);
            bool dDe1 = t1.GetD(m2);

            _vertTris[e1].Remove(triIdx);
            _vertTris[d].Add(triIdx);
            _vertTris[e0].Remove(nbIdx);
            _vertTris[p].Add(nbIdx);

            _tris[triIdx] = new Tri
            {
                A = p, B = e0, C = d,
                N0 = nE0d, N1 = nbIdx, N2 = nPe0,
                B0 = bE0d, B1 = false, B2 = bPe0,
                D0 = dE0d, D1 = false, D2 = dPe0,
                Active = true,
            };
            _tris[nbIdx] = new Tri
            {
                A = p, B = d, C = e1,
                N0 = nDe1, N1 = nE1p, N2 = triIdx,
                B0 = bDe1, B1 = bE1p, B2 = false,
                D0 = dDe1, D1 = dE1p, D2 = false,
                Active = true,
            };

            UpdateNeighborRef(nE0d, nbIdx, triIdx, e0, d);
            UpdateNeighborRef(nE1p, triIdx, nbIdx, e1, p);
            flips++;
            _legalizeStack.Push((triIdx, 0));
            _legalizeStack.Push((nbIdx, 0));
        }

        _legalizeStack.Clear();
    }

    internal bool CanMoveVertexSafely(int vertIdx, double newX, double newY)
    {
        List<int> incident = _vertTris[vertIdx];
        (double oldX, double oldY, double oldU, double oldV) = _verts[vertIdx];
        _verts[vertIdx] = (newX, newY, oldU, oldV);
        bool ok = true;
        for (int i = 0; i < incident.Count; i++)
        {
            Tri t = _tris[incident[i]];
            if (!t.Active)
            {
                continue;
            }

            double o = Orient2D(t.A, t.B, t.C);
            if (!double.IsFinite(o) || !(o > 0.0))
            {
                ok = false;
                break;
            }
        }

        _verts[vertIdx] = (oldX, oldY, oldU, oldV);
        return ok;
    }

    internal void MarkEdgeBoundary(int u, int v)
    {
        List<int> incident = _vertTris[u];
        for (int i = 0; i < incident.Count; i++)
        {
            int ti = incident[i];
            Tri t = _tris[ti];
            if (!t.Active)
            {
                continue;
            }

            int oppSlot = t.FindOppositeEdgeSlot(u, v);
            if (oppSlot >= 0)
            {
                t.SetB(oppSlot, true);
                _tris[ti] = t;
            }
        }
    }

    internal void InvalidateTrianglesTouchingVertex(int vertIdx)
    {
        List<int> incident = _vertTris[vertIdx];
        for (int i = 0; i < incident.Count; i++)
        {
            int ti = incident[i];
            if ((uint)ti < (uint)_tris.Count && _tris[ti].Active && _tris[ti].PreservedFromDemand)
            {
                Tri t = _tris[ti];
                t.PreservedFromDemand = false;
                _tris[ti] = t;
            }
        }
    }
}

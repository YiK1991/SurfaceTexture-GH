using System;

namespace SurfaceTexture.Grasshopper.Core;

internal enum TextureClampJumpEdgeKind
{
    None = 0,
    Vertical = 1,
    Horizontal = 2,
}

/// <summary>
/// Analytical pre-scan separating raw image end-pixel differences from true interior/wrap
/// 2x2-clamped Catmull-Rom jump discontinuities and the resulting irreducible continuous-mesh
/// physical error floor <c>0.5 * |height| * MaxJumpNorm</c>.
/// Never mutates raw texture bytes and never equates raw end-pixel difference with field discontinuity.
/// </summary>
internal readonly record struct TextureFieldAchievabilityReport(
    double MaxEndPixelDiffU,
    double MaxEndPixelDiffV,
    int JumpEdgeCount,
    double MaxJumpNorm,
    double IrreducibleFloorMm,
    TextureClampJumpEdgeKind WorstEdgeKind,
    int WorstEdgeX,
    int WorstEdgeY,
    double WorstEdgeT)
{
    /// <summary>
    /// One-sided necessary condition only: verifies that the 2x2-clamp jump floor does not exceed
    /// <paramref name="effectiveAllowanceMm"/>. Never a sufficient condition for meshability under
    /// smooth curvature or whole-item triangle budgets, and must never bypass triangle certification.
    /// </summary>
    internal bool IsNecessaryConditionSatisfied(double effectiveAllowanceMm) =>
        double.IsFinite(effectiveAllowanceMm) && effectiveAllowanceMm >= 0.0 && IrreducibleFloorMm <= effectiveAllowanceMm;

    /// <summary>
    /// Evaluates <see cref="IsNecessaryConditionSatisfied"/> against <paramref name="allowanceMm"/>.
    /// Necessary jump-floor screen only; never sufficient to certify a mesh without triangle bounds.
    /// </summary>
    internal bool IsAchievable(double allowanceMm) =>
        IsNecessaryConditionSatisfied(allowanceMm);
}

internal static class TextureFieldAchievability
{
    internal static TextureFieldAchievabilityReport Analyze(TextureField field, double height)
    {
        ArgumentNullException.ThrowIfNull(field);
        double absHeight = Math.Abs(height);
        if (!double.IsFinite(absHeight))
        {
            throw new ArgumentOutOfRangeException(nameof(height), height, "Height must be finite.");
        }

        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        double maxEndU = 0.0;
        for (int y = 0; y < h; y++)
        {
            double diff = Math.Abs(samples[y * w] - samples[(y * w) + (w - 1)]);
            if (diff > maxEndU) maxEndU = diff;
        }

        double maxEndV = 0.0;
        int lastRow = (h - 1) * w;
        for (int x = 0; x < w; x++)
        {
            double diff = Math.Abs(samples[x] - samples[lastRow + x]);
            if (diff > maxEndV) maxEndV = diff;
        }

        double worstJump = 0.0;
        int jumpEdgeCount = 0;
        TextureClampJumpEdgeKind worstKind = TextureClampJumpEdgeKind.None;
        int worstX = -1;
        int worstY = -1;
        double worstT = 0.0;

        for (int y = 0; y < h; y++)
        {
            int ym1 = Wrap(y - 1, h);
            int y1 = Wrap(y + 1, h);
            int y2 = Wrap(y + 2, h);
            int rowYm1 = ym1 * w;
            int rowY = y * w;
            int rowY1 = y1 * w;
            int rowY2 = y2 * w;

            for (int x = 0; x < w; x++)
            {
                int xm1 = Wrap(x - 1, w);
                int x1 = Wrap(x + 1, w);
                int x2 = Wrap(x + 2, w);

                // Shared vertical cell edge at texel-center line x between cells [x-1,x] and [x,x+1].
                double vp0 = samples[rowYm1 + x];
                double vp1 = samples[rowY + x];
                double vp2 = samples[rowY1 + x];
                double vp3 = samples[rowY2 + x];
                double sl0 = samples[rowY + xm1];
                double sl1 = samples[rowY1 + xm1];
                double sr0 = samples[rowY + x1];
                double sr1 = samples[rowY1 + x1];
                EvaluateEdge(
                    vp0, vp1, vp2, vp3,
                    Math.Min(Math.Min(sl0, vp1), Math.Min(sl1, vp2)),
                    Math.Max(Math.Max(sl0, vp1), Math.Max(sl1, vp2)),
                    Math.Min(Math.Min(vp1, sr0), Math.Min(vp2, sr1)),
                    Math.Max(Math.Max(vp1, sr0), Math.Max(vp2, sr1)),
                    TextureClampJumpEdgeKind.Vertical, x, y,
                    ref worstJump, ref jumpEdgeCount, ref worstKind, ref worstX, ref worstY, ref worstT);

                // Shared horizontal cell edge at texel-center line y between cells [y-1,y] and [y,y+1].
                double hp0 = samples[rowY + xm1];
                double hp1 = vp1;
                double hp2 = samples[rowY + x1];
                double hp3 = samples[rowY + x2];
                double sb0 = samples[rowYm1 + x];
                double sb1 = samples[rowYm1 + x1];
                double st0 = samples[rowY1 + x];
                double st1 = samples[rowY1 + x1];
                EvaluateEdge(
                    hp0, hp1, hp2, hp3,
                    Math.Min(Math.Min(sb0, sb1), Math.Min(hp1, hp2)),
                    Math.Max(Math.Max(sb0, sb1), Math.Max(hp1, hp2)),
                    Math.Min(Math.Min(hp1, hp2), Math.Min(st0, st1)),
                    Math.Max(Math.Max(hp1, hp2), Math.Max(st0, st1)),
                    TextureClampJumpEdgeKind.Horizontal, x, y,
                    ref worstJump, ref jumpEdgeCount, ref worstKind, ref worstX, ref worstY, ref worstT);
            }
        }

        return new TextureFieldAchievabilityReport(
            maxEndU,
            maxEndV,
            jumpEdgeCount,
            worstJump,
            0.5 * absHeight * worstJump,
            worstKind,
            worstX,
            worstY,
            worstT);
    }

    private static void EvaluateEdge(
        double p0, double p1, double p2, double p3,
        double lMin, double lMax, double rMin, double rMax,
        TextureClampJumpEdgeKind kind, int ix, int iy,
        ref double worstJump, ref int jumpEdgeCount,
        ref TextureClampJumpEdgeKind worstKind, ref int worstX, ref int worstY, ref double worstT)
    {
        if (lMin == rMin && lMax == rMax)
        {
            return;
        }

        double a = 0.5 * (-p0 + (3.0 * p1) - (3.0 * p2) + p3);
        double b = 0.5 * ((2.0 * p0) - (5.0 * p1) + (4.0 * p2) - p3);
        double c = 0.5 * (-p0 + p2);

        Span<double> ts = stackalloc double[3];
        int nt = 0;
        ts[nt++] = 0.5;
        double qA = 3.0 * a;
        double qB = 2.0 * b;
        if (Math.Abs(qA) > 1e-14)
        {
            double disc = (qB * qB) - (4.0 * qA * c);
            if (disc >= 0.0)
            {
                double sq = Math.Sqrt(disc);
                double t1 = (-qB - sq) / (2.0 * qA);
                double t2 = (-qB + sq) / (2.0 * qA);
                if (t1 > 0.0 && t1 < 1.0) ts[nt++] = t1;
                if (t2 > 0.0 && t2 < 1.0) ts[nt++] = t2;
            }
        }
        else if (Math.Abs(qB) > 1e-14)
        {
            double t1 = -c / qB;
            if (t1 > 0.0 && t1 < 1.0) ts[nt++] = t1;
        }

        double edgeMax = 0.0;
        double edgeT = 0.0;
        for (int k = 0; k < nt; k++)
        {
            double t = ts[k];
            double raw = p1 + (t * (c + (t * (b + (t * a)))));
            double diff = Math.Abs(Math.Clamp(raw, lMin, lMax) - Math.Clamp(raw, rMin, rMax));
            if (diff > edgeMax)
            {
                edgeMax = diff;
                edgeT = t;
            }
        }

        if (edgeMax > 1e-12)
        {
            jumpEdgeCount++;
            if (edgeMax > worstJump)
            {
                worstJump = edgeMax;
                worstKind = kind;
                worstX = ix;
                worstY = iy;
                worstT = edgeT;
            }
        }
    }

    private static int Wrap(int index, int length)
    {
        int r = index % length;
        return r < 0 ? r + length : r;
    }
}

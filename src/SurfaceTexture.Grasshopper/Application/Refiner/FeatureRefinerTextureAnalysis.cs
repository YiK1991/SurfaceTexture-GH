using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Texture analysis, dominant chart selection and threshold discovery.</summary>
internal static class FeatureRefinerTextureAnalysis
{
    /// <summary>Counts one R4a query against its own chart, so the curved subjects report per-axis query counts.</summary>
    internal static void CountAxisQuery(FeatureLocalizationResult result, int axis)
    {
        result.IndexQueries++;
        if (axis == 0)
        {
            result.IndexQueriesXy++;
        }
        else if (axis == 1)
        {
            result.IndexQueriesXz++;
        }
        else
        {
            result.IndexQueriesYz++;
        }
    }

    /// <summary>
    /// True when the production blend at one location gives this chart the strictly largest |n|^4 weight. A tie has
    /// no dominant chart, so a texel is never attributed to a guessed one.
    /// </summary>
    internal static bool IsDominantChart(SpatialProjectionCoordinates coordinates, int axis)
    {
        double weight = FeatureRefinerDemandEvaluator.AxisWeight(coordinates, axis);
        return weight > FeatureRefinerDemandEvaluator.AxisWeight(coordinates, (axis + 1) % 3) &&
            weight > FeatureRefinerDemandEvaluator.AxisWeight(coordinates, (axis + 2) % 3);
    }

    /// <summary>
    /// The sign of one chart's placement-local mirror component: the directed-mirror branch TryProject applies to
    /// that chart. Returns false only when the placement-local normal cannot be formed.
    /// </summary>
    internal static bool TryAxialMirrorSign(
        SpatialProjectionPlacement placement,
        int axis,
        Vector3d normal,
        out int mirrorSign)
    {
        mirrorSign = 0;
        if (!SpatialProjection.TryWorldToLocalNormal(
                placement, normal.X, normal.Y, normal.Z,
                out double localX, out double localY, out double localZ))
        {
            return false;
        }

        double component = axis == 0 ? localZ : axis == 1 ? localY : localX;
        mirrorSign = component >= 0.0 ? 1 : -1;
        return true;
    }

    /// <summary>
    /// Resolves one corner's single planar chart: exactly one placement chart weight is one (the other two are then
    /// zero), and the corner normal's placement-local sign on that chart's mirrored axis gives the constant mirror
    /// branch. Returns false for any blended corner.
    /// </summary>
    internal static bool TryResolvePlanarCorner(
        SpatialProjectionPlacement placement,
        SpatialProjectionCoordinates corner,
        Vector3d normal,
        out int chart,
        out int mirrorSign)
    {
        chart = corner.Wz == 1.0 ? 0 : corner.Wy == 1.0 ? 1 : corner.Wx == 1.0 ? 2 : -1;
        mirrorSign = 0;
        return chart >= 0 && TryAxialMirrorSign(placement, chart, normal, out mirrorSign);
    }

    internal static bool TrySamplePoint(
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        Point3d position,
        Vector3d normal,
        out double sample)
    {
        if (!SpatialProjection.TryProject(
                placement,
                position.X,
                position.Y,
                position.Z,
                normal.X,
                normal.Y,
                normal.Z,
                out SpatialProjectionCoordinates coords))
        {
            sample = 0.0;
            return false;
        }

        return processedField.TrySample(coords, out sample);
    }

    internal static void AnalyzeTexture(
        TextureField tex,
        out double activeAreaFraction,
        out double[] contourThresholds)
    {
        int w = tex.Width;
        int h = tex.Height;
        var hist = new int[256];
        int total = w * h;
        if (total == 0)
        {
            activeAreaFraction = 1.0;
            contourThresholds = Array.Empty<double>();
            return;
        }

        // Local gradient & Laplacian energy histograms discover narrow grooves, local ridges/troughs,
        // and sharp corners independently of global pixel area, while suppressing false contour rings
        // on purely continuous smooth reliefs.
        int stepX = Math.Max(1, w / 512);
        int stepY = Math.Max(1, h / 512);
        const int FineBins = 64;
        var edgeEnergy = new double[FineBins];
        var rimEnergy = new double[FineBins];
        double totalEdgeEnergy = 0.0;
        double totalRimEnergy = 0.0;
        int sampledCount = 0;
        int strongFeatureSamples = 0;
        int gentleSlopeSamples = 0;
        double invW = 1.0 / w;
        double invH = 1.0 / h;

        for (int y = 0; y < h; y += stepY)
        {
            double v = (y + 0.5) * invH;
            double vm = (y - 0.5) * invH;
            double vp = (y + 1.5) * invH;
            for (int x = 0; x < w; x += stepX)
            {
                double u = (x + 0.5) * invW;
                double val = tex.SampleRepeat(u, v);
                int bin = (int)Math.Clamp(Math.Round(val * 255.0), 0.0, 255.0);
                hist[bin]++;
                sampledCount++;

                double sl = tex.SampleRepeat((x - 0.5) * invW, v);
                double sr = tex.SampleRepeat((x + 1.5) * invW, v);
                double su = tex.SampleRepeat(u, vm);
                double sd = tex.SampleRepeat(u, vp);

                double gx = Math.Max(Math.Abs(sr - val), Math.Abs(val - sl));
                double gy = Math.Max(Math.Abs(sd - val), Math.Abs(val - su));
                double grad = Math.Max(gx, gy);
                double lap = val - (0.25 * (sl + sr + su + sd));
                double absLap = Math.Abs(lap);
                double localMin = Math.Min(val, Math.Min(Math.Min(sl, sr), Math.Min(su, sd)));
                double localMax = Math.Max(val, Math.Max(Math.Max(sl, sr), Math.Max(su, sd)));
                double localContrast = localMax - localMin;

                if (grad >= 0.10 || absLap >= 0.08)
                {
                    strongFeatureSamples++;
                }
                else if (grad > 0.004)
                {
                    gentleSlopeSamples++;
                }

                if (grad >= 0.12)
                {
                    int eb = Math.Clamp((int)Math.Floor(val * FineBins), 0, FineBins - 1);
                    edgeEnergy[eb] += grad;
                    totalEdgeEnergy += grad;
                }

                if (absLap >= 0.075 && localContrast >= 0.14)
                {
                    double loRim = Math.Clamp(localMin + (0.04 * localContrast), 0.02, 0.98);
                    double hiRim = Math.Clamp(localMax - (0.04 * localContrast), 0.02, 0.98);
                    int bLo = Math.Clamp((int)Math.Floor(loRim * FineBins), 0, FineBins - 1);
                    int bHi = Math.Clamp((int)Math.Floor(hiRim * FineBins), 0, FineBins - 1);
                    rimEnergy[bLo] += absLap;
                    rimEnergy[bHi] += absLap;
                    totalRimEnergy += 2.0 * absLap;
                }
            }
        }

        int blockSize = Math.Max(2, Math.Min(4, Math.Min(w, h)));
        // Ceiling division keeps the last partial column and row inside the active-area estimate;
        // the clamped UV range below makes the final block stop exactly at 1.0.
        int bxCount = Math.Max(1, (w + blockSize - 1) / blockSize);
        int byCount = Math.Max(1, (h + blockSize - 1) / blockSize);
        int activeBlocks = 0;
        for (int by = 0; by < byCount; by++)
        {
            double minV = (double)(by * blockSize) / h;
            double maxV = (double)Math.Min(h, (by + 1) * blockSize) / h;
            for (int bx = 0; bx < bxCount; bx++)
            {
                double minU = (double)(bx * blockSize) / w;
                double maxU = (double)Math.Min(w, (bx + 1) * blockSize) / w;
                tex.SampleRepeatRange(minU, maxU, minV, maxV, out double minS, out double maxS);
                if (maxS - minS > 0.015)
                {
                    activeBlocks++;
                }
            }
        }

        activeAreaFraction = Math.Clamp((double)activeBlocks / (bxCount * byCount), 0.05, 1.0);

        if (strongFeatureSamples == 0)
        {
            contourThresholds = Array.Empty<double>();
            return;
        }

        // Identify major flat plateaus (>= 2.5% pixels in a 5-bin cluster) across binary AND multi-level stepped textures.
        var thresholds = new List<double>(6);
        var suppressed = new bool[256];
        int floorCount = SumHist(hist, 0, 5);
        int ceilCount = SumHist(hist, 250, 255);
        if (sampledCount > 0 && (double)floorCount / sampledCount >= 0.025 && (double)floorCount / sampledCount < 0.96)
        {
            thresholds.Add(0.025);
            for (int i = 0; i <= 14; i++)
            {
                suppressed[i] = true;
            }
        }

        if (sampledCount > 0 && (double)ceilCount / sampledCount >= 0.025 && (double)ceilCount / sampledCount < 0.96)
        {
            thresholds.Add(0.975);
            for (int i = 241; i <= 255; i++)
            {
                suppressed[i] = true;
            }
        }

        // Collect up to 4 distinct interior plateau peaks (e.g. multi-level terraces or mid-gray background).
        for (int pIdx = 0; pIdx < 4 && thresholds.Count < 6; pIdx++)
        {
            int bestBin = -1;
            int bestSum = 0;
            for (int b = 10; b <= 245; b++)
            {
                if (suppressed[b])
                {
                    continue;
                }

                int s = SumHist(hist, b - 2, b + 2);
                if (s > bestSum)
                {
                    bestSum = s;
                    bestBin = b;
                }
            }

            if (bestBin < 0 || sampledCount == 0 || (double)bestSum / sampledCount < 0.03)
            {
                break;
            }

            double peak = bestBin / 255.0;
            AddUniqueThreshold(thresholds, Math.Max(0.04, peak - 0.025));
            AddUniqueThreshold(thresholds, Math.Min(0.96, peak + 0.025));

            int loSupp = Math.Max(0, bestBin - 14);
            int hiSupp = Math.Min(255, bestBin + 14);
            for (int i = loSupp; i <= hiSupp; i++)
            {
                suppressed[i] = true;
            }
        }

        // Discover narrow grooves, local ridges/troughs, and localized steep reliefs driven by
        // local gradient & curvature energy without imposing fixed global thresholds on smooth slopes.
        bool hasLocalizedSharpFeatures = strongFeatureSamples > 0 &&
            (thresholds.Count > 0 || strongFeatureSamples >= Math.Max(4, gentleSlopeSamples / 10));
        if (hasLocalizedSharpFeatures && (totalRimEnergy > 0.0 || totalEdgeEnergy > 0.0))
        {
            var combined = new double[FineBins];
            double peakCombined = 0.0;
            for (int b = 0; b < FineBins; b++)
            {
                double v = (totalRimEnergy > 0.0 ? rimEnergy[b] / totalRimEnergy : 0.0) +
                           (totalEdgeEnergy > 0.0 ? edgeEnergy[b] / totalEdgeEnergy : 0.0);
                combined[b] = v;
                if (v > peakCombined)
                {
                    peakCombined = v;
                }
            }

            var usedBin = new bool[FineBins];
            for (int pick = 0; pick < 4 && thresholds.Count < 6 && peakCombined > 0.0; pick++)
            {
                int bestB = -1;
                double bestVal = 0.0;
                for (int b = 0; b < FineBins; b++)
                {
                    if (!usedBin[b] && combined[b] > bestVal)
                    {
                        bestVal = combined[b];
                        bestB = b;
                    }
                }

                if (bestB < 0 || bestVal < peakCombined * 0.12)
                {
                    break;
                }

                double level = Math.Clamp((bestB + 0.5) / FineBins, 0.02, 0.98);
                AddUniqueThreshold(thresholds, level);
                for (int b = Math.Max(0, bestB - 3); b <= Math.Min(FineBins - 1, bestB + 3); b++)
                {
                    usedBin[b] = true;
                }
            }
        }

        // A texture with no strong multi-modal contour still needs plateau/rim alignment: fall back to fixed
        // 0.12/0.50/0.88 levels, and give a single detected level its opposite partner plus the mid level.
        if (thresholds.Count == 0)
        {
            AddUniqueThreshold(thresholds, 0.12);
            AddUniqueThreshold(thresholds, 0.50);
            AddUniqueThreshold(thresholds, 0.88);
        }
        else if (thresholds.Count == 1)
        {
            AddUniqueThreshold(thresholds, thresholds[0] < 0.5 ? 0.88 : 0.12);
            AddUniqueThreshold(thresholds, 0.50);
        }

        if (thresholds.Count > 6)
        {
            thresholds.RemoveRange(6, thresholds.Count - 6);
        }

        contourThresholds = thresholds.ToArray();
    }

    internal static int SumHist(int[] hist, int lo, int hi)
    {
        lo = Math.Max(0, lo);
        hi = Math.Min(255, hi);
        int sum = 0;
        for (int i = lo; i <= hi; i++)
        {
            sum += hist[i];
        }

        return sum;
    }

    internal static void AddUniqueThreshold(List<double> thresholds, double candidate)
    {
        for (int i = 0; i < thresholds.Count; i++)
        {
            if (Math.Abs(thresholds[i] - candidate) < 0.06)
            {
                return;
            }
        }

        thresholds.Add(candidate);
    }
}

using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Half-space clipping and normal sign transition resolution for barycentric coverage.</summary>
internal static class DisplaceTriangleBoundClip
{
    internal static bool Clip(DisplaceTriangleBoundSolver.BoundState s, 
            DisplaceQuality.CoveragePoint[] input,
            int inputCount,
            DisplaceQuality.CoveragePoint[] output,
            int coordinate,
            double boundary,
            bool keepGreater,
            SpatialProjectionBranchSigns branch,
            out int outputCount)
        {
            outputCount = 0;
            if (inputCount <= 0)
            {
                return true;
            }

            int constrainedNormalCount = coordinate < 3 ? coordinate : 3;
            for (int component = 0; component < constrainedNormalCount; component++)
            {
                double minimum = double.PositiveInfinity;
                double maximum = double.NegativeInfinity;
                for (int index = 0; index < inputCount; index++)
                {
                    double value = DisplaceTriangleBoundSolver.ClipCoordinateValue(input[index], component);
                    minimum = Math.Min(minimum, value);
                    maximum = Math.Max(maximum, value);
                }

                if (minimum < 0.0 && maximum > 0.0)
                {
                    s.LocalFailure = "NormalSignBranchNotSeparated";
                    return false;
                }

                s.NormalBranches[component] = maximum < 0.0 || (maximum == 0.0 && minimum < 0.0)
                    ? -1
                    : 1;
            }

            int count = 0;
            bool RemapCoverage(ref DisplaceQuality.CoveragePoint point)
            {
                double normalLength = point.RawNormal.Length;
                if (!double.IsFinite(normalLength) || normalLength <= 0.0)
                {
                    s.LocalFailure = "CoverageBranchProjectionFailed";
                    return false;
                }

                Vector3d unitNormal = point.RawNormal / normalLength;
                if (!DisplaceTriangleBoundSolver.TryCoverageCoordinates(s, point.MappingPoint, unitNormal, point.Coordinates, branch,
                        out SpatialProjectionCoordinates coverage))
                {
                    return false;
                }

                point = point.WithCoverageCoordinates(coverage);
                return true;
            }

            bool Append(DisplaceQuality.CoveragePoint point)
            {
                if (!RemapCoverage(ref point))
                {
                    return false;
                }

                if (count > 0)
                {
                    DisplaceQuality.CoveragePoint previous = output[count - 1];
                    if (previous.LambdaA == point.LambdaA &&
                        previous.LambdaB == point.LambdaB &&
                        previous.LambdaC == point.LambdaC)
                    {
                        return true;
                    }
                }

                if (count >= output.Length)
                {
                    s.LocalFailure = "CoveragePolygonOverflow";
                    return false;
                }

                output[count++] = point;
                return true;
            }

            bool IsInsideSelectedRegion(DisplaceQuality.CoveragePoint point)
            {
                double value = DisplaceTriangleBoundSolver.ClipCoordinateValue(point, coordinate);
                bool inside = coordinate < 3 && !keepGreater
                    ? value < boundary
                    : keepGreater ? value >= boundary : value <= boundary;
                for (int component = 0; inside && component < constrainedNormalCount; component++)
                {
                    double normalValue = DisplaceTriangleBoundSolver.ClipCoordinateValue(point, component);
                    inside = s.NormalBranches[component] < 0
                        ? normalValue <= 0.0
                        : normalValue >= 0.0;
                }

                return inside;
            }

            static string D(double value) =>
                value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

            string IntersectionFailureDetail(
                string tryMakeCall,
                DisplaceQuality.CoveragePoint first,
                DisplaceQuality.CoveragePoint second,
                double selectedAmount,
                double denominator,
                bool firstInside,
                bool secondInside)
            {
                double lambdaA = first.LambdaA + ((second.LambdaA - first.LambdaA) * selectedAmount);
                double lambdaB = first.LambdaB + ((second.LambdaB - first.LambdaB) * selectedAmount);
                double lambdaC = first.LambdaC + ((second.LambdaC - first.LambdaC) * selectedAmount);
                Vector3d rawNormalAtAttempt =
                    (lambdaA * s.NormalA) + (lambdaB * s.NormalB) + (lambdaC * s.NormalC);
                double rawNormalLength = rawNormalAtAttempt.Length;
                string unitNormalAtAttempt = DisplaceFacetMetrics.IsFinite(rawNormalAtAttempt) &&
                    double.IsFinite(rawNormalLength) && rawNormalLength > 0.0
                    ? $"({D(rawNormalAtAttempt.X / rawNormalLength)},{D(rawNormalAtAttempt.Y / rawNormalLength)},{D(rawNormalAtAttempt.Z / rawNormalLength)})"
                    : "UNRESOLVABLE";
                var signBranches = new List<string>(constrainedNormalCount);
                for (int component = 0; component < constrainedNormalCount; component++)
                {
                    double firstValue = DisplaceTriangleBoundSolver.ClipCoordinateValue(first, component);
                    double secondValue = DisplaceTriangleBoundSolver.ClipCoordinateValue(second, component);
                    signBranches.Add(
                        $"{component}:branch={s.NormalBranches[component]},firstNegative={firstValue < 0.0},secondNegative={secondValue < 0.0}");
                }

                return FormattableString.Invariant(
                    $"CoveragePolygonIntersectionFailed[{tryMakeCall}];coordinate={coordinate};boundary={D(boundary)};keepGreater={keepGreater};firstInside={firstInside};secondInside={secondInside};firstValue={D(DisplaceTriangleBoundSolver.ClipCoordinateValue(first, coordinate))};secondValue={D(DisplaceTriangleBoundSolver.ClipCoordinateValue(second, coordinate))};denominator={D(denominator)};selectedAmount={D(selectedAmount)};firstLambda=({D(first.LambdaA)},{D(first.LambdaB)},{D(first.LambdaC)});secondLambda=({D(second.LambdaA)},{D(second.LambdaB)},{D(second.LambdaC)});attemptLambda=({D(lambdaA)},{D(lambdaB)},{D(lambdaC)});firstRawNormal=({D(first.RawNormal.X)},{D(first.RawNormal.Y)},{D(first.RawNormal.Z)});secondRawNormal=({D(second.RawNormal.X)},{D(second.RawNormal.Y)},{D(second.RawNormal.Z)});attemptRawNormal=({D(rawNormalAtAttempt.X)},{D(rawNormalAtAttempt.Y)},{D(rawNormalAtAttempt.Z)});attemptUnitNormal={unitNormalAtAttempt};normalSignBranches={string.Join("|", signBranches)}");
            }

            bool TryResolveNormalSignTransition(
                DisplaceQuality.CoveragePoint firstEdgePoint,
                DisplaceQuality.CoveragePoint secondEdgePoint,
                out DisplaceQuality.CoveragePoint intersection)
            {
                intersection = default;
                bool hasNormalSignTransition = false;
                for (int component = 0; component < constrainedNormalCount; component++)
                {
                    double firstNormal = DisplaceTriangleBoundSolver.ClipCoordinateValue(firstEdgePoint, component);
                    double secondNormal = DisplaceTriangleBoundSolver.ClipCoordinateValue(secondEdgePoint, component);
                    bool firstNormalInside = s.NormalBranches[component] < 0
                        ? firstNormal <= 0.0
                        : firstNormal >= 0.0;
                    bool secondNormalInside = s.NormalBranches[component] < 0
                        ? secondNormal <= 0.0
                        : secondNormal >= 0.0;
                    if (firstNormalInside != secondNormalInside)
                    {
                        hasNormalSignTransition = true;
                    }
                }

                // A selected-coordinate plane cannot locate this crossing: the whole inside predicate
                // changed across a normal-sign branch. Resolve only that observed transition, with a
                // canonical barycentric endpoint order so a reversed edge traversal follows the same
                // arithmetic and returns a point on the facet edge.
                int order = firstEdgePoint.LambdaA.CompareTo(secondEdgePoint.LambdaA);
                if (order == 0)
                {
                    order = firstEdgePoint.LambdaB.CompareTo(secondEdgePoint.LambdaB);
                }

                if (order == 0)
                {
                    order = firstEdgePoint.LambdaC.CompareTo(secondEdgePoint.LambdaC);
                }

                DisplaceQuality.CoveragePoint first = order <= 0 ? firstEdgePoint : secondEdgePoint;
                DisplaceQuality.CoveragePoint second = order <= 0 ? secondEdgePoint : firstEdgePoint;
                bool firstInside = IsInsideSelectedRegion(first);
                bool secondInside = IsInsideSelectedRegion(second);
                if (!hasNormalSignTransition || firstInside == secondInside)
                {
                    s.LocalFailure = "NormalSignIntersectionNotResolvable";
                    return false;
                }

                double lowAmount = 0.0;
                double highAmount = 1.0;
                DisplaceQuality.CoveragePoint insidePoint = firstInside ? first : second;
                for (int iteration = 0; iteration < 64; iteration++)
                {
                    double middleAmount = lowAmount + ((highAmount - lowAmount) * 0.5);
                    if (middleAmount == lowAmount || middleAmount == highAmount)
                    {
                        break;
                    }

                    if (!DisplaceTriangleBoundSolver.TryMake(s, 
                        first.LambdaA + ((second.LambdaA - first.LambdaA) * middleAmount),
                        first.LambdaB + ((second.LambdaB - first.LambdaB) * middleAmount),
                        first.LambdaC + ((second.LambdaC - first.LambdaC) * middleAmount),
                        branch,
                        out DisplaceQuality.CoveragePoint middlePoint))
                    {
                        s.LocalFailure = IntersectionFailureDetail(
                            "coincidentNormalSignBisectionMidpoint", first, second, middleAmount,
                            0.0, firstInside, secondInside);
                        return false;
                    }

                    bool middleInside = IsInsideSelectedRegion(middlePoint);
                    if (middleInside == firstInside)
                    {
                        lowAmount = middleAmount;
                    }
                    else
                    {
                        highAmount = middleAmount;
                    }

                    if (middleInside)
                    {
                        insidePoint = middlePoint;
                    }
                }

                double intersectionParameterWidth = highAmount - lowAmount;
                if (!double.IsFinite(intersectionParameterWidth) ||
                    intersectionParameterWidth > 2.0 * 1.1102230246251565e-16)
                {
                    s.LocalFailure = "NormalSignIntersectionNotResolvable";
                    return false;
                }

                intersection = insidePoint;
                return true;
            }

            DisplaceQuality.CoveragePoint current = input[inputCount - 1];
            double currentValue = DisplaceTriangleBoundSolver.ClipCoordinateValue(current, coordinate);
            bool currentInside = IsInsideSelectedRegion(current);
            for (int index = 0; index < inputCount; index++)
            {
                DisplaceQuality.CoveragePoint next = input[index];
                double nextValue = DisplaceTriangleBoundSolver.ClipCoordinateValue(next, coordinate);
                bool nextInside = IsInsideSelectedRegion(next);
                if (currentInside && nextInside)
                {
                    if (!Append(next))
                    {
                        outputCount = count;
                        return false;
                    }
                }
                else if (currentInside && !nextInside || !currentInside && nextInside)
                {
                    double denominator = nextValue - currentValue;
                    DisplaceQuality.CoveragePoint intersection;
                    if (denominator == 0.0)
                    {
                        if (!TryResolveNormalSignTransition(current, next, out intersection))
                        {
                            outputCount = count;
                            return false;
                        }
                    }
                    else
                    {
                        double amount = (boundary - currentValue) / denominator;
                        if (!double.IsFinite(amount))
                        {
                            s.LocalFailure ??= IntersectionFailureDetail(
                                "clipBoundaryAmountNonFinite", current, next, amount, denominator,
                                currentInside, nextInside);
                            outputCount = count;
                            return false;
                        }

                        bool TryAt(double selectedAmount, out DisplaceQuality.CoveragePoint point) => DisplaceTriangleBoundSolver.TryMake(s, 
                            current.LambdaA + ((next.LambdaA - current.LambdaA) * selectedAmount),
                            current.LambdaB + ((next.LambdaB - current.LambdaB) * selectedAmount),
                            current.LambdaC + ((next.LambdaC - current.LambdaC) * selectedAmount),
                            branch,
                            out point);

                        if (amount < 0.0 || amount > 1.0)
                        {
                            // The selected-coordinate plane does not cross this segment. The observed
                            // inside/outside change can still be real because a normal-sign branch changes;
                            // never extrapolate barycentric weights to manufacture that intersection.
                            if (!TryResolveNormalSignTransition(current, next, out intersection))
                            {
                                outputCount = count;
                                return false;
                            }
                        }
                        else if (!TryAt(amount, out DisplaceQuality.CoveragePoint atBoundary))
                        {
                            s.LocalFailure ??= IntersectionFailureDetail(
                                "clipBoundaryIntersection", current, next, amount, denominator,
                                currentInside, nextInside);
                            outputCount = count;
                            return false;
                        }
                        else
                        {
                            if (IsInsideSelectedRegion(atBoundary))
                            {
                                intersection = atBoundary;
                            }
                            else
                            {
                                double outsideAmount = amount;
                                double insideAmount = nextInside ? 1.0 : 0.0;
                                DisplaceQuality.CoveragePoint insidePoint = nextInside ? next : current;
                                if (!IsInsideSelectedRegion(insidePoint))
                                {
                                    s.LocalFailure = "NormalSignIntersectionNotResolvable";
                                    outputCount = count;
                                    return false;
                                }

                                for (int iteration = 0; iteration < 64; iteration++)
                                {
                                    double middleAmount = outsideAmount +
                                        ((insideAmount - outsideAmount) * 0.5);
                                    if (middleAmount == outsideAmount || middleAmount == insideAmount)
                                    {
                                        break;
                                    }

                                    if (!TryAt(middleAmount, out DisplaceQuality.CoveragePoint middlePoint))
                                    {
                                        s.LocalFailure ??= IntersectionFailureDetail(
                                            "clipNormalSignBisectionMidpoint", current, next, middleAmount,
                                            denominator, currentInside, nextInside);
                                        outputCount = count;
                                        return false;
                                    }

                                    if (IsInsideSelectedRegion(middlePoint))
                                    {
                                        insideAmount = middleAmount;
                                        insidePoint = middlePoint;
                                    }
                                    else
                                    {
                                        outsideAmount = middleAmount;
                                    }
                                }

                                double intersectionParameterWidth = Math.Abs(insideAmount - outsideAmount);
                                if (!double.IsFinite(intersectionParameterWidth) ||
                                    intersectionParameterWidth > 2.0 * 1.1102230246251565e-16)
                                {
                                    s.LocalFailure = "NormalSignIntersectionNotResolvable";
                                    outputCount = count;
                                    return false;
                                }

                                intersection = insidePoint;
                            }
                        }
                    }

                    if (!Append(intersection))
                    {
                        outputCount = count;
                        return false;
                    }

                    if (!currentInside && nextInside && !Append(next))
                    {
                        outputCount = count;
                        return false;
                    }
                }

                current = next;
                currentValue = nextValue;
                currentInside = nextInside;
            }

            if (count > 1)
            {
                DisplaceQuality.CoveragePoint first = output[0];
                DisplaceQuality.CoveragePoint last = output[count - 1];
                if (first.LambdaA == last.LambdaA && first.LambdaB == last.LambdaB &&
                    first.LambdaC == last.LambdaC)
                {
                    count--;
                }
            }

            outputCount = count;
            return true;
        }
}

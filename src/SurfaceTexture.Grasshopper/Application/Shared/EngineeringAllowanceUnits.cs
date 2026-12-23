using System;
using Rhino;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Shared physical engineering precision and Rhino model-unit conversion owner (Doc 53 §8.4 / P1-05).
/// Converts millimeter-denominated engineering approximation allowances into active Rhino model units
/// without coupling any geometry family pilot to <see cref="PlanarDemandWholePilot"/>.
/// </summary>
internal static class EngineeringAllowanceUnits
{
    /// <summary>
    /// Default candidate engineering approximation allowance in millimeters (0.10 mm).
    /// </summary>
    internal const double DefaultAllowanceMm = 0.1;

    /// <summary>
    /// Converts the default 0.10 mm engineering allowance into <paramref name="modelUnits"/>.
    /// </summary>
    /// <param name="modelUnits">Active Rhino document unit system.</param>
    /// <param name="allowanceModelUnits">Converted positive finite allowance in model units, or 0.0 on failure.</param>
    /// <returns><see langword="true"/> when conversion yields a finite strictly positive model-unit allowance.</returns>
    internal static bool TryConvertToModelUnits(
        UnitSystem modelUnits,
        out double allowanceModelUnits) =>
        TryConvertToModelUnits(modelUnits, DefaultAllowanceMm, out allowanceModelUnits);

    /// <summary>
    /// Converts a positive finite millimeter engineering allowance into <paramref name="modelUnits"/>.
    /// </summary>
    /// <param name="modelUnits">Active Rhino document unit system.</param>
    /// <param name="engineeringAllowanceMm">Requested engineering allowance in millimeters.</param>
    /// <param name="allowanceModelUnits">Converted positive finite allowance in model units, or 0.0 on failure.</param>
    /// <returns><see langword="true"/> when both inputs and converted model-unit allowance are finite and strictly positive.</returns>
    internal static bool TryConvertToModelUnits(
        UnitSystem modelUnits,
        double engineeringAllowanceMm,
        out double allowanceModelUnits)
    {
        allowanceModelUnits = 0.0;
        if (!double.IsFinite(engineeringAllowanceMm) || !(engineeringAllowanceMm > 0.0))
        {
            return false;
        }

        return TryGetMillimetersToModelScale(modelUnits, out double scale) &&
               TryApplyScale(engineeringAllowanceMm, scale, out allowanceModelUnits);
    }

    /// <summary>
    /// Resolves the exact multiplicative scale factor converting 1 millimeter into <paramref name="modelUnits"/>.
    /// Maps <see cref="UnitSystem.None"/> and <see cref="UnitSystem.Unset"/> to <c>1.0</c> and rejects
    /// <see cref="UnitSystem.CustomUnits"/> or undefined unit enum values.
    /// </summary>
    /// <param name="modelUnits">Target Rhino model unit system.</param>
    /// <param name="millimetersToModelScale">Resolved positive finite scale factor, or 0.0 on failure.</param>
    /// <returns><see langword="true"/> when a finite strictly positive unit scale is defined.</returns>
    internal static bool TryGetMillimetersToModelScale(
        UnitSystem modelUnits,
        out double millimetersToModelScale)
    {
        millimetersToModelScale = 0.0;
        if (modelUnits == UnitSystem.CustomUnits)
        {
            return false;
        }

        double scale = modelUnits switch
        {
            UnitSystem.None or UnitSystem.Unset => 1.0,
            UnitSystem.Microns => 1_000.0,
            UnitSystem.Millimeters => 1.0,
            UnitSystem.Centimeters => 0.1,
            UnitSystem.Decimeters => 0.01,
            UnitSystem.Meters => 0.001,
            UnitSystem.Kilometers => 1e-6,
            UnitSystem.Microinches => 1_000_000.0 / 25.4,
            UnitSystem.Mils => 1_000.0 / 25.4,
            UnitSystem.Inches => 1.0 / 25.4,
            UnitSystem.Feet => 1.0 / 304.8,
            UnitSystem.Yards => 1.0 / 914.4,
            UnitSystem.Miles => 1.0 / 1_609_344.0,
            _ => Enum.IsDefined(typeof(UnitSystem), modelUnits)
                ? RhinoMath.UnitScale(UnitSystem.Millimeters, modelUnits)
                : double.NaN,
        };

        if (!double.IsFinite(scale) || !(scale > 0.0))
        {
            return false;
        }

        millimetersToModelScale = scale;
        return true;
    }

    /// <summary>
    /// Multiplies a millimeter engineering allowance by a pre-resolved unit scale factor, rejecting
    /// non-positive, non-finite, overflowing, or subnormal-underflowing results.
    /// </summary>
    /// <param name="engineeringAllowanceMm">Requested engineering allowance in millimeters.</param>
    /// <param name="millimetersToModelScale">Scale factor from millimeters to model units.</param>
    /// <param name="allowanceModelUnits">Converted positive finite allowance in model units, or 0.0 on failure.</param>
    /// <returns><see langword="true"/> when the scaled allowance is finite and strictly greater than zero.</returns>
    internal static bool TryApplyScale(
        double engineeringAllowanceMm,
        double millimetersToModelScale,
        out double allowanceModelUnits)
    {
        allowanceModelUnits = 0.0;
        if (!double.IsFinite(engineeringAllowanceMm) || !(engineeringAllowanceMm > 0.0) ||
            !double.IsFinite(millimetersToModelScale) || !(millimetersToModelScale > 0.0))
        {
            return false;
        }

        double converted = engineeringAllowanceMm * millimetersToModelScale;
        if (!double.IsFinite(converted) || !(converted > 0.0))
        {
            return false;
        }

        allowanceModelUnits = converted;
        return true;
    }
}

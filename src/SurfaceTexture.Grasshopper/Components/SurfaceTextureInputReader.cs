using System;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Components;

internal readonly struct NumberRead
{
    internal NumberRead(bool present, double value, bool rejected) { Present = present; Value = value; Rejected = rejected; }
    internal bool Present { get; }
    internal double Value { get; }
    internal bool Rejected { get; }
}

internal readonly struct BooleanRead
{
    internal BooleanRead(bool present, bool value, bool rejected) { Present = present; Value = value; Rejected = rejected; }
    internal bool Present { get; }
    internal bool Value { get; }
    internal bool Rejected { get; }
}

internal readonly struct PlaneRead
{
    internal PlaneRead(bool present, Plane value, bool rejected) { Present = present; Value = value; Rejected = rejected; }
    internal bool Present { get; }
    internal Plane Value { get; }
    internal bool Rejected { get; }
}

/// <summary>Typed input reading, tuple validation and derived period resolution for <see cref="SurfaceTextureComponent"/>.</summary>
internal static class SurfaceTextureInputReader
{
    internal static GeometryItemInput? ReadGeometry(GH_Component owner, IGH_DataAccess DA, int geometryIndex)
    {
        IGH_GeometricGoo? goo = null;
        if (!DA.GetData(geometryIndex, ref goo) || goo is null) return null;
        return new GeometryItemInput(owner, goo, new GeometryItemIdentity(DA.ParameterTargetPath(geometryIndex), DA.ParameterTargetIndex(geometryIndex)));
    }

    internal static TextureSource? ReadTexture(IGH_DataAccess DA, int textureIndex)
    {
        IGH_Goo? goo = null;
        if (!DA.GetData(textureIndex, ref goo)) return null;
        return goo is TextureSourceGoo source ? source.Value : null;
    }

    internal static PlaneRead ReadPlane(GH_Component owner, IGH_DataAccess DA, int index)
    {
        var value = Plane.WorldXY;
        if (DA.GetData(index, ref value)) return new PlaneRead(true, value, false);
        return owner.Params.Input[index].SourceCount > 0 ? new PlaneRead(false, Plane.WorldXY, true) : new PlaneRead(false, Plane.WorldXY, false);
    }

    internal static NumberRead ReadNumber(GH_Component owner, IGH_DataAccess DA, int index)
    {
        var parameter = owner.Params.Input[index];
        if (parameter.SourceCount == 0 && ((Param_Number)parameter).PersistentData.DataCount == 0) return new NumberRead(false, 0.0, false);
        var value = 0.0;
        if (DA.GetData(index, ref value)) return new NumberRead(true, value, false);
        return parameter.SourceCount > 0 ? new NumberRead(false, 0.0, true) : new NumberRead(false, 0.0, false);
    }

    internal static BooleanRead ReadBoolean(GH_Component owner, IGH_DataAccess DA, int index)
    {
        var value = false;
        if (DA.GetData(index, ref value)) return new BooleanRead(true, value, false);
        return owner.Params.Input[index].SourceCount > 0 ? new BooleanRead(false, false, true) : new BooleanRead(false, false, false);
    }

    internal static string? DescribeCurrentTupleFailure(GH_Component owner)
    {
        for (var index = 0; index < owner.Params.Input.Count; index++)
        {
            var parameter = owner.Params.Input[index];
            if (!HasOneOptionalScalarItem(parameter))
            {
                var structure = parameter.VolatileData;
                var cause = parameter.SourceCount > 0 && structure.DataCount == 0
                    ? "is connected but has no current item"
                    : structure.DataCount > 1 || structure.PathCount > 1
                        ? $"contains {structure.DataCount} items across {structure.PathCount} paths"
                        : "contains invalid or residual data";
                return $"Input '{parameter.Name}' {cause}.";
            }
        }
        return null;
    }

    private static bool HasOneOptionalScalarItem(IGH_Param parameter)
    {
        if (parameter.Access != GH_ParamAccess.item)
        {
            return false;
        }

        var structure = parameter.VolatileData;
        if (structure.DataCount == 0 && parameter.SourceCount == 0)
        {
            return parameter.Optional && structure.PathCount == 0;
        }

        if (structure.PathCount != 1 || structure.DataCount != 1)
        {
            return false;
        }

        var path = structure.Paths[0];
        if (structure.get_Branch(path) is not System.Collections.IList branch || branch.Count != 1 ||
            branch[0] is not IGH_Goo goo)
        {
            return false;
        }

        return goo.IsValid;
    }

    /// <summary>
    /// The per-round derived default length: the current legal undisplaced Geometry bounding box's largest
    /// world span in document model units. It reads the cheap Goo bounding box only and never creates a
    /// second Mesh.
    /// </summary>
    internal static bool TryDeriveLength(
        GeometryItemInput geometry,
        out double length,
        out GeometryPreparationFailure failure)
    {
        length = 0.0;
        var bounds = geometry.Geometry.Boundingbox;
        if (!bounds.IsValid)
        {
            failure = GeometryPreparationFailure.GeometryBoundsUnavailable;
            return false;
        }

        var dx = bounds.Max.X - bounds.Min.X;
        var dy = bounds.Max.Y - bounds.Min.Y;
        var dz = bounds.Max.Z - bounds.Min.Z;
        length = Math.Max(dx, Math.Max(dy, dz));
        if (!double.IsFinite(length) || length <= 0.0)
        {
            failure = GeometryPreparationFailure.GeometryBoundsDegenerate;
            return false;
        }

        failure = default;
        return true;
    }

    internal static bool IsPositiveFinite(double value) => double.IsFinite(value) && value > 0.0;

    internal static bool TryResolveTextureDimensions(TextureSource texture, out int width, out int height, out string? failureDetail, Action<TextureField>? onDecoded = null)
    {
        try
        {
            TextureField field = texture.ResolveCurrentField();
            width = field.Width; height = field.Height; onDecoded?.Invoke(field); failureDetail = null;
            return true;
        }
        catch (Exception exception)
        {
            width = 0;
            height = 0;
            failureDetail = exception.GetType().Name + ": " + exception.Message;
            return false;
        }
    }

    internal static (double SizeU, double SizeV) ResolvePeriods(
        bool sizeUPresent,
        double sizeU,
        bool sizeVPresent,
        double sizeV,
        int imageWidth,
        int imageHeight,
        double derivedLength)
    {
        if (sizeUPresent && sizeVPresent)
        {
            return (sizeU, sizeV);
        }

        if (imageWidth <= 0 || imageHeight <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(imageWidth), "Validated texture dimensions must be positive.");
        }

        if (!sizeUPresent && !sizeVPresent)
        {
            var derivedPeriod = derivedLength / SurfaceTextureComponent.DefaultSizeFraction;
            return (derivedPeriod, derivedPeriod * ((double)imageHeight / imageWidth));
        }

        return sizeUPresent
            ? (sizeU, sizeU * ((double)imageHeight / imageWidth))
            : (sizeV * ((double)imageWidth / imageHeight), sizeV);
    }

    internal static GeometryPreparationFailure FailureForBlock(DisplaceComputeBlock? block) => block switch
    {
        DisplaceComputeBlock.GeometryUnavailable => GeometryPreparationFailure.InputGeometryMissing,
        DisplaceComputeBlock.TextureUnavailable => GeometryPreparationFailure.InputTextureMissing,
        DisplaceComputeBlock.MappingUnavailable => GeometryPreparationFailure.ReadinessMappingUnavailable,
        DisplaceComputeBlock.TargetEdgeInvalid => GeometryPreparationFailure.ReadinessTargetEdgeInvalid,
        DisplaceComputeBlock.TargetEdgeWaiting => GeometryPreparationFailure.ReadinessTargetEdgeWaiting,
        DisplaceComputeBlock.HeightMissing => GeometryPreparationFailure.ReadinessHeightUnavailable,
        DisplaceComputeBlock.MappingTopologyChangeUnproven => GeometryPreparationFailure.ReadinessMappingTopologyUnproven,
        _ => GeometryPreparationFailure.ReadinessStateInconsistent
    };

}

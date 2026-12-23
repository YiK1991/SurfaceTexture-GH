using System;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Data;
using Grasshopper.Kernel.Types;
using Rhino;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

internal readonly struct GeometryItemIdentity
{
    private readonly GH_Path _path;

    internal GeometryItemIdentity(GH_Path path, int itemIndex)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (itemIndex < 0) throw new ArgumentOutOfRangeException(nameof(itemIndex), itemIndex, "Value cannot be negative.");

        _path = new GH_Path(path);
        ItemIndex = itemIndex;
    }

    internal int ItemIndex { get; }

    internal GH_Path CopyPath() => new(_path);
}

internal readonly record struct GeometryDocumentSettings(
    UnitSystem ModelUnits,
    double AbsoluteTolerance,
    double RelativeTolerance,
    double AngleToleranceRadians);

internal enum DuplicatedGeometryPayloadKind
{
    None,
    SurfaceBrep,
    Brep,
    Surface
}

internal sealed class GeometryItemInput
{
    internal GeometryItemInput(
        IGH_DocumentObject owner,
        IGH_GeometricGoo geometry,
        GeometryItemIdentity identity)
    {
        ArgumentNullException.ThrowIfNull(owner);
        ArgumentNullException.ThrowIfNull(geometry);

        Owner = owner;
        Geometry = geometry;
        Identity = identity;
    }

    internal IGH_DocumentObject Owner { get; }

    internal IGH_GeometricGoo Geometry { get; }

    internal GeometryItemIdentity Identity { get; }

    internal Brep? TryDuplicateBrep()
    {
        object? scriptVar = Geometry.DuplicateGeometry()?.ScriptVariable();
        if (scriptVar is Brep brep)
        {
            return brep;
        }

        if (scriptVar is IDisposable disposable)
        {
            disposable.Dispose();
        }

        return null;
    }

    internal DuplicatedGeometryPayloadKind TryDuplicateBrepOrSurface(out Brep? ownedBrep, out Surface? ownedSurface)
    {
        ownedBrep = null;
        ownedSurface = null;

        IGH_GeometricGoo? duplicateGeometry = Geometry.DuplicateGeometry();
        if (duplicateGeometry is GH_Surface surfaceGoo && surfaceGoo.Value is { } surfaceBrep)
        {
            if (!surfaceBrep.IsValid)
            {
                surfaceBrep.Dispose();
                return DuplicatedGeometryPayloadKind.None;
            }

            ownedBrep = surfaceBrep;
            return DuplicatedGeometryPayloadKind.SurfaceBrep;
        }

        object? scriptVar = duplicateGeometry?.ScriptVariable();
        switch (scriptVar)
        {
            case Brep brep:
                ownedBrep = brep;
                return DuplicatedGeometryPayloadKind.Brep;
            case Surface surface:
                ownedSurface = surface;
                return DuplicatedGeometryPayloadKind.Surface;
            default:
                if (scriptVar is IDisposable disposable)
                {
                    disposable.Dispose();
                }

                return DuplicatedGeometryPayloadKind.None;
        }
    }
}

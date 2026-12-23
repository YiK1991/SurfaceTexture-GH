using System;
using System.Collections.Generic;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal static class GeometryPreparation
{
    internal static IReadOnlyList<GeometryItemResult> Prepare(IReadOnlyList<GeometryItemInput> items)
    {
        ArgumentNullException.ThrowIfNull(items);

        var results = new List<GeometryItemResult>(items.Count);
        foreach (var item in items)
        {
            var outcome = GeometrySourcePreparer.Prepare(item);
            results.Add(outcome.Prepared is { } prepared
                ? GeometryItemResult.Succeeded(prepared)
                : GeometryItemResult.Failed(item.Identity, outcome.Failure!.Value));
        }

        return results;
    }
}

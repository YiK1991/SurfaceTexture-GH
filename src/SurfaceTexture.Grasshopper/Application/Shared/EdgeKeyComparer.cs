using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class EdgeKeyComparer : IEqualityComparer<ulong>
{
    internal static readonly EdgeKeyComparer Instance = new();

    public bool Equals(ulong x, ulong y) => x == y;

    public int GetHashCode(ulong k)
    {
        k ^= k >> 30;
        k *= 0xbf58476d1ce4e5b9UL;
        k ^= k >> 27;
        k *= 0x94d049bb133111ebUL;
        k ^= k >> 31;
        return (int)k;
    }
}

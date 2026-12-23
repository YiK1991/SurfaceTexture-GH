using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// R429: the current holders of one canonical physical edge. A closed manifold edge has exactly two adjacent
/// triangles, while a seam, sharp edge or material-side edge can have more, so the two-holder case - the overwhelming
/// majority of a real mesh - lives in two inline fields and only a genuine multi-holder edge allocates an overflow
/// list. This replaces one <see cref="List{T}"/> plus its backing array per edge with one object, and keeps the
/// insertion order and the remove-first-match behaviour the adjacency relation relies on.
/// </summary>
internal sealed class EdgeHolders
{
    private int _first;
    private int _second;
    private List<int>? _overflow;
    private int _count;

    internal int Count => _count;

    internal int this[int index]
    {
        get
        {
            if ((uint)index >= (uint)_count)
            {
                throw new ArgumentOutOfRangeException(nameof(index));
            }

            return Get(index);
        }
    }

    internal void Add(int slot)
    {
        switch (_count)
        {
            case 0:
                _first = slot;
                break;
            case 1:
                _second = slot;
                break;
            default:
                (_overflow ??= new List<int>(2)).Add(slot);
                break;
        }

        _count++;
    }

    internal bool Contains(int slot) => IndexOf(slot) >= 0;

    /// <summary>
    /// Drops the first occurrence of <paramref name="slot"/> and closes the gap, exactly as
    /// <see cref="List{T}.Remove"/> does. Reports whether the slot was held at all.
    /// </summary>
    internal bool Remove(int slot)
    {
        int index = IndexOf(slot);
        if (index < 0)
        {
            return false;
        }

        int last = _count - 1;
        for (int i = index; i < last; i++)
        {
            Set(i, Get(i + 1));
        }

        if (last >= 2)
        {
            _overflow!.RemoveAt(last - 2);
        }
        else if (last == 1)
        {
            _second = 0;
        }
        else
        {
            _first = 0;
        }

        _count = last;
        if (last <= 2)
        {
            // Two holders fit inline again, so the overflow list is released instead of held empty.
            _overflow = null;
        }

        return true;
    }

    private int IndexOf(int slot)
    {
        for (int i = 0; i < _count; i++)
        {
            if (Get(i) == slot)
            {
                return i;
            }
        }

        return -1;
    }

    private int Get(int index) => index == 0 ? _first : index == 1 ? _second : _overflow![index - 2];

    private void Set(int index, int slot)
    {
        if (index == 0)
        {
            _first = slot;
        }
        else if (index == 1)
        {
            _second = slot;
        }
        else
        {
            _overflow![index - 2] = slot;
        }
    }
}

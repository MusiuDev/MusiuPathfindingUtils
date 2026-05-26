using UnityEngine;

namespace Pathfinding
{
    public static class Szudzik
    {
        public static uint EncodeOrdered(ushort x, ushort y)
        {
            ushort a = (ushort)Mathf.Min(x, y);
            ushort b = (ushort)Mathf.Max(x, y);
            return (uint)(a >= b ? a * a + a + b : a + b * b);
        }

        public static (ushort, ushort) DecodeOrdered(uint z)
        {
            ushort q = (ushort)Mathf.Floor(Mathf.Sqrt(z));
            ushort l = (ushort)(z - q * q);
            ushort idA, idB;

            if (l < q)
            {
                idA = l;
                idB = q;
            }
            else
            {
                idA = q;
                idB = (ushort)(l - q);
            }
            return (idA, idB);
        }

        public static ushort Encode(byte x, byte y)
        {
            ushort a = x;
            ushort b = y;
            return (ushort)(a >= b ? a * a + a + b : a + b * b);
        }

        public static (byte, byte) Decode(ushort z)
        {
            ushort q = (ushort)Mathf.Floor(Mathf.Sqrt(z));
            ushort l = (ushort)(z - q * q);
            if (l < q)
            {
                return ((byte)l, (byte)q);
            }
            else
            {
                return ((byte)q, (byte)(l - q));
            }
        }
    }
}

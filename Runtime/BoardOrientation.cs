using System;

namespace DevicePipe
{
    /// <summary>
    /// How a panel's raw frame is rotated/mirrored before it is published.
    /// The order is fixed: mirror horizontally first, then rotate clockwise.
    /// </summary>
    public enum BoardOrientation
    {
        Identity,
        Rotate90,
        Rotate180,
        Rotate270,
        Mirror,
        MirrorRotate90,
        MirrorRotate180,
        MirrorRotate270,
    }

    /// <summary>Helpers for the 8 board orientations (the D4 group).</summary>
    public static class BoardOrientations
    {
        public static bool TryParse(string value, out BoardOrientation orientation)
        {
            switch ((value ?? string.Empty).Trim())
            {
                case "identity": orientation = BoardOrientation.Identity; return true;
                case "rotate90": orientation = BoardOrientation.Rotate90; return true;
                case "rotate180": orientation = BoardOrientation.Rotate180; return true;
                case "rotate270": orientation = BoardOrientation.Rotate270; return true;
                case "mirror": orientation = BoardOrientation.Mirror; return true;
                case "mirrorRotate90": orientation = BoardOrientation.MirrorRotate90; return true;
                case "mirrorRotate180": orientation = BoardOrientation.MirrorRotate180; return true;
                case "mirrorRotate270": orientation = BoardOrientation.MirrorRotate270; return true;
                default: orientation = BoardOrientation.Identity; return false;
            }
        }

        public static BoardOrientation Parse(string value)
        {
            if (TryParse(value, out var orientation)) return orientation;
            throw new ArgumentException($"Unknown board orientation \"{value}\"", nameof(value));
        }

        public static int QuarterTurns(BoardOrientation orientation)
        {
            switch (orientation)
            {
                case BoardOrientation.Rotate90:
                case BoardOrientation.MirrorRotate90:
                    return 1;
                case BoardOrientation.Rotate180:
                case BoardOrientation.MirrorRotate180:
                    return 2;
                case BoardOrientation.Rotate270:
                case BoardOrientation.MirrorRotate270:
                    return 3;
                default:
                    return 0;
            }
        }

        public static bool IsMirrored(BoardOrientation orientation)
        {
            return orientation == BoardOrientation.Mirror
                || orientation == BoardOrientation.MirrorRotate90
                || orientation == BoardOrientation.MirrorRotate180
                || orientation == BoardOrientation.MirrorRotate270;
        }

        /// <summary>90°/270° swap rows and columns, so they only work on square panels.</summary>
        public static bool RequiresSquare(BoardOrientation orientation)
        {
            return (QuarterTurns(orientation) & 1) != 0;
        }

        /// <summary>
        /// Destination index (row-major) → source index in the panel's raw frame.
        /// Walk the upright destination and fetch the corresponding source pixel.
        /// </summary>
        public static int SourceIndex(int index, int rows, int cols, BoardOrientation orientation)
        {
            if (orientation == BoardOrientation.Identity) return index;
            if (rows <= 0 || cols <= 0)
                throw new ArgumentOutOfRangeException(nameof(rows), "Panel rows/cols must be greater than 0");
            if (RequiresSquare(orientation) && rows != cols)
                throw new ArgumentException($"{orientation} requires a square panel, got {cols}x{rows}");

            int row = index / cols;
            int col = index % cols;

            int unrotatedRow;
            int unrotatedCol;
            switch (QuarterTurns(orientation))
            {
                case 1:
                    unrotatedRow = cols - 1 - col;
                    unrotatedCol = row;
                    break;
                case 2:
                    unrotatedRow = rows - 1 - row;
                    unrotatedCol = cols - 1 - col;
                    break;
                case 3:
                    unrotatedRow = col;
                    unrotatedCol = rows - 1 - row;
                    break;
                default:
                    unrotatedRow = row;
                    unrotatedCol = col;
                    break;
            }

            int sourceCol = IsMirrored(orientation) ? cols - 1 - unrotatedCol : unrotatedCol;
            return unrotatedRow * cols + sourceCol;
        }

        /// <summary>
        /// Destination index → source index table for one frame, or null for
        /// <see cref="BoardOrientation.Identity"/> so callers can skip the copy.
        /// </summary>
        public static int[] BuildMap(int rows, int cols, BoardOrientation orientation)
        {
            if (orientation == BoardOrientation.Identity) return null;

            var map = new int[rows * cols];
            for (int i = 0; i < map.Length; i++)
                map[i] = SourceIndex(i, rows, cols, orientation);
            return map;
        }

        /// <summary>
        /// Reorders <paramref name="source"/> through <paramref name="map"/> into
        /// <paramref name="destination"/>. Callers reuse the destination, so it is
        /// only valid until the next frame is produced.
        /// </summary>
        public static void Apply(int[] source, int[] map, int[] destination)
        {
            for (int i = 0; i < map.Length; i++)
                destination[i] = source[map[i]];
        }
    }
}

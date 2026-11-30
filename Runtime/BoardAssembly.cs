using System;
using System.Collections.Generic;

namespace DevicePipe
{
    /// <summary>
    /// How one panel's own matrix is rotated/mirrored into the assembly matrix.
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
        /// This is the inverse transform used by the reference viewer: walk the
        /// upright destination and fetch the corresponding source pixel.
        /// </summary>
        public static int SourceIndex(int index, int rows, int cols, BoardOrientation orientation)
        {
            if (orientation == BoardOrientation.Identity) return index;
            if (rows <= 0 || cols <= 0) throw new ArgumentOutOfRangeException(nameof(rows));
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
    }

    /// <summary>One physical panel in an assembly.</summary>
    public class BoardPanel
    {
        /// <summary>Hub slot / board id from the configuration.</summary>
        public int Slot;

        /// <summary>Panel cell in the assembly grid.</summary>
        public int GridRow;
        public int GridCol;

        /// <summary>Frame rows/cols this panel sends. All panels in a group must match.</summary>
        public int Rows;
        public int Cols;

        public BoardOrientation Orientation = BoardOrientation.Identity;

        /// <summary>Serial port override; null/empty lets the reader auto-detect.</summary>
        public string Port;

        internal int[] SourceMap;

        internal int[] BuildSourceMap()
        {
            if (Orientation == BoardOrientation.Identity) return null;
            if (Rows <= 0 || Cols <= 0) return null;

            var map = new int[Rows * Cols];
            for (int i = 0; i < map.Length; i++)
                map[i] = BoardOrientations.SourceIndex(i, Rows, Cols, Orientation);
            return map;
        }
    }

    /// <summary>
    /// One assembly: the merged matrix size plus the panels and their grid cells.
    /// The current products use 1–4 equal-sized panels in a rectangular grid.
    /// </summary>
    public class BoardAssemblyConfig
    {
        public string GroupId;
        public string GroupName;
        public int Rows;
        public int Cols;
        public int PanelRows = 1;
        public int PanelCols = 1;
        public List<BoardPanel> Panels = new List<BoardPanel>();

        /// <summary>The legacy two-board, side-by-side layout.</summary>
        public static BoardAssemblyConfig Dual(int row, int col)
        {
            return new BoardAssemblyConfig
            {
                Rows = row,
                Cols = col * 2,
                PanelRows = 1,
                PanelCols = 2,
                Panels =
                {
                    new BoardPanel { Slot = 0, Rows = row, Cols = col, GridRow = 0, GridCol = 0 },
                    new BoardPanel { Slot = 1, Rows = row, Cols = col, GridRow = 0, GridCol = 1 },
                },
            };
        }

        public BoardPanel PanelForSlot(int slot)
        {
            for (int i = 0; i < Panels.Count; i++)
                if (Panels[i].Slot == slot) return Panels[i];
            return null;
        }

        /// <summary>Fail fast on a layout the merger cannot represent.</summary>
        public void Validate()
        {
            if (Panels == null || Panels.Count == 0)
                throw new ArgumentException("Assembly needs at least one panel");

            var first = Panels[0];
            if (first.Rows <= 0 || first.Cols <= 0)
                throw new ArgumentException("Panel rows/cols must be greater than 0");

            int maxGridRow = 0;
            int maxGridCol = 0;
            var slots = new HashSet<int>();
            var cells = new HashSet<string>();

            for (int i = 0; i < Panels.Count; i++)
            {
                var panel = Panels[i];
                if (panel.Rows != first.Rows || panel.Cols != first.Cols)
                    throw new ArgumentException("All panels in one assembly must have the same size");
                if (!slots.Add(panel.Slot))
                    throw new ArgumentException($"Duplicate panel slot {panel.Slot}");
                if (panel.GridRow < 0 || panel.GridCol < 0)
                    throw new ArgumentException($"Panel {panel.Slot} grid must not be negative");
                if (!cells.Add(panel.GridRow + ":" + panel.GridCol))
                    throw new ArgumentException($"Duplicate panel grid {panel.GridRow}:{panel.GridCol}");
                if (BoardOrientations.RequiresSquare(panel.Orientation) && panel.Rows != panel.Cols)
                    throw new ArgumentException(
                        $"Orientation {panel.Orientation} needs a square panel, slot {panel.Slot} is {panel.Cols}x{panel.Rows}");

                if (panel.GridRow > maxGridRow) maxGridRow = panel.GridRow;
                if (panel.GridCol > maxGridCol) maxGridCol = panel.GridCol;
            }

            if (PanelRows <= 0) PanelRows = maxGridRow + 1;
            if (PanelCols <= 0) PanelCols = maxGridCol + 1;

            if (PanelRows != maxGridRow + 1 || PanelCols != maxGridCol + 1)
                throw new ArgumentException(
                    $"Panel grid must fill {PanelCols}x{PanelRows} cells");
            if (Panels.Count != PanelRows * PanelCols)
                throw new ArgumentException(
                    $"Assembly has {Panels.Count} panels but the grid needs {PanelRows * PanelCols}");

            int expectedRows = PanelRows * first.Rows;
            int expectedCols = PanelCols * first.Cols;
            if (Rows <= 0) Rows = expectedRows;
            if (Cols <= 0) Cols = expectedCols;
            if (Rows != expectedRows || Cols != expectedCols)
                throw new ArgumentException(
                    $"Assembly size {Cols}x{Rows} does not match {PanelCols}x{PanelRows} panels of " +
                    $"{first.Cols}x{first.Rows}");

            for (int i = 0; i < Panels.Count; i++)
            {
                var panel = Panels[i];
                panel.SourceMap = panel.BuildSourceMap();
            }
        }
    }
}

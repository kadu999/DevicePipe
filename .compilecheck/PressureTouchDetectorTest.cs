using System;
using DevicePipe;

/// <summary>
/// Regression tests for the nlapp-ported touch detector
/// (PressureTouchDetector).
/// </summary>
static class PressureTouchDetectorTest
{
    static int _failures;

    static void Check(bool cond, string name)
    {
        Console.WriteLine((cond ? "PASS  " : "FAIL  ") + name);
        if (!cond) _failures++;
    }

    static void FillBlock(int[] m, int rows, int cols, int row, int col, int h, int w, int value)
    {
        for (int r = row; r < row + h; r++)
            for (int c = col; c < col + w; c++)
                m[r * cols + c] = value;
    }

    public static int Run()
    {
        const int rows = 40, cols = 40;
        var detector = new PressureTouchDetector();

        // ── 1. empty / invalid input ──
        Check(detector.Detect(new int[rows * cols], rows, cols).Length == 0,
              "touch detector: empty frame -> no touches");
        Check(detector.Detect(null, rows, cols).Length == 0,
              "touch detector: null frame -> no touches");

        // ── 2. single 3x3 blob (matches nlapp peripheral_protocol_test) ──
        var single = new int[rows * cols];
        FillBlock(single, rows, cols, 10, 12, 3, 3, 100);
        var touches = detector.Detect(single, rows, cols);
        Check(touches.Length == 1
              && touches[0].pressure == 100
              && touches[0].x > 12.5 && touches[0].x < 13.5
              && touches[0].y > 10.5 && touches[0].y < 11.5
              && touches[0].cells == 9,
              $"touch detector: 3x3 blob at (13,11), pressure=100 (got n={touches.Length}" +
              (touches.Length > 0
                  ? $", x={touches[0].x:F2}, y={touches[0].y:F2}, p={touches[0].pressure}, cells={touches[0].cells}"
                  : "") + ")");

        // ── 3. two separated blobs sorted by pressure, no bridge below cellFloor ──
        var two = new int[rows * cols];
        FillBlock(two, rows, cols, 5, 5, 3, 3, 80);
        FillBlock(two, rows, cols, 25, 25, 3, 3, 140);
        touches = detector.Detect(two, rows, cols);
        Check(touches.Length == 2
              && touches[0].pressure == 140 && touches[0].x > 25.5 && touches[0].x < 26.5
              && touches[1].pressure == 80 && touches[1].x > 5.5 && touches[1].x < 6.5,
              $"touch detector: two blobs sorted by pressure (got n={touches.Length}" +
              (touches.Length == 2 ? $", p={touches[0].pressure},{touches[1].pressure}" : "") + ")");

        // ── 4. pressure bridge merges peaks when path cells >= cellFloor ──
        var bridged = new int[rows * cols];
        FillBlock(bridged, rows, cols, 10, 5, 3, 3, 200);
        FillBlock(bridged, rows, cols, 10, 15, 3, 3, 150);
        for (int c = 8; c < 15; c++) bridged[11 * cols + c] = 10; // >= cellFloor(5)
        touches = detector.Detect(bridged, rows, cols);
        Check(touches.Length == 1 && touches[0].pressure == 200,
              $"touch detector: pressure bridge merges two peaks (got n={touches.Length}" +
              (touches.Length > 0 ? $", p={touches[0].pressure}" : "") + ")");

        // With a higher cellFloor the bridge disappears and both peaks survive.
        var noBridge = new PressureTouchDetector(new PressureTouchDetector.Config { CellFloor = 20 });
        Check(noBridge.Detect(bridged, rows, cols).Length == 2,
              "touch detector: bridge below cellFloor keeps two peaks");

        // ── 5. min cells filter ──
        var dot = new int[rows * cols];
        dot[20 * cols + 20] = 200;
        Check(detector.Detect(dot, rows, cols).Length == 0,
              "touch detector: single cell filtered by minCells=2");
        var anyCells = new PressureTouchDetector(new PressureTouchDetector.Config { MinCells = 0 });
        touches = anyCells.Detect(dot, rows, cols);
        Check(touches.Length == 1 && touches[0].pressure == 200,
              "touch detector: minCells=0 accepts single cell");

        // ── 6. min pressure filter ──
        var low = new int[rows * cols];
        FillBlock(low, rows, cols, 10, 10, 3, 3, 10);
        Check(detector.Detect(low, rows, cols).Length == 0,
              "touch detector: strength <= threshold filtered");

        // ── 7. sub-cell refinement shifts toward the heavier side ──
        var skewed = new int[rows * cols];
        FillBlock(skewed, rows, cols, 10, 10, 3, 3, 100);
        FillBlock(skewed, rows, cols, 10, 13, 3, 1, 100); // extend right side
        touches = detector.Detect(skewed, rows, cols);
        Check(touches.Length == 1 && touches[0].x > 11.0 && touches[0].x < 12.0,
              $"touch detector: weighted centroid shifts toward heavier side (x={touches[0].x:F2})");

        // ── 8. reader integration exposes cached touch points ──
        var reader = new SerialPressureReader(new ProtocolConfig
        {
            RowCount = rows,
            ColCount = cols,
            BitsPerSample = 8,
            HeaderHex = "A55A01",
            HeaderByteLength = 3,
            HeadLen = 6,
            Checksum = ChecksumType.Sum16,
            SkipChecksum = true,
        });
        reader.Open();
        var updateData = typeof(SerialPressureReader).GetMethod("UpdateData",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        updateData.Invoke(reader, new object[] { single });
        var readerTouches = reader.GetTouchPoints();
        Check(readerTouches != null && readerTouches.Length == 1 && readerTouches[0].pressure == 100,
              "touch detector: reader GetTouchPoints detects the buffered frame");
        reader.Close();

        return _failures;
    }
}

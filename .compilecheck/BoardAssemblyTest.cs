using System;
using System.Reflection;
using DevicePipe;

/// <summary>Regression tests for the multi-board assembly/merge path.</summary>
static class BoardAssemblyTest
{
    public static int Run()
    {
        int failures = 0;

        // ── orientation mapping ──────────────────────────────────────────
        // 2x2: [1 2; 3 4]
        var src = new[] { 1, 2, 3, 4 };
        Check(ref failures, "identity keeps order",
            Apply(src, 2, 2, BoardOrientation.Identity), new[] { 1, 2, 3, 4 });
        Check(ref failures, "rotate90 is clockwise",
            Apply(src, 2, 2, BoardOrientation.Rotate90), new[] { 3, 1, 4, 2 });
        Check(ref failures, "rotate180",
            Apply(src, 2, 2, BoardOrientation.Rotate180), new[] { 4, 3, 2, 1 });
        Check(ref failures, "mirror is horizontal",
            Apply(src, 2, 2, BoardOrientation.Mirror), new[] { 2, 1, 4, 3 });

        bool squareRejected = false;
        try
        {
            BoardOrientations.SourceIndex(0, 2, 3, BoardOrientation.Rotate90);
        }
        catch (ArgumentException)
        {
            squareRejected = true;
        }
        Check(ref failures, "rotate90 rejects non-square panels", squareRejected);

        // ── legacy two-board merge ──────────────────────────────────────
        var dual = new DualSerialPressureReader(2, 2);
        Feed(dual, 0, new[] { 1, 2, 3, 4 });
        var merged = Feed(dual, 1, new[] { 5, 6, 7, 8 });
        Check(ref failures, "dual merges side by side",
            merged, new[] { 1, 2, 5, 6, 3, 4, 7, 8 });

        // ── grid + rotation ─────────────────────────────────────────────
        var assembly = new BoardAssemblyConfig
        {
            Rows = 2,
            Cols = 2,
            PanelRows = 1,
            PanelCols = 1,
        };
        assembly.Panels.Add(new BoardPanel
        {
            Slot = 0,
            Rows = 2,
            Cols = 2,
            GridRow = 0,
            GridCol = 0,
            Orientation = BoardOrientation.Rotate90,
        });

        var rotated = new DualSerialPressureReader(assembly);
        var output = Feed(rotated, 0, new[] { 1, 2, 3, 4 });
        Check(ref failures, "single rotated panel is merged",
            output, new[] { 3, 1, 4, 2 });

        // ── board_scene.json shape ──────────────────────────────────────
        const string json = @"{
  ""schemaVersion"": 1,
  ""groups"": [
    {
      ""id"": ""g1"",
      ""name"": ""Demo1.双板"",
      ""assembly"": { ""rows"": 4, ""cols"": 6, ""panelRows"": 1, ""panelCols"": 2 },
      ""panels"": [
        { ""id"": ""p0"", ""hubSlot"": 0, ""rows"": 4, ""cols"": 3, ""grid"": [0, 0], ""defaultOrientation"": ""identity"" },
        { ""id"": ""p1"", ""hubSlot"": 1, ""rows"": 4, ""cols"": 3, ""grid"": [0, 1], ""defaultOrientation"": ""identity"" }
      ],
      ""orientationBySlot"": { ""0"": ""mirror"", ""1"": ""rotate180"" }
    },
    {
      ""id"": ""g2"",
      ""assembly"": { ""rows"": 4, ""cols"": 3, ""panelRows"": 1, ""panelCols"": 1 },
      ""panels"": [
        { ""id"": ""p0"", ""hubSlot"": 0, ""rows"": 4, ""cols"": 3, ""grid"": [0, 0], ""defaultOrientation"": ""identity"" }
      ],
      ""orientationBySlot"": {}
    }
  ]
}";

        var g1 = BoardSceneConfig.FromJson(json, "g1");
        Check(ref failures, "config group size",
            new[] { g1.Rows, g1.Cols, g1.PanelRows, g1.PanelCols }, new[] { 4, 6, 1, 2 });
        Check(ref failures, "config panel 0 override",
            new[] { (int)g1.Panels[0].Orientation }, new[] { (int)BoardOrientation.Mirror });
        Check(ref failures, "config panel 1 override",
            new[] { (int)g1.Panels[1].Orientation }, new[] { (int)BoardOrientation.Rotate180 });
        Check(ref failures, "config panel size and grid",
            new[] { g1.Panels[0].Rows, g1.Panels[0].Cols, g1.Panels[1].GridRow, g1.Panels[1].GridCol },
            new[] { 4, 3, 0, 1 });

        var g1ByName = BoardSceneConfig.FromJson(json, "Demo1.双板");
        Check(ref failures, "group display name resolves",
            new[] { g1ByName.Rows, g1ByName.Cols }, new[] { 4, 6 });

        var g2 = BoardSceneConfig.FromJson(json, null);
        Check(ref failures, "empty group id uses first group",
            new[] { g2.Rows, g2.Cols, g2.Panels.Count }, new[] { 4, 6, 2 });

        return failures;
    }

    static int[] Apply(int[] source, int rows, int cols, BoardOrientation orientation)
    {
        var result = new int[source.Length];
        for (int i = 0; i < result.Length; i++)
            result[i] = source[BoardOrientations.SourceIndex(i, rows, cols, orientation)];
        return result;
    }

    static int[] Feed(DualSerialPressureReader reader, int panelIndex, int[] frame)
    {
        int[] captured = null;
        reader.OnFrame += (data, height, width) => captured = (int[])data.Clone();

        var method = typeof(DualSerialPressureReader).GetMethod(
            "OnPanelFrame", BindingFlags.Instance | BindingFlags.NonPublic);
        method.Invoke(reader, new object[] { panelIndex, frame });
        return captured;
    }

    static void Check(ref int failures, string name, int[] actual, int[] expected)
    {
        bool ok = actual != null && actual.Length == expected.Length;
        if (ok)
        {
            for (int i = 0; i < expected.Length; i++)
                if (actual[i] != expected[i]) { ok = false; break; }
        }

        Console.WriteLine((ok ? "PASS  " : "FAIL  ") + name +
            (ok ? "" : $"  got [{string.Join(",", actual ?? Array.Empty<int>())}]"));
        if (!ok) failures++;
    }

    static void Check(ref int failures, string name, bool condition)
    {
        Console.WriteLine((condition ? "PASS  " : "FAIL  ") + name);
        if (!condition) failures++;
    }
}

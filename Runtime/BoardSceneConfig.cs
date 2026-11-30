using System;
using System.Collections.Generic;
using System.Text.RegularExpressions;
using UnityEngine;

namespace DevicePipe
{
    /// <summary>
    /// Minimal reader for the board_editor's <c>board_scene.json</c>.
    ///
    /// Only the fields the runtime merger needs are read: assembly size, panels,
    /// grid cells, panel sizes and orientation overrides. Everything else
    /// (discovery, thresholds, unknown future fields) is ignored.
    ///
    /// <para>Unity's JsonUtility cannot deserialize the <c>orientationBySlot</c>
    /// object (a string→string map), so that one field is extracted from the raw
    /// text and paired with the groups in file order.</para>
    ///
    /// <para>Usage:</para>
    /// <code>
    /// var assembly = BoardSceneConfig.FromJson(json, "group-6");
    /// assembly.PanelForSlot(0).Port = "COM3";
    /// assembly.PanelForSlot(1).Port = "COM4";
    /// var reader = new DualSerialPressureReader(assembly);
    /// reader.OnFrame += (data, h, w) => heatmap.UpdateData(data, w, h);
    /// reader.Open();
    /// </code>
    /// </summary>
    public static class BoardSceneConfig
    {
        static readonly Regex OrientationBlocks = new Regex(
            "\"orientationBySlot\"\\s*:\\s*\\{([^{}]*)\\}", RegexOptions.Singleline);

        static readonly Regex OrientationEntries = new Regex(
            "\"(\\d+)\"\\s*:\\s*\"([^\"]+)\"");

        /// <summary>
        /// Build one group's assembly from the scene JSON.
        /// <paramref name="groupId"/> may be null/empty to use the first group.
        /// </summary>
        public static BoardAssemblyConfig FromJson(string json, string groupId = null)
        {
            if (string.IsNullOrWhiteSpace(json))
                throw new ArgumentException("board_scene.json is empty", nameof(json));
            json = json.TrimStart('\uFEFF');

            BoardSceneDto scene;
            try
            {
                scene = JsonUtility.FromJson<BoardSceneDto>(json);
            }
            catch (Exception e)
            {
                throw new FormatException("board_scene.json parse failed: " + e.Message, e);
            }

            if (scene == null || scene.groups == null || scene.groups.Length == 0)
                throw new FormatException("board_scene.json has no groups");

            int groupIndex = 0;
            if (!string.IsNullOrWhiteSpace(groupId))
            {
                // Id is the stable key; display names are accepted too because
                // the editor shows those, but ids win when both match.
                groupIndex = -1;
                for (int i = 0; i < scene.groups.Length; i++)
                {
                    if (scene.groups[i] != null && scene.groups[i].id == groupId)
                    {
                        groupIndex = i;
                        break;
                    }
                }
                if (groupIndex < 0)
                {
                    for (int i = 0; i < scene.groups.Length; i++)
                    {
                        if (scene.groups[i] != null && scene.groups[i].name == groupId)
                        {
                            groupIndex = i;
                            break;
                        }
                    }
                }
                if (groupIndex < 0)
                    throw new ArgumentException($"Group id or name \"{groupId}\" not found in board_scene.json");
            }

            var group = scene.groups[groupIndex];
            if (group == null || group.assembly == null)
                throw new FormatException("Selected group has no assembly");
            if (group.panels == null || group.panels.Length == 0)
                throw new FormatException("Selected group has no panels");

            var orientationMaps = ParseOrientationMaps(json);
            var overrides = orientationMaps.Length == scene.groups.Length
                ? orientationMaps[groupIndex]
                : null;
            if (overrides == null)
                Debug.LogWarning(
                    "[BoardSceneConfig] orientationBySlot count does not match groups; " +
                    "using each panel's defaultOrientation");

            var assembly = new BoardAssemblyConfig
            {
                GroupId = group.id,
                GroupName = group.name,
                Rows = group.assembly.rows,
                Cols = group.assembly.cols,
                PanelRows = group.assembly.panelRows,
                PanelCols = group.assembly.panelCols,
                Panels = new List<BoardPanel>(group.panels.Length),
            };

            for (int i = 0; i < group.panels.Length; i++)
            {
                var p = group.panels[i];
                if (p == null) throw new FormatException($"Panel {i} is null");

                int slot = p.hubSlot;
                string orientationId = p.defaultOrientation;
                if (string.IsNullOrWhiteSpace(orientationId)) orientationId = "identity";
                if (overrides != null && overrides.TryGetValue(slot, out var overrideId))
                    orientationId = overrideId;

                int gridRow = p.grid != null && p.grid.Length > 0 ? p.grid[0] : 0;
                int gridCol = p.grid != null && p.grid.Length > 1 ? p.grid[1] : 0;

                assembly.Panels.Add(new BoardPanel
                {
                    Slot = slot,
                    Rows = p.rows,
                    Cols = p.cols,
                    GridRow = gridRow,
                    GridCol = gridCol,
                    Orientation = BoardOrientations.Parse(orientationId),
                });
            }

            assembly.Validate();
            return assembly;
        }

        static Dictionary<int, string>[] ParseOrientationMaps(string json)
        {
            var blocks = OrientationBlocks.Matches(json);
            var result = new Dictionary<int, string>[blocks.Count];
            for (int i = 0; i < blocks.Count; i++)
            {
                var map = new Dictionary<int, string>();
                foreach (Match entry in OrientationEntries.Matches(blocks[i].Groups[1].Value))
                {
                    if (int.TryParse(entry.Groups[1].Value, out int slot))
                        map[slot] = entry.Groups[2].Value;
                }
                result[i] = map;
            }
            return result;
        }
    }

    [Serializable]
    public class BoardSceneDto
    {
        public int schemaVersion;
        public SceneGroupDto[] groups;
    }

    [Serializable]
    public class SceneGroupDto
    {
        public string id;
        public string name;
        public SceneAssemblyDto assembly;
        public ScenePanelDto[] panels;
    }

    [Serializable]
    public class SceneAssemblyDto
    {
        public int rows;
        public int cols;
        public int panelRows;
        public int panelCols;
    }

    [Serializable]
    public class ScenePanelDto
    {
        public string id;
        public int hubSlot;
        public int rows;
        public int cols;
        public int[] grid;
        public string defaultOrientation;
    }
}

using System;
using System.Collections.Generic;
using DeviceLink;
using UnityEngine;

namespace DevicePipe
{
    /// <summary>
    /// Reads one or more pressure panels and merges them into one assembly frame.
    ///
    /// <para>Each panel's raw frame is still parsed by its own
    /// <see cref="SerialPressureReader"/>; the only multi-board work happens in
    /// <see cref="MergePanel"/>, where the raw frame is copied (and, if configured,
    /// rotated/mirrored) into the merged matrix at the panel's grid cell.</para>
    ///
    /// <para>The legacy constructor keeps the old two-board side-by-side layout.
    /// Pass a <see cref="BoardAssemblyConfig"/> (from board_scene.json or built by
    /// hand) to run 1–4 equal-sized panels in any rectangular grid.</para>
    /// </summary>
    public class DualSerialPressureReader
    {
        public event Action<int[], int, int> OnFrame;

        readonly ProtocolConfig _config;
        readonly BoardAssemblyConfig _assembly;
        readonly BoardPanel[] _panels;
        readonly SerialPressureReader[] _readers;
        readonly int[][] _data;
        readonly int[] _frameCounts;
        readonly Dictionary<int, int> _indexBySlot = new Dictionary<int, int>();
        readonly PieceTracker _pieceTracker = new PieceTracker();

        int[] _merged;
        int _mergedWidth;
        int _mergedHeight;
        bool _swapped;

        PieceInfo[] _solidPieces; // per-frame cache, invalidated in Publish()
        TShapeInfo[] _tShapes;    // per-frame cache, invalidated in Publish()

        public bool IsOpen
        {
            get
            {
                for (int i = 0; i < _readers.Length; i++)
                    if (_readers[i] != null && _readers[i].IsOpen) return true;
                return false;
            }
        }

        public int MergedWidth => _mergedWidth;
        public int MergedHeight => _mergedHeight;
        public int PanelCount => _panels.Length;
        public BoardAssemblyConfig Assembly => _assembly;

        /// <summary>Left-side reader. Only meaningful for the legacy two-panel layout.</summary>
        public SerialPressureReader LeftReader =>
            _panels.Length == 0 ? null : _readers[_swapped && _panels.Length == 2 ? 1 : 0];

        /// <summary>Right-side reader. Only meaningful for the legacy two-panel layout.</summary>
        public SerialPressureReader RightReader =>
            _panels.Length < 2 ? null : _readers[_swapped ? 0 : 1];

        /// <summary>Raw reader A (independent of swap).</summary>
        public SerialPressureReader ReaderA => _readers.Length > 0 ? _readers[0] : null;

        /// <summary>Raw reader B (independent of swap).</summary>
        public SerialPressureReader ReaderB => _readers.Length > 1 ? _readers[1] : null;

        public SerialPressureReader ReaderForSlot(int slot) =>
            _indexBySlot.TryGetValue(slot, out int i) ? _readers[i] : null;

        public bool Swapped
        {
            get => _swapped;
            set
            {
                if (_swapped == value) return;
                _swapped = value;
                RebuildMerged();
            }
        }

        /// <summary>Legacy two-board, side-by-side layout.</summary>
        public DualSerialPressureReader(int row, int col)
            : this(BoardAssemblyConfig.Dual(row, col), null)
        {
        }

        /// <summary>Legacy two-board layout driven by a protocol config.</summary>
        public DualSerialPressureReader(ProtocolConfig config)
            : this(BoardAssemblyConfig.Dual(config.RowCount, config.ColCount), config)
        {
        }

        /// <summary>General assembly layout.</summary>
        public DualSerialPressureReader(BoardAssemblyConfig assembly, ProtocolConfig config = null)
        {
            if (assembly == null) throw new ArgumentNullException(nameof(assembly));
            assembly.Validate();

            _assembly = assembly;
            _config = config;
            _panels = assembly.Panels.ToArray();
            _readers = new SerialPressureReader[_panels.Length];
            _data = new int[_panels.Length][];
            _frameCounts = new int[_panels.Length];
            _mergedWidth = assembly.Cols;
            _mergedHeight = assembly.Rows;
            _merged = new int[_mergedWidth * _mergedHeight];

            for (int i = 0; i < _panels.Length; i++)
                _indexBySlot[_panels[i].Slot] = i;
        }

        /// <summary>
        /// Open all panels. The two-port overload keeps the legacy API; any extra
        /// panels use their configured port or auto-detect.
        /// </summary>
        public void Open(string portA, string portB, int baudRate = 460800)
        {
            if (_panels.Length > 0) _panels[0].Port = portA;
            if (_panels.Length > 1) _panels[1].Port = portB;
            Open(baudRate);
        }

        /// <summary>Open every panel, using its configured port when present.</summary>
        public void Open(int baudRate = 460800)
        {
            if (IsOpen)
            {
                Debug.LogWarning("[MultiReader] already open; call Close() first");
                return;
            }

            var available = SerialBridge.GetPortNames();
            Debug.Log($"[MultiReader] 可用串口: {(available.Length > 0 ? string.Join(", ", available) : "(无)")}");

            var used = new HashSet<string>();
            for (int i = 0; i < _panels.Length; i++)
            {
                var panel = _panels[i];
                string port = ResolvePort(panel.Port, available, used);
                if (string.IsNullOrEmpty(port))
                {
                    Debug.LogWarning($"[MultiReader] slot {panel.Slot}: 没有可用串口");
                    continue;
                }

                used.Add(port);
                var reader = new SerialPressureReader(BuildProtocol(panel));
                int index = i;
                reader.OnFrame += (data, w, h) => OnPanelFrame(index, data);
                _readers[i] = reader;
                reader.Open(port, baudRate);
                Debug.Log($"[MultiReader] slot {panel.Slot} -> {port} ({panel.Cols}x{panel.Rows})");
            }
        }

        static string ResolvePort(string requested, string[] available, HashSet<string> used)
        {
            if (!string.IsNullOrEmpty(requested) && !used.Contains(requested))
                return requested;

            // Same fallback as the old dual reader: take the last free port.
            for (int i = available.Length - 1; i >= 0; i--)
                if (!used.Contains(available[i])) return available[i];
            return null;
        }

        ProtocolConfig BuildProtocol(BoardPanel panel)
        {
            if (_config == null)
            {
                return new ProtocolConfig
                {
                    HeaderHex = "A55A01",
                    BitsPerSample = 16,
                    HeaderByteLength = 3,
                    Checksum = ChecksumType.CRC16_Modbus,
                    RowCount = panel.Rows,
                    ColCount = panel.Cols,
                    SkipChecksum = true,
                };
            }

            // Clone per panel: RowCount/ColCount belong to this panel, and
            // auto-detected bits must not be shared between readers.
            return new ProtocolConfig
            {
                HeaderHex = _config.HeaderHex,
                BitsPerSample = _config.BitsPerSample,
                HeaderByteLength = _config.HeaderByteLength,
                HeadLen = _config.HeadLen,
                SkipChecksum = _config.SkipChecksum,
                Checksum = _config.Checksum,
                AutoDetectBitsPerSample = _config.AutoDetectBitsPerSample,
                RowCount = panel.Rows,
                ColCount = panel.Cols,
            };
        }

        public void Close()
        {
            for (int i = 0; i < _readers.Length; i++)
            {
                _readers[i]?.Close();
                _readers[i] = null;
                _data[i] = null;
            }
        }

        public void Swap()
        {
            _swapped = !_swapped;
            RebuildMerged();
        }

        /// <summary>Clear one slot's area, e.g. when its board disconnects.</summary>
        public void ClearPanel(int slot)
        {
            if (!_indexBySlot.TryGetValue(slot, out int index)) return;
            _data[index] = null;
            if (TryGetDestination(_panels[index], out int row0, out int col0))
            {
                for (int r = 0; r < _panels[index].Rows; r++)
                    Array.Clear(_merged, (row0 + r) * _mergedWidth + col0, _panels[index].Cols);
            }
            Publish();
        }

        public PressureInfo[] GetPressureInfo(RadiusMode mode = RadiusMode.Direction, bool enableFilter = false)
        {
            if (_merged == null) return Array.Empty<PressureInfo>();
            // PressureAnalyzer's (width, height) is (merged columns, merged rows).
            return PressureAnalyzer.GetPressureInfo(_merged, _mergedWidth, _mergedHeight, mode, enableFilter);
        }

        public PieceInfo[] GetPieceInfo()
        {
            if (_merged == null) return Array.Empty<PieceInfo>();
            if (_solidPieces == null)
            {
                var detected = PressureAnalyzer.GetPieceInfo(_merged, _mergedWidth, _mergedHeight);
                _solidPieces = _pieceTracker.Track(detected);
            }
            return _solidPieces;
        }

        /// <summary>
        /// T-shaped stamps (印章) detected in the merged frame. Cached per frame,
        /// like <see cref="GetPieceInfo"/>.
        /// </summary>
        public TShapeInfo[] GetTShapes()
        {
            if (_merged == null) return Array.Empty<TShapeInfo>();
            if (_tShapes == null)
                _tShapes = TShapeDetector.GetTShapes(_merged, _mergedWidth, _mergedHeight);
            return _tShapes;
        }

        void OnPanelFrame(int index, int[] data)
        {
            var panel = _panels[index];
            if (++_frameCounts[index] == 1)
                Debug.Log($"[MultiReader] slot {panel.Slot} 首帧到达 len={data.Length} expected={panel.Rows * panel.Cols}");

            if (data == null || data.Length != panel.Rows * panel.Cols)
            {
                Debug.LogWarning(
                    $"[MultiReader] slot {panel.Slot} 帧长度 {data?.Length ?? 0} 与配置 " +
                    $"{panel.Cols}x{panel.Rows}={panel.Rows * panel.Cols} 不一致，丢弃");
                return;
            }

            _data[index] = data;
            MergePanel(index);
        }

        void MergePanel(int index)
        {
            if (!MergePanelInto(index)) return;
            Publish();
        }

        bool MergePanelInto(int index)
        {
            var panel = _panels[index];
            var data = _data[index];
            if (data == null) return false;
            if (!TryGetDestination(panel, out int row0, out int col0)) return false;

            var map = panel.SourceMap;
            for (int r = 0; r < panel.Rows; r++)
            {
                int dst = (row0 + r) * _mergedWidth + col0;
                int src = r * panel.Cols;
                if (map == null)
                {
                    Array.Copy(data, src, _merged, dst, panel.Cols);
                }
                else
                {
                    for (int c = 0; c < panel.Cols; c++)
                        _merged[dst + c] = data[map[src + c]];
                }
            }
            return true;
        }

        bool TryGetDestination(BoardPanel panel, out int row0, out int col0)
        {
            int gridCol = panel.GridCol;
            // Legacy swap only applies to the two-panel, one-row layout.
            if (_swapped && _panels.Length == 2 && _assembly.PanelRows == 1)
                gridCol = (_assembly.PanelCols - 1) - panel.GridCol;

            row0 = panel.GridRow * panel.Rows;
            col0 = gridCol * panel.Cols;
            if (row0 < 0 || col0 < 0 ||
                row0 + panel.Rows > _mergedHeight ||
                col0 + panel.Cols > _mergedWidth)
            {
                Debug.LogError(
                    $"[MultiReader] slot {panel.Slot} 目标区域超出合并矩阵 " +
                    $"{_mergedWidth}x{_mergedHeight}");
                return false;
            }
            return true;
        }

        void RebuildMerged()
        {
            if (_merged == null) return;
            Array.Clear(_merged, 0, _merged.Length);
            for (int i = 0; i < _panels.Length; i++) MergePanelInto(i);
            Publish();
        }

        void Publish()
        {
            // Keep the existing (height, width) event convention so QuickTest2
            // and other consumers do not need to change.
            OnFrame?.Invoke(_merged, _mergedHeight, _mergedWidth);
            _solidPieces = null;
            _tShapes = null;
        }
    }
}

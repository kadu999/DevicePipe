using DeviceLink;
using UnityEngine;

namespace DevicePipe
{
    /// <summary>
    /// Reads one pressure panel from a serial port.
    ///
    /// <para>Frames are published already oriented: <see cref="Orientation"/> is
    /// applied in <c>UpdateData</c>, so <see cref="OnFrame"/> and every Get*Info()
    /// result use upright coordinates.</para>
    ///
    /// <para><see cref="BoardOrientation.Identity"/> forwards the decoder's
    /// per-frame array (zero-copy). Any other orientation reuses one scratch
    /// buffer, so that array is overwritten by the next frame — copy it if it
    /// must outlive the callback.</para>
    /// </summary>
    public class SerialPressureReader
    {
        public event System.Action<int[], int, int> OnFrame;

        readonly ProtocolConfig _config;
        SerialBridge _bridge;
        FrameDecoder _decoder;
        BitsPerSampleDetector _detector;
        BoardOrientation _orientation;
        int[] _sourceMap;
        int[] _oriented; // reusable rotation buffer, valid until the next frame

        int[] _data;
        PressureInfo[] _touches;
        TouchPoint[] _touchPoints;
        PieceInfo[] _solidPieces;
        TShapeInfo[] _tShapes;
        readonly PieceTracker _pieceTracker = new PieceTracker();
        readonly PressureTouchDetector _touchDetector = new PressureTouchDetector();

        public bool IsOpen => _bridge != null && _bridge.IsOpen;

        /// <summary>Current panel orientation. Setting it re-orients subsequent frames.</summary>
        public BoardOrientation Orientation
        {
            get => _orientation;
            set
            {
                if (value == _orientation) return;
                // Build first so an invalid orientation leaves the reader unchanged.
                var map = BoardOrientations.BuildMap(_config.RowCount, _config.ColCount, value);
                _orientation = value;
                _sourceMap = map;
                // Cached data belongs to the previous coordinate frame.
                _data = null;
                _touches = null;
                _touchPoints = null;
                _solidPieces = null;
                _tShapes = null;
                _pieceTracker.Reset();
            }
        }

        public float FrameRate => _decoder?.FramesPerSecond ?? 0f;
        public float WireFrameRate => _decoder?.WireFrameRate ?? 0f;
        public int FrameCount => _decoder?.ParsedFrameCount ?? 0;
        public int BadFrameCount => _decoder?.BadFrameCount ?? 0;
        public int DroppedFrameCount => _decoder?.DroppedFrameCount ?? 0;
        public int QueuedFrames => _decoder?.QueuedFrameCount ?? 0;
        public int BufferedBytes => _decoder?.BufferedByteCount ?? 0;

        public (long parseUs, long queueUs, long dispatchUs, long totalUs) LastFrameLatency =>
            _decoder?.LastFrameLatency ?? (0, 0, 0, 0);

        public SerialPressureReader(int row, int col)
            : this(row, col, BoardOrientation.Identity) { }

        public SerialPressureReader(int row, int col, BoardOrientation orientation)
            : this(new ProtocolConfig
            {
                HeaderHex = "A55A01",
                BitsPerSample = 16,
                HeaderByteLength = 3,
                Checksum = ChecksumType.CRC16_Modbus,
                RowCount = row,
                ColCount = col,
                SkipChecksum = true,
            }, orientation) { }

        public SerialPressureReader(ProtocolConfig config)
            : this(config, BoardOrientation.Identity) { }

        public SerialPressureReader(ProtocolConfig config, BoardOrientation orientation)
        {
            if (config == null) throw new System.ArgumentNullException(nameof(config));
            _config = config;
            Orientation = orientation;
        }

        public void Open(string portName = null, int baudRate = 460800)
        {
            if (_decoder != null) return;

            _bridge = new SerialBridge();
            _bridge.OnError += e => Debug.LogWarning($"[Serial] {e}");
            _bridge.OnDataReceived += OnDetectData;

            _decoder = new FrameDecoder(_config);
            _decoder.OnFrame += UpdateData;

            if (_config.AutoDetectBitsPerSample)
            {
                int samples = _config.RowCount * _config.ColCount;
                _detector = new BitsPerSampleDetector(_config.HeaderBytes, _config.HeaderByteLength, samples);
            }

            var port = ResolvePort(portName, SerialBridge.GetPortNames());
            if (!string.IsNullOrEmpty(port)) _bridge.Open(port, baudRate);
        }

        void OnDetectData(byte[] data, int offset, int count)
        {
            if (_detector != null)
            {
                _detector.Feed(data, offset, count);

                if (_detector.DetectedBits > 0)
                {
                    var detector = _detector;
                    _detector = null;
                    _config.BitsPerSample = detector.DetectedBits;
                    Debug.Log($"[SerialPressureReader] auto-detected {detector.DetectedBits}-bit");

                    // Forward the buffered bytes from the detected header onward so
                    // the frame decoder (which also selects the protocol by header)
                    // sees the complete start of the stream.
                    int remaining = detector.RemainingAfter(detector.MatchPosition);
                    if (remaining > 0)
                    {
                        var buffered = new byte[remaining];
                        detector.CopyRemaining(detector.MatchPosition, buffered, 0);
                        _decoder?.Feed(buffered, 0, buffered.Length);
                    }
                }
            }
            else
            {
                _decoder?.Feed(data, offset, count);
            }
        }

        static string ResolvePort(string requested, string[] available)
        {
            if (!string.IsNullOrEmpty(requested)) return requested;
            return available.Length > 0 ? available[available.Length - 1] : null;
        }

        public void Close()
        {
            _bridge?.Close();
            _decoder?.Dispose();
            _decoder = null;
            _bridge = null;
        }

        private void UpdateData(int[] data)
        {
            if (_sourceMap != null && data != null)
            {
                if (data.Length == _sourceMap.Length)
                {
                    // One buffer per reader: the published array is overwritten by
                    // the next frame, matching DualSerialPressureReader's _merged.
                    if (_oriented == null || _oriented.Length != data.Length)
                        _oriented = new int[data.Length];
                    BoardOrientations.Apply(data, _sourceMap, _oriented);
                    data = _oriented;
                }
                else
                {
                    Debug.LogWarning(
                        $"[SerialPressureReader] 帧长度 {data.Length} 与朝向表 {_sourceMap.Length} 不一致，跳过旋转");
                }
            }

            _data = data;
            _touches = null;
            _touchPoints = null;
            _solidPieces = null;
            _tShapes = null;
            OnFrame?.Invoke(data, _config.RowCount, _config.ColCount);
        }

        public PressureInfo[] GetPressureInfo(RadiusMode mode = RadiusMode.Direction, bool enableFilter = false)
        {
            if (_data != null && _touches == null)
            {
                _touches = PressureAnalyzer.GetPressureInfo(_data, _config.RowCount, _config.ColCount, mode, enableFilter);
            }
            return _touches;
        }

        /// <summary>
        /// Sub-cell touch points from the ported nlapp pressure-touch detector
        /// (Gaussian blur → local maxima → connected-peak reduction → pressure-bridge
        /// merge → filters → weighted centroid). Cached per frame.
        /// </summary>
        public TouchPoint[] GetTouchPoints()
        {
            if (_data != null && _touchPoints == null)
            {
                _touchPoints = _touchDetector.Detect(_data, _config.RowCount, _config.ColCount);
            }
            return _touchPoints;
        }

        public PieceInfo[] GetPieceInfo()
        {
            if (_data != null && _solidPieces == null)
            {
                var detected = PressureAnalyzer.GetPieceInfo(_data, _config.RowCount, _config.ColCount);
                _solidPieces = _pieceTracker.Track(detected);
            }
            return _solidPieces;
        }

        /// <summary>
        /// T-shaped stamps (印章) detected in the current frame, with their 4-bit id.
        /// Cached per frame like <see cref="GetPressureInfo"/> / <see cref="GetPieceInfo"/>,
        /// so the detector's once-per-frame EMA contract is respected.
        /// </summary>
        public TShapeInfo[] GetTShapes()
        {
            if (_data != null && _tShapes == null)
            {
                _tShapes = TShapeDetector.GetTShapes(_data, _config.RowCount, _config.ColCount);
            }
            return _tShapes;
        }
    }
}

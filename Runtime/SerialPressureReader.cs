using DeviceLink;
using UnityEngine;

namespace DevicePipe
{
    public class SerialPressureReader
    {
        public event System.Action<int[], int, int> OnFrame;

        readonly ProtocolConfig _config;
        SerialBridge _bridge;
        FrameDecoder _decoder;
        BitsPerSampleDetector _detector;

        int[] _data;
        PressureInfo[] _touches;
        PieceInfo[] _solidPieces;
        TShapeInfo[] _tShapes;
        readonly PieceTracker _pieceTracker = new PieceTracker();

        public bool IsOpen => _bridge != null && _bridge.IsOpen;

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
            : this(new ProtocolConfig
            {
                HeaderHex = "A55A01",
                BitsPerSample = 16,
                HeaderByteLength = 3,
                Checksum = ChecksumType.CRC16_Modbus,
                RowCount = row,
                ColCount = col,
                SkipChecksum = true,
            }) { }

        public SerialPressureReader(ProtocolConfig config)
        {
            _config = config;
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
                    _config.BitsPerSample = _detector.DetectedBits;
                    Debug.Log($"[SerialPressureReader] auto-detected {_detector.DetectedBits}-bit");
                    _detector = null;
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
            _data = data;
            _touches = null;
            _solidPieces = null;
            _tShapes = null;
            OnFrame?.Invoke(data, _config.RowCount, _config.ColCount);
        }

        public PressureInfo[] GetPressureInfo(RadiusMode mode = RadiusMode.Direction, bool enableFilter = false)
        {
            if (_data != null && _touches == null)
            {
                // PressureAnalyzer's (width, height) is (columns, rows); the
                // protocol config stores rows/cols in the other order.
                _touches = PressureAnalyzer.GetPressureInfo(_data, _config.ColCount, _config.RowCount, mode, enableFilter);
            }
            return _touches;
        }

        public PieceInfo[] GetPieceInfo()
        {
            if (_data != null && _solidPieces == null)
            {
                var detected = PressureAnalyzer.GetPieceInfo(_data, _config.ColCount, _config.RowCount);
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
                // TShapeDetector also takes (width, height) = (columns, rows).
                _tShapes = TShapeDetector.GetTShapes(_data, _config.ColCount, _config.RowCount);
            }
            return _tShapes;
        }
    }
}

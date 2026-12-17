using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;

namespace DevicePipe
{
    /// <summary>
    /// Parses a byte stream into protocol frames.
    /// Multi-frame batch decode — one Feed() call processes ALL complete frames in the buffer.
    ///
    /// Two pressure-panel protocols are recognized by their 3-byte header marker:
    ///   A5 5A 01 — legacy fixed frame (configured by <see cref="ProtocolConfig"/>);
    ///   A5 5A 21 — V2.1 frame (10-byte header with header CRC, payload CRC,
    ///               8-bit raw or sparse pressure matrix, non-pressure frames ignored).
    /// </summary>
    public class FrameDecoder
    {
        readonly ProtocolConfig _config;
        readonly RingBuffer _buffer;

        int _parsedFrames;
        int _badFrames;
        int _droppedFrames; // frames evicted from queue (main thread too slow)

        // FPS measurement (EMA updated continuously)
        readonly System.Diagnostics.Stopwatch _sw = System.Diagnostics.Stopwatch.StartNew();
        int _lastFpsFrames;
        float _emaFps;

        // Raw wire throughput (bytes-based, independent of parse success)
        readonly System.Diagnostics.Stopwatch _byteSw = System.Diagnostics.Stopwatch.StartNew();
        long _totalBytesFed;
        long _lastBytesFed;
        float _emaByteRate;

        // ── Pipeline latency tracking ──

        struct TimedFrame
        {
            public int[] Data;
            public long FeedTick;   // Stopwatch tick when Feed() was called
            public long ParseTick;  // Stopwatch tick when TryDecode finished parsing
        }

        /// <summary>Parsed frames waiting to be consumed by main thread.</summary>
        readonly System.Collections.Concurrent.ConcurrentQueue<TimedFrame> _frameQueue = new();

        /// <summary>Max queued frames before oldest is evicted (backpressure).</summary>
        const int MaxQueueSize = 4;

        long _lastFeedTick;
        long _lastFeedTick_us;
        long _lastQueueWait_us;
        long _lastDispatch_us;
        long _lastTotal_us;

        /// <summary>Last frame pipeline latency breakdown (microseconds). (parse, queue, dispatch, total).</summary>
        public (long parseUs, long queueUs, long dispatchUs, long totalUs) LastFrameLatency =>
            (_lastFeedTick_us, _lastQueueWait_us, _lastDispatch_us, _lastTotal_us);

        public System.Action<int[]> OnFrame;

        public int ParsedFrameCount => _parsedFrames;
        public int BadFrameCount => _badFrames;

        /// <summary>Frames evicted from the output queue (main thread not keeping up).</summary>
        public int DroppedFrameCount => _droppedFrames;

        public int BufferedByteCount => _buffer.Count;
        public int QueuedFrameCount => _frameQueue.Count;

        /// <summary>Estimated frames per second (EMA smoothed, updates continuously).</summary>
        public float FramesPerSecond
        {
            get
            {
                long elapsed = _sw.ElapsedMilliseconds;
                if (elapsed > 50) // don't update too aggressively, avoid jitter
                {
                    float instant = (_parsedFrames - _lastFpsFrames) / (elapsed / 1000f);
                    float alpha = 0.2f; // EMA smoothing — fast response, low noise
                    if (_emaFps <= 0) _emaFps = instant;
                    else _emaFps += (instant - _emaFps) * alpha;
                }

                if (elapsed >= 1000)
                {
                    _lastFpsFrames = _parsedFrames;
                    _sw.Restart();
                }

                return _emaFps;
            }
        }

        public event Action<string> OnError;

        public FrameDecoder(ProtocolConfig config)
        {
            _config = config ?? throw new ArgumentNullException(nameof(config));
            _buffer = new RingBuffer(230400);
            _buffer.OnOverflow += () => OnError?.Invoke(
                $"[RingBuffer] 溢出! 容量={_buffer.Capacity} 溢出次数={_buffer.OverflowCount} 丢弃字节={_buffer.OverflowBytes}");
            FrameDecoderRunner.Add(this);
        }

        public void Dispose()
        {
            FrameDecoderRunner.Remove(this);
            OnFrame = null;
        }

        public void Feed(byte[] data) => Feed(data, 0, data.Length);

        public void Feed(byte[] data, int offset, int count)
        {
            if (count <= 0) return;
            _lastFeedTick = System.Diagnostics.Stopwatch.GetTimestamp();
            _totalBytesFed += count;
            _buffer.Write(data, offset, count);
            TryDecode();
        }

        /// <summary>Total bytes ever fed to this decoder.</summary>
        public long TotalBytesFed => _totalBytesFed;

        /// <summary>Bytes-per-second throughput (EMA smoothed, from raw Feed calls).</summary>
        public float ByteThroughput
        {
            get
            {
                long elapsed = _byteSw.ElapsedMilliseconds;
                if (_byteSw.Elapsed.TotalSeconds > 2 && _emaByteRate <= 0)
                {
                    // initial seed from cumulative average
                    _emaByteRate = _totalBytesFed / (float)_byteSw.Elapsed.TotalSeconds;
                }
                if (elapsed >= 200)
                {
                    float instant = (_totalBytesFed - _lastBytesFed) / (elapsed / 1000f);
                    float alpha = 0.3f;
                    if (_emaByteRate <= 0) _emaByteRate = instant;
                    else _emaByteRate += (instant - _emaByteRate) * alpha;
                    _lastBytesFed = _totalBytesFed;
                    _byteSw.Restart();
                }
                return _emaByteRate;
            }
        }

        /// <summary>
        /// Estimated frame rate from wire throughput = ByteThroughput / bytesPerFrame.
        /// Independent of parse success — measures what the hardware is sending.
        /// </summary>
        public float WireFrameRate
        {
            get
            {
                float bps = ByteThroughput;
                if (bps <= 0) return 0;
                int bytesPerFrame = _config.HeadLen
                    + _config.RowCount * _config.ColCount * (_config.BitsPerSample / 8)
                    + ChecksumLen();
                return bytesPerFrame > 0 ? bps / bytesPerFrame : 0;
            }
        }

        public void Reset()
        {
            _buffer.Clear();
            _parsedFrames = 0;
            _badFrames = 0;
            _droppedFrames = 0;
        }

        // ── Scratch buffers ──
        // Large enough for any frame the ring buffer can hold (e.g. 100×200 8-bit V2.1
        // raw frame is ~20 KB, 100×100@16bit legacy frame ~20 KB).
        byte[] _readBuf = new byte[230400];
        // _scanBuf: smaller buffer for header scanning — avoids per-byte lock calls
        byte[] _scanBuf = new byte[4096];

        // ── Frame format constants (A55A01 legacy protocol) ──
        // Byte layout: [A5][5A][01] [len_lo][len_hi] [gap] [data...] [checksum...]
        // header=3, length_field=2, gap=1 → HeadLen=6
        const int HEADER_A5 = 0;
        const int HEADER_5A = 1;
        const int HEADER_01 = 2;
        const int LEN_LO    = 3;
        const int LEN_HI    = 4;

        // ── Frame format constants (A55A21 V2.1 protocol) ──
        // [A5][5A][21][msg_id][board_id][data_type][frame_len_lo][frame_len_hi]
        // [reserved][header_crc] [payload...] [payload_crc_lo][payload_crc_hi]
        // frame_len = 10-byte header + payload (excluding trailing 2-byte CRC).
        const int VERSION_LEGACY = 0x01;
        const int VERSION_V21 = 0x21;
        const int V21_HEADER_LEN = 10;
        const int V21_PRESSURE_HEADER_LEN = 6; // frame_seq(u16) + timestamp_ms(u32)
        const int V21_CRC_LEN = 2;
        const int V21_MSG_PRESSURE = 0x01;
        const int V21_DATA_RAW = 0x01;
        const int V21_DATA_SPARSE = 0x02;

        static ushort ReadLe16(byte[] data, int offset) =>
            (ushort)(data[offset] | (data[offset + 1] << 8));

        static ushort Crc16Modbus(byte[] data, int offset, int length)
        {
            ushort crc = 0xFFFF;
            int end = offset + length;
            for (int i = offset; i < end; i++)
                crc = (ushort)((crc >> 8) ^ _crc16Table[(crc ^ data[i]) & 0xFF]);
            return crc;
        }

        /// <summary>
        /// Decode ALL complete frames currently in the ring buffer.
        /// Loops until no more full frames are available, minimizing per-frame lock overhead.
        /// Protocol version is selected per frame from the A5 5A nn header marker.
        /// </summary>
        void TryDecode()
        {
            int checksumLen = ChecksumLen();

            while (_buffer.Count >= 3)
            {
                // ── Phase 1: Peek header region ──
                int peekLen = Math.Min(_buffer.Count, _scanBuf.Length);
                _buffer.ReadBatch(_scanBuf, 0, peekLen);

                // ── Phase 2: Find A5 5A 01 or A5 5A 21 header ──
                int headerPos = -1;
                int version = 0;
                int scanEnd = peekLen - 2;
                for (int i = 0; i < scanEnd; i++)
                {
                    if (_scanBuf[i] != 0xA5 || _scanBuf[i + 1] != 0x5A) continue;
                    int v = _scanBuf[i + 2];
                    if (v != VERSION_LEGACY && v != VERSION_V21) continue;
                    headerPos = i;
                    version = v;
                    break;
                }

                if (headerPos < 0)
                {
                    // No header found in scanned region.
                    // Safely discard all but the last 2 bytes (could be partial A5 5A).
                    int discard = Math.Max(peekLen - 2, 1);
                    _buffer.Discard(discard);
                    continue;
                }

                // Header found — discard garbage before it
                if (headerPos > 0)
                {
                    _buffer.Discard(headerPos);
                    continue;
                }

                if (version == VERSION_V21)
                {
                    // false = incomplete frame left buffered; stop until more bytes arrive.
                    if (!TryDecodeV21()) return;
                    continue;
                }

                // ── Phase 3 (legacy): Header at position 0 — parse frame length ──
                if (peekLen < 5) return; // need length field
                int rawLen = _scanBuf[LEN_LO] + _scanBuf[LEN_HI] * 256;
                int dataBytes = rawLen - _config.HeadLen;
                if (dataBytes <= 0)
                {
                    _buffer.Discard(1); // bogus frame, skip one byte and re-scan
                    continue;
                }

                int frameByteLen = _config.HeadLen + dataBytes + checksumLen;
                if (frameByteLen <= 0 || frameByteLen > _readBuf.Length)
                {
                    _buffer.Discard(1);
                    continue;
                }

                if (_buffer.Count < frameByteLen)
                    return; // Incomplete frame — wait for more data

                // ── Phase 4: Read entire frame in one batch ──
                _buffer.ReadBatch(_readBuf, 0, frameByteLen);

                // ── Phase 5: Checksum + extract ──
                ProcessFrame(frameByteLen);

                // ── Phase 6: Discard consumed frame, loop for next ──
                _buffer.Discard(frameByteLen);
            }
        }

        /// <summary>
        /// Decode one V2.1 frame whose A5 5A 21 header is at buffer offset 0.
        /// Returns false when the frame is incomplete and must wait for more bytes;
        /// returns true after consuming a frame or skipping bad bytes (caller loops).
        /// </summary>
        bool TryDecodeV21()
        {
            if (_buffer.Count < V21_HEADER_LEN) return false; // incomplete header

            // _scanBuf was refreshed by TryDecode; peekLen >= V21_HEADER_LEN here.
            if ((Crc16Modbus(_scanBuf, 0, 9) & 0xFF) != _scanBuf[9])
            {
                // Invalid header CRC: skip one byte and resync.
                _badFrames++;
                _buffer.Discard(1);
                return true;
            }

            int length = ReadLe16(_scanBuf, 6);
            if (length < V21_HEADER_LEN)
            {
                _buffer.Discard(1);
                return true;
            }
            int frameByteLen = length + V21_CRC_LEN;
            if (frameByteLen <= 0 || frameByteLen > _readBuf.Length)
            {
                _buffer.Discard(1);
                return true;
            }
            if (_buffer.Count < frameByteLen)
                return false; // incomplete frame — wait for more bytes

            _buffer.ReadBatch(_readBuf, 0, frameByteLen);

            int payloadBytes = length - V21_HEADER_LEN;
            ushort storedCrc = ReadLe16(_readBuf, length);
            if (Crc16Modbus(_readBuf, V21_HEADER_LEN, payloadBytes) != storedCrc)
            {
                // Invalid payload CRC: skip one byte and resync.
                _badFrames++;
                _buffer.Discard(1);
                return true;
            }

            ProcessV21Frame(length);
            _buffer.Discard(frameByteLen);
            return true;
        }

        /// <summary>Decode the validated payload of one V2.1 frame sitting in _readBuf.</summary>
        void ProcessV21Frame(int length)
        {
            int payloadBytes = length - V21_HEADER_LEN;

            // Control/status frames are valid but not pressure samples — consume and ignore.
            if (_readBuf[3] != V21_MSG_PRESSURE)
                return;

            int total = _config.RowCount * _config.ColCount;
            if (total <= 0 || payloadBytes < V21_PRESSURE_HEADER_LEN)
            {
                _badFrames++;
                return;
            }

            int dataType = _readBuf[5];
            int dataStart = V21_HEADER_LEN + V21_PRESSURE_HEADER_LEN;
            int dataBytes = payloadBytes - V21_PRESSURE_HEADER_LEN;
            int[] result = new int[total];
            bool valid = true;

            if (dataType == V21_DATA_RAW)
            {
                if (dataBytes != total)
                {
                    valid = false;
                }
                else
                {
                    for (int i = 0; i < total; i++)
                        result[i] = _readBuf[dataStart + i];
                }
            }
            else if (dataType == V21_DATA_SPARSE)
            {
                // Sparse data is zero-filled first, then overlaid with runs:
                // [seg_len(u16 LE)][offset(u16 LE)][values...], offset in matrix bytes.
                int pos = dataStart;
                int end = V21_HEADER_LEN + payloadBytes;
                while (pos < end)
                {
                    if (pos + 4 > end)
                    {
                        valid = false;
                        break;
                    }
                    int run = ReadLe16(_readBuf, pos);
                    int offset = ReadLe16(_readBuf, pos + 2);
                    pos += 4;
                    if (run > end - pos || offset > total || run > total - offset)
                    {
                        valid = false;
                        break;
                    }
                    for (int i = 0; i < run; i++)
                        result[offset + i] = _readBuf[pos + i];
                    pos += run;
                }
            }
            else
            {
                valid = false;
            }

            if (!valid)
            {
                // Header/payload CRC matched, so consume the whole frame but emit nothing.
                _badFrames++;
                return;
            }

            // V2.1 frames deliver rows in the opposite order from what the existing
            // DevicePipe consumers (legacy A5 5A 01 orientation maps, board tiling and
            // PressureAnalyzer) expect. Normalize here so downstream code stays
            // protocol-agnostic. (nlapp does not flip because it consumes V2.1
            // coordinates directly.)
            int rows = _config.RowCount;
            int cols = _config.ColCount;
            for (int topRow = 0, bottomRow = rows - 1; topRow < bottomRow; topRow++, bottomRow--)
            {
                int top = topRow * cols;
                int bottom = bottomRow * cols;
                for (int col = 0; col < cols; col++)
                {
                    int tmp = result[top + col];
                    result[top + col] = result[bottom + col];
                    result[bottom + col] = tmp;
                }
            }

            _parsedFrames++;
            EnqueueFrame(result, System.Diagnostics.Stopwatch.GetTimestamp());
        }

        /// <summary>Process one complete frame sitting in _readBuf[0..frameByteLen-1].</summary>
        void ProcessFrame(int frameByteLen)
        {
            bool checksumOk = _config.SkipChecksum || SumCheck(_readBuf, 0, frameByteLen);
            long parseTick = System.Diagnostics.Stopwatch.GetTimestamp();

            if (!checksumOk)
            {
                _badFrames++;
                if (_badFrames <= 5)
                    DumpChecksumFail(frameByteLen);
                return;
            }

            _parsedFrames++;

            int total = _config.RowCount * _config.ColCount;
            int bitsPerSample = _config.BitsPerSample;
            int dataStart = _config.HeadLen;
            int[] result = new int[total];

            if (bitsPerSample == 8)
            {
                for (int i = 0; i < total; i++)
                    result[i] = _readBuf[dataStart + i];
            }
            else // 16-bit: scale 12-bit ADC (0-4095) → 8-bit (0-255), integer math
            {
                for (int i = 0; i < total; i++)
                {
                    int off = dataStart + i * 2;
                    // val ∈ [0, 4095]; val * 255 / 4096 fits in int, no float overhead
                    result[i] = ((_readBuf[off] + _readBuf[off + 1] * 256) * 255) / 4096;
                }
            }

            EnqueueFrame(result, parseTick);
        }

        /// <summary>Enqueue with backpressure: drop oldest frames if main thread can't keep up.</summary>
        void EnqueueFrame(int[] result, long parseTick)
        {
            while (_frameQueue.Count >= MaxQueueSize)
            {
                _frameQueue.TryDequeue(out _);
                _droppedFrames++;
            }

            _frameQueue.Enqueue(new TimedFrame
            {
                Data = result,
                FeedTick = _lastFeedTick,
                ParseTick = parseTick
            });
        }

        // ── Header scan helper ──

        int FindHeaderInBuffer(byte[] buf, int len)
        {
            for (int i = 0; i < len - 2; i++)
                if (buf[i] == 0xA5 && buf[i + 1] == 0x5A && buf[i + 2] == 0x01)
                    return i;
            return -1;
        }

        // ══════════════════════════════════════════════════════════
        //  Checksum implementations (lookup-table based, O(1)/byte)
        // ══════════════════════════════════════════════════════════

        static readonly uint[] _crc32Table = BuildCrc32Table();

        static uint[] BuildCrc32Table()
        {
            var table = new uint[256];
            for (int i = 0; i < 256; i++)
            {
                uint crc = (uint)i << 24;
                for (int j = 0; j < 8; j++)
                    crc = (crc & 0x80000000) != 0 ? (crc << 1) ^ 0x04C11DB7 : crc << 1;
                table[i] = crc;
            }
            return table;
        }

        static readonly ushort[] _crc16Table = BuildCrc16Table();

        static ushort[] BuildCrc16Table()
        {
            var table = new ushort[256];
            for (int i = 0; i < 256; i++)
            {
                ushort crc = (ushort)i;
                for (int j = 0; j < 8; j++)
                    crc = (crc & 1) != 0 ? (ushort)((crc >> 1) ^ 0xA001) : (ushort)(crc >> 1);
                table[i] = crc;
            }
            return table;
        }

        bool SumCheck(byte[] cmd, int start, int len)
        {
            return _config.Checksum switch
            {
                ChecksumType.Sum16        => SumCheck_Sum16(cmd, start, len),
                ChecksumType.CRC16_Modbus => SumCheck_CRC16(cmd, start, len),
                ChecksumType.CRC32_Mpeg2  => SumCheck_CRC32(cmd, start, len),
                _ => false
            };
        }

        bool SumCheck_Sum16(byte[] cmd, int start, int len)
        {
            short temp = 0;
            for (int i = start; i < len + start - 2; i++)
                temp += (short)cmd[i];

            return cmd[start + len - 2] == (byte)(temp & 0xFF)
                && cmd[start + len - 1] == (byte)(temp >> 8 & 0xFF);
        }

        bool SumCheck_CRC16(byte[] cmd, int start, int len)
        {
            ushort crc = 0xFFFF;
            int end = len + start - 2;
            for (int i = start; i < end; i++)
                crc = (ushort)((crc >> 8) ^ _crc16Table[(crc ^ cmd[i]) & 0xFF]);

            var bytes = BitConverter.GetBytes(crc);
            return bytes[0] == cmd[start + len - 2] && bytes[1] == cmd[start + len - 1];
        }

        bool SumCheck_CRC32(byte[] cmd, int start, int len)
        {
            uint crc = 0xFFFFFFFF;
            int end = len + start - 4;
            for (int j = start; j < end; j++)
                crc = (crc << 8) ^ _crc32Table[(byte)(crc >> 24) ^ cmd[j]];

            byte crc3 = (byte)((crc >> 24) & 0xFF);
            byte crc2 = (byte)((crc >> 16) & 0xFF);
            byte crc1 = (byte)((crc >> 8) & 0xFF);
            byte crc0 = (byte)(crc & 0xFF);

            return cmd[start + len - 4] == crc3
                && cmd[start + len - 3] == crc2
                && cmd[start + len - 2] == crc1
                && cmd[start + len - 1] == crc0;
        }

        int ChecksumLen()
        {
            return _config.Checksum switch
            {
                ChecksumType.CRC32_Mpeg2 => 4,
                _ => 2
            };
        }

        // ── Diagnostics ──

        void DumpChecksumFail(int frameByteLen)
        {
            var sb = new System.Text.StringBuilder();
            sb.AppendLine($"校验失败 #{_badFrames}: chk={_config.Checksum} bits={_config.BitsPerSample} len={frameByteLen}");

            if (_config.Checksum == ChecksumType.CRC16_Modbus)
            {
                ushort crc = 0xFFFF;
                for (int i = 0; i < frameByteLen - 2; i++)
                    crc = (ushort)((crc >> 8) ^ _crc16Table[(crc ^ _readBuf[i]) & 0xFF]);
                sb.AppendLine($"  Computed: {crc:X4}  Expected: {_readBuf[frameByteLen - 2]:X2}{_readBuf[frameByteLen - 1]:X2}");
            }
            else if (_config.Checksum == ChecksumType.Sum16)
            {
                short t = 0; for (int i = 0; i < frameByteLen - 2; i++) t += (short)_readBuf[i];
                sb.AppendLine($"  Computed: {(byte)(t & 0xFF):X2}{(byte)(t >> 8):X2}  Expected: {_readBuf[frameByteLen - 2]:X2}{_readBuf[frameByteLen - 1]:X2}");
            }

            sb.Append("  Hex: ").AppendLine(BitConverter.ToString(_readBuf, 0, Math.Min(frameByteLen, 64)).Replace("-", " "));
            OnError?.Invoke(sb.ToString());
        }

        // ══════════════════════════════════════════════════════════
        //  Main-thread dispatch
        // ══════════════════════════════════════════════════════════

        public void Update()
        {
            long freq = System.Diagnostics.Stopwatch.Frequency;
            while (_frameQueue.TryDequeue(out var tf))
            {
                long dequeueTick = System.Diagnostics.Stopwatch.GetTimestamp();
                OnFrame?.Invoke(tf.Data);
                long doneTick = System.Diagnostics.Stopwatch.GetTimestamp();

                _lastFeedTick_us  = (tf.ParseTick - tf.FeedTick) * 1_000_000 / freq;
                _lastQueueWait_us = (dequeueTick - tf.ParseTick) * 1_000_000 / freq;
                _lastDispatch_us  = (doneTick - dequeueTick) * 1_000_000 / freq;
                _lastTotal_us     = (doneTick - tf.FeedTick) * 1_000_000 / freq;
            }
        }
    }

    public class FrameDecoderRunner : MonoBehaviour
    {
        private static FrameDecoderRunner _instance;
        private static FrameDecoderRunner Instance
        {
            get
            {
                if (_instance == null)
                {
                    var obj = new GameObject("FrameDecoderRunner");
                    DontDestroyOnLoad(obj);
                    _instance = obj.AddComponent<FrameDecoderRunner>();
                }
                return _instance;
            }
        }

        private List<FrameDecoder> _list = new List<FrameDecoder>();

        private void Update()
        {
            foreach (var node in _list)
                node.Update();
        }

        public static void Add(FrameDecoder decoder) { Instance._list.Add(decoder); }
        public static void Remove(FrameDecoder decoder) { Instance._list.Remove(decoder); }
    }
}

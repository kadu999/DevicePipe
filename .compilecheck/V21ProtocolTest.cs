using System;
using System.Collections.Generic;
using DevicePipe;

// Tests for dual-protocol FrameDecoder: legacy A5 5A 01 + V2.1 A5 5A 21.
static class V21ProtocolTest
{
    static int _failures;

    static void Check(bool cond, string name)
    {
        Console.WriteLine((cond ? "PASS  " : "FAIL  ") + name);
        if (!cond) _failures++;
    }

    public static int Run()
    {
        const int rows = 4, cols = 5, cells = rows * cols;

        // ── 1. V2.1 sparse frame split across two feeds ──
        var decoder = NewDecoder(rows, cols, out var frames);
        var sparse = new List<byte>();
        AppendSparse(sparse, 7, new byte[] { 100, 100, 100 });
        var sparseFrame = BuildV21Frame(0x01, 0x02, sparse.ToArray());
        decoder.Feed(sparseFrame, 0, 7);
        decoder.Update();
        Check(frames.Count == 0, "v21 partial frame does not emit");

        decoder.Feed(sparseFrame, 7, sparseFrame.Length - 7);
        decoder.Update();
        int flippedOffset = (rows - 1 - 7 / cols) * cols + (7 % cols);
        Check(frames.Count == 1 && frames[0].Length == cells
              && frames[0][flippedOffset] == 100 && frames[0][flippedOffset + 1] == 100
              && frames[0][flippedOffset + 2] == 100 && frames[0][7] == 0,
              "v21 sparse frame zero-fills, overlays and normalizes row order");

        // ── 2. V2.1 raw frame → 8-bit values, rows reversed to legacy order ──
        var rawData = new byte[cells];
        for (int i = 0; i < cells; i++) rawData[i] = (byte)(i + 1);
        var rawFrame = BuildV21Frame(0x01, 0x01, rawData);
        decoder = NewDecoder(rows, cols, out frames);
        decoder.Feed(rawFrame);
        decoder.Update();
        Check(frames.Count == 1 && frames[0][0] == cells - cols + 1
              && frames[0][cells - 1] == cols,
              "v21 raw frame decodes 8-bit matrix with legacy row order");

        // ── 3. empty sparse frame emits all zeros; control frame ignored ──
        decoder = NewDecoder(rows, cols, out frames);
        var control = BuildV21Frame(0x02, 0x00, new byte[] { (byte)'o', (byte)'k' });
        var empty = BuildV21Frame(0x01, 0x02, Array.Empty<byte>());
        decoder.Feed(Concat(control, empty));
        decoder.Update();
        Check(frames.Count == 1 && AllZero(frames[0]),
              "v21 control frame ignored, empty sparse frame emits zeros");

        // ── 4. bad header/payload CRC and out-of-range sparse skip and resync ──
        badHeader = BuildV21Frame(0x01, 0x02, sparse.ToArray(), corruptHeader: true);
        badPayload = BuildV21Frame(0x01, 0x02, sparse.ToArray(), corruptPayload: true);
        var badSparseData = new List<byte>();
        AppendSparse(badSparseData, cells - 2, new byte[] { 1, 2, 3 });
        var badSparse = BuildV21Frame(0x01, 0x02, badSparseData.ToArray());
        decoder = NewDecoder(rows, cols, out frames);
        decoder.Feed(Concat(badHeader, badPayload, badSparse, sparseFrame));
        decoder.Update();
        Check(frames.Count == 1 && frames[0][flippedOffset] == 100,
              "v21 bad frames skipped and next valid frame resynced");
        Check(decoder.BadFrameCount >= 3, "v21 CRC/range failures counted as bad frames");

        // ── 5. mixed stream: legacy A5 5A 01 and V2.1 A5 5A 21 ──
        var legacyData = new byte[cells];
        for (int i = 0; i < cells; i++) legacyData[i] = (byte)(200 - i);
        var legacyFrame = BuildLegacyFrame(legacyData);
        decoder = NewDecoder(rows, cols, out frames, checksum: ChecksumType.CRC16_Modbus);
        decoder.Feed(Concat(legacyFrame, sparseFrame, legacyFrame));
        decoder.Update();
        Check(frames.Count == 3
              && frames[0][0] == 200 && frames[0][cells - 1] == 200 - (cells - 1)
              && frames[1][flippedOffset] == 100
              && frames[2][0] == 200,
              "legacy and V2.1 frames coexist by header marker");

        // ── 6. bits-per-sample auto detector recognizes A5 5A 21 as 8-bit ──
        var detector = new BitsPerSampleDetector(new byte[] { 0xA5, 0x5A, 0x01 }, 3, cells);
        var withGarbage = Concat(new byte[] { 0x11, 0x22 }, sparseFrame);
        bool detected = detector.Feed(withGarbage, 0, withGarbage.Length);
        byte[] remaining = new byte[detector.RemainingAfter(detector.MatchPosition)];
        detector.CopyRemaining(detector.MatchPosition, remaining, 0);
        Check(detected && detector.DetectedBits == 8 && detector.MatchPosition == 2
              && remaining.Length == sparseFrame.Length && remaining[2] == 0x21,
              "bits detector recognizes V2.1 header as fixed 8-bit");

        // ── 7. SerialPressureReader auto-detect forwards the detected V2.1 stream ──
        var reader = new SerialPressureReader(new ProtocolConfig
        {
            RowCount = rows,
            ColCount = cols,
            BitsPerSample = 16, // fallback like legacy configs; V2.1 must force 8-bit
            AutoDetectBitsPerSample = true,
            HeaderHex = "A55A01",
            HeaderByteLength = 3,
            HeadLen = 6,
            Checksum = ChecksumType.CRC16_Modbus,
            SkipChecksum = true,
        });
        int[] readerFrame = null;
        reader.OnFrame += (data, w, h) => readerFrame = (int[])data.Clone();
        reader.Open();
        var onDetect = typeof(SerialPressureReader).GetMethod("OnDetectData",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        onDetect.Invoke(reader, new object[] { sparseFrame, 0, sparseFrame.Length });
        var decoderField = typeof(SerialPressureReader).GetField("_decoder",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        ((FrameDecoder)decoderField.GetValue(reader)).Update();
        Check(readerFrame != null && readerFrame.Length == cells && readerFrame[flippedOffset] == 100,
              "reader auto-detect flushes V2.1 frame into decoder");
        reader.Close();

        return _failures;
    }

    static byte[] badHeader;
    static byte[] badPayload;

    static FrameDecoder NewDecoder(int rows, int cols, out List<int[]> frames,
                                   ChecksumType checksum = ChecksumType.CRC16_Modbus)
    {
        var list = new List<int[]>();
        frames = list;
        var decoder = new FrameDecoder(new ProtocolConfig
        {
            RowCount = rows,
            ColCount = cols,
            BitsPerSample = 8,
            HeadLen = 6,
            HeaderHex = "A55A01",
            HeaderByteLength = 3,
            Checksum = checksum,
            SkipChecksum = false,
        });
        decoder.OnFrame += data => list.Add(data);
        return decoder;
    }

    static byte[] BuildLegacyFrame(byte[] payload)
    {
        int frameLen = 6 + payload.Length + 2;
        var frame = new byte[frameLen];
        frame[0] = 0xA5; frame[1] = 0x5A; frame[2] = 0x01;
        int lengthField = 6 + payload.Length;
        frame[3] = (byte)(lengthField & 0xFF);
        frame[4] = (byte)(lengthField >> 8);
        frame[5] = 0;
        Array.Copy(payload, 0, frame, 6, payload.Length);
        ushort crc = Crc16(frame, 0, frameLen - 2);
        frame[frameLen - 2] = (byte)(crc & 0xFF);
        frame[frameLen - 1] = (byte)(crc >> 8);
        return frame;
    }

    static byte[] BuildV21Frame(byte msgId, byte dataType, byte[] data,
                                bool corruptHeader = false, bool corruptPayload = false)
    {
        int payloadLen = 6 + data.Length;
        int frameLen = 10 + payloadLen;
        var frame = new byte[frameLen + 2];
        frame[0] = 0xA5; frame[1] = 0x5A; frame[2] = 0x21;
        frame[3] = msgId; frame[4] = 0; frame[5] = dataType;
        frame[6] = (byte)(frameLen & 0xFF);
        frame[7] = (byte)((frameLen >> 8) & 0xFF);
        frame[8] = 0;
        byte hdrCrc = (byte)(Crc16(frame, 0, 9) & 0xFF);
        if (corruptHeader) hdrCrc ^= 0xFF;
        frame[9] = hdrCrc;
        // pressure sub-header: frame_seq(u16 LE) + timestamp_ms(u32 LE)
        frame[10] = 1; frame[11] = 0;
        frame[12] = 0x34; frame[13] = 0x12; frame[14] = 0; frame[15] = 0;
        if (data.Length > 0) Array.Copy(data, 0, frame, 16, data.Length);
        ushort crc = Crc16(frame, 10, payloadLen);
        if (corruptPayload) crc ^= 0xFFFF;
        frame[frameLen] = (byte)(crc & 0xFF);
        frame[frameLen + 1] = (byte)(crc >> 8);
        return frame;
    }

    static void AppendSparse(List<byte> dst, ushort offset, byte[] values)
    {
        dst.Add((byte)(values.Length & 0xFF));
        dst.Add((byte)(values.Length >> 8));
        dst.Add((byte)(offset & 0xFF));
        dst.Add((byte)(offset >> 8));
        dst.AddRange(values);
    }

    static ushort Crc16(byte[] data, int offset, int length)
    {
        ushort crc = 0xFFFF;
        for (int i = offset; i < offset + length; i++)
        {
            crc ^= data[i];
            for (int bit = 0; bit < 8; bit++)
                crc = (crc & 1) != 0 ? (ushort)((crc >> 1) ^ 0xA001) : (ushort)(crc >> 1);
        }
        return crc;
    }

    static byte[] Concat(params byte[][] parts)
    {
        int total = 0;
        foreach (var p in parts) total += p.Length;
        var result = new byte[total];
        int at = 0;
        foreach (var p in parts)
        {
            Array.Copy(p, 0, result, at, p.Length);
            at += p.Length;
        }
        return result;
    }

    static bool AllZero(int[] values)
    {
        foreach (var v in values) if (v != 0) return false;
        return true;
    }
}

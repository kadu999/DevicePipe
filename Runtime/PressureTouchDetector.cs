using System;
using System.Collections.Generic;

namespace DevicePipe
{
    /// <summary>A detected touch point in pressure-grid coordinates (sub-cell).</summary>
    public struct TouchPoint
    {
        public double x;
        public double y;
        /// <summary>Raw pressure peak (0..255).</summary>
        public int pressure;
        /// <summary>Square-expansion radius estimated on the smoothed matrix.</summary>
        public double radius;
        /// <summary>Cells >= cellFloor inside the 9x9 neighbourhood of the peak.</summary>
        public int cells;
        /// <summary>Cross-frame id (0 when not assigned).</summary>
        public int id;
    }

    /// <summary>
    /// Pressure matrix -> multi-touch detection, ported from nlapp's
    /// PressureTouchDetector (native/cpp/pressure_touch_detector.cpp):
    /// Gaussian blur -> local maxima -> 8-connected peak reduction -> pressure-bridge
    /// merge -> filters -> sub-cell centroid refinement.
    /// </summary>
    public class PressureTouchDetector
    {
        public class Config
        {
            public double Sigma = 1.0;
            public int Neighborhood = 3;
            public int Threshold = 12;
            public double ShapeThreshold = 1.5;
            public int MinCells = 2;
            public int CellFloor = 5;
            public double MinArea = 0;
            public int MinPressure = 12;
            public int MaxRadius = 50;
        }

        struct Peak
        {
            public int x;
            public int y;
            public double value;
        }

        static readonly int[] Dx8 = { 0, 1, 1, 1, 0, -1, -1, -1 };
        static readonly int[] Dy8 = { -1, -1, 0, 1, 1, 1, 0, -1 };

        readonly Config _config;
        int _rows;
        int _cols;
        float[] _tmp = Array.Empty<float>();
        float[] _smoothed = Array.Empty<float>();
        byte[] _mask = Array.Empty<byte>();
        byte[] _visited = Array.Empty<byte>();
        int[] _queue = Array.Empty<int>();
        double[] _kernel = Array.Empty<double>();
        int _kernelRadius = -1;

        public PressureTouchDetector() : this(new Config()) { }

        public PressureTouchDetector(Config config)
        {
            _config = config ?? new Config();
        }

        void Ensure(int rows, int cols)
        {
            if (_rows == rows && _cols == cols) return;
            _rows = rows;
            _cols = cols;
            int total = rows * cols;
            _tmp = new float[total];
            _smoothed = new float[total];
            _mask = new byte[total];
            _visited = new byte[total];
            _queue = new int[total];
        }

        double[] KernelFor(int radius)
        {
            if (_kernelRadius == radius) return _kernel;
            int size = radius * 2 + 1;
            _kernel = new double[size];
            double sum = 0.0;
            for (int i = 0; i < size; i++)
            {
                double x = i - radius;
                _kernel[i] = Math.Exp(-(x * x) / (2.0 * _config.Sigma * _config.Sigma));
                sum += _kernel[i];
            }
            for (int i = 0; i < size; i++) _kernel[i] /= sum;
            _kernelRadius = radius;
            return _kernel;
        }

        void Blur(int[] values, int rows, int cols, float[] output)
        {
            int radius = Math.Max(1, (int)Math.Ceiling(_config.Sigma * 3));
            double[] kernel = KernelFor(radius);

            for (int y = 0; y < rows; y++)
            {
                int rowBase = y * cols;
                for (int x = 0; x < cols; x++)
                {
                    double sum = 0.0, weight = 0.0;
                    for (int k = -radius; k <= radius; k++)
                    {
                        int sx = x + k;
                        if (sx < 0 || sx >= cols) continue;
                        double kv = kernel[k + radius];
                        sum += values[rowBase + sx] * kv;
                        weight += kv;
                    }
                    _tmp[rowBase + x] = weight > 0 ? (float)(sum / weight) : 0f;
                }
            }

            for (int y = 0; y < rows; y++)
            {
                int outBase = y * cols;
                for (int x = 0; x < cols; x++)
                {
                    double sum = 0.0, weight = 0.0;
                    for (int k = -radius; k <= radius; k++)
                    {
                        int sy = y + k;
                        if (sy < 0 || sy >= rows) continue;
                        double kv = kernel[k + radius];
                        sum += _tmp[sy * cols + x] * kv;
                        weight += kv;
                    }
                    output[outBase + x] = weight > 0 ? (float)(sum / weight) : 0f;
                }
            }
        }

        List<Peak> FindPeaks(int[] values, int rows, int cols)
        {
            int half = Math.Max(0, _config.Neighborhood / 2);
            var peaks = new List<Peak>();
            for (int y = 0; y < rows; y++)
            {
                int rowBase = y * cols;
                for (int x = 0; x < cols; x++)
                {
                    int index = rowBase + x;
                    if (values[index] <= _config.Threshold) continue;
                    float value = _smoothed[index];
                    if (value < _config.ShapeThreshold) continue;

                    bool isMax = true;
                    for (int dy = -half; dy <= half && isMax; dy++)
                    {
                        int ny = y + dy;
                        if (ny < 0 || ny >= rows) continue;
                        int baseIdx = ny * cols;
                        for (int dx = -half; dx <= half; dx++)
                        {
                            int nx = x + dx;
                            if (nx < 0 || nx >= cols) continue;
                            if (_smoothed[baseIdx + nx] > value)
                            {
                                isMax = false;
                                break;
                            }
                        }
                    }
                    if (isMax) peaks.Add(new Peak { x = x, y = y, value = value });
                }
            }
            return peaks;
        }

        List<Peak> ReduceComponents(List<Peak> peaks, int rows, int cols)
        {
            Array.Clear(_mask, 0, _rows * _cols);
            foreach (var peak in peaks)
                _mask[peak.y * cols + peak.x] = 1;

            var reduced = new List<Peak>();
            for (int seedY = 0; seedY < rows; seedY++)
            {
                int seedRowBase = seedY * cols;
                for (int seedX = 0; seedX < cols; seedX++)
                {
                    int seed = seedRowBase + seedX;
                    if (_mask[seed] == 0) continue;

                    _mask[seed] = 0;
                    int head = 0, tail = 0;
                    _queue[tail++] = seed;
                    int bestIndex = seed;
                    float bestValue = _smoothed[seed];

                    while (head < tail)
                    {
                        int index = _queue[head++];
                        int x = index % cols;
                        int y = index / cols;
                        for (int d = 0; d < 8; d++)
                        {
                            int nx = x + Dx8[d];
                            int ny = y + Dy8[d];
                            if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) continue;
                            int next = ny * cols + nx;
                            if (_mask[next] == 0) continue;
                            _mask[next] = 0;
                            _queue[tail++] = next;
                            if (_smoothed[next] > bestValue)
                            {
                                bestValue = _smoothed[next];
                                bestIndex = next;
                            }
                        }
                    }
                    reduced.Add(new Peak
                    {
                        x = bestIndex % cols,
                        y = bestIndex / cols,
                        value = bestValue
                    });
                }
            }
            return reduced;
        }

        List<Peak> MergeConnected(List<Peak> peaks, int[] values, int rows, int cols)
        {
            if (peaks.Count < 2) return peaks;

            int floor = Math.Max(1, _config.CellFloor);
            Array.Clear(_visited, 0, _rows * _cols);

            var sorted = new List<Peak>(peaks);
            sorted.Sort((a, b) => b.value.CompareTo(a.value));

            var kept = new List<Peak>();
            foreach (var peak in sorted)
            {
                int seed = peak.y * cols + peak.x;
                if (_visited[seed] != 0) continue;

                kept.Add(peak);
                int head = 0, tail = 0;
                _visited[seed] = 1;
                _queue[tail++] = seed;

                while (head < tail)
                {
                    int index = _queue[head++];
                    int x = index % cols;
                    int y = index / cols;
                    for (int d = 0; d < 8; d++)
                    {
                        int nx = x + Dx8[d];
                        int ny = y + Dy8[d];
                        if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) continue;
                        int next = ny * cols + nx;
                        if (_visited[next] != 0) continue;
                        if (values[next] < floor) continue;
                        _visited[next] = 1;
                        _queue[tail++] = next;
                    }
                }
            }
            return kept;
        }

        int RawPeak(int[] values, int cx, int cy, int rows, int cols)
        {
            int x0 = Math.Max(0, cx - 1);
            int x1 = Math.Min(cols - 1, cx + 1);
            int y0 = Math.Max(0, cy - 1);
            int y1 = Math.Min(rows - 1, cy + 1);
            int peak = 0;
            for (int y = y0; y <= y1; y++)
            {
                int rowBase = y * cols;
                for (int x = x0; x <= x1; x++)
                    peak = Math.Max(peak, values[rowBase + x]);
            }
            return peak;
        }

        int RawCellCount(int[] values, int cx, int cy, int rows, int cols)
        {
            const int radius = 4;
            int x0 = Math.Max(0, cx - radius);
            int x1 = Math.Min(cols - 1, cx + radius);
            int y0 = Math.Max(0, cy - radius);
            int y1 = Math.Min(rows - 1, cy + radius);
            int floor = _config.CellFloor;
            int count = 0;
            for (int y = y0; y <= y1; y++)
            {
                int rowBase = y * cols;
                for (int x = x0; x <= x1; x++)
                {
                    if (values[rowBase + x] >= floor) count++;
                }
            }
            return count;
        }

        double EstimateRadius(int cx, int cy, int rows, int cols)
        {
            int limit = Math.Min(_config.MaxRadius, Math.Max(rows, cols));
            int radius = 1;
            while (radius < limit)
            {
                int yMin = Math.Max(0, cy - radius);
                int yMax = Math.Min(rows - 1, cy + radius);
                int xMin = Math.Max(0, cx - radius);
                int xMax = Math.Min(cols - 1, cx + radius);

                bool below = false;
                for (int x = xMin; x <= xMax && !below; x++)
                {
                    if (_smoothed[yMin * cols + x] < 1.0f) below = true;
                    if (_smoothed[yMax * cols + x] < 1.0f) below = true;
                }
                for (int y = yMin; y <= yMax && !below; y++)
                {
                    if (_smoothed[y * cols + xMin] < 1.0f) below = true;
                    if (_smoothed[y * cols + xMax] < 1.0f) below = true;
                }

                if (below && radius > 1) break;
                radius++;
            }
            return radius;
        }

        (double x, double y) RefineSample(int[] values, int centerX, int centerY, int rows, int cols)
        {
            const int radius = 2;
            const double floorFraction = 0.3;
            int xReach = Math.Min(radius, Math.Min(centerX, cols - 1 - centerX));
            int yReach = Math.Min(radius, Math.Min(centerY, rows - 1 - centerY));

            int strongest = 0;
            for (int dy = -yReach; dy <= yReach; dy++)
            {
                int row = (centerY + dy) * cols;
                for (int dx = -xReach; dx <= xReach; dx++)
                    strongest = Math.Max(strongest, values[row + centerX + dx]);
            }
            if (strongest <= 0) return (centerX, centerY);

            double floor = strongest * floorFraction;
            double weight = 0.0, sumX = 0.0, sumY = 0.0;
            for (int dy = -yReach; dy <= yReach; dy++)
            {
                int row = (centerY + dy) * cols;
                for (int dx = -xReach; dx <= xReach; dx++)
                {
                    double sample = values[row + centerX + dx] - floor;
                    if (sample <= 0) continue;
                    weight += sample;
                    sumX += sample * (centerX + dx);
                    sumY += sample * (centerY + dy);
                }
            }
            if (weight <= 0) return (centerX, centerY);

            double x = Math.Clamp(sumX / weight, centerX - 1.0, centerX + 1.0);
            double y = Math.Clamp(sumY / weight, centerY - 1.0, centerY + 1.0);
            return (x, y);
        }

        /// <summary>Detect touches in a row-major matrix of length rows*cols.</summary>
        public TouchPoint[] Detect(int[] values, int rows, int cols)
        {
            if (values == null || rows <= 0 || cols <= 0 || values.Length < rows * cols)
                return Array.Empty<TouchPoint>();

            Ensure(rows, cols);
            Blur(values, rows, cols, _smoothed);

            var peaks = FindPeaks(values, rows, cols);
            if (peaks.Count == 0) return Array.Empty<TouchPoint>();
            var reduced = ReduceComponents(peaks, rows, cols);
            var merged = MergeConnected(reduced, values, rows, cols);

            var touches = new List<TouchPoint>();
            foreach (var peak in merged)
            {
                int raw = RawPeak(values, peak.x, peak.y, rows, cols);
                if (_config.MinPressure > 0 && raw < _config.MinPressure) continue;

                int cells = RawCellCount(values, peak.x, peak.y, rows, cols);
                if (_config.MinCells > 0 && cells < _config.MinCells) continue;

                double radius = EstimateRadius(peak.x, peak.y, rows, cols);
                if (_config.MinArea > 0 && Math.PI * radius * radius < _config.MinArea)
                    continue;

                var sample = RefineSample(values, peak.x, peak.y, rows, cols);
                touches.Add(new TouchPoint
                {
                    x = sample.x,
                    y = sample.y,
                    pressure = raw,
                    radius = radius,
                    cells = cells
                });
            }

            touches.Sort((a, b) => b.pressure.CompareTo(a.pressure));
            return touches.ToArray();
        }
    }
}

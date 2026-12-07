// ============================================================================
// 《模块导读：ApxSampleRateConverter.cs —— 高精度抗混叠采样率转换（SRC）工具箱》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：不同采样率的时域波形（如 96 kHz -> 48 kHz 抽取、44.1 kHz <-> 48 kHz 互转、
//      多频段分析中的 2:1 级联降采样，或声学分析中的粗略降速平均）。
//    - 下游：音频测量管线、重采样后 FFT、语音/声学测试（如 POLQA/PESQ 需重采样到 8/16/48 kHz）。
//    - 核心职责：提供三种复杂度递增的工业级重采样器——Boxcar 均值抽取、Parks-McClellan 等波纹
//      半带 2:1 抽取（>121 dB 阻带）+ 流式多相有理重采样器（PolyphaseRateChanger）、以及任意比率
//      97 抽头 Kaiser 窗 Sinc 重采样（>120 dB 旁瓣抑制）。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：把一张高像素照片缩小一半，如果直接隔行删像素（朴素抽样），细条纹衣服会出现刺眼的
//      摩尔纹（频谱混叠 Aliasing）；必须先用精准低通滤镜把高于新奈奎斯特频率 Fs_new / 2 的高频
//      彻底抹干净，再按新网格重新取样。
//    - 数学模型：
//      (a) 半带 FIR 滤波器（Half-Band Filter）：中心抽头 h[0] = 0.5，所有非零偶数下标 h[±2k] = 0，
//          幅频响应满足 H(ω) + H(π - ω) = 1，只需计算奇数抽头即可节省约 50% 乘法；本类用 Remez
//          交错算法（SolveEquirippleHalfBand）直接求解等波纹最优系数。
//      (b) 有理数多相重采样（L/M = up/down）：概念上先补 L-1 个零升采样、再过对称 FIR 低通、再每 M 点取 1 点；
//          多相分解把“乘以 0 的无效计算”和“随后要扔掉的输出点”全部跳过，在输入采样率上直接用滑动延时线完成。
//      (c) 任意比率加窗 Sinc：对降采样 ratio = Fs_src / Fs_dst > 1 自动把截止频率收紧到 0.92 / ratio，
//          防止高于新 Fs_dst / 2 的高频成分折返进音频带。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看最简单的 SimpleBoxcarDecimation 与任意比率 Resample；
//    (2) 再看 DecimateByTwo 与 DesignHalfBandHalfFilter（了解半带滤波器为何是 2:1 抽取的黄金标准）；
//    (3) 最后深入 PolyphaseRateChanger（理解多相卷积与流式跨块状态）及 SolveEquirippleHalfBand（Remez 迭代）。
// ============================================================================
namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 采样率转换引擎独立复刻（对齐 <c>AudioPrecision.Processing.SampleRateConversion</c> 的
/// <c>PolyphaseRateChanger</c>、<c>HalfBandRateChanger</c> 与 <c>BoxcarDecimator</c>）。
/// </summary>
public static class ApxSampleRateConverter
{
    /// <summary>对齐 <c>BoxcarDecimator.SimpleBoxcarDecimation</c>。</summary>
    // 最简单的整数倍均值抽取（等价于 1 阶 CIC / 矩形窗平均）：每 decimationFactor 个相邻点求算术平均。
    // 适用前提：仅用于极低频包络提取或高速粗降采样；由于矩形窗旁瓣仅 -13 dB，不可用于要求 >100 dB 阻带的音频频谱测试。
    public static double[] SimpleBoxcarDecimation(ReadOnlySpan<double> input, int decimationFactor, bool padToFullLength = false)
    {
        if (decimationFactor <= 0) throw new ArgumentOutOfRangeException(nameof(decimationFactor));
        int outCount = input.Length / decimationFactor;
        var output = new double[padToFullLength ? input.Length : outCount];
        double inv = 1.0 / decimationFactor;
        int cursor = 0;
        for (int j = 0; j < outCount; j++)
        {
            double sum = 0.0;
            for (int k = 0; k < decimationFactor; k++) sum += input[cursor++];
            output[j] = sum * inv;
        }
        return output;
    }

    /// <summary>
    /// 高阻带抑制（&gt;120 dB）半带抽取器（2:1 降采样，对齐 APx <c>HalfBandRateChanger</c> 121 dB 阻带规格）。
    /// </summary>
    // passbandNormalized 为相对原奈奎斯特的通带占比（默认 0.45，即保留到新采样率 Fs_new 的 0.45 倍 = 0.90·(Fs_new/2)）。
    public static double[] DecimateByTwo(ReadOnlySpan<double> input, double passbandNormalized = 0.45)
    {
        if (input.Length < 2) return [];
        var halfCoeffs = DesignHalfBandHalfFilter(passbandNormalized);
        var rc = new PolyphaseRateChanger(1, 1, 2, halfCoeffs.Length - 1, halfCoeffs);
        return rc.Process([input.ToArray()])[0];
    }

    // 线程安全缓存：Remez 求解 151 抽头半带滤波器只需算一次，后续相同规格直接克隆复用。
    private static readonly System.Collections.Concurrent.ConcurrentDictionary<(int HalfOddTaps, double Passband), double[]> HalfBandCache = new();

    /// <summary>
    /// 任意采样率抗混叠 Sinc 重采样（97 抽头 Kaiser 窗，halfLen = 48，beta = 13.5，&gt;120 dB 旁瓣抑制；
    /// 降采样时自动按比率缩放截止频率以防止混叠）。
    /// </summary>
    // 参数：sourceSampleRate = Fs_src（Hz），targetSampleRate = Fs_dst（Hz）。
    // 数学要点：
    //   - ratio = Fs_src / Fs_dst：每个输出样本在源序列上前移的样本步长；
    //   - 升采样（ratio < 1）时 cutoff = 0.92（保留源信号 92% 奈奎斯特带宽）；
    //     降采样（ratio > 1）时 cutoff = 0.92 / ratio，对应新奈奎斯特的 92%，严防高频混叠；
    //   - 每个输出点最后除以实际有效抽头和 wSum，确保信号首尾处直流增益仍严格为 1.0。
    public static double[] Resample(ReadOnlySpan<double> input, double sourceSampleRate, double targetSampleRate)
    {
        if (input.IsEmpty) return [];
        if (!(sourceSampleRate > 0) || !(targetSampleRate > 0))
            throw new ArgumentOutOfRangeException(nameof(sourceSampleRate));
        if (Math.Abs(sourceSampleRate - targetSampleRate) < 1e-9)
            return input.ToArray();

        double ratio = sourceSampleRate / targetSampleRate; // input step per output sample
        int outLen = Math.Max(1, (int)Math.Round(input.Length / ratio));
        double cutoff = ratio > 1.0 ? 0.92 / ratio : 0.92;
        const int halfLen = 48;
        const double beta = 13.5; // >120 dB sidelobe rejection
        double i0Beta = BesselI0(beta);
        var output = new double[outLen];

        for (int i = 0; i < outLen; i++)
        {
            double center = i * ratio;
            int kStart = Math.Max(0, (int)Math.Ceiling(center - halfLen));
            int kEnd = Math.Min(input.Length - 1, (int)Math.Floor(center + halfLen));
            double acc = 0.0, wSum = 0.0;
            for (int k = kStart; k <= kEnd; k++)
            {
                double x = k - center;
                double sinc = Math.Abs(x) < 1e-12 ? cutoff : Math.Sin(Math.PI * cutoff * x) / (Math.PI * x);
                double u = x / (halfLen + 1.0);
                double win = Math.Abs(u) >= 1.0 ? 0.0 : BesselI0(beta * Math.Sqrt(1.0 - u * u)) / i0Beta;
                double tap = sinc * win;
                acc += input[k] * tap;
                wSum += tap;
            }
            output[i] = wSum != 0.0 ? acc / wSum : 0.0;
        }
        return output;
    }

    /// <summary>
    /// 设计等波纹（Parks-McClellan / Remez）线性相位对称半带 FIR 半边系数（中心抽头 0.5，非零奇对称抽头满足 &gt;121 dB 阻带衰减）。
    /// 对 0.45 归一化通带给出 38 个非零奇半抽头（全长 151 抽头，半边长度 76，群延时精确为 75 输入样本，
    /// 与 APx <c>HalfBandRateChanger.FilterPassband0P45Atten122Db</c> 一致）。
    /// </summary>
    public static double[] DesignHalfBandHalfFilter(double passbandFraction = 0.45)
    {
        double fpFrac = Math.Clamp(passbandFraction, 0.125, 0.475);
        double df = 0.5 - fpFrac;
        // Bellanger 等波纹半带阶数估计：122 dB 对应 df=0.05 -> M=38 (151 taps, Delay=75),
        // df=0.25 -> M=7 (27 taps, Delay=13), df=0.375 -> M=4 (15 taps, Delay=7)。
        int m = Math.Abs(fpFrac - 0.45) < 1e-6 ? 38
            : Math.Abs(fpFrac - 0.25) < 1e-6 ? 7
            : Math.Abs(fpFrac - 0.125) < 1e-6 ? 4
            : Math.Max(4, (int)Math.Ceiling(1.9 / df));

        var cached = HalfBandCache.GetOrAdd((m, Math.Round(fpFrac, 6)), key => SolveEquirippleHalfBand(key.HalfOddTaps, key.Passband));
        return (double[])cached.Clone();
    }

    // Parks-McClellan / Remez 交错交换算法求等波纹半带滤波器：
    //   半带对称性保证了只要通带 [0, ω_p] 上误差 |H(ω) - 1| <= δ，阻带 [π - ω_p, π] 就自动满足 |H(ω)| <= δ！
    //   因此只需在 [0, ω_p] 上解 m + 1 个交错极值点方程：
    //       Σ_{k=1..m} a_k·cos((2k - 1)·ω_r) + (-1)^r · δ = 0.5,   r = 0..m
    //   每轮解线性方程组 -> 在密集频格上找局部极值并强制正负交替 -> 抛物线精修极值频率，
    //   直至最大纹波 maxErr 与理论等波纹 δ 相对差 < 1e-9，最后拆回半边时域抽头 h[-(2m-1)..0]。
    private static double[] SolveEquirippleHalfBand(int m, double passbandFraction)
    {
        // Half-band frequency response: H(w) = 0.5 + sum_{k=1..m} a_k * cos((2k-1)*w),
        // where a_k = 2 * h[2k-1]. Passband edge is f_p = passbandFraction * (Fs/2) / 2 -> omegaP = pi * passbandFraction.
        double omegaP = Math.PI * passbandFraction;
        int extCount = m + 1;
        var ext = new double[extCount];
        // Chebyshev initial extremal grid on [0, omegaP]
        for (int j = 0; j < extCount; j++)
            ext[j] = 0.5 * omegaP * (1.0 - Math.Cos(Math.PI * j / m));

        int gridSize = Math.Max(512, m * 64);
        var gridW = new double[gridSize];
        for (int g = 0; g < gridSize; g++)
            gridW[g] = omegaP * g / (gridSize - 1);

        var a = new double[m];
        var mat = new double[extCount, extCount];
        var rhs = new double[extCount];
        var err = new double[gridSize];

        for (int iter = 0; iter < 40; iter++)
        {
            for (int row = 0; row < extCount; row++)
            {
                double w = ext[row];
                for (int k = 0; k < m; k++)
                    mat[row, k] = Math.Cos((2 * k + 1) * w);
                mat[row, m] = (row & 1) == 0 ? 1.0 : -1.0;
                rhs[row] = 0.5;
            }

            var sol = SolveLinearSystem(mat, rhs);
            for (int k = 0; k < m; k++) a[k] = sol[k];
            double delta = Math.Abs(sol[m]);

            for (int g = 0; g < gridSize; g++)
            {
                double w = gridW[g];
                double val = 0.0;
                for (int k = 0; k < m; k++) val += a[k] * Math.Cos((2 * k + 1) * w);
                err[g] = 0.5 - val;
            }

            // Collect local extrema (including endpoints 0 and gridSize-1)
            var candidates = new List<int>(extCount + 4) { 0 };
            for (int g = 1; g < gridSize - 1; g++)
            {
                if ((err[g] >= err[g - 1] && err[g] >= err[g + 1] && err[g] > 0.0) ||
                    (err[g] <= err[g - 1] && err[g] <= err[g + 1] && err[g] < 0.0))
                {
                    candidates.Add(g);
                }
            }
            candidates.Add(gridSize - 1);

            // Enforce alternating signs by keeping strongest extremum in each run of same sign
            var alt = new List<int>(extCount + 2);
            foreach (int idx in candidates)
            {
                if (alt.Count == 0) { alt.Add(idx); continue; }
                int last = alt[^1];
                if (Math.Sign(err[idx]) == Math.Sign(err[last]))
                {
                    if (Math.Abs(err[idx]) > Math.Abs(err[last])) alt[^1] = idx;
                }
                else
                {
                    alt.Add(idx);
                }
            }

            // Trim to extCount by dropping smallest endpoint if extra extrema appeared
            while (alt.Count > extCount)
            {
                if (Math.Abs(err[alt[0]]) < Math.Abs(err[alt[^1]])) alt.RemoveAt(0);
                else alt.RemoveAt(alt.Count - 1);
            }

            if (alt.Count != extCount) break;

            double maxErr = 0.0;
            for (int j = 0; j < extCount; j++)
            {
                double eAbs = Math.Abs(err[alt[j]]);
                if (eAbs > maxErr) maxErr = eAbs;
            }

            // Refine each interior extremum quadratically on grid
            bool changed = false;
            for (int j = 0; j < extCount; j++)
            {
                int gi = alt[j];
                double newW = gridW[gi];
                if (gi > 0 && gi < gridSize - 1)
                {
                    double e0 = err[gi - 1], e1 = err[gi], e2 = err[gi + 1];
                    double denom = e0 - 2.0 * e1 + e2;
                    if (Math.Abs(denom) > 1e-24)
                    {
                        double shift = Math.Clamp(0.5 * (e0 - e2) / denom, -0.5, 0.5);
                        newW = gridW[gi] + shift * (omegaP / (gridSize - 1));
                    }
                }
                if (Math.Abs(newW - ext[j]) > 1e-12) changed = true;
                ext[j] = newW;
            }

            if (!changed || (delta > 0.0 && (maxErr - delta) / delta < 1e-9))
                break;
        }

        // Convert odd cosine weights a_k = 2 * h[2k-1] into half-filter [h[-(2m-1)], ..., h[-1], h[0]=0.5]
        int halfOrder = 2 * m - 1;
        var half = new double[halfOrder + 1];
        half[halfOrder] = 0.5;
        for (int k = 1; k <= m; k++)
        {
            int dist = 2 * k - 1;
            half[halfOrder - dist] = 0.5 * a[k - 1];
        }
        return half;
    }

    // 列主元高斯消元法求解小型稠密线性方程组 A·x = b（用于 Remez 每轮求余弦权重与纹波 δ）。
    private static double[] SolveLinearSystem(double[,] a, double[] b)
    {
        int n = b.Length;
        var m = (double[,])a.Clone();
        var rhs = (double[])b.Clone();

        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            double maxVal = Math.Abs(m[col, col]);
            for (int r = col + 1; r < n; r++)
            {
                double v = Math.Abs(m[r, col]);
                if (v > maxVal) { maxVal = v; pivot = r; }
            }
            if (pivot != col)
            {
                for (int c = col; c < n; c++) (m[col, c], m[pivot, c]) = (m[pivot, c], m[col, c]);
                (rhs[col], rhs[pivot]) = (rhs[pivot], rhs[col]);
            }

            double diag = m[col, col];
            if (Math.Abs(diag) < 1e-30) continue;
            for (int r = col + 1; r < n; r++)
            {
                double factor = m[r, col] / diag;
                for (int c = col + 1; c < n; c++) m[r, c] -= factor * m[col, c];
                rhs[r] -= factor * rhs[col];
            }
        }

        var x = new double[n];
        for (int r = n - 1; r >= 0; r--)
        {
            double sum = rhs[r];
            for (int c = r + 1; c < n; c++) sum -= m[r, c] * x[c];
            x[r] = Math.Abs(m[r, r]) > 1e-30 ? sum / m[r, r] : 0.0;
        }
        return x;
    }

    // 零阶修正贝塞尔函数 I₀(x)，用于 Kaiser 窗计算。
    private static double BesselI0(double x)
    {
        double sum = 1.0, term = 1.0, half = 0.5 * x;
        for (int k = 1; k <= 30; k++)
        {
            term *= (half / k) * (half / k);
            sum += term;
            if (term < 1e-16 * sum) break;
        }
        return sum;
    }
}

/// <summary>对齐 APx <c>PolyphaseRateChanger</c>（对称半边 FIR 多相有理重采样器，支持任意 up/dn 比率与流式多通道状态）。</summary>
// 内部结构亮点（镜像双倍展开系数数组）：
//   构造时将对称半边系数展开成全长 2n-1 脉冲响应，并在前部再镜像拼一份（总长 4n-1），
//   使得在循环延时线 _delayLine 上做卷积时，无需对滤波器下标做取模回绕，直接顺序步进 fi = fBase + t * _up！
//   跨块持久状态：_delayLine、_writePos、_phase、_accum 在连续 Process() 之间自动衔接，仅在 Reset() 清零。
public sealed class PolyphaseRateChanger
{
    private readonly int _channels;
    private readonly int _up;               // 升采样整数因子 L
    private readonly int _down;             // 降采样整数因子 M
    private readonly int _phaseTapLen;      // 每个多相分支上的抽头长度（等于循环延时线深度）
    private readonly double[]? _mirroredFilter; // 双份拼接的对称完整 FIR 系数（避免卷积内层循环取模）
    private double[][] _delayLine = [];     // 逐通道循环输入样本延时线（跨块保留历史）
    private int _writePos;                  // 循环延时线当前写入位置
    private int _phase;                     // 当前输出对应的多相子滤波器相位（0 .. _up - 1）
    private int _accum;                     // 整数比率相位累加器：每进 1 样本 +_up，每出 1 样本 -_down

    public double RateChangeFactor => (double)_up / _down;
    public double Delay { get; }            // 滤波器固有群延时（单位：输入样本数，线性相位 FIR 对齐时使用）

    // 1:1 直通（Bypass）构造器。
    public PolyphaseRateChanger(int numChannels)
    {
        _channels = Math.Max(1, numChannels);
        _up = 1;
        _down = 1;
        Delay = 0.0;
    }

    public PolyphaseRateChanger(int numChannels, int up, int down, double delay, double[] halfFilter)
    {
        if (numChannels < 1 || up < 1 || down < 1 || halfFilter.Length == 0)
            throw new ArgumentOutOfRangeException(nameof(halfFilter));
        _channels = numChannels;
        _up = up;
        _down = down;
        Delay = delay;
        int n = halfFilter.Length;
        _mirroredFilter = new double[4 * n - 1];
        Array.Copy(halfFilter, 0, _mirroredFilter, 2 * n - 1, n);
        Array.Copy(halfFilter, 0, _mirroredFilter, 3 * n - 1, n - 1);
        Array.Reverse(_mirroredFilter, 3 * n - 1, n - 1);
        Array.Copy(_mirroredFilter, 2 * n, _mirroredFilter, 0, 2 * n - 1);
        _phaseTapLen = (2 * n) / _up;
        Reset();
    }

    public void Reset()
    {
        if (_mirroredFilter is null) return;
        _delayLine = new double[_channels][];
        for (int c = 0; c < _channels; c++) _delayLine[c] = new double[_phaseTapLen];
        _writePos = 0;
        _phase = 0;
        _accum = 0;
    }

    // 流式多通道重采样：input[ch][n] -> output[ch][m]，其中每块精确产出 (_accum + inLen * _up) / _down 个样本。
    public double[][] Process(double[][] input)
    {
        if (_mirroredFilter is null) return input;
        int chCount = Math.Min(_channels, input.Length);
        int inLen = input[0].Length;
        int outLen = (_accum + inLen * _up) / _down;
        var output = new double[chCount][];
        for (int c = 0; c < chCount; c++) output[c] = new double[outLen];

        int outIdx = 0;
        for (int n = 0; n < inLen; n++)
        {
            for (int c = 0; c < chCount; c++)
                _delayLine[c][_writePos] = input[c][n];
            _writePos = (_writePos + 1) % _phaseTapLen;
            _accum += _up;
            while (_accum >= _down)
            {
                _phase = (_phase + _up - _down) % _up;
                if (_phase < 0) _phase += _up;
                int fBase = (_phaseTapLen - _writePos) * _up + _phase - 1;
                for (int c = 0; c < chCount; c++)
                {
                    double acc = 0.0;
                    var dl = _delayLine[c];
                    for (int t = 0; t < _phaseTapLen; t++)
                    {
                        int fi = fBase + t * _up;
                        if ((uint)fi < (uint)_mirroredFilter.Length)
                            acc += _mirroredFilter[fi] * dl[t];
                    }
                    output[c][outIdx] = acc;
                }
                outIdx++;
                _accum -= _down;
            }
        }
        return output;
    }
}

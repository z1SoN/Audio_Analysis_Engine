// ============================================================================
// 《模块导读》Dsp/ApxModulatedNoiseAnalyzer.cs —— 调制噪声（Noise Modulation / 噪声呼吸效应）分析器
// ============================================================================
// 【在内核中的定位】
// - 上游：Sequence 调制噪声测量（用于评估 Δ-Σ ADC/DAC、蓝牙/有损音频编解码器、D 类功放与降噪电路的动态底噪表现）。
// - 下游：独立使用梳状陷波、Constantinides 4 阶高通与 Bluestein 任意长度 FFT，输出无量纲噪声调制比。
// - 解决的核心问题：常规“静音底噪”测不出设备在播放语音/音乐时底噪随信号幅度起伏的“呼吸效应（Noise Pumping）”；
//   本模块用低频正弦激励驱动被测设备，并精准检测高频段本底噪声的包络是否被该低频信号同步调制。
//
// 【直观类比 -> 信号处理链路】
// - 就像在吹着低频大风的房间里，听远处的沙沙白噪声有没有跟着风声一阵强、一阵弱地“喘气”：
//   1. 整周期梳状陷波 y[n] = x[n] - x[n + P]（P = Fs / f_0）：把低频基波及其全部整数倍谐波彻底抵消清零，
//      同时让非周期的高频随机噪声原样通过（其“随 f_0 起伏的包络”完整保留！）；
//   2. 4 阶 Constantinides 高通滤波（弃去前 3 周期启动暂态）：只保留关注的高频噪声带，挡掉残余低频泄露；
//   3. 全波整流 |y[n]|：等效于包络检波器！若底噪平稳无调制，|y| 频谱除直流外平坦无峰；
//      若底噪被 f_0 同步调制，|y| 的频谱会在 f_0, 2f_0, ..., 5f_0 处冒出尖锐谱峰；
//   4. 整周期无窗 FFT（非 2 的幂时用 Bluestein 卷积 FFT）+ 前 5 次调制谐波均值与非谐波背景均值之比开方：
//      读数 ≈ 1 表示底噪平稳无调制，显著大于 1 则说明存在明显的噪声调制/呼吸效应。
//
// 【初学者推荐阅读顺序】
// 1. 先看 ProcessChannel()，把握 5 步串联数据流；
// 2. 再看 ApplyCombNotch() 与 FilterAndRectify()，理解为什么“相减就能消掉全部谐波却不消掉噪声包络”；
// 3. 最后看 BluesteinForward() 与 ComputeRatio()，掌握为何此处不能补零截断为 2 的幂而必须做精确整周期长度 DFT。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 调制噪声测量独立复刻（对齐 <c>AudioPrecision.Processing.Measurements.ModulatedNoise.ModulatedNoiseMeasurement</c>
/// 及 <c>Constantinides.ConstantinidesTransform</c>）。
/// 流程：整周期梳状陷波（基波 + 可选工频抑制）→ 4 阶 Constantinides 高通滤波（弃去前 3 周期瞬态）→ 全波整流 |x| → 无窗 FFT → 前 5 次调制谐波均值与非谐波噪声均值之比的平方根。
/// </summary>
public static class ApxModulatedNoiseAnalyzer
{
    // 4 阶 Butterworth 归一化原型（截止频率 ProtoCutoff = 0.5 Nyquist，即 Fs/4）两个二阶节的分母原型系数 a2
    private const double ProtoA2Stage1 = 0.03956612989658;
    private const double ProtoA2Stage2 = 0.44646269217169;
    private const double ProtoCutoff = 0.5;

    /// <summary>APx <c>Constantinides.ConstantinidesTransform</c> 二阶低通→高通极点映射。</summary>
    // Constantinides 数字域低通→高通全通频率变换：
    // 把原型截止 fProto（归一化到 Nyquist = 1.0）处的二阶极点 z⁻²·a2Proto 映射到目标高通截止 fNormalized，
    // 输出高通二阶节 H(z) = (1 - 2z⁻¹ + z⁻²) / (1 + a1·z⁻¹ + a2·z⁻²) 的分母系数 (a1, a2)。
    public static void ConstantinidesTransform(double fNormalized, double fProto, double a2Proto, out double a1, out double a2)
    {
        double alpha = Math.Sin(Math.PI * 0.5 * (fProto - fNormalized))
            / Math.Sin(Math.PI * 0.5 * (fProto + fNormalized));
        double alphaSq = alpha * alpha;
        double inv = 1.0 / (1.0 + alphaSq * a2Proto);
        a1 = inv * (-2.0 * alpha * (1.0 + a2Proto));
        a2 = inv * (alphaSq + a2Proto);
    }

    // 多通道批处理入口：对每个声道独立执行调制噪声分析，返回各声道的无量纲调制噪声比。
    public static double[] Process(double[][] acquisitions, double sampleRate, double fundamentalHz, double highPassHz, double lineRejectHz = 0.0)
    {
        var results = new double[acquisitions.Length];
        for (int i = 0; i < acquisitions.Length; i++)
            results[i] = ProcessChannel(acquisitions[i], sampleRate, fundamentalHz, highPassHz, lineRejectHz, out _);
        return results;
    }

    // 单通道调制噪声核心流水线：
    // - acquisition：输入时域波形（linear peak）；
    // - sampleRate：采样率 Fs（Hz）；
    // - fundamentalHz：低频调制基音频率 f_0（Hz，须保证 Fs / f_0 接近整数以便梳状陷波精准对零点）；
    // - highPassHz：高频噪声带的下限截止频率（Hz）；
    // - lineRejectHz：可选工频抑制频率（如 50/60 Hz，0 表示禁用）；
    // - filteredSignal：输出经梳状陷波与 4 阶高通后、整流前的残余噪声时域波形（用于诊断观测）。
    // 返回值：噪声调制比（无量纲，≈ 1.0 代表无调制，越大表示噪声受基音调制越严重）。
    public static double ProcessChannel(ReadOnlySpan<double> acquisition, double sampleRate, double fundamentalHz,
        double highPassHz, double lineRejectHz, out double[] filteredSignal)
    {
        if (acquisition.IsEmpty || !(sampleRate > 0) || !(fundamentalHz > 0))
            throw new ArgumentOutOfRangeException(nameof(acquisition));

        var work = acquisition.ToArray();
        // 1. 基波周期样本数 P = round(Fs / f_0)，先施加基波梳状陷波，必要时叠加第二级工频梳状陷波
        int period = Math.Max(1, (int)Math.Round(sampleRate / fundamentalHz));
        ApplyCombNotch(work, period);
        if (lineRejectHz > 0.0)
        {
            int linePeriod = Math.Max(1, (int)Math.Round(sampleRate / lineRejectHz));
            ApplyCombNotch(work, linePeriod);
        }

        // 有效统计区长度必须严格是 period 的整数倍（扣除前 3 周期 IIR 预热与后部 3 周期梳状陷波尾部边界）
        int totalPeriods = work.Length / period;
        int activeLength = (totalPeriods - 6) * period;
        if (activeLength < period * 2)
        {
            filteredSignal = [];
            return double.NaN;
        }

        // 2. 计算 4 阶高通滤波器（两级二阶节串联）的 Constantinides 系数；fN 归一化至 Nyquist（Fs / 2）
        double fN = Math.Min(highPassHz / sampleRate * 2.0, 1.0);
        ConstantinidesTransform(fN, ProtoCutoff, ProtoA2Stage1, out double a11, out double a12);
        ConstantinidesTransform(fN, ProtoCutoff, ProtoA2Stage2, out double a21, out double a22);

        // 3. 4 阶高通滤波 + 全波整流包络检波
        var rectified = FilterAndRectify(work, activeLength, period, a11, a12, a21, a22, out filteredSignal);
        // 4. 对整周期长度 activeLength 执行无窗实数 FFT（确保 f_0 的 1..5 次调制谐波精确落在 fundamentalBin 的整数倍上）
        var spectrum = ForwardUnwindowedRealFft(rectified);
        int halfBins = activeLength >> 1;
        // 整周期关系：activeLength / period = 分析区包含的基音完整周期数，恰好就是基音调制频率所在的 FFT 频格号！
        int fundamentalBin = activeLength / period;
        return ComputeRatio(spectrum, fundamentalBin, halfBins);
    }

    // 整周期梳状陷波滤波器：y[i] = x[i] - x[i + delay]。
    // 频率响应为 |H(f)| = 2·|sin(π·f·delay / Fs)|，在 DC 及所有 f = k · (Fs / delay)（基波与全部高次谐波）处
    // 产生无穷深零点，把确定性的周期信号及谐波失真彻底削净；同时对各周期互不相关的随机噪声仅放大 √2 倍而不破坏其慢变包络。
    private static void ApplyCombNotch(double[] buffer, int delay)
    {
        for (int i = 0; i < buffer.Length - delay; i++)
            buffer[i] -= buffer[i + delay];
    }

    // 级联 4 阶转置直接 II 型（TDF-II）高通滤波器与全波整流：
    // 每级差分方程对应传递函数 H_k(z) = (1 - 2z⁻¹ + z⁻²) / (1 + a_{k1}z⁻¹ + a_{k2}z⁻²)；
    // 状态变量 z11, z12, z21, z22 仅在本次调用局部存在，前 warmup = 3 * period 个样本专门用于冲刷启动瞬态，不计入输出。
    private static double[] FilterAndRectify(double[] source, int activeLength, int period,
        double a11, double a12, double a21, double a22, out double[] filteredSignal)
    {
        var rectified = new double[activeLength];
        filteredSignal = new double[activeLength];
        double z11 = 0.0, z12 = 0.0, z21 = 0.0, z22 = 0.0;

        int warmup = period * 3;
        for (int i = 0; i < warmup; i++)
        {
            double x = source[i];
            double y1 = x + z11;
            z11 = -2.0 * x - a11 * y1 + z12;
            z12 = x - a12 * y1;
            double y2 = y1 + z21;
            z21 = -2.0 * y1 - a21 * y2 + z22;
            z22 = y1 - a22 * y2;
        }

        for (int j = 0; j < activeLength; j++)
        {
            double x = source[j + warmup];
            double y1 = x + z11;
            z11 = -2.0 * x - a11 * y1 + z12;
            z12 = x - a12 * y1;
            double y2 = y1 + z21;
            z21 = -2.0 * y1 - a21 * y2 + z22;
            z22 = y1 - a22 * y2;
            filteredSignal[j] = y2;
            // 全波整流 |y2| 把高频噪声载波的幅度包络搬移到低频（f_0, 2f_0, ...）
            rectified[j] = Math.Abs(y2);
        }
        return rectified;
    }

    // 无窗任意长度精确 DFT：2 的幂走基-2 FFT，非 2 的幂走 Bluestein 算法。
    // 【初学者易踩坑】千万不能把非 2 的幂的 activeLength 简单补零到下一个 2 的幂！
    // 一旦补零，总长度不再是 period 的整数倍，矩形窗频谱泄露会把 1..5 次调制谐波能量撒向邻近非谐波底噪格，彻底算错比值。
    private static Complex[] ForwardUnwindowedRealFft(double[] samples)
    {
        int n = samples.Length;
        // Supports arbitrary even/composite lengths (not just powers of two) via Bluestein/radix-2 in SequenceFftWindow/FftEngine.
        if ((n & (n - 1)) == 0)
        {
            var buf = new Complex[n];
            for (int i = 0; i < n; i++) buf[i] = new Complex(samples[i], 0.0);
            FftEngine.ForwardInPlace(buf);
            return buf;
        }
        return BluesteinForward(samples);
    }

    // Bluestein（Chirp-Z）算法计算任意长度 N 的精确 DFT（复杂度 O(N log N)）：
    // 利用恒等式 n·k = (n² + k² - (k - n)²) / 2，将 DFT 核 W_N^{nk} = exp(-j·2πnk/N) 拆成
    // “预乘线性调频 chirp[n] → 与 conj(chirp) 做长度为 2 的幂 m >= 2N-1 的快速卷积 → 后乘 chirp[k]”。
    private static Complex[] BluesteinForward(double[] samples)
    {
        int n = samples.Length;
        int m = 1;
        while (m < 2 * n - 1) m <<= 1;

        var chirp = new Complex[n];
        for (int k = 0; k < n; k++)
        {
            double angle = -Math.PI * ((double)((long)k * k % (2L * n))) / n;
            chirp[k] = Complex.FromPolarCoordinates(1.0, angle);
        }

        var a = new Complex[m];
        var b = new Complex[m];
        for (int k = 0; k < n; k++) a[k] = samples[k] * chirp[k];
        b[0] = Complex.Conjugate(chirp[0]);
        for (int k = 1; k < n; k++)
        {
            var c = Complex.Conjugate(chirp[k]);
            b[k] = c;
            b[m - k] = c;
        }

        FftEngine.ForwardInPlace(a);
        FftEngine.ForwardInPlace(b);
        for (int i = 0; i < m; i++) a[i] *= b[i];
        FftEngine.InverseInPlace(a);

        var result = new Complex[n];
        for (int k = 0; k < n; k++) result[k] = a[k] * chirp[k];
        return result;
    }

    // 计算调制噪声比 = √(前 5 次调制谐波的平均每格功率 / 非谐波背景频格的平均每格功率)。
    // 若噪声包络完全平稳（未被基音调制），前 5 次谐波格与周围非谐波格的统计期望功率相等，比值趋近 1.0；
    // 若噪声随基音明显起伏，包络能量集中在 fundamentalBin 的 1..5 倍频格上，比值显著抬升。
    private static double ComputeRatio(Complex[] spectrum, int fundamentalBin, int halfBins)
    {
        double harmonicPower = 0.0;
        double noisePower = 0.0;
        for (int i = fundamentalBin; i < halfBins; i++)
        {
            double re = spectrum[i].Real;
            double im = spectrum[i].Imaginary;
            double p = re * re + im * im;
            if (i % fundamentalBin != 0)
                noisePower += p;
            else if (i <= fundamentalBin * 5)
                harmonicPower += p;
        }
        int noiseBinCount = halfBins - 5 - fundamentalBin;
        if (noiseBinCount <= 0 || noisePower <= 0.0) return double.NaN;
        return Math.Sqrt((harmonicPower / 5.0) / (noisePower / noiseBinCount));
    }
}

// ============================================================================
// 《模块导读》Dsp/ApxMultitoneAnalyzer.cs —— 多音（Multitone）信号发生器与单次采集全指标分析引擎
// ============================================================================
// 【在内核中的定位】
// - 上游：Sequence / Bench 多音测量流程（产线高速测试、编解码器测试、多通道同时测试）。
// - 下游：调用 SequenceFftWindow（矩形窗/Blackman-Harris 窗 FFT）、ApxMoveToBinCenter（频偏重采样对格）
//   与 AudioMetricsAnalyzer（计权曲线），一次性输出频响、相位、TD+N、纯底噪与直流偏置。
// - 解决的核心问题：把传统需要逐点扫频数秒甚至数十秒才能测完的“频响 + 相位 + 总失真加噪声(TD+N) + 底噪 + DC”，
//   压缩到一次短促的多音采集内全部同时测出，并严格把“非线性失真”与“宽带随机底噪”分离开。
//
// 【直观类比 -> 两大核心数学巧思】
// - 多音就像同时按下一组精心编排的钢琴和弦，只需录一瞬间就能体检整台钢琴的全部音域：
//   1. 【低波峰因数相位编排】如果 M 个正弦波全从 0° 同相起步，t=0 处峰值叠加高达 M 倍（波峰因数 ≈ √(2M)），
//      被迫把每个音的电平压得很低；采用 Newman / Schroeder / Zygmund / Rudin-Shapiro 相位律错开峰值，
//      可把波峰因数压低到接近单音水平，大幅提高实测信噪比。
//   2. 【双倍 FFT 奇偶频格分离术（最精妙之处！）】发生器把所有测试音频率都量化到发生器周期 L_gen 的整频格
//      m_i · (Fs / L_gen) 上；而分析器刻意取双倍长度 N_fft = 2 · L_gen 做无窗（矩形窗）FFT！
//      由于任何以 L_gen 为周期的成分——包括全部测试音本身、所有高次谐波（k·m_i）以及所有互调失真产物（m_i ± m_j）——
//      在 2·L_gen 长度下都恰好重复了 2 个整周期，它们会 **全部严格落在偶数频格（2k）**；
//      而随机宽带噪声均匀分布在所有频格上，因此 **奇数频格（2k+1）里 100% 只有纯噪声、零失真、零基音**！
//      把奇数频格功率求和再 ×2 即得精确纯底噪，把所有非测试音频格求和即得 TD+N！
//
// 【初学者推荐阅读顺序】
// 1. 先看 4 种相位生成函数（Newman/Schroeder/Zygmund/Rudin-Shapiro）与 QuantizeFrequencies/GenerateMultitone；
// 2. 再精读 Analyze() 的第 1~6 步，重点体会“fftLen = 2 * generatorLength”与第 5 步奇数格提纯底噪；
// 3. 最后看 EstimateMultitoneFreqRatio()，理解为何开环有频偏时必须先重采样把音移回频格中心再做矩形窗 FFT。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// 多音分析输出集合（多声道数组第一维为声道索引 c）：
// - FreqErrorRatio：测得的频率校正比（标称频率 / 实测频率，无校正或无频偏时为 1.0）；
// - ToneFreqs / PhaseFreqs：各测试音频率轴（Hz）；
// - Levels：各测试音线性有效值电平（数字域按 AES17 标定：满幅正弦 = 1.0）；
// - Spectrum：全单边幅度谱（长度 N_fft/2 + 1）；
// - NoiseDensity：由奇数频格推算的噪声幅值谱密度（单位：线性电平 / √Hz）；
// - TdPlusNoiseSpectrum：剔除测试音邻域后的 TD+N 幅度谱（测试音所在格填 NaN）；
// - NoiseRms / TdPlusNLevel / TdPlusNRatio / DcLevel / TotalRms：各声道标量汇总指标；
// - TonePhasesDeg：扣除激励初始相位后的各测试音相对相位（单位 deg，归一化至 [-180, 180]）。
public sealed record MultitoneAnalysisResult(
    double FreqErrorRatio,
    double[][] ToneFreqs,
    double[][] PhaseFreqs,
    double[][] Levels,
    double[][] Spectrum,
    double[][] NoiseDensity,
    double[][] TdPlusNoiseSpectrum,
    double[] NoiseRms,
    double[] TdPlusNLevel,
    double[] TdPlusNRatio,
    double[] DcLevel,
    double[] TotalRms,
    double[][] TonePhasesDeg)
{
    // @doc ../../../../tests/artifacts/dec05-multitone/README.md
    // 工作表先扣除发生器各音相位，显示时还要减参考通道并沿频率展开。
    // 保留首级相位供其他调用者使用。参考通道不对自身报告相位。
    public double[][] PhaseDifferences(int reference = 0)
    {
        if ((uint)reference >= TonePhasesDeg.Length) throw new ArgumentOutOfRangeException(nameof(reference));
        var basis = TonePhasesDeg[reference];
        return TonePhasesDeg.Select((row, index) => index == reference ? Array.Empty<double>() :
            SequenceToneMeasurement.UnwrapPhases(row.Zip(basis, (value, origin) => value - origin).ToArray())).ToArray();
    }
}

/// <summary>
/// APx500 10.0.0.17 多音信号发生与分析引擎独立复刻（对齐 <c>MultitoneGenerationLibrary</c> 与 <c>MultitoneLibrary</c>）。
/// 支持 Newman / Schroeder / Zygmund / Rudin-Shapiro 低波峰因数相位优化、互调避让、频率偏差检测与多相重采样、
/// 逐音幅相响应、TD+N 谱与总比值、噪声 RMS 及噪声功率谱密度。
/// </summary>
public static class ApxMultitoneAnalyzer
{
    // APx500 MultitoneGenerationLibrary.ComputeAmplitudeScalingFactor 以 24 位正满幅
    // (2^23-1)/2^23 为峰值。输入波形应覆盖完整的发生器周期。
    public static double ComputeAmplitudeScalingFactor(double[] waveform) =>
        0.9999998807907104 / waveform.Max(Math.Abs);

    // 将任意角度（单位 deg）折返到主值区间 [-180°, +180°]。
    public static double CanonicalizePhaseDeg(double phaseDeg)
    {
        double turns = Math.Round(phaseDeg / 360.0);
        return phaseDeg - turns * 360.0;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.ComputeNewmanPhases</c>。</summary>
    // Newman 二次相位律：φ_i = 180° · i² / M + 90°（适合等幅均匀间隔多音，把脉冲能量均匀铺开到整个周期内）。
    public static double[] ComputeNewmanPhases(int count)
    {
        var phases = new double[count];
        for (int i = 0; i < count; i++)
            phases[i] = CanonicalizePhaseDeg(180.0 * i * i / count + 90.0);
        return phases;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.ComputeSchroederPhases</c>。</summary>
    // Schroeder 相位律：按各音功率占比加权累加二次相位，是任意不等幅多音谱下最经典的低波峰因数闭式解。
    public static double[] ComputeSchroederPhases(double phaseZeroDeg, ReadOnlySpan<double> amplitudes)
    {
        int n = amplitudes.Length;
        var phases = new double[n];
        if (n == 0) return phases;
        double sumSq = 0.0;
        for (int i = 0; i < n; i++) sumSq += amplitudes[i] * amplitudes[i];
        phases[0] = phaseZeroDeg;
        for (int j = 1; j < n; j++)
        {
            double acc = 0.0;
            for (int k = 0; k < j; k++)
                acc += (j - k) * amplitudes[j] * amplitudes[j] / sumSq;
            phases[j] = CanonicalizePhaseDeg((phaseZeroDeg - Math.Tau * acc) * 180.0 / Math.PI + 90.0);
        }
        return phases;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.ComputeZygmundPhases</c>。</summary>
    // Zygmund 对数增长相位律：φ_i = 10 · i · ln(i) rad + 90°，适用于非均匀（如对数间隔）频表的峰值平滑。
    public static double[] ComputeZygmundPhases(int count)
    {
        var phases = new double[count];
        for (int i = 1; i <= count; i++)
            phases[i - 1] = CanonicalizePhaseDeg(10.0 * i * Math.Log(i) * 180.0 / Math.PI + 90.0);
        return phases;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.ComputeRudin_ShapiroPhases</c>。</summary>
    // Rudin-Shapiro 二值相位律（90° 或 270°）：按整数 i 的二进制展开中相邻 "11" 对数的奇偶翻转符号，
    // 理论证明其多音峰值上界仅为 √(2M) 常数倍，非常适合等幅多音降低削波风险。
    public static double[] ComputeRudinShapiroPhases(int count)
    {
        var phases = new double[count];
        for (int i = 0; i < count; i++)
            phases[i] = CanonicalizePhaseDeg(180.0 * RudinShapiroBit(i) + 90.0);
        return phases;
    }

    private static int RudinShapiroBit(int n)
    {
        int sign = 1;
        while (n > 0)
        {
            int low = n & 1;
            n >>= 1;
            if (n == 0) break;
            if (low == 1 && (n & 1) == 1) sign = -sign;
        }
        return sign != 1 ? 1 : 0;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.QuantizeFrequencies</c>。</summary>
    // 频率格点量化：把用户期望的音表频率原地吸附到发生器周期 L_gen 的精确整数频格 f_k = k · (Fs / L_gen)。
    // 为什么要量化？只有所有频率都是 Δf = Fs / L_gen 的整数倍，多音信号在 L_gen 长度内才是严格整周期的，
    // 后续无窗（矩形窗）FFT 才能做到零频谱泄露，防止测试音旁瓣淹没紧邻的失真与底噪频格。
    public static void QuantizeFrequencies(double[] toneFrequencies, double sampleRate, double maxAllowedHz, int generatorLength)
    {
        double df = sampleRate / generatorLength;
        int maxBin = (int)Math.Floor(maxAllowedHz / df);
        for (int i = 0; i < toneFrequencies.Length; i++)
        {
            if (double.IsNaN(toneFrequencies[i])) continue;
            int bin = Math.Clamp((int)Math.Round(toneFrequencies[i] / df), 1, Math.Max(1, maxBin));
            toneFrequencies[i] = bin * df;
        }
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.GenerateMultitone</c>。</summary>
    // 合成一个完整周期（长度 generatorLength）的多音激励波形：x[n] = Σ A_i · sin(2π·f_i·n/Fs + φ_i)（linear peak）。
    public static double[] GenerateMultitone(ReadOnlySpan<double> toneFrequencies, ReadOnlySpan<double> phasesDeg,
        ReadOnlySpan<double> amplitudes, double sampleRate, int generatorLength)
    {
        var wave = new double[generatorLength];
        for (int i = 0; i < toneFrequencies.Length; i++)
        {
            double f = toneFrequencies[i];
            if (f >= sampleRate * 0.5) continue;
            double phase = Math.PI * phasesDeg[i] / 180.0;
            double step = Math.Tau * f / sampleRate;
            double amp = amplitudes[i];
            for (int n = 0; n < generatorLength; n++)
            {
                wave[n] += amp * Math.Sin(phase);
                phase += step;
            }
        }
        return wave;
    }

    // 计算波形波峰因数（Crest Factor）= max|x[n]| / RMS(x)（无量纲线性比；单频正弦为 √2 ≈ 1.414）。
    public static double ComputeCrestFactor(ReadOnlySpan<double> waveform)
    {
        if (waveform.IsEmpty) return double.NaN;
        double peak = 0.0, sumSq = 0.0;
        for (int i = 0; i < waveform.Length; i++)
        {
            double a = Math.Abs(waveform[i]);
            if (a > peak) peak = a;
            sumSq += waveform[i] * waveform[i];
        }
        double rms = Math.Sqrt(sumSq / waveform.Length);
        return rms > 0 ? peak / rms : double.NaN;
    }

    /// <summary>对齐 <c>MultitoneGenerationLibrary.ComputeHarmonics</c> 与 <c>ComputeIMDHarmonics</c>。</summary>
    // 列出单个测试音频格 bin 的全部整数倍谐波频格（2·bin, 3·bin, ...），供选音算法避开谐波碰撞。
    public static int[] ComputeHarmonicBins(int bin, int generatorLength)
    {
        var list = new List<int>();
        for (int k = 2 * bin; k < generatorLength; k += bin) list.Add(k);
        return list.ToArray();
    }

    // 列出双音（binOne < binTwo）产生的奇数阶互调边带频格：binOne - m·(binTwo - binOne) 与 binTwo + m·(binTwo - binOne)。
    // 在挑选多音频表时避开这些互调频格，可确保非线性失真产物不会叠加到另一测试音上污染频响测量。
    public static int[] ComputeImdHarmonicBins(int binOne, int binTwo, int generatorLength)
    {
        var list = new List<int>();
        int diff = binTwo - binOne;
        if (diff <= 0) return [];
        for (int m = 1; binOne - m * diff >= 0; m++) list.Add(binOne - m * diff);
        for (int m = 1; binTwo + m * diff < generatorLength; m++) list.Add(binTwo + m * diff);
        return list.ToArray();
    }

    /// <summary>
    /// 对齐 <c>MultitoneLibrary.ResampleAndAveragePowerSpectrum</c> + <c>AnalyzeOneChannel</c>：
    /// 给定多声道采集波形（每声道长度为 <c>2 * generatorLength * numAverages</c> 或更长）、音表与采样率，
    /// 输出各单音电平/相位、总 RMS、DC、TD+N 谱与总比值、噪声 RMS 与噪声密度。
    /// </summary>
    public static MultitoneAnalysisResult Analyze(
        double[][] acquisitions,
        double[] toneFrequencies,
        double[]? tonePhasesDeg,
        double sampleRate,
        int generatorLength,
        int numAverages = 1,
        double toneBinPercentHalfWidth = 0.0,
        bool isDigital = true,
        bool enableFrequencyCorrection = false,
        AnalyzerWeighting weighting = AnalyzerWeighting.Flat)
    {
        int chCount = acquisitions.Length;
        // 发生器频率分辨率 df = Fs / L_gen；分析用双倍长度 fftLen = 2 * L_gen，
        // 因此第 i 个测试音在分析谱中的精确频格号是 2 * toneBins[i]（必为偶数！）。
        double df = sampleRate / generatorLength;
        var toneBins = new int[toneFrequencies.Length];
        for (int i = 0; i < toneFrequencies.Length; i++)
            toneBins[i] = (int)Math.Round(toneFrequencies[i] / df);
        var phases = tonePhasesDeg ?? new double[toneFrequencies.Length];

        int fftLen = 2 * generatorLength;
        int totalNeeded = fftLen * Math.Max(1, numAverages);

        // 【初学者易踩坑】若播放端与采集端不同步（哪怕仅差 10 ppm），矩形窗无窗 FFT 会发生严重的频谱泄露，
        // 导致测试音能量“漏”进相邻奇数格和偶数格，底噪与 TD+N 读数瞬间劣化几十 dB！
        // 启用 enableFrequencyCorrection 时，先用 Blackman-Harris 窗测出真实时钟漂移比 freqRatio，
        // 再经 ApxMoveToBinCenter 多相重采样把全部测试音精准拉回整数频格中心。
        double freqRatio = 1.0;
        var work = new double[chCount][];
        if (enableFrequencyCorrection && acquisitions[0].Length >= totalNeeded + ApxMoveToBinCenter.SrcFirLen)
        {
            freqRatio = EstimateMultitoneFreqRatio(acquisitions[0], toneFrequencies, sampleRate);
            if (Math.Abs(freqRatio - 1.0) <= 1e-8) freqRatio = 1.0;
            for (int c = 0; c < chCount; c++)
                work[c] = freqRatio == 1.0
                    ? acquisitions[c][..totalNeeded]
                    : ApxMoveToBinCenter.Resample(acquisitions[c], freqRatio, totalNeeded);
        }
        else
        {
            for (int c = 0; c < chCount; c++)
            {
                int len = Math.Min(acquisitions[c].Length, totalNeeded);
                work[c] = new double[totalNeeded];
                Array.Copy(acquisitions[c], work[c], len);
            }
        }

        // APx MultitoneLibrary.F3fnl1tkEF: 无窗 FFT（长度 = 2 * generatorLength，使测试音落在偶数频格 2*toneBin，奇数频格为纯噪声）。
        int halfBins = fftLen / 2 + 1;
        var avgPower = new double[chCount][];
        var avgComplex = new Complex[chCount][];
        var rectWin = SequenceFftWindow.Get(fftLen, FftWindowType.Rectangular);
        for (int c = 0; c < chCount; c++)
        {
            avgPower[c] = new double[halfBins];
            avgComplex[c] = new Complex[halfBins];
        }

        // 对连续 numAverages 段长度为 2*L_gen 的整周期切片做功率谱平均（降噪声方差）与复谱相干平均（提相位信噪比）
        for (int avg = 0; avg < numAverages; avg++)
        {
            for (int c = 0; c < chCount; c++)
            {
                var segment = work[c].AsSpan(avg * fftLen, fftLen);
                var fft = rectWin.Transform(segment);
                var pow = SequenceFftWindow.Power(fft, fftLen, halfBins);
                for (int k = 0; k < halfBins; k++)
                {
                    avgPower[c][k] += pow[k];
                    avgComplex[c][k] += fft[k];
                }
            }
        }

        // 标度换算：数字域（isDigital=true）遵循 AES17 满幅正弦基准，AC 功率 ×2（对应幅值 ×√2，使满幅正弦 RMS 读作 1.0 = 0 dBFS），
        // 而直流频格 k=0 不含 √2 正弦因子，故再乘回 0.5 还原真实直流幅值平方。
        double invAvg = 1.0 / numAverages;
        double powScale = invAvg * (isDigital ? 2.0 : 1.0);
        for (int c = 0; c < chCount; c++)
        {
            for (int k = 0; k < halfBins; k++)
            {
                avgPower[c][k] *= powScale;
                avgComplex[c][k] *= invAvg;
            }
            if (isDigital) avgPower[c][0] *= 0.5;
        }

        var levels = new double[chCount][];
        var spectrum = new double[chCount][];
        var noiseDensity = new double[chCount][];
        var tdPlusNoiseSpec = new double[chCount][];
        var noiseRms = new double[chCount];
        var tdPlusNLevel = new double[chCount];
        var tdPlusNRatio = new double[chCount];
        var dcLevel = new double[chCount];
        var totalRms = new double[chCount];
        var measuredPhases = new double[chCount][];
        var toneFreqsPerCh = new double[chCount][];
        var phaseFreqsPerCh = new double[chCount][];

        // 若启用 A/C/CCIR 等计权，预先计算每个 FFT 频格的功率计权增益 |W(f_k)|²，用于底噪与 TD+N 积分
        double[]? weightGain = null;
        if (weighting != AnalyzerWeighting.Flat)
        {
            weightGain = new double[halfBins];
            double binStep = sampleRate / fftLen;
            for (int k = 0; k < halfBins; k++)
                weightGain[k] = AudioMetricsAnalyzer.ComputeWeightingPowerGain(k * binStep, weighting);
        }

        for (int c = 0; c < chCount; c++)
        {
            var p = avgPower[c];
            var z = avgComplex[c];
            toneFreqsPerCh[c] = (double[])toneFrequencies.Clone();
            phaseFreqsPerCh[c] = (double[])toneFrequencies.Clone();

            // 1. 各测试音电平（Tone levels）：对偶数频格 2*toneBins[i] 及其允许的窄带半宽 [lo, hi] 内功率求和再开方
            levels[c] = new double[toneBins.Length];
            for (int i = 0; i < toneBins.Length; i++)
            {
                int prev = i > 0 ? 2 * toneBins[i - 1] : -1;
                int next = i < toneBins.Length - 1 ? 2 * toneBins[i + 1] : -1;
                ComputeToneBinBounds(2 * toneBins[i], prev, next, halfBins - 1, toneBinPercentHalfWidth, out int lo, out int hi);
                levels[c][i] = Math.Sqrt(BandPower(p, lo, hi));
            }

            // 2. 各测试音相对相位（Tone phases）：从复谱提取实测角并减去发生器初始相位 phases[i]，折返到 [-180°, 180°]
            measuredPhases[c] = new double[toneBins.Length];
            for (int i = 0; i < toneBins.Length; i++)
            {
                int bin = toneBins[i] << 1;
                double rawDeg = bin < z.Length ? Math.Atan2(z[bin].Imaginary, z[bin].Real) * 180.0 / Math.PI : double.NaN;
                measuredPhases[c][i] = CanonicalizePhaseDeg(rawDeg - phases[i]);
            }

            // 3. 完整单边幅度谱（Full amplitude spectrum）
            // AnalyzeOneChannel 的整条 Spectrum 使用 MathArray.Sqrt。TD+N 则逐格标量开方，
            // 两者在很小的谱线上能差一个末位，不能共用逐格结果。
            spectrum[c] = SequenceBinEstimator.SquareRoots(p);

            // 4. 直流电平（带极性符号）与全频带交流总有效值（DC & Total AC RMS，Parseval 定理）
            dcLevel[c] = Math.Sqrt(Math.Max(0.0, p[0])) * Math.Sign(z[0].Real);
            // 原版 jJcnBDaH10 先合计全谱，再扣直流功率。强直流下与跳过零格的舍入不同。
            totalRms[c] = Math.Sqrt(p.Sum() - p[0]);

            // 5. 纯底噪有效值与噪声谱密度（Noise RMS & Noise Density）：
            //    只遍历奇数频格 k = 1, 3, 5, ...（排除谐波与互调失真所在的全部偶数格！）。
            //    由于宽带噪声在奇偶频格中各占一半能量，最后对 oddNoisePow 乘 2 再开方即可无偏还原全带宽纯底噪 RMS；
            //    噪声密度分母为单频格带宽 Δf_analysis = Fs / fftLen = Fs / (2*(halfBins-1))，
            //    这里 densityScale = 4*(halfBins-1) / Fs 兼含偶格补偿因子 2 与 1/Δf_analysis。
            var isToneBin = BuildToneExclusionMask(toneBins, halfBins, toneBinPercentHalfWidth);
            double oddNoisePow = 0.0;
            noiseDensity[c] = new double[halfBins / 2];
            double densityScale = (double)((halfBins - 1) * 4) / sampleRate;
            for (int k = 1; k < halfBins; k += 2)
            {
                double wp = weightGain is null ? p[k] : p[k] * weightGain[k];
                if (!isToneBin[k])
                {
                    oddNoisePow += wp;
                    noiseDensity[c][k / 2] = Math.Sqrt(Math.Max(0.0, p[k] * densityScale));
                }
                else
                {
                    noiseDensity[c][k / 2] = double.NaN;
                }
            }
            noiseRms[c] = Math.Sqrt(Math.Max(0.0, oddNoisePow * 2.0));

            // 6. 总失真加噪声谱、电平与比值（TD+N Spectrum, Level & Ratio）：
            //    汇总除测试音自身频格（!isToneBin[k]）以外的全部交流频格（包括偶数格上的谐波/互调失真 + 奇数格上的噪声），
            //    再除以所有测试音功率合成的基准有效值 toneRss = √(Σ L_i²) 得到无量纲比值 TdPlusNRatio。
            tdPlusNoiseSpec[c] = new double[halfBins];
            Array.Fill(tdPlusNoiseSpec[c], double.NaN);
            double tdPow = 0.0;
            for (int k = 1; k < halfBins; k++)
            {
                if (!isToneBin[k])
                {
                    tdPlusNoiseSpec[c][k] = Math.Sqrt(Math.Max(0.0, p[k]));
                    tdPow += weightGain is null ? p[k] : p[k] * weightGain[k];
                }
            }
            double toneRss = 0.0;
            for (int i = 0; i < levels[c].Length; i++) toneRss += levels[c][i] * levels[c][i];
            toneRss = Math.Sqrt(toneRss);
            tdPlusNLevel[c] = Math.Sqrt(Math.Max(0.0, tdPow));
            tdPlusNRatio[c] = tdPlusNLevel[c] / toneRss;
        }

        return new MultitoneAnalysisResult(
            freqRatio, toneFreqsPerCh, phaseFreqsPerCh, levels, spectrum, noiseDensity,
            tdPlusNoiseSpec, noiseRms, tdPlusNLevel, tdPlusNRatio, dcLevel, totalRms, measuredPhases);
    }

    // 多音时钟频率漂移比估计（返回 ratio = f_expected / f_actual）：
    // 对采集信号加 Blackman-Harris 窗（主瓣虽宽但旁瓣极低，避免多音间相互泄露），
    // 在每个标称音 ±3% 范围内找谱峰并用能量加权质心法（SequenceTransform.Centroid）求亚频格精确位置，
    // 最后以全部测试音比值的中位数滤除个别跌落/受扰离群音，取功率加权均值得到极稳健的全局频偏比。
    private static double EstimateMultitoneFreqRatio(double[] acq, double[] toneFreqs, double sampleRate)
    {
        int n = acq.Length & ~1;
        if (n < 64) return 1.0;
        var win = SequenceFftWindow.Get(n, FftWindowType.BlackmanHarris);
        var pow = SequenceFftWindow.Power(win.Transform(acq.AsSpan(0, n)), n, n / 2 + 1);
        double df = sampleRate / n;
        var ratios = new List<double>();
        var powers = new List<double>();
        foreach (double f in toneFreqs)
        {
            double expectedBin = f / df;
            int halfSearch = Math.Max(2, (int)Math.Round(0.03 * expectedBin));
            int center = (int)Math.Round(expectedBin);
            int lo = Math.Max(1, center - halfSearch);
            int hi = Math.Min(pow.Length - 2, center + halfSearch);
            if (lo >= hi) continue;
            int peak = lo;
            double maxP = 0.0;
            for (int k = lo; k <= hi; k++)
                if (pow[k] > maxP) { maxP = pow[k]; peak = k; }
            double pwr = BandPower(pow, Math.Max(0, peak - win.HalfWidth), Math.Min(pow.Length - 1, peak + win.HalfWidth));
            if (pwr < 1e-10) continue;
            double exact = SequenceTransform.Centroid(pow, peak, win.HalfWidth);
            if (exact > 0)
            {
                ratios.Add(expectedBin / exact);
                powers.Add(pwr);
            }
        }
        if (ratios.Count == 0) return 1.0;
        var sorted = ratios.OrderBy(v => v).ToArray();
        double median = sorted[sorted.Length / 2];
        double num = 0.0, den = 0.0;
        for (int i = 0; i < ratios.Count; i++)
        {
            if (Math.Abs(ratios[i] - median) <= 1e-4)
            {
                num += ratios[i] * powers[i];
                den += powers[i];
            }
        }
        return den > 0 ? num / den : median;
    }

    // 构造测试音掩码表：标记每个测试音及其指定半宽（pctHalfWidth）覆盖的频格，便于在计算底噪和 TD+N 时跳过基音。
    private static bool[] BuildToneExclusionMask(int[] toneBins, int halfBins, double pctHalfWidth)
    {
        var mask = new bool[halfBins];
        int last = halfBins - 1;
        for (int i = 0; i < toneBins.Length; i++)
        {
            int prev = i > 0 ? 2 * toneBins[i - 1] : -1;
            int next = i < toneBins.Length - 1 ? 2 * toneBins[i + 1] : -1;
            ComputeToneBinBounds(2 * toneBins[i], prev, next, last, pctHalfWidth, out int lo, out int hi);
            for (int k = Math.Max(0, lo); k <= Math.Min(last, hi); k++) mask[k] = true;
        }
        return mask;
    }

    // 计算单个测试音的积分/排除频格上下界，并保证不会越界侵占相邻测试音的一半间隔。
    private static void ComputeToneBinBounds(int bin, int prevBin, int nextBin, int maxBin, double pctHalfWidth,
        out int minBin, out int maxOut)
    {
        int half = (int)Math.Ceiling(pctHalfWidth * bin);
        int leftLimit = prevBin != -1 ? Math.Max(((bin - prevBin) >> 1) - 1, 0) : bin;
        int rightLimit = nextBin != -1 ? Math.Max(((nextBin - bin) >> 1) - 1, 0) : maxBin - bin;
        minBin = bin - Math.Min(leftLimit, half);
        maxOut = bin + Math.Min(rightLimit, half);
    }

    private static double BandPower(double[] pow, int lo, int hi)
    {
        double sum = 0.0;
        int s = Math.Max(0, lo);
        int e = Math.Min(pow.Length - 1, hi);
        for (int k = s; k <= e; k++) sum += pow[k];
        return sum;
    }
}

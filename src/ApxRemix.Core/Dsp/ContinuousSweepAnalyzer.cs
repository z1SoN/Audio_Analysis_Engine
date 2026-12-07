// ============================================================================
// 《模块导读》ContinuousSweepAnalyzer.cs —— 连续对数扫频（Farina Chirp）与声学响应总引擎
// ============================================================================
// 【在内核中的定位】
// - 上游：Bench Continuous Sweep、Acoustic Response、Sequence 连续扫频以及开环 WAV
//   分析入口，向本模块提供参考激励波形与实测录音波形。
// - 下游：协同 ChirpResultMath（谐波分离/群延迟/相位/子采样峰）、ChirpCrosstalk（高速
//   错时串扰切除）、SweepReferenceLevels（逐频激励电平）、BenchFastSweep（Fast Sweep
//   离散切片路径）与 RubAndBuzzAnalyzer，输出完整的 ContinuousSweepResult / AcousticResponseResult。
// - 解决的核心问题：用短短 1~3 秒的一次连续指数扫频激励，一次性测出被测电声系统的
//   全部线性与非线性核心指标——脉冲响应（IR）、能量时间曲线（ETC）、子采样传播延迟、
//   幅频响应/相对响应、展开与超额相位、群延迟、2..20 次谐波失真与 THD、声道串扰，以及
//   声学测量中的绝对声压级（dB SPL）与“时域去反射加窗”。
//
// 【直观类比 -> 数学模型】
// 1. 为什么传统测脉冲响应不用真的放一声“啪”的针状脉冲？
//    单一采样点的冲激脉冲在 0 dBFS 上限下总能量微乎其微，很容易被环境底噪淹没。
//    指数扫频（Log Chirp）把同样的宽带能量均匀铺展到几秒钟里，瞬时频率按指数增长：
//        f(t) = f_1 · e^{t / L}，其中 L = T / ln(f_3 / f_1)
//        瞬时相位 φ(t) = 2π ∫ f(t) dt = 2π · f_1 · L · (e^{t / L} - 1)
//    （粉红谱能量密度：每倍频程耗时相同，低频抗噪能力极强）。
// 2. 频域反卷积（Deconvolution）：
//    对线性时不变系统 y[n] = (x * h)[n]，在频域做逐频点除法即可把长达数秒的扫频能量
//    瞬间“压缩”回一根尖锐的脉冲响应：
//        H(k) = Y(k) · X^{-1}(k) · (-1)^k
//    其中乘以 (-1)^k = e^{-jπk} 等价于在时域把 t = 0 精确搬移到缓冲区正中（fftSize / 2）：
//    - 主峰右半侧（t >= 0）：因果的线性系统脉冲响应 + 房间反射；
//    - 主峰左半侧（t < 0）：Farina 定理自动分离出的各阶谐波脉冲（提前 L·ln(k) 秒）！
//    通带 [f_1, f_2] 外参考频谱 |X(k)| 很小，直接取 1/X(k) 会放大带外噪声，因此对低频外与
//    高频外分别施加 100×|1/X(f_1)| 与 1.1×|1/X(f_2)| 限幅正则化。
// 3. 声学响应与时域加窗（WindowAcousticResponse）：
//    已知 ADC 满量程电压 V_FS（Vrms）与麦克风灵敏度 S_mic（mV/Pa），0 dBFS 对应的声压为
//        SPL_{0 dBFS} = 20 · log10( (V_FS / (S_mic / 1000)) / 20 µPa )
//    在直达声脉冲峰之后、第一面墙面反射到来之前施加平滑时间窗，即可在普通房间里得到
//    接近消声室的“无反射频响”（代价是窗长 T_win 越短，低频有效下限 ≈ 1 / T_win 越高）。
//
// 【推荐阅读顺序】
// 1. 先读 GenerateLogChirp / GenerateApChirp 理解扫频载波相位积分与带外余弦平方窗；
// 2. 精读 AnalyzeDeconvolution（全文件心脏：合法性校验 -> 正则化频域反卷积与居中 ->
//    寻峰/切除串扰 -> 非对称门窗线性 FFT -> 谐波与群延迟提取）；
// 3. 再读 ComputeEnergyTimeCurveDb（Hilbert 包络）、ExtractChirpPhases（去延时再展开）
//    以及 WindowAcousticResponse（声学 SPL 标定与去反射窗）。
// ============================================================================
// 连续扫频只发一段变频激励。这里结合激励与整段响应做反卷积，再从冲激响应提取所需频响；若要按到达时间排除晚反射，可以在冲激响应上选窗。
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// Continuous Sweep（Farina 对数 Chirp 反卷积）与 Acoustic Response（麦克风 SPL 标定 + IR 时间窗去反射）引擎。
/// <para>
/// 支持三类明确隔离的测量路径：
/// 1. <b>实测采集反卷积</b>（<see cref="AnalyzeDeconvolution(ReadOnlySpan{double}, ReadOnlySpan{double}, int, ContinuousSweepConfig, string, int, bool)"/>）：对真实播放+采集的长 Chirp 响应校验信号强度与削顶后反卷积；
/// 2. <b>开环文件导入分析</b>：先导出标准激励 Chirp WAV，再导入外部录制响应 WAV 校验采样率并反卷积；
/// 3. <b>显式虚拟演示</b>（<see cref="RunVirtualContinuousSweep(ContinuousSweepConfig, VirtualDutConfig, int, int)"/>）：仅在用户明确选择 Demo 时运行。
/// </para>
/// </summary>
public static class ContinuousSweepAnalyzer
{
    // 实测响应整段 RMS 低于 -90 dBFS 时视为断线/静音，拒绝反卷积出无意义的虚假脉冲峰
    internal const double MinimumResponseLevelDbfs = -90;
    // Preserve the local chirp analyzer's upper passband. ApChirp's tapered
    // section fits above this point and is independently bounded at .49 Fs.
    // 以 0.47·Fs 作为本地分析上限（Hz），给上端渐弱窗段（f2 -> f3）以及奈奎斯特频率 0.5·Fs 留出安全余量。
    public static double MaxAnalysisFrequency(int sampleRate) => sampleRate * .47;

    /// <summary>校验扫频截止频率 <paramref name="hz"/>（Hz）是否处于 (0, 0.47·Fs] 内，越界直接抛异常不静默截断。</summary>
    public static double CheckStopFrequency(double hz, int sampleRate)
    {
        // 此处校验截止 Hz。超过 0.47Fs 或未给出正的有限频率就拒绝配置，调用者不会得到一个被自动修剪的截止值。
        double max = MaxAnalysisFrequency(sampleRate);
        if (!double.IsFinite(hz) || hz <= 0 || hz > max)
            throw new ArgumentOutOfRangeException(nameof(hz),
                $"Sweep stop {hz:G8} Hz is outside the local analysis range (maximum {max:G8} Hz at {sampleRate} samples/s).");
        return hz;
    }

    /// <summary>
    /// 生成与原版 APx500 <c>AudioPrecision.Processing.Signals.ApChirp</c> 逐样本对齐的扫频激励波形。
    /// <para>
    /// 使用原版精确公式：<c>Phi0 = F1·T3 / ln(F3/F1) · (1 − (F3/F1)^(T0/T3))</c>，
    /// 瞬时频率 <c>f(t) = F1·(F3/F1)^(t/T3)</c>，并在 <c>[T0, 0]</c> 与 <c>[Freq2Time(F2), T3]</c>
    /// 施加原版 <c>CosineSquaredWindow</c>（即 <c>[0.5·(1 ± cos(π·u))]² = sin⁴/cos⁴</c>）过渡窗。
    /// </para>
    /// </summary>
    public static double[] GenerateApChirp(
        double t0,
        double t3,
        double f1,
        double f2,
        double f3,
        int sampleRate,
        double levelDbfs,
        out double[] timeAxis)
    {
        // 时间以扫频主段起点为零，负的 t0（<= 0）留给左端渐入前导段；f1/f3 为正且互异才能定义指数扫速 ln(f3/f1)。
        if (t0 > 0.0) throw new ArgumentException("ApChirp T0 必须 <= 0。", nameof(t0));
        if (t3 <= 0.0) throw new ArgumentException("ApChirp T3 必须 > 0。", nameof(t3));
        if (sampleRate <= 0) throw new ArgumentException("采样率必须 > 0。", nameof(sampleRate));
        if (f1 <= 0.0 || f3 <= 0.0 || f3 == f1) throw new ArgumentException("ApChirp F1/F3 必须为正且不相等。");
        return GenerateApChirp(t0, t3, f1, f2, f3, sampleRate, levelDbfs, t3, null, out timeAxis);
    }

    // Extended excitation keeps the carrier's sweep rate while choosing an independent end time and taper.
    internal static double[] GenerateApChirpSignal(double t0, double t3, double f1, double f3, int sampleRate,
        double signalEndTime, double rightTaperStart, out double[] timeAxis)
    {
        // t3 决定载波扫速，signalEndTime 单独决定记录何时结束。把可播放时长与末端渐弱起点分开，延长激励时仍可保持相同扫速。
        if (!(t3 > 0.0 && t0 <= 0.0 && sampleRate > 0 && f1 > 0.0 && f3 > 0.0 && f3 != f1))
            throw new ArgumentException("Invalid APx chirp carrier.");
        if (!(signalEndTime > t0 && rightTaperStart >= 0.0 && rightTaperStart <= signalEndTime))
            throw new ArgumentException("Invalid APx chirp signal range.");
        return GenerateApChirp(t0, t3, f1, f3, f3, sampleRate, 0.0, signalEndTime, rightTaperStart, out timeAxis);
    }

    private static double[] GenerateApChirp(double t0, double t3, double f1, double f2, double f3, int sampleRate,
        double levelDbfs, double signalEndTime, double? rightTaperStart, out double[] timeAxis)
    {
        // 时间步长 Δt = 1/Fs 秒，生成长度 n 与时间轴 timeAxis[i] = t0 + i·Δt 严格一一对应。
        double samplePeriod = 1.0 / sampleRate;
        // APx rounds duration divided by the sample period. Multiplication can cross a half-sample boundary.
        int n = (int)Math.Round(Math.Abs((signalEndTime - t0) / samplePeriod), MidpointRounding.AwayFromZero);
        timeAxis = new double[n];
        double dt = n != 1 ? samplePeriod : 0.0;
        for (int i = 0; i < n; i++) timeAxis[i] = t0 + i * dt;

        // 优先走共享数值路径以与原版逐 ULP 对齐，不可用时回退下方纯托管公式，最后统一乘线性峰值幅度。
        var samples = n > 1 && f2 >= Math.Min(f1, f3) && f2 <= Math.Max(f1, f3)
            ? SequenceBinEstimator.GenerateChirp(n, t0, t3, f1, f2, f3, dt, signalEndTime, rightTaperStart) : null;
        samples ??= GenerateManagedApChirp(t0, t3, f1, f2, f3, dt, signalEndTime, rightTaperStart, timeAxis);
        double amplitude = SignalGeneratorDsp.DbfsToLinearPeak(levelDbfs);
        if (amplitude != 1.0)
            for (int i = 0; i < n; i++) samples[i] *= amplitude;
        return samples;
    }

    private static double[] GenerateManagedApChirp(double t0, double t3, double f1, double f2, double f3, double dt,
        double signalEndTime, double? rightTaperStart, double[] timeAxis)
    {
        int n = timeAxis.Length;
        var samples = new double[n];
        // 【指数扫频相位积分推导】
        // 瞬时频率 f(t) = f1 · (f3 / f1)^(t / t3)，令 L = t3 / ln(f3 / f1)，则 f(t) = f1 · e^(t / L)。
        // 对 2π·f(t) 从 t0 积到 t：
        //   φ(t) = 2π · f1 · L · (e^(t/L) - e^(t0/L)) = 2π·f1·L·(e^(t/L) - 1) + 2π·phi0
        // 其中 phi0 保证在起点 t = t0 处精确满足 sin(0) = 0，消除起始阶跃直流。
        double ratio = f3 / f1;
        double lnRatio = Math.Log(ratio);
        double phi0 = f1 * t3 / lnRatio * (1.0 - Math.Pow(ratio, t0 / t3));
        double factor = 2.0 * Math.PI * f1 * t3 / lnRatio;
        double baseVal = Math.Pow(ratio, 1.0 / t3);
        double initPhase = 2.0 * Math.PI * phi0;

        for (int i = 0; i < n; i++)
        {
            double phase = Math.Pow(baseVal, timeAxis[i]) - 1.0;
            phase *= factor;
            phase += initPhase;
            samples[i] = Math.Sin(phase);
        }

        // 左端渐入窗施加在 [t0, 0]（f < f1），右端渐出窗施加在 [t2, signalEndTime]（f > f2），
        // 从而保证有效分析通带 [f1, f2] 内全程保持 1.0 平顶满幅！
        int leftCount = (int)Math.Floor(-t0 / dt);
        if (leftCount > 0) ApplyApChirpTaper(timeAxis, samples, 0, Math.Min(leftCount, n), 0.0, t0);
        // 由 f1·(f3/f1)^(t2/t3) = f2 反解出右端渐弱起点 t2 = (t3 / ln(f3/f1)) · ln(f2 / f1)
        double t2 = rightTaperStart ?? t3 / lnRatio * Math.Log(f2 / f1);
        double rightStart = signalEndTime - (signalEndTime - t2);
        int rightCount = (int)Math.Floor((signalEndTime - rightStart) / dt);
        if (rightCount > 0) ApplyApChirpTaper(timeAxis, samples, Math.Max(0, n - rightCount), n, rightStart, signalEndTime);
        return samples;
    }

    // 施加 APx500 CosineSquaredWindow（[0.5 + 0.5·cos(πu)]² = cos⁴(πu/2)）；交换 from/to 边界即可对称实现渐入/渐出。
    private static void ApplyApChirpTaper(double[] times, double[] signal, int start, int end, double from, double to)
    {
        // 余弦从 1 平滑过渡到 0，交换时间边界即可反向渐入。把包络乘到原信号上，可减轻突然开关产生的宽带瞬态。
        double inverseDuration = 1.0 / (to - from);
        for (int i = start; i < end; i++)
        {
            double radians = (times[i] - from) * Math.PI;
            radians *= inverseDuration;
            double raisedCosine = 0.5 * Math.Cos(Math.Clamp(radians, 0.0, Math.PI)) + 0.5;
            signal[i] *= raisedCosine * raisedCosine;
        }
    }

    /// <summary>按配置生成激励波形（支持 FastSweep、APx500 ApChirp 与通用对数 LogChirp，单位：线性峰值 FS）。</summary>
    public static double[] GenerateExcitationChirp(ContinuousSweepConfig config, int sampleRate)
    {
        // 根据 ChirpType 分派三大激励族：离散阶梯微步 Fast Sweep、无左窗 LogChirp、带负时间前导 ApChirp。
        if (config.ChirpType == ContinuousChirpType.FastSweep)
            return FastSweepGenerator.Generate(BenchFastSweep.Plan(config,sampleRate)).Samples;
        if (config.ChirpType == ContinuousChirpType.LogChirp)
            return GenerateLogChirp(config, sampleRate);

        // AP 型将分析截止 f2 与载波终点 f3 = min(0.49·Fs, 1.05·f2) 分开，留出上端渐弱段；下端另留负时间前导 t0。
        double f1 = Math.Clamp(config.StartFrequencyHz, 5.0, sampleRate * 0.40);
        double f2 = Math.Max(f1 + 10.0, CheckStopFrequency(config.StopFrequencyHz, sampleRate));
        double f3 = Math.Min(sampleRate * 0.49, f2 * 1.05);
        double t3 = Math.Clamp(config.DurationSeconds, 0.1, 15.0);
        double t0 = -Math.Min(0.05, t3 * 0.10);
        return GenerateApChirp(t0, t3, f1, f2, f3, sampleRate, config.LevelDbfs, out _);
    }

    // LogChirp 载波终点频率 f3 = min(Fs/2, 1.1·f2)，为 [f2, f3] 右端余弦平方淡出窗留出 10% 频率余量。
    internal static double LogChirpEndFrequency(double startHz, double stopHz, int sampleRate) =>
        Math.Min(sampleRate * 0.5, Math.Max(startHz + 10.0, stopHz) * 1.1);

    /// <summary>
    /// 生成标准 Farina 对数扫频（LogChirp）激励波形（单位：线性峰值 FS，0 dBFS = 1.0）。
    /// 瞬时频率在 <c>[0, T]</c> 内按 <c>f(t) = f1 · e^(t / L)</c> 扫至 <c>f3 = min(1.1·f2, Fs/2)</c>，
    /// 在有效分析频段 <c>[f1, f2]</c> 内保持恒定满幅，仅在 <c>(f2, f3]</c> 施加右端余弦平方淡出。
    /// </summary>
    public static double[] GenerateLogChirp(ContinuousSweepConfig config, int sampleRate)
    {
        double f1 = Math.Clamp(config.StartFrequencyHz, 5.0, sampleRate * 0.40);
        double f2 = Math.Max(f1 + 10.0, CheckStopFrequency(config.StopFrequencyHz, sampleRate));
        double duration = Math.Clamp(config.DurationSeconds, 0.1, 15.0);
        int n = Math.Max(2048, (int)Math.Round(duration * sampleRate));

        double amp = SignalGeneratorDsp.DbfsToLinearPeak(config.LevelDbfs);
        // 对齐 APx500 ChirpParams：载波在 [0, T3] 内从 F1 扫至 F3 = min(1.1·F2, Fs/2)，
        // 右端余弦平方窗施加在 [Freq2Time(F2), T3]（即有效频带 F2 之上），保持总长度不变且 [F1, F2] 全程满幅。
        double f3 = LogChirpEndFrequency(f1, f2, sampleRate);
        double lnRatio = Math.Log(f3 / f1);
        // Farina 扫频时间常数 L = T / ln(f3/f1)（单位：s/Neper）；相位系数 k = 2π·f1·L
        double l = duration / lnRatio;
        double k = 2.0 * Math.PI * f1 * l;
        double t2 = l * Math.Log(f2 / f1);
        double rightSpan = duration - t2;

        var chirp = new double[n];
        // 对齐 APx500 ChirpParams / LogChirp：t = 0 处 sin(0) = 0 无左端淡入窗，仅在 [t2, T] (F2..F3) 施加右端余弦平方淡出，
        // 避免在 [0, 2 ms] 截削起始低频能量导致 20 Hz 幅度误差与虚假谐波失真。
        for (int i = 0; i < n; i++)
        {
            double t = (double)i / sampleRate;
            double env = 1.0;
            if (rightSpan > 0.0 && t > t2)
            {
                double u = Math.Clamp((t - t2) / rightSpan, 0.0, 1.0);
                double rc = 0.5 * (1.0 + Math.Cos(Math.PI * u));
                env = rc * rc;
            }

            chirp[i] = amp * env * Math.Sin(k * (Math.Exp(t / l) - 1.0));
        }

        return chirp;
    }

    /// <summary>
    /// 直接从参考激励波形本身测量有效段 AES17 电平（dBFS，自动剔除首尾静音保护带与淡入淡出过渡）。
    /// 用于声学 SPL 绝对标定，彻底隔离界面发生器电平滑块对开环 WAV 分析结果的污染。
    /// </summary>
    public static double MeasureActiveReferenceLevelDbfs(ReadOnlySpan<double> referenceSignal)
    {
        if (referenceSignal.Length == 0) return -180.0;

        double peak = 0.0;
        for (int i = 0; i < referenceSignal.Length; i++)
        {
            double a = Math.Abs(referenceSignal[i]);
            if (a > peak) peak = a;
        }
        if (peak <= 1e-9) return -180.0;

        // 前后静音若计入 RMS 会把有效电平拉低。先以峰值的 5% 定位有效波形起止，再向内裁掉首尾 5% 过渡窗。
        double gate = peak * 0.05;
        int first = 0;
        while (first < referenceSignal.Length && Math.Abs(referenceSignal[first]) < gate) first++;
        int last = referenceSignal.Length - 1;
        while (last > first && Math.Abs(referenceSignal[last]) < gate) last--;

        int span = last - first + 1;
        if (span < 16) return -180.0;

        // 跳过首尾 5% 淡入淡出包络，在平顶稳态段计算均方根
        int trim = span >= 200 ? (int)(span * 0.05) : 0;
        int s0 = first + trim;
        int s1 = last - trim;
        if (s1 <= s0) { s0 = first; s1 = last; }

        // 交流 RMS² = E[x²] - (E[x])²（扣除直流偏置）；再按 0 dBFS 正弦 RMS = 1/√2 的定义，
        // 乘以 √2 后取 20·log10 得 AES17 dBFS 电平。
        double sumSq = 0, sum = 0;
        for (int i = s0; i <= s1; i++)
        {
            sum += referenceSignal[i];
            sumSq += referenceSignal[i] * referenceSignal[i];
        }
        int count = s1 - s0 + 1;
        double mean = sum / count;
        double rms = Math.Sqrt(Math.Max(0,sumSq / count - mean * mean));
        return SignalGeneratorDsp.LinearToDbfs(rms * AudioMetricsAnalyzer.Sqrt2);
    }

    /// <summary>
    /// 对真实采集或开环导入的 Chirp 响应执行完整参考/响应配对校验、削顶检测与正则化频域反卷积。
    /// 严格拦截：空白/静音参考、非宽带参考（选错文件）、截短录音、无相关响应与断线静音，绝不生成虚假 0 ms 曲线。
    /// </summary>
    public static ContinuousSweepResult AnalyzeDeconvolution(
        ReadOnlySpan<double> recordedResponse,
        ReadOnlySpan<double> referenceChirp,
        int sampleRate,
        ContinuousSweepConfig config,
        string sourceDescription = "Live Capture", int leakageOffsetSamples = 0, bool computeGroupDelay = true) =>
        AnalyzeDeconvolution(recordedResponse, referenceChirp, sampleRate, config, sourceDescription,
            leakageOffsetSamples, computeGroupDelay, null);

    public static ContinuousSweepResult AnalyzeDeconvolution(ReadOnlySpan<double> recordedResponse,
        ReadOnlySpan<double> referenceChirp, int sampleRate, ContinuousSweepConfig config,
        string sourceDescription, int leakageOffsetSamples, bool computeGroupDelay,
        Func<double[], double[]>? spectrumProduct)
    {
        config = BenchFastSweep.WithTableBand(config, sampleRate);
        if (referenceChirp.Length < 1024 || recordedResponse.Length < 1024)
            throw new InvalidOperationException("Chirp 激励或实测响应样本长度不足（需 >= 1024 点），无法执行反卷积。");

        ReadOnlySpan<double> fullAcquisition = recordedResponse;
        ReadOnlySpan<double> fullReference = referenceChirp;
        int plannedSamples = recordedResponse.Length;
        bool stateCapture = config.LogChirpDcPrefixSamples.HasValue;
        if (config.LogChirpDcPrefixSamples is int dcLength)
        {
            long stagger = Math.Abs((long)leakageOffsetSamples);
            if (config.ChirpType != ContinuousChirpType.LogChirp || config.OpenLoop ||
                dcLength <= 0 || dcLength > recordedResponse.Length - 1024 ||
                stagger > recordedResponse.Length - 1024 - dcLength ||
                (leakageOffsetSamples < 0 && stagger > referenceChirp.Length - 1024))
                throw new ArgumentException("APx 对数扫频采集的直流前缀或通道错开量无效。");
            int start = leakageOffsetSamples < 0 ? (int)stagger : 0;
            plannedSamples -= dcLength;
            // APx500 State 先用每个通道自身激励之前的前缀估计直流，再取等长的通道响应。
            double dc = 0;
            for (int i = start; i < start + dcLength; i++)
                dc += recordedResponse[i];
            dc /= dcLength;
            var corrected = recordedResponse.Slice(start + dcLength, plannedSamples - (int)stagger).ToArray();
            for (int i = 0; i < corrected.Length; i++)
                corrected[i] -= dc;
            recordedResponse = corrected;
            for (int i = 0; i < start; i++)
                if (referenceChirp[i] != 0)
                    throw new ArgumentException("APx 对数扫频参考缺少通道错开的补零段。");
            referenceChirp = referenceChirp[start..];
        }

        // 1. 校验参考激励有效性（拦截空白/静音参考 WAV）与有效激励跨度
        // 参考波形是后面做除法的分母。先验证它确实含有足够长的有效激励，再看录到的响应够不够长。
        double refPeak = 0.0;
        for (int i = 0; i < referenceChirp.Length; i++)
        {
            double a = Math.Abs(referenceChirp[i]);
            if (a > refPeak) refPeak = a;
        }
        double refActiveLevelDbfs = MeasureActiveReferenceLevelDbfs(referenceChirp);
        if (refPeak <= 1e-6 || refActiveLevelDbfs < -90.0)
            throw new InvalidOperationException($"参考激励无效或为静音（实测 {refActiveLevelDbfs:F1} dBFS），拒绝生成反卷积曲线。");

        double refGate = refPeak * 0.05;
        int refFirst = 0;
        while (refFirst < referenceChirp.Length && Math.Abs(referenceChirp[refFirst]) < refGate) refFirst++;
        int refLast = referenceChirp.Length - 1;
        while (refLast > refFirst && Math.Abs(referenceChirp[refLast]) < refGate) refLast--;
        int activeRefSpan = refLast - refFirst + 1;
        if (activeRefSpan < 1024)
            throw new InvalidOperationException($"参考激励有效时长过短（仅 {activeRefSpan} 样本），无法构成有效 Chirp 扫频。");

        // 2. 拦截截短录音（实录长度明显短于参考有效激励长度）
        if (recordedResponse.Length < (int)(activeRefSpan * 0.90))
            throw new InvalidOperationException($"响应录音被截短（仅 {recordedResponse.Length} 样本，参考有效段需至少 {activeRefSpan} 样本）。");

        // 3. 校验实际响应信号强度与削顶状态（拦截断线/无输入）
        // 峰值接近数字满量程提示可能削顶；整段 RMS 太小则无法可靠反推出系统响应。峰值和 RMS 分别检查这两个条件。
        double rawPeak = 0.0;
        double sumSq = 0.0;
        for (int i = 0; i < recordedResponse.Length; i++)
        {
            double v = recordedResponse[i];
            double abs = Math.Abs(v);
            if (abs > rawPeak) rawPeak = abs;
            sumSq += v * v;
        }
        double respRmsDbfs = SignalGeneratorDsp.LinearToDbfs(Math.Sqrt(sumSq / recordedResponse.Length) * AudioMetricsAnalyzer.Sqrt2);
        if (respRmsDbfs < MinimumResponseLevelDbfs)
            throw new InvalidOperationException($"未检测到有效 Chirp 响应信号（实测 {respRmsDbfs:F1} dBFS，可能已拔掉环回线/麦克风或输入静音）。");
        if (stateCapture)
        {
            rawPeak = 0;
            foreach (double sample in fullAcquisition)
                rawPeak = Math.Max(rawPeak, Math.Abs(sample));
        }
        bool wasClipping = rawPeak >= 0.999;

        double inverseReferenceGain = 0;
        double[]? externalReference = null;
        ReadOnlySpan<double> inverseReference = referenceChirp;
        if (stateCapture)
        {
            var internalReference = ChirpResultMath.ExtendLogChirpReference(
                referenceChirp, plannedSamples, sampleRate, config, out inverseReferenceGain, out externalReference,
                stateReference: true);
            if (internalReference == null || inverseReferenceGain <= 0)
                throw new InvalidOperationException("参考激励与配置的 APx 对数扫频不符。");
            inverseReference = internalReference;
        }
        int lenX = inverseReference.Length;
        int lenY = recordedResponse.Length;
        bool isFastSweep = config.ChirpType == ContinuousChirpType.FastSweep;
        int before = (int)(0.05 * sampleRate);

        // 对齐 APx500 ChirpParams：连续扫频采用 GoodLengths 帧长（而非 2 的幂过度补零），
        // 保证线性 IR 门长 linFftLen = FftLength / 2 及频率分辨率与原版一致；Fast Sweep 维持独立离散分析路径。
        int fftSize = isFastSweep
            ? NextPowerOfTwo(Math.Max(4096, Math.Max(lenX, lenY) + Math.Min(lenX, lenY) / 2))
            : SequenceTransform.NextLength(Math.Max(Math.Max(lenX, plannedSamples), 2 * before + 2), allowShort: true);

        Complex[]? linearCorrection = null;
        if (externalReference != null)
        {
            var externalSpectrum = new Complex[fftSize];
            for (int i = 0; i < externalReference.Length; i++) externalSpectrum[i] = externalReference[i];
            SequenceTransform.Forward(externalSpectrum);
            linearCorrection = new Complex[fftSize / 4 + 1];
            for (int k = 0; k < linearCorrection.Length; k++) linearCorrection[k] = externalSpectrum[2 * k];
        }

        var xBuf = new Complex[fftSize];
        var yBuf = new Complex[fftSize];
        for (int i = 0; i < lenX; i++) xBuf[i] = new Complex(inverseReference[i], 0.0);
        for (int i = 0; i < lenY; i++) yBuf[i] = new Complex(recordedResponse[i], 0.0);

        SequenceTransform.Forward(xBuf);
        SequenceTransform.Forward(yBuf);

        double maxPower = 0.0;
        double deconvBinHz = (double)sampleRate / fftSize;
        int fStartBin = Math.Clamp((int)Math.Ceiling(Math.Max(20.0, config.StartFrequencyHz) / deconvBinHz), 1, fftSize / 2 - 2);
        double stopHz = CheckStopFrequency(config.StopFrequencyHz, sampleRate);
        int fStopBin = Math.Clamp((int)Math.Floor(stopHz / deconvBinHz), fStartBin + 1, fftSize / 2 - 1);
        for (int i = fStartBin; i <= fStopBin; i++)
        {
            double p = xBuf[i].Real * xBuf[i].Real + xBuf[i].Imaginary * xBuf[i].Imaginary;
            if (p > maxPower) maxPower = p;
        }
        if (maxPower <= 1e-18)
            throw new InvalidOperationException("参考激励频谱无有效交流能量，无法执行反卷积。");

        // 4. 校验参考信号在目标扫频带内具备宽带覆盖（拦截误选单音或非 Chirp 文件作为参考）
        // 检查频带中有多少点获得了足够激励。若参考只含一个强音，单凭该音无法判断整条系统频响。Fast Sweep 的离散激励另有分析分支。
        double bandFloor = maxPower * Math.Pow(10.0, -45.0 / 10.0);
        int checkedBins = 0, excitedBins = 0;
        int stride = Math.Max(1, (fStopBin - fStartBin) / 256);
        for (int b = fStartBin; b <= fStopBin; b += stride)
        {
            checkedBins++;
            double p = xBuf[b].Real * xBuf[b].Real + xBuf[b].Imaginary * xBuf[b].Imaginary;
            if (p >= bandFloor) excitedBins++;
        }
        if (!isFastSweep && checkedBins > 8 && (double)excitedBins / checkedBins < 0.25)
            throw new InvalidOperationException($"参考文件不是有效的宽带扫频激励（目标频带仅 {excitedBins * 100.0 / checkedBins:F0}% 受激，可能选错了参考文件）。");

        double minimumReferenceMagnitude = Math.Sqrt(maxPower) * 1e-6;
        int half = fftSize / 2;

        if (isFastSweep)
        {
            var hSpec = new Complex[fftSize];
            double eps = Math.Max(maxPower * 1e-7, 1e-18);
            for (int i = 0; i < fftSize; i++)
            {
                double denom = xBuf[i].Real * xBuf[i].Real + xBuf[i].Imaginary * xBuf[i].Imaginary + eps;
                var inverse = Complex.Conjugate(xBuf[i]) / denom;
                hSpec[i] = spectrumProduct == null ? yBuf[i] * inverse : inverse;
            }
            if (spectrumProduct != null) ApplySpectrumProduct(yBuf, hSpec, 0, fftSize, spectrumProduct);
            var irComplex = (Complex[])hSpec.Clone();
            SequenceTransform.Inverse(irComplex);
            var fullIrFast = new double[fftSize];
            int rawPeakFast = 0;
            double peakAbsFast = 0.0, irSumSqFast = 0.0;
            for (int i = 0; i < fftSize; i++)
            {
                double val = irComplex[i].Real;
                fullIrFast[i] = val;
                irSumSqFast += val * val;
                if (Math.Abs(val) > peakAbsFast) { peakAbsFast = Math.Abs(val); rawPeakFast = i; }
            }
            double irRmsFast = Math.Sqrt(irSumSqFast / fftSize);
            double irCrestFast = irRmsFast > 1e-18 ? peakAbsFast / irRmsFast : 0.0;
            if (peakAbsFast <= 1e-6 || irCrestFast < 6.0)
                throw new InvalidOperationException($"参考激励与实测响应未形成有效相关脉冲峰（IR 峰均比 {irCrestFast:F2} < 6.0，可能文件不配对、严重失步或仅为无关噪声）。");

            int signedPeakFast = rawPeakFast <= half ? rawPeakFast : rawPeakFast - fftSize;
            double delayMsFast = signedPeakFast * 1000.0 / sampleRate;
            int tailFast = (int)(sampleRate * Math.Clamp(config.ResponseTailMs / 1000.0, 0.1, 3.0));
            int firstFast = Math.Max(-half, Math.Min(0, signedPeakFast) - (int)Math.Ceiling(sampleRate * 0.010));
            int lastFast = Math.Min(half - 1, Math.Max(0, signedPeakFast) + tailFast);
            int lenFast = lastFast - firstFast + 1;
            var irDispFast = new double[lenFast];
            var irTimeFast = new double[lenFast];
            for (int i = 0; i < lenFast; i++)
            {
                int sample = firstFast + i;
                irDispFast[i] = fullIrFast[(sample + fftSize) % fftSize];
                irTimeFast[i] = sample * 1000.0 / sampleRate;
            }
            double calFast = AudioMetricsAnalyzer.ComputeCalibrationGainOffsetDb(
                config.InputFullScaleVoltageVrms, config.OutputFullScaleVoltageVrms);
            var fastPoints = ExtractResponsePointsFromSpectrum(
                hSpec, sampleRate, config.StartFrequencyHz, stopHz,
                config.OutputPoints == 0 ? 1200 : config.OutputPoints, refActiveLevelDbfs, gainOffsetDb: calFast,
                phaseMode: config.PhaseMode, delaySamples: signedPeakFast,
                measuredMagnitude: bin => xBuf[bin].Magnitude >= minimumReferenceMagnitude ? yBuf[bin].Magnitude / xBuf[bin].Magnitude : double.NaN);
            return BenchFastSweep.Analyze(recordedResponse, referenceChirp, sampleRate, config, signedPeakFast,
                new(fastPoints, irDispFast, irTimeFast, delayMsFast, signedPeakFast, peakAbsFast, sampleRate,
                    wasClipping, sourceDescription, EnergyTimeCurveDb: ComputeEnergyTimeCurveDb(irDispFast),
                    Acquired: recordedResponse.ToArray(), Reference: referenceChirp.ToArray()));
        }

        // 【核心第 6 步：APx500 限幅正则化频域反卷积与半缓冲居中】
        // 对齐 APx500 ChirpParams ctor (L28295-28347)：
        // - 在通带 [f1, f2] 内直接使用精确逆滤波器 1 / X(k)；
        // - 在低频带外 (k <= lowRefBin) 限幅至 100 · |1 / X(f1)|，在高频带外 (k > highRefBin)
        //   限幅至 1.1 · |1 / X(f2)|，防止参考频谱归零处将背景噪声放大成海量虚假震荡；
        // - 乘以 (-1)^k = e^{-jπk}：由傅里叶时移性质，这等价于把时域脉冲响应循环平移 fftSize/2 点，
        //   使物理时间零点 t = 0 精准落在 centeredIr[half]（缓冲区正中央）！
        //   居中之后，正延迟的线性脉冲响应自然落在右半区，而负时间轴上的各阶谐波脉冲自然落在左半区，
        //   不再横跨数组首尾边界，大幅简化后续切窗。
        int lowRefBin = Math.Clamp((int)Math.Round(config.StartFrequencyHz / sampleRate * fftSize, MidpointRounding.AwayFromZero), 1, half - 2);
        int highRefBin = Math.Clamp((int)Math.Round(stopHz / sampleRate * fftSize, MidpointRounding.AwayFromZero), lowRefBin + 1, half - 1);
        double lowMag = Math.Max(xBuf[lowRefBin].Magnitude, minimumReferenceMagnitude);
        double highMag = Math.Max(xBuf[highRefBin].Magnitude, minimumReferenceMagnitude);
        double lowInvLimit = 100.0 / lowMag;
        double highInvLimit = 1.1 / highMag;
        // The bounded DC inverse contributes a constant to the response.
        // Retain it in the linear gate: windowing otherwise spreads the
        // omitted DC component into the first measured frequencies.
        // 直流格（k = 0）的限幅逆分量在时域表现为一个微小常值偏移 linearDc；
        // 在后续对线性门窗加窗前把它补回，避免突然丢弃直流在 20 Hz 附近引入窗旁瓣泄漏误差。
        double dcMagnitude = Math.Abs(xBuf[0].Real);
        double dcInverse = dcMagnitude >= minimumReferenceMagnitude
            ? Math.CopySign(Math.Min(1.0 / dcMagnitude, lowInvLimit), xBuf[0].Real)
            : 0.0;
        double linearDc = config.ChirpType == ContinuousChirpType.LogChirp ? yBuf[0].Real * dcInverse / fftSize : 0.0;

        var hCenteredSpec = new Complex[fftSize];
        if (stateCapture)
        {
            hCenteredSpec[0] = fftSize * linearDc;
            linearDc = 0;
        }
        for (int k = 1; k <= half; k++)
        {
            double mag = xBuf[k].Magnitude;
            Complex inv;
            if (mag >= minimumReferenceMagnitude)
            {
                inv = Complex.One / xBuf[k];
                double invMag = 1.0 / mag;
                if (k <= lowRefBin && invMag > lowInvLimit) inv *= lowInvLimit / invMag;
                else if (k > highRefBin && invMag > highInvLimit) inv *= highInvLimit / invMag;
            }
            else
            {
                inv = Complex.Zero;
            }
            // 奇数频格取负号即乘以 (-1)^k，将时域 t = 0 平移至 fftSize / 2
            if ((k & 1) != 0) inv = -inv;
            hCenteredSpec[k] = spectrumProduct == null ? yBuf[k] * inv : inv;
            if (linearCorrection != null && (k & 1) == 0)
                linearCorrection[k / 2] = InvertCorrection(linearCorrection[k / 2] * inv);
        }
        if (linearCorrection != null) linearCorrection[0] = InvertCorrection(linearCorrection[0] * dcInverse);
        static Complex InvertCorrection(Complex denominator) => denominator == Complex.Zero
            ? new Complex(double.NaN, double.NaN)
            : Complex.One / denominator;
        if (spectrumProduct != null) ApplySpectrumProduct(yBuf, hCenteredSpec, 1, half + 1, spectrumProduct);
        // 补齐共轭对称负频谱 H[N - k] = conj(H[k])，保证逆变换结果严格为实数冲激响应
        for (int k = 1; k < half; k++)
            hCenteredSpec[fftSize - k] = Complex.Conjugate(hCenteredSpec[k]);

        // APx FullAnalysis derives both responses from the same internal-reference IR.
        // 若启用谐波提取且非 State 内部参考路径，则额外用“高频延伸内部参考”做一次反卷积得到 harmonicIr，
        // 避免外部参考在 f2..f3 处的淡出窗把高阶谐波（k·f > f2）的逆响应压扁。
        double[]? harmonicIr = !stateCapture && config.ExtractHarmonics && config.ChirpType == ContinuousChirpType.LogChirp
            ? DeconvolveLogHarmonics(referenceChirp, recordedResponse, yBuf, sampleRate, config, spectrumProduct)
            : null;

        // 反卷积回到时域（t = 0 精确位于 half = fftSize / 2）
        SequenceTransform.Inverse(hCenteredSpec);
        var centeredIr = new double[fftSize];
        double irSumSq = 0.0;
        int globalPeakIdx = half;
        double globalPeakAbs = 0.0;
        for (int i = 0; i < fftSize; i++)
        {
            double val = hCenteredSpec[i].Real;
            centeredIr[i] = val;
            irSumSq += val * val;
            double abs = Math.Abs(val);
            if (abs > globalPeakAbs) { globalPeakAbs = abs; globalPeakIdx = i; }
        }

        // 【核心第 7 步：因果窗口寻峰与子采样延迟估计】
        // APx500 FullAnalysis 从触发点前 50 ms（half - before）开始向右搜索线性主峰，
        // 避开远端负时间轴上的大谐波脉冲；若非 State 模式下全局峰显著（> 2×）大于因果峰（如开环录音提前起始），
        // 才回退采纳全局峰。
        int causalSearchStart = Math.Max(0, half - before);
        int peakInFullIr = causalSearchStart;
        double peakAbs = 0.0;
        for (int i = causalSearchStart; i < fftSize; i++)
        {
            double abs = Math.Abs(centeredIr[i]);
            if (abs > peakAbs) { peakAbs = abs; peakInFullIr = i; }
        }
        if (!stateCapture && globalPeakAbs > peakAbs * 2.0)
        {
            peakAbs = globalPeakAbs;
            peakInFullIr = globalPeakIdx;
        }

        // 校验反卷积脉冲响应的峰均比（Crest Factor >= 6.0）：
        // 两段无关噪声或错配文件做反卷积时，能量均匀摊在整段 IR 中，峰均比只有 ~3~4；
        // 真正相关的冲激响应会把几秒的能量聚成一根尖刺，峰均比通常高达几十到上千。
        double irRms = Math.Sqrt(irSumSq / fftSize);
        double irCrest = irRms > 1e-18 ? peakAbs / irRms : 0.0;
        if (peakAbs <= 1e-6 || irCrest < 6.0)
            throw new InvalidOperationException($"参考激励与实测响应未形成有效相关脉冲峰（IR 峰均比 {irCrest:F2} < 6.0，可能文件不配对、严重失步或仅为无关噪声）。");

        // 用 Kaiser-sinc 256 相位表将整采样峰 peakInFullIr 细化到 < 1/256 采样点，换算为精确传播延迟（ms）
        int signedPeakIdx = peakInFullIr - half;
        double fractionalPeakIdx = ChirpResultMath.PeakInterp(centeredIr, peakInFullIr);
        double delayMs = (fractionalPeakIdx - half) * 1000.0 / sampleRate;

        int harmonicPeak = harmonicIr == null ? peakInFullIr : harmonicIr.Length / 2 + signedPeakIdx;
        if (harmonicIr != null && (uint)harmonicPeak >= (uint)harmonicIr.Length)
        {
            harmonicIr = null;
            harmonicPeak = peakInFullIr;
        }

        // 高速错开串扰模式：对齐 APx500 OPPE837xSG，从居中 IR 原位切除 ±1 ms 串扰脉冲，
        // 既分离出串扰响应，又不截断直通通道的线性窗长（避免 Ch1 低频响应、相位与群延迟劣化）。
        double[]? excisedXtalkSlice = null;
        if (leakageOffsetSamples != 0)
        {
            // APx FullAnalysis takes its harmonic slices before removing the
            // staggered input from the impulse used for crosstalk and linear results.
            if (!stateCapture && config.ChirpType == ContinuousChirpType.LogChirp && config.ExtractHarmonics && harmonicIr == null)
                harmonicIr = (double[])centeredIr.Clone();
            excisedXtalkSlice = ChirpCrosstalk.ExciseStaggeredImpulse(centeredIr, peakInFullIr, leakageOffsetSamples, sampleRate, stopHz, removeFromImpulse: !stateCapture);
        }

        // APx500 copies LinImpResp from the trigger-relative window before it searches for a peak.
        // 截取出用于 UI 显示和声学后处理的因果脉冲响应 irDisplay 及对应时间轴 irTimeMs（ms）
        int firstSample = stateCapture ? causalSearchStart - half : Math.Max(-half, Math.Min(0, signedPeakIdx) - before);
        int lastSample = half - 1;
        int length = lastSample - firstSample + 1;
        var irDisplay = new double[length];
        var irTimeMs = new double[length];
        for (int i = 0; i < length; i++)
        {
            int sample = firstSample + i;
            irDisplay[i] = centeredIr[half + sample];
            irTimeMs[i] = sample * 1000.0 / sampleRate;
        }

        // 物理电压标定偏置 = 20·log10(V_in_FS / V_out_FS)（dB）
        double calGainOffsetDb = AudioMetricsAnalyzer.ComputeCalibrationGainOffsetDb(
            config.InputFullScaleVoltageVrms, config.OutputFullScaleVoltageVrms);

        // 【核心第 8 步：线性脉冲响应非对称门窗 + 频谱/群延迟提取】
        // 为什么不直接拿反卷积全长频谱 hCenteredSpec 当线性频响？
        // 因为全长 IR 的负时间轴上还混着 2..20 次谐波脉冲！直接看全长频谱会把谐波能量算进线性频响里。
        // 因此只截取主峰所在的因果线性窗口（长度 linFftLen = half），施加 TrackPeak 非对称窗（左 90%、右 95%），
        // 把左侧的谐波脉冲彻底挡在窗外，再做 FFT 才是纯净的“线性基波频响 linearSpec”！
        // LogChirp 严格采用原版加窗脉冲频谱（不做 refGatedBuf 除法，避免 20–50 Hz +0.097 dB 边缘畸变）；
        // 仅保留给旧版非界面 ApChirp 的带限参考窗归一以维持历史单测口径。
        bool normalizeLegacyApChirp = config.ChirpType == ContinuousChirpType.ApChirp;
        double[]? centeredRefIr = null;
        if (normalizeLegacyApChirp)
        {
            var refCenteredSpec = new Complex[fftSize];
            refCenteredSpec[0] = Complex.Zero;
            for (int k = 1; k <= half; k++)
            {
                double mag = xBuf[k].Magnitude;
                Complex inv = mag >= minimumReferenceMagnitude ? Complex.One / xBuf[k] : Complex.Zero;
                if (mag >= minimumReferenceMagnitude)
                {
                    double invMag = 1.0 / mag;
                    if (k <= lowRefBin && invMag > lowInvLimit) inv *= lowInvLimit / invMag;
                    else if (k > highRefBin && invMag > highInvLimit) inv *= highInvLimit / invMag;
                }
                if ((k & 1) != 0) inv = -inv;
                refCenteredSpec[k] = xBuf[k] * inv;
                if (k < half) refCenteredSpec[fftSize - k] = Complex.Conjugate(refCenteredSpec[k]);
            }
            SequenceTransform.Inverse(refCenteredSpec);
            centeredRefIr = new double[fftSize];
            for (int i = 0; i < fftSize; i++) centeredRefIr[i] = refCenteredSpec[i].Real;
        }

        int linStart = peakInFullIr >= causalSearchStart ? causalSearchStart : Math.Max(0, peakInFullIr - before);
        int available = fftSize - linStart;
        int peakInLin = peakInFullIr - linStart;
        int linFftLen = 2 * (half / 2);
        int sliceStart = Math.Clamp(peakInLin - linFftLen / 2, 0, Math.Max(0, available - linFftLen));
        int used = Math.Min(available, linFftLen);
        int peakInSlice = peakInLin - sliceStart;
        var asymWin = SequenceFrequencyResponse.CreateImpulseWindow(used, peakInSlice, 0.90, 0.95);

        bool needGd = !config.OpenLoop && computeGroupDelay;
        var gatedBuf = new Complex[linFftLen];
        Complex[]? refGatedBuf = normalizeLegacyApChirp ? new Complex[linFftLen] : null;
        // 若需要群延迟，同步准备以主峰为时间零点（rel = i - peakInSlice）的时间矩序列 rel · ySample
        Complex[]? gatedMomentBuf = needGd ? new Complex[linFftLen] : null;
        Complex[]? refMomentBuf = needGd && normalizeLegacyApChirp ? new Complex[linFftLen] : null;
        for (int i = 0; i < used; i++)
        {
            double w = asymWin[i];
            int rel = i - peakInSlice;
            double ySample = (centeredIr[linStart + sliceStart + i] + linearDc) * w;
            gatedBuf[i] = new Complex(ySample, 0.0);
            if (needGd)
                gatedMomentBuf![i] = new Complex(ySample * rel, 0.0);
            if (normalizeLegacyApChirp)
            {
                int refSrc = half + rel;
                double rSample = (uint)refSrc < (uint)fftSize ? centeredRefIr![refSrc] * w : 0.0;
                refGatedBuf![i] = new Complex(rSample, 0.0);
                if (needGd) refMomentBuf![i] = new Complex(rSample * rel, 0.0);
            }
        }
        SequenceTransform.Forward(gatedBuf);
        if (refGatedBuf is not null) SequenceTransform.Forward(refGatedBuf);
        if (needGd)
        {
            SequenceTransform.Forward(gatedMomentBuf!);
            if (refMomentBuf is not null) SequenceTransform.Forward(refMomentBuf);
        }

        // 将主峰平移回下标 0（乘以 e^{+j·2π·k·peakInSlice / linFftLen}），得到“围绕主峰对齐”的复频谱 linearSpec，
        // 这样相位曲线在未还原传播延迟前最平缓，便于高质量展开（unwrap）。
        var linearSpec = new Complex[linFftLen];
        double linBinHz = (double)sampleRate / linFftLen;
        int linHalf = linFftLen / 2;
        double peakPhaseStep = Math.Tau * peakInSlice / linFftLen;
        for (int k = 0; k <= linHalf; k++)
        {
            int xBin = Math.Clamp((int)Math.Round(k * linBinHz / deconvBinHz), 0, half);
            Complex val;
            if (xBuf[xBin].Magnitude < minimumReferenceMagnitude)
                val = new Complex(double.NaN, double.NaN);
            else if (refGatedBuf is not null)
                val = refGatedBuf[k].Magnitude >= 1e-6 ? gatedBuf[k] / refGatedBuf[k] : new Complex(double.NaN, double.NaN);
            else
                val = gatedBuf[k] * (linearCorrection?[k] ?? Complex.One) * Complex.FromPolarCoordinates(1.0, k * peakPhaseStep);
            linearSpec[k] = val;
            if (k > 0 && k < linHalf) linearSpec[linFftLen - k] = Complex.Conjugate(val);
        }

        double MeasuredMagnitude(int bin) => linearSpec[bin].Magnitude;
        var points = ExtractResponsePointsFromSpectrum(
            linearSpec, sampleRate, config.StartFrequencyHz, stopHz,
            config.OutputPoints == 0 ? 1200 : config.OutputPoints, refActiveLevelDbfs, gainOffsetDb: calGainOffsetDb,
            phaseMode: config.PhaseMode, delaySamples: signedPeakIdx, measuredMagnitude: MeasuredMagnitude,
            alreadyPeakAligned: true);

        // 激励包络可能随频率改变。把每个频点的激励电平加回数字增益，才能估计该点的响应电平。
        var envelope = stateCapture ? null : SweepReferenceLevels.Measure(referenceChirp, sampleRate, config.StartFrequencyHz, config.StopFrequencyHz);
        if (stateCapture)
            refActiveLevelDbfs = SignalGeneratorDsp.LinearToDbfs(inverseReferenceGain);
        double ExcitationLevel(double hz) => envelope == null ? refActiveLevelDbfs : FrequencyGainTable.GainAtHz(envelope, hz);
        double referenceHz = Math.Clamp(1000, config.StartFrequencyHz, stopHz);
        double referenceLevel = SpectrumGain(referenceHz, linBinHz, linFftLen, MeasuredMagnitude, 0) + ExcitationLevel(referenceHz);

        SweepSpectrum? measuredSpectrum = null;
        if (config.OutputPoints == 0)
        {
            Func<int, double> magnitudeAt = MeasuredMagnitude;
            var hz = stateCapture
                ? StateLinearFrequencies(config.StartFrequencyHz, stopHz, sampleRate, linFftLen)
                : SpectrumFrequencies(config.StartFrequencyHz, stopHz, linBinHz);
            var gains = new double[hz.Length];
            var levels = new double[hz.Length];
            var relative = new double[hz.Length];
            var phase = ExtractChirpPhases(linearSpec, hz, linBinHz, signedPeakIdx, config.PhaseMode, alreadyPeakAligned: true);
            for (int i = 0; i < hz.Length; i++)
            {
                double g = SpectrumGain(hz[i], linBinHz, linFftLen, magnitudeAt, calGainOffsetDb);
                gains[i] = g;
                levels[i] = g - calGainOffsetDb + ExcitationLevel(hz[i]);
                relative[i] = levels[i] - referenceLevel;
                if (!double.IsFinite(g)) phase[i] = double.NaN;
            }
            measuredSpectrum = new(hz, gains, levels, relative, phase);
        }
        for (int i = 0; i < points.Count; i++)
        {
            var p = points[i];
            double excitation = ExcitationLevel(p.FrequencyHz);
            double level = p.Ch1GainDb - calGainOffsetDb + excitation;
            points[i] = p with
            {
                ExcitationToneDbfs = excitation,
                Ch1LevelDbfs = level,
                Ch2LevelDbfs = level,
                Ch1RelativeDb = level - referenceLevel,
                Ch2RelativeDb = level - referenceLevel
            };
        }

        double[] etcDb = ComputeEnergyTimeCurveDb(irDisplay);

        IReadOnlyList<FrequencyResponsePoint>? h2Points = null;
        IReadOnlyList<FrequencyResponsePoint>? h3Points = null;
        IReadOnlyList<FrequencyResponsePoint>? thdPoints = null;
        Dictionary<int, BenchTrace>? productLevels = null;
        if (config.ExtractHarmonics)
        {
            var harm = ChirpResultMath.ExtractContinuousHarmonics(
                harmonicIr ?? centeredIr, harmonicPeak, plannedSamples, linearSpec, linFftLen, sampleRate, config,
                points, ExcitationLevel, useIecRatio: true, harmonicSampleCount: fullAcquisition.Length);
            h2Points = harm.H2;
            h3Points = harm.H3;
            thdPoints = harm.Thd;
            productLevels = harm.ProductLevels.Count > 0 ? harm.ProductLevels : null;
        }

        BenchTrace? crosstalk = null;
        SweepCrosstalkSpectrum? highSpeedCrosstalk = null;
        if (leakageOffsetSamples != 0)
        {
            int harmFftLen = SequenceTransform.NextLength(Math.Max(fullAcquisition.Length >> 3, 1024), allowShort: true);
            if (excisedXtalkSlice != null)
            {
                highSpeedCrosstalk = ChirpCrosstalk.FromExcisedImpulse(excisedXtalkSlice, linearSpec, linFftLen,
                    harmFftLen, sampleRate, config.StartFrequencyHz, stopHz, ExcitationLevel);
                crosstalk = highSpeedCrosstalk?.RelativeTo(highSpeedCrosstalk);
            }
            else
                crosstalk = ChirpCrosstalk.FromStaggeredImpulse(centeredIr, peakInFullIr, leakageOffsetSamples,
                    points.Where(point => point.FrequencyHz >= 1000).Select(point => point.FrequencyHz).ToArray(), sampleRate);
        }

        BenchTrace? groupDelay = null;
        if (needGd && gatedMomentBuf is not null)
        {
            var gdFreqs = measuredSpectrum != null ? measuredSpectrum.Frequencies
                : points.Select(p => p.FrequencyHz).ToArray();
            var gdMs = new double[gdFreqs.Length];
            double msPerSample = 1000.0 / sampleRate;
            for (int i = 0; i < gdFreqs.Length; i++)
            {
                int bin = (int)Math.Round(gdFreqs[i] * linFftLen / sampleRate);
                if (bin is > 0 && bin < linHalf && gatedBuf[bin].Magnitude > 1e-8 && (refGatedBuf is null || refGatedBuf[bin].Magnitude > 1e-6))
                {
                    double yMoment = (gatedMomentBuf[bin] / gatedBuf[bin]).Real;
                    double rMoment = refMomentBuf is not null && refGatedBuf is not null ? (refMomentBuf[bin] / refGatedBuf[bin]).Real : 0.0;
                    double samples = linearCorrection == null
                        ? signedPeakIdx + yMoment - rMoment
                        : ((gatedMomentBuf![bin] + signedPeakIdx * gatedBuf[bin]) / (gatedBuf[bin] * linearCorrection[bin])).Real;
                    gdMs[i] = samples * msPerSample;
                }
                else gdMs[i] = double.NaN;
            }
            groupDelay = new(gdFreqs, gdMs);
        }

        return new ContinuousSweepResult(
            points, irDisplay, irTimeMs, delayMs, signedPeakIdx, peakAbs, sampleRate,
            wasClipping, sourceDescription, h2Points, h3Points, thdPoints, etcDb,
            Acquired: fullAcquisition.ToArray(), Reference: fullReference.ToArray(),
            CrosstalkMode: crosstalk == null ? ChirpCrosstalkMode.None : ChirpCrosstalkMode.HighSpeed, Crosstalk: crosstalk,
            ProductLevels: productLevels,
            GroupDelay: groupDelay,
            MeasuredSpectrum: measuredSpectrum)
        {
            WaveformPretriggerSamples = config.LogChirpDcPrefixSamples.GetValueOrDefault(),
            HighSpeedCrosstalk = highSpeedCrosstalk
        };
    }

    // 使用高频延伸内部参考（ExtendLogChirpReference）执行谐波专用反卷积：
    // 保证 k·f 落在原外部参考 f2..f3 渐弱段甚至之上的高阶谐波，依然获得平坦、未限幅的逆滤波响应。
    private static double[]? DeconvolveLogHarmonics(ReadOnlySpan<double> reference, ReadOnlySpan<double> input,
        Complex[] response, int rate, ContinuousSweepConfig config, Func<double[], double[]>? spectrumProduct)
    {
        var extended = ChirpResultMath.ExtendLogChirpReference(reference, input.Length, rate, config, out _, out _);
        if (extended == null) return null;
        int n = SequenceTransform.NextLength(Math.Max(response.Length, extended.Length), allowShort: true);
        var inverse = new Complex[n];
        for (int k = 0; k < extended.Length; k++) inverse[k] = extended[k];
        SequenceTransform.Forward(inverse);

        int half = n / 2;
        int lo = Math.Clamp((int)Math.Round(config.StartFrequencyHz / rate * n, MidpointRounding.AwayFromZero), 1, half - 2);
        int hi = Math.Clamp((int)Math.Round(config.StopFrequencyHz / rate * n, MidpointRounding.AwayFromZero), lo + 1, half - 1);
        double maximum = 0;
        for (int k = lo; k <= hi; k++) maximum = Math.Max(maximum, inverse[k].Magnitude);
        double minimum = Math.Max(maximum * 1e-6, 1e-30);
        double lowCap = 100 / Math.Max(inverse[lo].Magnitude, minimum);
        double highCap = 1.1 / Math.Max(inverse[hi].Magnitude, minimum);
        inverse[0] = Complex.Zero;
        for (int k = 1; k <= half; k++)
        {
            double magnitude = inverse[k].Magnitude;
            if (magnitude < minimum) { inverse[k] = Complex.Zero; continue; }
            double gain = 1 / magnitude;
            if (k <= lo) gain = Math.Min(gain, lowCap);
            else if (k > hi) gain = Math.Min(gain, highCap);
            // 乘以 (-1)^k 将时间零点居中于 n/2，并用 conj(X)/|X|² 形成正则化复逆谱
            inverse[k] = (k % 2 != 0 ? -gain : gain) * Complex.Conjugate(inverse[k]) / magnitude;
        }
        if (n != response.Length)
        {
            response = new Complex[n];
            for (int k = 0; k < input.Length; k++) response[k] = input[k];
            SequenceTransform.Forward(response);
        }
        if (spectrumProduct == null)
            for (int k = 1; k <= half; k++) inverse[k] *= response[k];
        else
            ApplySpectrumProduct(response, inverse, 1, half + 1, spectrumProduct);
        for (int k = 1; k < half; k++) inverse[n - k] = Complex.Conjugate(inverse[k]);
        SequenceTransform.Inverse(inverse);
        var impulse = new double[n];
        for (int k = 0; k < n; k++) impulse[k] = inverse[k].Real;
        return impulse;
    }

    // 硬件协处理器（BX71 PL）频谱复乘卸载适配器：每次最多提交 32768 复频格以控制设备端 DDR 临时缓冲上限。
    private static void ApplySpectrumProduct(Complex[] response, Complex[] inverse, int start, int end,
        Func<double[], double[]> multiply)
    {
        for (int offset = start; offset < end; )
        {
            int count = Math.Min(32768, end - offset);
            var rows = new double[4 * count];
            for (int i = 0; i < count; i++)
            {
                var y = response[offset + i];
                var x = inverse[offset + i];
                rows[4 * i] = y.Real;
                rows[4 * i + 1] = y.Imaginary;
                rows[4 * i + 2] = x.Real;
                rows[4 * i + 3] = x.Imaginary;
            }
            var values = multiply(rows);
            if (values.Length != 2 * count) throw new IOException("Incomplete BX71 spectrum product.");
            for (int i = 0; i < count; i++) inverse[offset + i] = new Complex(values[2 * i], values[2 * i + 1]);
            offset += count;
        }
    }

    /// <summary>
    /// 计算脉冲响应的能量-时间曲线（ETC，Energy Time Curve，单位：相对最大包络的 dB，范围 [-120, 0] dB）。
    /// </summary>
    // 【为什么 ETC 要用 Hilbert 解析信号包络而不是直接画 20·log10(|h[n]|)？】
    // 实数脉冲响应 h[n] 在每次过零点处都会瞬间掉到 -∞ dB，画出来全是密密麻麻向下扎的尖刺，
    // 根本看不清反射能量随时间的衰减轮廓！
    // 构造解析信号 z[n] = h[n] + j·H{h[n]}（频域做法：正频谱 ×2、负频谱置 0、DC 与奈奎斯特保持 ×1），
    // 其模长 |z[n]| = √(h[n]² + ĥ[n]²) 就是平滑无缝的瞬时包络，清晰标出直达声与每一面墙的反射峰值！
    public static double[] ComputeEnergyTimeCurveDb(ReadOnlySpan<double> ir)
    {
        if (ir.Length == 0) return Array.Empty<double>();
        int n = NextPowerOfTwo(Math.Max(64, ir.Length));
        var buf = new Complex[n];
        for (int i = 0; i < ir.Length; i++) buf[i] = new Complex(ir[i], 0.0);
        FftEngine.ForwardInPlace(buf);
        // 解析信号频域定义：Z[0] = H[0]，Z[1..N/2-1] = 2·H[k]，Z[N/2] = H[N/2]，Z[N/2+1..N-1] = 0
        for (int k = 1; k < n / 2; k++) buf[k] *= 2.0;
        for (int k = n / 2 + 1; k < n; k++) buf[k] = Complex.Zero;
        FftEngine.InverseInPlace(buf);

        double maxEnv = 1e-12;
        var env = new double[ir.Length];
        for (int i = 0; i < ir.Length; i++)
        {
            double e = buf[i].Magnitude;
            env[i] = e;
            if (e > maxEnv) maxEnv = e;
        }
        // 以全段最大瞬时包络为 0 dB 基准，下限钳制在 -120 dB（1e-6）
        var db = new double[ir.Length];
        for (int i = 0; i < ir.Length; i++)
            db[i] = 20.0 * Math.Log10(Math.Max(env[i] / maxEnv, 1e-6));
        return db;
    }

    // 简化的虚拟入口默认分析通道 1，得到的增益和延迟来自软件 DUT 的输入、输出样本。
    public static ContinuousSweepResult RunVirtualContinuousSweep(
        ContinuousSweepConfig config,
        VirtualDutConfig dutConfig,
        int sampleRate,
        int extraDelaySamples = 0) =>
        RunVirtualContinuousSweep(config, dutConfig, sampleRate, extraDelaySamples, InputChannelSelection.Channel1);

    public static ContinuousSweepResult RunVirtualContinuousSweep(
        ContinuousSweepConfig config,
        VirtualDutConfig dutConfig,
        int sampleRate,
        int extraDelaySamples,
        InputChannelSelection inputChannel)
    {
        // 用同一路的模拟响应和激励参考成对分析，交换输入通道时参考也必须随之切换。
        var capture = SimulateStereoSweep(config,dutConfig,sampleRate,extraDelaySamples,true,true);
        bool ch2 = inputChannel == InputChannelSelection.Channel2;
        return AnalyzeDeconvolution(ch2 ? capture.Right : capture.Left,capture.Drive.Reference(ch2),
            sampleRate,config,ch2 ? "Virtual Demo (In Ch2)" : "Virtual Demo (In Ch1)");
    }

    public static (double[] Left,double[] Right,StereoSweepDrive Drive) SimulateStereoSweep(
        ContinuousSweepConfig config,VirtualDutConfig dutConfig,int sampleRate,int extraDelaySamples,bool outCh1,bool outCh2,SignalPathConfig? path=null)
    {
        // 双路驱动前可插入确定的样本延时，再经虚拟 DUT 得到响应。这能检验分析结果是否随已知延时平移。
        var drive = StereoSweepDrive.Generate(config,sampleRate,outCh1,outCh2);
        int delay = Math.Max(0,extraDelaySamples);
        var srcL = new double[drive.Left.Length + delay + 2048];
        var srcR = new double[srcL.Length];
        Array.Copy(drive.Left,0,srcL,delay,drive.Left.Length);
        Array.Copy(drive.Right,0,srcR,delay,drive.Right.Length);

        var dstL = new double[srcL.Length];
        var dstR = new double[srcL.Length];
        // 模拟输出 EQ 在 DUT 之前，输入 EQ 在 DUT 之后。因此两段 EQ 都可影响最终观测到的幅相。
        new SignalPathEqualizer().Process(path?.OutputEq,sampleRate,srcL,srcR);
        var dut = new VirtualDutProcessor();
        dut.ProcessBlock(dutConfig, SignalGeneratorDsp.DbfsToLinearPeak(config.LevelDbfs), sampleRate, srcL, srcR, dstL, dstR);
        new SignalPathEqualizer().Process(path?.InputEq,sampleRate,dstL,dstR);

        return (dstL,dstR,drive);
    }

    public static AcousticResponseResult AnalyzeAcousticResponse(
        ReadOnlySpan<double> recordedResponse,
        ReadOnlySpan<double> referenceChirp,
        int sampleRate,
        double inputFullScaleVoltageVrms,
        AcousticResponseConfig config,
        string sourceDescription = "Live Capture")
    {
        // Acoustic SPL 仅取决于输入电压标定和麦克风灵敏度，不叠加输出标定偏移
        // 先从参考与响应恢复脉冲响应，再按声学窗口挑选要保留的到达声；群延迟留到窗口确定后才计算。
        var baseChirpCfg = config.Chirp.Clone();
        baseChirpCfg.InputFullScaleVoltageVrms = 1.0;
        baseChirpCfg.OutputFullScaleVoltageVrms = 1.0;
        var baseResult = AnalyzeDeconvolution(recordedResponse, referenceChirp, sampleRate, baseChirpCfg, sourceDescription, computeGroupDelay: false);

        baseResult=baseResult with { RubAndBuzz=RubAndBuzzAnalyzer.AnalyzeLogChirp(baseResult,baseChirpCfg,config.RubBuzzHighPassFactor) };
        double actualRefLevelDbfs = MeasureActiveReferenceLevelDbfs(referenceChirp);
        return WindowAcousticResponse(baseResult, actualRefLevelDbfs, inputFullScaleVoltageVrms, config);
    }

    /// <summary>
    /// 在已完成反卷积的 <paramref name="baseResult"/> 上施加声学绝对声压级（dB SPL）标定与时域去反射加窗，
    /// 同步输出“加窗无反射 SPL”与“未加窗含房间反射 SPL”两条曲线，便于对比房间声学影响。
    /// </summary>
    public static AcousticResponseResult WindowAcousticResponse(ContinuousSweepResult baseResult, double actualRefLevelDbfs,
        double inputFullScaleVoltageVrms, AcousticResponseConfig config)
    {
        int sampleRate = baseResult.SampleRate;
        string sourceDescription = baseResult.SourceDescription;
        // 【声压级（dB SPL）物理标定链路】
        // 1. 麦克风灵敏度 S_mic（mV/Pa）除以 1000 换算为 V/Pa；
        // 2. ADC 0 dBFS 满量程电压 V_in_FS（Vrms）除以 S_mic 得满幅声压 P_FS（Pa）；
        // 3. 相对人耳听阈参考声压 P_0 = 20 µPa（20e-6 Pa）取 20·log10 得 0 dBFS 对应声压 zeroDbfsSpl；
        // 4. 叠加实际发出的参考激励电平 actualRefLevelDbfs（dBFS），即为数字传递函数增益到 dB SPL 的总偏置。
        double micVoltsPerPa = Math.Max(config.MicSensitivityMvPerPa, 0.01) / 1000.0;
        double fullScalePa = Math.Max(inputFullScaleVoltageVrms, 1e-4) / micVoltsPerPa;
        double zeroDbfsSpl = 20.0 * Math.Log10(fullScalePa / 20e-6);
        // 绝对声压标定严格基于参考激励实测幅度，彻底隔离界面 SweepLevel 滑块改动
        double splOffset = actualRefLevelDbfs + zeroDbfsSpl;

        var ir = baseResult.ImpulseResponse;
        var irTime = baseResult.ImpulseTimeMs;
        int fftSize = NextPowerOfTwo(Math.Max(8192, ir.Length * 2));
        var unwindowedSpec = ComputeIrSpectrum(ir, fftSize);
        var band=BenchFastSweep.WithTableBand(config.Chirp,sampleRate);
        double stopHz = CheckStopFrequency(band.StopFrequencyHz, sampleRate);
        var toneFrequencies=band.ChirpType==ContinuousChirpType.FastSweep ? baseResult.ResponsePoints.Select(p=>p.FrequencyHz).ToArray() : null;
        var unwindowedSpl = ExtractResponsePointsFromSpectrum(
            unwindowedSpec, sampleRate, band.StartFrequencyHz, stopHz,
            band.OutputPoints, actualRefLevelDbfs, splOffset, requestedFrequencies:toneFrequencies);

        // 【时域去反射加窗的物理权衡】
        // 在普通房间测扬声器时，直达声最先到达麦克风（主峰 peakMs），几毫秒后墙面/桌面反射才陆续到达。
        // 在主峰左/右设置 [winStartMs, winEndMs] 的平顶余弦渐变窗（窗外置 0），即可像“时间剪刀”一样剪掉
        // 墙面反射，得到类似消声室的自由场频响。
        // 【初学者注意】窗长 T_win = winEndMs - winStartMs 越短，能分辨的最低频率 f_min ≈ 1 / T_win 就越高
        // （例如 5 ms 的窗无法分辨低于 200 Hz 的细节），且若强反射超过直达声幅度，自动寻峰需改为手动窗起点。
        int peakPosInIr = 0;
        double maxAbsIr = 0.0;
        for (int i = 0; i < ir.Length; i++)
        {
            if (Math.Abs(ir[i]) > maxAbsIr) { maxAbsIr = Math.Abs(ir[i]); peakPosInIr = i; }
        }
        double peakMs = irTime[peakPosInIr];
        double winStartMs = Math.Clamp(config.AutoWindowStart ? peakMs - Math.Max(0.1, config.WindowLeftMs) : config.ManualWindowStartMs, irTime[0], irTime[^3]);
        double winEndMs = Math.Clamp(config.WindowEndMs ?? (peakMs + Math.Max(0.2, config.WindowRightMs)), winStartMs + 1000.0/sampleRate, irTime[^1]);

        var windowedIr = (double[])ir.Clone();
        var weights = new double[ir.Length];
        Array.Fill(weights, 1.0);
        if (config.EnableIrWindow)
        {
            int startIdx = Math.Clamp((int)Math.Floor((winStartMs - irTime[0]) * sampleRate / 1000.0), 0, windowedIr.Length - 1);
            int endIdx = Math.Clamp((int)Math.Ceiling((winEndMs - irTime[0]) * sampleRate / 1000.0), startIdx + 2, windowedIr.Length - 1);
            // 左渐变占主峰左侧窗长的 35%，右渐变占主峰右侧窗长的 25%，主峰及其核心能量保持 1.0 无衰减
            int leftTaper = Math.Max(2, (int)((peakPosInIr - startIdx) * 0.35));
            int rightTaper = Math.Max(4, (int)((endIdx - peakPosInIr) * 0.25));

            // 窗外权重为零，两端 Hann 半余弦平滑过渡，中央平顶保留。用相同的 FFT 比较加窗前后可直观看到反射梳状滤波。
            for (int i = 0; i < windowedIr.Length; i++)
            {
                if (i < startIdx || i > endIdx) weights[i] = 0.0;
                else if (i < startIdx + leftTaper)
                {
                    double t = (double)(i - startIdx) / leftTaper;
                    weights[i] = 0.5 * (1.0 - Math.Cos(Math.PI * t));
                }
                else if (i > endIdx - rightTaper)
                {
                    double t = (double)(endIdx - i) / rightTaper;
                    weights[i] = 0.5 * (1.0 - Math.Cos(Math.PI * t));
                }
            }
        }

        for (int i = 0; i < windowedIr.Length; i++) windowedIr[i] *= weights[i];
        var windowedSpec = ComputeIrSpectrum(windowedIr, fftSize);
        // 仅闭环、连续变频模式在此重算加窗后的群延迟（复用 windowedSpec，与加窗脉冲共享时间原点 irTime[0]）
        if (!config.Chirp.OpenLoop && config.Chirp.ChirpType != ContinuousChirpType.FastSweep)
            baseResult = baseResult with { GroupDelay = ChirpResultMath.GroupDelay(windowedIr, irTime[0],
                sampleRate, band.OutputPoints == 0 ? SpectrumFrequencies(band.StartFrequencyHz,stopHz,(double)sampleRate/fftSize)
                    : baseResult.ResponsePoints.Select(p => p.FrequencyHz).ToArray(), responseSpectrum: windowedSpec) };
        var windowedSpl = ExtractResponsePointsFromSpectrum(
            windowedSpec, sampleRate, band.StartFrequencyHz, stopHz,
            band.OutputPoints, actualRefLevelDbfs, splOffset, requestedFrequencies:toneFrequencies);

        // 若扫频激励带 EQ（非平坦），用逐频激励表修正两条 SPL 曲线；通带平均声压取 200 Hz–4 kHz 的 dB 算术平均。
        var levels = baseResult.ResponsePoints.Where(p => double.IsFinite(p.ExcitationToneDbfs)).OrderBy(p=>p.FrequencyHz).ToArray();
        if (levels.Length > 0)
        {
            var table = new BenchTrace(levels.Select(p=>p.FrequencyHz).ToArray(),levels.Select(p=>p.ExcitationToneDbfs).ToArray());
            foreach (var series in new[]{windowedSpl,unwindowedSpl})
                for (int i=0;i<series.Count;i++)
                {
                    var p=series[i];
                    double correction=FrequencyGainTable.GainAtHz(table,p.FrequencyHz)-actualRefLevelDbfs;
                    series[i]=p with {Ch1GainDb=p.Ch1GainDb+correction,Ch2GainDb=p.Ch2GainDb+correction,
                        Ch1LevelDbfs=p.Ch1LevelDbfs+correction,Ch2LevelDbfs=p.Ch2LevelDbfs+correction};
                }
        }
        var passband = windowedSpl.Where(p => p.FrequencyHz >= 200.0 && p.FrequencyHz <= 4000.0).ToList();
        double avgSpl = passband.Count > 0 ? passband.Average(p => p.Ch1GainDb) : 0.0;

        return new AcousticResponseResult(
            windowedSpl, unwindowedSpl, ir, baseResult.ImpulseTimeMs,
            peakMs, winStartMs, winEndMs, baseResult.EstimatedDelayMs, avgSpl,
            baseResult.WasClipping, sourceDescription, actualRefLevelDbfs, baseResult, weights);
    }

    private static Complex[] ComputeIrSpectrum(double[] ir, int fftSize)
    {
        // 实脉冲响应放入复数缓冲，空余样本补零。变换得到的复响应同时保留幅度和相位信息。
        var buf = new Complex[fftSize];
        int copyLen = Math.Min(ir.Length, fftSize);
        for (int i = 0; i < copyLen; i++) buf[i] = new Complex(ir[i], 0.0);
        FftEngine.ForwardInPlace(buf);
        return buf;
    }

    // LinearResponseResults publishes physical FFT bins enclosing both requested edges.
    private static double[] StateLinearFrequencies(double start, double stop, int sampleRate, int length)
    {
        double period = 1d / sampleRate;
        int first = Math.Max(1, (int)Math.Floor(start * period * length));
        int last = Math.Min(length / 2 - 1, (int)Math.Ceiling(stop * period * length));
        var frequencies = new double[Math.Max(0, last - first + 1)];
        double spacing = (double)sampleRate / length;
        for (int i = 0; i < frequencies.Length; i++) frequencies[i] = (first + i) * spacing;
        return frequencies;
    }

    // Preserve every bin inside the sweep. Only the two requested band edges may fall between bins.
    private static double[] SpectrumFrequencies(double start, double stop, double binHz)
    {
        // 保留区间内部各个 FFT 格点，另外加入恰好等于用户设置的起止频率，边缘点可能需要插值。
        int first=(int)Math.Floor(start/binHz)+1;
        int last=(int)Math.Ceiling(stop/binHz)-1;
        var result=new double[Math.Max(0,last-first+1)+2];
        result[0]=start;
        for (int i=first;i<=last;i++) result[1+i-first]=i*binHz;
        result[^1]=stop;
        return result;
    }

    private static double SpectrumGain(double hz, double binHz, int fftSize, Func<int,double> magnitudeAt, double offset)
    {
        // 将目标频率除以 binHz 得到非整数格点，在相邻线性幅值上插值后转成 dB。改变插值与取对数的先后会改变点间结果。
        double position = Math.Clamp(hz / binHz, 1, fftSize / 2 - 1);
        int low = (int)position;
        double a = magnitudeAt(low);
        if (position != low)
            a += (position-low)*(magnitudeAt(Math.Min(low+1,fftSize/2-1))-a);
        return 20*Math.Log10(a)+offset;
    }

    private static List<FrequencyResponsePoint> ExtractResponsePointsFromSpectrum(
        Complex[] hSpec, int sampleRate, double startHz, double stopHz, int pointCount, double excitationLevelDbfs,
        double gainOffsetDb, ContinuousPhaseMode? phaseMode = null, int delaySamples = 0,
        Func<int, double>? measuredMagnitude = null, double[]? requestedFrequencies = null, bool alreadyPeakAligned = false)
    {
        // 先建立输出频率网格，再让幅度、相位和相对参考共用它，确保同一行各列对应同一物理频率。
        int fftSize = hSpec.Length;
        double binHz = (double)sampleRate / fftSize;
        double[] freqs = requestedFrequencies ?? (pointCount == 0 ? SpectrumFrequencies(startHz,stopHz,binHz) : FrequencyResponseSweeper.GenerateLogFrequencies(
            Math.Max(10.0, startHz), stopHz, Math.Clamp(pointCount, 20, 4096)));
        if (requestedFrequencies == null) freqs[^1] = stopHz;
        var phases = phaseMode is { } mode
            ? ExtractChirpPhases(hSpec, freqs, binHz, delaySamples, mode, alreadyPeakAligned)
            : null;

        var raw = new List<FrequencyResponsePoint>(freqs.Length);
        int halfLen = fftSize / 2;
        var magnitudeAt = measuredMagnitude ?? (k => hSpec[k].Magnitude);
        // 在给定频率上评估线性幅度并换算成 dB，叠加 I/O 量程标定；相对量的参考限制在实际扫频范围内。
        double Gain(double hz) => SpectrumGain(hz,binHz,fftSize,magnitudeAt,gainOffsetDb);
        double refGainDb = Gain(Math.Clamp(1000.0, startHz, stopHz));

        for (int i = 0; i < freqs.Length; i++)
        {
            double f = freqs[i];
            int bin = Math.Clamp((int)Math.Round(f / binHz), 1, halfLen - 1);
            Complex h = hSpec[bin];
            double gainDb = Gain(f);
            double phaseDeg = phases?[i] ??
                FrequencyResponseSweeper.NormalizeAngleDeg(h.Phase * (180.0 / Math.PI));

            raw.Add(new FrequencyResponsePoint(
                f, gainDb + excitationLevelDbfs, gainDb + excitationLevelDbfs,
                gainDb, gainDb, gainDb - refGainDb, gainDb - refGainDb,
                phaseDeg, phaseDeg, phaseDeg, XValue: f, IsValid: double.IsFinite(gainDb)));
        }

        return raw;
    }

    // 【为什么相位展开必须“先扣除整采样传播延时 -> 沿密集 FFT 频格展开 -> 再还原传播延时”？】
    // 假设声卡环回延迟 10 ms（480 采样点），频率每升高 100 Hz 相位就旋转整整一圈（-360°）！
    // 如果直接在稀疏对数频率网格（比如 10 kHz 附近两点相隔 150 Hz）上做相位展开，相邻两点已经旋转了
    // 540°，展开算法会把 -540° 误判成 -180° 从而丢掉整圈！
    // 正确做法：
    // 1. 先按主峰延迟 delaySamples 把线性相位斜率临时拉平（此时残余相位变化极缓慢，相邻格远小于 180°）；
    // 2. 在密集 FFT 栅格上逐格递增 cursor 连续累加相位增量（unwrap），并在两相邻格间按圆周短弧插值；
    // 3. 除 IrPeakAligned 模式外，最后把精确的连续传播相位滞后 -position · delayDegreesPerBin 还原回去！
    private static double[] ExtractChirpPhases(
        Complex[] spectrum, double[] frequencies, double binHz, int delaySamples, ContinuousPhaseMode mode, bool alreadyPeakAligned = false)
    {
        // 每推进 1 个 FFT 频格，整采样延迟 delaySamples 贡献的相位旋转量 = 360° · delaySamples / N（deg/bin）
        double delayDegreesPerBin = 360.0 * delaySamples / spectrum.Length;
        int lastBin = spectrum.Length / 2 - 1;
        // 定位目标频率下方的频格，预留上方一格供格内插值。
        int BinBelow(double frequency) => Math.Clamp((int)Math.Floor(frequency / binHz), 1, lastBin - 1);
        // 若频谱尚未围绕主峰对齐，先加上与整采样时延相反的线性相位；已对齐的频谱直接取相角。
        double PhaseWithPeakAligned(int bin) => FrequencyResponseSweeper.NormalizeAngleDeg(
            spectrum[bin].Phase * (180.0 / Math.PI) + (alreadyPeakAligned ? 0.0 : bin * delayDegreesPerBin));

        var result = new double[frequencies.Length];
        bool unwrap = mode is ContinuousPhaseMode.Unwrapped or ContinuousPhaseMode.RelativeToCh1 or ContinuousPhaseMode.Excess;
        bool ascending = frequencies[0] <= frequencies[^1];
        int cursor = BinBelow(ascending ? frequencies[0] : frequencies[^1]);
        double previousPhase = PhaseWithPeakAligned(cursor);
        double unwrappedPhase = previousPhase;

        for (int orderedIndex = 0; orderedIndex < frequencies.Length; orderedIndex++)
        {
            int i = ascending ? orderedIndex : frequencies.Length - 1 - orderedIndex;
            double position = frequencies[i] / binHz;
            int bin = BinBelow(frequencies[i]);
            double below = PhaseWithPeakAligned(bin);
            double above = PhaseWithPeakAligned(bin + 1);

            // 沿密集 FFT 频格逐格累加展开，确保即使输出网格很稀疏也不会漏掉跨圈变化
            if (unwrap)
            {
                while (cursor < bin)
                {
                    double nextPhase = PhaseWithPeakAligned(++cursor);
                    unwrappedPhase += FrequencyResponseSweeper.NormalizeAngleDeg(nextPhase - previousPhase);
                    previousPhase = nextPhase;
                }
            }
            // 相邻格点的相位增量先折回 (-180°, +180°] 最短弧，再做格内线性插值（如 +179° 与 -179° 短弧为 +2°）。
            double delta = FrequencyResponseSweeper.NormalizeAngleDeg(above - below);
            double phase = (unwrap ? unwrappedPhase : below) + Math.Clamp(position - bin, 0.0, 1.0) * delta;
            if (mode != ContinuousPhaseMode.IrPeakAligned)
                phase -= position * delayDegreesPerBin;
            result[i] = unwrap ? phase : FrequencyResponseSweeper.NormalizeAngleDeg(phase);
        }

        return result;
    }

    // 上取整到 2 的幂，使补零后的缓冲既容纳所需样本数，又能交给基二 FFT。
    private static int NextPowerOfTwo(int v) { int p = 1; while (p < v) p <<= 1; return p; }

    /// <summary>
    /// 对齐 APx500 信号路径输入滤波（High-Pass 含 AC &lt;10 Hz 交流耦合、Low-Pass、Weighting）：
    /// 沿连续采集波形就地运行，使连续扫描与实时仪表共享完全一致的输入滤波链路。
    /// </summary>
    // 【滤波顺序的重要性】高通/AC 耦合 -> 低通/AES17 -> 计权（A/C/CCIR 等），与实时 Bench 输入信号链严格一致。
    // 注意：每次调用都会新建零初始状态的流式 IIR 级联滤波器，用于整段采集波形的一次性离线/准实时前处理。
    public static void ApplySignalPathFilters(double[] samples, int sampleRate, AnalyzerFilterConfig filter, bool channel2)
    {
        if (samples.Length == 0 || sampleRate <= 0) return;
        bool hpOn = channel2 ? filter.Ch2HighPassEnabled : filter.Ch1HighPassEnabled;
        bool lpOn = channel2 ? filter.Ch2LowPassEnabled : filter.Ch1LowPassEnabled;
        bool wtOn = channel2 ? filter.Ch2WeightingEnabled : filter.Ch1WeightingEnabled;

        if (hpOn && filter.HighPassHz > 0.0)
        {
            if (Math.Abs(filter.HighPassHz - 10.0) < 0.05 && filter.HighPassType == HighPassFilterType.Butterworth4)
            {
                // 对齐 APx500 Bench Mode AC (<10 Hz)：直接沿连续采集流运行 ApxAcCouplingFilter；
                // 不对前段信号盲估 DC（避免在短前导输入中把 20 Hz 正弦首半周误当直流预充）。
                new ApxAcCouplingFilter(sampleRate).Process(samples, samples);
            }
            else
            {
                var hp = filter.HighPassType == HighPassFilterType.Elliptic5
                    ? ApxEllipticLowPass.CreateEllipticHighPassStereo(filter.HighPassHz, sampleRate).Left
                    : StreamingIirCascade.CreateButterworthHighPass(4, filter.HighPassHz, sampleRate);
                hp.ProcessInPlace(samples);
            }
        }
        if (lpOn && filter.LowPassHz > 0.0)
        {
            var lp = filter.LowPassType is LowPassFilterType.Aes17 or LowPassFilterType.Elliptic8
                ? ApxEllipticLowPass.CreateStereo(ApxEllipticLowPass.RelativeCutoff(filter.LowPassHz, sampleRate), sampleRate).Left
                : StreamingIirCascade.CreateButterworthLowPass(8, filter.LowPassHz, sampleRate);
            lp.ProcessInPlace(samples);
        }
        if (wtOn && filter.Weighting != AnalyzerWeighting.Flat)
        {
            var wt = ApxAnsiWeighting.Create(filter.Weighting, sampleRate);
            wt.ProcessInPlace(samples);
        }
    }
}

// ============================================================================
// 《模块导读》Dsp/PilotSweep.cs —— 开环扫频的导频（Pilot Tone）生成、精确定位与时钟漂移校正
// ============================================================================
// 【在内核中的定位】
// - 上游：开环扫频工作流（Bx71SweepWorkflow.OpenLoop / OpenLoopPilotPanel）与激励导出流程（Bx71SweepWorkflow.Prepare）。
// - 下游：将裁剪并校正时间尺度后的扫频录音送入 ContinuousSweepAnalyzer / BenchFastSweep 进行频响、失真与相位反卷积分析。
// - 解决的核心问题：在“播放端”和“录音端”完全独立（无共享主时钟、无硬件触发线，如测试蓝牙音箱、手机、离线播放器）
//   的开环场景下，同时解决“扫频从第几个样本开始”以及“两端晶振采样率不一致（时钟漂移）”两大难题。
//
// 【直观类比 -> 数学模型】
// - 导频音就像电影开拍前的“场记板（打板声）”加上一块随身携带的“标准音叉”：
//   1. 起点定位：录音开头往往夹杂长度未知的静音与环境噪声，导频结束后的固定静音间隔（SilenceMs）精准标定了 Chirp 起点。
//   2. 时钟漂移估计：若播放端实际采样率为 Fs_play、录音端实际采样率为 Fs_rec，标称频率为 f_nom 的纯正弦导频
//      在录音端测得的表观频率为 f_meas = f_nom * (Fs_play / Fs_rec)，由此直接得到时钟比 clockRatio = f_meas / f_nom。
//      随后按该比例截取长度 nominalLength / clockRatio 的录音段，并重采样把时间轴重新拉齐到标准采样率 Fs。
//
// 【初学者推荐阅读顺序】
// 1. 先看 Generate()：理解“导频（含 5 ms 渐隐）+ 静音间隔 + Chirp + 尾段余量”的时域拼接结构；
// 2. 再看 Locate() 与 MeasureFreqArcsin()：掌握“3 阶带通抑噪 -> 跳暂态 -> 施密特触发 -> arcsin 亚样本过零测频”；
// 3. 最后看 ChirpStart() 与 Segment()：弄清时钟比 clockRatio 如何同时决定切片长度与重采样倍率。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// 导频定位结果：
// - End：检测到的导频末端样本序号（位于 5 ms 渐隐段内，单位 samples，相对于输入 signal[0]）；
// - Frequency：实测导频频率 f_meas（单位 Hz），用于和标称频率比较计算时钟漂移；
// - Level：带通滤波后导频段的线性峰值幅值（单位 linear peak，满幅 = 1.0）。
public sealed record PilotLocation(int End, double Frequency, double Level);

public static class PilotSweep
{
    // 生成“导频 + 静音间隙 + Chirp 扫频 + 尾段静音余量”的开环激励波形。
    // 参数与物理量：
    // - chirp：已生成的扫频主体波形（linear peak）；
    // - rate：采样率 Fs（Hz）；
    // - options：导频频率、电平（dBFS）、时长（ms）、静音间隔（ms）等参数。
    // 返回值：完整激励 PCM 数组（linear peak，满幅 ±1.0）。
    public static double[] Generate(double[] chirp, int rate, PilotSweepOptions options)
    {
        Validate(options, rate);
        // 导频样本数与导频后静音间隔样本数：N = round(Fs * T_ms / 1000)
        int tone = (int)Math.Round(rate * options.DurationMs / 1000.0, MidpointRounding.AwayFromZero);
        int gap = (int)Math.Round(rate * options.SilenceMs / 1000.0, MidpointRounding.AwayFromZero);
        // 尾段余量：预留总长的 6.5%（吸收高达 ±3% 以上的录放时钟偏慢）+ 50 ms 基础余量 + 额外静音，
        // 防止录音端时钟偏慢或房间混响拖尾导致 Chirp 末尾被提前截断。
        int tail = (int)Math.Ceiling((tone + gap + chirp.Length) * 0.065 + rate * (0.05 + options.AdditionalSilenceMs / 1000.0));
        var result = new double[tone + gap + chirp.Length + tail];

        // APx PilotTone.Create (Om.decompiled.cs:18259-18276):
        // 5 ms 尾部平滑使用 CosineSquaredWindow (0.5 + 0.5*cos(pi*k/N))^2（k=1..N, N = round(fs*0.005) - 1）。
        // 为什么要加 5 ms 渐隐？如果正弦波在非零处硬截断，会产生宽带“咔嗒”阶跃冲击，激发扬声器/滤波器振铃，
        // 干扰紧随其后的静音间隔与导频末端定位。
        // 物理量换算：数字满幅正弦峰值 = 1.0 对应 0 dBFS，故 peak = 10^(LevelDbfs / 20)。
        double peak = Math.Pow(10.0, options.LevelDbfs / 20.0);
        int taper = Math.Max(1, (int)Math.Round(rate * 0.005, MidpointRounding.AwayFromZero) - 1);
        int taperStart = tone - taper;
        // 数字角频率 ω = 2π·f / Fs（单位 rad/sample）
        double omega = Math.Tau * options.Frequency / rate;
        for (int i = 0; i < tone; i++)
        {
            double sample = peak * Math.Sin(i * omega);
            if (i >= taperStart)
            {
                double c = 0.5 + 0.5 * Math.Cos(Math.PI * (i - taperStart + 1) / taper);
                sample *= c * c;
            }
            result[i] = sample;
        }
        // 将 Chirp 主体紧接在导频和静音间隙之后拷贝进去（gap 与 tail 区域保持 0.0）
        chirp.CopyTo(result, tone + gap);
        return result;
    }

    private static void Validate(PilotSweepOptions p, int rate)
    {
        // 门限、导频长度及频带必须容许检测到足够多的完整周期（至少 100 个周期，即 DurationMs >= 100 * 1000 / f），
        // 否则去除开头 15 周期暂态与尾部渐隐后剩余周期太少，既难抑制噪声，也无法精确测出频率漂移。
        if (!(p.Frequency >= 200 && p.Frequency <= 0.4 * rate && p.DurationMs >= 100000 / p.Frequency &&
            p.DurationMs <= 5000 && p.SilenceMs >= 10 && p.SilenceMs <= 5000 && p.AdditionalSilenceMs >= 0 &&
            p.AdditionalSilenceMs <= 5000 && p.Iterations is >= 1 and <= 1000 && p.LevelDbfs is >= -120 and <= 0 &&
            p.ThresholdDbfs is >= -140 and <= 0 && p.TimeoutSeconds is > 0 and <= 600))
            throw new ArgumentException("Check pilot frequency, level, duration (at least 100 cycles), silence, iterations and timeout.");
    }

    /// <summary>
    /// 对齐 APx500 导频检测链路（<c>State.decompiled.cs:37611-37639</c> + <c>ChirpParams.MeasureFreq</c>,
    /// <c>Om.decompiled.cs:28711-28808</c>）：先经 3 阶 Butterworth 带通（f1/f0 = 2/3）抑噪，
    /// 定位导频起始并跳过 15 周期滤波暂态后，采用峰值自适应双门限施密特触发与 arcsin 过零插值测量频率与末端样本序号。
    /// </summary>
    // 参数说明：
    // - signal：待搜索的录音波形（linear peak）；
    // - from：搜索起始样本序号（用于多轮连续迭代扫描时跳过前一次已处理段落）；
    // - rate：录音端标称采样率 Fs（Hz）；
    // 返回值：成功时返回 PilotLocation（含末端序号、实测频率与峰值）；未检出或频偏超 ±3% 返回 null。
    public static PilotLocation? Locate(double[] signal, int from, int rate, PilotSweepOptions options)
    {
        Validate(options, rate);
        int startIdx = Math.Max(0, from);
        if (startIdx >= signal.Length) return null;

        // 触发门限从 dBFS 转为线性峰值；允许实测导频相对标称频率在 ±3% 范围内漂移（[0.97·f, 1.03·f]）
        double threshold = Math.Pow(10.0, options.ThresholdDbfs / 20.0);
        double fMin = options.Frequency * 0.97;
        double fMax = options.Frequency * 1.03;
        // 带通中心频率取几何平均 √(fMin·fMax)，使上下限在对数频率轴上对称
        double centerFreq = Math.Sqrt(fMin * fMax);
        int toneNominal = (int)Math.Round(rate * options.DurationMs / 1000.0, MidpointRounding.AwayFromZero);
        int endIdx = (int)Math.Min(signal.Length, startIdx + (long)Math.Ceiling((options.TimeoutSeconds + options.DurationMs / 1000.0) * rate));
        int spanLen = endIdx - startIdx;
        if (spanLen < 64) return null;

        // 1. 去直流并施加 3 阶 Butterworth 带通（f1/f0 = 2/3，与 APx FilterDesigns.CreateButterBandpassFilter(1, 3, f0, 2/3, fs) 一致）
        // 【初学者易踩坑】若直接对原始录音做过零检测，极易被 50/60 Hz 工频哼声或直流偏置拉偏过零点，
        // 导致测频大幅抖动；先去直流再窄带滤出导频频段，能把信噪比提升数十 dB。
        var filtered = new double[spanLen];
        double mean = 0.0;
        for (int i = 0; i < spanLen; i++) mean += signal[startIdx + i];
        mean /= spanLen;
        for (int i = 0; i < spanLen; i++) filtered[i] = signal[startIdx + i] - mean;

        var bp3 = CreateThirdOrderButterworthBandpass(centerFreq, 2.0 / 3.0, rate);
        bp3.ProcessInPlace(filtered);

        // 2. 在带通输出中搜索首次超过触发门限的导频突发起点（兼容前置静音与多轮迭代录音）
        int burstStart = -1;
        for (int i = 0; i < spanLen; i++)
        {
            if (Math.Abs(filtered[i]) >= threshold)
            {
                burstStart = i;
                break;
            }
        }
        if (burstStart < 0) return null;

        // 3. 跳过前 15 个周期以避开带通滤波器的启动暂态（State.decompiled.cs:37611）
        // IIR 带通滤波器在正弦突发到来初期存在幅度和相位建立过程，跳过 15 周期后进入稳态再测频。
        int skipSamples = (int)Math.Ceiling(15.0 * rate / fMin);
        int measStart = burstStart + skipSamples;
        if (measStart >= spanLen) return null;

        // 限制本次测频窗口至当前导频时长（留出 +10% 容差应对时钟偏移，外加 2 周期超时裕量）
        int maxBurstWindow = Math.Min(spanLen - measStart, (int)Math.Ceiling(toneNominal * 1.10) - skipSamples + (int)Math.Ceiling(2.0 * rate / fMin));
        if (maxBurstWindow < 16) return null;

        // 4. 运行 APx ChirpParams.MeasureFreq（arcsin 过零插值 + 尾部丢弃 3 周期避开 5 ms 渐隐）
        double measuredHz = MeasureFreqArcsin(filtered.AsSpan(measStart, maxBurstWindow), fMin, fMax, rate, threshold, out int relLastSample, out double peakLevel, out int countedCycles);
        int minCycles = Math.Max(30, (int)(0.55 * options.DurationMs / 1000.0 * options.Frequency));
        if (!double.IsFinite(measuredHz) || countedCycles < minCycles || peakLevel < threshold ||
            Math.Abs(measuredHz / options.Frequency - 1.0) > 0.0301)
        {
            return null;
        }

        int absEnd = startIdx + measStart + relLastSample;
        return new PilotLocation(absEnd, measuredHz, peakLevel);
    }

    /// <summary>对齐 <c>ChirpParams.MeasureFreq</c>（Om.decompiled.cs:28711-28808）。</summary>
    // 基于“自适应施密特迟滞触发 + arcsin 亚样本过零插值”的高精度正弦测频器。
    // 为什么不用 FFT 测导频频率？因为导频时间有限且频率未必落在 FFT 频格上，而过零测频利用整段数十上百个完整周期的
    // 首尾亚样本过零时刻差 Δt_total，频率误差与周期数成反比（1 / cycleCount），单次即可达到 ppm 级精度！
    // 状态机与局部变量生命周期（均为单次调用局部状态，不跨帧保留）：
    // - state：施密特触发器状态，0 = 等待跌破负迟滞门限 -dynThresh，1 = 等待升破正迟滞门限 +dynThresh；
    //   只有先下穿负门限再上穿正门限，才确认一次真正的上升沿过零，彻底杜绝噪声抖动造成的虚假多触发。
    // - lastFourCrossings / lastFourSampleNums：长度 4 的滑动移位缓冲，保存最近 4 次上升沿过零位置。
    //   导频结束超时退出循环后，计算频率时取 lastFourCrossings[3]（即倒数第 4 个过零点），相当于主动丢弃
    //   最后 3 个可能已进入 5 ms 渐隐段（幅值变小导致 arcsin 畸变）的周期；而 lastSampleNum 取最新过零点以定位导频末端。
    internal static double MeasureFreqArcsin(
        ReadOnlySpan<double> x, double fMin, double fMax, double fs, double triggerLevel,
        out int lastSampleNum, out double maxPeak, out int cycleCount)
    {
        // 超时阈值：若连续 2 个最慢允许周期内不再触发上升沿，说明导频已结束（进入静音段）
        int timeoutSamples = (int)Math.Ceiling(2.0 * fs / fMin);
        int countdown = timeoutSamples;
        // 迟滞系数随最高允许频率 fMax/Fs 收缩：当频率接近 Nyquist 时每个周期采样点少，
        // 采样点可能落不到正弦波波峰，cos(π·fMax/Fs) = sin(π/2·(1 - 2fMax/Fs)) 保证了相邻采样点仍能稳定越过门限。
        double hystFactor = 0.65 * Math.Sin(Math.PI / 2.0 * (1.0 - 2.0 * fMax / fs));
        int state = 0; // 0 = waiting for negative threshold, 1 = waiting for positive threshold
        double dynThresh = triggerLevel * hystFactor;
        double prevSample = 1.0;
        double zcPrev = 0.0;
        double zcCurr = 0.0;
        int zcIdx = 0;
        maxPeak = 0.0;
        double firstCrossing = 0.0;
        int totalCrossings = 0;
        var lastFourCrossings = new double[4];
        var lastFourSampleNums = new int[4];

        for (int i = 0; i < x.Length; i++)
        {
            double s = x[i];
            double absS = Math.Abs(s);
            // 动态追踪实际峰值并抬高迟滞门限，防止强导频在过零附近因小幅噪声反复触发
            if (absS > maxPeak) maxPeak = absS;
            if (maxPeak > triggerLevel) dynThresh = maxPeak * hystFactor;

            if (firstCrossing != 0.0)
            {
                countdown--;
                if (countdown <= 0) break;
            }

            // 记录最近一次样本从负到非负的跨越点对 (zcPrev, zcCurr) 及其下标 zcIdx
            if (s >= 0.0 && prevSample < 0.0)
            {
                zcPrev = prevSample;
                zcCurr = s;
                zcIdx = i;
            }
            prevSample = s;

            if (state == 0)
            {
                if (s < -dynThresh) state = 1;
            }
            else if (s > dynThresh)
            {
                // 确认完成一次完整上升沿，回溯刚刚记录的过零点对，用 arcsin 求精确亚样本过零坐标
                state = 0;
                double crossing = (zcIdx - 1) + ArcsinZeroCrossingOffset(zcPrev, zcCurr, maxPeak);
                if (firstCrossing == 0.0)
                {
                    firstCrossing = crossing;
                }
                else
                {
                    for (int k = 3; k >= 1; k--)
                    {
                        lastFourCrossings[k] = lastFourCrossings[k - 1];
                        lastFourSampleNums[k] = lastFourSampleNums[k - 1];
                    }
                    lastFourCrossings[0] = crossing;
                    lastFourSampleNums[0] = zcIdx - 1;
                    totalCrossings++;
                }
                countdown = timeoutSamples;
            }
        }

        // 有效完整周期数 = 总计后续过零数 - 尾部弃用的 3 个周期（即 totalCrossings - 4 + 1）
        cycleCount = totalCrossings - 4 + 1;
        if (cycleCount <= 0)
        {
            lastSampleNum = 0;
            return double.NaN;
        }
        lastSampleNum = lastFourSampleNums[0];
        // 平均频率 f = Fs * (周期数) / (末次有效过零时刻 - 首次过零时刻)（单位 Hz）
        double hz = fs * cycleCount / (lastFourCrossings[3] - firstCrossing);
        return double.IsFinite(hz) ? hz : double.NaN;
    }

    // 亚样本过零偏移计算（返回值 ∈ [0, 1]，表示从 yPrev 到 yCurr 之间经过多少个采样间隔到达零点）。
    // 数学推导：对于正弦波 y(t) = A·sin(φ(t))，相位 φ = arcsin(y / A) 随时间严格线性变化，
    // 因此设 a0 = arcsin(yPrev / peak) <= 0，a1 = arcsin(yCurr / peak) >= 0，
    // 相位过零点在线性插值下的偏移量为 δ = (0 - a0) / (a1 - a0) = a0 / (a0 - a1)。
    // 相比直接对 y 做线性插值，arcsin 消除了正弦波形弯曲带来的系统偏差，在高频导频（每周期点数较少）时优势尤为明显。
    private static double ArcsinZeroCrossingOffset(double yPrev, double yCurr, double peak)
    {
        if (peak <= 0.0) return -yPrev / (yCurr - yPrev);
        double a0 = Math.Asin(Math.Clamp(yPrev / peak, -1.0, 1.0));
        double a1 = Math.Asin(Math.Clamp(yCurr / peak, -1.0, 1.0));
        double denom = a0 - a1;
        return denom != 0.0 ? a0 / denom : 0.0;
    }

    // 设计 3 阶 Butterworth 带通 IIR 级联滤波器（6 阶系统 = 3 个二阶节 Biquad 串联）。
    // 推导步骤：
    // 1. 双线性变换频率预畸变（Pre-warping）：w0 = tan(π·f0 / Fs)，w1 = tan(π·f1 / Fs)，
    //    其中 f1 = f0 * f1ToF0Ratio（下截止频率），按几何对称性可得等效带宽 bw = w0² / w1 - w1；
    // 2. 将 3 阶归一化低通 Butterworth 极点（实极点 p0 = -1，共轭极点 p1,2 = -1/2 ± j√3/2）
    //    经低通→带通变换 s_LP = (s² + w0²) / (bw·s) 映射为 3 个二阶带通节；
    // 3. 用双线性变换 s = (1 - z⁻¹) / (1 + z⁻¹) 离散化为数字二阶节系数 (B0, B1, B2, A1, A2)；
    // 4. 在中心频率 f0 处计算实际功率增益并归一化，使中心频点精确为 0 dB（幅值增益 = 1.0）。
    private static StreamingIirCascade CreateThirdOrderButterworthBandpass(double centerHz, double f1ToF0Ratio, int sampleRate)
    {
        double f0 = Math.Clamp(centerHz, 5.0, sampleRate * 0.5 * 0.99);
        double w0 = Math.Tan(Math.PI * f0 / sampleRate);
        double w1 = Math.Tan(Math.PI * (f0 * f1ToF0Ratio) / sampleRate);
        double bw = (w0 * w0 / w1) - w1;
        if (bw <= 1e-12) return StreamingIirCascade.Bypass();

        // 将模拟域二阶带通节 H(s) = (bwNum·s) / (s² + c1·s + c0) 经双线性变换映射为数字 Biquad
        static StreamingIirCascade.BiquadCoeffs FromNormalizedBpS(double bwNum, double c1, double c0)
        {
            double d = 1.0 + c1 + c0;
            return new StreamingIirCascade.BiquadCoeffs(
                B0: bwNum / d,
                B1: 0.0,
                B2: -bwNum / d,
                A1: 2.0 * (c0 - 1.0) / d,
                A2: (1.0 - c1 + c0) / d);
        }

        var s0 = FromNormalizedBpS(bw, bw, w0 * w0);
        Complex bp = new(-0.5 * bw, 0.5 * Math.Sqrt(3.0) * bw);
        Complex disc = Complex.Sqrt(bp * bp - 4.0 * w0 * w0);
        Complex rootA = 0.5 * (bp + disc);
        Complex rootB = 0.5 * (bp - disc);
        var s1 = FromNormalizedBpS(bw, -2.0 * rootA.Real, rootA.Real * rootA.Real + rootA.Imaginary * rootA.Imaginary);
        var s2 = FromNormalizedBpS(bw, -2.0 * rootB.Real, rootB.Real * rootB.Real + rootB.Imaginary * rootB.Imaginary);

        var cascade = new StreamingIirCascade([s0, s1, s2], 1.0);
        double pwrAtF0 = cascade.EvaluatePowerGain(f0, sampleRate);
        double gain = pwrAtF0 > 1e-30 ? 1.0 / Math.Sqrt(pwrAtF0) : 1.0;
        return new StreamingIirCascade([s0, s1, s2], gain);
    }

    // 根据检测到的导频位置推算 Chirp 扫频起点样本序号。
    // MeasureFreq 返回的 pilot.End 位于 5 ms 渐隐段内（约距导频名义末端 4 ms）。
    // 静音段扣减 3 ms（与末端 4 ms 合计给出 7 ms 前导余量，对应 OpenLoopPilotPanel 的 +7 ms 切片长度）。
    // 注意乘以 (options.Frequency / pilot.Frequency) = 1 / clockRatio：因为静音间隙同样受到录放时钟漂移的缩放！
    public static int ChirpStart(PilotLocation pilot, int rate, PilotSweepOptions options) =>
        pilot.End + (int)Math.Round(rate * (options.SilenceMs / 1000.0 - 0.003) * options.Frequency / pilot.Frequency);

    // 从录音中按时钟比截取 Chirp 扫频段，并在开启频率校正时重采样回标准时间轴。
    // 【初学者易踩坑】时钟比 clockRatio = f_meas / f_nom = Fs_play / Fs_rec 的方向不要搞反：
    // 若播放端时钟比录音端快 1%（clockRatio = 1.01），播放完同样数量的激励样本耗时更短，
    // 所以录音端录到的导频频率偏高 1%，同时整个 Chirp 在录音数组里占用的点数更少（nominalLength / clockRatio）。
    // 启用 correct 时，把有效采样率为 (rate / clockRatio) 的录音重采样到 rate，使其与参考波形样本数与瞬时频率严格对齐。
    public static double[] Segment(double[] signal, int start, int nominalLength, int tail, int rate, double clockRatio, bool correct)
    {
        int needed = (int)Math.Ceiling(nominalLength / clockRatio);
        // 按录放时钟比估计需要截取的点数；启用校正时重采样，使两段记录的时间尺度一致。
        if (start < 0 || needed > signal.Length - start) throw new InvalidDataException("The pilot was detected but the sweep recording is incomplete.");
        int length = Math.Min(signal.Length - start, needed + (int)Math.Ceiling(tail / clockRatio));
        var segment = signal.AsSpan(start, length);
        return correct ? ApxSampleRateConverter.Resample(segment, rate / clockRatio, rate) : segment.ToArray();
    }
}

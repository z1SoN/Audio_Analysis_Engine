// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// ============================================================================
// 《模块导读：SequenceSignalAnalyzer —— Sequence 信号分析仪（Scope/FFT/PSD/ASD 四合一）》
// ============================================================================
// 1. 模块定位：
//    本文件对应 APx500 Sequence 模式下的 Signal Analyzer 测量页。同一份时域采集块通过
//    Push(...) 喂入后，同步产出时域示波器波形（Scope）、单边幅值谱（FFT Spectrum）、
//    功率谱密度（PSD）以及幅度谱密度（ASD）四套结果，并维护跨帧平均状态。
//    - 上游调用方：Sequence 信号分析仪测量流程与测试驱动。
//    - 下游依赖：SequenceFftWindow（能量归一化窗）、SequenceTransform（重心与非周期噪声）、
//      SequenceBinEstimator（可选 MKL 向量开方与工作表选择）、ApxMoveToBinCenter（无窗移频居中重采样）。
//
// 2. 直观类比与核心量纲辨析（初学者必读！）：
//    可以把 FFT 频谱想象成一排紧密排列、每个带宽为 Δf = Fs / N 的“窄带功率表”。
//    经过能量归一化窗处理后，第 k 格的 power[k] 表示落入该频格的总均方功率（单位：FS² 或 V²）。
//    同一份 power[k] 按“测单音”还是“测宽带噪声”分出三种量纲截然不同的谱：
//    (1) 幅值谱 Spectrum[k] = √power[k] · PeakCorrection（单位：FS 或 V）：
//        面向离散正弦音。乘 PeakCorrection 补偿窗主瓣的能量分散，使正弦峰值读数与 FFT 长度 N 无关；
//        但宽带白噪声的谱线会随着 N 加倍（Δf 减半）而整体下降 3 dB（工艺增益 FFT Processing Gain）。
//    (2) 功率谱密度 PSD[k] = power[k] / Δf = power[k] · (N / Fs)（单位：FS²/Hz 或 V²/Hz）：
//        面向宽带噪声。把每格功率除以频格宽度 Δf，折算成“每 1 Hz 带宽内的噪声功率”。
//        无论你把 FFT 长度选 4096 还是 65536，白噪声的 PSD 水平线高度恒定不变！
//    (3) 幅度谱密度 ASD[k] = √PSD[k]（单位：FS/√Hz 或 V/√Hz，如运放手册常见的 nV/√Hz）：
//        PSD 取平方根，方便直接与电平（线性或 dB）对比，乘以 √(目标带宽 Hz) 即可算出该带宽内的总噪声 RMS。
//
// 3. 状态字段与生命周期：
//    每个实例绑定单一声道与固定配置（N、Fs、窗型、平均模式），跨帧保留以下状态：
//    - waveform / waveCount / waveInvalid：时域平均历史（仅 Synchronous 模式跨越 averages 帧）；
//    - power / powerCount / powerInvalid：频域功率平均历史（Power / MaxHold / MinHold 模式）；
//    - LastMoveToBinCenterRatio：记录最近一次 MoveToBinCenter 的重采样率比值。
//    遇首点 NaN 状态切换时自动重置对应历史；无外部 Reset 方法，变更帧长或配置需新建实例。
//
// 4. 初学者推荐阅读顺序：
//    (1) 先看 SequenceAverage 与 SequenceSpectrum 数据契约。
//    (2) 再通读 PushCore：重点对比 Synchronous 时域平均 vs Power 频域平均的执行时机，
//        以及第 118–127 行 Spectrum / PSD / ASD 三条公式的换算差异。
//    (3) 最后看 InterpolatePositiveZeroCrossing（127 抽头加窗 Sinc 过零亚采样插值）与 Accumulate。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// 四种跨帧平均模式：
// - Power：频域功率指数平均（各帧相位无关，随机噪声方差下降但均值趋于真实功率底线）；
// - Synchronous：时域逐点相干平均（必须配合精确过零触发使各帧波形同相，非同步随机噪声幅值降低 √M 倍）；
// - MaxHold / MinHold：逐频格保留历史最大值 / 最小值包络。
public enum SequenceAverage { Power, Synchronous, MaxHold, MinHold }
// 单次 Push 返回的四合一测量快照：
// - FrequencyHz：单边频轴 f_k = k·Fs/N（Hz），长度 N/2 + 1；
// - TimeSeconds / Waveform：示波器时轴（s）与平均后的完整时域采集波形（长度等于输入 samples）；
// - Spectrum：单边幅值谱（FS 或 V）；
// - PowerSpectralDensity：功率谱密度 PSD（FS²/Hz 或 V²/Hz）；
// - AmplitudeSpectralDensity：幅度谱密度 ASD（FS/√Hz 或 V/√Hz）；
// - WindowedFft：去直流前的加窗复数半谱；
// - PeakCorrection：窗峰校正因子；TimeAxisMax：周期信号占优时自动裁剪的示波器推荐横轴上限（s）。
public sealed record SequenceSpectrum(double[] FrequencyHz, double[] TimeSeconds, double[] Waveform,
    double[] Spectrum, double[] PowerSpectralDensity, double[] AmplitudeSpectralDensity,
    Complex[] WindowedFft, double PeakCorrection, double TimeAxisMax);

/// <summary>一个实例保存一个声道同一组设置下的平均历史。每次 Push 交入一个已触发的采集块。</summary>
public sealed class SequenceSignalAnalyzer
{
    // 过零内插使用连续 127 点；波形与功率各自保存跨帧的计数和历史值。
    public const int PositiveZeroCrossingPreTrigger = 64;
    public const int PositiveZeroCrossingKernelLength = 2 * PositiveZeroCrossingPreTrigger - 1;
    private readonly int length, averages, halfWidth;
    private readonly double sampleRate;
    private readonly bool digital, dcCoupled, moveToBinCenter;
    private readonly bool desktopWorksheet;
    private readonly SequenceAverage mode;
    private readonly SequenceFftWindow window;
    // 跨帧平均记忆状态：waveform/waveCount 记录时域历史，power/powerCount 记录频域功率历史；
    // 只要不重建实例就会持续累积，仅在首点 NaN 有效性翻转时重新初始化。
    private double[]? waveform, power;
    private int waveCount, powerCount;
    private bool waveInvalid, powerInvalid;
    public double? LastMoveToBinCenterRatio { get; private set; }

    // 一个实例固定采样率、偶数帧长及窗。平均次数至少为一，频格间距等于采样率除以帧长。
    public SequenceSignalAnalyzer(int fftLength, double sampleRate, FftWindowType windowType,
        SequenceAverage mode = SequenceAverage.Power, int averages = 1, bool digital = true, bool dcCoupled = true)
        : this(fftLength, sampleRate, windowType, mode, averages, digital, dcCoupled, SequenceBinEstimator.DesktopWorksheet)
    {
    }

    /// <summary>创建实际 Sequence Signal Analyzer 页面使用的桌面工作表。</summary>
    public static SequenceSignalAnalyzer CreateDesktop(int fftLength, double sampleRate, FftWindowType windowType,
        SequenceAverage mode = SequenceAverage.Power, int averages = 1)
        => new(fftLength, sampleRate, windowType, mode, averages, digital: true, dcCoupled: true, desktopWorksheet: true);

    private SequenceSignalAnalyzer(int fftLength, double sampleRate, FftWindowType windowType,
        SequenceAverage mode, int averages, bool digital, bool dcCoupled, bool desktopWorksheet)
    {
        if (fftLength < 16 || fftLength % 2 != 0) throw new ArgumentOutOfRangeException(nameof(fftLength));
        if (!(sampleRate > 0 && double.IsFinite(sampleRate))) throw new ArgumentOutOfRangeException(nameof(sampleRate));
        if (averages < 1) throw new ArgumentOutOfRangeException(nameof(averages));
        if (!Enum.IsDefined(mode) || !Enum.IsDefined(windowType)) throw new ArgumentException("未知的平均模式或窗。");
        length = fftLength;
        this.sampleRate = sampleRate;
        this.mode = mode;
        this.averages = averages;
        this.digital = digital;
        this.dcCoupled = dcCoupled;
        this.desktopWorksheet = desktopWorksheet;
        moveToBinCenter = windowType == FftWindowType.NoneMoveToBinCenter;
        bool previous = SequenceBinEstimator.DesktopWorksheet;
        SequenceBinEstimator.DesktopWorksheet = desktopWorksheet;
        try { window = SequenceFftWindow.Get(length, moveToBinCenter ? FftWindowType.Rectangular : windowType); }
        finally { SequenceBinEstimator.DesktopWorksheet = previous; }
        halfWidth = window.HalfWidth;
    }

    // 输入已触发的一块采样和触发位置。频谱固定点数，回传波形与完整采集块等长。
    public SequenceSpectrum Push(ReadOnlySpan<double> samples, double triggerPosition = 0,
        double triggerDelaySeconds = 0, double timeZeroSample = 0)
    {
        bool previous = SequenceBinEstimator.DesktopWorksheet;
        SequenceBinEstimator.DesktopWorksheet = desktopWorksheet;
        try { return PushCore(samples, triggerPosition, triggerDelaySeconds, timeZeroSample); }
        finally { SequenceBinEstimator.DesktopWorksheet = previous; }
    }

    private SequenceSpectrum PushCore(ReadOnlySpan<double> samples, double triggerPosition,
        double triggerDelaySeconds, double timeZeroSample)
    {
        // 逐点平均要求一组记录形状相同；触发位置用采样点计，延时另以秒计。
        if (samples.IsEmpty || waveform != null && waveform.Length != samples.Length)
            throw new ArgumentException("一次平均期间必须保持采集块长度一致。", nameof(samples));
        if (!(triggerPosition >= 0 && double.IsFinite(triggerPosition))) throw new ArgumentOutOfRangeException(nameof(triggerPosition));
        // 同步平均把同相位的采样点先相加；普通功率平均在 FFT 后相加，相反相位的两帧依然保留功率。
        Accumulate(ref waveform, ref waveCount, ref waveInvalid, samples, mode == SequenceAverage.Synchronous ? averages : 1, SequenceAverage.Power);
        var data = waveform!;
        // 起点取整并夹在最后一个能容纳 FFT 段的位置。MoveToBinCenter 模式下先重采样使主频居中再做无窗 FFT。
        var slice = new double[length];
        if (moveToBinCenter && data.Length >= ApxMoveToBinCenter.CalculateMinimumAcqLength(length))
        {
            int srcStart = (int)Math.Min(Math.Round(triggerPosition), Math.Max(0, data.Length - ApxMoveToBinCenter.CalculateMinimumAcqLength(length)));
            var moved = ApxMoveToBinCenter.MoveToBinCenter(data.AsSpan(srcStart), length, sampleRate, out double? ratio);
            LastMoveToBinCenterRatio = ratio;
            moved.AsSpan(0, Math.Min(length, moved.Length)).CopyTo(slice);
        }
        else
        {
            LastMoveToBinCenterRatio = null;
            int start = (int)Math.Min(Math.Round(triggerPosition), Math.Max(0, data.Length - length));
            data.AsSpan(start, Math.Min(length, data.Length - start)).CopyTo(slice);
        }
        // 数字输入乘 √2，使峰值为一的正弦按有效值报告为一；模拟输入保留原尺度。
        double units = digital ? Math.Sqrt(2) : 1;
        for (int i = 0; i < length; i++) slice[i] *= units;
        var raw = window.Transform(slice);
        var fft = raw;
        if (!dcCoupled)
        {
            // 原版用已换算成数字刻度的 FFT 直流值，同时修正返回的时域数组。
            // 因此这里的回传波形也进入下一次同步平均，测试要连续喂多帧才能看见这个行为。
            double dc = raw[0].Real * window.DcCorrection;
            fft = (Complex[])raw.Clone();
            window.SubtractDc(fft);
            for (int i = 0; i < data.Length; i++) data[i] -= dc;
        }
        // 去直流后的复谱变为本帧功率；同步平均在时域完成，其余模式在这里用功率更新历史。
        var current = SequenceFftWindow.Power(fft, length, fft.Length);
        Accumulate(ref power, ref powerCount, ref powerInvalid, current, mode == SequenceAverage.Synchronous ? 1 : averages, mode);
        // --------------------------------------------------------------------
        // 三种频谱量纲的精确转换（Δf = Fs / N，单位 Hz/bin）：
        //   - Spectrum[k] = √power[k] · PeakCorrection   （幅值谱：FS 或 V，读正弦单音）
        //   - PSD[k]      = power[k] / Δf = power[k] · (N / Fs) （功率谱密度：FS²/Hz 或 V²/Hz）
        //   - ASD[k]      = √PSD[k]                      （幅度谱密度：FS/√Hz 或 V/√Hz）
        // 注意：为何此处 PSD 直接用 power[k] / Δf 而不再除以 ENBW？
        // 因为 SequenceFftWindow 的窗系数已按“噪声功率增益 S2”完成了能量归一化（Σ w'[n]² = 2/N），
        // power[k] 本身就已经精确等于 1 个 Δf 宽度的噪声均方功率；反倒是单音幅值谱需要乘 PeakCorrection！
        // --------------------------------------------------------------------
        int count = current.Length;
        var hz = new double[count];
        var spectrum = SequenceBinEstimator.SquareRoots(power!);
        var psd = new double[count];
        double df = sampleRate / length;
        for (int k = 0; k < count; k++)
        {
            hz[k] = k * df;
            // 同一格既可表示单音读数，也可表示每 Hz 的噪声功率。前者补偿窗主瓣，后者除以格宽。
            spectrum[k] *= window.PeakCorrection;
            psd[k] = power![k] * (length / sampleRate);
        }
        // PSD 开方得到幅值/√Hz；时轴每点递增 1/Fs 秒，再平移到触发定义的零点。
        var asd = SequenceBinEstimator.SquareRoots(psd);
        var time = new double[data.Length];
        double secondsPerSample = 1.0 / sampleRate;
        double origin = triggerDelaySeconds - timeZeroSample * secondsPerSample;
        for (int i = 0; i < time.Length; i++) time[i] = i * secondsPerSample + origin;
        // 用本帧主峰邻域求重心和主瓣功率。检测到周期成分占优时，用估计周期限制显示时长。
        int peak = Array.IndexOf(current, current.Max());
        double bin = SequenceTransform.Centroid(current, peak, halfWidth);
        double tonePower = 0;
        for (int k = Math.Max(0, peak - halfWidth); k <= Math.Min(count - 1, peak + halfWidth); k++) tonePower += current[k];
        double maxTime = time[^1];
        if (bin > 1 && SequenceTransform.NonPeriodicLevel(current, bin, halfWidth) / Math.Sqrt(tonePower) < 0.25)
            maxTime = Math.Min(maxTime, triggerDelaySeconds + 3.0 * length / (bin - 1) * secondsPerSample);
        // 返回波形副本以免后续 Push 改写；raw 保存本次去直流以前的加窗复谱。
        return new(hz, time, (double[])data.Clone(), spectrum, psd, asd, raw, window.PeakCorrection, maxTime);
    }

    // ------------------------------------------------------------------------
    // 亚采样点正向过零定位（供 Synchronous 平均的精密触发对齐使用）：
    //   离散采样点之间真实波形何时由负变正穿过 0？线性插值在高频正弦上误差太大。
    //   此处以触发点左右共 127 点构造加 Hann² 窗的 Sinc 带限重建滤波器，把 1 个采样间隔
    //   细分成 256 个子相位，再用 10 轮二分法逼近连续波形的零点（时间分辨率可达 1/1024 采样点）。
    // ------------------------------------------------------------------------
    // 在索引 63 和 64 之间查找正向过零时刻，结果以含小数的采样位置表示。
    public static double InterpolatePositiveZeroCrossing(ReadOnlySpan<double> samples)
    {
        const int previous = PositiveZeroCrossingPreTrigger - 1;
        const int phases = 256;
        // 需要覆盖所有 127 个抽头；中心两个样本之一已为零时直接返回对应整数位置。
        if (samples.Length < PositiveZeroCrossingKernelLength)
            throw new ArgumentException("Positive zero crossing requires 127 samples around the trigger.", nameof(samples));
        if (samples[previous + 1] == 0) return previous + 1;
        if (samples[previous] == 0) return previous;
        double low = 0, high = 1, middle = 0;
        // 每轮二分试一个位置，将分数延时分成 256 个相位间隔，以相邻两套核线性插值。
        for (int step = 0; step < 10; step++)
        {
            middle = (low + high) / 2;
            double phase = middle * phases;
            int index = (int)phase;
            double blend = phase - index;
            double value = 0;
            // 每个邻近样本乘该分数位置的权重后相加，得到试探时刻的波形幅值。
            for (int tap = 0; tap < PositiveZeroCrossingKernelLength; tap++)
            {
                double lower = SincTap(tap - previous - (double)index / phases);
                double upper = SincTap(tap - previous - (double)(index + 1) / phases);
                value += (blend * upper + (1 - blend) * lower) * samples[tap];
            }
            // 正向过零时正值指向较早的半段，负值指向较晚半段，正好为零则结束。
            if (value > 0) high = middle;
            else if (value < 0) low = middle;
            else break;
        }
        return previous + middle;
    }

    // sinc 核在中心的极限为 1；用余弦窗的平方压低较远样本对重建的影响。
    private static double SincTap(double offset)
    {
        double angle = Math.PI * offset;
        double window = 0.5 + 0.5 * Math.Cos(angle / PositiveZeroCrossingPreTrigger);
        return (angle == 0 ? 1 : Math.Sin(angle) / angle) * (window * window);
    }

    // 输入每个位置代表同一时刻或频格。历史数组、计数及无效标记由调用方跨帧保留。
    internal static void Accumulate(ref double[]? previous, ref int count, ref bool wasInvalid, ReadOnlySpan<double> input,
        int limit, SequenceAverage mode)
    {
        // 首点的 NaN 状态改变时重新初始化；整帧出现 NaN 则不计入有效帧数。
        bool invalid = double.IsNaN(input[0]);
        if (previous == null || invalid != wasInvalid)
        {
            wasInvalid = invalid;
            bool hasNaN = input.Contains(double.NaN);
            previous = hasNaN && limit > 1 ? new double[input.Length] : input.ToArray();
            count = hasNaN ? 0 : 1;
            return;
        }
        // 计数到上限后固定。最大、最小保持逐点取极值，普通模式按当前计数给新帧分配权重。
        count = Math.Min(count + 1, limit);
        for (int i = 0; i < input.Length; i++)
        {
            // 达到平均次数后继续用 1/count 更新，所以第 4 帧在“两帧平均”中仍能留下第 1 帧的影响。
            previous[i] = mode switch
            {
                SequenceAverage.MaxHold => Math.Max(previous[i], input[i]),
                SequenceAverage.MinHold => Math.Min(previous[i], input[i]),
                _ => previous[i] * (1 - 1.0 / count) + input[i] * (1.0 / count)
            };
        }
    }
}

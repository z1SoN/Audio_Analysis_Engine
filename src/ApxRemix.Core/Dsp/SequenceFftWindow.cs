// ============================================================================
// 《模块导读：SequenceFftWindow —— Sequence 工作表专用能量归一化窗与直流泄漏模板》
// ============================================================================
// 1. 模块定位：
//    为什么有了 FftEngine.WindowData 还要单独抽象出 SequenceFftWindow？
//    因为 FftEngine.CreateWindow 生成的是未归一化原始窗，偏向“按相干增益 CG 读单音峰值”；
//    而 Sequence 工作表（SequenceToneMeasurement、SequenceSignalAnalyzer）更需要：
//    (a) 预先把“单边能量归一化增益”直接乘进窗系数 w'[n]，使后续复频谱取模平方直接等于单边均方功率；
//    (b) 预先把“直流泄漏模板 dcShape[0..HalfWidth-1]”算好存起来，使每帧交流去直流只需在频域
//        做寥寥几次复数减法，而不必反复做时域加权平均再重跑 FFT；
//    (c) 统一封装“优先走原生 MKL 工作进程，缺库时无缝回退托管打包实数 FFT / 通用 FFT”的调度入口。
//    - 上游调用方：SequenceToneMeasurement、SequenceSignalAnalyzer。
//    - 下游依赖：FftEngine、SequenceWindowNormalization、SequencePackedRealFft、
//      SequenceTransform、SequenceMagnitude、SequenceBinEstimator。
//
// 2. 直观类比与数学模型：
//    一个恒定为 1.0 的直流信号乘以窗函数 w'[n] 后，其频谱并不是只在 k = 0 有一根针，而是把能量
//    泄到了周围 k = 0, 1, ..., HalfWidth - 1 格——这就是窗函数自身的频谱主瓣 dcShape！
//    因为 FFT 是线性变换，任何信号的直流分量 D 经加窗后在频域留下的痕迹就是 D · W'[k] = X[0].Real · (W'[k] / W'[0])。
//    所以构造函数只需对全 1 信号（即 w'[n] 本身）做一次 FFT 存下归一化后的 dcShape，以后每帧
//    只要执行 spectrum[k] -= spectrum[0].Real · dcShape[k]，即可在频域把直流主瓣连根拔起！
//
// 3. 状态字段与缓存生命周期：
//    - 实例字段 coefficients、dcShape、HalfWidth、DcCorrection、PeakCorrection 构造后全部只读不变，
//      可被同一长度的连续帧反复复用；
//    - 静态字典 LastPerType 按 (窗型, 是否桌面 x64 工作表) 缓存最近一个长度的实例，受 lock 保护线程安全。
//
// 4. 初学者易踩细节（Power 末尾为何把 k=0 和 k=N/2 乘以 0.5？）：
//    SequenceWindowNormalization 在预缩放窗系数时已经把“单边内部格 ×2 合并负频率”的系数
//    √2 提前揉进了窗里（Σ w'[n]² = 2 / N）。对于没有共轭负频配对的直流格（k = 0）和偶数帧
//    奈奎斯特格（k = N/2），它们多乘了一倍功率，所以在 Power 末尾必须乘 0.5 还原为单份功率！
//
// 5. 初学者推荐阅读顺序：
//    先看构造函数（能量归一化 + dcShape 生成），再看 Transform → SubtractDc → Power 三部曲。
// ============================================================================
using System.Numerics;
using System.Runtime.InteropServices;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// Sequence 工作表先校正窗的能量，再做 FFT。交流耦合只抵消直流附近的窗谱。
internal sealed class SequenceFftWindow
{
    // 进程级静态缓存：每种 (窗型, 工作表架构) 保留最近一次帧长的只读窗对象，由 lock(LastPerType) 保护。
    private static readonly Dictionary<(FftWindowType, bool), SequenceFftWindow> LastPerType = new();
    // coefficients：已完成能量归一化的时域窗 w'[0..N-1]，满足 Σ w'[n]² = 2/N；
    // dcShape：归一化直流主瓣模板（长度 min(HalfWidth, N/2+1)），用于 SubtractDc 频域消直流。
    private readonly double[] coefficients;
    private readonly Complex[] dcShape;
    // HalfWidth：该窗主瓣单侧积分半宽（单位：bin）；
    // DcCorrection：1 / Σ w'[n]，乘以 X[0].Real 即得样本直流均值；
    // PeakCorrection：√2 / Σ w'[n]，乘以单边谱幅值 √power[k] 校正单音主瓣读数。
    public int HalfWidth { get; }
    public double DcCorrection { get; }
    public double PeakCorrection { get; }

    // 相同工作表和窗型可复用最近一个长度的系数；帧长变化会改变采样网格，需要重新生成。
    public static SequenceFftWindow Get(int length, FftWindowType type)
    {
        lock (LastPerType)
        {
            var cacheKey = (type, SequenceBinEstimator.DesktopWorksheet);
            if (!LastPerType.TryGetValue(cacheKey, out var window) || window.coefficients.Length != length)
                LastPerType[cacheKey] = window = new SequenceFftWindow(length, type);
            return window;
        }
    }

    // 构造后同时保存加窗系数和直流泄漏的形状，后续每一帧共享它们。
    public SequenceFftWindow(int length, FftWindowType type)
    {
        HalfWidth = SequenceTransform.HalfWidth(type);
        int width = Math.Min(HalfWidth, length / 2 + 1);
        // 可用工作进程时一次取回归一化后的窗，开头两个标量用于从直流格或单音峰恢复幅值。
        var prepared = SequenceBinEstimator.PrepareWindow(length, type, width);
        if (prepared != null)
        {
            DcCorrection = prepared[0];
            PeakCorrection = prepared[1];
            coefficients = prepared[2..(length + 2)];
            dcShape = MemoryMarshal.Cast<double, Complex>(prepared.AsSpan(length + 2)).ToArray();
            return;
        }
        // 托管分支从原始窗出发，按当前工作表的累加顺序求能量归一化和两个修正因子。
        var window = FftEngine.CreateWindow(length, type);
        coefficients = window.Coefficients;
        var normalization = SequenceBinEstimator.DesktopWorksheet
            ? SequenceWindowNormalization.ComputeDesktop(coefficients)
            : SequenceWindowNormalization.Apply(coefficients);
        DcCorrection = normalization.DcCorrection;
        PeakCorrection = normalization.PeakCorrection;

        // 对全 1 的常量信号加窗等于直接变换窗系数；按直流幅值归一化后，就知道直流会泄漏到哪些邻格。
        var shape = ForwardManaged(coefficients);
        dcShape = shape[..width];
        dcShape[0] = new Complex(dcShape[0].Real, 0);
        for (int k = 0; k < dcShape.Length; k++) dcShape[k] *= DcCorrection;
    }

    // 每个样本乘以对应时刻的窗系数，然后做实数 FFT。输入长度不同将无法逐点配对。
    public Complex[] Transform(ReadOnlySpan<double> samples)
    {
        if (samples.Length != coefficients.Length) throw new ArgumentException("Window length mismatch.", nameof(samples));
        var weighted = new double[samples.Length];
        for (int i = 0; i < weighted.Length; i++) weighted[i] = samples[i] * coefficients[i];
        // 工作端返回交错的实虚分量，缺库时由本地实现生成相同形状的复数半谱。
        var interleaved = SequenceBinEstimator.ForwardReal(weighted);
        if (interleaved != null) return MemoryMarshal.Cast<double, Complex>(interleaved).ToArray();
        return ForwardManaged(weighted);
    }

    // 先挑当前工作表与帧长支持的专用蝶形，其余长度走通用复数 FFT。
    // @doc ../../../../tests/artifacts/dec05-tone/README.md
    private static Complex[] ForwardManaged(double[] weighted)
    {
        if (SequenceBinEstimator.DesktopWorksheet && SequencePackedRealFft.SupportsDesktopBatch(weighted.Length))
            return SequencePackedRealFft.ForwardDesktopBatch(weighted);
        if (SequencePackedRealFft.Supports(weighted.Length, SequenceBinEstimator.DesktopWorksheet))
            return SequencePackedRealFft.Forward(weighted, SequenceBinEstimator.DesktopWorksheet);
        // 实信号的负频率可由正频率共轭恢复，因此只交付从 0 到最高频的半谱。
        var fft = Array.ConvertAll(weighted, v => new Complex(v, 0));
        SequenceTransform.Forward(fft, stableRoots: true);
        // A real transform has no quadrature component at DC or an even record's Nyquist bin.
        fft[0] = new Complex(fft[0].Real, 0);
        if (fft.Length % 2 == 0) fft[fft.Length / 2] = new Complex(fft[fft.Length / 2].Real, 0);
        return fft[..(fft.Length / 2 + 1)];
    }

    // 用测得的零频实部乘直流模板，从主瓣覆盖的各复频格减去等量泄漏。
    public void SubtractDc(Complex[] spectrum)
    {
        double dcBin = spectrum[0].Real;
        spectrum[0] = new Complex(0, spectrum[0].Imaginary - dcBin * dcShape[0].Imaginary);
        for (int k = 1; k < dcShape.Length; k++) spectrum[k] -= dcBin * dcShape[k];
    }

    // 每个复频格先取模再平方。结果用于累加，所以此处还保留功率单位。
    public static double[] Power(Complex[] spectrum, int length, int count)
    {
        var power = SequenceBinEstimator.SquaredMagnitudes(MemoryMarshal.Cast<Complex, double>(spectrum.AsSpan(0, count)));
        // 缺库时工作表配置选择本地模长算法，两条路径都在平方前先形成一个幅值。
        if (power == null)
        {
            power = new double[count];
            bool desktop = SequenceBinEstimator.DesktopWorksheet;
            for (int k = 0; k < count; k++)
            {
                var bin = spectrum[k];
                double magnitude = desktop ? SequenceMagnitude.ComputeDesktop(bin.Real, bin.Imaginary)
                    : SequenceMagnitude.Compute(bin.Real, bin.Imaginary);
                power[k] = magnitude * magnitude;
            }
        }
        // 直流和偶数帧的奈奎斯特格各自只有一个实分量；将其功率折半以配合其余单边谱的标度。
        power[0] *= 0.5;
        if (count > length / 2) power[length / 2] *= 0.5;
        return power;
    }
}

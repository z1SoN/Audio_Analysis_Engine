// ============================================================================
// 《模块导读》 ApxEllipticLowPass.cs —— AES17 / 8 阶椭圆砖墙低通与 5 阶椭圆高通滤波器
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline（主信号路径低通 AES17/Elliptic8、高通 Elliptic5）、
//           ApxRealtimeImdMeter（DIM 400 Hz 高通）、AudioMetricsAnalyzer（快照时域 Elliptic8）。
//   - 下游：产出左右声道独立状态的 StreamingIirCascade 实例（useApxStateOrder = true）。
//   - 解决的问题：测试 D 类功放（PWM 开关噪声在数百 kHz）或带外超声噪声时，普通 Butterworth 低通
//     过渡带太缓，既要保住 20 kHz 通带不掉，又要在 24 kHz 附近迅速切掉带外能量，就需要“砖墙式”椭圆滤波器。
//
// 【直观类比 → 数学模型】
//   如果把 Butterworth 比作平滑下坡的滑梯，椭圆（Cauer）滤波器就像悬崖峭壁：
//   它允许通带内有极微小的等波纹（此处仅 0.01 dB，几乎不可察觉），同时在阻带引入有限传输零点（陷波点），
//   把滚降斜率压榨到同阶滤波器理论极限。
//   数学上，本模块存放归一化的模拟低通原型极点 p_i 与纯虚轴零点 z_i：
//     - 低通缩放：s_lp = Ω_pre · root，其中预畸变频率 Ω_pre = tan(π·fc/Fs)；
//     - 高通变换：s_hp = Ω_pre / root（把低通的直流↔无穷远互换）；
//     - 双线性映射到 z 平面：z_root = (1 + s) / (1 - s)，再由共轭根对组装每节实系数 Biquad：
//         B1 = -2·Re(z_zero),  B2 = |z_zero|²,  A1 = -2·Re(z_pole),  A2 = |z_pole|²。
//
// 【推荐阅读顺序】
//   1. 先看 LowpassPrototype 与 HighpassPrototype：明白“零点在虚轴上”正是阻带深陷波与陡峭滚降的来源。
//   2. 再看 CreateStereo 与 CreateEllipticHighPassStereo：对比低通（乘 prewarped）与高通（除 root）的对称结构。
// ============================================================================
using System.Numerics;
using static ApxRemix.Core.Dsp.StreamingIirCascade;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APxRT 10.0.0.17 椭圆高通/低通滤波器（8 阶椭圆低通 AES17/Elliptic + 5 阶椭圆高通）。
/// </summary>
internal static class ApxEllipticLowPass
{
    // The APxRT Analog AES17 / Digital Elliptic LP uses the eighth-order 0.01 dB ripple elliptic prototype.
    // 4 组共轭极点/零点对（共 8 阶）：每组 Pole 在左半 s 平面保证稳定，每组 Zero 在虚轴 (0, j·ω_z) 处形成阻带零点。
    private static readonly (Complex Pole, Complex Zero)[] LowpassPrototype =
    [
        (new(-0.050061961859382879, 1.0544010430691861), new(0, 1.2937938824069803)),
        (new(-0.17959150307597616, 0.98310522840240977), new(0, 1.4437942036807718)),
        (new(-0.38398300339739067, 0.77530916216000145), new(0, 1.9850289833081445)),
        (new(-0.60280069931460323, 0.31633913385572676), new(0, 5.2959231779150429))
    ];

    // The APxRT Elliptic HP (10006120, order 5, 0.01 dB ripple, 60 dB stopband) prototype.
    // 2 组共轭极点/零点对 + 1 个实极点 HighpassRealPole（共 5 阶）。
    private static readonly (Complex Pole, Complex Zero)[] HighpassPrototype =
    [
        (new(-0.21719653110351217, 1.2113624052523047), new(0, 2.633492586928729)),
        (new(-0.6502780720097704, 0.8155247260643821), new(0, 4.161410779614699))
    ];

    private const double HighpassRealPole = -0.878212056512607;
    // 0.01 dB 偶数阶椭圆低通在 DC 处位于通带波纹谷底：10^(-0.005/20) ≈ 0.9994245；奇数阶椭圆高通在 Nyquist 处略高于 1。
    private const double LowpassDcGain = 0.99942451938;
    private const double HighpassNyquistGain = 1.00057581198936;
    // 频率相对变化容差（1e-5）：微小浮点抖动不触发重建，防止无意义地重算系数。
    internal const double RelativeRetuneTolerance = 1e-5;

    // 以 Fs/2（奈奎斯特频率）为单位表示归一化截止频率（无量纲，范围 [1e-6, 0.99]）。
    // 限制上下端使后面的正切预畸变 tan(π/2 · rel) 远离 0 和奇点 +∞。
    internal static double RelativeCutoff(double cutoffHz, int sampleRate) =>
        Math.Clamp(2.0 * cutoffHz / sampleRate, 1e-6, 0.99);

    // 按目标相对截止频率缩放 8 阶椭圆低通原型的极点与零点，生成左右两套独立状态的级联实例。
    // 【初学者易踩坑】注意这里虽然左右共用同一份 sections 数组，但必须 new 两个 StreamingIirCascade，
    // 确保左、右声道各自拥有独立的 _states 延迟历史。
    internal static (StreamingIirCascade Left, StreamingIirCascade Right) CreateStereo(double relativeCutoff, int sampleRate)
    {
        // 双线性预畸变：Ω_pre = tan(π · fc / Fs)，抵消双线性映射在高频端的压缩效应。
        double prewarped = Math.Tan(Math.PI * (0.5 * sampleRate * relativeCutoff) / sampleRate);
        var sections = new BiquadCoeffs[LowpassPrototype.Length];
        double dc = 1.0;
        for (int i = 0; i < sections.Length; i++)
        {
            var (analogPole, analogZero) = LowpassPrototype[i];
            Complex pole = Bilinear(analogPole * prewarped);
            Complex zero = Bilinear(analogZero * prewarped);
            double b1 = -2.0 * zero.Real;
            double b2 = SquaredMagnitude(zero);
            double a1 = -2.0 * pole.Real;
            double a2 = SquaredMagnitude(pole);
            sections[i] = new BiquadCoeffs(1.0, b1, b2, a1, a2);
            // 累乘直流处 (z = 1) 的未归一化增益，循环外再统一缩放到目标 LowpassDcGain。
            dc *= (b1 + 1.0 + b2) / (a1 + 1.0 + a2);
        }

        double gain = LowpassDcGain / dc;
        return (new(sections, gain, useApxStateOrder: true), new(sections, gain, useApxStateOrder: true));
    }

    // APxRT 10006120 5 阶椭圆高通（2 个共轭零极点二阶节 + 1 个实极点直流零点一阶节，Nyquist 处归一化为 1.00057581198936）。
    internal static (StreamingIirCascade Left, StreamingIirCascade Right) CreateEllipticHighPassStereo(double cutoffHz, int sampleRate)
    {
        double rel = RelativeCutoff(cutoffHz, sampleRate);
        double prewarped = Math.Tan(Math.PI * (0.5 * sampleRate * rel) / sampleRate);
        var sections = new BiquadCoeffs[3];
        double nyquist = 1.0;
        for (int i = 0; i < HighpassPrototype.Length; i++)
        {
            var (analogPole, analogZero) = HighpassPrototype[i];
            // 低通→高通频带变换：s_hp = prewarped / s_lp，再经双线性变换映入 z 平面。
            Complex pole = Bilinear(prewarped / analogPole);
            Complex zero = Bilinear(prewarped / analogZero);
            double b1 = -2.0 * zero.Real;
            double b2 = SquaredMagnitude(zero);
            double a1 = -2.0 * pole.Real;
            double a2 = SquaredMagnitude(pole);
            sections[i] = new BiquadCoeffs(1.0, b1, b2, a1, a2);
            // 累乘奈奎斯特处 (z = -1) 的增益：(1 - b1 + b2) / (1 - a1 + a2)。
            nyquist *= (1.0 - b1 + b2) / (1.0 - a1 + a2);
        }

        // 第 3 节为奇数阶多出来的一阶高通节：1 个直流零点 (1 - z⁻¹) + 1 个实极点 (1 - realPole·z⁻¹)。
        double realPole = Bilinear(new Complex(prewarped / HighpassRealPole, 0)).Real;
        sections[2] = new BiquadCoeffs(1.0, -1.0, 0.0, -realPole, 0.0);
        nyquist *= 2.0 / (1.0 + realPole);

        double gain = HighpassNyquistGain / nyquist;
        return (new(sections, gain, useApxStateOrder: true), new(sections, gain, useApxStateOrder: true));
    }

    // 双线性根映射公式：由归一化 s 平面根映射至 z 平面根 z = (1 + s) / (1 - s)。
    // 左半 s 平面 (Re(s) < 0) 精确映入 z 平面单位圆内 (|z| < 1)，天然保证数字滤波器稳定。
    private static Complex Bilinear(Complex root) => (Complex.One + root) / (Complex.One - root);

    private static double SquaredMagnitude(Complex value) =>
        value.Real * value.Real + value.Imaginary * value.Imaginary;
}

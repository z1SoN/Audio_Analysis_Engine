// ============================================================================
// 《模块导读》 ApxAcCouplingFilter.cs —— 连续实时交流耦合（隔直）二阶高通滤波器
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline（交流参考支路与 10 Hz 交流耦合高通档）、ApxPhaseMeter、
//           ApxRealtimeImdMeter（SMPTE / DFD / DIM 解调与交流电平检波）。
//   - 下游：ApxRmsDetector、ApxFrequencyPhaseDetector 等要求“无直流偏置”的检波器。
//   - 解决的问题：真实声卡或被测电路（DUT）常带数毫伏直流偏置。如果直接找过零点，
//     直流偏置会让波形整体上移或下移，过零时刻严重偏移甚至完全不再过零；
//     如果简单每帧减去帧均值，又会在帧边界产生台阶跳变，且会毁掉慢变化直流读数。
//     因此需要一个专用的连续状态高通滤波支路，在不破坏主路径直流读数的前提下产生平滑的交流副本。
//
// 【直观类比 → 数学模型】
//   相当于示波器输入端拨到“AC 耦合”档时串联进去的隔直电容：稳态直流被完全阻断，音频交流畅通无阻。
//   数学上，本滤波器采用 0.002 dB 通带纹波的 2 阶切比雪夫原型经 20 Hz 低通→高通变换，
//   再经极点指数映射 z_p = exp(s_p · Δt)（其中 Δt = 1 / Fs）得到一对共轭极点，
//   并在直流处放置二阶零点 (1 - z⁻¹)²：
//       H(z) = _gain · (1 - 2·z⁻¹ + z⁻²) / (1 + _a1·z⁻¹ + _a2·z⁻²)
//   - 直流 z = 1 时，分子 = 1 - 2 + 1 = 0，稳态直流增益严格为 0；
//   - 奈奎斯特 z = -1 时，|H(-1)| = _gain · 4 / |1 - _a1 + _a2| = 1.0，保证高频通带精确为 0 dB。
//
// 【推荐阅读顺序】
//   1. 先看构造函数：理解极点如何由 0.002 dB 切比雪夫原型与采样率 Fs 算出。
//   2. 再看 Process：观察 Direct Form II Transposed 的 4 行核心递推和 _z1/_z2 跨块延续机制。
// ============================================================================
// 频率表要跟随交流变化，但录音还可能带直流偏置。StreamingBenchPipeline 为每个通道保留一个此滤波器，在主路径另有直流读数的同时，给过零检测提供交流副本。
namespace ApxRemix.Core.Dsp;

/// <summary>
/// APxRT zero-at-DC AC conditioning section. The 0.002 dB Chebyshev prototype
/// and 20 Hz lowpass-to-highpass transform are set in FUN_10007180 (10.0.0.17).
/// </summary>
public sealed class ApxAcCouplingFilter
{
    // 静态设计系数（仅依赖采样率 Fs）：分母系数 _a1, _a2 与奈奎斯特归一化增益 _gain（无量纲）。
    private readonly double _a1, _a2, _gain;

    // DF2T 状态寄存器：
    //   - 记忆内容：过去采样点对当前隔直输出的递推惯性（相当于隔直电容两端的当前电压）。
    //   - 生命周期：跨所有音频回调与读数报告期永久连续，不在报告边界清零；每个声道/支路必须持有独立实例。
    private double _z1, _z2;

    // 设计跨音频块连续运行的交流耦合级。采样率 Fs（Hz）决定一个采样周期 Δt = 1/Fs 内极点衰减和旋转多少。
    public ApxAcCouplingFilter(int sampleRate)
    {
        // 从 0.002 dB 纹波求出模拟原型的极点，再按采样周期取指数，得到离散时间的极点。
        // 切比雪夫纹波因子 ε = √(10^(0.002/10) - 1)，二阶原型复极点位于 (-sinh(v) + j·cosh(v)) / √2；
        // 低通→高通变换将 s_hp = Ω_c / s_lp（Ω_c = 2π·20 rad/s），再乘 Δt = 1/Fs 做 z = exp(s_hp·Δt) 映射。
        double epsilon = Math.Sqrt(Math.Pow(10, 0.002 / 10) - 1);
        double v = Math.Asinh(1 / epsilon) / 2;
        var prototype = new System.Numerics.Complex(-Math.Sinh(v), Math.Cosh(v)) / Math.Sqrt(2);
        var pole = System.Numerics.Complex.Exp((2 * Math.PI * 20 / Math.Max(sampleRate, 1000)) / prototype);
        // 共轭极点配对后，(1 - p·z⁻¹)(1 - p*·z⁻¹) = 1 - 2·Re(p)·z⁻¹ + |p|²·z⁻²，
        // 整个递推就只需实数乘加，无需复数运算。
        _a1 = -2 * pole.Real;
        _a2 = pole.Real * pole.Real + pole.Imaginary * pole.Imaginary;
        // APxRT 10.0.0.17 takes the reciprocal of the biquad magnitude at Nyquist
        // (1000a960 → 10009440). Keep square, divide, square root, and reciprocal rounded separately.
        // 在奈奎斯特点 z⁻¹ = −1 代入分子 (1 - 2(-1) + 1 = 4，平方为 16) 和分母 (1 - _a1 + _a2)，定出高频端的单位幅度增益。
        double denominator = 1 - _a1 + _a2;
        _gain = 1 / Math.Sqrt(16 / (denominator * denominator));
    }

    // 【核心滤波入口】
    //   - 输入/输出：input 与 output 均为线性瞬时幅值（满幅正弦峰值 1.0）；支持 output 与 input 指向同一缓冲区（原地处理）。
    //   - 【初学者易踩坑】刚接入一个带直流偏置的信号时，隔直滤波器需要几十毫秒的“充电过渡期”，
    //     过渡期内输出会从台阶衰减到零；因此实时仪表不能在每帧开头新建 ApxAcCouplingFilter。
    // 输出沿用输入的幅度单位。每声道需要自己的实例，上一块留下的两个状态会作用于下一块的第一点。
    public void Process(ReadOnlySpan<double> input, Span<double> output)
    {
        if (output.Length < input.Length) throw new ArgumentException("Output buffer too short.");
        for (int i = 0; i < input.Length; i++)
        {
            // 展开下面的 DF2T 递推，输入部分是 gain·(x[n] − 2·x[n−1] + x[n−2])。恒定输入时三项相消；
            // 台阶刚到时三个样本还不同，所以交流支路也会短暂有输出，随后由反馈状态决定指数衰减。
            // 分子系数 1、−2、1 在直流处相加为零。恒定输入经过起始过渡后被滤掉。
            double scaled = input[i] * _gain;
            double value = scaled + _z1;
            _z1 = value * -_a1 + _z2 + scaled * -2;
            _z2 = value * -_a2 + scaled;
            output[i] = value;
        }
    }
}

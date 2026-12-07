// ============================================================================
// 《模块导读》 ApxQuasiPeakMeter.cs —— ITU-R BS.468-4 / CCIR-1k 准峰值（Quasi-Peak）检波器
// ============================================================================
// 【内核定位】
//   - 上游：Sequence / Bench 的 CCIR-468 准峰值噪声测量（如广电音频底噪与脉冲干扰评估）。
//   - 下游：输出每声道线性准峰值幅度 Peaks（与 APx CcirQpeak 同标度；稳态 1 kHz 满幅正弦读数对齐 1/√2）。
//   - 解决的问题：普通 RMS 检波把短暂的“噼啪”脉冲噪声按整个报告期平均摊薄，导致听感极刺耳的脉冲
//     在 RMS 表上读数却很低；而纯粹的瞬时峰值又对单个随机毛刺过于敏感。
//     ITU-R BS.468-4 准峰值仪表结合“强调 6.3 kHz 人耳敏感区”与“快攻慢放包络检波”，精准量化主观听感烦扰度。
//
// 【直观类比 → 数学模型】
//   想象一个带单向二极管和大电容的峰值表头：脉冲一来，小电阻（τ_attack = 1.5 ms）让电容迅速充电抬升指针；
//   脉冲一过，大电阻（τ_decay = 300 ms）让指针缓慢回落，既让人看清短暂干扰，又对重复脉冲产生累积效应。
//   完整 4 级流水线（每采样点执行）：
//     1. CCIR-468 6 极点并行部分分式冲激不变滤波器（可选）：
//        H(s) = Σ [ R_k/(s - p_k) + R_k*/(s - p_k*) ] + Σ r_m/(s - q_m)
//        离散化为 2 条复一阶支路 + 2 条实一阶支路并联求和，并在 6300 Hz 精确归一化为 +12.2 dB（10^0.61）；
//     2. 全波整流 + 非对称一阶包络检波：
//        - 充电（|v| > env）：env += (|v| - env) · (Δt / 0.0015)   （快攻：1.5 ms）
//        - 放电（|v| ≤ env）：env -= env · (Δt / 0.300)            （慢放：300 ms）
//     3. 一阶双线性后低通（模拟机械表头惯性，ω0 ≈ 9.7185 rad/s，即 fc ≈ 1.55 Hz）；
//     4. 稳态标定缩放：乘 CalibrationFactor / √2，使稳态 1 kHz 正弦的准峰值读数对齐同幅度正弦的 RMS 尺度。
//
// 【推荐阅读顺序】
//   1. 先看 ComputePeaks 主循环：一眼看清 4 级流水线及非对称攻/释分支。
//   2. 再看 RebuildFilters：理解并联部分分式展开如何求离散极点与 6300 Hz 增益标定。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 ITU-R BS.468-4 / CCIR-1k 准峰值检波器（对齐 <c>AudioPrecision.Processing.Measurements.QPeak.CcirQpeak</c>、
/// <c>Ccir1KFilter</c> 与 <c>QPeakDetect</c>）。
/// 链路：ITU-R BS.468-4 6 极点冲激不变 CCIR-1k 滤波器（6300 Hz 处归一化为 10^0.61 = +12.2 dB）→
/// 全波整流非对称攻释检波（τ_attack = 1.5 ms, τ_decay = 300 ms）→ 一阶双线性低通（ω₀ = 9.718542606875246 rad/s）→ × 1.0366843917102098 / √2。
/// </summary>
public sealed class ApxQuasiPeakMeter
{
    // 非对称时间常数（单位：秒 s）：快攻 1.5 ms 捕捉瞬态脉冲，慢放 300 ms 保持表头读数平滑可读。
    private const double AttackTimeSeconds = 0.0015;
    private const double DecayTimeSeconds = 0.3;
    // 表头机械惯性后低通角频率 Ω0（rad/s，约 1.547 Hz）。
    private const double PostLowpassOmega = 9.718542606875246;
    // 检波器对 1 kHz 稳态正弦的标定补偿系数（补偿全波整流+快攻慢放导致的微弱稳态偏置）。
    private const double CalibrationFactor = 1.0366843917102098;
    private static readonly double InvSqrt2 = 1.0 / Math.Sqrt(2.0);
    // ITU-R BS.468-4 标准规定 6.3 kHz 处相对 1 kHz 增益为 +12.2 dB（10^(12.2/20) = 10^0.61 ≈ 4.0738）。
    private static readonly double Target6k3Gain = Math.Pow(10.0, 0.61);

    // ITU-R BS.468-4 精确 6 极点部分分式展开（对齐 AudioPrecision.Om.dll Ccir1KFilter / DynamicImpulseInvariantIIR）。
    // 将 6 阶模拟传递函数拆成 2 对共轭复极点（及其留数）+ 2 个实极点（及其留数），并联求值天然免疫高阶多项式数值病态。
    private static readonly Complex[] ComplexPoles =
    [
        new(-18743.746620223184, 62460.156713716038),
        new(-23615.535228758155, 36379.908985967159)
    ];
    private static readonly Complex[] ComplexResidues =
    [
        new(3338.4079226404187, 10134.05018818214),
        new(724.80102159237958, -30053.912966699088)
    ];
    private static readonly double[] RealPoles = [-62675.170140072834, -25903.701161964338];
    private static readonly double[] RealResidues = [26430.576910883181, -34556.994799348751];

    private int _sampleRate;
    private readonly int _channels;
    private readonly bool _applyCcir1kWeighting;

    // 冲激不变并联系数与每声道连续状态（跨帧保留，直到 Reset() 或采样率 Fs 变化）：
    //   _zp / _rp：离散极点 exp(p·Δt)；_ccirScale：6300 Hz 增益标定因子；
    //   _cState / _rState：每声道 2 个复一阶支路与 2 个实一阶支路的状态寄存器；
    //   _detectorState：非对称攻释包络 env；_lpX1 / _lpY1：一阶后低通的前一输入/输出。
    private readonly Complex[] _zp = new Complex[2];
    private readonly double[] _rp = new double[2];
    private double _ccirScale = 1.0;
    private readonly Complex[,] _cState;
    private readonly double[,] _rState;

    private readonly double[] _detectorState;
    private readonly double[] _lpX1;
    private readonly double[] _lpY1;
    private double _lpB0, _lpB1, _lpA1;
    private readonly double[] _peaks;

    public ApxQuasiPeakMeter(int sampleRate, int channels = 1, bool applyCcir1kWeighting = true)
    {
        if (sampleRate <= 0) throw new ArgumentOutOfRangeException(nameof(sampleRate));
        if (channels < 1) throw new ArgumentOutOfRangeException(nameof(channels));
        _sampleRate = sampleRate;
        _channels = channels;
        _applyCcir1kWeighting = applyCcir1kWeighting;
        _cState = new Complex[channels, 2];
        _rState = new double[channels, 2];
        _detectorState = new double[channels];
        _lpX1 = new double[channels];
        _lpY1 = new double[channels];
        _peaks = new double[channels];
        RebuildFilters(sampleRate);
    }

    public double[] Peaks => _peaks;

    // 清空所有声道的 CCIR 滤波状态、攻释包络与后低通记忆，并按当前 Fs 重建系数。
    public void Reset()
    {
        Array.Clear(_cState);
        Array.Clear(_rState);
        Array.Clear(_detectorState);
        Array.Clear(_lpX1);
        Array.Clear(_lpY1);
        Array.Clear(_peaks);
        RebuildFilters(_sampleRate);
    }

    // 【核心推进方法】
    //   - 输入：inputSamples[ch] 为线性瞬时幅值（满幅正弦峰值 1.0），sampleRate 为 Fs（Hz）。
    //   - 返回：每声道最新的准峰值读数（线性幅度；满幅 1 kHz 正弦经 CCIR-1k 稳态约等于 1/√2 ≈ 0.7071）。
    //   - 【初学者易踩坑】因为放电时间常数长达 300 ms、后低通截止仅 1.55 Hz，短于 ~1 秒的信号
    //     从零启动时可能还没爬升到完全稳态；连续测量必须复用同一个 ApxQuasiPeakMeter 实例。
    /// <summary>推进一帧多声道采样，更新每声道准峰值读数（线性幅度，与 APx <c>CcirQpeak.Peaks</c> 同尺度）。</summary>
    public double[] ComputePeaks(double[][] inputSamples, int sampleRate)
    {
        if (inputSamples.Length == 0 || inputSamples[0].Length == 0) return _peaks;
        if (sampleRate != _sampleRate)
        {
            _sampleRate = sampleRate;
            Reset();
        }
        int chCount = Math.Min(_channels, inputSamples.Length);
        // 每采样步进系数 α = Δt / τ = 1 / (Fs · τ)（要求 Fs 远高于 1/τ_attack ≈ 667 Hz，音频采样率均满足）。
        double alphaAttack = 1.0 / (_sampleRate * AttackTimeSeconds);
        double alphaDecay = 1.0 / (_sampleRate * DecayTimeSeconds);

        for (int ch = 0; ch < chCount; ch++)
        {
            var src = inputSamples[ch];
            if (src.Length == 0) continue;

            Complex c0 = _cState[ch, 0], c1 = _cState[ch, 1];
            double r0 = _rState[ch, 0], r1 = _rState[ch, 1];
            double env = _detectorState[ch];
            double x1 = _lpX1[ch];
            double y1 = _lpY1[ch];
            double last = 0.0;

            for (int i = 0; i < src.Length; i++)
            {
                double v = src[i];
                if (_applyCcir1kWeighting)
                {
                    // 第 1 级：并联一阶递推 s_k[n] = z_p · s_k[n-1] + v[n]；
                    // 利用共轭对之和 2·Re(R_k · c_k) = 2·(Re(R)·Re(c) - Im(R)·Im(c)) 直接得到实数输出。
                    c0 = c0 * _zp[0] + v;
                    c1 = c1 * _zp[1] + v;
                    r0 = r0 * _rp[0] + v;
                    r1 = r1 * _rp[1] + v;
                    double yw = 2.0 * (ComplexResidues[0].Real * c0.Real - ComplexResidues[0].Imaginary * c0.Imaginary)
                        + 2.0 * (ComplexResidues[1].Real * c1.Real - ComplexResidues[1].Imaginary * c1.Imaginary)
                        + RealResidues[0] * r0 + RealResidues[1] * r1;
                    v = yw * _ccirScale;
                }

                // 第 2 级：全波整流 |v| + 非对称快攻慢放包络追踪。
                double mag = Math.Abs(v);
                if (mag > env)
                    env += (mag - env) * alphaAttack;
                else
                    env -= env * alphaDecay;

                // 第 3 级：一阶双线性表头惯性低通 y[n] = b0·env[n] + b1·env[n-1] - a1·y[n-1]。
                double y = _lpB0 * env + _lpB1 * x1 - _lpA1 * y1;
                x1 = env;
                y1 = y;
                last = y;
            }

            _cState[ch, 0] = c0;
            _cState[ch, 1] = c1;
            _rState[ch, 0] = r0;
            _rState[ch, 1] = r1;
            _detectorState[ch] = env;
            _lpX1[ch] = x1;
            _lpY1[ch] = y1;
            // 第 4 级：乘标定系数并除以 √2，对齐满幅正弦 RMS 标度（1/√2）。
            _peaks[ch] = last * CalibrationFactor * InvSqrt2;
        }
        return _peaks;
    }

    // 单声道一次性测量便捷入口（注意：每次新建实例从零状态起步，适合长度足以建立稳态的整段录音）。
    public static double MeasureChannel(ReadOnlySpan<double> samples, int sampleRate, bool applyCcir1kWeighting = true)
    {
        var meter = new ApxQuasiPeakMeter(sampleRate, 1, applyCcir1kWeighting);
        return meter.ComputePeaks([samples.ToArray()], sampleRate)[0];
    }

    // 按当前采样率 Fs 重算后低通双线性系数、CCIR 离散极点与 6300 Hz 归一化因子。
    private void RebuildFilters(int sampleRate)
    {
        // 一阶模拟低通 H(s) = Ω0 / (s + Ω0) 经双线性变换 s = 2·Fs·(1 - z⁻¹)/(1 + z⁻¹)：
        double twoFs = 2.0 * sampleRate;
        double denom = twoFs + PostLowpassOmega;
        _lpB0 = PostLowpassOmega / denom;
        _lpB1 = _lpB0;
        _lpA1 = (PostLowpassOmega - twoFs) / denom;

        double dt = 1.0 / sampleRate;
        for (int i = 0; i < 2; i++)
        {
            _zp[i] = Complex.Exp(ComplexPoles[i] * dt);
            _rp[i] = Math.Exp(RealPoles[i] * dt);
        }

        // 在 6300 Hz 处精确求当前离散并联结构的幅值 |H(e^(j·2π·6300/Fs))|，
        // 归一化为 Target6k3Gain = 10^0.61 (+12.2 dB)，对齐 Ccir1KFilter / DynamicImpulseInvariantIIR。
        var zInv = Complex.FromPolarCoordinates(1.0, -Math.Tau * 6300.0 * dt);
        Complex h = Complex.Zero;
        for (int i = 0; i < 2; i++)
        {
            h += ComplexResidues[i] / (Complex.One - _zp[i] * zInv);
            h += Complex.Conjugate(ComplexResidues[i]) / (Complex.One - Complex.Conjugate(_zp[i]) * zInv);
            h += RealResidues[i] / (Complex.One - _rp[i] * zInv);
        }
        double mag6k3 = h.Magnitude;
        _ccirScale = mag6k3 > 0 ? Target6k3Gain / mag6k3 : 1.0;
    }
}

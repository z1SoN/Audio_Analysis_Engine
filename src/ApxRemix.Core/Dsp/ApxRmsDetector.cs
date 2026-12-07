// ============================================================================
// 《模块导读》 ApxRmsDetector.cs —— 连续实时真有效值（True RMS）包络检波器
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline（主路加权 RMS、交流参考 RMS、带通 RMS）、ApxPhaseMeter、
//           DigitalResidualMeter（残余电平）、ApxRealtimeImdMeter（载波与调制产物电平）。
//   - 下游：调用方读取线性 RMS 有效值后，再换算为 dBFS（20·log10(√2 · RMS)）或 Vrms/dBV/dBu。
//   - 解决的问题：单帧离线计算 √((1/N) Σ x[n]²) 只要遇到非整数周期信号就会随帧长抖动，
//     且无法复现物理模拟表头（RC 检波器）平滑跟随电平阶跃的动态响应。
//     本类忠实复刻 APxRT 经典模拟真有效值电路的 5 级连续数字等价模型。
//
// 【直观类比 → 数学模型】
//   想象一台经典的模拟真有效值毫伏表：输入交流电先经过乘法器“平方”成脉动功率，
//   再用 RC 电容平滑出平均功率，接着开方回电压包络，最后经两级低通滤掉低频正弦的 2f 纹波，
//   驱动指针稳定摆动。
//   数字域每采样点 x[n]（线性瞬时幅值）依次经过 5 级流水线：
//     1. 瞬时平方：p[n] = x[n]²；
//     2. 一阶功率平滑（时间常数 τ_p = R_p·C，其中 R_p = 25 kΩ，慢档 C = 2 µF → 50 ms，快档 C = 1 µF → 25 ms）：
//          _power[n] = (1 - K_p)·_power[n-1] + K_p·x[n]²，K_p = Δt / τ_p（Δt = 1/Fs）；
//     3. 开方回幅度域：root[n] = √(_power[n])（单位回到了与 x[n] 相同的线性幅值）；
//     4. 二阶共轭极点低通平滑（DF2T 状态 _z1, _z2）：强力抑制低频信号的二倍频 2f 纹波；
//     5. 一阶后平滑（_post，τ_post ≈ 7.05 ms）并累加到报告平均器 _sum / _count。
//
// 【状态生命周期 —— 初学者最容易踩坑的核心点！】
//   - 跨帧永久保留的状态：_power、_z1、_z2、_post（模拟电路里的电容电压，Read() 绝不清零！）。
//   - 每报告期清零的状态：_sum、_count（仅用于求本报告周期内 _post 的算术平均值，Read() 时归零）。
//   因此：哪怕传入当前帧完全相同的 PCM，只要上一帧的电平不同，本帧 Read() 读数也会不同！
//
// 【推荐阅读顺序】
//   1. 先看 Process：直接看到 5 级流水线的 8 行核心公式。
//   2. 再看 Read：对比“哪些状态清零、哪些状态继续保留”。
//   3. 最后看 SetReadingRate：理解采样率 Fs 与读数率（<32 Hz 慢档 vs ≥32 Hz 快档）如何决定系数。
// ============================================================================
// 主电平和残余电平都要把一串采样变成随时间更新的幅度。本类只对交进来的波形做包络检波，各支路分别持有自己的实例，最后才由上层换算显示单位。
namespace ApxRemix.Core.Dsp;

/// <summary>
/// Scalar port of APxRT 10.0.0.17 RMS detector (10003670), including coefficient
/// generation (10010070/1000fbf0). Input is already conditioned PCM. This stage
/// returns linear RMS; AES17/dBFS conversion belongs to the following unit stage.
/// </summary>
public sealed class ApxRmsDetector
{
    // 【连续滤波状态（跨块、跨报告期永久保留）】
    //   _power：一阶平滑后的瞬时平均功率（无量纲幅值平方）；
    //   _z1, _z2：开方后二阶共轭极点滤波器的 DF2T 状态寄存器；
    //   _post：后级一阶平滑器的当前输出包络（线性 RMS 幅值）。
    // 【报告期累加器（每次调用 Read() 后清零）】
    //   _sum：本报告期内全部 _post 样本之和；_count：本报告期累计样本数。
    private double _power, _z1, _z2, _post, _sum;
    private int _count;
    private readonly int _sampleRate; // 采样率 Fs（Hz）
    // 由采样率 Fs 与快慢档计算出的滤波器系数（注意代码中 _powerA = K - 1，递推写成 -_powerA 即 1 - K）。
    private double _powerK, _powerA, _b0, _b1, _a1, _a2, _postK, _postA;

    // 这里建立数字检波器的时间常数。Fs（Hz）控制每个样本的步进量 Δt = 1/Fs，报告速率 readingsPerSecond（Hz）选择快慢参数组。
    public ApxRmsDetector(int sampleRate, double readingsPerSecond = 20)
    {
        _sampleRate = Math.Max(1000, sampleRate);
        SetReadingRate(readingsPerSecond);
    }

    // APxRT retunes the RMS coefficients at a reading-rate change while
    // retaining the detector's delays and accumulated report samples.
    // 【快慢档切换规则】读数率 < 32 Hz（如 4 Hz / 20 Hz）启用慢档（稳态纹波更低），
    // ≥ 32 Hz（如 50 Hz / 64 Hz）启用快档（建立更快）；切换只更新系数，不清空滤波记忆和累加器。
    internal void SetReadingRate(double readingsPerSecond)
    {
        double fs = _sampleRate;
        bool slow = readingsPerSecond < 32;
        // 对应真实硬件模拟 RMS 检波芯片外围的 RC 元件值（C 单位法拉 F，R 单位欧姆 Ω，f 单位 Hz）：
        double c = slow ? 2e-6 : 1e-6;
        double r = slow ? 27000 : 4000;
        double f = slow ? 37 : 95;
        // 由两个时间常数的和与积写出二阶特征方程，再求共轭极点，决定开方后平滑级的衰减和振荡。
        double inverseTauSum = 1 / (r * 4.7e-6) + 54.55537370430988;
        double inverseTauProduct = 1 / (r * 4.7e-6 * 3900 * 1e-6);
        double realPole = -inverseTauSum / 2;
        double imaginaryPole = Math.Sqrt(4 * inverseTauProduct - inverseTauSum * inverseTauSum) / 2;
        double inverseNormalization = 1 / (2 * Math.PI * f);
        double gain = (realPole * realPole + imaginaryPole * imaginaryPole) * inverseNormalization * inverseNormalization;
        // 1/fs 是每一步的秒数 Δt。这里 K = Δt/(R·C)，采样率提高一倍，每步吸收的新功率约减半，
        // 同一秒内却会更新两倍次数，从而保证物理响应时间（毫秒）与采样率无关！
        _powerK = (1 / (c * 25000)) * (1 / fs);
        _powerA = _powerK - 1;
        // 后级二阶平滑器的前向欧拉/离散极点系数（每步按 Δt = 1/fs 缩放）：
        double real = realPole * (1 / fs), imaginary = imaginaryPole * (1 / fs);
        double magnitudeSquared = real * real + imaginary * imaginary;
        _a1 = (1 + real) * -2;
        _a2 = 2 * real + 1 + magnitudeSquared;
        _b1 = magnitudeSquared - gain * 2;
        _b0 = gain;
        // 141.84397... = 1 / 0.00705 s，即后级一阶低通时间常数 τ_post ≈ 7.05 ms。
        _postK = (1 / fs) * 141.84397163120568;
        _postA = _postK - 1;
    }

    // 【核心推进方法】
    //   - 输入：samples 为已调理（去直流/滤波后）的单声道时域 PCM 样本（线性瞬时幅值，满幅正弦峰值 1.0）。
    //   - 行为：每点依次经历平方 → 一阶功率平滑 → 开方 → 二阶包络平滑 → 一阶后平滑，并累计到 _sum/_count。
    // 每点依次经历平方、平滑、开方和读数平滑。只要历史不同，同一包 PCM 也可能产生不同读数。
    /// <summary>Keep all filter states across blocks; only Read clears the report accumulator.</summary>
    public void Process(ReadOnlySpan<double> samples)
    {
        foreach (double x in samples)
        {
            // 把下两行合起来就是 P_new = (1 − K)·P_old + K·x²（因 -_powerA = 1 - _powerK）。正负半周都贡献功率。
            // 若输入突然变成零，旧功率仍按 (1 − K) 逐点指数衰减；开方后得到与输入幅值同单位的包络。
            double inputPower = x * x * _powerK;
            _power = _power * -_powerA + inputPower;
            double root = Math.Sqrt(_power);
            // 这段二阶滤波和随后的 _post 继续平滑包络。_sum 累计的是每个时刻已经平滑过的读数，
            // 因此仅拿当前帧求一次平方平均再开方，无法重建持续测量中的瞬态。
            double output = root * _b0 + _z1;
            _z1 = root * _b1 + _z2 - output * _a1;
            _z2 = output * -_a2 + root * _b0;
            _post = _post * -_postA + output * _postK;
            _sum += _post;
        }
        _count += samples.Length;
    }

    // 【报告结算入口】
    //   - 返回值：本次报告期内的平均线性 RMS 有效值（无量纲线性幅值；满幅 0 dBFS 正弦稳态读数为 1/√2 ≈ 0.70710678；
    //     本报告期内未喂入任何样本时返回 NaN）。
    //   - 【初学者易踩坑】转换 dBFS 时必须乘 √2 再取 20·log10(√2 · rms)，否则 0 dBFS 满幅正弦会被错读成 −3.01 dBFS！
    // 返回本次报告期间的平均检波输出。清空报告和与点数，滤波器状态继续传给下一报告。
    public double Read()
    {
        double rms = _count == 0 ? double.NaN : _sum / _count;
        // 这一帧已交给读者，清空计数和报告总和。_power、_z1、_z2、_post 继续工作，
        // 下一帧的第一个采样点会继承上一帧最后一个采样点留下的状态。
        _count = 0; _sum = 0;
        return rms;
    }
}

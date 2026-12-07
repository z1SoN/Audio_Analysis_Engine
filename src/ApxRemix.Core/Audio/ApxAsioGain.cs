// ============================================================================
// 《模块导读》ApxAsioGain.cs — ASIO 输出激励的 Q31 定点增益与直流偏置模型
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：ApxAsioSine（正弦波）、ApxAsioPatterns（方波）、ApxLoopbackOutputMixer（Chirp 扫频）。
//    - 下游：输出归一化样本（线性满幅 FS，范围 [-1.0, +1.0]），随后送入均衡器与 PCM 编码器。
//    - 解决的问题：复现 APx500（CoronaDown）ASIO 信号发生器的 32 位 Q31 定点缩放、直流偏置叠加
//      与 24 位防溢出余量限制，保证低电平与满幅附近的量化台阶与原版逐码对齐。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 可以把本结构想象成声卡输出前的“精密数字衰减器 + 直流偏置旋钮”，它先给波形留出一小段安全头顶
//      （Headroom），防止“交流峰值 + 直流偏置”顶到满幅发生削波或整数回绕。
//    - 数学上采用有符号 Q31 定点数（比例因子 2^31 = 2147483648）：
//        y = ( floor( (source * Gain) / 2^32 ) * 2 + Offset ) / 2^31
//      其中 source、Gain、Offset 均在 [-Maximum, +Maximum] 内，输出 y 为线性满幅标度（FS）。
//
// 3. 推荐阅读顺序：
//    FromLinear（线性幅度与直流转定点参数） -> Mix（单样本 Q31 乘加） -> PrepareChirp（扫频重定量化）。
// ============================================================================
namespace ApxRemix.Core.Audio;

// CoronaDown's ASIO generator settings use 24-bit headroom, even for a wider output port.
// 即使底层 ASIO 输出端口本身支持 32 位容器，原版发生器依然按 24 位余量上限约束增益与偏置之和。
// 本结构是无状态的不可变值类型（readonly record struct），每次按当前块配置临时构造，不跨帧保留历史。
// - Gain：交流幅度对应的 Q31 非负整数缩放系数（范围 [0, Maximum - |Offset|]）。
// - Offset：直流偏置对应的 Q31 有符号整数（范围 [-Maximum, +Maximum]）。
internal readonly record struct ApxAsioGain(int Gain, int Offset)
{
    // 24 位输出安全余量上限：比 int.MaxValue（2^31 - 1 = 2147483647）留出 388 码（约 0.99999982 FS），
    // 用于避免满幅正值在后续 24 位舍入或抖动（Dither）时溢出并回绕为最大负值。
    private const int Maximum = 2147483259;

    // 交流幅度为 0（静默态）时的输出直流电平（单位：线性 FS，满幅为 ±1.0）。
    public double Idle => Offset / 2147483648d;

    // 将线性峰值幅度与直流偏置转换为 Q31 定点增益对。
    // 参数：
    //   amplitude — 交流峰值幅度（线性 FS，1.0 对应 0 dBFS 正弦峰值，其 RMS = 1 / √2 ≈ 0.70710678）；
    //   dc        — 直流偏置（线性 FS，范围 [-1.0, +1.0]）。
    // 关键细节：先钳位直流 offset，再用剩余净空（Maximum - |offset|）钳位交流 gain，
    //          从而严格保证任意时刻 |交流峰值| + |直流偏置| <= Maximum，不产生削波。
    public static ApxAsioGain FromLinear(double amplitude, double dc)
    {
        int offset = (int)Math.Clamp(Math.Round(dc * int.MaxValue), -Maximum, Maximum);
        int gain = (int)Math.Clamp(Math.Round(amplitude * int.MaxValue), 0, Maximum - Math.Abs(offset));
        return new(gain, offset);
    }

    // 对单个 Q31 归一化基波样本执行定点缩放与直流叠加，输出线性 FS 浮点数。
    // 参数：source — 满幅原始波形字（Q31 有符号整数，范围 [-int.MaxValue, +int.MaxValue]）。
    // 公式拆解：
    //   1) (long)source * Gain：两个 Q31 数相乘得到 64 位 Q62 乘积（比例因子 2^62）；
    //   2) >> 32：右移 32 位保留高 32 位，变为 Q30（比例因子 2^30）；
    //   3) * 2：左移 1 位恢复为 Q31（最低位清零，等价于典型 DSP 的 32x32 高半字定标乘法）；
    //   4) + Offset 再 / 2^31：叠加直流偏置并还原为线性满幅 double。
    public double Mix(int source) => ((((long)source * Gain >> 32) * 2) + Offset) / 2147483648d;

    // 将预生成的浮点 Chirp（扫频）波形重新经过与实时发生器一致的 Q31 定点增益链路。
    // 参数：
    //   samples   — 已含幅度与直流的 Chirp 样本序列（线性 FS）；
    //   amplitude — 目标交流峰值（线性 FS）；
    //   dc        — 目标直流偏置（线性 FS）。
    // 为什么要先去直流再除幅度，然后又乘回去？
    //   因为浮点 Chirp 样本本身是连续高精度数值，经过 (samples[i] - dc) / amplitude 归一化到 [-1, 1]
    //   并送入 Mix() 后，能够精确复现硬件/原版 ASIO 发生器在 Q31 定点乘法中的舍入特性与余量钳位。
    public double[] PrepareChirp(double[] samples, double amplitude, double dc)
    {
        var mixed = new double[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            double normalized = amplitude > 0 ? Math.Clamp((samples[i] - dc) / amplitude, -1, 1) : 0;
            mixed[i] = Mix((int)Math.Round(normalized * int.MaxValue));
        }
        return mixed;
    }
}

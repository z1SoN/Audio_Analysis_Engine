// ============================================================================
// 《模块导读》ApxAsioPatterns.cs — ASIO 方波与逐比特数字测试图案发生器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：SignalGeneratorDsp（在 ASIO 输出路径中调度本发生器）与各 ASIO 引擎（传入输出端口位深）。
//    - 下游：输出线性满幅 double 序列（[-1.0, +1.0]），经 ApxLoopbackOutputMixer 打包进原生 ASIO 缓冲。
//    - 解决的问题：提供 ASIO 链路专用的方波（Square）以及 4 种逐比特（Bit-Exact）数字校验测试图案：
//      常量字（ConstantValue）、伪随机误码测试（BitTest LFSR）、游走 1（WalkingOnes）与游走 0（WalkingZeros）。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 如果把数字音频接口想象成一排 24 根并行传输“0/1 电平”的导线，WalkingOnes/Zeros 就像用探针
//      依次点亮每一根导线，排查有没有哪一位恒 0、恒 1 或相邻位短路；BitTest 则像发送一段确定的伪随机
//      “密码本”，接收端比对任意 1 比特翻转即可立刻报警。
//    - 所有内部字均在 32 位有符号 Q31 空间（比例因子 Q31 = 2^31）中按高位左对齐构造，
//      再除以 2^31 映射为 double，确保后续直接编码模式（direct = true）还原出完全相同的二进制位型。
//
// 3. 推荐阅读顺序：
//    状态字段与 Reset/SetOutputDepths -> Fill（按波形分派） -> FillWalking（游走位核心循环）。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

internal sealed class ApxAsioPatterns
{
    // Q31 满幅比例因子：2^31 = 2147483648。任意有符号 32 位整数 word 除以 Q31 即得 [-1.0, +1.0) 的线性 FS 值。
    private const double Q31 = 2147483648d;

    // ------------------------------------------------------------------------
    // 状态字段（全部跨音频回调块持久保留，保证波形与位序列在块边界处无缝连续）：
    // - _squareRemaining：当前方波半周期还剩多少样本（单位：samples）。归零时翻转极性并重载半周期。
    // - _squareWord     ：当前方波极性字（+int.MaxValue 或 -int.MaxValue）。Reset() 置为 +int.MaxValue，
    //                     首次进入循环时因 _squareRemaining == 0 先翻转，再输出。
    // - _crc            ：BitTest 模式的 32 位 Galois LFSR 移位寄存器状态，非零初值 -512（0xFFFFFE00）。
    // - _bit[]          ：各输出通道当前“游走位”的步进索引（跨块累加，按有效位宽取模循环）。
    // - _samplesInStep[]：各输出通道在当前位型上已保持的样本数（达到 SamplesPerStep 后推进到下一位）。
    // - _depth[]        ：各输出通道的有效位宽（单位：bit，默认 24）。反映硬件端口属性，由 SetOutputDepths 配置，
    //                     调用 Reset() 时刻意保留不重置，以免复位发生器时丢失当前打开声卡的位深信息。
    // ------------------------------------------------------------------------
    private int _squareRemaining;
    private int _squareWord = int.MaxValue;
    private int _crc = -512;
    private readonly int[] _bit = new int[SignalPathConfig.MaxAsioChannels];
    private readonly int[] _samplesInStep = new int[SignalPathConfig.MaxAsioChannels];
    private readonly int[] _depth = Enumerable.Repeat(24, SignalPathConfig.MaxAsioChannels).ToArray();

    // 复位全部时序状态（用于新开流、切换测试或重置发生器）。注意不清除硬件位深表 _depth。
    public void Reset()
    {
        _squareRemaining = 0;
        _squareWord = int.MaxValue;
        _crc = -512;
        Array.Clear(_bit);
        Array.Clear(_samplesInStep);
    }

    // 在 ASIO 开流握手获知各输出端口的原生样本格式后，写入每路输出的有效位深（1..32 bit）。
    // 若传入列表短于 MaxAsioChannels，剩余通道沿用最后一个已知位深，确保多通道游走位均有合法位宽。
    public void SetOutputDepths(params int[] depths)
    {
        if (depths is null || depths.Length == 0)
        {
            Array.Fill(_depth, 24);
            return;
        }
        int fallback = Math.Clamp(depths[^1], 1, 32);
        for (int i = 0; i < _depth.Length; i++)
            _depth[i] = i < depths.Length ? Math.Clamp(depths[i], 1, 32) : fallback;
    }

    // 为第 3 路及以上的扩展 ASIO 输出通道单独填充 WalkingOnes / WalkingZeros 图案。
    // （第 1、2 路由 Fill() 统一填充；超过 2 路时由引擎在编码循环中按逻辑槽号 channel 逐路调用本方法。）
    internal void FillWalkingChannel(Span<double> output, int channel, GeneratorConfig config)
    {
        bool enabled = config.IsEnabled && config.Channel1Enabled;
        bool ones = config.Waveform == GeneratorWaveform.WalkingOnes;
        int repeat = Math.Max(1, config.WaveSettings.SamplesPerStep);
        FillWalking(output, Math.Clamp(channel, 0, _depth.Length - 1), enabled, ones, repeat);
    }

    // 填充前两路（left / right）的一个 ASIO 缓冲块。
    // 参数：
    //   config — 当前块的发生器配置快照（频率 Hz、电平 dBFS、直流偏置 FS、图案设置）；
    //   rate   — 实际采样率 Fs（Hz）；
    //   left / right — 第 1、2 路输出缓冲（线性 FS，[-1.0, +1.0]），长度均为当前块帧数 N。
    // 初学者易踩坑提醒：
    //   1) 除 Square 经过 ApxAsioGain 缩放外，其余 3 种数字图案直接输出 Q31 原始整数位型，
    //      下游编码器必须配合 direct = true 跳过抖动（Dither）与舍入，否则 LSB 会被随机噪声破坏。
    //   2) 方波的半周期按整数样本截断（未做抗混叠带限处理），这是数字测试方波的标准定义，
    //      其最高频率受最小半周期 3 样本限制（f_max = Fs / 6），最低频率受 10800 样本限制（f_min = Fs / 21600）。
    public void Fill(GeneratorConfig config, int rate, Span<double> left, Span<double> right)
    {
        bool leftEnabled = config.IsEnabled && config.Channel1Enabled;
        bool rightEnabled = config.IsEnabled && config.Channel2Enabled;
        var settings = config.WaveSettings;
        switch (config.Waveform)
        {
            case GeneratorWaveform.Square:
                // 方波半周期样本数 = floor(Fs / (2 * f))，钳位到 [3, 10800] samples。
                double frequency = config.FrequencyHz;
                int halfPeriod = frequency > 0 ? (int)Math.Clamp(rate / (2 * frequency), 3, 10800) : 10800;
                double secondDc = config.LinkChannelLevels ? config.DcOffsetFs : config.Channel2DcOffsetFs ?? config.DcOffsetFs;
                // 电平（dBFS）转换为线性峰值幅度：A = 10^(LevelDbfs / 20)，再交由 Q31 定点增益器叠加直流偏置。
                var gain1 = ApxAsioGain.FromLinear(Math.Pow(10, config.LevelDbfs / 20), config.DcOffsetFs);
                var gain2 = ApxAsioGain.FromLinear(Math.Pow(10, config.EffectiveChannel2LevelDbfs / 20), secondDc);
                for (int i = 0; i < left.Length; i++)
                {
                    if (_squareRemaining == 0)
                    {
                        _squareWord = -_squareWord;
                        _squareRemaining = halfPeriod;
                    }
                    left[i] = leftEnabled ? gain1.Mix(_squareWord) : 0;
                    right[i] = rightEnabled ? gain2.Mix(_squareWord) : 0;
                    _squareRemaining--;
                }
                break;
            case GeneratorWaveform.ConstantValue:
                // 常量数字字：直接将 32 位整数字映射到 [-1.0, +1.0)，用于直流/静态码字直通验证。
                left.Fill(leftEnabled ? settings.ConstantCh1 / Q31 : 0);
                int constant2 = settings.TrackConstant ? settings.ConstantCh1 : settings.ConstantCh2;
                right.Fill(rightEnabled ? constant2 / Q31 : 0);
                break;
            case GeneratorWaveform.BitTest:
                // 24 位 Galois LFSR（线性反馈移位寄存器）伪随机序列，左对齐放置在 32 位字的高 24 位：
                //   - 多项式掩码 0x8C76EF00u 的低 8 位恒为 0，初值 -512（0xFFFFFE00）低 9 位也为 0，
                //     因此每次左移并按最高位（_crc < 0）异或掩码后，低 8 位始终保持为 0，刚好匹配 24 位数字链路。
                //   - 若发生异常全 0 状态则重新注入种子 -512，防止 LFSR 陷入全 0 死锁。
                for (int i = 0; i < left.Length; i++)
                {
                    _crc = unchecked((_crc << 1) ^ (_crc < 0 ? (int)0x8C76EF00u : 0));
                    if (_crc == 0) _crc = -512;
                    double value = _crc / Q31;
                    left[i] = leftEnabled ? value : 0;
                    right[i] = rightEnabled ? value : 0;
                }
                break;
            case GeneratorWaveform.WalkingOnes:
            case GeneratorWaveform.WalkingZeros:
                bool ones = config.Waveform == GeneratorWaveform.WalkingOnes;
                int repeat = Math.Max(1, settings.SamplesPerStep);
                FillWalking(left, 0, leftEnabled, ones, repeat);
                FillWalking(right, 1, rightEnabled, ones, repeat);
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(config), config.Waveform, "Expected an ASIO square or digital pattern.");
        }
    }

    // 游走 1 / 游走 0 生成核心：
    //   1) 在有效位宽 width（如 24 位）内，将单个比特 1 从 LSB（bit 0）逐次左移到 MSB（bit width-1），
    //      每个位置持续输出 repeat 个样本后再步进到下一位；
    //   2) WalkingOnes 直接取 bit，WalkingZeros 按位取反 ~bit（仅该位为 0，其余有效位全为 1）；
    //   3) 通过 << (32 - width) 将有效位左对齐到 32 位 Q31 字的高端，使后续编码器按通道位宽右移后精准落位。
    private void FillWalking(Span<double> output, int channel, bool enabled, bool ones, int repeat)
    {
        int width = _depth[channel];
        for (int i = 0; i < output.Length; i++)
        {
            if (_samplesInStep[channel] >= repeat)
            {
                _samplesInStep[channel] = 0;
                _bit[channel] = unchecked(_bit[channel] + 1);
            }
            int bit = 1 << (_bit[channel] % width);
            int word = (ones ? bit : ~bit) << (32 - width);
            output[i] = enabled ? word / Q31 : 0;
            _samplesInStep[channel]++;
        }
    }
}

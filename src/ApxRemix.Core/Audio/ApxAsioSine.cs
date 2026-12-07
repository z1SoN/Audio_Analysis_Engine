// ============================================================================
// 《模块导读》ApxAsioSine.cs — 32 位无符号相位累加器与四分之一波折叠定点正弦振荡器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：SignalGeneratorDsp（在 ASIO 输出路径中生成 Sine / SineVarPhase 激励）。
//    - 下游：通过 ApxAsioGain.Mix 施加幅度与直流偏置，输出线性 FS double 样本送入 ASIO 驱动。
//    - 解决的问题：精确复现 APx500 原版 SineGen / Snapshot_SineAlgorithm 的无符号 32 位定点数控振荡器
//      （NCO）与多项式正弦近似，保证跨回调相位连续、无爆音，且频谱杂散与原版一致。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 可以把 32 位无符号整数 _phase 想象成一块一圈有 2^32 个刻度的精密时钟表盘：每经过一个采样点，
//      指针就前进 step 格；走满一整圈自动利用无符号整数溢出归零（mod 2^32），天然实现 2π 周期缠绕，
//      绝不产生浮点累加误差。
//    - 数学映射：
//        数字角频率 ω = 2π·f / Fs（rad/sample）
//        相位步进   step = round( min(0.499, f / Fs) · 2^32 )，对应 Δφ = 2π · step / 2^32
//        第 n 样本  θ[n] = 2π · (_phase + n · step + channelOffset) / 2^32
//      求 sin(θ) 时利用正弦函数的半波反对称与四分之一波镜面对称，把任意角度折叠到 [0, π/2]，
//      再以全无符号 32×32 高半字乘法（Horner 嵌套多项式）求值，完全不依赖浮点 Math.Sin。
//
// 3. 推荐阅读顺序：
//    _phase 状态字段 -> Fill（步进、通道相位差与静音空转逻辑） -> Word（四分之一波折叠与多项式逼近）。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

// SineGen fills unsigned phase words, then Snapshot_SineAlgorithm evaluates a
// folded quarter wave with unsigned high-half products. Phase persists across callbacks.
internal sealed class ApxAsioSine
{
    // 32 位无符号相位累加器（范围 [0, 2^32 - 1]，对应相位角 [0, 2π) rad）。
    // 生命周期：跨所有 ASIO 音频回调块持久保留，保证连续正弦波无相位跳变；仅在 Reset() 时清零。
    private uint _phase;

    // 将相位累加器复位到 0 rad（用于重启音频流或新测量归零）。
    public void Reset() => _phase = 0;

    // 按当前配置填充一帧块（长度 N = left.Length）的双声道正弦波（输出单位：线性 FS，峰值 1.0 = 0 dBFS）。
    // 参数：
    //   config — 发生器配置（频率 Hz、通道电平 dBFS、直流偏置 FS、通道 2 相位偏移 deg 与反相开关）；
    //   rate   — 实际采样率 Fs（Hz）；
    //   left / right — 通道 1、通道 2 输出缓冲（线性 FS）。
    // 初学者易踩坑提醒：
    //   当 config.IsEnabled == false（发生器关闭/静音）时，代码清空输出后仍然按 left.Length * step 推进了 _phase！
    //   这模拟了“内部振荡器自由运转、仅切断输出继电器”的硬件行为，重新开启输出时不会强行归零相位。
    public void Fill(GeneratorConfig config, int rate, Span<double> left, Span<double> right)
    {
        // 频率上限钳位在 0.499 * Fs（严格低于奈奎斯特频率 Fs/2），并保证最小步进 >= 1 避免相位停滞。
        uint step = (uint)Math.Max(1, Math.Floor(Math.Min(.499, config.FrequencyHz / rate) * 4294967296d + .5));
        // 通道相位偏移：角度（deg）换算为 32 位无符号圆周刻度（360° 对应 2^32）。
        uint offset = unchecked((uint)(long)(config.Channel2PhaseOffsetDeg / 360d * 4294967296d));
        bool selectPhase = config.Waveform == GeneratorWaveform.SineVarPhase;
        uint leftOffset = selectPhase && config.WaveSettings.PhaseCh1 == GeneratedSignal.B ? offset : 0;
        uint rightOffset = !selectPhase || config.WaveSettings.PhaseCh2 == GeneratedSignal.B ? offset : 0;
        // 通道 2 反相：相位加 0x80000000u（即半圈 = 180° = π rad），比波形取负更能精确复现原版相位行为。
        if (config.InvertChannel2) rightOffset = unchecked(rightOffset + 0x80000000u);
        // 将 dBFS 电平转换为线性正弦峰值幅度（A = 10^(LevelDbfs / 20)，0 dBFS -> 峰值 1.0，RMS = 1/√2）。
        var first = ApxAsioGain.FromLinear(Math.Pow(10, config.LevelDbfs / 20), config.DcOffsetFs);
        double secondDc = config.LinkChannelLevels ? config.DcOffsetFs : config.Channel2DcOffsetFs ?? config.DcOffsetFs;
        var second = ApxAsioGain.FromLinear(Math.Pow(10, config.EffectiveChannel2LevelDbfs / 20), secondDc);
        if (!config.IsEnabled)
        {
            left.Clear();
            right.Clear();
            // 静音期间继续按块长推进自由运转的相位累加器。
            _phase = unchecked(_phase + (uint)left.Length * step);
            return;
        }
        for (int i = 0; i < left.Length; i++, _phase = unchecked(_phase + step))
        {
            int sample = Word(unchecked(_phase + leftOffset));
            left[i] = config.Channel1Enabled ? first.Mix(sample) : 0;
            // 若两通道相位偏移完全相同，直接复用已算好的 Q31 基波字 sample，省去一次多项式求值。
            right[i] = config.Channel2Enabled ? second.Mix(rightOffset == leftOffset ? sample : Word(unchecked(_phase + rightOffset))) : 0;
        }
    }

    // 无符号 Q32 定点乘法：计算 (a * b) / 2^32，返回 64 位乘积的高 32 位。
    private static uint High(uint a, uint b) => (uint)(((ulong)a * b) >> 32);

    // 定点正弦核心：将 32 位无符号相位字 phase ∈ [0, 2^32) 映射为 Q31 有符号正弦字（范围 [-int.MaxValue, +int.MaxValue]）。
    // 数学折叠步骤：
    //   1) 象限与符号分离：phase 最高位（即 (int)phase < 0）决定 sin(θ) 的正负号（[0, π) 为正，[π, 2π) 为负）；
    //   2) 四分之一波对称折叠：左移 1 位丢弃符号位得到 doubled = (int)(phase << 1)，
    //      其在 [0, π/2) 为正、[π/2, π) 恰好溢出成负数 [-2^31, 0)；取绝对值 folded = |doubled| 后，
    //      便自动利用 sin(π - α) = sin(α) 将整个圆周折叠到第一象限 [0, π/2]（范围 [0, 2^31]）；
    //   3) 归一化自变量 x = folded << 1，把 α ∈ [0, π/2) 映射到 u = x / 2^32 ∈ [0, 1)。
    internal static int Word(uint phase)
    {
        int doubled = unchecked((int)(phase << 1));
        uint folded = (uint)Math.Abs((long)doubled);
        uint x = folded << 1;
        uint magnitude;
        if (folded > 2135663502u)
        {
            // 波峰邻域分支（α 极接近 π/2，此时 x 接近 2^32，容易在主多项式处发生精度退化或溢出）：
            // 利用 sin(π/2 - ε) ≈ 1 - (π/2)^2 * (ε_norm)^2 / 2 做二次泰勒逼近。
            // 其中 distance = 0 - x 表示到 π/2 的无符号距离，系数 2649351758 ≈ (π^2 / 16) * 2^32。
            uint distance = unchecked(0u - x);
            magnitude = int.MaxValue - High(High(distance, distance), 2649351758u);
        }
        else
        {
            // 主区间分支：以 Horner（秦九韶）嵌套形式计算奇多项式 sin((π/2)·u) ≈ u · P(u^2)，
            // 全部采用无符号高 32 位定点乘法，系数由 APx500 原版最优逼近多项式定标得到。
            uint squared = High(x, x);
            uint coefficient = 0x80000000u - High(squared, 45815754u);
            coefficient = 0x80000000u - High(High(coefficient, squared), 146984872u);
            coefficient = 0x80000000u - High(High(coefficient, squared), 252312122u);
            coefficient = 0x80000000u - High(High(coefficient, squared), 529870097u);
            coefficient = unchecked((uint)-921707871) - High(High(coefficient, squared), 2774394653u);
            magnitude = High(coefficient, x);
        }
        // 恢复原相位的半波正负号。
        return (int)phase < 0 ? -(int)magnitude : (int)magnitude;
    }
}

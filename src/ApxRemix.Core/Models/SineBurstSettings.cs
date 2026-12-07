// ============================================================================
// 《模块导读》SineBurstSettings.cs —— 正弦突发信号（Sine Burst / CEA-2006）时序参数
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：GeneratorConfig.Burst（当发生器波形选为 GeneratorWaveform.SineBurst 时生效）。
//    - 下游：SignalGenerator 实时波形合成器，以及 CEA-2006 动态峰值功率（MaxOutputBurst）测量。
//    - 解决的问题：把“高电平突发段多长、低电平静默/衰减段多长、低电平段压低多少 dB”
//      统一换算成发生器逐样本推进所需的采样点长度（samples）。
//
// 2. 直观类比 → 数学模型（具象消退）：
//    连续满功率正弦波容易把扬声器音圈或功放电源烤热，而真实音乐是“一阵强、一阵弱”的脉冲。
//    正弦突发信号周期性发射“高电平正弦脉冲（时长 High）+ 低电平/静音间歇（时长 Interval - High）”，
//    既测试功放的瞬态峰值输出能力，又控制平均发热功率（占空比 = High / Interval）。
//
// 3. 推荐阅读顺序：
//    先看 BurstLengthUnit（按周期 vs 按秒），再看 SampleLengths() 如何把这两种单位统一折算为样本数。
// ============================================================================
namespace ApxRemix.Core.Models;

// 突发脉冲持续时间的计量单位：
// - Cycles：按正弦波周期数指定（优点：无论频率高低，始终在整数周期边界切换，天然减少过零咔嗒声）；
// - Seconds：按绝对物理秒数指定（优点：不随频率变化，固定控制脉冲热持续时间）。
public enum BurstLengthUnit { Cycles, Seconds }

// 正弦突发波形参数契约（不可变 record）：
// - Unit：决定生效的是 (HighCycles, IntervalCycles) 还是 (HighSeconds, IntervalSeconds)；
// - HighCycles / IntervalCycles：高电平脉冲周期数与整个重复周期数（默认 10 / 40 周期，即 25% 占空比）；
// - HighSeconds / IntervalSeconds：高电平脉冲时长与重复周期时长（单位 s，默认 10 ms / 40 ms）；
// - LowMuted：为 true 时，低电平间歇段幅度严格为 0（完全静音）；
// - LowDb：当 LowMuted = false 时，低电平间歇段相对高电平段的衰减量（单位 dB，默认 -40 dB，线性倍数 = 10^(LowDb/20) = 0.01）。
public sealed record SineBurstSettings
{
    public BurstLengthUnit Unit { get; init; }
    public int HighCycles { get; init; } = 10;
    public int IntervalCycles { get; init; } = 40;
    public double HighSeconds { get; init; } = .01;
    public double IntervalSeconds { get; init; } = .04;
    public bool LowMuted { get; init; } = true;
    public double LowDb { get; init; } = -40;

    // 将配置的高电平段长度与总重复间隔统一换算为浮点采样点数 (High, Interval)（单位 samples）：
    // 参数：
    //   - rate：当前采样率 Fs（单位 Hz）；
    //   - phaseStep：当前发生器数字角频率 ω = 2π · f / Fs（单位 rad/sample），即每前进 1 个样本相位增加的弧度。
    // 注意返回 double 而非 int：当采样率与频率不是整数倍关系时（如 Fs=48000 Hz, f=1000.3 Hz），
    // 保留小数样本长度可避免长期累加产生周期漂移。
    public (double High, double Interval) SampleLengths(int rate,double phaseStep)
    {
        // 若以秒指定，乘 Fs 得到持续点数。总间隔至少比高电平段多一个样本，才能为低电平段留出位置。
        if (Unit == BurstLengthUnit.Seconds)
        {
            // 按秒换算：高电平段点数 = HighSeconds × Fs（至少 1 点）；总间隔至少比高电平段多 1 点，留出低电平段。
            double high = Math.Max(1,HighSeconds*rate);
            return (high,Math.Max(high+1,IntervalSeconds*rate));
        }
        // 每点推进 phaseStep 弧度，2π/phaseStep 就是一周期的样本数，乘周期数即可得到高电平段和重复间隔。
        // 按周期换算：每周期样本数 = 2π / ω = Fs / f；上限 2^24-2 / 2^24-1 防溢出，并保证 IntervalCycles > HighCycles。
        double samplesPerCycle = 2*Math.PI / phaseStep;
        int cycles = Math.Clamp(HighCycles,1,16777214);
        return (cycles*samplesPerCycle, Math.Clamp(IntervalCycles,cycles+1,16777215)*samplesPerCycle);
    }
}

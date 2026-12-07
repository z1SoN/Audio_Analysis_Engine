// ============================================================================
// 《模块导读》StereoSweepDrive.cs —— 立体声扫频激励发生器与跨采样率重采样器
// ============================================================================
// 【在内核中的定位】
// - 上游：连续扫频（LogChirp / ApChirp）与 Fast Sweep 的播放/仿真引擎（如
//   ContinuousSweepAnalyzer.SimulateStereoSweep 及实时双声道扫频流程）。
// - 下游：DAC 输出缓冲以及接收端的反卷积/锁相分析参考波形 Reference(ch2)。
// - 解决的核心问题：
//   1. 双声道驱动联动：当右声道跟踪左声道（TrackFirst）时共用电平与直流偏置，
//      否则各自独立；当只启用单声道激励时，另一声道虽发静音，但分析器仍需以唯一
//      发声的声道作为分母参考（否则除以静音会炸成无穷大）；
//   2. 激励 EQ（绝对/相对）与直流偏置叠加，以及合并后的数字满幅（±1.0 FS）防削顶校验；
//   3. 跨采样率参考重建（AtSampleRate）：当 DAC 播放采样率与 ADC 采集采样率不同时，
//      不能在 ADC 采样率下“重新生成”一次 Fast Sweep（会改变各频点的整数周期边界），
//      而必须对实际送往 DAC 的波形做带限 sinc 重采样，忠实还原模拟域发出的真实激励。
//
// 【直观类比 -> 数学模型】
// AtSampleRate 就像把 DAC 还原出的连续模拟波形，重新用 ADC 的节拍尺（Fs_target）去量取。
// 根据香农采样定理，离散序列 x[m] 在任意非整数位置 t（以源采样点为单位）的值等于：
//     x_interp(t) = Σ_k x[k] · sinc(cutoff · (t - k)) · w_Blackman(t - k)
// 其中 cutoff = min(1, Fs_target / Fs_source) 在降采样时充当抗混叠低通截止比，
// w_Blackman 截断无限长 sinc 核为有限 2·radius 抽头，且对每个小数相位做权重归一化以保
// 证直流增益恒为 1.0。利用最大公约数 gcd(Fs_source, Fs_target) 缓存多相滤波核表，
// 避免了逐样本重复计算三角函数。
//
// 【推荐阅读顺序】
// 先看记录声明与 Reference(ch2) 的单路回退逻辑，再看 Generate（EQ/直流/共享数组优化），
// 最后细读 AtSampleRate 的多相 Blackman-sinc 重采样算法。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// 封装立体声扫频激励波形及其声道使能状态。
/// <paramref name="Left"/> 与 <paramref name="Right"/> 为线性数字满幅标度（峰值范围 [-1.0, +1.0] FS）；
/// 当左右声道参数完全一致时，两者可指向同一底层数组以节省内存。
/// </summary>
public sealed record StereoSweepDrive(double[] Left,double[] Right,bool LeftEnabled,bool RightEnabled)
{
    // With a single driven output, both inputs are referenced to that output.
    // 【为什么单路激励时另一路也要回退到发声声道？】
    // 例如做串扰测试（只驱动 Ch1、关断 Ch2）或单声道功放分路测试时，未驱动声道数组全为 0。
    // 反卷积 H(f) = Y(f)/X(f) 绝不能把全零数组当分母 X(f)，因此优先选目标通道，若该通道未启用则自动回退到唯一有效激励。
    public double[] Reference(bool ch2) => (ch2 && RightEnabled || !LeftEnabled) ? Right : Left;

    // Reconstruct the samples actually sent to the DAC on the ADC clock. Independently
    // regenerating a Fast Sweep at another rate can move its integer-cycle boundaries.
    /// <summary>
    /// 使用多相 Blackman 加窗 sinc 插值，将源采样率 <paramref name="sourceRate"/>（Hz）下的双声道激励
    /// 同步重采样到目标采样率 <paramref name="targetRate"/>（Hz），严格保持两声道间的相对时序与波形边界。
    /// </summary>
    public StereoSweepDrive AtSampleRate(int sourceRate,int targetRate)
    {
        if (sourceRate <= 0 || targetRate <= 0) throw new ArgumentOutOfRangeException(nameof(sourceRate));
        if (sourceRate == targetRate) return this;
        int count = checked((int)Math.Round(Left.Length * (double)targetRate / sourceRate));
        var left = new double[count];
        // 若原左右声道共享同一引用，输出同样共享数组，减少一半卷积运算量
        var right = ReferenceEquals(Left,Right) ? left : new double[count];

        // 【抗混叠截止频率与核半径】
        // - 升采样（targetRate > sourceRate）：cutoff = 1.0，只需保留源信号完整带宽，半径 32 抽头；
        // - 降采样（targetRate < sourceRate）：cutoff = targetRate / sourceRate < 1.0，
        //   把理想 sinc 主瓣拉宽 1/cutoff 倍形成抗混叠低通，同时半径按 32/cutoff 等比拉长以维持旁瓣抑制。
        double cutoff = Math.Min(1.0,(double)targetRate/sourceRate);
        int radius = (int)Math.Ceiling(32/cutoff);

        // 用欧几里得算法求 gcd(sourceRate, targetRate)，确定有理数重采样周期内的精确小数相位数
        int divisor=sourceRate, remainder=targetRate;
        while (remainder != 0) (divisor,remainder) = (remainder,divisor%remainder);
        // 相位数取约分后目标端的分子（例如 44100 -> 48000 为 160 档）；
        // 若两采样率互质导致档位过多，则量化上限为 4096 档以控制核表内存占用。
        int phaseCount=Math.Min(4096,targetRate/divisor);
        bool separateRight=RightEnabled && !ReferenceEquals(left,right);
        var phases = new Dictionary<int,double[]>();
        for (int i=0;i<count;i++)
        {
            // 目标第 i 点对应源域的连续位置 t = i * sourceRate / targetRate = center + frac。
            // 用 64 位整数做分子可防止长扫频（数百万样本）乘以采样率时溢出 32 位 int。
            long position = (long)i*sourceRate;
            int center = (int)(position/targetRate);
            int phase = (int)((position%targetRate)*phaseCount/targetRate);
            // 同一小数相位的截窗 sinc 插值权重可按字典缓存复用。总权重归一为 1，保证恒定直流输入通过后不变。
            if (!phases.TryGetValue(phase,out var taps))
            {
                taps = new double[2*radius];
                double sum=0;
                for (int j=0;j<taps.Length;j++)
                {
                    // distance 为源抽头索引相对连续插值点 t 的距离（单位：source samples）
                    double distance = j-radius+1-phase/(double)phaseCount;
                    double angle = Math.PI*distance;
                    // 标准 3 项 Blackman 窗：0.42 + 0.5·cos(πd/R) + 0.08·cos(2πd/R)，旁瓣低于 -58 dB
                    double window = .42+.5*Math.Cos(angle/radius)+.08*Math.Cos(2*angle/radius);
                    // 当 angle -> 0 时 sin(cutoff·angle)/angle 的极限为 cutoff（避免 0/0）
                    taps[j] = window*(Math.Abs(angle)<1e-12 ? cutoff : Math.Sin(angle*cutoff)/angle);
                    sum+=taps[j];
                }
                for (int j=0;j<taps.Length;j++) taps[j]/=sum;
                phases.Add(phase,taps);
            }
            int start = center-radius+1;
            int first = Math.Max(0,-start), end = Math.Min(taps.Length,Left.Length-start);
            // 两路沿相同输入时间位置、使用同一套 taps 卷积，严格保持通道间原有的相对相位与延迟。
            double a=0,b=0;
            for (int j=first;j<end;j++)
            {
                if (LeftEnabled) a += Left[start+j]*taps[j];
                if (separateRight) b += Right[start+j]*taps[j];
            }
            left[i]=a;
            if (separateRight) right[i]=b;
        }
        return new(left,right,LeftEnabled,RightEnabled);
    }

    /// <summary>
    /// 按连续扫频配置 <paramref name="cfg"/> 与采样率 <paramref name="rate"/>（Hz）生成双声道激励波形，
    /// 支持通道跟踪（TrackFirst）、绝对/相对频率 EQ 表与直流偏置叠加，并在叠加后执行 ±1.0 FS 削顶校验。
    /// </summary>
    public static StereoSweepDrive Generate(ContinuousSweepConfig cfg,int rate,bool leftEnabled=true,bool rightEnabled=true)
    {
        if (!leftEnabled && !rightEnabled) throw new ArgumentException("Enable at least one sweep output.");
        var settings = cfg.Channels;
        var table = settings.EqTable;
        if (settings.EqMode != SweepGeneratorEqMode.None && !FrequencyGainTable.ValidTable(table))
            throw new ArgumentException("Sweep EQ needs an ordered frequency and gain table.");
        // 先解开左右通道的 TrackFirst 联动关系，确定 Ch2 实际电平（dBFS）与直流偏置（线性 FS）。
        double rightLevel = settings.TrackFirst ? cfg.LevelDbfs : settings.LevelCh2Dbfs;
        double rightDc = settings.TrackFirst ? settings.DcCh1 : settings.DcCh2;
        double[] GenerateChannel(double level,double dc)
        {
            if (!double.IsFinite(level) || !double.IsFinite(dc) || Math.Abs(dc) > 1)
                throw new ArgumentException("Invalid sweep level or DC offset.");
            var channel = cfg.Clone();
            channel.LevelDbfs = level;
            double[] samples;
            if (settings.EqMode == SweepGeneratorEqMode.None) samples = ContinuousSweepAnalyzer.GenerateExcitationChirp(channel,rate);
            else
            {
                // 【绝对 EQ vs 相对 EQ】
                // - Absolute：EQ 表里的 dB 数值直接就是该频率的绝对电平（dBFS），忽略主电平滑块 level；
                // - Relative：在主设定电平 level（dBFS）基础上叠加 EQ 表的相对增益（dB）；
                // 最终换算为线性正弦峰值幅度（1.0 对应 0 dBFS）。
                double BaseAt(double hz) => SignalGeneratorDsp.DbfsToLinearPeak(
                    (settings.EqMode == SweepGeneratorEqMode.Absolute ? 0 : level) + FrequencyGainTable.GainAtHz(table!,hz));

                // 【离散 Fast Sweep 与连续 Chirp 施加 EQ 的方式不同】
                // - Fast Sweep：每个微步都是恒定频率，直接把频率数组映射成逐点幅值数组交给生成器；
                // - 连续 Chirp（LogChirp / ApChirp）：先以 0 dBFS 生成单位包络载波，再按指数扫频律
                //   f[i] = f_0 · exp(i · ln(f_stop/f_start) / (T · Fs)) 逐样本递推瞬时频率并乘以 EQ 幅值。
                if (cfg.ChirpType == ContinuousChirpType.FastSweep)
                {
                    var plan = BenchFastSweep.Plan(channel,rate);
                    samples = FastSweepGenerator.Generate(plan with { Amplitudes = Array.ConvertAll(plan.FrequenciesHz,BaseAt) }).Samples;
                }
                else
                {
                    channel.LevelDbfs = 0;
                    samples = ContinuousSweepAnalyzer.GenerateExcitationChirp(channel,rate);
                    double duration = Math.Clamp(cfg.DurationSeconds,0.1,15);
                    bool ap = cfg.ChirpType == ContinuousChirpType.ApChirp;
                    double start = Math.Clamp(cfg.StartFrequencyHz,5,rate*.40);
                    double stop = Math.Max(start+10,ContinuousSweepAnalyzer.CheckStopFrequency(cfg.StopFrequencyHz,rate));
                    stop = ap ? Math.Min(rate*.49, stop*1.05) : ContinuousSweepAnalyzer.LogChirpEndFrequency(start, stop, rate);
                    // logRate = 1 / L = ln(stop/start) / T（单位：Neper/s）；ApChirp 从负时间 t0 起步
                    double logRate = Math.Log(stop/start)/duration;
                    double hz = start * Math.Exp(logRate * (ap ? -Math.Min(.05,duration*.1) : 0));
                    double step = Math.Exp(logRate/rate);
                    for (int i=0; i<samples.Length; i++, hz*=step) samples[i] *= BaseAt(hz);
                }
            }
            // 【初学者易错点：交流峰值 + 直流偏置的联合削顶】
            // 即使交流扫频只有 -6 dBFS（峰值 0.5），如果叠加了 +0.6 FS 的直流偏置，正半周峰值
            // 会达到 +1.1 FS 超出 DAC 数字满幅！因此必须在叠加 dc 后逐点检查 |sample| <= 1.0。
            for (int i=0; i<samples.Length; i++)
            {
                samples[i] += dc;
                if (!double.IsFinite(samples[i]) || Math.Abs(samples[i]) > 1.00000001)
                    throw new ArgumentException("Sweep level, EQ and DC offset exceed digital full scale.");
            }
            return samples;
        }
        double[]? left = leftEnabled ? GenerateChannel(cfg.LevelDbfs,settings.DcCh1) : null;
        // 左右声道电平与直流偏置完全一致时直接复用 left 数组，避免重复生成数百万样本
        double[]? right = !rightEnabled ? null : left != null && rightLevel == cfg.LevelDbfs && rightDc == settings.DcCh1
            ? left : GenerateChannel(rightLevel,rightDc);
        return new(left ?? new double[right!.Length], right ?? new double[left!.Length], leftEnabled,rightEnabled);
    }

}

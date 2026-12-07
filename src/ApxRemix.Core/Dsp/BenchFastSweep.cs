// ============================================================================
// 《模块导读》BenchFastSweep.cs —— Fast Sweep 业务编排与逐切片单音提取引擎
// ============================================================================
// 【在内核中的定位】
// - 上游：ContinuousSweepAnalyzer.AnalyzeDeconvolution（当 ChirpType == FastSweep 时，
//   先由反卷积求得整通道延迟 delay 与脉冲响应 impulse，再交由本模块的 Analyze 覆盖
//   幅频/相位/失真曲线），以及 StereoSweepDrive.Generate / WithTableBand。
// - 下游：调用 FastSweepGenerator 规划与切片、AudioMetricsAnalyzer.ExtractSingleToneLockIn
//   提取精准单音幅相、SequenceToneMeasurement.AnalyzeFastSweepSlice 提取 THD / THD+N / H2..H20，
//   最终拼装回统一的 ContinuousSweepResult 输出给 UI 与导出层。
// - 解决的核心问题：FastSweepGenerator 只负责“造波形和算时间窗”，不关心物理电压标定、
//   参考文件前导静音对齐、相位展开或失真提取。本模块把“离散多音切片 -> 单音锁相 +
//   Sequence 单音失真分析 -> 统一扫频结果”的整条分析链路完整衔接起来。
//
// 【直观类比 -> 数学模型】
// 想象我们录下了一段包含 50 个音符的 Fast Sweep 音频，就像一盘按秒表录好的磁带：
// 1. 先对齐起点：比较实际参考波形与理论生成波形首次越过峰值 0.1% 的位置差 origin，
//    消除外部参考文件自带的前导静音；再加上反卷积测得的系统延时 delay，就精准定位到了
//    录音里每个音符的稳态区 [origin + slice.Start + delay, +slice.Count)；
// 2. 逐片做锁相检波（Lock-in）：把每个频点的参考切片 source 与响应切片 measured 分别与
//    该点频率 f 的正交载波做内积，得到：
//      * 物理电压增益 Gain(f) = L_out(dBFS) - L_in(dBFS) + 20·log10(V_in_FS / V_out_FS)
//      * 扣除整采样延迟后的残余相位 Δφ(f) = φ_out(f) - φ_in(f)，沿频率轴逐点展开避免 ±180° 跳变，
//        最后视 PhaseMode 决定是否把传播延时相位斜率 -360°·f·delay/Fs 还原回去；
// 3. 逐片提取失真：将主切片 measured 与失真专用窗 samples 交给 SequenceToneMeasurement，
//    THD+N 严格采纳失真专用窗，各次谐波在两组窗中取总谐波幅度和更小（泄漏更低）的一组。
//
// 【推荐阅读顺序】
// 先看 Plan（如何将配置展开成 2–512 个频点的排程），再顺着 Analyze 的主循环逐段阅读：
// 起点对齐 -> 锁相幅相与参考匹配校验 -> 失真专用切片分析 -> 1 kHz 相对电平归一化。
// ============================================================================
using ApxRemix.Core.Models;
using ApxRemix.Core.Storage;

namespace ApxRemix.Core.Dsp;

public static class BenchFastSweep
{
    /// <summary>
    /// 当 Fast Sweep 使用自定义频点表（<see cref="SweepSpacingMode.CustomTable"/>）时，
    /// 将配置的起止分析频带同步更新为自定义表的最小/最大频率，避免下游在未激励频段请求增益。
    /// </summary>
    public static ContinuousSweepConfig WithTableBand(ContinuousSweepConfig cfg, int rate)
    {
        // 自定义频点表决定实际激励范围，分析频带也须按表的两端更新；否则会在没有发声的频率要求增益。
        if (cfg.ChirpType != ContinuousChirpType.FastSweep || cfg.FastSweep.Spacing != SweepSpacingMode.CustomTable)
            return cfg;
        var frequencies = Plan(cfg, rate).FrequenciesHz;
        var effective = cfg.Clone();
        effective.StartFrequencyHz = frequencies.Min();
        effective.StopFrequencyHz = frequencies.Max();
        return effective;
    }

    /// <summary>
    /// 将用户扫频配置 <paramref name="cfg"/> 与采样率 <paramref name="rate"/>（Hz）展开为
    /// <see cref="FastSweepSettings"/> 排程计划（限制 2–512 个频点、最高频率不超 0.47·Fs、总时长 ≤ 15 s）。
    /// </summary>
    public static FastSweepSettings Plan(ContinuousSweepConfig cfg, int rate)
    {
        var options = cfg.FastSweep;
        // 将用户指定的间距模式（对数 / 线性 / ISO R10..R80 / 自定义表）、电平与停留规则展开为频率序列。
        if (options.Points is < 2 or > 512) throw new ArgumentException("Choose 2–512 frequency points.");
        var hz = options.Spacing switch
        {
            SweepSpacingMode.CustomTable => ProjectFileService.ParseCustomSweepPoints(options.TableHz),
            SweepSpacingMode.Linear => FrequencyResponseSweeper.GenerateLinearPoints(cfg.StartFrequencyHz, cfg.StopFrequencyHz, options.Points),
            >= SweepSpacingMode.R10 => FrequencyResponseSweeper.PreferredFrequencies(cfg.StartFrequencyHz, cfg.StopFrequencyHz, options.Spacing),
            _ => FrequencyResponseSweeper.GenerateLogFrequencies(cfg.StartFrequencyHz, cfg.StopFrequencyHz, options.Points)
        };
        if (hz.Length is < 2 or > 512) throw new ArgumentException("The Fast Sweep frequency table must contain 2–512 points.");
        // 消除对数连乘或线性步进的浮点舍入尾差，保证末频点严格等于用户设定的 StopFrequencyHz
        if (options.Spacing is SweepSpacingMode.Linear or SweepSpacingMode.Logarithmic)
            hz[^1] = cfg.StopFrequencyHz;
        ContinuousSweepAnalyzer.CheckStopFrequency(hz.Max(), rate);
        // 默认等幅线性峰值（若启用 Sweep EQ，StereoSweepDrive 会在随后替换 Amplitudes 数组）
        var amplitude = Enumerable.Repeat(SignalGeneratorDsp.DbfsToLinearPeak(cfg.LevelDbfs), hz.Length).ToArray();
        var plan = new FastSweepSettings(rate, hz, amplitude, options.AutoTime ? 0 : cfg.DurationSeconds,
            options.TransitionCycles, options.DiscardCycles, options.MeasureCycles, options.TransitionMs / 1000,
            options.DiscardMs / 1000, options.MeasureMs / 1000);
        if (FastSweepGenerator.Duration(plan) > 15)
            throw new ArgumentException("Fast Sweep exceeds 15 seconds. Reduce the point count or the minimum cycles and times.");
        return plan;
    }

    /// <summary>
    /// 按 Fast Sweep 时间计划对实测录音 <paramref name="recording"/> 与参考波形 <paramref name="reference"/>
    /// 逐切片提取幅频、增益、展开相位、THD、THD+N 及 H2..H20 各阶产物电平，并合并回 <paramref name="impulse"/> 结果。
    /// </summary>
    internal static ContinuousSweepResult Analyze(ReadOnlySpan<double> recording, ReadOnlySpan<double> reference,
        int rate, ContinuousSweepConfig config, int delay, ContinuousSweepResult impulse)
    {
        var plan = Plan(config, rate);
        var excitation = FastSweepGenerator.Generate(plan);
        // The reference file can include leading silence or have a different full-scale amplitude.
        // 用自身峰值的千分之一（-60 dB）找首次起振点，使其对波形整体幅值缩放不敏感。
        static int Onset(ReadOnlySpan<double> samples)
        {
            double peak = 0;
            foreach (double sample in samples) peak = Math.Max(peak, Math.Abs(sample));
            for (int i = 0; i < samples.Length; i++)
                if (Math.Abs(samples[i]) > peak * 0.001) return i;
            return 0;
        }
        // origin 修正参考文件自带的前导静音偏移；录音切片再叠加上游反卷积测得的整通道延迟 delay（samples）。
        int origin = Onset(reference) - Onset(excitation.Samples);
        // slices：主幅相稳态切片（distortion = false）；distSlices：满足 10-bin 边界约束的失真专用切片（distortion = true）
        var slices = FastSweepGenerator.AcquisitionSlices(plan, rate, excitation.Samples.Length, 0, false);
        var distSlices = config.FastSweep.MeasureThdn
            ? FastSweepGenerator.AcquisitionSlices(plan, rate, excitation.Samples.Length, 0, true)
            : null;
        // 物理电压标定偏置 = 20·log10(V_in_FS / V_out_FS)（单位：dB）
        double calibration = AudioMetricsAnalyzer.ComputeCalibrationGainOffsetDb(config.InputFullScaleVoltageVrms, config.OutputFullScaleVoltageVrms);
        List<FrequencyResponsePoint> levels = [], thd = [], thdn = [];
        double previousResidual = double.NaN;
        var orders = config.ExtractHarmonics ? Enumerable.Range(2, 19)
            .ToDictionary(order => order, _ => Enumerable.Repeat(double.NaN, slices.Length).ToArray()) : null;

        for (int idx = 0; idx < slices.Length; idx++)
        {
            var slice = slices[idx];
            int r = origin + slice.Start, y = r + delay;
            // 严格校验参考切片和录音切片均未越界且至少 64 点；越界或截短的切片会把相邻频点混入当前点。
            if (r < 0 || y < 0 || slice.Count < 64 || slice.Count > reference.Length - r || slice.Count > recording.Length - y)
                throw new InvalidDataException("Fast Sweep requires a complete acquisition for each selected tone.");
            var source = reference.Slice(r, slice.Count);
            var measured = recording.Slice(y, slice.Count);
            double hz = slice.FrequencyHz;
            // 对齐同一时间窗口内的参考与响应，分别以目标频率 hz 做正交锁相检波，得到单音电平（dBFS）与相位（deg）
            var input = AudioMetricsAnalyzer.ExtractSingleToneLockIn(source, rate, hz);
            var output = AudioMetricsAnalyzer.ExtractSingleToneLockIn(measured, rate, hz);

            // 【参考切片纯度校验】
            // 纯正弦的峰值应等于 √2 · RMS_AC。若锁相提取出的目标频点峰值不足总交流等效峰值的 80%，
            // 说明参考波形在该时间窗内并不是预期频率 hz（可能选错参考文件或时钟严重漂移错位）。
            double sum=0, squares=0;
            foreach (double sample in source) { sum+=sample; squares+=sample*sample; }
            double mean=sum/source.Length;
            double sourceAcPower = Math.Max(0,squares/source.Length-mean*mean);
            if (sourceAcPower <= 0 || input.PeakLinear < 0.8 * Math.Sqrt(2 * sourceAcPower))
                throw new InvalidDataException($"Reference waveform does not match the Fast Sweep schedule at {hz:G5} Hz.");

            // 物理电压增益（dB）= 输出电平(dBFS) - 输入参考电平(dBFS) + 满量程电压标定差(dB)
            double gain = output.LevelDbfs - input.LevelDbfs + calibration;

            // 【相位计算与跨圈展开】
            // 1. 由于 measured 切片已向右平移了 delay 个采样点，output.PhaseDeg - input.PhaseDeg 实际上已自动
            //    扣除了整数延迟 delay 带来的线性相位斜率，剩下的 residual 是变化缓慢的残余相位（更不易跨圈混叠）；
            // 2. 在残余相位上相对上一频点展开（unwrap）；
            // 3. 若显示模式不是 IrPeakAligned，再把传播延迟对应的真实相位滞后 -360°·f·(delay/Fs) 还原回去。
            double residual = FrequencyResponseSweeper.NormalizeAngleDeg(output.PhaseDeg - input.PhaseDeg);
            if (double.IsFinite(previousResidual))
                residual = previousResidual + FrequencyResponseSweeper.NormalizeAngleDeg(residual - previousResidual);
            if (output.LevelDbfs > -150) previousResidual = residual;
            double phase = residual;
            if (config.PhaseMode != ContinuousPhaseMode.IrPeakAligned) phase -= 360.0 * hz * delay / rate;
            if (config.PhaseMode is ContinuousPhaseMode.Wrapped or ContinuousPhaseMode.IrPeakAligned)
                phase = FrequencyResponseSweeper.NormalizeAngleDeg(phase);

            double level = output.LevelDbfs;
            var point = new FrequencyResponsePoint(hz, level, level, gain, gain, 0, 0, phase, phase, phase, XValue: hz,
                IsValid: output.LevelDbfs > -150, ExcitationToneDbfs: input.LevelDbfs);
            levels.Add(point);

            // 【单音稳态失真提取（交给 SequenceToneMeasurement）】
            // 每个 Fast Sweep 切片本身就是一段恒定频率正弦波，因此可以直接复用 Sequence 单音分析内核
            // 计算精确的 H2..H20 谐波、THD 以及连续 Log Chirp 无法直接给出的 THD+N！
            if (config.ExtractHarmonics || config.FastSweep.MeasureThdn)
            {
                var harmonicReading = SequenceToneMeasurement.AnalyzeFastSweepSlice(measured, rate, hz);
                if (distSlices is not null)
                {
                    var ds = distSlices[idx];
                    int start = Math.Clamp(origin + ds.Start + delay, 0, recording.Length - 7);
                    int available = Math.Min(ds.Count, recording.Length - start);
                    var samples = recording.Slice(start, available);
                    // 极少数尾端频点若录音略短于专用失真窗长，补零至 ds.Count 保持频率栅格一致
                    if (available < ds.Count)
                    {
                        var padded = new double[ds.Count];
                        samples.CopyTo(padded);
                        samples = padded;
                    }
                    var residualReading = SequenceToneMeasurement.AnalyzeFastSweepSlice(samples, rate, hz);
                    // 对齐原版 APx500 策略：比较主稳态窗与失真专用窗的谐波总幅度，选用受截断泄漏影响更小的一整组；
                    // 而包含宽带噪声的 THD+N 始终取满足 10-bin 陷波边界约束的失真专用窗。
                    if (residualReading.HarmonicLevels.Sum() < harmonicReading.HarmonicLevels.Sum())
                        harmonicReading = residualReading;
                    double ratio = residualReading.ThdNRatio;
                    thdn.Add(point with { IsValid = point.IsValid && double.IsFinite(ratio),
                        Ch1ThdNPercent = 100 * ratio, Ch1ThdNDb = 20 * Math.Log10(ratio),
                        Ch1LevelDbfs = 20 * Math.Log10(residualReading.ThdNLevel) });
                }
                // 至少 2 次谐波（2·f）须严格低于奈奎斯特频率 Fs/2，THD 读数才有效
                bool hasHarmonics = point.IsValid && 2 * hz < rate * 0.5 && double.IsFinite(harmonicReading.ThdRatio);
                double thdRatio = hasHarmonics ? harmonicReading.ThdRatio : double.NaN;
                thd.Add(point with { IsValid = hasHarmonics, Ch1ThdNPercent = 100 * thdRatio,
                    Ch1ThdNDb = 20 * Math.Log10(thdRatio) });
                if (orders is not null && hasHarmonics)
                    foreach (var (order, values) in orders)
                        // 仅记录 order·f < Fs/2 的带内谐波，超出奈奎斯特的高阶产物保持 NaN
                        if (order * hz < rate * 0.5)
                            values[idx] = 20 * Math.Log10(harmonicReading.HarmonicLevels[order - 2]);
            }
        }
        // 相对响应曲线（Relative dB）以 1 kHz 处的实测响应电平为 0 dB 基准（对数频率插值；若扫频不含 1 kHz 则夹取最近端点）。
        var ordered = levels.Where(p => p.IsValid).OrderBy(p => p.FrequencyHz).ToArray();
        double baseline = ordered.Length == 0 ? double.NaN : FrequencyGainTable.GainAtHz(
            new(ordered.Select(p => p.FrequencyHz).ToArray(), ordered.Select(p => p.Ch1LevelDbfs).ToArray()), 1000);
        return impulse with { ResponsePoints = levels.Select(p => p with { Ch1RelativeDb = p.Ch1LevelDbfs - baseline,
                Ch2RelativeDb = p.Ch2LevelDbfs - baseline }).ToArray(), ThdVsFreqPoints = thd, FastThdnPoints = thdn,
            ProductLevels = orders?.Where(o => o.Value.Any(double.IsFinite)).ToDictionary(o => o.Key,
                o => new BenchTrace(levels.Select(p => p.FrequencyHz).ToArray(), o.Value)) };
    }
}

// ============================================================================
// 《模块导读》FrequencyResponseSweeper.cs —— 步进扫频（Stepped Sweep）闭环状态机引擎
// ============================================================================
// 【在内核中的定位】
// - 上游：Bench Stepped Sweep（频率扫/电平扫/相位扫/直流偏置扫/双音扫/嵌套扫频）与
//   Sequence 步进测试界面，传入扫描配置 FrequencySweepConfig、发生器控制委托
//   setGenerator 和采集快照委托 captureSnapshot。
// - 下游：协调 SignalGeneratorDsp（发激励）、AudioMetricsAnalyzer（锁相幅相、加权 RMS、
//   THD+N、全套 Bench 仪表）、ApxReadingSettler（判稳器）与 ApxOptimumRegulator（极值寻优），
//   输出带归一化相对曲线与 -3 dB 截止频率的 FrequencyResponseSummary。
// - 解决的核心问题：把“单个频点上的高精度仪表读数”系统地编排成一整条（或一族嵌套的）
//   高精度稳态扫频曲线，同时解决真实硬件测试中的四大核心难题：
//   1. 点表生成（对数、线性、ISO R10/R20/R40/R80 首选数、自定义表）；
//   2. 新旧样本隔离（切换激励后不能读到上一频点残留在环形缓冲区的旧数据）；
//   3. 自动判稳（等待电路与滤波器暂态衰减并满足 APx Settling 条件）；
//   4. 闭环目标调节（Regulate Output：逐点动态调整发生器电平，使 DUT 输出维持在恒定
//      目标电平或恒定目标 THD+N，如测功放 1% THD+N 最大输出功率随频率的曲线）。
//
// 【直观类比 -> 数学模型（步进扫频闭环状态机）】
// 把步进扫频想象成一位极其严谨的实验室测试工程师，手里拿着旋钮（发生器）和万用表（分析器）：
//   ┌─ 外层嵌套循环（可选：固定副轴，例如 3 个不同的电平/偏置/伴音频率）
//   │   └─ 预扫延时（PreSweepDelayMs）
//   │       └─ 主轴逐点循环（i = 0 .. N-1）：
//   │            1. [设激励] 下发发生器配置（频率 / 电平 / 相位 / 偏置 / 双音）
//   │            2. [等新鲜 + 判稳] 记下切换时刻的采样序号 switchSampleIndex，等到
//   │               EndSampleIndex >= switchSampleIndex + settleSamples + minWindowSamples
//   │               且连续独立读数通过 ApxReadingSettler 判稳（可选同步等带通滤波器稳态）
//   │            3. [闭环调节（可选）] 计算误差 e = 实测(dB) - 目标(dB)：
//   │               - |e| <= tol -> 收敛（Converged）跳出；
//   │               - 否则按线性步进（genLevel -= e）或“网格包围 + 线性割线法”更新激励重采；
//   │               - 撞上限/下限 -> 标记 LimitReached；超最大迭代 -> 标记 NotConverged
//   │            4. [取数与标定] 计算物理电压增益 Gain = dBFS_in - dBFS_out_actual + calOffsetDb、
//   │               相对相位（同步参考或 Ch2−Ch1）与 THD+N，记录本点并回调通知 UI 绘图
//   └─ finally 块：无论正常结束、异常还是用户取消，无条件恢复实验前的原始发生器设置！
//
// 【推荐阅读顺序】
// 1. 先看 GenerateSweepAxisPoints 与 PreferredFrequencies（扫频点表生成）；
// 2. 再看 RunLiveSweepAsync（外层嵌套调度与 finally 恢复）；
// 3. 精读 RunSingleLiveSweepPassAsync（主状态机 + 闭环目标调节迭代）；
// 4. 精读 WaitForFreshSteadySnapshotAsync（采样序号屏障与判稳器协作）；
// 5. 最后看 GetReadingSamples（整数周期读窗）、BuildSummary（相对归零与 -3 dB 截止点）
//    及 RunOfflineVirtualSweep（离线虚拟 DUT 仿真入口）。
// ============================================================================
// 步进扫频是一串需要协调的动作。RunLiveSweepAsync 请求切换激励、等待新数据和稳定条件，再保留该频点；用回调接入采集，可让同一流程服务不同音频引擎。
using ApxRemix.Core.Audio;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>步进扫频采集、校验或调节中止异常。</summary>
public sealed class SweepMeasurementException : InvalidOperationException
{
    public SweepMeasurementException(string message) : base(message) { }
}

/// <summary>
/// 增强型步进扫频控制器（Stepped Sweep）。
/// <para>
/// - 统一物理电压增益标定：Gain = dBFS_in − dBFS_out_actual + 20·log10(InputRef / OutputRef)，与 Level &amp; Gain 表完全一致；
/// - 逐点调节明确区分 <see cref="RegulationOutcome.Converged"/>、<see cref="RegulationOutcome.LimitReached"/> 与 <see cref="RegulationOutcome.NotConverged"/>，
///   保留实际发出的发生器电平、实测电平与目标偏差，并按策略决定标记未达标或中止。
/// </para>
/// </summary>
public sealed class FrequencyResponseSweeper
{
    private static readonly string[] NestedPalette = ["#0284C7", "#D97706", "#7C3AED", "#059669", "#E11D48"];


    /// <summary>
    /// 生成等比（对数间距）频率点表（单位：Hz）：<c>f[i] = fStart · (fStop / fStart)^(i / (n - 1))</c>。
    /// 在对数坐标轴上相邻点等距（例如 100→200 Hz 与 1→2 kHz 具有相同的点数密度）。
    /// </summary>
    public static double[] GenerateLogFrequencies(double startHz, double stopHz, int pointCount)
    {
        int n = Math.Max(2, pointCount);
        double fStart = Math.Max(1.0, startHz);
        double fStop = Math.Max(1.0, stopHz);

        var freqs = new double[n];
        double ratio = Math.Pow(fStop / fStart, 1.0 / (n - 1));
        for (int i = 0; i < n; i++) freqs[i] = fStart * Math.Pow(ratio, i);
        return freqs;
    }

    /// <summary>
    /// 生成等差（线性间距）扫频点表：<c>x[i] = startVal + i · (stopVal - startVal) / (n - 1)</c>。
    /// 可用于线性频率（Hz）、电平（dBFS，等 dB 步进即等比电压）、相位（deg）或直流偏置（FS）。
    /// </summary>
    public static double[] GenerateLinearPoints(double startVal, double stopVal, int pointCount)
    {
        int n = Math.Max(2, pointCount);
        var pts = new double[n];
        double step = (stopVal - startVal) / (n - 1);
        for (int i = 0; i < n; i++) pts[i] = startVal + step * i;
        return pts;
    }

    /// <summary>
    /// APx500 Stepped Sweep 自动读速选择（低频 &lt;15 Hz 降为 4 Hz、中低频 &lt;76 Hz 用 16 Hz、其余 64 Hz，
    /// 对齐 APx500 <c>SeFA3pkTxV</c>，Om.decompiled.cs:73496-73504），避免低频单周期不足导致 RMS/检波纹波失稳。
    /// </summary>
    public static double SelectAutoSteppedReadingRateHz(double frequencyHz) =>
        frequencyHz < 15.0 ? 4.0 : frequencyHz < 76.0 ? 16.0 : 64.0;

    /// <summary>APx500 <c>OptimumRegulation</c> 极值搜寻入口（最小化或最大化指定测量目标）。</summary>
    public static OptimumRegulationResult<TZData> RegulateOptimum<TZData>(
        ApxOptimumRegulator.EvalWithData<TZData> evaluate,
        double xStart, double xStop, int initialSteps = 10, double absTol = 0.0, double relTol = 0.0001,
        int measurementsPerPoint = 1, OptimizationObjective objective = OptimizationObjective.Minimize) =>
        ApxOptimumRegulator.RegulateOptimum(evaluate, xStart, xStop, initialSteps, absTol, relTol, measurementsPerPoint, objective);

    // 线性与对数间距由用户指定点数 PointCount；ISO R 系列与自定义表的点数由频段/表项自动决定。
    public static bool UsesPointCount(SweepSpacingMode spacing) => spacing is SweepSpacingMode.Logarithmic or SweepSpacingMode.Linear;

    // ISO 3 / IEC 60063 R80 标准首选频率尾数表（每十倍频程 80 个标称值，100..975）。
    // R40 每隔 2 项取一点（40 点/十倍频），R20 每隔 4 项，R10 每隔 8 项（10 点/十倍频，常用于声学 1/3 倍频程）。
    private static readonly int[] PreferredMantissas =
    [
        100,103,106,109,112,115,118,122,125,128,132,136,140,145,150,155,
        160,165,170,175,180,185,190,195,200,206,212,218,224,230,236,243,
        250,258,265,272,280,290,300,307,315,325,335,345,355,365,375,387,
        400,412,425,437,450,462,475,487,500,515,530,545,560,580,600,615,
        630,650,670,690,710,730,750,775,800,825,850,875,900,925,950,975
    ];

    /// <summary>生成落于 <c>[start, stop]</c> 区间内的 ISO R10/R20/R40/R80 首选频率数组（保留起止扫描方向）。</summary>
    public static double[] PreferredFrequencies(double start, double stop, SweepSpacingMode spacing)
    {
        int step = spacing switch { SweepSpacingMode.R10 => 8, SweepSpacingMode.R20 => 4, SweepSpacingMode.R40 => 2,
            SweepSpacingMode.R80 => 1, _ => throw new ArgumentException("Select an ISO R series.") };
        // R80 的标称点在每个十倍频程重复；按 step 抽稀后过滤落入 [low, high] 的点，若 start > stop 则反转实现倒扫。
        double low = Math.Min(start, stop), high = Math.Max(start, stop);
        if (!double.IsFinite(high) || !double.IsFinite(low) || low < 1 || high > 1e8)
            throw new ArgumentException("Invalid preferred frequency range.");
        List<double> frequencies = [];
        for (int decade = (int)Math.Floor(Math.Log10(low)); decade <= (int)Math.Floor(Math.Log10(high)); decade++)
        {
            double scale = Math.Pow(10, decade) / 100;
            for (int i=0; i<PreferredMantissas.Length; i+=step)
            {
                double frequency = PreferredMantissas[i] * scale;
                if (frequency >= low && frequency <= high) frequencies.Add(frequency);
            }
        }
        if (frequencies.Count < 2) throw new ArgumentException("The interval must contain at least two preferred frequencies.");
        if (start > stop) frequencies.Reverse();
        return frequencies.ToArray();
    }

    /// <summary>
    /// 按扫频主轴类型（频率 Hz / 电平 dBFS / 相位 deg / 直流偏置 FS）与间距模式生成主轴目标点表，
    /// 并自动按各物理量的安全范围钳制（频率限幅在 [5 Hz, 0.45·Fs] 避开奈奎斯特边界）。
    /// </summary>
    public static double[] GenerateSweepAxisPoints(FrequencySweepConfig cfg, int sampleRate)
    {
        if (cfg.SpacingMode == SweepSpacingMode.CustomTable && cfg.CustomPoints is { Length: >= 2 })
        {
            // 自定义表的数值可以是 Hz、dBFS、度或满量程偏置，须按横轴所表示的物理量分别限幅。
            return cfg.AxisType == SweepAxisType.Frequency
                ? cfg.CustomPoints.Select(f => Math.Clamp(f, 5.0, sampleRate * 0.45)).ToArray()
                : cfg.AxisType == SweepAxisType.GeneratorOffset ? cfg.CustomPoints.Select(x => Math.Clamp(x,-0.9,0.9)).ToArray()
                : cfg.AxisType == SweepAxisType.Phase
                    ? cfg.CustomPoints.Select(p => Math.Clamp(p, -180, 180)).ToArray()
                    : cfg.CustomPoints.Select(l => Math.Clamp(l, -100.0, 0.0)).ToArray();
        }

        if (cfg.AxisType == SweepAxisType.GeneratorOffset)
            return GenerateLinearPoints(cfg.StartOffsetFs,cfg.StopOffsetFs,cfg.PointCount);
        if (cfg.AxisType == SweepAxisType.Level)
            return GenerateLinearPoints(cfg.StartLevelDbfs, cfg.StopLevelDbfs, cfg.PointCount);
        if (cfg.AxisType == SweepAxisType.Phase)
            return GenerateLinearPoints(cfg.StartPhaseDeg, cfg.StopPhaseDeg, cfg.PointCount);

        // 频率主轴上限设为 0.45·Fs，在奈奎斯特频率 0.5·Fs 之前为抗混叠与读数滤波器留出过渡余量。
        double start = Math.Clamp(cfg.StartFrequencyHz, 5, sampleRate * 0.45);
        double stop = Math.Clamp(cfg.StopFrequencyHz, 5, sampleRate * 0.45);
        if (cfg.SpacingMode >= SweepSpacingMode.R10) return PreferredFrequencies(start, stop, cfg.SpacingMode);
        return cfg.SpacingMode == SweepSpacingMode.Linear
            ? GenerateLinearPoints(start, stop, cfg.PointCount)
            : GenerateLogFrequencies(start, stop, cfg.PointCount);
    }

    /// <summary>
    /// 实时步进扫频总入口（支持单次扫频与外层嵌套多曲线扫频）。
    /// 通过回调 <paramref name="setGenerator"/> 与 <paramref name="captureSnapshot"/> 与底层音频引擎解耦，
    /// 保证在正常完成、出错或取消时均通过 <c>finally</c> 恢复原始发生器配置 <paramref name="originalGenerator"/>。
    /// </summary>
    public static async Task<FrequencyResponseSummary> RunLiveSweepAsync(
        FrequencySweepConfig sweepConfig,
        int sampleRate,
        Action<GeneratorConfig> setGenerator,
        Func<int, AudioCaptureSnapshot> captureSnapshot,
        GeneratorConfig originalGenerator,
        Action<FrequencyResponsePoint, int, int>? onPointMeasured = null,
        CancellationToken cancellationToken = default)
    {
        if (sampleRate <= 0)
            throw new SweepMeasurementException("无效的采样率，无法执行步进扫频。");


        // 【前置安全检查】确认发生器已开启（或允许 AutoOn）且采集引擎正在运行；
        // 外部信号源模式（UseExternalFrequency）无法由本机控制其电平，因此禁止嵌套与目标稳压调节。
        if (!sweepConfig.UseExternalFrequency && !originalGenerator.IsEnabled && !originalGenerator.AutoOn)
            throw new SweepMeasurementException("The generator is off. Enable it or select Auto On to run a generated sweep.");
        if (!captureSnapshot(1).IsEngineRunning)
            throw new SweepMeasurementException("音频采集已停止，无法启动步进扫频。");

        if (sweepConfig.UseExternalFrequency && (sweepConfig.AxisType != SweepAxisType.Frequency ||
            sweepConfig.EnableNestedSweep || sweepConfig.EnableTargetRegulation))
            throw new SweepMeasurementException("外部频率跟踪支持频率扫，不能接管外部信号的电平或逐点调节。");

        // 【外层嵌套扫频（Nested Sweep）编排】
        // 例如：外层副轴选 3 个激励电平（-20, -10, 0 dBFS），内层主轴扫 20 Hz–20 kHz，
        // 就能在一张图上画出不同电平下功放频响/失真族曲线。要求主轴与副轴必须控制互不冲突的物理量。
        if (sweepConfig.EnableNestedSweep)
        {
            var nestedSeries = new List<SweepSeriesDataset>();
            FrequencyResponseSummary? lastSummary = null;
            var secondary = sweepConfig.SecondarySource;
            // 每条嵌套曲线应能解释成“固定副轴、只扫主轴”，因此用 SweepNesting.Options 排除主副轴重叠。
            var values = secondary == BenchSweepSource.GeneratorLevel ? sweepConfig.NestedLevelsDbfs : sweepConfig.SecondaryValues;
            if (values is not {Length: >= 2}) throw new SweepMeasurementException("Enter at least two secondary sweep points.");
            var primary = sweepConfig.AxisType switch
            {
                SweepAxisType.Level => BenchSweepSource.GeneratorLevel,
                SweepAxisType.Phase => BenchSweepSource.GeneratorPhase,
                SweepAxisType.GeneratorOffset => BenchSweepSource.GeneratorOffset,
                _ => Enum.TryParse<BenchSweepSource>(sweepConfig.ToneSource.ToString(),out var tone) ? tone : BenchSweepSource.GeneratorFrequency
            };
            if (!SweepNesting.Options(primary).Contains(secondary)) throw new SweepMeasurementException("The secondary source must be independent of the primary source.");
            (double min,double max) = secondary switch
            {
                BenchSweepSource.GeneratorOffset => (-.9,.9),
                BenchSweepSource.GeneratorPhase => (-180,180),
                BenchSweepSource.GeneratorLevel => (-100,0),
                _ => (5,sampleRate*.45)
            };
            if (values.Any(v=>!double.IsFinite(v) || v<min || v>max))
                throw new SweepMeasurementException($"Secondary values must be between {min:G} and {max:G} {SweepNesting.Unit(secondary)}.");
            int totalOuter = values.Length;

            try
            {
                for (int s = 0; s < totalOuter; s++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    double value = values[s];
                    // 为每个副轴值克隆配置与发生器初态，内层跑完一整遍主轴，并把进度映射到全局 [0, totalOuter * total]。
                    var subCfg = sweepConfig.CopyForNestedPass();
                    subCfg.EnableNestedSweep = false;
                    var drive = originalGenerator.Clone();
                    switch (secondary)
                    {
                        case BenchSweepSource.GeneratorLevel: subCfg.SweepLevelDbfs = value; break;
                        case BenchSweepSource.GeneratorPhase: drive.Channel2PhaseOffsetDeg = value; break;
                        case BenchSweepSource.GeneratorOffset: drive.DcOffsetFs = value; break;
                        case BenchSweepSource.GeneratorFrequency: subCfg.FixedFrequencyForLevelSweepHz = value; break;
                        default: subCfg.CompanionToneHz = value; break;
                    }
                    var subSummary = await RunSingleLiveSweepPassAsync(
                        subCfg, sampleRate, setGenerator, captureSnapshot, drive,
                        (pt, done, total) => onPointMeasured?.Invoke(pt, s * total + done, totalOuter * total),
                        restoreGeneratorInFinally: false,
                        cancellationToken).ConfigureAwait(false);

                    nestedSeries.Add(new SweepSeriesDataset($"{value:0.0###} {SweepNesting.Unit(secondary)}", subSummary.Points, NestedPalette[s % NestedPalette.Length]));
                    lastSummary = subSummary;
                }
            }
            finally
            {
                // 所有副轴曲线共享同一硬件发生器；由外层 finally 统一恢复实验开始前的原始设置（异常/取消亦然）。
                setGenerator(originalGenerator.Clone());
            }

            return lastSummary! with { NestedSeries = nestedSeries };
        }

        return await RunSingleLiveSweepPassAsync(
            sweepConfig, sampleRate, setGenerator, captureSnapshot, originalGenerator,
            onPointMeasured, restoreGeneratorInFinally: true, cancellationToken).ConfigureAwait(false);
    }

    private static async Task<FrequencyResponseSummary> RunSingleLiveSweepPassAsync(
        FrequencySweepConfig sweepConfig,
        int sampleRate,
        Action<GeneratorConfig> setGenerator,
        Func<int, AudioCaptureSnapshot> captureSnapshot,
        GeneratorConfig originalGenerator,
        Action<FrequencyResponsePoint, int, int>? onPointMeasured,
        bool restoreGeneratorInFinally,
        CancellationToken cancellationToken)
    {
        double[] axisPoints = GenerateSweepAxisPoints(sweepConfig, sampleRate);
        double toneOffsetDb = ValidateToneSource(sweepConfig, axisPoints, sampleRate);
        bool dualTone = sweepConfig.AxisType == SweepAxisType.Frequency && !sweepConfig.UseExternalFrequency &&
            sweepConfig.ToneSource != SweepToneSource.Sine;
        var rawPoints = new List<FrequencyResponsePoint>(axisPoints.Length);
        SweepPhaseReferenceMode resolvedRefMode = SweepPhaseReferenceMode.None;
        double calOffsetDb = AudioMetricsAnalyzer.ComputeCalibrationGainOffsetDb(
            sweepConfig.InputFullScaleVoltageVrms, sweepConfig.OutputFullScaleVoltageVrms);


        try
        {
            if (sweepConfig.UseExternalFrequency)
            {
                var muted = originalGenerator.Clone();
                muted.IsEnabled = false;
                setGenerator(muted);
            }

            // 预扫延时（对齐 APx500 PreSweepDelay）：在首个扫频点前留出外设稳定时间
            if (sweepConfig.PreSweepDelayMs > 0)
                await Task.Delay(Math.Clamp(sweepConfig.PreSweepDelayMs, 0, 10000), cancellationToken).ConfigureAwait(false);

            for (int i = 0; i < axisPoints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                long pointStart = System.Diagnostics.Stopwatch.GetTimestamp();

                // 把横轴值换为本轮的实际驱动量。双音模式另存要跟踪的那一音，其频率和幅度可以不同于发生器 A 音。
                double xVal = axisPoints[i];
                double f = dualTone ? ResolveTonePair(sweepConfig,xVal).Tracking : sweepConfig.AxisType == SweepAxisType.Frequency ? xVal : Math.Clamp(sweepConfig.FixedFrequencyForLevelSweepHz, 5, sampleRate * 0.45);
                bool regulate = sweepConfig.EnableTargetRegulation && sweepConfig.AxisType == SweepAxisType.Frequency;
                double genLevel = ClampDriveLevel(sweepConfig, sweepConfig.AxisType == SweepAxisType.Level ? xVal : sweepConfig.SweepLevelDbfs, regulate);
                int searchSteps = regulate ? Math.Clamp(sweepConfig.RegulationSearchSteps ?? 0, 0, 100) : 0;
                double minDrive = SignalGeneratorDsp.DbfsToLinearPeak(sweepConfig.RegulationMinGeneratorDbfs);
                double maxDrive = SignalGeneratorDsp.DbfsToLinearPeak(sweepConfig.RegulationMaxGeneratorDbfs);
                double? thdnTarget = regulate ? sweepConfig.TargetRegulatedThdnPercent : null;
                if (searchSteps > 0 && thdnTarget.HasValue) genLevel = sweepConfig.RegulationMinGeneratorDbfs;
                int maxRegIters = searchSteps > 0 ? searchSteps + 2 + 32 : regulate ? 5 : 1;
                double targetDb = thdnTarget is double percent ? 20 * Math.Log10(percent / 100) : sweepConfig.TargetRegulatedLevelDbfs;
                double tol = Math.Max(0.02, sweepConfig.RegulationToleranceDb);

                AudioCaptureSnapshot snap = default!;
                BandpassLevelResult? bandpass = null;
                double ch1Db = -180, ch1RawPhase = 0, ch2Db = -180, ch2RawPhase = 0;
                double ch1ToneDb = -180, ch2ToneDb = -180;
                bool trackCh2 = sweepConfig.TrackingChannel == InputChannelSelection.Channel2;
                double trackedDb = double.NaN;
                double actualIssuedLevel = genLevel;
                RegulationOutcome regOutcome = regulate ? RegulationOutcome.NotConverged : RegulationOutcome.NotRequested;
                double regErrorDb = 0.0;
                bool hitClampLimit = false;
                int gridIndex = 0;
                (double Drive, double Error)? lower = null, upper = null;
                BenchMeterSnapshot? regulationMeters = null;

                // 【逐点闭环调节主循环（Regulate Output）】
                // - 未启用调节（regulate == false）：仅跑 1 轮（maxRegIters = 1），设激励 -> 等判稳 -> 跳出；
                // - 启用电平稳压（TargetRegulatedLevelDbfs）或 THD+N 稳压（TargetRegulatedThdnPercent）：
                //   每次迭代必须重新下发发生器电平并等待全新稳态样本（绝不能复用上一轮旧样本，否则反馈环会
                //   反复校正同一个过期误差导致剧烈震荡！）。
                for (int iter = 0; iter < maxRegIters; iter++)
                {
                    actualIssuedLevel = genLevel;
                    if (!sweepConfig.UseExternalFrequency)
                    {
                        setGenerator(CreateDrive(sweepConfig, f, xVal, actualIssuedLevel, dualTone, originalGenerator));
                    }

                    // 切换激励只是发了一条配置命令，物理/虚拟通路还残留旧频率的波形。
                    // WaitForFreshSteadySnapshotAsync 负责推进采样序号屏障并运行判稳器，直到拿到真正的新稳态读数。
                    double generatorHz = dualTone ? ResolveTonePair(sweepConfig, xVal).A : f;
                    var acquired = await WaitForFreshSteadySnapshotAsync(f, generatorHz, sampleRate, sweepConfig, captureSnapshot, cancellationToken).ConfigureAwait(false);
                    snap = acquired.Snapshot;
                    bandpass = acquired.Bandpass;
                    // 锁相检波给出被跟踪频点的单音电平与精确相角（deg），用于信号存在性校验与相位计算
                    (_, ch1Db, ch1RawPhase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(snap.Left, sampleRate, f);
                    (_, ch2Db, ch2RawPhase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(snap.Right, sampleRate, f);
                    // AP Level is a software RMS meter, not a target FFT/lock-in bin.
                    // Preserve the tone readings for acquisition validation only.
                    // 对齐 APx500 口径：最终记录的 Level 读数取自判稳后的宽带加权 RMS（双音模式例外，在判稳器内取单音），
                    // 而锁相单音电平 ch1ToneDb/ch2ToneDb 保留用于“目标频点是否确实存在且不被杂波淹没”的防误读校验。
                    ch1ToneDb = ch1Db; ch2ToneDb = ch2Db;
                    ch1Db = SignalGeneratorDsp.LinearToDbfs(acquired.Ch1Linear);
                    ch2Db = SignalGeneratorDsp.LinearToDbfs(acquired.Ch2Linear);
                    if (trackCh2 && !snap.HasDualChannel)
                        throw new SweepMeasurementException("当前采集只有一个独立输入，不能跟踪 Ch2。");
                    if (sweepConfig.AxisType == SweepAxisType.Phase && !snap.HasDualChannel)
                        throw new SweepMeasurementException("相位扫需要两个独立输入。");
                    trackedDb = trackCh2 ? ch2Db : ch1Db;
                    // 先验证被跟踪的目标音确实存在，否则不可用底噪读数驱动闭环调节（防盲目把激励拉满烧设备！）
                    var invalidReason = GetToneError(trackCh2 ? snap.Right : snap.Left, f,
                        trackCh2 ? ch2ToneDb : ch1ToneDb, sweepConfig.MinValidSignalDbfs, 20 - toneOffsetDb);
                    if (invalidReason is not null)
                        throw new SweepMeasurementException(invalidReason);

                    if (!regulate)
                        break;

                    // 【闭环反馈误差计算】误差统一定义为 e = 实测(dB) - 目标(dB)：
                    // 负值代表实测低于目标（需加大激励），正值代表实测高于目标（需减小激励）。
                    if (thdnTarget.HasValue)
                    {
                        var drive = CreateDrive(sweepConfig, f, xVal, actualIssuedLevel, dualTone, originalGenerator);
                        regulationMeters = AudioMetricsAnalyzer.AnalyzeBenchSnapshot(snap.Left, snap.Right, sampleRate, drive,
                            sweepConfig.AnalyzerFilter ?? new(), sweepConfig.InputFullScaleVoltageVrms, sweepConfig.OutputFullScaleVoltageVrms);
                        var ch = trackCh2 ? regulationMeters.ThdPlusN.Ch2 : regulationMeters.ThdPlusN.Ch1;
                        if (!ch.HasValidSignal || !double.IsFinite(ch.ThdNRatioDb))
                            throw new SweepMeasurementException($"No valid THD+N reading on {(trackCh2 ? "Ch2" : "Ch1")} at {f:F1} Hz.");
                        trackedDb = ch.ThdNRatioDb;
                    }
                    regErrorDb = trackedDb - targetDb;
                    // 误差绝对值落入容差 tol（dB）以内：判定收敛（Converged）并结束本点调节
                    if (Math.Abs(regErrorDb) <= tol)
                    {
                        regOutcome = RegulationOutcome.Converged;
                        break;
                    }

                    // 【两种闭环搜寻策略】
                    // 策略 A（searchSteps > 0，对齐 APx500 Regulate 网格+割线法，尤其适合非线性 THD+N 稳压）：
                    //   先在 [minDrive, maxDrive] 线性幅值网格上扫描找到“误差异号”的包围区间 [below, above]，
                    //   一旦包围成功，用线性割线法（Regula Falsi + 5% 安全边距防停滞）高速逼近零误差交点！
                    if (searchSteps > 0)
                    {
                        // APx starts with an amplitude grid and refines a bracket using linear readings.
                        double amplitude = SignalGeneratorDsp.DbfsToLinearPeak(actualIssuedLevel);
                        double linearError = Math.Pow(10, trackedDb / 20) - Math.Pow(10, targetDb / 20);
                        if (linearError < 0) lower = (amplitude, linearError);
                        else upper = (amplitude, linearError);
                        if (lower is { } below && upper is { } above)
                        {
                            double left = Math.Min(below.Drive, above.Drive);
                            double right = Math.Max(below.Drive, above.Drive);
                            double crossing = below.Drive - below.Error * (above.Drive - below.Drive) / (above.Error - below.Error);
                            double margin = (right - left) * 0.05;
                            double next = Math.Clamp(crossing, left + margin, right - margin);
                            if (next == amplitude || right - left <= 1e-12) break;
                            genLevel = 20 * Math.Log10(next);
                        }
                        else if (!thdnTarget.HasValue && iter == 0)
                        {
                            // Use the existing nominal level as the first RMS reading. At ordinary gains this
                            // estimates the crossing without starting with a tone below the analyzer floor.
                            genLevel = ClampDriveLevel(sweepConfig, actualIssuedLevel - regErrorDb, true);
                        }
                        else if (gridIndex < searchSteps + 1)
                        {
                            if (thdnTarget.HasValue && gridIndex == 0) gridIndex = 1; // THD+N already acquired the lower endpoint.
                            double next = minDrive + (maxDrive - minDrive) * gridIndex++ / searchSteps;
                            genLevel = 20 * Math.Log10(next);
                        }
                        else
                        {
                            hitClampLimit = true;
                            break;
                        }
                        continue;
                    }

                    // 策略 B（经典线性 dB 比例调节）：
                    // 若 DUT 在工作点附近近似线性（1 dB 输入变化对应 1 dB 输出变化），
                    // 直接令下一轮激励 = 当前激励 - 误差（例如实测高了 +2 dB，就把激励降 2 dB），通常 1~2 步即收敛；
                    // 若撞到上下限且已在边界上完成测量，则明确标记 LimitReached 避免空转。
                    double desiredNext = actualIssuedLevel - regErrorDb;
                    if (desiredNext > sweepConfig.RegulationMaxGeneratorDbfs || desiredNext < sweepConfig.RegulationMinGeneratorDbfs)
                    {
                        hitClampLimit = true;
                        double clamped = Math.Clamp(desiredNext, sweepConfig.RegulationMinGeneratorDbfs, sweepConfig.RegulationMaxGeneratorDbfs);
                        if (Math.Abs(clamped - actualIssuedLevel) < 1e-4)
                        {
                            // 已在发生器限幅边界测得稳态结果，明确判定 LimitReached 并结束迭代
                            regOutcome = RegulationOutcome.LimitReached;
                            break;
                        }
                        genLevel = clamped;
                    }
                    else
                    {
                        genLevel = desiredNext;
                    }
                }

                // 到达限幅和用完迭代次数要分别报告，两者都可能尚未达标。若允许继续，本点保存最后实际发出的电平。
                if (regulate && regOutcome != RegulationOutcome.Converged)
                {
                    regOutcome = hitClampLimit ? RegulationOutcome.LimitReached : RegulationOutcome.NotConverged;
                    if (sweepConfig.AbortOnRegulationFailure)
                    {
                        throw new SweepMeasurementException(
                            $"频点 {f:F1} Hz 目标调节未达标（{regOutcome}）：目标 {targetDb:F2} {(thdnTarget.HasValue ? "dB" : "dBFS")}，实测 {trackedDb:F2}，发生器 {actualIssuedLevel:F2} dBFS。");
                    }
                }

                // 相位必须指定参考。同步参考给出各输入相对激励的相位，双通道相减则给出两路输入之间的相位差。
                var requestedPhase = sweepConfig.PhaseReferenceMode;
                if (sweepConfig.AxisType == SweepAxisType.Phase ||
                    (sweepConfig.AxisType == SweepAxisType.Frequency && snap.HasDualChannel && requestedPhase == SweepPhaseReferenceMode.Auto))
                    requestedPhase = SweepPhaseReferenceMode.Ch2RelativeToCh1;
                resolvedRefMode = ResolvePhaseReferenceMode(requestedPhase, snap);
                double? ch1RelSyncPhase = null;
                double? ch2RelSyncPhase = null;
                double? measuredPhase = null;

                if (resolvedRefMode == SweepPhaseReferenceMode.SynchronousExcitation &&
                    snap.SyncReference is not null && snap.SyncReference.Length == snap.Left.Length)
                {
                    var (_, refDb, refRawPhase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(snap.SyncReference, sampleRate, f);
                    if (refDb > -90.0)
                    {
                        ch1RelSyncPhase = NormalizeAngleDeg(ch1RawPhase - refRawPhase);
                        ch2RelSyncPhase = NormalizeAngleDeg(ch2RawPhase - refRawPhase);
                        measuredPhase = ch1RelSyncPhase;
                    }
                }
                else if (resolvedRefMode == SweepPhaseReferenceMode.Ch2RelativeToCh1 && snap.HasDualChannel && ch2Db > sweepConfig.MinValidSignalDbfs)
                {
                    // Stepped phase uses Ch1 as the reference, so only Ch2 has a plotted value.
                    double rel = sweepConfig.UseApxRealtimeReadings
                        ? snap.RealtimeReading?.Values.Ch2RelativeToCh1Deg ?? double.NaN
                        : ch2RawPhase - ch1RawPhase;
                    if (sweepConfig.AxisType == SweepAxisType.Frequency && !dualTone)
                    {
                        // Check both peaks on the same settled record. A clocked reading retains
                        // its own crossing-time phase, subject to the worksheet validity test.
                        var pair = SequenceToneMeasurement.AnalyzeInterchannelPhase(snap.Left, snap.Right, sampleRate);
                        if (!sweepConfig.UseApxRealtimeReadings || !double.IsFinite(pair.RightDegrees))
                            rel = pair.RightDegrees;
                    }
                    ch2RelSyncPhase = double.IsFinite(rel) ? WrapChannelDifference(rel) : null;
                    measuredPhase = ch2RelSyncPhase;
                }

                // 以 NaN 表示还没有失真读数。仅在需要时计算残余量，避免把未测量的频点解释为零失真。
                double thdNPct = double.NaN, thdNDb = double.NaN;
                double ch2ThdNPct = double.NaN, ch2ThdNDb = double.NaN;
                BenchMeterSnapshot? meters = null;
                if (sweepConfig.CaptureBenchMeters)
                {
                    var drive = CreateDrive(sweepConfig, f, xVal, actualIssuedLevel, dualTone, originalGenerator);
                    drive.IsEnabled = !sweepConfig.UseExternalFrequency;
                    meters = regulationMeters ?? AudioMetricsAnalyzer.AnalyzeBenchSnapshot(snap.Left, snap.Right, sampleRate, drive,
                        sweepConfig.AnalyzerFilter ?? new(), sweepConfig.InputFullScaleVoltageVrms, sweepConfig.OutputFullScaleVoltageVrms);
                    if (bandpass is not null) meters = meters with { BandpassLevel = bandpass };
                }
                if (!dualTone && (meters != null || sweepConfig.AxisType == SweepAxisType.Level ||
                    sweepConfig.YMetric is SweepYMetric.ThdPlusNPercent or SweepYMetric.ThdPlusNDb ||
                    sweepConfig.SecondaryMetric is SweepYMetric.ThdPlusNPercent or SweepYMetric.ThdPlusNDb))
                {
                    var af = sweepConfig.AnalyzerFilter;
                    var thd = meters?.ThdPlusN ?? AudioMetricsAnalyzer.AnalyzeThdPlusN(
                        snap.Left, snap.Right, sampleRate, f,
                        bwLowHz: af?.HighPassHz ?? 20.0,
                        bwHighHz: af?.LowPassHz ?? 20000.0,
                        residualWeighting: af?.ResidualWeighting ?? AnalyzerWeighting.Flat,
                        signalWeighting: af?.Weighting ?? AnalyzerWeighting.Flat,
                        lowPassType: af?.LowPassType ?? LowPassFilterType.Butterworth8,
                        thdReference: af?.ThdReference ?? ThdReferenceMode.TotalRmsIec);
                    if (thd.Ch1.HasValidSignal)
                    {
                        thdNPct = thd.Ch1.ThdNRatioPercent;
                        thdNDb = thd.Ch1.ThdNRatioDb;
                    }
                    if (snap.HasDualChannel && thd.Ch2.HasValidSignal)
                    {
                        ch2ThdNPct = thd.Ch2.ThdNRatioPercent;
                        ch2ThdNDb = thd.Ch2.ThdNRatioDb;
                    }
                }

                // @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
                // 判稳和调节仍使用连续读数。State 150067、141767、120351 对最终采集的 PCM 另做一次
                // Blackman-Harris 记录分析。此时复制的是读数，不能在 UI 收到进度回调后再取下一帧。
                SequenceToneReading? leftWorksheet = null, rightWorksheet = null;
                if (sweepConfig.CaptureSequenceWorksheet)
                {
                    var filter = sweepConfig.AnalyzerFilter ?? new();
                    leftWorksheet = SequenceToneMeasurement.AnalyzeStepped(snap.Left, sampleRate, f, filter);
                    ch1Db = SignalGeneratorDsp.LinearToDbfs(leftWorksheet.RmsLevel);
                    thdNPct = 100 * Ratio(leftWorksheet);
                    thdNDb = 20 * Math.Log10(Ratio(leftWorksheet));
                    if (snap.HasDualChannel)
                    {
                        rightWorksheet = SequenceToneMeasurement.AnalyzeStepped(snap.Right, sampleRate, f, filter);
                        ch2Db = SignalGeneratorDsp.LinearToDbfs(rightWorksheet.RmsLevel);
                        ch2ThdNPct = 100 * Ratio(rightWorksheet);
                        ch2ThdNDb = 20 * Math.Log10(Ratio(rightWorksheet));
                    }
                    double Ratio(SequenceToneReading reading) => filter.ThdReference == ThdReferenceMode.FundamentalIeee
                        ? reading.ThdNRatioIeee : reading.ThdNRatio;
                }

                // 物理电压增益严格使用最后一次实际发出的发生器电平 + 统一 I/O 满量程标定偏置；Ch2 无有效信号时单独标 NaN
                // 输入与输出可能有不同的电压满量程。两个 dBFS 相减给出数字增益，还须加上两端参考电压之比的 dB 值才能得到电压增益。
                bool ch1HasSignal = !trackCh2 || GetToneError(snap.Left, f, ch1ToneDb, sweepConfig.MinValidSignalDbfs, 20 - toneOffsetDb) is null;
                bool ch2HasSignal = snap.HasDualChannel && (trackCh2 ||
                    GetToneError(snap.Right, f, ch2ToneDb, sweepConfig.MinValidSignalDbfs, 20 - toneOffsetDb) is null);
                double toneLevel = sweepConfig.UseExternalFrequency ? double.NaN : actualIssuedLevel + toneOffsetDb;
                double ch1Gain = ch1HasSignal ? ch1Db - toneLevel + calOffsetDb : double.NaN;
                double ch2ToneLevel = sweepConfig.UseExternalFrequency ? double.NaN :
                    (searchSteps > 0 || originalGenerator.LinkChannelLevels ? actualIssuedLevel : originalGenerator.EffectiveChannel2LevelDbfs) + toneOffsetDb;
                double ch2Gain = ch2HasSignal ? ch2Db - ch2ToneLevel + calOffsetDb : double.NaN;
                if (!ch1HasSignal) ch1RelSyncPhase = null;
                if (!ch2HasSignal) ch2RelSyncPhase = null;
                if (resolvedRefMode == SweepPhaseReferenceMode.Ch2RelativeToCh1 && (!ch1HasSignal || !ch2HasSignal))
                    measuredPhase = null;
                else if (resolvedRefMode == SweepPhaseReferenceMode.SynchronousExcitation)
                    measuredPhase = trackCh2 ? ch2RelSyncPhase : ch1RelSyncPhase;

                // 让同一点的读数、参考方式及调节状态一起流向绘图和导出，后续仍可查出该点的激励条件。
                var pt = new FrequencyResponsePoint(
                    FrequencyHz: f,
                    Ch1LevelDbfs: ch1HasSignal ? ch1Db : double.NaN,
                    Ch2LevelDbfs: ch2HasSignal ? ch2Db : double.NaN,
                    Ch1GainDb: ch1Gain,
                    Ch2GainDb: ch2Gain,
                    Ch1RelativeDb: ch1Gain,
                    Ch2RelativeDb: ch2Gain,
                    Ch1PhaseDeg: ch1RelSyncPhase,
                    Ch2PhaseDeg: ch2RelSyncPhase,
                    MeasuredPhaseDeg: measuredPhase,
                    XValue: xVal,
                    Ch1ThdNPercent: ch1HasSignal ? thdNPct : double.NaN,
                    Ch1ThdNDb: ch1HasSignal ? thdNDb : double.NaN,
                    Coherence: null,
                    IsValid: true,
                    ActualGeneratorLevelDbfs: sweepConfig.UseExternalFrequency ? double.NaN : actualIssuedLevel,
                    RegulationStatus: regOutcome,
                    RegulationErrorDb: regulate ? regErrorDb : 0.0,
                    Ch2ThdNPercent: ch2HasSignal ? ch2ThdNPct : double.NaN,
                    Ch2ThdNDb: ch2HasSignal ? ch2ThdNDb : double.NaN,
                    ExcitationToneDbfs: toneLevel, MeterReading: meters, InputRateHz:snap.SampleRate,
                    Ch1ErrorRate:snap.DigitalReading?.Left.ErrorRate, Ch2ErrorRate:snap.DigitalReading?.Right.ErrorRate)
                {
                    LeftWorksheet = ch1HasSignal ? leftWorksheet : null,
                    RightWorksheet = ch2HasSignal ? rightWorksheet : null
                };

                rawPoints.Add(pt);
                onPointMeasured?.Invoke(pt, i + 1, axisPoints.Length);
                int remainingMs = sweepConfig.PointIntervalMs -
                    (int)System.Diagnostics.Stopwatch.GetElapsedTime(pointStart).TotalMilliseconds;
                if (i + 1 < axisPoints.Length && remainingMs > 0)
                    await Task.Delay(remainingMs, cancellationToken).ConfigureAwait(false);
            }
        }
        finally
        {
            if (restoreGeneratorInFinally)
                setGenerator(originalGenerator.Clone());
        }

        return BuildSummary(rawPoints, sweepConfig.ReferenceFrequencyHz, resolvedRefMode,
            sweepConfig.TrackingChannel, sweepConfig.UseExternalFrequency);
    }

    private sealed record SettledAcquisition(AudioCaptureSnapshot Snapshot, double Ch1Linear, double Ch2Linear,
        BandpassLevelResult? Bandpass);

    // APx500 10.0 BenchModeKind and BandpassFrequencySweepContext, GetMeasurementSettlingDelay.
    public static double BandpassFrequencyDelayCycles(double frequencyHz, BandpassSelectivity width, double tolerancePercent)
    {
        // 根据带宽和允许误差估计等待的周期数。向上取整后，周期数除以发生频率才得到秒数。
        double fraction = width == BandpassSelectivity.OneOctave ? 0.0416666679084301 : (int)width / 24.0;
        double intercept = -33.5011803655725 * (width == BandpassSelectivity.OneOctave ? 2 : 1);
        return Math.Max(1, Math.Ceiling(Math.Log(tolerancePercent / 100.0)
            * fraction * (intercept + 0.00146730269562191 * frequencyHz)));
    }

    // 【步进扫频最关键的“新鲜数据屏障 + 判稳”协同机制】
    // 初学者在写实时步进扫频时最常踩的坑：下发完 setGenerator(1000 Hz) 后，立刻去读环形缓冲区里
    // 最新的 4096 个样本——结果这 4096 个样本几乎全是“刚刚切换前的 900 Hz 旧数据”！
    // 本方法通过三重防线彻底杜绝新旧串帧与未稳态误读：
    // 1. 采样序号新鲜屏障（Freshness Barrier）：
    //    记下切换瞬间的末端绝对采样序号 switchSampleIndex，必须等到
    //        snap.EndSampleIndex >= switchSampleIndex + settleSamples + minWindowSamples
    //    才能保证整个分析窗 [End - minWindowSamples, End) 100% 由切换且静置之后的新样本组成；
    // 2. 独立读数步进（No Duplicate Polls）：
    //    轮询循环每 15 ms 醒来一次，但只在新推进了至少一整窗（或收到新时钟节拍的实时仪表读数）时
    //    才向 ApxReadingSettler 喂入 1 条读数，绝不把同一批样本反复喂给判稳器凑次数；
    // 3. 多通道与带通联合判稳：
    //    跟踪声道 settler 与可选带通滤波器 bp1/bp2（需先核对其中心频率已切到当前频点）全部返回
    //    state == 1（稳态达成）后，才放行返回本次频点快照。
    private static async Task<SettledAcquisition> WaitForFreshSteadySnapshotAsync(
        double freqHz, double generatorHz, int sampleRate, FrequencySweepConfig sweepConfig,
        Func<int, AudioCaptureSnapshot> captureSnapshot, CancellationToken cancellationToken)
    {
        // 记录切换激励瞬间环形缓冲区的末端绝对样本序号作为基准零点
        var baselineSnap = captureSnapshot(1);
        if (!baselineSnap.IsEngineRunning)
            throw new SweepMeasurementException($"采集在频点 {freqHz:F1} Hz 切换时已停止。");

        long switchSampleIndex = baselineSnap.EndSampleIndex;
        int minWindowSamples = GetReadingSamples(sweepConfig, sampleRate, freqHz);
        int settleSamples = (int)Math.Ceiling(sampleRate * (Math.Max(0, sweepConfig.SettlingTimeMs) / 1000.0));
        var parameters = sweepConfig.Settling ?? new SweepSettlingConfig();
        // 独立带通检测器的过渡延迟与判稳窗均取自带通表；旧调用方共用原参数。
        var bandpassParameters = sweepConfig.MeterSettling?.GetValueOrDefault(BenchMeterKind.BandpassLevel) ?? parameters;
        var filters = sweepConfig.AnalyzerFilter ?? new AnalyzerFilterConfig { HighPassHz = 0, LowPassHz = 0 };
        bool useBandpass = sweepConfig.CaptureBenchMeters && sweepConfig.UseClockedBandpass
            && !(filters.LowPassHz > 0 && filters.LowPassType == LowPassFilterType.Aes17)
            && (filters.BandpassSelectivity != BandpassSelectivity.SecondOrderQ10 || filters.BandpassQ == 10);
        bool settleBandpass = sweepConfig.SettleBandpassLevel && useBandpass;
        // 若带通滤波器跟踪发生器频率切换，其窄带 IIR 谐振暂态较长，按经验公式叠加额外周期等待
        if (settleBandpass && sweepConfig.AxisType == SweepAxisType.Frequency && !sweepConfig.UseExternalFrequency
            && filters.BandpassTuneMode == NotchTuningMode.Generator && filters.BandpassSelectivity != BandpassSelectivity.SecondOrderQ10)
        {
            double tolerance = bandpassParameters.Algorithm == SettlingAlgorithm.Flat && bandpassParameters.TolerancePercent > 0
                ? bandpassParameters.TolerancePercent : 1;
            double cycles = BandpassFrequencyDelayCycles(generatorHz, filters.BandpassSelectivity, tolerance);
            settleSamples = Math.Max(settleSamples, (int)Math.Ceiling(cycles * sampleRate / generatorHz));
        }
        // 新鲜屏障目标序号 = 切换时刻 + 静置等待样本数 + 完整读窗样本数
        long targetSampleIndex = switchSampleIndex + settleSamples + minWindowSamples;

        int expectedWaitMs = (int)Math.Ceiling((settleSamples + minWindowSamples) * 1000.0 / sampleRate);
        int timeoutMs = Math.Max(sweepConfig.StepTimeoutMs, expectedWaitMs + 100);
        var elapsed = System.Diagnostics.Stopwatch.StartNew();
        long lastExamined = -1;
        long lastReadingIndex = switchSampleIndex;
        long lastRealtimeIndex = -1;
        // Readings are paced by independent acquisitions. AP's original settler
        // operates in reading counts; never count several polls of the same data.
        // 判稳器的窗口时长依赖读数速率（Hz）：时钟驱动实时仪表固定按 20 Hz 计，纯 PCM 窗按 Fs / minWindowSamples 计。
        bool clocked = sweepConfig.UseApxRealtimeReadings || settleBandpass;
        double readingRate = clocked ? 20 : sampleRate / (double)minWindowSamples;
        // 四个独立判稳状态机：跟踪通道电平、另一通道电平、Ch1/Ch2 带通电平（跨频点不共享，每点全新创建）
        var secondParameters = sweepConfig.SecondChannelSettling?.GetValueOrDefault(BenchMeterKind.RmsLevel) ?? parameters;
        bool trackingRight = sweepConfig.TrackingChannel == InputChannelSelection.Channel2;
        var settler = new ApxReadingSettler(trackingRight ? secondParameters : parameters, readingRate, timeoutMs / 1000.0);
        var otherSettler = new ApxReadingSettler(trackingRight ? parameters : secondParameters, readingRate, timeoutMs / 1000.0);
        var bp1 = new ApxReadingSettler(bandpassParameters, readingRate, timeoutMs / 1000.0);
        var bp2 = new ApxReadingSettler(sweepConfig.SecondChannelSettling?.GetValueOrDefault(BenchMeterKind.BandpassLevel)
            ?? bandpassParameters, readingRate, timeoutMs / 1000.0);
        string? lastError = null;

        while (true)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var snap = captureSnapshot(minWindowSamples);

            if (!snap.IsEngineRunning)
                throw new SweepMeasurementException($"音频采集在频点 {freqHz:F1} Hz 中途停止，扫频已中止。");

            // 只有同时满足“越过新鲜样本屏障”且“缓冲长度足够”才参与评估
            bool hasFresh = snap.EndSampleIndex >= targetSampleIndex;
            bool hasLen = snap.Left.Length >= minWindowSamples && snap.Right.Length >= minWindowSamples;
            if (hasFresh && hasLen)
            {
                long? realtimeIndex = snap.BenchReading?.EndSampleIndex ?? snap.RealtimeReading?.EndSampleIndex;
                // 严格确保每次喂入判稳器的数据都是独立新帧（不重复计数同一份缓冲）
                if (snap.EndSampleIndex != lastExamined && (clocked
                    ? realtimeIndex != lastRealtimeIndex
                    : snap.EndSampleIndex - lastReadingIndex >= minWindowSamples))
                {
                    lastExamined = snap.EndSampleIndex;
                    lastReadingIndex = snap.EndSampleIndex;
                    bool trackCh2 = sweepConfig.TrackingChannel == InputChannelSelection.Channel2;
                    if (trackCh2 && !snap.HasDualChannel)
                        throw new SweepMeasurementException("当前采集只有一个独立输入，不能跟踪 Ch2。");
                    var input = trackCh2 ? snap.Right : snap.Left;
                    var (_, toneLevel, _) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(input, sampleRate, freqHz);
                    bool isDualTone = sweepConfig.AxisType == SweepAxisType.Frequency && sweepConfig.ToneSource != SweepToneSource.Sine && !sweepConfig.UseExternalFrequency;
                    // PCM 与后台实时仪表有各自的推送节拍：必须确认实时仪表对应的样本序号也越过了 targetSampleIndex，
                    // 避免把上一频点的旧仪表读数张冠李戴给当前频点。
                    if (clocked)
                    {
                        if (realtimeIndex is not long index || index < targetSampleIndex || index <= lastRealtimeIndex)
                        {
                            lastError = "等待本频点的新 AP 实时读数。";
                            if (elapsed.ElapsedMilliseconds >= timeoutMs)
                                throw new SweepMeasurementException($"频点 {freqHz:F1} Hz 没有新 AP 实时读数，请检查采样率及采集状态。");
                            await Task.Delay(15, cancellationToken).ConfigureAwait(false);
                            continue;
                        }
                        lastRealtimeIndex = index;
                    }
                    // The phase detector always AC-couples its input. Use the main Bench RMS path,
                    // with the selected coupling/weighting and input trim, for level and gain.
                    // AES17 uses the frequency-domain window just as it does in the Bench meter.
                    bool useWindowForAes17 = filters.LowPassHz > 0 && filters.LowPassType == LowPassFilterType.Aes17;
                    var bench = sweepConfig.UseApxRealtimeReadings && !useWindowForAes17 ? snap.BenchReading : null;
                    // 读双音时只取被跟踪单音电平；单音模式按配置取实时加权 RMS 或整窗加权 RMS（统一换算为 dBFS）。
                    double ReadLevel(double[] pcm, bool second, double toneDb)
                    {
                        if (isDualTone) return toneDb;
                        if (bench is null)
                            return AudioMetricsAnalyzer.ComputeFullSignalWeightedRmsDbfs(pcm, sampleRate, filters);
                        double rms = second ? bench.WeightedCh2RmsLinear : bench.WeightedCh1RmsLinear;
                        return SignalGeneratorDsp.LinearToDbfs(rms * AudioMetricsAnalyzer.Sqrt2);
                    }
                    double level = ReadLevel(input, trackCh2, toneLevel);
                    // 比较目标音和总交流电平。默认允许总量高出 20 dB，即目标音幅度约为总交流正弦等效幅度的十分之一仍可通过。
                    var error = GetToneError(input, freqHz, toneLevel, sweepConfig.MinValidSignalDbfs);
                    int state = settler.Add(error is null ? Math.Pow(10, level / 20) : double.NaN, freqHz);
                    var other = trackCh2 ? snap.Left : snap.Right;
                    var (_, otherToneDb, _) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(other, sampleRate, freqHz);
                    double otherDb = ReadLevel(other, !trackCh2, otherToneDb);
                    otherSettler.Add(otherDb > sweepConfig.MinValidSignalDbfs ? Math.Pow(10, otherDb / 20) : double.NaN, freqHz);
                    BandpassLevelResult? bp = null;
                    bool bandReady = !settleBandpass;
                    // 带通滤波有记忆。先核对实时中心频率是否已切到当前频点（相对误差 <= 0.011%），再交 bp1/bp2 判稳。
                    if (useBandpass && snap.BenchReading is { } reading && snap.SampleRate == sampleRate && reading.SampleRate == sampleRate
                        && reading.EndSampleIndex >= targetSampleIndex && reading.EndSampleIndex <= snap.EndSampleIndex
                        && reading.BandpassInput == new BandpassInputSettings(filters.HighPassHz, filters.LowPassHz,
                            filters.LowPassType, filters.BandpassSelectivity, filters.BandpassTuneMode, filters.Weighting))
                    {
                        double center = filters.BandpassCenterHz >= 10 ? filters.BandpassCenterHz : generatorHz;
                        center = Math.Clamp(center, 10, sampleRate * .48);
                        // 实测跟踪与外部频率的发生器跟踪接受任意有效正中心；其余模式还要落在预期中心的相对容差内。
                        bool centerMatches(double actual) => double.IsFinite(actual) && actual > 0 &&
                            (filters.BandpassTuneMode == NotchTuningMode.Measured ||
                            sweepConfig.UseExternalFrequency && filters.BandpassTuneMode == NotchTuningMode.Generator ||
                            Math.Abs(actual - center) <= center * .00011);
                        if (centerMatches(reading.BandpassCenterHz) && (!snap.HasDualChannel || centerMatches(reading.BandpassCh2CenterHz)))
                        {
                            double first = reading.BandpassCh1RmsLinear * AudioMetricsAnalyzer.Sqrt2;
                            double second = reading.BandpassCh2RmsLinear * AudioMetricsAnalyzer.Sqrt2;
                            if (settleBandpass)
                            {
                                int firstState = bp1.Add(first, freqHz);
                                int secondState = bp2.Add(second, freqHz);
                                bandReady = firstState == 1 && (!snap.HasDualChannel || secondState == 1);
                                first = bp1.Value;
                                second = bp2.Value;
                            }
                            bp = new(reading.BandpassCenterHz, SignalGeneratorDsp.LinearToDbfs(first),
                                SignalGeneratorDsp.LinearToDbfs(second)) { Ch2CenterFrequencyHz = reading.BandpassCh2CenterHz };
                        }
                    }
                    if (error is null)
                    {
                        // 跟踪声道判稳（state == 1）且带通就绪后，放行返回本频点的稳态采集结果
                        if (state == 1 && bandReady) return new(snap, trackCh2 ? otherSettler.Value : settler.Value,
                            trackCh2 ? settler.Value : otherSettler.Value, bp);
                        lastError = "目标频点尚未满足所设 AP Settling 参数。";
                    }
                    else
                    {
                        lastError = error;
                    }
                }
            }

            // 超时诊断区分四种根因（无输入、序号停滞、外源失步、判稳/杂波失败），便于快速定位硬件或路由问题。
            if (elapsed.ElapsedMilliseconds >= timeoutMs)
            {
                if (snap.Left.Length == 0)
                    throw new SweepMeasurementException($"频点 {freqHz:F1} Hz 采集超时：输入缓冲为空（无音频数据流入）。");
                if (!hasFresh)
                    throw new SweepMeasurementException($"频点 {freqHz:F1} Hz 采集超时：采样序号未推进，可能为缓冲停滞或残留旧数据。");
                if (hasLen && sweepConfig.UseExternalFrequency)
                    throw new SweepMeasurementException($"等待外部信号 {freqHz:F1} Hz 超时，请检查跟踪通道和信号源。");
                if (hasLen && lastError is not null)
                    throw new SweepMeasurementException($"等待频点 {freqHz:F1} Hz 稳定超时：{lastError} 请检查回环路由、系统混音和其他音频程序。");
                throw new SweepMeasurementException($"频点 {freqHz:F1} Hz 采样长度不足（实得 {snap.Left.Length}，需要 {minWindowSamples}）。");
            }

            await Task.Delay(15, cancellationToken).ConfigureAwait(false);
        }
    }

    /// <summary>离线高速仿真扫频（与实时路径共用完全相同的物理电压标定与逐点调节状态判定）。</summary>
    public static FrequencyResponseSummary RunOfflineVirtualSweep(
        FrequencySweepConfig sweepConfig,
        VirtualDutConfig dutConfig,
        int sampleRate)
    {
        double[] axisPoints = GenerateSweepAxisPoints(sweepConfig, sampleRate);
        // 离线实验由软件生成激励和 DUT 响应，频率与幅度可重现。真实设备的延时和漂移要在采集路径上测量。
        if (sweepConfig.UseExternalFrequency)
            throw new SweepMeasurementException("离线虚拟扫描不能跟踪外部频率。");
        bool dualTone = sweepConfig.AxisType == SweepAxisType.Frequency && sweepConfig.ToneSource != SweepToneSource.Sine;
        double toneOffsetDb = ValidateToneSource(sweepConfig, axisPoints, sampleRate);
        var gen = new SignalGeneratorDsp();
        var dut = new VirtualDutProcessor();
        var rawPoints = new List<FrequencyResponsePoint>(axisPoints.Length);
        double calOffsetDb = AudioMetricsAnalyzer.ComputeCalibrationGainOffsetDb(
            sweepConfig.InputFullScaleVoltageVrms, sweepConfig.OutputFullScaleVoltageVrms);

        foreach (double xVal in axisPoints)
        {
            double f = dualTone ? ResolveTonePair(sweepConfig,xVal).Tracking : sweepConfig.AxisType == SweepAxisType.Frequency ? xVal : Math.Clamp(sweepConfig.FixedFrequencyForLevelSweepHz, 5, sampleRate * 0.45);
            bool regulate = sweepConfig.EnableTargetRegulation && sweepConfig.AxisType == SweepAxisType.Frequency;
            double genLevel = ClampDriveLevel(sweepConfig, sweepConfig.AxisType == SweepAxisType.Level ? xVal : sweepConfig.SweepLevelDbfs, regulate);
            int maxIters = regulate ? 5 : 1;
            double tol = Math.Max(0.02, sweepConfig.RegulationToleranceDb);

            double ch1Db = -180, ch2Db = -180, ch1Phase = 0, ch2Phase = 0, refPhase = 0;
            double actualIssuedLevel = genLevel;
            RegulationOutcome regOutcome = regulate ? RegulationOutcome.NotConverged : RegulationOutcome.NotRequested;
            double regErrorDb = 0.0;
            bool hitClampLimit = false;

            double[] dstL = Array.Empty<double>();
            double[] dstR = Array.Empty<double>();
            int settleSamples = Math.Clamp((int)(sampleRate * Math.Max(0.15, 10.0 / f)), 4096, 32768);
            int measureSamples = sweepConfig.ReadingWindowMs > 0
                ? GetReadingSamples(sweepConfig, sampleRate, f)
                : Math.Clamp((int)(sampleRate * Math.Max(0.10, 8.0 / f)), 4096, 16384);

            // 每一轮都重新生成激励并让模型响应，保留分析窗口前的过渡段，避免把启动过程当作稳态幅相。
            for (int iter = 0; iter < maxIters; iter++)
            {
                actualIssuedLevel = genLevel;
                gen.Reset();
                dut.Reset();
                var genCfg = CreateDrive(sweepConfig, f, xVal, actualIssuedLevel, dualTone);

                int total = settleSamples + measureSamples;
                var srcL = new double[total];
                var srcR = new double[total];
                dstL = new double[total];
                dstR = new double[total];

                gen.FillBlock(genCfg, sampleRate, srcL, srcR);
                dut.ProcessBlock(dutConfig, SignalGeneratorDsp.DbfsToLinearPeak(actualIssuedLevel), sampleRate, srcL, srcR, dstL, dstR);

                (_, ch1Db, ch1Phase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(dstL.AsSpan(settleSamples), sampleRate, f);
                (_, ch2Db, ch2Phase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(dstR.AsSpan(settleSamples), sampleRate, f);
                (_, _, refPhase) = AudioMetricsAnalyzer.ExtractSingleToneLockIn(srcL.AsSpan(settleSamples), sampleRate, f);

                if (!regulate) break;

                // 误差统一定义为 (实测 - 目标)：负值代表实测低于目标，正值代表高于目标
                regErrorDb = (sweepConfig.TrackingChannel == InputChannelSelection.Channel2 ? ch2Db : ch1Db)
                    - sweepConfig.TargetRegulatedLevelDbfs;
                if (Math.Abs(regErrorDb) <= tol)
                {
                    regOutcome = RegulationOutcome.Converged;
                    break;
                }

                double desiredNext = actualIssuedLevel - regErrorDb;
                if (desiredNext > sweepConfig.RegulationMaxGeneratorDbfs || desiredNext < sweepConfig.RegulationMinGeneratorDbfs)
                {
                    hitClampLimit = true;
                    double clamped = Math.Clamp(desiredNext, sweepConfig.RegulationMinGeneratorDbfs, sweepConfig.RegulationMaxGeneratorDbfs);
                    if (Math.Abs(clamped - actualIssuedLevel) < 1e-4)
                    {
                        regOutcome = RegulationOutcome.LimitReached;
                        break;
                    }
                    genLevel = clamped;
                }
                else
                {
                    genLevel = desiredNext;
                }
            }

            if (regulate && regOutcome != RegulationOutcome.Converged)
            {
                regOutcome = hitClampLimit ? RegulationOutcome.LimitReached : RegulationOutcome.NotConverged;
                if (sweepConfig.AbortOnRegulationFailure)
                {
                    throw new SweepMeasurementException(
                        $"频点 {f:F1} Hz 目标调节未达标（{regOutcome}）：目标 {sweepConfig.TargetRegulatedLevelDbfs:F2} dBFS，实测 {ch1Db:F2} dBFS。");
                }
            }

            // 用同一轮的响应计算失真和增益，并由激励的参考相位求两路相对相位，确保分子与分母属于同一组实验条件。
            var af = sweepConfig.AnalyzerFilter;
            var thd = AudioMetricsAnalyzer.AnalyzeThdPlusN(
                dstL.AsSpan(settleSamples), dstR.AsSpan(settleSamples), sampleRate, f,
                bwLowHz: af?.HighPassHz ?? 20.0,
                bwHighHz: af?.LowPassHz ?? 20000.0,
                residualWeighting: af?.ResidualWeighting ?? AnalyzerWeighting.Flat,
                signalWeighting: af?.Weighting ?? AnalyzerWeighting.Flat,
                lowPassType: af?.LowPassType ?? LowPassFilterType.Butterworth8,
                thdReference: af?.ThdReference ?? ThdReferenceMode.TotalRmsIec);
            double toneLevel = actualIssuedLevel + toneOffsetDb;
            double ch1Gain = ch1Db - toneLevel + calOffsetDb;
            double ch2Gain = ch2Db - toneLevel + calOffsetDb;
            double rel1 = NormalizeAngleDeg(ch1Phase - refPhase);
            double rel2 = NormalizeAngleDeg(ch2Phase - refPhase);
            bool channelDifference = sweepConfig.AxisType == SweepAxisType.Phase;
            double measuredPhase = channelDifference ? WrapChannelDifference(rel2 - rel1) : rel1;

            rawPoints.Add(new FrequencyResponsePoint(
                f, ch1Db, ch2Db, ch1Gain, ch2Gain, ch1Gain, ch2Gain,
                channelDifference ? null : rel1, channelDifference ? measuredPhase : rel2, measuredPhase,
                XValue: xVal,
                Ch1ThdNPercent: !dualTone && thd.Ch1.HasValidSignal ? thd.Ch1.ThdNRatioPercent : double.NaN,
                Ch1ThdNDb: !dualTone && thd.Ch1.HasValidSignal ? thd.Ch1.ThdNRatioDb : double.NaN,
                Coherence: null,
                IsValid: true,
                ActualGeneratorLevelDbfs: actualIssuedLevel,
                RegulationStatus: regOutcome,
                RegulationErrorDb: regulate ? regErrorDb : 0.0,
                Ch2ThdNPercent: !dualTone && thd.Ch2.HasValidSignal ? thd.Ch2.ThdNRatioPercent : double.NaN,
                Ch2ThdNDb: !dualTone && thd.Ch2.HasValidSignal ? thd.Ch2.ThdNRatioDb : double.NaN,
                ExcitationToneDbfs: toneLevel));
        }

        var reference = sweepConfig.AxisType == SweepAxisType.Phase
            ? SweepPhaseReferenceMode.Ch2RelativeToCh1 : SweepPhaseReferenceMode.SynchronousExcitation;
        return BuildSummary(rawPoints, sweepConfig.ReferenceFrequencyHz, reference, sweepConfig.TrackingChannel);
    }

    // 闭环可用的上下限来自调节配置；普通扫描按输出范围限幅，实际下发值会影响该点增益的分母。
    private static double ClampDriveLevel(FrequencySweepConfig cfg, double level, bool regulate) =>
        regulate ? Math.Clamp(level, cfg.RegulationMinGeneratorDbfs, cfg.RegulationMaxGeneratorDbfs)
                 : Math.Clamp(level, -100.0, 0.0);

    // 【双音模式合法性校验与单音峰值折算（dB）】
    // 当双音以和信号（Sum）共用满量程峰值预算时，设 A/B 两音幅度比为 1 : r（例如等幅 r = 1，或 SMPTE IMD 4:1 时 r = 0.25）：
    // A 音分得总峰值的 1/(1+r)，B 音分得 r/(1+r)。等幅双音中每个单音比总峰值低 20·log10(0.5) ≈ -6.02 dB；
    // 后续计算被跟踪单音的增益时必须扣除这个分配偏置 toneOffsetDb，才能还原真实单音增益！
    private static double ValidateToneSource(FrequencySweepConfig cfg, double[] frequencies, int sampleRate)
    {
        if (cfg.AxisType == SweepAxisType.GeneratorOffset && frequencies.Any(x => !double.IsFinite(x) || Math.Abs(x) > .9))
            throw new SweepMeasurementException("Generator offset must be between −0.9 and +0.9 FS.");
        if (cfg.AxisType != SweepAxisType.Frequency || cfg.ToneSource == SweepToneSource.Sine || cfg.UseExternalFrequency)
            return 0;
        if (!double.IsFinite(cfg.CompanionToneHz) || cfg.CompanionToneHz < 5 || cfg.CompanionToneHz > sampleRate * 0.45)
            throw new SweepMeasurementException("双音的固定频率超出当前采样率允许范围。");
        // 有限读窗 N 的频率分辨率 Δf = Fs/N；要求两音至少间隔 4·Δf，避免窗主瓣互串干扰锁相提取。
        var pairs = frequencies.Select(x => ResolveTonePair(cfg,x)).ToArray();
        if (pairs.Any(p => !double.IsFinite(p.A) || !double.IsFinite(p.B) || Math.Min(p.A,p.B) < 5 || Math.Max(p.A,p.B) > sampleRate * .45))
            throw new SweepMeasurementException("The selected mean and difference place a tone outside the generator bandwidth.");
        if (pairs.Any(p => Math.Abs(p.A-p.B) < 4.0 * sampleRate / GetReadingSamples(cfg, sampleRate, p.Tracking)))
            throw new SweepMeasurementException("扫描点与双音的固定频率间隔过小，请修改点表或加长采样窗。");

        // 计算被跟踪单音相对双音总峰值预算的幅值衰减（dB，非正数）
        var pair = pairs[0];
        double ratio = SignalGeneratorDsp.DbfsToLinearPeak(pair.RatioDb);
        double fraction = (pair.Tracking == pair.A ? 1 : ratio) / (1 + ratio);
        return 20 * Math.Log10(fraction);
    }

    // DFD uses two equal-amplitude tones separated by the specified difference.
    // Track the lower carrier while retaining the user-selected mean/difference on X.
    private static (double A,double B,double Tracking,double RatioDb) ResolveTonePair(FrequencySweepConfig cfg,double x)
    {
        double fixedHz = cfg.CompanionToneHz;
        // 各双音模式对横轴有不同定义（DFD 中心频率 / DFD 差频 / SMPTE IMD 4:1 频点 1 或 2 / 普通双音 A 或 B），
        // 返回 (音 A 频率 Hz, 音 B 频率 Hz, 锁相跟踪频率 Hz, B 相对 A 的电平比 dB)。
        return cfg.ToneSource switch
        {
            SweepToneSource.DfdMeanFrequency => (x-fixedHz/2,x+fixedHz/2,x-fixedHz/2,0),
            SweepToneSource.DfdDifferenceFrequency => (fixedHz-x/2,fixedHz+x/2,fixedHz-x/2,0),
            SweepToneSource.ImdFrequency1 => (x,fixedHz,x,-20*Math.Log10(4)),
            SweepToneSource.ImdFrequency2 => (fixedHz,x,x,-20*Math.Log10(4)),
            SweepToneSource.DualToneB => (fixedHz,x,x,cfg.DualToneRatioDb),
            _ => (x,fixedHz,x,cfg.DualToneRatioDb)
        };
    }

    private static GeneratorConfig CreateDrive(FrequencySweepConfig cfg, double frequency, double x, double level, bool dualTone, GeneratorConfig? original = null)
    {
        // 按频点克隆驱动配置，只覆盖本次扫描要改变的物理量，其余硬件设置（如声道路由/平衡输出）原样继承。
        var drive = original?.Clone() ?? new GeneratorConfig();
        drive.IsEnabled = true;
        drive.Waveform = dualTone ? GeneratorWaveform.DualTone : GeneratorWaveform.Sine;
        var pair = ResolveTonePair(cfg,x);
        drive.FrequencyHz = dualTone ? pair.A : frequency;
        drive.SecondaryFrequencyHz = dualTone ? pair.B : frequency;
        drive.DualToneSecondaryRatioDb = pair.RatioDb;
        drive.DualToneMode = DualToneRoutingMode.Sum;
        if (cfg.EnableTargetRegulation && cfg.RegulationSearchSteps.HasValue) drive.LinkChannelLevels = true;
        if (cfg.AxisType == SweepAxisType.Phase) drive.Channel2PhaseOffsetDeg = x;
        if (cfg.AxisType == SweepAxisType.GeneratorOffset) drive.DcOffsetFs = x;
        drive.LevelDbfs = level;
        return drive;
    }

    /// <summary>
    /// 计算频点 <paramref name="frequencyHz"/>（Hz）所需的单次读数窗口长度（单位：samples）。
    /// 自动模式结合 APx500 三档读速（4/16/64 Hz）与“至少 6 个完整周期、至少 60 ms / 2048 点”约束，
    /// 并向上取整到**整数个信号周期**，消除非整周期截断带来的相位相关 RMS 纹波。
    /// </summary>
    public static int GetReadingSamples(FrequencySweepConfig cfg, int sampleRate, double frequencyHz)
    {
        // 显式读窗取指定时长、60 ms、6 个周期中最大者，最后按环形缓冲容量和 2048 点下限钳制。
        if (cfg.ReadingWindowMs > 0)
        {
            double seconds = Math.Max(Math.Max(0.06, 6.0 / frequencyHz), cfg.ReadingWindowMs / 1000.0);
            return Math.Clamp((int)Math.Ceiling(sampleRate * seconds), 2048, AudioEngineManager.RingCapacity);
        }

        // A fractional period leaves a phase-dependent error in the squared-sample
        // average, especially when the tone also carries a DC offset.
        // 自动窗按整数周期取整：非整周期正弦波的平方均值会随初始相位上下波动（尤其在叠加直流偏置时更明显）。
        double autoSeconds = Math.Max(Math.Max(0.06, 2048.0 / sampleRate), 1.0 / SelectAutoSteppedReadingRateHz(frequencyHz));
        double cycles = Math.Ceiling(autoSeconds * frequencyHz);
        int samples = (int)Math.Round(Math.Max(6, cycles) * sampleRate / frequencyHz);
        return Math.Clamp(samples, 2048, AudioEngineManager.RingCapacity);
    }

    // 【信号有效性双重校验】
    // 1. 目标频点单音电平不得低于底噪阈值 minValidSignalDbfs（防断线/静音误读）；
    // 2. 扣除直流偏置后，总交流电平不得比目标单音高出 maxOtherEnergyDb（默认 20 dB），
    //    防系统混音、工频干扰或尚未切过来的上一频点能量占主导时误记脏点。
    private static string? GetToneError(
        ReadOnlySpan<double> samples, double targetFreqHz, double toneLevelDbfs,
        double minValidSignalDbfs, double maxOtherEnergyDb = 20.0)
    {
        if (!double.IsFinite(toneLevelDbfs) || toneLevelDbfs < minValidSignalDbfs)
            return $"频点 {targetFreqHz:F1} Hz 未检测到有效信号（实测 {toneLevelDbfs:F1} dBFS，低于阈值 {minValidSignalDbfs:F1} dBFS）。";

        // 先减均值去掉直流，再比较总交流能量与目标音；否则扫直流偏置（GeneratorOffset）时会被误报杂波过大。
        double mean = 0.0;
        for (int i = 0; i < samples.Length; i++) mean += samples[i];
        mean /= samples.Length;

        double sumSq = 0.0;
        for (int i = 0; i < samples.Length; i++) { double ac = samples[i] - mean; sumSq += ac * ac; }
        double totalAes17Linear = Math.Sqrt(sumSq / samples.Length) * AudioMetricsAnalyzer.Sqrt2;
        double totalDbfs = SignalGeneratorDsp.LinearToDbfs(totalAes17Linear);

        if (totalDbfs - toneLevelDbfs > maxOtherEnergyDb)
            return $"频点 {targetFreqHz:F1} Hz 读数无效：窗口能量由非目标频点主导（总电平 {totalDbfs:F1} dBFS vs 目标频点 {toneLevelDbfs:F1} dBFS）。";
        return null;
    }

    private static SweepPhaseReferenceMode ResolvePhaseReferenceMode(SweepPhaseReferenceMode requested, AudioCaptureSnapshot snap)
    {
        // 先判断快照是否携带等长的同步参考 SyncReference、以及是否具备独立双输入，再解析最终有效的相位参考模式。
        bool hasSync = snap.SyncReference is not null && snap.SyncReference.Length == snap.Left.Length;
        return requested switch
        {
            SweepPhaseReferenceMode.None => SweepPhaseReferenceMode.None,
            SweepPhaseReferenceMode.SynchronousExcitation => hasSync ? SweepPhaseReferenceMode.SynchronousExcitation : SweepPhaseReferenceMode.None,
            SweepPhaseReferenceMode.Ch2RelativeToCh1 => snap.HasDualChannel ? SweepPhaseReferenceMode.Ch2RelativeToCh1 : SweepPhaseReferenceMode.None,
            SweepPhaseReferenceMode.Auto => hasSync ? SweepPhaseReferenceMode.SynchronousExcitation : (snap.HasDualChannel ? SweepPhaseReferenceMode.Ch2RelativeToCh1 : SweepPhaseReferenceMode.None),
            _ => SweepPhaseReferenceMode.None
        };
    }

    // 相位标签标明哪个输入相对哪个参考，滞后的正弦按负角度报告（lag < 0°）。
    public static string DescribePhaseReference(SweepPhaseReferenceMode mode) => mode switch
    {
        SweepPhaseReferenceMode.SynchronousExcitation => "Ch1 rel SyncRef (lag < 0°)",
        SweepPhaseReferenceMode.Ch2RelativeToCh1 => "Ch2 rel Ch1 (lag < 0°)",
        _ => "Phase N/A (No Sync Reference)"
    };

    // CSV 列名携带相同的参考关系，使导出的角度可追溯到同步激励或通道 1。
    public static string GetCsvPhaseColumnName(SweepPhaseReferenceMode mode) => mode switch
    {
        SweepPhaseReferenceMode.SynchronousExcitation => "Phase_Deg_Ch1_Rel_SyncRef",
        SweepPhaseReferenceMode.Ch2RelativeToCh1 => "Phase_Deg_Ch2_Rel_Ch1",
        _ => "Phase_Deg_Unavailable"
    };

    /// <summary>
    /// 汇总扫频点列：按最接近 <paramref name="referenceFrequencyHz"/>（对数频率距离最近）的点作 0 dB 相对归一化，
    /// 统计通带最小/最大偏差与峰峰值起伏，向高低频两侧搜索 −3 dB 截止频率，并统计未达标调节点数。
    /// </summary>
    public static FrequencyResponseSummary BuildSummary(
        IReadOnlyList<FrequencyResponsePoint> rawPoints,
        double referenceFrequencyHz,
        SweepPhaseReferenceMode effectivePhaseReference = SweepPhaseReferenceMode.None,
        InputChannelSelection trackingChannel = InputChannelSelection.Channel1,
        bool useMeasuredLevel = false)
    {
        string phaseDesc = DescribePhaseReference(effectivePhaseReference);
        if (rawPoints.Count == 0)
            return new FrequencyResponseSummary(Array.Empty<FrequencyResponsePoint>(), 0, 0, 0, null, null, effectivePhaseReference, phaseDesc, null, 0);

        // 外部频率跟踪因未知源电平故使用输入 dBFS，本机扫频使用已标定的物理电压增益 dB；两路各自独立归零。
        double InputValue(FrequencyResponsePoint p, bool ch2) => useMeasuredLevel
            ? (ch2 ? p.Ch2LevelDbfs : p.Ch1LevelDbfs)
            : (ch2 ? p.Ch2GainDb : p.Ch1GainDb);
        // 按对数频率距 |ln(f / f_ref)| 度量接近程度（例如 500 Hz 与 2000 Hz 相对 1000 Hz 等距，均为 1 倍频程）。
        double ReferenceDistance(FrequencyResponsePoint p) =>
            Math.Abs(Math.Log(Math.Max(p.FrequencyHz, 1) / Math.Max(referenceFrequencyHz, 1)));
        double Reference(bool ch2)
        {
            var p = rawPoints.Where(x => double.IsFinite(InputValue(x, ch2))).MinBy(ReferenceDistance);
            return p is null ? double.NaN : InputValue(p, ch2);
        }

        double refCh1 = Reference(false), refCh2 = Reference(true);
        var normalized = rawPoints.Select(p => p with
        {
            Ch1RelativeDb = InputValue(p, false) - refCh1,
            Ch2RelativeDb = InputValue(p, true) - refCh2
        }).ToArray();

        // 按频率升序排序后从参考点向低频及高频两侧搜索 -3 dB 交点；返回结果中的 Points 仍保留用户原始扫描顺序（支持倒扫）。
        bool trackCh2 = trackingChannel == InputChannelSelection.Channel2;
        var sorted = normalized
            .Select(p => trackCh2 ? p with { Ch1RelativeDb = p.Ch2RelativeDb } : p)
            .Where(p => double.IsFinite(p.Ch1RelativeDb))
            .OrderBy(p => p.FrequencyHz).ToArray();
        double minDev = sorted.Length == 0 ? double.NaN : sorted.Min(p => p.Ch1RelativeDb);
        double maxDev = sorted.Length == 0 ? double.NaN : sorted.Max(p => p.Ch1RelativeDb);
        int refIdx = sorted.Length == 0 ? -1 : Array.IndexOf(sorted, sorted.MinBy(ReferenceDistance));
        double? lowMinus3 = refIdx < 0 ? null : FindCutoffFrequency(sorted, refIdx, searchHighSide: false, thresholdDb: -3.0);
        double? highMinus3 = refIdx < 0 ? null : FindCutoffFrequency(sorted, refIdx, searchHighSide: true, thresholdDb: -3.0);
        int unmetCount = normalized.Count(p => p.RegulationStatus is RegulationOutcome.LimitReached or RegulationOutcome.NotConverged);

        return new FrequencyResponseSummary(normalized, minDev, maxDev, maxDev - minDev, lowMinus3, highMinus3, effectivePhaseReference, phaseDesc, null, unmetCount);
    }

    // 从参考点索引 refIdx 向低频或高频搜索首次跌破 thresholdDb（如 -3 dB）的相邻点对，
    // 在伯德图坐标系（dB vs log10(f)）下做线性插值估算精确截止频率（Hz）。
    private static double? FindCutoffFrequency(IReadOnlyList<FrequencyResponsePoint> points, int refIdx, bool searchHighSide, double thresholdDb)
    {
        int step = searchHighSide ? 1 : -1;
        for (int i = refIdx; i + step >= 0 && i + step < points.Count; i += step)
        {
            double y1 = points[i].Ch1RelativeDb;
            double y2 = points[i + step].Ch1RelativeDb;
            // 在相邻两点之间按 dB 对 log₁₀(f) 线性插值，符合一阶/多阶滤波器在伯德图上的直线滚降特征。
            if (y1 >= thresholdDb && y2 < thresholdDb)
            {
                double t = (thresholdDb - y1) / (y2 - y1);
                double logF1 = Math.Log10(Math.Max(points[i].FrequencyHz, 1.0));
                double logF2 = Math.Log10(Math.Max(points[i + step].FrequencyHz, 1.0));
                return Math.Pow(10.0, logF1 + t * (logF2 - logF1));
            }
        }
        return null;
    }

    private static double WrapChannelDifference(double degrees)
    {
        double turns = degrees / 360.0 + 0.5;
        return (turns - Math.Floor(turns) - 0.5) * 360.0;
    }

    /// <summary>将任意角度（单位：deg）规范折叠到半开主值区间 <c>(-180°, +180°]</c>（例如 350° → −10°，−180° → +180°）。</summary>
    public static double NormalizeAngleDeg(double deg)
    {
        // 相差整数圈（360°）表示同一相位，双模运算保证正负角度均正确折叠，再把 -180° 统一到 +180°。
        double wrapped = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return wrapped <= -180.0 ? 180.0 : wrapped;
    }
}

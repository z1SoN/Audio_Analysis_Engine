// ============================================================================
// 《模块导读》Dsp/Bx71SweepWorkflow.cs —— 扫频全流程数据契约与四阶段编排（准备 / 加窗对齐 / 开环切片 / 结果呈现）
// ============================================================================
// 【在内核中的定位】
// - 上游：桌面端扫频控制界面及 BX71 板端守护进程（两者共享完全相同的请求/应答 record 与纯函数工作流）。
// - 下游：协调 StereoSweepDrive、SignalPathEqualizer、PilotSweep、SweepAlignment、ContinuousSweepAnalyzer、
//   ChirpResultMath 与 ChirpBenchMath 完成从“激励生成”到“派生曲线输出”的端到端扫频流水线。
// - 解决的核心问题：把原本分散在本地 UI 与远端板卡之间的四个关键业务阶段标准化为无状态、可序列化的数据契约，
//   使同一套算法既能在本机直接运行，也能经 Bx71Sweep 的 JSON+Base64 协议透明地卸载到硬件分析板执行。
//
// 【直观类比 -> 四阶段流水线】
// - 就像一套标准化自动测试产线的四个工位：
//   1. Prepare（备料）：生成立体声扫频激励，按需叠加输出均衡 EQ（补齐 FIR 拖尾）或拼接开环导频音；
//   2. Window（对位裁切）：给录音施加输入均衡与模拟路径滤波，再按固定偏移/虚拟同步/互相关对齐出有效扫频窗口；
//   3. OpenLoop（开环拆包）：无硬件同步时，靠 PilotSweep 同时在参考 WAV 与录音 WAV 中定位导频并按时钟比切片重采样；
//   4. Present（质检制表）：从核心频响结果派生各模式相位（Relative/Excess/Wrapped 等）、偏差、失真乘积与互相关曲线。
//
// 【初学者推荐阅读顺序】
// 1. 先浏览文件上半部分的 Request/Reply record，明确各阶段传入和产出的物理信号与配置；
// 2. 再依次读 Prepare() → Window() → OpenLoop() → Present() 四个无状态静态方法。
// ============================================================================
using System.Text.Json.Serialization;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// 单通道扫频分析请求：包含录音波形、参考激励、通道标识（是否右声道）、输入增益标定（dB）以及可选串扰/导频频偏元数据。
public sealed record Bx71SweepChannelRequest(double[] Recorded, double[] Reference, string SourceDescription,
    bool Right, double InputGainDb, int LeakageOffsetSamples = 0, double[]? Leakage = null,
    double? PilotShiftPercent = null);

// 完整扫频分析请求（主通道必填、副通道可选，若带 Presentation 设置则在板端一步产出派生曲线减少往返）。
public sealed record Bx71SweepRequest(ContinuousSweepConfig Config, int SampleRate, Bx71SweepChannelRequest Primary,
    Bx71SweepChannelRequest? Secondary, Bx71SweepPresentationSettings? Presentation = null, bool RequireSecondary = false);

// 完整扫频分析应答：包含主/副通道扫频结果、副通道告警、可选派生呈现对象，以及 LogChirp 直流前导样本数。
public sealed record Bx71SweepReply(ContinuousSweepResult Primary, ContinuousSweepResult? Secondary,
    string? SecondaryWarning = null, Bx71SweepPresentation? Presentation = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] int? LogChirpDcPrefixSamples = null);

// 阶段 1（准备激励）请求/应答：区分在线回放模式与离线 WAV 导出模式（ExportWav=true 时按配置拼接导频音）。
public sealed record Bx71SweepPrepareRequest(ContinuousSweepConfig Config, int OutputRate, int InputRate,
    bool OutputCh1, bool OutputCh2, bool ExportWav = false, PathEqSettings? OutputEq = null, bool CheckVirtualSync = false);
public sealed record Bx71SweepPrepareReply(StereoSweepDrive Output, StereoSweepDrive Reference,
    bool MonoExport = false, bool SharedReference = false, double[]? VirtualSyncReference = null,
    double? VirtualReferencePeak = null);

// 阶段 2（输入滤波与时间窗口对齐）请求/应答：支持手动起点、虚拟环回精确对齐、共享参考直通与互相关自动对齐。
public sealed record Bx71SweepWindowRequest(double[] Left, double[] Right, double[]? SyncReference,
    double[] LeftReference, double[] RightReference, int SampleRate, bool SelectedRight,
    AnalyzerFilterConfig Filter, int? StartSample, int? SampleCount, bool CheckVirtualSync, bool SharedReference,
    PathEqSettings? InputEq = null, double[]? VirtualSyncReference = null);
public sealed record Bx71SweepWindowReply(double[] Left, double[] Right, double[]? MeasuredReference = null, bool Synchronous = false);

// 阶段 3（开环导频切片）请求/应答：返回对齐并校正时钟漂移后的参考/录音切片，以及供下一轮迭代续扫的游标偏移。
public sealed record Bx71SweepOpenLoopRequest(double[] ReferenceLeft, double[] ReferenceRight, int ReferenceChannels,
    double[] Left, double[] Right, int InputChannels, int SampleRate, ContinuousSweepConfig Config,
    int Iteration = 1, int ReferenceFrom = 0, int InputFrom = 0, PathEqSettings? InputEq = null);
public sealed record Bx71SweepOpenLoopReply(double[] ReferenceLeft, double[] ReferenceRight, double[] Left,
    double[] Right, string Source, int ReferenceFrom, int InputFrom, double? LeftShift = null, double? RightShift = null);

// 阶段 4（结果呈现与派生曲线）配置/请求/应答：汇总相位、频响偏差、失真分量电平/比值及激励电平曲线。
public sealed record Bx71SweepPresentationSettings(bool SelectedRight, bool OpenLoop, double? ExcessMinHz, double? ExcessMaxHz,
    BenchChirpResultSettings? Deviation = null, BenchChirpResultSettings? ProductLevel = null,
    BenchChirpResultSettings? ProductRatio = null, double GainCalibrationDb = 0);
public sealed record Bx71SweepPresentationRequest(ContinuousSweepResult Primary, ContinuousSweepResult? Secondary,
    Bx71SweepPresentationSettings Settings);
public sealed record Bx71SweepPresentation(Dictionary<ContinuousPhaseMode, ContinuousPhaseCapture> Phases,
    Dictionary<string, BenchTrace> PrimaryDerived, Dictionary<string, BenchTrace>? SecondaryDerived,
    double[] PrimaryExcitationDbfs, Bx71SweepPresentationSettings? Settings = null);

public static class Bx71SweepWorkflow
{
    // 阶段 1：生成扫频激励与参考信号。
    // 关键设计细节（初学者容易困惑）：
    // 1. 当输出采样率 OutputRate ≠ 输入采样率 InputRate 时，回放用 OutputRate，但分析用的 Reference 需重采样到 InputRate；
    // 2. 启用 OutputEq（输出路径均衡）时，参考信号 Reference 必须保留在 EQ 之前的“干信号”节点，而实际播放的 Output
    //    需在末尾补足 SignalPathEqualizer.TailLengthSamples 个零样本，防止 FIR 均衡器的冲激响应拖尾被截断。
    public static Bx71SweepPrepareReply Prepare(Bx71SweepPrepareRequest request)
    {
        var cfg = BenchFastSweep.WithTableBand(request.Config, Math.Min(request.OutputRate, request.InputRate));
        ContinuousSweepAnalyzer.CheckStopFrequency(cfg.StopFrequencyHz, Math.Min(request.OutputRate, request.InputRate));
        var drive = StereoSweepDrive.Generate(cfg, request.OutputRate, request.OutputCh1, request.OutputCh2);
        if (!request.ExportWav)
        {
            var reference = drive.AtSampleRate(request.OutputRate, request.InputRate);
            var output = drive;
            double[]? sync = null;
            double? virtualReferencePeak = null;
            if (request.OutputEq != null)
            {
                // The ADC reference stays at the same pre-EQ node used by the local sweep. Keep the
                // processed waveform and its complete FIR tail for playback, including a staggered Ch2.
                var playbackLeft = new double[checked(drive.Left.Length + SignalPathEqualizer.TailLengthSamples)];
                var playbackRight = new double[playbackLeft.Length];
                drive.Left.CopyTo(playbackLeft, 0);
                drive.Right.CopyTo(playbackRight, 0);
                new SignalPathEqualizer().Process(request.OutputEq, request.OutputRate, playbackLeft, playbackRight);
                output = new(playbackLeft, playbackRight, drive.LeftEnabled, drive.RightEnabled);
                if (request.CheckVirtualSync)
                {
                    sync = output.AtSampleRate(request.OutputRate, request.InputRate).Reference(false);
                    // 虚拟 DUT 的非线性失真模型使用未加 EQ 的原始发生器峰值作为满幅标度。
                    // The virtual DUT's nonlinear coefficients use the dry generator peak.
                    virtualReferencePeak = Math.Max(drive.Left.Max(double.Abs), drive.Right.Max(double.Abs));
                }
            }
            return new(output, reference, SharedReference: ReferenceEquals(reference.Reference(false), reference.Reference(true)),
                VirtualSyncReference: sync, VirtualReferencePeak: virtualReferencePeak);
        }

        // 离线导出 WAV 模式：若开启导频，则在扫频前自动拼接导频音与静音间隙
        bool mono = ReferenceEquals(drive.Left, drive.Right);
        double[] WithPilot(double[] samples) => cfg.Pilot.Enabled ? PilotSweep.Generate(samples, request.OutputRate, cfg.Pilot) : samples;
        var first = WithPilot(drive.Reference(false));
        var left = drive.LeftEnabled ? first : new double[first.Length];
        var right = drive.RightEnabled ? (mono || !drive.LeftEnabled ? first : WithPilot(drive.Right)) : new double[first.Length];
        return new(new(mono ? first : left, right, drive.LeftEnabled, drive.RightEnabled), drive, mono);
    }

    // 阶段 2：对采集到的左右声道执行输入路径均衡、带宽/计权滤波，并裁切出与参考激励对齐的扫频时间窗。
    // 四种对齐分支优先级（从最精确到通用兜底）：
    // 1. 显式 StartSample：直接使用调用方给定的起始样本偏移；
    // 2. CheckVirtualSync：在虚拟环回场景下，在 SyncReference 中精确字节级匹配参考序列，保证零样本误差的绝对相位参考；
    // 3. SharedReference：若外部硬件回采了与录音等长的同步参考轨，直接原样返回并标记 Synchronous=true；
    // 4. 通用互相关对齐：调用 SweepAlignment.FindDelay 估计延时，并向前多留 10 ms（Fs / 100）前导安全裕量。
    public static Bx71SweepWindowReply Window(Bx71SweepWindowRequest request)
    {
        var (left, right) = (request.Left, request.Right);
        // 若左右声道共享同一数组引用，必须先克隆右声道，防止原地滤波（ProcessInPlace）把同一份数据重复滤两次！
        if (ReferenceEquals(left, right)) right = (double[])right.Clone();
        if (request.InputEq != null)
            new SignalPathEqualizer().Process(request.InputEq, request.SampleRate, left, right);
        ContinuousSweepAnalyzer.ApplySignalPathFilters(left, request.SampleRate, request.Filter, false);
        ContinuousSweepAnalyzer.ApplySignalPathFilters(right, request.SampleRate, request.Filter, true);
        var measuredReference = request.SelectedRight ? request.RightReference : request.LeftReference;
        int start;
        if (request.StartSample is int fixedStart)
            start = fixedStart;
        else if (request.CheckVirtualSync && request.SyncReference is { } sync)
        {
            var expected = request.VirtualSyncReference ?? request.LeftReference;
            start = sync.AsSpan().IndexOf(expected.AsSpan(0, 64));
            if (start < 0 || sync.Length - start < expected.Length ||
                !sync.AsSpan(start, expected.Length).SequenceEqual(expected))
                throw new InvalidOperationException("未捕获到完整的同步 Chirp 参考，无法确定相位参考。");
        }
        else if (request.SharedReference && request.SyncReference is { } shared && shared.Length == left.Length)
            return new(left, right, shared, true);
        else
        {
            var recorded = request.SelectedRight ? right : left;
            int detectedStart = SweepAlignment.FindDelay(measuredReference, recorded);
            start = Math.Max(0, detectedStart - request.SampleRate / 100);
            if (recorded.Length - start < measuredReference.Length) start = 0;
        }

        int end = request.SampleCount is int count ? checked(start + count) : left.Length;
        if (start == 0 && end == left.Length) return new(left, right, Synchronous: request.CheckVirtualSync && request.SyncReference != null);
        return new(left[start..end], right[start..end], Synchronous: request.CheckVirtualSync && request.SyncReference != null);
    }

    // 阶段 3：开环 WAV 扫频的导频检索、时钟漂移估计与自动切片。
    // 数据流：参考 WAV 定位 referencePilot -> 录音 WAV 定位 left/right -> 选定触发声道计算时钟比 ratio = f_meas / f_ref ->
    // 按 ratio 截取 Chirp 并可选重采样校正 -> 返回本次切片及下一次迭代的续扫游标（ReferenceFrom / InputFrom）。
    public static Bx71SweepOpenLoopReply OpenLoop(Bx71SweepOpenLoopRequest request)
    {
        int rate = request.SampleRate;
        var cfg = request.Config;
        var options = cfg.Pilot;
        var leftInput = request.Left;
        var rightInput = request.Right;
        if (request.InputEq != null)
        {
            leftInput = (double[])leftInput.Clone();
            rightInput = (double[])rightInput.Clone();
            new SignalPathEqualizer().Process(request.InputEq, rate, leftInput, rightInput);
        }
        var drive = new StereoSweepDrive(request.ReferenceLeft, request.ReferenceRight,
            request.ReferenceLeft.Any(v => v != 0), request.ReferenceChannels > 1 && request.ReferenceRight.Any(v => v != 0));
        if (!drive.LeftEnabled && !drive.RightEnabled) throw new InvalidDataException("The stimulus WAV has no excitation.");
        var leftRef = drive.Reference(false);
        var rightRef = drive.Reference(true);
        if (!options.Enabled)
            return new(leftRef, rightRef, leftInput, rightInput, $"Open loop WAV ({rate} Hz)", request.ReferenceFrom, request.InputFrom);

        // 先在干净的参考 WAV 中精确定位参考导频（触发门限放宽至标称电平 -10 dB），以获取最精确的参考频率基准
        var referencePilot = PilotSweep.Locate(leftRef, request.ReferenceFrom, rate, options with { ThresholdDbfs = options.LevelDbfs - 10 }) ??
            throw new InvalidDataException($"No reference pilot for iteration {request.Iteration}.");
        if (options.TriggerChannel == "Ch2" && request.InputChannels < 2)
            throw new InvalidDataException("The selected pilot trigger channel is unavailable.");
        var left = PilotSweep.Locate(leftInput, request.InputFrom, rate, options);
        var right = request.InputChannels < 2 ? null : PilotSweep.Locate(rightInput, request.InputFrom, rate, options);
        // 频偏百分比 = 100 * (f_meas / f_ref - 1)（单位 %）
        double? leftShift = left is null || cfg.ChirpType == ContinuousChirpType.FastSweep ? null : 100 * (left.Frequency / referencePilot.Frequency - 1);
        double? rightShift = right is null || cfg.ChirpType == ContinuousChirpType.FastSweep ? null : 100 * (right.Frequency / referencePilot.Frequency - 1);
        // 触发通道选择策略：按配置指定 Ch1/Ch2，或自动选择导频峰值更强的一路
        var pilot = options.TriggerChannel switch { "Ch1" => left, "Ch2" => right, _ => left == null || right?.Level > left.Level ? right : left };
        if (pilot == null) throw new InvalidDataException($"No pilot above threshold and within ±3% for acquisition {request.Iteration}.");
        double ratio = pilot.Frequency / referencePilot.Frequency;
        int refStart = PilotSweep.ChirpStart(referencePilot, rate, options);
        int start = PilotSweep.ChirpStart(pilot, rate, options);
        // 切片标称长度 = 纯 Chirp 长度 + 7 ms（与 PilotSweep.ChirpStart 提前扣减的 7 ms 前导余量正好互补）
        int length = ContinuousSweepAnalyzer.GenerateExcitationChirp(cfg, rate).Length + (int)Math.Round(rate * .007);
        int tail = (int)Math.Round(rate * Math.Min(cfg.ResponseTailMs / 1000.0, .045 + options.AdditionalSilenceMs / 1000));
        var refSignal = PilotSweep.Segment(leftRef, refStart, length, 0, rate, 1, false);
        var otherRef = ReferenceEquals(leftRef, rightRef) ? refSignal : PilotSweep.Segment(rightRef, refStart, length, 0, rate, 1, false);
        var first = PilotSweep.Segment(leftInput, start, length, tail, rate, ratio, options.CorrectFrequency);
        var second = request.InputChannels == 1 ? first : PilotSweep.Segment(rightInput, start, length, tail, rate, ratio, options.CorrectFrequency);
        return new(refSignal, otherRef, first, second, $"Open loop #{request.Iteration} · pilot {pilot.Frequency:F2} Hz · shift {(ratio - 1) * 100:F3}%",
            refStart + length, start + (int)Math.Round(length / ratio), leftShift, rightShift);
    }

    // 阶段 4：将核心扫频结果（Primary / Secondary）转换为界面绘图所需的全套派生曲线：
    // - Phases：遍历全部相位显示模式（开环模式缺少绝对时间基准，故相位置 null）；
    // - PrimaryDerived / SecondaryDerived：互相关（Cross Correlation）、频响偏差（Deviation）、
    //   各次谐波失真电平（Distortion Product Level）与失真比（Distortion Product Ratio）；
    // - PrimaryExcitationDbfs：由“实测电平 - 增益 + 标定偏置”反推各频点激励电平（dBFS）。
    public static Bx71SweepPresentation Present(Bx71SweepPresentationRequest request)
    {
        var settings = request.Settings;
        var first = Phase(request.Primary);
        var second = Phase(request.Secondary);
        var measured = settings.SelectedRight ? new ContinuousPhaseCapture(second, first) : new(first, second);
        var phases = new Dictionary<ContinuousPhaseMode, ContinuousPhaseCapture>();
        foreach (var mode in Enum.GetValues<ContinuousPhaseMode>())
        {
            (BenchTrace?, BenchTrace?) pair = settings.OpenLoop ? (null, null) :
                ChirpResultMath.PhaseTraces(measured, mode, settings.ExcessMinHz, settings.ExcessMaxHz);
            phases.Add(mode, new(pair.Item1, pair.Item2, mode));
        }

        Dictionary<string, BenchTrace> Derive(ContinuousSweepResult result)
        {
            var traces = new Dictionary<string, BenchTrace>();
            if (settings.Deviation == null || settings.ProductLevel == null || settings.ProductRatio == null) return traces;
            var level = result.MeasuredSpectrum is { } spectrum
                ? new BenchTrace(spectrum.Frequencies, spectrum.LevelDbfs)
                : new(result.ResponsePoints.Select(x => x.FrequencyHz).ToArray(), result.ResponsePoints.Select(x => x.IsValid ? x.Ch1LevelDbfs : double.NaN).ToArray());
            if (result.Acquired is { Length: >= 2 } input && result.Reference is { Length: > 0 } reference)
                traces["Cross Correlation"] = ChirpResultMath.CrossCorrelation(reference, input, result.SampleRate);
            void Add(string name, BenchTrace? trace)
            {
                if (trace != null) traces.Add(name, trace);
            }
            Add("Deviation", ChirpBenchMath.Deviation(level, settings.Deviation));
            BenchTrace? Product(int order) => result.ProductLevels?.GetValueOrDefault(order);
            Add("Distortion Product Level", ChirpBenchMath.Distortion(level, Product, settings.ProductLevel, false));
            Add("Distortion Product Ratio", ChirpBenchMath.Distortion(level, Product, settings.ProductRatio, true));
            return traces;
        }

        double[] excitation = request.Primary.MeasuredSpectrum is { } primarySpectrum
            ? primarySpectrum.LevelDbfs.Zip(primarySpectrum.GainDb, (level, gain) => level - gain + settings.GainCalibrationDb).ToArray()
            : request.Primary.ResponsePoints.Select(point => point.ExcitationToneDbfs).ToArray();
        return new(phases, Derive(request.Primary), request.Secondary is {} other ? Derive(other) : null, excitation, settings);
    }

    private static BenchTrace? Phase(ContinuousSweepResult? result)
    {
        if (result == null) return null;
        if (result.MeasuredSpectrum is { } spectrum) return new(spectrum.Frequencies, spectrum.PhaseDeg);
        return new(result.ResponsePoints.Select(p => p.FrequencyHz).ToArray(),
            result.ResponsePoints.Select(p => p.IsValid ? p.MeasuredPhaseDeg ?? double.NaN : double.NaN).ToArray());
    }
}

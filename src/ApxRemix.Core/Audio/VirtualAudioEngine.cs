// ============================================================================
// 《模块导读》VirtualAudioEngine.cs — 纯软件 64 位高精度虚拟环回音频引擎
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类实现 IAudioEngine，用于在没有物理声卡或需要完全可复现被测件（DUT）特性时，
//    在内存中闭环运行整条音频测量链。上游为 AudioEngineManager（虚拟夹具模式）；下游依次
//    调用 SignalGeneratorDsp（激励生成）→ SignalPathEqualizer（输出均衡）→ VirtualDutProcessor
//    （增益、谐波失真、底噪、带通滤波与通道延迟建模），最后以 StereoAudioBlock 事件发出。
// 2. 直观类比与数据契约：
//    可以把它想象成一套装在电脑里的“理想信号发生器 + 可编程模拟电路箱 + 理想 64 位 ADC”。
//    每一轮循环以固定帧长 N（blockSize）推进离散时间序列：
//      x[n]（激励源）→ 输出 EQ → y[n]（DUT 响应），
//    其中进入 DUT 之前的 x[n] 与输出 y[n] 严格共享同一个采样时钟 Fs 与样本序号，因此
//    天然具备零漂移的逐样本同步参考 ReferenceLeft，便于验证相位、群延迟与 FRF 传递函数。
// 3. 推荐阅读顺序：
//    先看 Start（确定 Fs、N 并复位 DSP 历史状态）→ 再看 RunLoop（单块信号生成、虚拟 DUT
//    处理、参考信号分流与实时墙钟节拍控制）→ 最后看参数热更新与一次性激励透传接口。
// ============================================================================
// 需要能重复验证的电路时，这个引擎用 SignalGeneratorDsp 产生输入，再经 VirtualDutProcessor 形成模拟输出。它沿设备事件接口交付数据，所以测试也能走正常的采集流程。
using System.Diagnostics;
using ApxRemix.Core.Dsp;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

/// <summary>内置高精度虚拟环回音频引擎（支持常规发生器与一次性 Chirp 激励注入）。</summary>
public sealed class VirtualAudioEngine : IAudioEngine
{
    // 【核心 DSP 状态对象与生命周期】
    // - _generator：维护连续波形相位累加器与一次性 Chirp 播放队列，跨块保持相位连续，Start() 时 Reset()。
    // - _dutProcessor：维护虚拟 DUT 的高/低通 IIR 滤波器状态与 Ch2 延迟线历史，跨块保持连续，Start() 时 Reset()。
    // - _configLock：保护 _generatorConfig 与 _dutConfig，避免 UI/测试线程改参数时模拟线程读到半更新配置。
    private readonly SignalGeneratorDsp _generator = new();
    private readonly VirtualDutProcessor _dutProcessor = new();
    private readonly object _configLock = new();

    private GeneratorConfig _generatorConfig = new();
    private VirtualDutConfig _dutConfig = new();
    private CancellationTokenSource? _cts;
    private Task? _workerTask;

    public AudioBackendMode BackendMode => AudioBackendMode.VirtualSimulator;
    public bool IsRunning { get; private set; }
    // 虚拟环回中录放同源，输入采样率 Fs 与输出采样率恒相等；64-bit IEEE double 全链路无整数截断。
    public int ActualSampleRate { get; private set; } = 48000;
    public int? InputBitDepth => 64;
    internal int BlockSize { get; private set; }
    public int OutputSampleRate => ActualSampleRate;
    public bool HasActiveOneShotExcitation => _generator.HasActiveOneShot;
    public string StatusDescription { get; private set; } = "Virtual Loopback Simulator (Idle)";

    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;

    // 输出路径均衡器状态（跨块保留 FIR 卷积尾段，每次 Start 重建实例以清空旧会话历史）。
    private SignalPathEqualizer _outputEq = new();
    private SignalPathConfig? _outputPath;
    internal AudioPathEqualizers? PathEqualizers { get; init; }
    public void Start(SignalPathConfig pathConfig, GeneratorConfig initialGenerator)
    {
        Stop();
        _outputEq=new();
        _outputPath=pathConfig;

        // 采样率 Fs 决定相邻样本的时间间隔 Δt = 1 / Fs；分块长度 N（blockSize，限制在 256~4096）
        // 只决定向上层投递 StereoAudioBlock 的粒度，不改变离散信号本身的物理时间尺度。
        // 启动新会话时必须把旧发生器相位和 DUT 的滤波器/延迟线历史同时清零。
        ActualSampleRate = pathConfig.SampleRate > 0 ? pathConfig.SampleRate : 48000;
        BlockSize = Math.Clamp(pathConfig.BlockSize, 256, 4096);

        lock (_configLock)
        {
            _generatorConfig = initialGenerator.Clone();
            _dutConfig = CloneDut(pathConfig.VirtualDut);
        }

        _generator.Reset();
        _dutProcessor.Reset();

        _cts = new CancellationTokenSource();
        IsRunning = true;
        StatusDescription = $"Virtual DUT Loopback @ {ActualSampleRate / 1000.0:0.#} kHz (64-bit DSP)";

        var token = _cts.Token;
        _workerTask = Task.Run(() => RunLoop(ActualSampleRate, BlockSize, token), token);
    }

    private async Task RunLoop(int sampleRate, int blockSize, CancellationToken token)
    {
        // 每块理论时长 = N / Fs 秒（换算为毫秒）。
        // 注意：DSP 数学计算严格按名义采样率 Fs 推进，墙钟仅用于把出块速度节流到接近真实时间。
        double blockDurationMs = blockSize * 1000.0 / sampleRate;
        var sw = Stopwatch.StartNew();
        long blockIndex = 0;

        while (!token.IsCancellationRequested)
        {
            GeneratorConfig genSnapshot;
            VirtualDutConfig dutSnapshot;
            lock (_configLock)
            {
                // 控制线程可能在任意时刻修改激励频率或 DUT 增益。
                // 先在锁内拍下不可变快照，确保这一个完整的 blockSize 样本块使用前后一致的参数。
                genSnapshot = _generatorConfig.Clone();
                dutSnapshot = CloneDut(_dutConfig);
            }

            // 【单块虚拟信号流】
            // 1) 生成数字满幅标度下的双声道激励 srcL、srcR（单位：linear FS，满幅峰值 1.0）；
            // 2) 通过输出路径均衡器 _outputEq（若会话暂时绕过 EQ，则 session.Output 为 null）；
            // 3) 送入虚拟 DUT 得到采集响应 outL、outR；同步参考直接从进入 DUT 前的节点分流。
            var srcL = new double[blockSize];
            var srcR = new double[blockSize];
            _generator.FillBlock(genSnapshot, sampleRate, srcL, srcR);
            var eq = PathEqualizers is { } session ? session.Output : _outputPath?.OutputEq;
            _outputEq.Process(eq, sampleRate, srcL, srcR);

            var outL = new double[blockSize];
            var outR = new double[blockSize];
            // 【谐波参考峰值 refPeak 的物理含义】
            // VirtualDutProcessor 按相对参考峰值 refPeak 的百分比注入二次/三次谐波（例如 H2% · x^2 / refPeak）。
            // 常规发生器取 10^(LevelDbfs/20)；一次性 Chirp 必须取其真实峰值 _generator.OneShotPeak，
            // 否则当用户发 -40 dBFS 低电平扫频时，若仍按 1.0 FS 计算，会错误放大非线性项或直流偏置。
            double refPeak = _generator.IsOneShotOwned
                ? _generator.OneShotPeak
                : (genSnapshot.IsEnabled ? SignalGeneratorDsp.DbfsToLinearPeak(genSnapshot.LevelDbfs) : 0.0);

            _dutProcessor.ProcessBlock(dutSnapshot, refPeak, sampleRate, srcL, srcR, outL, outR);
            // 若一次性激励仅使能 Ch2（关闭 Ch1），将 Ch2 激励作为同步参考供单路 Ch2 环回反卷积对齐
            double[] syncRef = (_generator.IsOneShotOwned && !_generator.OneShotCh1Enabled && _generator.OneShotCh2Enabled) ? srcR : srcL;
            // 仅在输出均衡旁路、且播放常规数字码型（如 Walking Ones / Constant Value）时附带逐样本数字码参考。
            // 若 DUT 对第二路施加了整样本延迟，同下标的 srcR 与 outR 已错位，因此仅在无延迟时提供右路码型对照。
            bool bitExact = genSnapshot.IsEnabled && !_generator.IsOneShotOwned && GeneratorWaveSettings.IsDigital(genSnapshot.Waveform)
                && eq?.First.Enabled != true && eq?.Second.Enabled != true;
            var pattern = bitExact ? new DigitalPatternReference(genSnapshot.Channel1Enabled ? srcL : null,
                genSnapshot.Channel2Enabled && dutSnapshot.Channel2DelaySamples == 0 ? srcR : null,
                genSnapshot.WaveSettings.DigitalBits, genSnapshot.Waveform == GeneratorWaveform.ConstantValue) : null;
            AudioBlockCaptured?.Invoke(new StereoAudioBlock(outL, outR, sampleRate, DateTime.UtcNow, ReferenceLeft: syncRef, HasIndependentDualChannels: true, FileStartOffsets: _generator.FileStartOffsets, DigitalPattern: pattern));

            blockIndex++;
            // 【无漂移墙钟节拍器】
            // 用“第 blockIndex 块理应到达的累计时间”减去“真实流逝时间”得到休眠时长，避免每次固定
            // Task.Delay(blockDurationMs) 累加调度误差。若因调试断点或系统卡顿落后超过 200 ms，
            // 则重置墙钟基准，防止恢复后瞬间连发大量积压块把 UI 或分析队列打满。
            double delayMs = blockIndex * blockDurationMs - sw.Elapsed.TotalMilliseconds;
            if (delayMs > 1.0)
            {
                try { await Task.Delay((int)delayMs, token).ConfigureAwait(false); }
                catch (OperationCanceledException) { break; }
            }
            else if (delayMs < -200.0)
            {
                sw.Restart();
                blockIndex = 0;
            }
        }
    }

    public void Stop()
    {
        if (_cts is not null)
        {
            // 通知模拟线程停发，并限时等待退出（最多 500 ms），随后释放取消源并发布停机状态。
            _cts.Cancel();
            try { _workerTask?.Wait(500); } catch { }
            _cts.Dispose();
            _cts = null;
            _workerTask = null;
        }
        IsRunning = false;
        StatusDescription = "Virtual Loopback Simulator (Stopped)";
        EngineStateChanged?.Invoke(StatusDescription);
    }

    // 控制端更新发生器和 DUT 时只写入克隆副本，后台模拟线程在下一块边界无撕裂读取。
    // 一次性激励和常规波形共用同一个 _generator 的输出时间轴。
    public void UpdateGenerator(GeneratorConfig config) { lock (_configLock) _generatorConfig = config.Clone(); }
    public void UpdateVirtualDut(VirtualDutConfig dutConfig) { lock (_configLock) _dutConfig = CloneDut(dutConfig); }
    public void EnqueueOneShotExcitation(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null)
        => _generator.EnqueueOneShot(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2, secondChannelDelaySamples, secondChannelSamples);
    public void ClearOneShotExcitation() => _generator.ClearOneShot();

    // 内部重载：允许 AudioEngineManager 显式传入扫频参考峰值 referencePeak，供虚拟 DUT 正确缩放非线性项。
    internal void EnqueueOneShotExcitation(double[] left, int preSilenceSamples, int postSilenceSamples,
        bool enableCh1, bool enableCh2, int secondChannelDelaySamples, double[]? right, double referencePeak) =>
        _generator.EnqueueOneShot(left, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
            secondChannelDelaySamples, right, referencePeak);

    // 深拷贝会影响模拟电路输出的所有参数，保证同一块内 DSP 模型参数恒定。
    private static VirtualDutConfig CloneDut(VirtualDutConfig src) => new()
    {
        GainDb = src.GainDb,
        Channel2GainOffsetDb = src.Channel2GainOffsetDb,
        Channel2DelaySamples = src.Channel2DelaySamples,
        SecondHarmonicPercent = src.SecondHarmonicPercent,
        ThirdHarmonicPercent = src.ThirdHarmonicPercent,
        NoiseFloorDbfs = src.NoiseFloorDbfs,
        HighPassCutoffHz = src.HighPassCutoffHz,
        LowPassCutoffHz = src.LowPassCutoffHz,
        EnableBandwidthFilter = src.EnableBandwidthFilter
    };

    public void Dispose() => Stop();
}

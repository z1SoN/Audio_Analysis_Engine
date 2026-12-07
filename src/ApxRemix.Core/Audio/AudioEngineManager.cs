// ============================================================================
// 《模块导读》AudioEngineManager.cs — 音频引擎中央调度枢纽与实时测量数据总控台
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本文件是整个 ApxRemix.Core 音频采集与实时测量管线的中枢。
//    上游由主程序 ViewModel、Bench 实时表、Sequence 序列测量、Sweep 扫频引擎与
//    Recorder 数据记录仪调用；下游根据 SignalPathConfig 创建并托管唯一的当前
//    IAudioEngine 实例（WASAPI / ASIO / Virtual / WAV / IndependentAudioRoute）。
// 2. 直观类比与数据契约：
//    可以把它想象成录音棚的“总控矩阵台”：底层引擎只管不断把采样打包成 StereoAudioBlock
//    送进总控入口 OnEngineBlockCaptured，总控台随后按严格固定的顺序完成 6 项分发任务：
//      (1) 会话令牌核验：丢弃旧引擎停机途中残余的延迟回调，杜绝跨会话串扰；
//      (2) 数字字统计（DigitalWordMeter）：在未加 EQ 的原始解码样本上分析码字特征；
//      (3) 输入路径均衡（SignalPathEqualizer）：施加输入 EQ，后续所有表与录盘共享此结果；
//      (4) 写入显示环形缓冲（RingCapacity = 262,144 点，48 kHz 下约 5.46 s）并累加单调总帧数；
//      (5) 同步推进有状态的实时流式仪表（相位表、Bench 主表、4 Hz 面板表、Recorder 记录仪，
//          以及 ASIO 连续扫频用的 10 Hz 交流耦合支路）；
//      (6) 写可选原始 WAV 文件（独立锁），最后在【释放内部锁之后】触发 AudioBlockCaptured
//          对外广播，供耳机监听（AudibleMonitorStream）、定长抓拍（BenchFrameCapture）与
//          长扫频无损录制（LinearCaptureCollector）并行消费。
// 3. 推荐阅读顺序：
//    先看顶部的扫频对齐辅助结构（AsioSweepStart / WasapiSweepStart / LinearCaptureCollector）
//    → 再看 AudioEngineManager.Start / Stop（理解后端装配矩阵与安全切换）
//    → 再重点精读 OnEngineBlockCaptured 与 CaptureSnapshotAt（完整数据流与环形缓冲展开）
//    → 最后看 EnqueueChirpOutput（一次性激励路由）与 AudioPathEqualizers（EQ 临时旁路租约）。
// ============================================================================
// 从这里追踪真实数据流。Start 根据 SignalPathConfig 选择一个 IAudioEngine，OnEngineBlockCaptured 接过连续样本，一份进入环形缓冲供界面取最近窗口，一份送入有历史的实时表。
// 长扫频另有 LinearCaptureCollector 保存整次采集。环形缓冲会覆盖旧数据，适合刷新屏幕，完整扫频还要用到开头的响应。
using ApxRemix.Core.Models;
using ApxRemix.Core.Dsp;
using NAudio.Wave;

namespace ApxRemix.Core.Audio;

// 【ASIO 连续扫频起播锚点】
// Frame：一次性 Chirp 输出首块对应的采集序列绝对下标（单位：样本）；
// Latency：ASIO 驱动上报的硬件输入+输出往返延迟（单位：样本，未知时为 null）。
public readonly record struct AsioSweepStart(int Frame, int? Latency)
{
    // 预留静音至少覆盖驱动保护区。所有长度以样本计，直到解释为时间时才除以采样率 Fs。
    public static int QuietLeadIn(int requestedSamples, int guardSamples) => Math.Max(requestedSamples, guardSamples);

    public Range ResponseWindow(int preSilence, int responseLength, int retainedLeadIn = 0)
    {
        // Frame 记录输出首块对应的采集下标。加往返延迟得到返回首块的位置，再加前置静音得到响应起点。
        // 可回取一段静音作上下文（retainedLeadIn，用于估计基线直流或噪声底），回取量最多等于计划中的前置静音，
        // 终点为响应起点加响应长度 responseLength。
        int first = checked(Frame + (Latency ?? 0) + preSilence);
        return new Range(first - Math.Min(preSilence, retainedLeadIn), checked(first + responseLength));
    }
}

// 【WASAPI 独占双工连续扫频起播锚点与互相关复核工具】
// 与 ASIO 不同，WASAPI 录放端点可能运行在不同采样率（inputRate vs outputRate）且存在缓冲抖动，
// 因此既要按名义缓冲周期换算预期响应窗，还要通过互相关与前后半段一致性检验确认真实 Chirp 起点。
public readonly record struct WasapiSweepStart(int Frame, double LatencyFrames)
{
    // 把输出端触发偏移（renderOffset）与录放双缓冲（各 2 个周期帧数）全部折算到输入采样率下的帧偏移：
    //   Offset_in = 2 · N_in + (renderOffset + 2 · N_out) · (Fs_in / Fs_out)。
    internal static double InputOffsetFrames(double renderOffset, int inputFrames, int inputRate, int outputFrames, int outputRate) =>
        2.0 * inputFrames + (renderOffset + 2.0 * outputFrames) * inputRate / outputRate;

    public Range ResponseWindow(int preSilence, int inputRate, int outputRate, int responseLength, int retainedLeadIn,
        double inputDelaySeconds = 0)
    {
        // 前置静音 preSilence 是按输出采样率计的样本数，映射到输入时间轴需乘以 Fs_in / Fs_out。
        double silenceOnInput = (double)preSilence * inputRate / outputRate;
        int first = checked(Frame + (int)(LatencyFrames + silenceOnInput + inputDelaySeconds * inputRate));
        return new Range(first - Math.Min((int)silenceOnInput, retainedLeadIn), checked(first + responseLength));
    }

    // 在整段录音中精确定位真实 Chirp 起点：
    // 1) 用互相关 SweepAlignment.FindDelay 在整段录音中搜索参考 Chirp 的真实延迟 measured；
    // 2) 若与名义起点一致且未越界，直接沿用名义窗；
    // 3) 否则检查包含基线（baseline）与完整响应尾段是否都在录音范围内，并用 HasConsistentChirpOnset
    //    确认前后两半 Chirp 独立对齐到同一时刻，防止微弱噪声被误认成相关峰。
    public static (Range Window, int MeasuredOnset) SelectCompleteResponse(Range nominal, int baseline, int responseLength,
        ReadOnlySpan<double> recorded, ReadOnlySpan<double> reference)
    {
        int measured = SweepAlignment.FindDelay(reference, recorded);
        int nominalOnset = nominal.Start.Value + baseline;
        if (measured == nominalOnset && nominal.End.Value <= recorded.Length)
            return (nominal, measured);

        // The State analyzer consumes the baseline to estimate DC before it analyzes the response.
        // Match that boundary to the captured excitation before discarding any raw input frames.
        int first = Math.Min(nominal.Start.Value, measured - baseline);
        int end = checked(measured + responseLength);
        if (first < 0 || end > recorded.Length)
            throw new SweepMeasurementException("The Windows Audio capture does not contain the entire chirp, its baseline and its response tail.");
        if (!HasConsistentChirpOnset(reference, recorded, measured))
            throw new SweepMeasurementException("The Windows Audio chirp onset could not be confirmed across the raw recording.");

        return (new Range(first, end), measured);
    }

    // 【双保险起点校验】
    // 1) 能量门槛：用匹配滤波相关峰估算带内等效峰值电平 matchedPeak = √2 · |<r, y>| / √(N · ||r||^2)，
    //    换算成 dBFS 后必须 >= ContinuousSweepAnalyzer.MinimumResponseLevelDbfs（排除纯底噪假峰）；
    // 2) 分半一致性：把参考 Chirp 对半切成前半段与后半段，二者各自做延迟搜索必须精确命中 onset 和 onset + split，
    //    排除掉单频干扰或中途丢帧造成的伪对齐。
    private static bool HasConsistentChirpOnset(ReadOnlySpan<double> reference, ReadOnlySpan<double> recorded, int onset)
    {
        // Confirm a window change using both halves independently. The fitted in-band stimulus
        // must meet the existing minimum response level before trusting a correlation peak.
        double referenceEnergy = 0, correlation = 0;
        for (int i = 0; i < reference.Length; i++)
        {
            referenceEnergy += reference[i] * reference[i];
            correlation += reference[i] * recorded[onset + i];
        }
        double matchedPeak = Math.Sqrt(2) * Math.Abs(correlation) / Math.Sqrt(reference.Length * referenceEnergy);
        if (!(SignalGeneratorDsp.LinearToDbfs(matchedPeak) >= ContinuousSweepAnalyzer.MinimumResponseLevelDbfs)) return false;

        int split = reference.Length / 2;
        return SweepAlignment.FindDelay(reference[..split], recorded) == onset &&
            SweepAlignment.FindDelay(reference[split..], recorded) == onset + split;
    }
}

/// <summary>
/// 无损线性连续采集收集器（用于 Continuous Sweep / Acoustic Response 捕获完整长 Chirp 与尾部衰减）。
/// </summary>
// 【为何另设 LinearCaptureCollector 而不是直接读环形缓冲？】
// AudioEngineManager 的显示环形缓冲容量固定为 262,144 点（48 kHz 下约 5.46 秒），会不断覆盖最旧样本。
// 而一次长时长 Log Chirp 扫频 + 混响衰减可能持续 10~30 秒，必须保留从起播前静音到最后衰减尾部的
// 每一个样本。本类在生命周期内订阅块事件并逐块追加到无界 List<double>，采集结束后用 Snapshot() 一次性导出。
public sealed class LinearCaptureCollector : IDisposable
{
    private readonly AudioEngineManager _owner;
    // true 时订阅经过 10 Hz 4 阶巴特沃斯交流耦合的 ASIO 预调理流，false 时订阅常规采集流。
    private readonly bool _useAsioAcHistory;
    private readonly object _lock = new();
    private readonly List<double> _left = new(65536);
    private readonly List<double> _right = new(65536);
    private readonly List<double> _syncRef = new(65536);
    private bool _hasSyncRef;
    private bool _disposed;

    internal LinearCaptureCollector(AudioEngineManager owner, bool useAsioAcHistory)
    {
        _owner = owner;
        _useAsioAcHistory = useAsioAcHistory;
        // 订阅连续块事件，把记录逐块追加到线性数组。扫频可能长于显示环形缓冲，保留开头才能配对完整激励和响应。
        if (_useAsioAcHistory) _owner.AsioAcBlockCaptured += OnBlock;
        else _owner.AudioBlockCaptured += OnBlock;
    }

    public int CapturedSampleCount { get { lock (_lock) return _left.Count; } }
    private AsioSweepStart? _asioStart;
    public AsioSweepStart? AsioStart { get { lock (_lock) return _asioStart; } }
    private WasapiSweepStart? _wasapiStart;
    public WasapiSweepStart? WasapiStart { get { lock (_lock) return _wasapiStart; } }

    private void OnBlock(StereoAudioBlock block)
    {
        lock (_lock)
        {
            if (_disposed) return;
            // 在追加当前块之前记下当前已收集长度 _left.Count，恰好等于本块首样本在整段录音中的下标，
            // 同时锁定 ASIO 往返延迟或 WASAPI 名义延迟，供后续 ResponseWindow 精确裁剪响应区间。
            if (block.StartsAsioOneShot) _asioStart = new(_left.Count, block.AsioRoundTripLatency);
            if (block.WasapiOneShotLatencyFrames is { } nominalLatency) _wasapiStart = new(_left.Count, nominalLatency);
            _left.AddRange(block.Left);
            _right.AddRange(block.Right);
            if (block.ReferenceLeft is not null && block.ReferenceLeft.Length == block.Left.Length)
            {
                _hasSyncRef = true;
                _syncRef.AddRange(block.ReferenceLeft);
            }
        }
    }

    public (double[] Left, double[] Right, double[]? SyncRef) Snapshot()
    {
        lock (_lock)
        {
            // 快照复制出固定的时间序列。参考必须和采集逐样本等长才一起交付，否则对齐关系无法保证。
            return (_left.ToArray(), _right.ToArray(), _hasSyncRef && _syncRef.Count == _left.Count ? _syncRef.ToArray() : null);
        }
    }

    public void Dispose()
    {
        lock (_lock)
        {
            if (_disposed) return;
            _disposed = true;
        }
        if (_useAsioAcHistory) _owner.AsioAcBlockCaptured -= OnBlock;
        else _owner.AudioBlockCaptured -= OnBlock;
    }
}

/// <summary>
/// 音频引擎与实时采样环形缓冲区统一管理器。
/// 保留独立双声道身份、单调样本序号、WAV EOF 状态传播、一次性 Chirp 激励注入与长时长线性采集。
/// </summary>
public sealed class AudioEngineManager(bool useVirtualFixture = false) : IDisposable
{
    // 【环形缓冲与状态字段生命周期总览】
    // 1) 显示环形缓冲（均受 _ringLock 保护，ClearBuffer()/Start() 时全部清零）：
    //    - RingCapacity = 262,144 点/通道（48 kHz 下可保留约 5.46 秒最新波形）；
    //    - _ringLeft/_ringRight/_ringExtraChannels[2..]（扩展多通道按需惰性分配）/_ringSyncRef；
    //    - _writeCursor（下一次写入位置，对 RingCapacity 取模绕回）、_validSampleCount（当前已填入的有效点数，
    //      最大等于 RingCapacity）、_totalSamplesCaptured（单调递增的会话绝对样本序号，永不绕回，供消费端区分新旧帧）。
    // 2) 有记忆的实时流式仪表（均受 _ringLock 保护，跨块保留滤波器与检波器历史，仅在会话重建或采样率 Fs 变化时重建）：
    //    - _streamingPhaseMeter（双通道连续相位表）；
    //    - _streamingBenchPipeline（Bench 实时电平/THD+N/频率表）；
    //    - _panelMeters（4 Hz 独立更新节拍的面板监控表，与主表解耦防相互干扰检波状态）；
    //    - _recorderMeters（长时长记录仪的自定义读数率流水线）；
    //    - _asioAcLeft/_asioAcRight（ASIO 连续扫频用的 10 Hz 4 阶巴特沃斯交流耦合滤波器）。
    // 3) 独立锁保护的原始录盘状态（_rawRecordLock）：_rawWavWriter 与 _rawRecordedSamples，
    //    避免磁盘 I/O 争抢 _ringLock 阻塞快照读取与界面刷新。
    // 环形缓冲长度按单通道样本数计。48 kHz 时可保留 262144 / 48000 ≈ 5.46 秒最新波形。
    internal const int RingCapacity = 262144;

    private readonly double[] _ringLeft = new double[RingCapacity];
    private readonly double[] _ringRight = new double[RingCapacity];
    private readonly double[]?[] _ringExtraChannels = new double[SignalPathConfig.MaxAsioChannels][];
    private int _ringChannelCount = 2;
    private readonly double[] _ringSyncRef = new double[RingCapacity];
    private readonly object _ringLock = new();
    private readonly object _rawRecordLock = new();

    private int _writeCursor;
    private int _validSampleCount;
    private long _totalSamplesCaptured;
    private bool _hasSyncReference;
    private readonly Queue<long> _generatorFileStarts = new();
    private bool _hasIndependentDualChannels = true;
    private ApxAcCouplingFilter? _asioAcLeft, _asioAcRight;
    private int _asioAcSampleRate;
    private bool _asioAcStereo;
    private double[] _asioAcLeftSamples = [], _asioAcRightSamples = [];
    internal event Action<StereoAudioBlock>? AsioAcBlockCaptured;
    private ApxStreamingPhaseMeter? _streamingPhaseMeter;
    private StreamingBenchPipeline? _streamingBenchPipeline;
    private StreamingBenchPipeline? _panelMeters;
    private StreamingBenchPipeline[] _extraPanelMeters = [];
    private StreamingBenchPipeline? _recorderMeters;
    private Func<AudioCaptureSnapshot, bool>? _publishRecorderFrame;
    private Action<Exception?>? _completeRecorderFrames;
    private double _recorderReadingRateHz;
    private long _recorderMeterStart, _recorderDeliveredEnd;
    private bool _scanRecorderInput;
    public bool CapturePanelReadings { get; init; }
    private AnalyzerFilterConfig _liveAnalyzerFilter = new();
    private AnalyzerFilterConfig _panelFilter = new();
    private double _liveCh1GainDb;
    private double _liveCh2GainDb;
    private double _liveGeneratorFreqHz = 1000.0;
    private IAudioEngine? _activeEngine;

    private WaveFileWriter? _rawWavWriter;
    private long _rawRecordedSamples;

    public bool IsRunning => _activeEngine?.IsRunning == true;
    public AudioBackendMode? ActiveBackend => _activeEngine?.BackendMode;
    // 分离式路由和一体式引擎的设备 ID 来源不同，统一读取实际打开的端点供界面显示。
    public string? ActiveWasapiOutputDeviceId => _activeEngine switch
    {
        WasapiAudioEngine windows => windows.OpenOutputDeviceId,
        IndependentAudioRoute route => route.OpenWasapiOutputDeviceId,
        _ => null
    };
    public string? ActiveWasapiInputDeviceId => _activeEngine switch
    {
        WasapiAudioEngine windows => windows.OpenInputDeviceId,
        IndependentAudioRoute route => route.OpenWasapiInputDeviceId,
        _ => null
    };
    public AsioSessionChange? AsioSessionChange => _activeEngine?.AsioSessionChange;
    public WasapiSessionDisconnect? WasapiSessionDisconnect => _activeEngine switch
    {
        WasapiAudioEngine windows => windows.SessionDisconnect,
        IndependentAudioRoute route => route.WasapiSessionDisconnect,
        _ => null
    };
    public int ActualSampleRate => _activeEngine?.ActualSampleRate ?? 48000;
    public int? InputBitDepth => _activeEngine?.InputBitDepth;
    public int[]? InputBitDepths => _activeEngine?.InputBitDepths;
    public int ActiveInputChannelCount => _activeEngine?.InputChannelCount ?? 0;
    public int ActiveOutputChannelCount => ActiveOutput == AudioOutputConnector.ExternalSource ? 0 : _activeEngine?.OutputChannelCount ?? 0;
    public int OutputSampleRate => ActiveOutput == AudioOutputConnector.ExternalSource ? 0 : _activeEngine?.OutputSampleRate ?? ActualSampleRate;
    public bool HasActiveOneShotExcitation => _activeEngine?.HasActiveOneShotExcitation == true;
    public bool IsRawRecording { get { lock (_rawRecordLock) return _rawWavWriter is not null; } }
    public double RawRecordedSeconds { get { lock (_rawRecordLock) return _rawRecordedSamples / (double)Math.Max(ActualSampleRate, 1); } }
    public string? ActiveRawWavPath { get; private set; }
    public long TotalSamplesCaptured { get { lock (_ringLock) return _totalSamplesCaptured; } }
    public string StatusDescription => _activeEngine?.StatusDescription ?? "Idle";

    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;

    public static IReadOnlyList<AudioDeviceInfo> GetWasapiOutputDevices() => WasapiAudioEngine.EnumerateOutputDevices();
    public static IReadOnlyList<AudioDeviceInfo> GetWasapiInputDevices() => WasapiAudioEngine.EnumerateInputDevices();
    public static IReadOnlyList<AudioDeviceInfo> GetAsioDrivers() => AsioAudioEngine.EnumerateDrivers();

    // 数字字计量可单独启停，由接收音频块所用的锁保护，切换时重新开始累计。
    private DigitalWordMeter? _digitalWords;
    public bool MonitorDigitalWords
    {
        set { lock (_ringLock) { if (value) _digitalWords ??= new(); else _digitalWords=null; } }
    }
    public DigitalWordReading DigitalReading { get { lock (_ringLock) return _digitalWords?.Reading ?? default; } }

    // _pathEqualizers 兼具双重身份：
    //   (1) 保存本次会话的输入/输出均衡配置与临时 Bypass 引用计数；
    //   (2) 充当本次音频会话的“唯一身份令牌”——在 OnEngineBlockCaptured 入口比对对象引用是否仍等于
    //       当前活跃的 _pathEqualizers，若不等则说明这是上一旧引擎在停止途中残余的延迟回调，直接丢弃！
    private AudioPathEqualizers? _pathEqualizers;
    private Action<StereoAudioBlock>? _captureBlockHandler;

    /// <summary>Temporarily bypass input and output EQ for the current engine session.</summary>
    public IDisposable BypassPathEqualizers() =>
        (Volatile.Read(ref _pathEqualizers) ?? throw new InvalidOperationException("No active audio session.")).Bypass();

    public void Start(SignalPathConfig pathConfig, GeneratorConfig generatorConfig) =>
        Start(pathConfig, generatorConfig, null);

    // 【引擎装配与会话切换核心入口】
    // 1) 先校验虚拟环回成对约束与 DIM 激励合法性；
    // 2) 调用 Stop() 安全终止并释放旧引擎，调用 ClearBuffer() 清零环形缓冲与所有实时检波器历史；
    // 3) 根据 (input, output) 组合选择一体式全双工引擎（如 Wasapi+Wasapi、Asio+Asio、Virtual）或
    //    用 IndependentAudioRoute 拼接两个独立引擎（跨后端或单向输入/输出）；
    // 4) 用闭包捕获本次会话专属的 (pathEqualizers, inputEqualizer)，挂接事件后再启动底层流；
    //    若启动途中抛异常，catch 中立即 Stop() 清理半打开资源并向上重抛。
    public void Start(SignalPathConfig pathConfig, GeneratorConfig generatorConfig, Action? beforeInput)
    {
        // 虚拟 DUT 需要成对的模拟输入与输出，并由调用方显式启用。
        AudioOutputConnector output = pathConfig.EffectiveOutput;
        if ((pathConfig.BackendMode == AudioBackendMode.VirtualSimulator) != (output == AudioOutputConnector.VirtualLoopback))
            throw new InvalidOperationException("The virtual DUT input and output form one simulated loop.");
        if (!useVirtualFixture && pathConfig.BackendMode == AudioBackendMode.VirtualSimulator)
            throw new InvalidOperationException("The virtual DUT requires an explicitly enabled simulation.");
        AudioBackendMode? input = pathConfig.BackendMode switch
        {
            AudioBackendMode.Wasapi when pathConfig.WasapiInputDeviceId == SignalPathConfig.WasapiNoDeviceId => null,
            AudioBackendMode.Asio when pathConfig.AsioDriverName == SignalPathConfig.AsioNoDeviceId => null,
            var backend => backend
        };
        bool outputDisconnected =
            output == AudioOutputConnector.Wasapi && pathConfig.WasapiOutputDeviceId == SignalPathConfig.WasapiNoDeviceId ||
            output == AudioOutputConnector.Asio && pathConfig.AsioDriverName == SignalPathConfig.AsioNoDeviceId;
        if (outputDisconnected) output = AudioOutputConnector.ExternalSource;
        ValidateDimOutput(OutputBackend(output), generatorConfig, pathConfig.SampleRate > 0 ? pathConfig.SampleRate : 48000);
        Stop();
        ClearBuffer();
        if (input is null && output == AudioOutputConnector.ExternalSource) return;
        var pathEqualizers = new AudioPathEqualizers(pathConfig);
        var inputEqualizer = new SignalPathEqualizer();

        // 【引擎路由选择矩阵】
        // 同源全双工（Virtual、WASAPI+WASAPI、ASIO+ASIO）优先复用单一引擎以共享时钟/往返延迟元数据；
        // 其余混合组合或纯单向收/发统一封装为 IndependentAudioRoute，上层消费端完全无感知。
        _activeOutput = output;
        _activeEngine = (input, output) switch
        {
            (AudioBackendMode.VirtualSimulator, AudioOutputConnector.VirtualLoopback) when useVirtualFixture => new VirtualAudioEngine { PathEqualizers = pathEqualizers },
            (AudioBackendMode.Wasapi, AudioOutputConnector.Wasapi) => new WasapiAudioEngine { PathEqualizers = pathEqualizers },
            (AudioBackendMode.Asio, AudioOutputConnector.Asio) => Asio(capture:true, playback:true),
            (AudioBackendMode.WavFile, AudioOutputConnector.ExternalSource) => new WavFileAudioEngine(),
            _ => new IndependentAudioRoute(input switch {
                null => null,
                AudioBackendMode.Asio => Asio(capture:true, playback:false),
                AudioBackendMode.Wasapi => new WasapiAudioEngine(playback:false) { PathEqualizers = pathEqualizers },
                AudioBackendMode.WavFile => new WavFileAudioEngine(),
                _ => throw new ArgumentOutOfRangeException(nameof(pathConfig.BackendMode))
            }, output switch {
                AudioOutputConnector.Wasapi => new WasapiAudioEngine(capture:false) { PathEqualizers = pathEqualizers },
                AudioOutputConnector.Asio => Asio(capture:false, playback:true),
                AudioOutputConnector.ExternalSource => null,
                _ => throw new ArgumentOutOfRangeException(nameof(pathConfig.OutputConnector))
            }, pathConfig.BackendMode)
        };
        _captureBlockHandler = block => OnEngineBlockCaptured(block, pathEqualizers, inputEqualizer);
        _activeEngine.AudioBlockCaptured += _captureBlockHandler;
        _activeEngine.EngineStateChanged += OnEngineStateChanged;
        Volatile.Write(ref _pathEqualizers, pathEqualizers);
        try
        {
            beforeInput?.Invoke();
            _activeEngine.Start(pathConfig, generatorConfig);
        }
        catch { Stop(); throw; }

        IAudioEngine Asio(bool capture, bool playback) =>
            new AsioAudioEngine(capture, playback) { PathEqualizers = pathEqualizers };
    }

    private static AudioBackendMode? OutputBackend(AudioOutputConnector output) => output switch
    {
        AudioOutputConnector.Wasapi => AudioBackendMode.Wasapi,
        AudioOutputConnector.Asio => AudioBackendMode.Asio,
        AudioOutputConnector.VirtualLoopback => AudioBackendMode.VirtualSimulator,
        _ => null
    };

    public AudioOutputConnector? ActiveOutput => _activeEngine == null ? null : _activeOutput;
    public bool HasActiveInput => _activeEngine != null && _activeEngine is not IndependentAudioRoute { HasInput: false };
    // 外部激励表示这个进程不向被测输入发送波形。WAV 输入的时间轴也独立于当前发生器。
    public bool CanDriveLiveInput => _activeEngine != null && _activeEngine is not IndependentAudioRoute { HasInput: false } &&
        ActiveOutput != AudioOutputConnector.ExternalSource && ActiveBackend != AudioBackendMode.WavFile;
    public bool IsGeneratorLoopback => _activeEngine is VirtualAudioEngine && CanDriveLiveInput;
    public bool HasNominalAsioSweepTiming => _activeEngine is AsioAudioEngine { HasNominalSweepTiming: true };
    public bool HasNominalWasapiSweepTiming => _activeEngine is WasapiAudioEngine { HasNominalSweepTiming: true };
    public int AsioSweepGuardSamples => (_activeEngine as AsioAudioEngine)?.SweepQuietLeadInSamples ?? 0;
    public int GeneratorBufferDelaySamples => _activeEngine switch
    {
        // The virtual worker snapshots the generator once per block before publishing the captured PCM.
        VirtualAudioEngine device => device.BlockSize,
        AsioAudioEngine device when ActiveOutput == AudioOutputConnector.Asio => device.GeneratorBufferDelaySamples,
        _ => 0
    };
    private AudioOutputConnector _activeOutput;

    public void Stop()
    {
        Volatile.Write(ref _pathEqualizers, null);
        StopRawWavRecording();
        CloseRecorderCapture(new InvalidOperationException("Acquisition stopped."));
        if (_activeEngine is not null)
        {
            // 先解除事件订阅，再停止并释放旧引擎。下次 Start 建立的是新会话，旧回调不应继续推进新会话的读数。
            _activeEngine.AudioBlockCaptured -= _captureBlockHandler;
            _captureBlockHandler = null;
            _activeEngine.EngineStateChanged -= OnEngineStateChanged;
            _activeEngine.Stop();
            _activeEngine.Dispose();
            _activeEngine = null;
        }
    }

    // DIM 方波与高频正弦对输出有特定要求。虚拟夹具检查采样率的奈奎斯特上限，普通软件声卡输出拒绝这个专用激励。
    private static void ValidateDimOutput(AudioBackendMode? backend, GeneratorConfig generator, int rate)
    {
        if (!generator.IsEnabled || !DimStimulus.IsDim(generator.Waveform)) return;
        if (backend == AudioBackendMode.VirtualSimulator && !DimStimulus.SupportsRate(generator.Waveform, rate))
            throw new InvalidOperationException("The sample rate must exceed twice the DIM sine frequency.");
        if (backend is AudioBackendMode.Asio or AudioBackendMode.Wasapi)
            throw new InvalidOperationException("DIM excitation requires an analog square-wave generator.");
    }

    public void UpdateGenerator(GeneratorConfig config)
    {
        ValidateDimOutput(ActiveOutput is {} connector ? OutputBackend(connector) : null, config, OutputSampleRate);
        lock (_ringLock)
        {
            // 发生器频率同时可供分析侧带通跟踪。先在锁内刷新实时表配置，再把发生器配置交给输出引擎。
            _liveGeneratorFreqHz = config.FrequencyHz;
            _streamingBenchPipeline?.Configure(_liveAnalyzerFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
            _panelMeters?.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
            _recorderMeters?.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
        }
        _activeEngine?.UpdateGenerator(config);
    }

    public void UpdateVirtualDut(VirtualDutConfig dutConfig) => _activeEngine?.UpdateVirtualDut(dutConfig);

    /// <summary>热更新实时连续 Bench 测量链的信号路径滤波、带通与输入增益微调配置。</summary>
    public void UpdateAnalyzerState(AnalyzerFilterConfig filter, double ch1GainDb, double ch2GainDb, double generatorFreqHz)
        => UpdateAnalyzerState(filter, ch1GainDb, ch2GainDb, (double?)generatorFreqHz);

    public void UpdateAnalyzerState(AnalyzerFilterConfig filter, double ch1GainDb, double ch2GainDb, double? generatorFreqHz)
        => UpdateAnalyzerState(filter, ch1GainDb, ch2GainDb, generatorFreqHz, null);

    public void UpdateAnalyzerState(AnalyzerFilterConfig filter, double ch1GainDb, double ch2GainDb, double? generatorFreqHz,
        double? panelFixedBandpassHz)
    {
        lock (_ringLock)
        {
            _liveAnalyzerFilter = filter.Clone();
            // 面板与实时采集共享多数配置。面板若还需要记录另一个固定中心频率，用单独副本保存这一字段。
            _panelFilter = _liveAnalyzerFilter;
            if (CapturePanelReadings && panelFixedBandpassHz is double fixedHz && fixedHz != filter.BandpassCenterHz)
            {
                // The native Panel compares the stored fixed frequency even while
                // the generator or measured frequency supplies the active center.
                _panelFilter = filter.Clone();
                _panelFilter.BandpassCenterHz = fixedHz;
            }
            _liveCh1GainDb = ch1GainDb;
            _liveCh2GainDb = ch2GainDb;
            if (generatorFreqHz is double frequency) _liveGeneratorFreqHz = frequency;
            _streamingBenchPipeline?.Configure(_liveAnalyzerFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
            _panelMeters?.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
            foreach (var pair in _extraPanelMeters) pair.Configure(_panelFilter, 0, 0, _liveGeneratorFreqHz);
            _recorderMeters?.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
        }
    }

    /// <summary>向实时连续 Bench 链推送 APxRT 双二阶输入 EQ 级联系数。</summary>
    public void SetRealtimeInputEq(int order, double[] a1, double[] a2,
        double[] b1, double[] b2, double gain, int slot, bool on1, bool on2)
    {
        lock (_ringLock)
        {
            _streamingBenchPipeline?.SetEqFilter(order, a1, a2, b1, b2, gain, slot, on1, on2);
            _panelMeters?.SetEqFilter(order, a1, a2, b1, b2, gain, slot, on1, on2);
            _recorderMeters?.SetEqFilter(order, a1, a2, b1, b2, gain, slot, on1, on2);
        }
    }

    public long BeginRecorderCapture(double readingRateHz, bool scanInput,
        Func<AudioCaptureSnapshot, bool> publish, Action<Exception?> complete)
    {
        lock (_ringLock)
        {
            _recorderMeters = null;
            _recorderReadingRateHz = readingRateHz;
            _recorderDeliveredEnd = _totalSamplesCaptured;
            _scanRecorderInput = scanInput;
            _publishRecorderFrame = publish;
            _completeRecorderFrames = complete;
            if (_activeEngine?.HasReachedEof == true) CloseRecorderCapture(null);
            return _totalSamplesCaptured;
        }
    }

    public void SetRecorderReadingRate(double readingRateHz)
    {
        lock (_ringLock)
        {
            _recorderReadingRateHz = readingRateHz;
            _recorderMeters?.SetRecorderReadingRate(readingRateHz);
        }
    }

    public void StopRecorderTriggerScan()
    {
        lock (_ringLock) _scanRecorderInput = false;
    }

    public void EndRecorderCapture() => CloseRecorderCapture(null);

    private void CloseRecorderCapture(Exception? error)
    {
        lock (_ringLock)
        {
            _completeRecorderFrames?.Invoke(error);
            _completeRecorderFrames = null;
            _publishRecorderFrame = null;
            _recorderMeters = null;
        }
    }

    public void EnqueueOneShotExcitation(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null) =>
        EnqueueOneShotExcitation(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
            secondChannelDelaySamples, secondChannelSamples, null);

    private SignalGeneratorDsp? AsioOutputGenerator =>
        (_activeEngine is IndependentAudioRoute split ? split.OutputEngine : _activeEngine) switch
        {
            AsioAudioEngine e => e.Generator,
            _ => null
        };

    public StereoSweepDrive PrepareAsioChirpOutput(StereoSweepDrive drive, ContinuousSweepConfig chirp) =>
        PrepareAsioChirpOutput(drive, chirp, out _, out _);

    private StereoSweepDrive PrepareAsioChirpOutput(StereoSweepDrive drive, ContinuousSweepConfig chirp,
        out double idleLeft, out double idleRight)
    {
        idleLeft = idleRight = 0;
        var channels = chirp.Channels;
        if (AsioOutputGenerator == null || chirp.ChirpType != ContinuousChirpType.LogChirp
            || channels.EqMode != SweepGeneratorEqMode.None)
            return drive;

        double leftLevel = SignalGeneratorDsp.DbfsToLinearPeak(chirp.LevelDbfs);
        double rightLevel = channels.TrackFirst ? leftLevel : SignalGeneratorDsp.DbfsToLinearPeak(channels.LevelCh2Dbfs);
        double rightDc = channels.TrackFirst ? channels.DcCh1 : channels.DcCh2;
        var first = ApxAsioGain.FromLinear(leftLevel, channels.DcCh1);
        var second = ApxAsioGain.FromLinear(rightLevel, rightDc);
        idleLeft = first.Idle;
        idleRight = second.Idle;
        var left = drive.LeftEnabled ? first.PrepareChirp(drive.Left, leftLevel, channels.DcCh1) : drive.Left;
        var right = !drive.RightEnabled ? drive.Right
            : ReferenceEquals(drive.Left, drive.Right) && leftLevel == rightLevel && channels.DcCh1 == rightDc
                ? left : second.PrepareChirp(drive.Right, rightLevel, rightDc);
        return drive with { Left = left, Right = right };
    }

    // 【一次性 Chirp 激励统一分发】
    // 不同后端对一次性 Chirp 的增益/起播锚点要求不同：
    //   1) ASIO：需通过 PrepareAsioChirpOutput 按 ApxAsioGain 施加直流/空闲电平并直接写入发生器；
    //   2) WASAPI 独占双工：传入 wasapiTriggerFrame 调用 EnqueueTimedOneShot，在渲染回调中精确计算双缓冲往返延迟；
    //   3) VirtualAudioEngine 等其他引擎：走通用 EnqueueOneShotExcitation（虚拟引擎额外携带参考峰值 virtualReferencePeak）。
    public void EnqueueChirpOutput(StereoSweepDrive drive, ContinuousSweepConfig? chirp,
        int pre, int channelDelay, double? virtualReferencePeak, int? wasapiTriggerFrame = null)
    {
        if (chirp != null && AsioOutputGenerator is { } generator)
        {
            var playback = PrepareAsioChirpOutput(drive, chirp, out double leftIdle, out double rightIdle);
            generator.EnqueueOneShot(playback.Left, pre, 0, playback.LeftEnabled, playback.RightEnabled,
                channelDelay, playback.Right, null, leftIdle, rightIdle);
        }
        else if (wasapiTriggerFrame is { } frame && _activeEngine is WasapiAudioEngine wasapi)
            wasapi.EnqueueTimedOneShot(drive.Left, pre, 0, drive.LeftEnabled, drive.RightEnabled,
                channelDelay, drive.Right, frame);
        else EnqueueOneShotExcitation(drive.Left, pre, 0, drive.LeftEnabled, drive.RightEnabled,
            channelDelay, drive.Right, virtualReferencePeak);
    }

    public void EnqueueOneShotExcitation(double[] monoSamples, int preSilenceSamples, int postSilenceSamples,
        bool enableCh1, bool enableCh2, int secondChannelDelaySamples, double[]? secondChannelSamples,
        double? virtualReferencePeak)
    {
        // 一次性激励必须有本机可驱动的输出。其长度、静音和两路延时均按输出样本计。
        if (ActiveOutput == AudioOutputConnector.ExternalSource)
            throw new InvalidOperationException("External source has no generator output.");
        if (_activeEngine is VirtualAudioEngine virtualEngine && virtualReferencePeak is double peak)
            virtualEngine.EnqueueOneShotExcitation(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
                secondChannelDelaySamples, secondChannelSamples, peak);
        else
            _activeEngine?.EnqueueOneShotExcitation(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
                secondChannelDelaySamples, secondChannelSamples);
    }

    public void ClearOneShotExcitation() => _activeEngine?.ClearOneShotExcitation();

    /// <summary>创建长时长无截断线性采集收集器（供 Continuous Sweep / Acoustic Response 使用）。</summary>
    public LinearCaptureCollector BeginLinearCapture() => new(this, useAsioAcHistory: false);
    public LinearCaptureCollector BeginLinearCapture(bool useAsioAcHistory) => new(this, useAsioAcHistory);

    public void StartRawWavRecording(string filePath)
    {
        StopRawWavRecording();
        string? dir = Path.GetDirectoryName(filePath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        lock (_rawRecordLock)
        {
            // 用实际输入采样率和两路 IEEE float32 写 WAV。保存的是进入管理器后应用输入均衡的样本，编码会把 double 转成 float。
            _rawWavWriter = new WaveFileWriter(filePath, WaveFormat.CreateIeeeFloatWaveFormat(ActualSampleRate, 2));
            _rawRecordedSamples = 0;
            ActiveRawWavPath = filePath;
        }
    }

    public string? StopRawWavRecording()
    {
        lock (_rawRecordLock)
        {
            string? path = ActiveRawWavPath;
            if (_rawWavWriter is not null)
            {
                // 结束时在写入锁内刷新并关闭文件，让 WAV 头的数据区域长度与已写帧数对应。
                _rawWavWriter.Flush();
                _rawWavWriter.Dispose();
                _rawWavWriter = null;
            }
            ActiveRawWavPath = null;
            return path;
        }
    }

    public (double[] Left, double[] Right) CaptureLatestSnapshot(int sampleCount)
    {
        var snap = CaptureLatestSnapshotWithMeta(sampleCount);
        return (snap.Left, snap.Right);
    }

    public AudioCaptureSnapshot CaptureLatestSnapshotWithMeta(int sampleCount)
    {
        lock (_ringLock)
            return CaptureSnapshotAt(sampleCount, _totalSamplesCaptured, ActualSampleRate);
    }

    /// <summary>Read the monitor planes up to the requested raw snapshot, excluding incomplete transport packets.</summary>
    public (double[][] Channels, long EndSampleIndex)? CaptureMonitorSnapshot(int sampleCount, long endSample)
    {
        lock (_ringLock)
        {
            if (_panelMeters?.MonitorHistory is not { } history) return null;
            long latest = _totalSamplesCaptured - _panelMeters.PendingSampleCount;
            long end = Math.Min(latest, endSample);
            if (end < latest - history.Count) return null;
            int trailing = (int)(latest - end);
            int count = Math.Min(sampleCount, history.Count - trailing);
            if (count <= 0) return null;
            var channels = new double[_ringChannelCount][];
            for (int ch = 0; ch < channels.Length; ++ch)
            {
                var pair = ch < 2 ? history : _extraPanelMeters[ch / 2 - 1].MonitorHistory!;
                channels[ch] = pair.Read(ch % 2, count, trailing);
            }
            return (channels, end);
        }
    }

    // 【环形缓冲按任意历史终点截取快照】
    // 调用方请求“截至会话绝对坐标 endSample 为止的最近 sampleCount 个样本”：
    //   - trailing = _totalSamplesCaptured - endSample 表示所需终点落后于当前最新写指针多少点
    //     （例如 Recorder 报告边界落在当前回调块中间时，trailing > 0）；
    //   - 起点下标 start = (_writeCursor - trailing - count + RingCapacity) % RingCapacity；
    //   - 若窗口横跨数组末尾，则分两段拷贝（[start..RingCapacity-1] + [0..secondPart-1]），
    //     最终交付按时间从早到晚线性排列的全新数组，并附带此刻各实时流式表的最新读数。
    private AudioCaptureSnapshot CaptureSnapshotAt(int sampleCount, long endSample, int sampleRate)
    {
        // A Recorder report can land inside the most recent driver callback.
        int trailing = (int)Math.Clamp(_totalSamplesCaptured - endSample, 0, RingCapacity);
        int count = Math.Clamp(sampleCount, 0, Math.Max(0, _validSampleCount - trailing));
        if (count <= 0)
        {
            return new AudioCaptureSnapshot(
                Array.Empty<double>(), Array.Empty<double>(), null,
                endSample, sampleRate, IsRunning, _hasIndependentDualChannels);
        }

        var left = new double[count];
        var right = new double[count];
        double[]? syncRef = _hasSyncReference ? new double[count] : null;
        double[][]? channels = _ringChannelCount > 2 ? new double[_ringChannelCount][] : null;
        if (channels is not null)
        {
            channels[0] = left;
            channels[1] = right;
            for (int ch = 2; ch < channels.Length; ch++) channels[ch] = new double[count];
        }

        // 若窗口跨过数组末尾，分两次复制，将样本按时间从早到晚交付。
        int start = (_writeCursor - trailing - count + RingCapacity) % RingCapacity;
        int firstPart = Math.Min(count, RingCapacity - start);
        int secondPart = count - firstPart;

        Array.Copy(_ringLeft, start, left, 0, firstPart);
        Array.Copy(_ringRight, start, right, 0, firstPart);
        if (syncRef is not null) Array.Copy(_ringSyncRef, start, syncRef, 0, firstPart);
        if (channels is not null)
        {
            for (int ch = 2; ch < channels.Length; ch++)
                if (_ringExtraChannels[ch] is { } src)
                    Array.Copy(src, start, channels[ch], 0, firstPart);
        }

        if (secondPart > 0)
        {
            Array.Copy(_ringLeft, 0, left, firstPart, secondPart);
            Array.Copy(_ringRight, 0, right, firstPart, secondPart);
            if (syncRef is not null) Array.Copy(_ringSyncRef, 0, syncRef, firstPart, secondPart);
            if (channels is not null)
            {
                for (int ch = 2; ch < channels.Length; ch++)
                    if (_ringExtraChannels[ch] is { } src)
                        Array.Copy(src, 0, channels[ch], firstPart, secondPart);
            }
        }

        return new AudioCaptureSnapshot(
            left, right, syncRef, endSample, sampleRate, IsRunning,
            _hasIndependentDualChannels, _streamingPhaseMeter?.Latest, _streamingBenchPipeline?.Latest,
            _generatorFileStarts.Count == 0 ? null : _generatorFileStarts.Where(i => i >= endSample - count && i < endSample).ToArray(), _digitalWords?.Reading)
            { PanelReading = _panelMeters?.Latest, Channels = channels };
    }

    public void ClearBuffer()
    {
        lock (_ringLock)
        {
            // 新会话同时丢弃历史采样和历史检测器。否则即便数组清空，旧滤波状态仍会影响首批表值。
            Array.Clear(_ringLeft);
            Array.Clear(_ringRight);
            for (int ch = 2; ch < _ringExtraChannels.Length; ch++)
                if (_ringExtraChannels[ch] is { } extra) Array.Clear(extra);
            _ringChannelCount = 2;
            Array.Clear(_ringSyncRef);
            _writeCursor = 0;
            _validSampleCount = 0;
            _totalSamplesCaptured = 0;
            if (_digitalWords!=null) _digitalWords=new();
            _hasSyncReference = false;
            _generatorFileStarts.Clear();
            _hasIndependentDualChannels = true;
            _asioAcLeft = _asioAcRight = null;
            _streamingPhaseMeter = null;
            _streamingBenchPipeline = null;
            _panelMeters = null;
            _extraPanelMeters = [];
        }
    }

    private void OnEngineStateChanged(string status)
    {
        lock (_ringLock)
        {
            if (_activeEngine?.HasReachedEof == true)
            {
                _panelMeters?.CompleteInput();
                foreach (var pair in _extraPanelMeters) pair.CompleteInput();
                _recorderMeters?.CompleteInput(PublishRecorderReading);
                CloseRecorderCapture(null);
            }
            else if (_activeEngine?.IsRunning == false)
                CloseRecorderCapture(new InvalidOperationException("Acquisition stopped."));
        }
        EngineStateChanged?.Invoke(status);
    }

    private void PublishRecorderReading(StreamingBenchReading reading)
    {
        long end = _recorderMeterStart + reading.EndSampleIndex;
        int waveformLength = Math.Clamp(reading.ReportSampleCount, 256, 16384);
        if (_scanRecorderInput)
            waveformLength = (int)Math.Min(RingCapacity, Math.Max(waveformLength, end - _recorderDeliveredEnd));
        var frame = CaptureSnapshotAt(waveformLength, end, reading.SampleRate) with { BenchReading = reading };
        if (_publishRecorderFrame?.Invoke(frame) == true) _recorderDeliveredEnd = end;
    }

    // ========================================================================
    // 【核心数据管线总入口 OnEngineBlockCaptured】
    // ------------------------------------------------------------------------
    // 从声卡跟读一次测量，可以把断点放在这里。所有后端（WASAPI / ASIO / Virtual / WAV）
    // 都已把硬件字节或波形解码成数字满幅 double[-1, +1] 的 StereoAudioBlock。
    // 本方法在音频采集线程中被高频同步调用，执行严格有序的 6 步管线：
    //   Step 1（会话守卫）：比对 pathEqualizers 引用，丢弃旧会话停机途中的在途回调；
    //   Step 2（原始码字统计）：_digitalWords 先看均衡前的原始解码样本；
    //   Step 3（输入均衡）：inputEqualizer 就地滤波，使环形缓冲、实时表、FFT、录盘和外部订阅者
    //          全部看到一致的输入路径频响；
    //   Step 4（写环形缓冲 + 推进绝对样本号）：更新 _ringLeft/_ringRight/多通道/参考与 _totalSamplesCaptured；
    //   Step 5（同步更新有历史状态的实时仪表）：ASIO AC 耦合支路 → 连续相位表 → Bench 主表 →
    //          独立 4 Hz 面板表 → Recorder 记录仪流水线；
    //   Step 6（原始 WAV 录盘 + 锁外广播）：先在独立 _rawRecordLock 写盘，最后【完全释放锁】再
    //          触发 AudioBlockCaptured 事件，避免订阅者（监听流、BenchFrameCapture、LinearCaptureCollector）
    //          回调回来读 Manager 状态时产生死锁。
    // 若关心 Bench 表头如何响应电平突变，往下跟 StreamingBenchPipeline.Process；
    // 若关心 Sequence 怎样从记录算失真，跟到 ReadSequenceToneAsync -> BenchFrameCapture.ReadAsync。
    // ========================================================================
    private void OnEngineBlockCaptured(StereoAudioBlock block, AudioPathEqualizers pathEqualizers,
        SignalPathEqualizer inputEqualizer)
    {
        int len = Math.Min(block.Left.Length, block.Right.Length);
        if (len <= 0) return;

        lock (_ringLock)
        {
            // Step 1~3：验证令牌防止旧引擎残包污染新会话；先统计原始数字字，再施加输入 EQ。
            if (!ReferenceEquals(pathEqualizers, Volatile.Read(ref _pathEqualizers))) return;
            _digitalWords?.Add(block);
            inputEqualizer.Process(pathEqualizers.Input, block.SampleRate, block.Left, block.Right);
            // Step 4：写入显示环形缓冲。若单块长度大于 RingCapacity，只把末尾 RingCapacity 点写入环形缓冲，
            // 但后续 Step 5 的流式实时表仍严格按时间顺序消化完整的 len 个样本，不会漏点。
            int srcOffset = len > RingCapacity ? len - RingCapacity : 0;
            int copyLen = Math.Min(len, RingCapacity);
            int firstPart = Math.Min(copyLen, RingCapacity - _writeCursor);
            int secondPart = copyLen - firstPart;

            Array.Copy(block.Left, srcOffset, _ringLeft, _writeCursor, firstPart);
            Array.Copy(block.Right, srcOffset, _ringRight, _writeCursor, firstPart);
            int channelCount = Math.Clamp(block.ChannelCount, 1, SignalPathConfig.MaxAsioChannels);
            bool inputMapChanged = _ringChannelCount != channelCount;
            _ringChannelCount = channelCount;
            if (channelCount > 2 && block.Channels is { Length: > 2 } extraChannels)
            {
                for (int ch = 2; ch < channelCount && ch < extraChannels.Length; ch++)
                {
                    if (extraChannels[ch].Length < len) continue;
                    var ring = _ringExtraChannels[ch] ??= new double[RingCapacity];
                    Array.Copy(extraChannels[ch], srcOffset, ring, _writeCursor, firstPart);
                }
            }

            // 发生器标记原先以块为单位定位。加上已经接收的帧数变为会话内绝对下标，随后清除已被环形缓冲覆盖的标记。
            if (block.FileStartOffsets is {} starts)
                foreach (int offset in starts) _generatorFileStarts.Enqueue(_totalSamplesCaptured + offset);
            while (_generatorFileStarts.TryPeek(out long mark) && mark < _totalSamplesCaptured + len - RingCapacity)
                _generatorFileStarts.Dequeue();
            bool blockHasRef = block.ReferenceLeft is not null && block.ReferenceLeft.Length >= len;
            _hasSyncReference = blockHasRef;
            _hasIndependentDualChannels = block.HasIndependentDualChannels;
            if (blockHasRef) Array.Copy(block.ReferenceLeft!, srcOffset, _ringSyncRef, _writeCursor, firstPart);

            if (secondPart > 0)
            {
                Array.Copy(block.Left, srcOffset + firstPart, _ringLeft, 0, secondPart);
                Array.Copy(block.Right, srcOffset + firstPart, _ringRight, 0, secondPart);
                if (channelCount > 2 && block.Channels is { Length: > 2 } extraChannelsWrap)
                {
                    for (int ch = 2; ch < channelCount && ch < extraChannelsWrap.Length; ch++)
                    {
                        if (extraChannelsWrap[ch].Length < len) continue;
                        var ring = _ringExtraChannels[ch] ??= new double[RingCapacity];
                        Array.Copy(extraChannelsWrap[ch], srcOffset + firstPart, ring, 0, secondPart);
                    }
                }
                if (blockHasRef) Array.Copy(block.ReferenceLeft!, srcOffset + firstPart, _ringSyncRef, 0, secondPart);
            }

            // 数组下标到了末端会绕回，不能单靠下标判断快照新旧。下面的累计采样数另行向前增长，消费者可用它区分重画同一帧和收到新帧。
            _writeCursor = (_writeCursor + copyLen) % RingCapacity;
            _validSampleCount = Math.Min(RingCapacity, _validSampleCount + copyLen);
            _totalSamplesCaptured += len;
            if (HasNominalAsioSweepTiming) PublishAsioAcBlock(block, len);
            if (block.SampleRate >= 8000)
            {
                // 相位表的时间尺度依赖采样率。相同采样率沿用历史，采样率改变后从新的状态计算。
                if (_streamingPhaseMeter?.SampleRate != block.SampleRate)
                    _streamingPhaseMeter = new(block.SampleRate);
                _streamingPhaseMeter.Process(block.Left.AsSpan(0, len), block.Right.AsSpan(0, len));

                // 声卡以实际采样率送来一块数据。滤波系数和每次读数的样本数都依赖这个速率。
                // 同一采样率下复用这一台表，下一次回调才能接着上一次的滤波状态算。
                if (_streamingBenchPipeline?.SampleRate != block.SampleRate)
                {
                    _streamingBenchPipeline = new StreamingBenchPipeline(block.SampleRate, _liveAnalyzerFilter);
                    _streamingBenchPipeline.Configure(_liveAnalyzerFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
                }
                _streamingBenchPipeline.Process(block.Left.AsSpan(0, len), block.Right.AsSpan(0, len));
                // 面板以独立状态消费同一组输入样本，用面板的更新节奏推进检测器。采集仪表的读数刷新不会替它推进。
                if (CapturePanelReadings)
                {
                    // Both consumers receive the same calibrated PCM. Reading the Panel
                    // advances detector state at 4 Hz, independently of acquisition meters.
                    if (_panelMeters?.SampleRate != block.SampleRate || inputMapChanged)
                    {
                        StreamingBenchPipeline NewPair() =>
                            new(block.SampleRate, _panelFilter, StreamingBenchPipeline.PanelReadingsPerSecond)
                            { MonitorHistory = new() };
                        _panelMeters = NewPair();
                        _panelMeters.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
                        _extraPanelMeters = new StreamingBenchPipeline[(channelCount - 1) / 2];
                        for (int pair = 0; pair < _extraPanelMeters.Length; ++pair)
                            _extraPanelMeters[pair] = NewPair();
                    }
                    _panelMeters.Process(block.Left.AsSpan(0, len), block.Right.AsSpan(0, len));
                    for (int pair = 0; pair < _extraPanelMeters.Length; ++pair)
                    {
                        int ch = 2 * pair + 2;
                        var extra = block.Channels!;
                        _extraPanelMeters[pair].Process(extra[ch].AsSpan(0, len),
                            extra[Math.Min(ch + 1, channelCount - 1)].AsSpan(0, len));
                    }
                }
                if (_publishRecorderFrame is not null)
                {
                    if (_recorderMeters?.SampleRate != block.SampleRate)
                    {
                        _recorderMeterStart = _totalSamplesCaptured - len;
                        _recorderMeters = StreamingBenchPipeline.ForRecorder(block.SampleRate, _panelFilter, _recorderReadingRateHz);
                        _recorderMeters.Configure(_panelFilter, _liveCh1GainDb, _liveCh2GainDb, _liveGeneratorFreqHz);
                    }
                    _recorderMeters.Process(block.Left.AsSpan(0, len), block.Right.AsSpan(0, len), PublishRecorderReading);
                    if (_scanRecorderInput && _recorderDeliveredEnd < _totalSamplesCaptured)
                    {
                        int scanLength = (int)Math.Min(RingCapacity, _totalSamplesCaptured - _recorderDeliveredEnd);
                        var scan = CaptureSnapshotAt(scanLength, _totalSamplesCaptured, block.SampleRate) with { BenchReading = null };
                        if (_publishRecorderFrame.Invoke(scan)) _recorderDeliveredEnd = _totalSamplesCaptured;
                    }
                }
            }
        }

        lock (_rawRecordLock)
        {
            if (_rawWavWriter is not null)
            {
                // WAV 写入顺序是 L0、R0、L1、R1。计时只加 len 帧，两声道的两个浮点数仍属于同一采样时刻。
                var interleaved = new float[len * 2];
                for (int i = 0; i < len; i++)
                {
                    interleaved[i * 2] = (float)block.Left[i];
                    interleaved[i * 2 + 1] = (float)block.Right[i];
                }
                _rawWavWriter.WriteSamples(interleaved, 0, interleaved.Length);
                _rawRecordedSamples += len;
            }
        }

        // 转发时释放内部锁，连续采集者可保存完整样本块，并通过会话样本计数定位窗口。
        AudioBlockCaptured?.Invoke(block);
    }

    // 【ASIO 连续扫频专用 10 Hz 交流耦合预调理支路】
    // 对标 APx500 行为：在 ASIO 连续流进入扫频裁剪窗之前，若分析器开启了 10 Hz 4 阶巴特沃斯高通（AC 耦合），
    // 需要从会话开始就持续让 IIR 滤波器处于稳态（避免截取扫频窗后再滤波导致严重的起振瞬态）。
    // 将滤波输出单独发往 AsioAcBlockCaptured，而主环形缓冲与示波器仍保留未经此高通的原始直流成分。
    private void PublishAsioAcBlock(StereoAudioBlock block, int count)
    {
        if (_asioAcSampleRate != block.SampleRate || _asioAcStereo != block.HasIndependentDualChannels)
        {
            _asioAcSampleRate = block.SampleRate;
            _asioAcStereo = block.HasIndependentDualChannels;
            _asioAcLeft = _asioAcRight = null;
        }
        bool ac = Math.Abs(_liveAnalyzerFilter.HighPassHz - 10.0) < .05 && _liveAnalyzerFilter.HighPassType == HighPassFilterType.Butterworth4;
        _asioAcLeft = ac && _liveAnalyzerFilter.Ch1HighPassEnabled ? _asioAcLeft ?? new(block.SampleRate) : null;
        _asioAcRight = ac && _liveAnalyzerFilter.Ch2HighPassEnabled ? _asioAcRight ?? new(block.SampleRate) : null;
        if (_asioAcLeft != null)
        {
            if (_asioAcLeftSamples.Length != count) _asioAcLeftSamples = new double[count];
            _asioAcLeft.Process(block.Left.AsSpan(0, count), _asioAcLeftSamples);
        }
        if (_asioAcRight != null)
        {
            if (_asioAcRightSamples.Length != count) _asioAcRightSamples = new double[count];
            _asioAcRight.Process(block.Right.AsSpan(0, count), _asioAcRightSamples);
        }
        AsioAcBlockCaptured?.Invoke(block with
        {
            Left = _asioAcLeft == null ? block.Left : _asioAcLeftSamples,
            Right = _asioAcRight == null ? block.Right : _asioAcRightSamples
        });
    }

    public void Dispose() => Stop();
}

// 【线程安全的可重入路径均衡旁路租约】
// 使用原子引用计数 _bypassCount 支持多个测量/校准步骤嵌套请求暂时绕过输入/输出 EQ：
// 只要 _bypassCount > 0，Input/Output 返回 null（底层 SignalPathEqualizer 收到 null 会清空 FIR 历史尾段）；
// 所有 Lease 释放归零后，下一块音频自动按当前用户配置重建 EQ 滤波器。
internal sealed class AudioPathEqualizers(SignalPathConfig path)
{
    private int _bypassCount;
    // A null setting clears the streaming FIR tail. The first block after release
    // rebuilds the filter using the current user setting.
    internal PathEqSettings? Input => Volatile.Read(ref _bypassCount) == 0 ? path.InputEq : null;
    internal PathEqSettings? Output => Volatile.Read(ref _bypassCount) == 0 ? path.OutputEq : null;

    internal IDisposable Bypass()
    {
        Interlocked.Increment(ref _bypassCount);
        return new Lease(this);
    }

    private sealed class Lease(AudioPathEqualizers owner) : IDisposable
    {
        private AudioPathEqualizers? _owner = owner;

        public void Dispose()
        {
            // 原子交换置 null 确保即便 Lease.Dispose() 被重复调用，也只会把 _bypassCount 减 1 一次。
            if (Interlocked.Exchange(ref _owner, null) is { } session)
                Interlocked.Decrement(ref session._bypassCount);
        }
    }
}

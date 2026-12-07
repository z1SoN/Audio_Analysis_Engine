// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// ============================================================================
// 《模块导读》AsioAudioEngine.cs — 直连原生 ASIO 声卡驱动的全双工实时音频引擎
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：MeasurementService / SignalPath 音频路由层（通过 IAudioEngine 统一控制启停与激励更新）。
//    - 下游：通过 NAudio 的 AsioDriver COM 封装直连系统已注册的 64 位原生 ASIO 声卡驱动。
//    - 解决的问题：提供低延迟、逐比特无改写（Bit-Transparent）、严格同频全双工（Full-Duplex）的
//      实时采集与激励回放，并把各通道异构的原生 PCM/浮点格式统一归一化为线性 FS（[-1.0, +1.0]）投递给分析层。
//
// 2. 直观类比与底层契约（具象消退）：
//    - 为什么 ASIO 比普通 Windows 系统混音器（MME / WASAPI 共享模式）延迟更低、测量更准？
//      普通系统音频路径会把声音送进操作系统的软件混音器，经过重采样、系统音量缩放、动态限幅器甚至音效插件，
//      既破坏逐比特精度又增加几十毫秒缓冲；而 ASIO 直接绕开操作系统混音器，由声卡硬件晶振时钟触发 DMA 中断，
//      通过“双缓冲乒乓切换（Double Buffering，Bank 0 与 Bank 1 交替）”把原始非交错（Planar）通道内存指针
//      直接交到回调手里：硬件正在收发 Bank 0 时，CPU 读写 Bank 1；下一拍立即对调。
//    - 物理量与单位契约：
//        * 采样率 Fs（Hz），块长 N = _frames（samples），单块耗时 ΔT = N / Fs（s）；
//        * 硬件往返延迟 RoundTripLatency = inputLatency + outputLatency（samples）；
//        * 所有送入/送出测量层的数值均采用线性满幅标度（FS，正弦峰值 1.0 = 0 dBFS，RMS = 1/√2）。
//
// 3. 推荐阅读顺序：
//    AsioBufferLimits / AsioDriverCapabilities（驱动能力模型） -> StartDriver（COM 初始化、通道映射与建缓冲）
//    -> ProcessBuffers / ExchangeBank（实时硬中断回调主路径） -> StreamFailed / CloseDriver（安全异步停流）
//    -> AsioNativeBuffer / AsioPcmFormat（原生双缓冲指针表与多格式 PCM 编解码）。
// ============================================================================
using System.Buffers.Binary;
using System.Runtime.InteropServices;
using ApxRemix.Core.Dsp;
using ApxRemix.Core.Models;
using NAudio.Wave;
using NAudio.Wave.Asio;

namespace ApxRemix.Core.Audio;

// 驱动回报的缓冲帧数约束四元组（单位均为 samples / frames per channel）：
// Minimum/Maximum 为合法上下界，Preferred 为推荐值，Granularity 为步进规则（见 AsioBufferSize）。
public readonly record struct AsioBufferLimits(int Minimum, int Maximum, int Preferred, int Granularity)
{
    public int Select(int requested, int current) => requested > Maximum ? current :
        AsioBufferSize.Select(requested, Minimum, Maximum, Preferred, Granularity);
}

// 一次 ASIO 驱动能力快照：汇总全部输入/输出通道名、原生采样格式、通道组号、采样率支持与可选时钟源。
public sealed record AsioDriverCapabilities(string[] Inputs, string[] Outputs, AsioBufferLimits? Buffer)
{
    public int? CurrentRate { get; init; }
    public int[] SupportedRates { get; init; } = [];
    public AsioSampleType[] InputTypes { get; init; } = [];
    public AsioSampleType[] OutputTypes { get; init; } = [];
    public int[] InputGroups { get; init; } = [];
    public int[] OutputGroups { get; init; } = [];
    public AsioClockChoice[] Clocks { get; init; } = [];

    // 组装每个物理端口的稳定身份描述（方向、物理索引、名称、组号、样本类型），用于手动映射一致性核验与 Auto Map 解析。
    public AsioPortIdentity[] GetPorts(bool input)
    {
        var names = input ? Inputs : Outputs;
        var types = input ? InputTypes : OutputTypes;
        var groups = input ? InputGroups : OutputGroups;
        return names.Select((name, index) => new AsioPortIdentity(input, index, name,
            index < groups.Length ? groups[index] : null, index < types.Length ? (int)types[index] : null)).ToArray();
    }

    // 生成面向界面/诊断展示的原生样本格式可读说明（区分容器总位宽与有效数据位宽，如 "24-bit in 32-bit PCM"）。
    public static string DescribeSampleType(AsioSampleType type, bool input)
    {
        try
        {
            var format = AsioPcmFormat.From(type);
            string width = format.BitDepth == 8 * format.Bytes ? $"{format.BitDepth}-bit" :
                $"{format.BitDepth}-bit in {8 * format.Bytes}-bit";
            string container = $"{width} {(format.Floating ? "float" : "PCM")} container ({type})";
            if (!input) return container;
            // APx 10.0.0.17 Mixer.GetBitDepth reports at most 24 bits to OnInputSamples.
            // The original MSB branch reports 24 even though Unpack leaves the destination untouched.
            return format.BigEndian ? $"{container} · APx reports 24-bit (no input unpack)" :
                $"{container} · APx analysis {Math.Min(24, format.BitDepth)}-bit";
        }
        catch (NotSupportedException) { return $"{type} (unsupported)"; }
    }
}

/// <summary>ASIO full-duplex engine. Each physical channel has its own native sample type.</summary>
// ASIO 驱动的一次回调同时提供采集和播放缓冲。每个物理声道有自己的采样格式，
// 所以在各声道的字节边界做编解码，交给测量层的是同一采样时钟下的两条数值序列。
public sealed partial class AsioAudioEngine(bool capture = true, bool playback = true) : IAudioEngine
{
    // ------------------------------------------------------------------------
    // 核心状态字段与生命周期说明：
    // - Generator / _outputEq ：发生器与输出均衡器 DSP，跨音频回调保留相位与滤波延迟线，每次 StartDriver() 重置。
    // - _generatorConfig      ：发生器参数快照，由 UpdateGenerator() 克隆后 Volatile.Write 无锁发布给实时回调。
    // - _driver / _callbacks  ：当前打开的原生 COM 驱动对象与回调委托结构体；必须作为实例字段长期保活，
    //                           否则 GC 回收委托后原生驱动调用回调指针会立刻引发 AccessViolation 崩溃！
    // - _buffers / _pinnedBuffers：固定在托管堆上的 ASIOBufferInfo[]（GCHandleType.Pinned），
    //                           保证驱动持有的指针在流运行期间永不被 GC 压缩移动；CloseDriver() 时解除固定。
    // - _outputReady          ：标记驱动是否支持 ASIOOutputReady 优化（支持时可在回调结尾提前通知 DAC 取数，降低 1 块延迟）。
    // - _ownerContext         ：记录启动驱动时的 SynchronizationContext（如 UI 线程），供异常停流时切回创建线程释放 COM。
    // - OpenDrivers           ：进程级静态互斥表（按驱动名索引），防止对同一 ASIO 驱动重复打开第二路冲突流，
    //                           并允许查询接口复用活动流的缓存能力。
    // - _running              ：原子运行标志（0=停止，1=运行）。
    // - _latencySamples       ：驱动回报的往返延迟（inputLatency + outputLatency，单位 samples；-1 表示未知），
    //                           支持在运行中被 kAsioLatenciesChanged 动态刷新。
    // - _scratch / _silence / _drive1 / _drive2 / _extraDrive / _silenceDrive：
    //                           在 StartDriver() 中一次性预分配的回调复用缓冲区，避免实时回调内反复 new 大数组触发 GC 卡顿。
    // ------------------------------------------------------------------------
    internal SignalGeneratorDsp Generator { get; } = new() { AsioSine = new(), AsioPatterns = new() };
    private readonly object _lifecycle = new();
    private GeneratorConfig _generatorConfig = new();
    private SignalPathEqualizer _outputEq = new();
    private SignalPathConfig? _path;
    internal AudioPathEqualizers? PathEqualizers { get; init; }
    private AsioDriver? _driver;
    private AsioCallbacks _callbacks;
    private AsioNativeBuffer[] _buffers = [];
    private GCHandle _pinnedBuffers;
    private bool _outputReady;
    private AsioChannelInfo[] _inputs = [], _outputs = [];
    private string? _openedName;
    private bool _buffersRequested, _startRequested;
    private SynchronizationContext? _ownerContext;
    private static readonly Dictionary<string, AsioAudioEngine> OpenDrivers = new(StringComparer.OrdinalIgnoreCase);
    private int _running;
    private int[] _inputChannels = [], _outputChannels = [];
    private AsioPcmFormat[] _inputFormats = [], _outputFormats = [];
    private int[] _inputBitDepths = [];
    private int[]? _measurementSources;
    private int _frames;
    private AsioBufferLimits _bufferLimits;
    private AsioDriverCapabilities? _capabilities;
    // These are UI suggestions. Any other whole-Hz value is queried directly on commit.
    internal static readonly int[] RateSuggestions =
        [4000, 8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 64000,
         88200, 96000, 128000, 176400, 192000, 216000, 256000, 352800, 384000, 705600, 768000, 1536000];
    private volatile int _latencySamples = -1;
    private int? RoundTripLatency
    {
        get
        {
            int samples = _latencySamples;
            return samples >= 0 ? samples : null;
        }
    }
    private byte[] _scratch = [], _silence = [];
    private double[] _drive1 = [], _drive2 = [], _extraDrive = [], _silenceDrive = [];

    public AudioBackendMode BackendMode => AudioBackendMode.Asio;
    public bool IsRunning => Volatile.Read(ref _running) != 0;
    public int ActualSampleRate { get; private set; } = 48000;
    public int? InputBitDepth { get; private set; }
    public int[]? InputBitDepths => _inputBitDepths.Length > 0 ? (int[])_inputBitDepths.Clone() : null;
    public int InputChannelCount => _measurementSources?.Length ?? _inputChannels.Length;
    public int OutputChannelCount => _outputChannels.Length;
    public int OutputSampleRate => playback ? ActualSampleRate : 0;
    // One buffer can already be playing and its successor queued when a generator edit arrives.
    // 按样本数记录驱动链延迟。两块缓冲加驱动报告的输入、输出延迟，用于等待发生器的新设置传播到采集端。
    // 例如 48 kHz 时一块 256 帧耗时 256 / 48000 ≈ 5.33 ms，单是两块就约 10.67 ms。
    internal int GeneratorBufferDelaySamples => capture && playback ? 2 * _frames + (RoundTripLatency ?? 0) : 0;
    internal int SweepQuietLeadInSamples => capture && playback ? _frames : 0;
    internal bool HasNominalSweepTiming => IsRunning && capture && playback && RoundTripLatency.HasValue;
    public bool HasActiveOneShotExcitation => Generator.HasActiveOneShot;
    public string StatusDescription { get; private set; } = "ASIO (Idle)";

    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;
    public AsioSessionChange? AsioSessionChange { get; private set; }

    public static IReadOnlyList<AudioDeviceInfo> EnumerateDrivers()
    {
        IEnumerable<string> drivers = AsioOut.GetDriverNames();
        return drivers.Distinct(StringComparer.OrdinalIgnoreCase)
            .Select(name => new AudioDeviceInfo(name, name, AudioBackendMode.Asio, ChannelCount: 0)).ToArray();
    }

    /// <summary>Reads channel names without preparing buffers, or reuses the open driver's capabilities.</summary>
    public static (string[] Inputs, string[] Outputs) GetChannelNames(string driverName)
    {
        var info = GetCapabilities(driverName);
        return (info.Inputs, info.Outputs);
    }

    public static (string[] Inputs, string[] Outputs, AsioBufferLimits? Buffer) GetCapabilities(string driverName)
    {
        var caps = GetDriverCapabilities(driverName);
        return (caps.Inputs, caps.Outputs, caps.Buffer);
    }

    public static AsioDriverCapabilities GetDriverCapabilities(string driverName) => GetDriverCapabilities(driverName, null);

    public static AsioDriverCapabilities SetRateAndReadCapabilities(string driverName, int rate) =>
        GetDriverCapabilities(driverName, rate);

    private static AsioDriverCapabilities GetDriverCapabilities(string driverName, int? requestedRate)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(driverName);
        lock (OpenDrivers)
        {
            // 通道列表也可能在正在测量时被查询，先复用活动驱动已缓存的硬件通道信息。
            // 仅查询离线驱动时临时初始化 COM 对象，读完输入和输出名称就释放。
            if (OpenDrivers.TryGetValue(driverName, out var open))
            {
                if (open._driver == null) throw new InvalidOperationException($"{driverName} is closing.");
                if (requestedRate.HasValue && open.ActualSampleRate != requestedRate.Value)
                    throw new InvalidOperationException($"Stop the active {driverName} stream before changing its rate.");
                return open._capabilities!;
            }

            var native = AsioDriver.GetAsioDriverByName(driverName);
            try
            {
                if (!native.Init(IntPtr.Zero))
                    throw new InvalidOperationException($"Failed to initialize {driverName}: {native.GetErrorMessage()}");
                if (requestedRate.HasValue) ConfigureRate(native, driverName, requestedRate.Value);
                return ReadDriverSnapshot(native);
            }
            finally { native.ReleaseComAsioDriver(); }
        }
    }

    private static void ConfigureRate(AsioDriver driver, string name, int rate)
    {
        if (!driver.CanSampleRate(rate))
        {
            var supported = RateSuggestions.Where(r => driver.CanSampleRate(r)).ToArray();
            string alternatives = supported.Length > 0 ? $"Available sample rates: {string.Join(", ", supported)} Hz."
                : "The driver reports no available standard sample rate. Check whether its device is connected and available.";
            throw new InvalidOperationException($"{name} does not support {rate} Hz. {alternatives}");
        }
        if (driver.GetSampleRate() != rate) driver.SetSampleRate(rate);
        double actual = driver.GetSampleRate();
        if (actual != rate) throw new InvalidOperationException($"{name} reports {actual} Hz after requesting {rate} Hz.");
    }

    private static AsioDriverCapabilities ReadCapabilities(AsioDriver native, AsioChannelInfo[] inputs,
        AsioChannelInfo[] outputs, AsioBufferLimits limits, int[]? supportedRates = null)
    {
        double current = native.GetSampleRate();
        int? rate = current > 0 && current <= int.MaxValue && current == Math.Truncate(current) ? (int)current : null;
        return new(inputs.Select(c => c.name).ToArray(), outputs.Select(c => c.name).ToArray(), limits)
        {
            CurrentRate = rate,
            SupportedRates = supportedRates ?? RateSuggestions.Concat(rate.HasValue ? [rate.Value] : Array.Empty<int>())
                .Distinct().Order().Where(r => native.CanSampleRate(r)).ToArray(),
            InputTypes = inputs.Select(c => c.type).ToArray(),
            OutputTypes = outputs.Select(c => c.type).ToArray(),
            InputGroups = inputs.Select(c => c.channelGroup).ToArray(),
            OutputGroups = outputs.Select(c => c.channelGroup).ToArray(),
            Clocks = AsioClockControls.Read(native)
        };
    }

    public static bool CanSetRate(string driverName, int rate)
    {
        if (rate <= 0) return false;
        lock (OpenDrivers)
        {
            if (OpenDrivers.TryGetValue(driverName, out var open))
                return open._driver?.CanSampleRate(rate) == true;
            var native = AsioDriver.GetAsioDriverByName(driverName);
            try { return native.Init(IntPtr.Zero) && native.CanSampleRate(rate); }
            finally { native.ReleaseComAsioDriver(); }
        }
    }

    public void Start(SignalPathConfig pathConfig, GeneratorConfig initialGenerator)
    {
        lock (_lifecycle) StartDriver(pathConfig, initialGenerator);
    }

    // 启动原生 ASIO 全双工会话的核心流程（全程在 _lifecycle 锁内串行执行）：
    //   1) 打开 COM 驱动并按顺序设置时钟源、验证并锁定采样率 Fs、读取通道清单与缓冲极限；
    //   2) 通过 SignalPathConfig.ResolveAsioChannelList 解析逻辑->物理通道映射（支持 Auto Map 与手动端口校验）；
    //   3) 构造去重后的 AsioNativeBuffer[] 并 Pin 住地址，调用 CreateBuffers 让驱动分配双缓冲（Bank 0 / Bank 1）；
    //   4) 探测 OutputReady 支持、预分配无 GC 复用的字节与双精度暂存区，把两面输出缓冲预填静音；
    //   5) 查询硬件输入/输出延迟、发布 _running = 1 并调用 driver.Start() 正式开启硬件时钟回调。
    // 注意：若任意一步失败，catch 块立即调用 Stop() 按逆序彻底释放资源，防止驱动悬空锁死声卡。
    private void StartDriver(SignalPathConfig pathConfig, GeneratorConfig initialGenerator)
    {
        Stop();
        // 保留创建驱动的线程上下文，供回调发现故障时调度关闭。新会话的发生器和均衡器由初始状态开始。
        _ownerContext = SynchronizationContext.Current;
        _path = pathConfig;
        _outputEq = new();
        Generator.Reset();
        UpdateGenerator(initialGenerator);
        string? name = pathConfig.AsioDriverName;
        if (string.IsNullOrWhiteSpace(name))
            throw new InvalidOperationException("请选择要使用的 ASIO 驱动。");

        int rate = pathConfig.SampleRate > 0 ? pathConfig.SampleRate : 48000;
        try
        {
            AsioDriver driver;
            lock (OpenDrivers)
            {
                if (OpenDrivers.ContainsKey(name))
                    throw new InvalidOperationException($"{name} already has an open ASIO stream.");
                driver = _driver = AsioDriver.GetAsioDriverByName(name);
                if (!driver.Init(IntPtr.Zero))
                    throw new InvalidOperationException($"Failed to initialize {name}: {driver.GetErrorMessage()}");
                // 激励相位、滤波系数和记录时长都依赖每秒样本数。
                // 先用驱动查询有效速率，再回读实际设置，防止按请求速率给另一时钟产生的数据标频。
                if (pathConfig.AsioClockSource is { } clock) AsioClockControls.Apply(driver, clock);
                ConfigureRate(driver, name, rate);
                ActualSampleRate = rate;
                driver.GetChannels(out int inputs, out int outputs);
                _inputs = Enumerable.Range(0, inputs).Select(i => driver.GetChannelInfo(i, true)).ToArray();
                _outputs = Enumerable.Range(0, outputs).Select(i => driver.GetChannelInfo(i, false)).ToArray();
                driver.GetBufferSize(out int min, out int max, out int preferred, out int step);
                _bufferLimits = new(min, max, preferred, step);
                _capabilities = ReadCapabilities(driver, _inputs, _outputs, _bufferLimits);
                _ownerThreadId = Environment.CurrentManagedThreadId;
                OpenDrivers.Add(name, this);
                _openedName = name;
            }

            // 每个逻辑通道映射到一个物理通道，再按该物理通道的原生格式换算。
            // 全部活动输入位宽相同时报共同值，不同时由 InputBitDepths 逐通道报告。
            var endpoints = new List<string>();
            _inputChannels = [];
            _outputChannels = [];
            _inputFormats = [];
            _outputFormats = [];
            _inputBitDepths = [];
            _measurementSources = null;
            if (capture)
            {
                _inputChannels = pathConfig.ResolveAsioChannelList(true, _inputs.Length,
                    _inputs.Select(c => new AsioPortIdentity(true, c.channel, c.name, c.channelGroup, (int)c.type)).ToArray());
                _inputFormats = _inputChannels.Select(index => AsioPcmFormat.From(_inputs[index].type)).ToArray();
                ConfigureMeasurementSources(pathConfig.AsioMeasurementSources);
                endpoints.Add($"In {ChannelListLabel(_inputs, _inputChannels)}");
            }
            if (playback)
            {
                _outputChannels = pathConfig.ResolveAsioChannelList(false, _outputs.Length,
                    _outputs.Select(c => new AsioPortIdentity(false, c.channel, c.name, c.channelGroup, (int)c.type)).ToArray());
                _outputFormats = _outputChannels.Select(index => AsioPcmFormat.From(_outputs[index].type)).ToArray();
                Generator.AsioPatterns!.SetOutputDepths(_outputFormats.Select(ApxLoopbackOutputMixer.OutputDepth).ToArray());
                endpoints.Add($"Out {ChannelListLabel(_outputs, _outputChannels)}");
            }

            // 驱动决定一块原生缓冲包含多少帧。所有已选通道共享这个时间长度，但单帧字节数可以不同。
            _buffers = AsioNativeBuffer.Build(capture ? _inputChannels : [], playback ? _outputChannels : []);
            _frames = AsioBufferSize.Activate(pathConfig.AsioBufferFrames, _bufferLimits.Minimum, _bufferLimits.Maximum, _bufferLimits.Preferred);
            string? pendingFault = null;
            // 驱动可在启动过程中同步触发回调。这里同时记录第一个故障并通知运行态，供 Start 返回前再次核对。
            void Changed(AsioSessionChange change)
            {
                if (Interlocked.CompareExchange(ref pendingFault, change.Description, null) == null)
                    StreamFailed(driver, change.Description, change);
            }
            _callbacks = new AsioCallbacks
            {
                pbufferSwitch = (bank, direct) => ProcessBuffers(driver, bank),
                pbufferSwitchTimeInfo = (time, bank, direct) => { ProcessBuffers(driver, bank); return IntPtr.Zero; },
                psampleRateDidChange = newRate =>
                {
                    if (newRate != rate) Changed(new(name, AsioDriverChangeKind.RateChanged, newRate));
                },
                pasioMessage = (selector, value, message, opt) => AsioCallbackSignals.Message((int)selector, value,
                    () => Changed(new(name, AsioDriverChangeKind.Reset)), () => RefreshDriverLatency(driver))
            };
            // CreateBuffers 会把两组原生指针写入固定地址的托管结构数组，固定期间 GC 可以安全移动其他对象。
            _pinnedBuffers = GCHandle.Alloc(_buffers, GCHandleType.Pinned);
            _buffersRequested = true;
            driver.CreateBuffers(_pinnedBuffers.AddrOfPinnedObject(), _buffers.Length, _frames, ref _callbacks);
            foreach (var buffer in _buffers)
                if (buffer.First == IntPtr.Zero || buffer.Second == IntPtr.Zero)
                    throw new InvalidOperationException($"{name} did not supply both buffers for channel {buffer.Channel + 1}.");
            // 只有驱动确认支持 OutputReady 才在回调结束通知它。临时空间按最宽的 float64 样本准备，
            // 每次仅复制对应通道有效字节。启动前两面输出缓冲都先置静音，避免播放初始化内容。
            _outputReady = playback && driver.OutputReady() == AsioError.ASE_OK;
            _scratch = new byte[checked(_frames * sizeof(double))];
            _silence = new byte[_scratch.Length];
            _drive1 = playback ? new double[_frames] : [];
            _drive2 = playback ? new double[_frames] : [];
            _extraDrive = playback && _outputChannels.Length > 2 ? new double[_frames] : [];
            _silenceDrive = playback && _outputChannels.Length > 2 ? new double[_frames] : [];
            SilenceOutputs(0);
            SilenceOutputs(1);
            // 设备给出的延迟单位为帧或单通道样本数。只有两项都是有效非负值，才给上层提供往返延迟。
            string latency = driver.GetLatencies(out int inputLatency, out int outputLatency) == AsioError.ASE_OK
                ? $", latency {inputLatency} in / {outputLatency} out samples" : "";
            _latencySamples = latency.Length > 0 && inputLatency >= 0 && outputLatency >= 0
                ? checked(inputLatency + outputLatency) : -1;
            StatusDescription = $"ASIO | {name} [{string.Join(", ", endpoints)} @ {rate} Hz, {_frames} frames{latency}]";
            Volatile.Write(ref _running, 1);
            if (Volatile.Read(ref pendingFault) is { } startError) throw new InvalidOperationException(startError);
            _startRequested = true;
            driver.Start();
            if (Volatile.Read(ref pendingFault) is { } driverError) throw new InvalidOperationException(driverError);
        }
        catch { Stop(); throw; }
    }

    // 内部索引从 0 起算，错误显示沿用用户看到的从 1 起算。无符号比较同时覆盖负索引和超出通道数的索引。
    internal static int CheckChannel(int index, int count, string direction)
    {
        if ((uint)index >= (uint)count)
            throw new InvalidOperationException($"Selected ASIO {direction} channel {index + 1} is unavailable (driver has {count}).");
        return index;
    }

    private static string ChannelLabel(AsioChannelInfo[] infos, int index) =>
        $"{index + 1} ({infos[index].name})";

    private static string ChannelListLabel(AsioChannelInfo[] infos, int[] channels) =>
        channels.Length <= 2
            ? string.Join(" / ", channels.Select(index => ChannelLabel(infos, index)))
            : $"{channels.Length} ch [{string.Join(", ", channels.Select(index => index + 1))}]";

    // 响应 kAsioLatenciesChanged(6) 回调，向驱动重新读取最新输入/输出延迟（单位：samples）。
    private void RefreshDriverLatency(AsioDriver driver)
    {
        if (_driver != driver) return;
        try
        {
            var result = driver.GetLatencies(out int inputLatency, out int outputLatency);
            _latencySamples = result == AsioError.ASE_OK && inputLatency >= 0 && outputLatency >= 0 &&
                (long)inputLatency + outputLatency <= int.MaxValue ? inputLatency + outputLatency : -1;
        }
        catch (Exception) { _latencySamples = -1; }
    }

    // 原生 ASIO 实时中断回调入口（由声卡驱动的高优先级线程按固定周期 N / Fs 调用）。
    // 初学者必须牢记的“实时回调铁律”：
    //   1) 严格时间预算：例如 Fs = 48 kHz、N = 256 时，本次回调必须在 5.33 ms 内返回，否则立刻丢样爆音（Dropout）；
    //   2) 绝不加业务大锁、绝不在回调内同步调用 driver.Stop()/CloseDriver()（否则与驱动内部锁死锁）；
    //   3) 若驱动支持 OutputReady，必须在 finally 中通知它“输出缓冲已写完”，尽量压低输出端排队延迟。
    private void ProcessBuffers(AsioDriver driver, int bank)
    {
        // ASIO 双缓冲轮换只有两面。回调给出的 bank 决定本次读写哪组指针，超出这个范围就终止本次流。
        if (bank is not (0 or 1))
        {
            StreamFailed(driver, $"invalid ASIO double-buffer index {bank}");
            return;
        }
        try
        {
            var block = ExchangeBank(bank, IsRunning, _path!.AsioOutputDither);
            if (block != null && IsRunning)
                AudioBlockCaptured?.Invoke(block);
        }
        catch (Exception ex)
        {
            // 回调失败后把当前面输出置静音，再把错误传出，驱动仍可在支持时收到当前面的完成通知。
            SilenceOutputs(bank);
            StreamFailed(driver, ex.Message);
        }
        finally
        {
            if (_outputReady) driver.OutputReady();
        }
    }

    // 单次双缓冲面（bank = 0 或 1）的完整读写交换：
    //   - 播放侧：无锁读取最新 _generatorConfig 快照 -> 生成/均衡输出样本 -> 经 ApxLoopbackOutputMixer 编码进 _scratch
    //             -> Marshal.Copy 写入当前 bank 的原生输出缓冲指针；
    //   - 采集侧：从当前 bank 的原生输入缓冲指针拷贝字节 -> 按该物理通道格式解码为线性 FS double[]；
    //   - 向上封装 StereoAudioBlock（附带完整多通道数组、输入位深表、往返延迟与一次性激励起始标记）。
    internal StereoAudioBlock? ExchangeBank(int bank, bool running, bool outputDither)
    {
        // 这一块输出由一个发生器配置快照生成。均衡在编码前作用于数值，随后按每个逻辑输出通道的有效位和字节序写出。
        bool drive = playback && running;
        GeneratorConfig? config = null;
        if (drive)
        {
            config = Volatile.Read(ref _generatorConfig);
            var eq = PathEqualizers is { } session ? session.Output : _path?.OutputEq;
            Generator.FillAsioOutput(config, ActualSampleRate, _drive1, _drive2, _outputEq, eq);
        }

        // 原生缓冲按声道分开，输入在前、输出在后，各自与 _inputChannels / _outputChannels 同序。
        double[][]? captured = capture && running && _inputChannels.Length > 0 ? new double[_inputChannels.Length][] : null;
        int inputSlot = 0, outputSlot = 0;
        foreach (var buffer in _buffers)
        {
            var pointer = buffer.Pointer(bank);
            if (buffer.IsInput == 1)
            {
                if (captured != null && inputSlot < _inputFormats.Length)
                    captured[inputSlot] = ReadChannel(pointer, _inputFormats[inputSlot]);
                inputSlot++;
            }
            else
            {
                var format = _outputFormats[outputSlot];
                if (drive)
                {
                    var samples = SelectOutputSamples(outputSlot, config!);
                    ApxLoopbackOutputMixer.EncodeOutput(format, samples, _scratch,
                        outputDither, Generator.RenderedDirectPcm);
                }
                Marshal.Copy(drive ? _scratch : _silence, 0, pointer, _frames * format.Bytes);
                outputSlot++;
            }
        }
        if (captured == null || captured.Length == 0 || !running) return null;
        // Om 65693–65717 在驱动取数之后分配测量通道。重复源必须分开复制，
        // 后续输入增益等原地操作才不会相互影响。缺失源以 NaN 标记，不能回退到第一路。
        captured = AsioMeasurementMap.CopyChannels(captured, _measurementSources);
        double[] left = captured[0];
        double[] right = captured.Length > 1 ? captured[1] : (double[])left.Clone();
        // 仅一路输入时复制数值供双通道兼容接口使用，同时标记 HasIndependentDualChannels = false。
        return new StereoAudioBlock(left, right, ActualSampleRate, DateTime.UtcNow,
            HasIndependentDualChannels: captured.Length > 1 && (_measurementSources != null || _inputChannels[0] != _inputChannels[1]),
            StartsAsioOneShot: drive && capture && Generator.StartedOneShotBlock,
            AsioRoundTripLatency: RoundTripLatency)
        {
            Channels = captured,
            InputBitDepths = _inputBitDepths
        };
    }

    // 逻辑映射不改变原生缓冲布局。位宽只跟随其源，失效的源用 0 表示未知。
    private void ConfigureMeasurementSources(int[]? sources)
    {
        _measurementSources = AsioMeasurementMap.Freeze(sources);
        _inputBitDepths = AsioMeasurementMap.Depths(_inputFormats.Select(f => f.BitDepth).ToArray(), _measurementSources);
        var depths = _inputBitDepths.Distinct().ToArray();
        InputBitDepth = depths.Length == 1 && depths[0] > 0 ? depths[0] : null;
    }

    // 为第 slot 个逻辑输出通道选择待编码的浮点激励序列：
    //   - 槽 0/1 分别取 _drive1 / _drive2；
    //   - 槽 >= 2：若正在播放一次性激励则输出静音；若为游走位图案则独立生成该通道位序列；其余波形镜像通道 1。
    private ReadOnlySpan<double> SelectOutputSamples(int slot, GeneratorConfig config)
    {
        if (slot == 0) return _drive1;
        if (slot == 1) return _drive2;
        if (Generator.IsOneShotOwned) return _silenceDrive;
        if (config.Waveform is GeneratorWaveform.WalkingOnes or GeneratorWaveform.WalkingZeros &&
            Generator.AsioPatterns is { } patterns)
        {
            patterns.FillWalkingChannel(_extraDrive, slot, config);
            return _extraDrive;
        }
        return _drive1;
    }

    // 仅供离线合成测试/单元测试注入虚拟双缓冲内存使用，跳过真实 COM 驱动初始化直接检验 ExchangeBank 编解码链路。
    internal void ConfigureSyntheticSession(int sampleRate, int frames, int[] inputChannels, AsioPcmFormat[] inputFormats,
        int[] outputChannels, AsioPcmFormat[] outputFormats, AsioNativeBuffer[] buffers, GeneratorConfig generator,
        int[]? measurementSources = null)
    {
        ActualSampleRate = sampleRate;
        _frames = frames;
        _inputChannels = inputChannels;
        _inputFormats = inputFormats;
        ConfigureMeasurementSources(measurementSources);
        _outputChannels = outputChannels;
        _outputFormats = outputFormats;
        _buffers = buffers;
        _scratch = new byte[checked(frames * sizeof(double))];
        _silence = new byte[_scratch.Length];
        _drive1 = outputChannels.Length > 0 ? new double[frames] : [];
        _drive2 = outputChannels.Length > 0 ? new double[frames] : [];
        _extraDrive = outputChannels.Length > 2 ? new double[frames] : [];
        _silenceDrive = outputChannels.Length > 2 ? new double[frames] : [];
        Generator.Reset();
        if (outputFormats.Length > 0)
            Generator.AsioPatterns!.SetOutputDepths(outputFormats.Select(ApxLoopbackOutputMixer.OutputDepth).ToArray());
        UpdateGenerator(generator);
    }

    // 这里支持的有符号 PCM 和 IEEE 浮点中，全零字节都表示静音。仅写输出，避免篡改驱动送来的输入。
    private void SilenceOutputs(int bank)
    {
        int outputSlot = 0;
        foreach (var buffer in _buffers)
        {
            if (buffer.IsInput == 1) continue;
            var format = _outputFormats[outputSlot++];
            Marshal.Copy(_silence, 0, buffer.Pointer(bank), _frames * format.Bytes);
        }
    }

    // 复制的字节数等于帧数乘单样本容器宽度。解码后为每个时间点得到一个 double，返回的新数组可由接收方保存。
    private double[] ReadChannel(IntPtr pointer, AsioPcmFormat format)
    {
        Marshal.Copy(pointer, _scratch, 0, _frames * format.Bytes);
        var samples = new double[_frames];
        format.Decode(_scratch, samples);
        return samples;
    }

    // 在实时回调或驱动异步消息中发现致命故障/重置/变率时的安全停流调度器：
    //   1) 用原子 Interlocked.Exchange 抢占停流权，确保多次连锁回调只触发一次关闭；
    //   2) 通过 _ownerContext.Post（或线程池）将真正的 CloseDriver() 推迟到“原生回调返回之后”的创建线程执行，
    //      彻底避免在 ASIO 驱动回调栈内同步调用 Stop/DisposeBuffers 导致的死锁与 STA 违例。
    private void StreamFailed(AsioDriver driver, string reason, AsioSessionChange? change = null)
    {
        // 异步回调可能来自已关闭的驱动。先核对所有者，再用一次原子写只接收当前会话的首个停流原因。
        if (_driver != driver || Interlocked.Exchange(ref _running, 0) == 0) return;
        string status = $"ASIO endpoint stopped: {reason}";
        // End the desktop session on its owning thread, outside the native callback.
        void ReleaseAndNotify(object? _)
        {
            lock (_lifecycle)
            {
                if (_driver != driver) return;
                try { CloseDriver(); }
                catch (Exception e) { status += $". Driver shutdown: {e.Message}"; }
                AsioSessionChange = change;
                StatusDescription = status;
            }
            EngineStateChanged?.Invoke(status);
        }
        if (_ownerContext is { } context) context.Post(ReleaseAndNotify, null);
        else ThreadPool.QueueUserWorkItem(ReleaseAndNotify);
    }

    public void Stop()
    {
        lock (_lifecycle)
        {
            Interlocked.Exchange(ref _running, 0);
            CloseDriver();
            AsioSessionChange = null;
            InputBitDepth = null;
            StatusDescription = "ASIO (Stopped)";
        }
        EngineStateChanged?.Invoke(StatusDescription);
    }

    private void CloseDriver()
    {
        AsioDriver? driver;
        lock (OpenDrivers)
        {
            driver = _driver;
            _driver = null;
        }
        if (driver != null)
        {
            // 释放从启动顺序反向进行。先停回调，再让驱动释放缓冲，最后释放 COM、固定数组与委托引用。
            if (_startRequested)
            {
                try { driver.Stop(); } catch { }
                _startRequested = false;
            }
            try
            {
                if (_buffersRequested) driver.DisposeBuffers();
            }
            finally
            {
                try { driver.ReleaseComAsioDriver(); }
                finally
                {
                    _buffersRequested = false;
                    _outputReady = false;
                    if (_pinnedBuffers.IsAllocated) _pinnedBuffers.Free();
                    _callbacks = default;
                    _buffers = [];
                    _inputChannels = [];
                    _measurementSources = null;
                    _outputChannels = [];
                    _inputFormats = [];
                    _outputFormats = [];
                    _inputBitDepths = [];
                    if (_openedName != null)
                        lock (OpenDrivers) OpenDrivers.Remove(_openedName);
                    _openedName = null;
                }
            }
        }
    }

    // 发布配置副本，减小控制线程改写多个字段时回调读出混合设置的机会。真实输入来自设备，虚拟 DUT 参数对此无效。
    public void UpdateGenerator(GeneratorConfig config) => Volatile.Write(ref _generatorConfig, config.Clone());
    public void UpdateVirtualDut(VirtualDutConfig dutConfig) { }
    // 一次性激励排入发生器，前后静音和第二路时差按输出样本计数，在后续驱动回调里推进。
    public void EnqueueOneShotExcitation(double[] monoSamples, int preSilenceSamples = 0, int postSilenceSamples = 0,
        bool enableCh1 = true, bool enableCh2 = true, int secondChannelDelaySamples = 0, double[]? secondChannelSamples = null)
        => Generator.EnqueueOneShot(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2, secondChannelDelaySamples, secondChannelSamples);
    public void ClearOneShotExcitation() => Generator.ClearOneShot();
    public void Dispose() => Stop();
}

// ASIOBufferInfo is packed on 4-byte boundaries on Windows. ASIOBool is a signed 32-bit value.
[StructLayout(LayoutKind.Sequential, Pack = 4)]
internal struct AsioNativeBuffer
{
    public int IsInput, Channel;
    public IntPtr First, Second;
    // 每个条目描述一个物理通道的两面缓冲。结构按 Windows 原生接口布局传递，标志和通道号是 32 位整数。
    public readonly IntPtr Pointer(int bank) => bank == 0 ? First : Second;

    internal static AsioNativeBuffer[] Build(bool capture, int input1, int input2, bool playback, int output1, int output2) =>
        Build(capture ? (input1 == input2 ? [input1] : [input1, input2]) : [],
              playback ? (output1 == output2 ? [output1] : [output1, output2]) : []);

    internal static AsioNativeBuffer[] Build(ReadOnlySpan<int> inputs, ReadOnlySpan<int> outputs)
    {
        // 每个物理方向和通道组合只向驱动请求一次，按输入在前、输出在后的逻辑映射顺序排列（对齐 APx500 API.Start）。
        var buffers = new List<AsioNativeBuffer>(inputs.Length + outputs.Length);
        foreach (int ch in inputs)
            if (!buffers.Exists(b => b.IsInput == 1 && b.Channel == ch))
                buffers.Add(new() { IsInput = 1, Channel = ch });
        foreach (int ch in outputs)
            if (!buffers.Exists(b => b.IsInput == 0 && b.Channel == ch))
                buffers.Add(new() { IsInput = 0, Channel = ch });
        if (buffers.Count == 0) throw new InvalidOperationException("No ASIO input or output selected.");
        return buffers.ToArray();
    }
}

/// <summary>Native planar ASIO PCM. Sub-width integer samples in a four-byte container are right aligned.</summary>
// ASIO 样本缓冲采用“非交错平面布局（Planar）”：每个物理声道独享一块连续内存，存放连续 N 个本声道样本，
// 不像 WAV 文件那样左右声道交错排列（L0, R0, L1, R1...）。
// - Bytes     ：单个样本在内存中的容器字节宽（步长，2/3/4/8 字节）；
// - BitDepth  ：有效量化位宽 B（16/18/20/24/32/64 bit），决定有符号二补码的归一化比例因子 2^(B-1)；
// - Floating  ：true 表示 IEEE 754 单/双精度浮点，false 表示有符号二补码整型；
// - BigEndian ：true 表示大端（MSB 在前），false 表示小端（LSB 在前）。
// 归一化结果是数字满量程的比例（线性 FS，范围 [-1.0, +1.0)）。
// 若要把 0.5 FS 换算成物理伏特（V），还须乘以该声卡当前量程对应的满幅峰值电压（V_peak_FS）。
internal readonly record struct AsioPcmFormat(int Bytes, int BitDepth, bool Floating, bool BigEndian)
{
    public static AsioPcmFormat From(AsioSampleType type)
    {
        // 驱动枚举分别编码 MSB 在前和 LSB 在前的格式。四字节容器可只有 16、18、20 或 24 个有效位，
        // 此实现按低位对齐解读这些 ASIO 整数字，紧凑 24 位则每个样本只占三个字节。
        bool big = type < AsioSampleType.Int16LSB;
        return type switch
        {
            AsioSampleType.Int16MSB or AsioSampleType.Int16LSB => new(2, 16, false, big),
            AsioSampleType.Int24MSB or AsioSampleType.Int24LSB => new(3, 24, false, big),
            AsioSampleType.Int32MSB or AsioSampleType.Int32LSB => new(4, 32, false, big),
            AsioSampleType.Int32MSB16 or AsioSampleType.Int32LSB16 => new(4, 16, false, big),
            AsioSampleType.Int32MSB18 or AsioSampleType.Int32LSB18 => new(4, 18, false, big),
            AsioSampleType.Int32MSB20 or AsioSampleType.Int32LSB20 => new(4, 20, false, big),
            AsioSampleType.Int32MSB24 or AsioSampleType.Int32LSB24 => new(4, 24, false, big),
            AsioSampleType.Float32MSB or AsioSampleType.Float32LSB => new(4, 32, true, big),
            AsioSampleType.Float64MSB or AsioSampleType.Float64LSB => new(8, 64, true, big),
            _ => throw new NotSupportedException($"ASIO sample format {type} cannot carry PCM measurements.")
        };
    }

    public void Decode(ReadOnlySpan<byte> source, Span<double> samples)
    {
        // 令有效位数为 N，二补码整数的范围是 −2^(N−1) 到 2^(N−1)−1。除以 2^(N−1) 后，
        // 可表示的负端为 −1，正端差一个量化步长达到 +1。IEEE 浮点已经按数值存储，直接按字节序还原。
        int shift = 32 - BitDepth;
        double scale = Floating ? 1 : Math.ScaleB(1, BitDepth - 1);
        for (int i = 0; i < samples.Length; i++)
        {
            // 跳过前 i 个完整容器即可取出本声道第 i 个样本。所用跨度不包含其他声道的数据。
            var word = source.Slice(i * Bytes, Bytes);
            if (Floating && Bytes == 8)
                samples[i] = BigEndian ? BinaryPrimitives.ReadDoubleBigEndian(word) : BinaryPrimitives.ReadDoubleLittleEndian(word);
            else if (Floating)
                samples[i] = BigEndian ? BinaryPrimitives.ReadSingleBigEndian(word) : BinaryPrimitives.ReadSingleLittleEndian(word);
            else if (!BigEndian && Bytes == 4)
            {
                // APx Unpack reads a signed Int32 for LSB16/18/20; the driver supplies the sign extension.
                // LSB24 additionally sets the high byte when bit 23 is set, and otherwise retains it.
                int value = BinaryPrimitives.ReadInt32LittleEndian(word);
                if (BitDepth == 24 && (value & 0x00800000) != 0)
                    value |= unchecked((int)0xff000000);
                samples[i] = value / scale;
            }
            else
            {
                int value = 0;
                // 按高字节到低字节拼成一个整数。左移把第 N 位移到 int 符号位，算术右移将该位复制回高位。
                // 例如 24 位小端字节 00 00 C0 拼成 0xC00000，符号扩展得到 −4194304，再除以 8388608 得到 −0.5。
                for (int j = 0; j < Bytes; j++) value = (value << 8) | word[BigEndian ? j : Bytes - 1 - j];
                samples[i] = ((value << shift) >> shift) / scale;
            }
        }
    }

    public void Encode(ReadOnlySpan<double> samples, Span<byte> destination)
    {
        double scale = Floating ? 1 : Math.ScaleB(1, BitDepth - 1);
        for (int i = 0; i < samples.Length; i++)
        {
            var word = destination.Slice(i * Bytes, Bytes);
            // 输出进入硬件前把非有限值改成静音并限制到数字满量程。浮点分支直接将幅度按对应字宽和字节序写出。
            double sample = double.IsFinite(samples[i]) ? Math.Clamp(samples[i], -1, 1) : 0;
            if (Floating && Bytes == 8)
            {
                if (BigEndian) BinaryPrimitives.WriteDoubleBigEndian(word, sample);
                else BinaryPrimitives.WriteDoubleLittleEndian(word, sample);
            }
            else if (Floating)
            {
                if (BigEndian) BinaryPrimitives.WriteSingleBigEndian(word, (float)sample);
                else BinaryPrimitives.WriteSingleLittleEndian(word, (float)sample);
            }
            else
            {
                // 整数分支乘满量程系数、舍入到最近码（平局取偶），再给正端设置最高可表示码。
                // 16 位时 +1 对应 32767，−1 对应 −32768。算术右移逐次取出二补码低字节，按大小端放进容器。
                int value = (int)Math.Min(scale - 1, Math.Round(sample * scale));
                for (int j = 0; j < Bytes; j++)
                {
                    word[BigEndian ? Bytes - 1 - j : j] = (byte)value;
                    value >>= 8;
                }
            }
        }
    }
}

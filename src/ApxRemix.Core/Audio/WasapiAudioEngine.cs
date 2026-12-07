// ============================================================================
// 《模块导读》WasapiAudioEngine.cs — Windows WASAPI 真实声卡全双工 I/O 引擎
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类实现 IAudioEngine，是 Windows 平台连接真实声卡（麦克风、线路输入、扬声器/DAC
//    以及系统播放混音回环 Loopback）的核心驱动封装。上游由 AudioEngineManager（全双工）
//    或 IndependentAudioRoute（单向采集/单向播放）管理；下游按模式分别调用：
//      - 共享模式：NAudio 的 WasapiCapture / WasapiLoopbackCapture / WasapiOut；
//      - APx 原版独占 PCM 模式：OriginalWasapiStream + WasapiCaptureQueue + ApxLoopbackOutputMixer。
// 2. 直观类比与数据契约：
//    可以把它想象成一台“带格式翻译官的声卡接口盒”：
//      - 【共享模式 vs 独占模式】共享模式经过 Windows 系统混音器（固定为系统 MixFormat，多为
//        32-bit float），支持录制本机播放混音（Loopback），但可能被系统重采样或限幅；
//        独占模式直接与声卡硬件协商精确采样率与整数 PCM 位深，绕开系统混音器，适合高精度测量。
//      - 【端点音量 vs 数字满幅】音频流内的样本始终采用数字满幅标度（FS，正弦峰值 1.0 = 0 dBFS）；
//        Windows 端点音量（dB）作用于声卡驱动/硬件级衰减器，二者概念独立。
//      - 【容器宽度 vs 有效位深】例如 24/32 bit 表示 24 位有效音频左对齐在 32 位整型高位，
//        解码时全部左对齐至 int32 后统一除以 2^31（2147483648.0）得到 double 满幅值。
// 3. 推荐阅读顺序：
//    先看独占格式探测（OriginalFormatCandidates / OriginalWaveFormat / SelectExclusiveFormat）
//    → 再看 OpenStreams（输入/输出流装配、端点音量设置、双工启动与 WasapiCaptureQueue 解耦）
//    → 再看 EndpointSamples（多格式 PCM/Float 解码与二补码编码细节）
//    → 最后看 GeneratorWaveProvider（播放侧实时生成激励、输出 EQ 与原版抖动混音）。
// ============================================================================
// Windows 端点给的是带格式的音频缓冲。此处连接录放设备、解码样本并报告实际采样率；频率计算要用设备实际送来的每秒点数。
using System.Buffers.Binary;
using System.Runtime.InteropServices;
using ApxRemix.Core.Dsp;
using ApxRemix.Core.Models;
using NAudio.CoreAudioApi;
using NAudio.Dmo;
using NAudio.Wave;

namespace ApxRemix.Core.Audio;

// 记录 WASAPI 独占会话异常断开的方向（Capture = true 表示输入端，false 表示输出端）与设备 ID。
public sealed record WasapiSessionDisconnect(bool Capture, string DeviceId);

/// <summary>Windows WASAPI 真实声卡全双工 I/O 引擎（支持真实声道数上报与一次性 Chirp 播放）。</summary>
public sealed class WasapiAudioEngine(bool capture = true, bool playback = true) : IAudioEngine
{
    // WASAPI 端点缓冲按帧交错（Frame Interleaved）。设备 ID 以 "loopback:" 开头表示共享模式播放回环输入，
    // 其后缀为被监听渲染设备的真实 ID；录音端与播放回环共用同一套 EndpointSamples 解码器。
    private const string LoopbackPrefix = "loopback:";
    private EndpointSamples? _captureSamples;
    // 原子运行状态标志（1 = 运行中，0 = 已停止），供采集/播放回调与 Stop() 无锁快速判断。
    private int _running;

    // 【播放侧状态与线程安全】
    // - _generator：维护连续波形相位与一次性 Chirp 队列，由 _configLock 保护；每次 Start 重建/复位。
    // - WindowsMixer：复刻原版 Windows Audio DLL 独立持有的跨会话抖动（Dither）累加器（与 ASIO DLL 独立）。
    // - _pendingOneShotLatencyFrames：双工独占模式下，当渲染回调触发一次性 Chirp 时写入名义往返延迟，
    //   紧随其后的下一次采集包将其消费并附在 StereoAudioBlock.WasapiOneShotLatencyFrames 上。
    private SignalGeneratorDsp _generator = new();
    // The Windows Audio DLL owns a separate pair of dither accumulators from the ASIO DLL.
    private static readonly ApxLoopbackOutputMixer WindowsMixer = new();
    private readonly object _configLock = new();
    private GeneratorConfig _generatorConfig = new();
    private double? _pendingOneShotLatencyFrames;

    // 底层音频客户端句柄：共享/常规独占使用 _wasapiOut / _wasapiCapture，
    // APx 原版独占 PCM 模式使用 _originalCapture / _originalPlayback 与异步解耦队列 _captureQueue。
    private WasapiOut? _wasapiOut;
    private WasapiCapture? _wasapiCapture;
    private OriginalWasapiStream? _originalCapture;
    private WasapiCaptureQueue? _captureQueue;
    private OriginalWasapiStream? _originalPlayback;
    private MMDevice? _outputDevice;
    private MMDevice? _inputDevice;
    private string? _openedInputId, _openedOutputId;
    private WasapiSessionDisconnect? _sessionDisconnect;

    public AudioBackendMode BackendMode => AudioBackendMode.Wasapi;
    public bool IsRunning => Volatile.Read(ref _running) != 0;
    // 实际打开的输入采样率 Fs 与输出采样率（单位 Hz）；录放分属不同硬件端点时可能不相等。
    public int ActualSampleRate { get; private set; } = 48000;
    public int OutputSampleRate { get; private set; } = 48000;
    internal string? OpenOutputDeviceId => _openedOutputId;
    internal string? OpenInputDeviceId => _openedInputId;
    internal WasapiSessionDisconnect? SessionDisconnect => Volatile.Read(ref _sessionDisconnect);
    public int? InputBitDepth { get; private set; }
    public int InputChannelCount => _inputChannels.Length;
    public int[]? InputBitDepths { get; private set; }
    public bool HasActiveOneShotExcitation => _generator.HasActiveOneShot;
    // 仅当输入与输出同时走独占原版流且均拿到名义缓冲帧数时，才具备可预测的双工扫频往返时间窗。
    internal bool HasNominalSweepTiming => _originalCapture is { ReportedBufferFrames: > 0 } &&
        _originalPlayback is { ReportedBufferFrames: > 0 };
    public string StatusDescription { get; private set; } = "WASAPI (Idle)";

    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;

    public static IReadOnlyList<AudioDeviceInfo> EnumerateOutputDevices() => EnumerateEndpoints(input: false);
    public static IReadOnlyList<AudioDeviceInfo> EnumerateInputDevices() => EnumerateEndpoints(input: true);

    // 枚举指定端点在独占模式下支持的所有 APx 候选整数 PCM 格式（采样率 × 有效位深/容器宽度 × 声道数）。
    public static IReadOnlyList<WasapiEndpointFormat> EnumerateExclusiveFormats(string? deviceId, bool capture)
    {
        if (deviceId == SignalPathConfig.WasapiNoDeviceId) return [];
        var flow = capture ? DataFlow.Capture : DataFlow.Render;
        using var enumerator = new MMDeviceEnumerator();
        using var endpoint = OpenEndpoint(enumerator, deviceId, flow);
        using var client = endpoint.AudioClient;
        return SupportedOriginalFormats(client).ToArray();
    }

    private static MMDevice OpenEndpoint(MMDeviceEnumerator enumerator, string? id, DataFlow flow)
    {
        if (id?.StartsWith(LoopbackPrefix, StringComparison.Ordinal) == true)
            throw new InvalidOperationException("Windows playback loopback requires a shared capture stream.");
        var device = string.IsNullOrWhiteSpace(id)
            ? enumerator.GetDefaultAudioEndpoint(flow, Role.Multimedia) : enumerator.GetDevice(id);
        try
        {
            if (device.DataFlow == flow && (device.State & DeviceState.Active) != 0) return device;
            throw new InvalidOperationException($"The selected Windows audio endpoint is not active for {flow}.");
        }
        catch { device.Dispose(); throw; }
    }

    // 【原版 APx 独占整数 PCM 候选探测优先级】
    // 依次按“高采样率 → 高有效位深/容器宽 → 多声道”的顺序用 WAVEFORMATEXTENSIBLE 询问驱动是否支持。
    // 例如 (24, 32) 代表 24 位有效精度装在 32 位容器高 24 位（Windows 多数 24-bit 声卡最偏好的对齐方式）。
    private static readonly int[] OriginalRates = [192000, 176400, 96000, 88200, 48000, 44100, 32000, 24000, 22500, 16000, 12000, 11025, 8000];
    private static readonly (int Depth, int Width)[] OriginalPrecisions = [(32, 32), (24, 32), (24, 24), (16, 32), (16, 16)];
    private static readonly int[] OriginalChannels = [32, 16, 8, 4, 2, 1];

    internal static IEnumerable<WasapiEndpointFormat> OriginalFormatCandidates()
    {
        foreach (int rate in OriginalRates)
        foreach (var (depth, width) in OriginalPrecisions)
        foreach (int channels in OriginalChannels)
            yield return new(rate, channels, depth, width);
    }

    // 构造 Windows WAVEFORMATEXTENSIBLE 结构体：
    // 二进制布局中，字节偏移 18 为 wValidBitsPerSample（有效位深），偏移 20 为 dwChannelMask（扬声器位置掩码），
    // 偏移 24~39 为 SubFormat GUID（此处写入 MEDIASUBTYPE_PCM，表明为二补码整数 PCM）。
    internal static WaveFormat OriginalWaveFormat(WasapiEndpointFormat format)
    {
        int mask = OriginalChannelMask(format.Channels);
        var pointer = WaveFormat.MarshalToPtr(new WaveFormatExtensible(format.SampleRate, format.WordWidth, format.Channels));
        try
        {
            Marshal.WriteInt16(pointer, 18, (short)format.BitDepth);
            Marshal.WriteInt32(pointer, 20, mask);
            Marshal.Copy(AudioMediaSubtypes.MEDIASUBTYPE_PCM.ToByteArray(), 0, pointer + 24, 16);
            return WaveFormat.MarshalFromPtr(pointer);
        }
        finally { Marshal.FreeHGlobal(pointer); }
    }

    // 标准扬声器位掩码：1ch = 4 (FC 中置)，2ch = 3 (FL|FR)，4ch = 51 (四声道)，8ch = 255 (7.1 环绕)，其余置 0。
    public static int OriginalChannelMask(int channels) => channels switch { 1 => 4, 2 => 3, 4 => 51, 8 => 255, _ => 0 };

    private static IEnumerable<WasapiEndpointFormat> SupportedOriginalFormats(AudioClient client) =>
        OriginalFormatCandidates().Where(f => client.IsFormatSupported(AudioClientShareMode.Exclusive, OriginalWaveFormat(f)));

    internal static WasapiEndpointFormat SelectOriginalFormat(IEnumerable<WasapiEndpointFormat> supported, WasapiEndpointFormat? selected)
    {
        if (selected is null)
            return supported.FirstOrDefault() ?? throw new InvalidOperationException("This endpoint supports no APx Windows Audio exclusive PCM formats.");
        if (supported.Contains(selected)) return selected;
        throw new InvalidOperationException($"The endpoint does not support the selected Windows Audio format ({selected}). Select an available format.");
    }

    private static IReadOnlyList<AudioDeviceInfo> EnumerateEndpoints(bool input)
    {
        var list = new List<AudioDeviceInfo>();
        try
        {
            using var enumerator = new MMDeviceEnumerator();
            // 保留 Windows 枚举顺序和端点 ID。共享录音另可选择播放混音回环。
            if (input) AddEndpoints(DataFlow.Capture, loopback: false);
            AddEndpoints(DataFlow.Render, loopback: input);

            void AddEndpoints(DataFlow flow, bool loopback)
            {
                string? defaultId = null;
                if (!loopback)
                {
                    try
                    {
                        using var preferred = enumerator.GetDefaultAudioEndpoint(flow, Role.Multimedia);
                        defaultId = preferred.ID;
                    }
                    catch (COMException) { /* A flow can have devices without a default. */ }
                }
                foreach (var endpoint in enumerator.EnumerateAudioEndPoints(flow, DeviceState.Active))
                {
                    using var device = endpoint;
                    try
                    {
                        string id = device.ID;
                        string name = device.FriendlyName;
                        int channels, mask = 0;
                        try
                        {
                            using var client = device.AudioClient;
                            // 共享端点的混音格式给出可映射的声道数。端点快速插拔时访问可能失败，因此列表仍可展示可读取的设备。
                            var mix = client.MixFormat;
                            channels = mix.Channels;
                            if (mix is WaveFormatExtensible)
                            {
                                var pointer = WaveFormat.MarshalToPtr(mix);
                                try { mask = Marshal.ReadInt32(pointer, 20); }
                                finally { Marshal.FreeHGlobal(pointer); }
                            }
                        }
                        catch (COMException) { channels = 0; }
                        var info = new AudioDeviceInfo(loopback ? LoopbackPrefix + id : id,
                            loopback ? $"Windows playback loopback · {name}" : name, AudioBackendMode.Wasapi, channels)
                            { ChannelMask = mask, IsDefaultEndpoint = string.Equals(id, defaultId, StringComparison.OrdinalIgnoreCase) };
                        list.Add(info);
                    }
                    catch (COMException) { /* The device can disappear during enumeration. */ }
                }
            }
        }
        catch (COMException) { /* Windows Audio may be unavailable. */ }
        return list;
    }

    private int[] _inputChannels = [];
    private int _outLeft, _outRight;
    private SignalPathEqualizer _outputEq = new();
    private SignalPathConfig? _outputPath;
    internal AudioPathEqualizers? PathEqualizers { get; init; }
    public void Start(SignalPathConfig pathConfig, GeneratorConfig initialGenerator)
    {
        Stop();
        // 重开流时生成器相位和输出均衡的历史清空，新的配置副本供播放线程逐块读取。
        _outputEq=new();
        ResetGenerator(pathConfig, initialGenerator);

        try { OpenStreams(pathConfig); }
        catch { Stop(); throw; }
    }

    internal void ResetGenerator(SignalPathConfig path, GeneratorConfig config)
    {
        lock (_configLock)
        {
            _outputPath = path;
            _generatorConfig = config.Clone();
            _pendingOneShotLatencyFrames = null;
            _generator = path.WasapiUseOriginalPlayback
                ? new SignalGeneratorDsp { AsioSine = new(), AsioPatterns = new() }
                : new SignalGeneratorDsp();
            _generator.Reset();
        }
    }

    private void OpenStreams(SignalPathConfig pathConfig)
    {
        bool openInput = capture && pathConfig.WasapiInputDeviceId != SignalPathConfig.WasapiNoDeviceId;
        bool openOutput = playback && pathConfig.WasapiOutputDeviceId != SignalPathConfig.WasapiNoDeviceId;
        if (!openInput && !openOutput)
        {
            StatusDescription = "WASAPI (no endpoint selected)";
            return;
        }
        using var enumerator = new MMDeviceEnumerator();
        GeneratorWaveProvider? provider = null;
        if (openInput)
        {
            var inputId = pathConfig.WasapiInputDeviceId;
            // 回环标识的后半段仍然是 Windows 渲染设备 ID，配上回环捕获类才能接收该端点的混音数据。
            bool loopback = inputId?.StartsWith(LoopbackPrefix,StringComparison.Ordinal) == true;
            if (loopback && pathConfig.WasapiExclusiveCapture)
                throw new InvalidOperationException("Windows playback loopback requires a shared capture stream.");
            _inputDevice = loopback ? OpenEndpoint(enumerator, inputId![LoopbackPrefix.Length..], DataFlow.Render)
                : OpenEndpoint(enumerator, inputId, DataFlow.Capture);
            _openedInputId = loopback ? LoopbackPrefix + _inputDevice.ID : _inputDevice.ID;
            // WasapiCapture.WaveFormat's getter strips the extensible header (valid bits and mask).
            // 读取 IAudioClient 的原始混音格式，保留有效位数与扬声器掩码。容器同为 32 位时，24 位有效与 32 位有效需要不同解码。
            using var client = _inputDevice.AudioClient;
            var format = pathConfig.WasapiExclusiveCapture
                ? OriginalWaveFormat(SelectOriginalFormat(SupportedOriginalFormats(client), pathConfig.WasapiInputFormat))
                : client.MixFormat;
            _captureSamples = new EndpointSamples(format);
            ActualSampleRate = format.SampleRate;
            InputBitDepth = _captureSamples.ValidBits;
            int channels = format.Channels;
            _inputChannels = pathConfig.ResolveWasapiChannelList(true, channels);
            InputBitDepths = Enumerable.Repeat(_captureSamples.ValidBits, _inputChannels.Length).ToArray();
            if (pathConfig.WasapiExclusiveCapture)
                _originalCapture = new OriginalWasapiStream(_inputDevice, format, capture: true);
            else
            {
                _wasapiCapture = loopback ? new WasapiLoopbackCapture(_inputDevice)
                    : new WasapiCapture(_inputDevice, useEventSync: true, audioBufferMillisecondsLength: 20);
                _wasapiCapture.WaveFormat = format;
                _wasapiCapture.DataAvailable += OnCaptureDataAvailable;
                _wasapiCapture.RecordingStopped += OnEndpointStopped;
            }
        }
        if (openOutput)
        {
            _outputDevice = OpenEndpoint(enumerator, pathConfig.WasapiOutputDeviceId, DataFlow.Render);
            _openedOutputId = _outputDevice.ID;
            bool exclusive = pathConfig.WasapiUseOriginalPlayback || pathConfig.WasapiExclusivePlayback;
            // 播放回环依赖共享混音路径，同一个端点采用独占播放时无法沿这条路径捕获其输出。
            if (exclusive && _wasapiCapture is WasapiLoopbackCapture &&
                string.Equals(_inputDevice?.ID, _outputDevice.ID, StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException("Windows playback loopback requires shared playback on this endpoint. Select a recording input or switch playback to Shared.");
            var mode = exclusive ? AudioClientShareMode.Exclusive : AudioClientShareMode.Shared;
            using var client = _outputDevice.AudioClient;
            WaveFormat format;
            // 共享播放沿用混音格式。独占播放直接探测端点可用格式，按实际选中的格式确定发生器的采样率。
            if (pathConfig.WasapiUseOriginalPlayback)
                format = OriginalWaveFormat(SelectOriginalFormat(SupportedOriginalFormats(client), pathConfig.WasapiOutputFormat));
            else if (exclusive)
                format = SelectExclusiveFormat(client.MixFormat, pathConfig.SampleRate, f => client.IsFormatSupported(mode, f));
            else
                format = client.MixFormat;
            OutputSampleRate = format.SampleRate;
            int channels = format.Channels;
            (_outLeft, _outRight) = pathConfig.ResolveWasapiChannels(false, channels);
            provider = new GeneratorWaveProvider(this, format, _outLeft, _outRight);
            try
            {
                if (pathConfig.WasapiUseOriginalPlayback)
                    _originalPlayback = new OriginalWasapiStream(_outputDevice, format, capture: false);
                else
                {
                    _wasapiOut = new WasapiOut(_outputDevice, mode, useEventSync: true, latency: 30);
                    _wasapiOut.Init(provider);
                    if (exclusive && !ReferenceEquals(_wasapiOut.OutputWaveFormat, format))
                        throw new InvalidOperationException("The WASAPI endpoint changed its supported format while opening exclusive playback. Reopen the signal path.");
                    _wasapiOut.PlaybackStopped += OnEndpointStopped;
                }
            }
            catch (Exception ex) when (exclusive)
            {
                throw new InvalidOperationException($"Cannot open {_outputDevice.FriendlyName} for exclusive playback at {OutputSampleRate} Hz (0x{ex.HResult:X8}). {ex.Message}", ex);
            }
        }
        // 状态分别报告输入和输出采样率与输出模式，端点音量是打开时的记录，用于核对本次设备设置。
        var endpoints = new List<string>();
        if (_inputDevice != null)
        {
            if (_originalCapture is { } inputStream)
                ApplyOriginalEndpointVolume(_inputDevice, inputStream.Format.Channels,
                    pathConfig.WasapiInputChannelVolumesDb, pathConfig.WasapiInputVolumeTrackCh1);
            endpoints.Add(_wasapiCapture is WasapiLoopbackCapture
                ? $"Windows playback loopback {_inputDevice!.FriendlyName} @ {ActualSampleRate} Hz"
                : $"In {_inputDevice!.FriendlyName} @ {ActualSampleRate} Hz ({(pathConfig.WasapiExclusiveCapture ? "Exclusive" : "Shared")}, {_captureSamples!.Description}) {MasterVolumeAtOpen(_inputDevice)}");
        }
        if (_outputDevice != null)
        {
            if (_originalPlayback is { } outputStream)
                ApplyOriginalEndpointVolume(_outputDevice, outputStream.Format.Channels,
                    pathConfig.WasapiOutputChannelVolumesDb, pathConfig.WasapiOutputVolumeTrackCh1);
            string mode = pathConfig.WasapiUseOriginalPlayback || pathConfig.WasapiExclusivePlayback ? "Exclusive" : "Shared";
            var samples = new EndpointSamples(_wasapiOut?.OutputWaveFormat ?? provider!.WaveFormat);
            endpoints.Add($"Out {_outputDevice!.FriendlyName} @ {OutputSampleRate} Hz ({mode}, {samples.Description}) {MasterVolumeAtOpen(_outputDevice)}");
        }
        StatusDescription = "WASAPI | " + string.Join(" / ", endpoints);
        // 【独占模式异步解耦与启动次序】
        // 1) 为独占采集创建 WasapiCaptureQueue，把实时事件泵的字节解包与上层 DSP 分析隔离开，避免回调阻塞丢帧；
        // 2) 若输入输出均为独占流，调用 StartDuplex 合并到同一实时事件泵线程（先启渲染、再启采集），
        //    因此当渲染触发一次性 Chirp 并记录 _pendingOneShotLatencyFrames 后，紧接着进来的下一包采集数据
        //    就能以确定顺序携带该延迟标记交给 LinearCaptureCollector。
        Volatile.Write(ref _running, 1);
        var input = _originalCapture;
        var output = _originalPlayback;
        var queue = input is null ? null : new WasapiCaptureQueue(
            block =>
            {
                if (IsRunning && input == _originalCapture) AudioBlockCaptured?.Invoke(block);
            },
            ex =>
            {
                input.Stop();
                HandleEndpointStopped(input, ex);
            });
        _captureQueue = queue;
        void CapturePacket(byte[]? data, int frames, int flags)
        {
            if (data is not null && frames > 0 && IsRunning && input == _originalCapture && _captureSamples is { } samples)
            {
                var block = samples.DecodeBlock(data, checked(frames * samples.Format.BlockAlign), _inputChannels);
                if (output is not null)
                {
                    // Render and capture run on one worker. The next valid PCM block starts where
                    // the accumulated input stream stood when the render trigger fired.
                    lock (_configLock)
                    {
                        if (_pendingOneShotLatencyFrames is { } latency)
                            block = block with { WasapiOneShotLatencyFrames = latency };
                        _pendingOneShotLatencyFrames = null;
                    }
                }
                queue!.Enqueue(block);
            }
        }
        if (input is not null && output is not null)
        {
            OriginalWasapiStream.StartDuplex(output, provider!, input, CapturePacket, HandleEndpointStopped);
            return;
        }
        output?.StartPlayback(provider!, ex => HandleEndpointStopped(output, ex));
        if (!IsRunning) return;
        input?.StartCapture(CapturePacket, ex => HandleEndpointStopped(input, ex));
        _wasapiCapture?.StartRecording();
        if (IsRunning) _wasapiOut?.Play();
    }

    // 计算原版 Windows Audio 独占端点的目标硬件通道音量（单位 dB）：
    // 以设备可报告的最大音量 maximum 为 0 dB 参考点加上相对偏移 relativeDb（默认 -6 dB），
    // 再限幅在设备硬件允许范围 [minimum, maximum] 内。注意这调节的是硬件端点增益，不改变数字样本的 0 dBFS 定义。
    internal static float OriginalChannelVolume(float minimum, float maximum, double[]? relativeDb, bool trackFirst, int channel)
    {
        int index = trackFirst ? 0 : channel;
        double requested = relativeDb is not null && index < relativeDb.Length ? relativeDb[index] : -6.0;
        if (!double.IsFinite(requested))
            throw new ArgumentOutOfRangeException(nameof(relativeDb), "Windows Audio channel volume must be finite.");
        return Math.Clamp(maximum + (float)requested, minimum, maximum);
    }

    internal static int OriginalVolumeWriteCount(int endpointChannels, int formatChannels, double[]? relativeDb, bool trackFirst)
    {
        int channels = Math.Min(endpointChannels, formatChannels);
        if (relativeDb is { Length: 0 }) return 0;
        return trackFirst || relativeDb is null ? channels : Math.Min(channels, relativeDb.Length);
    }

    private static void ApplyOriginalEndpointVolume(MMDevice device, int formatChannels, double[]? relativeDb, bool trackFirst)
    {
        // SetEndpointVolume applies each channel relative to the endpoint's reported maximum.
        // Some endpoints expose no channel volume controls. APx still opens their audio stream.
        try
        {
            var volume = device.AudioEndpointVolume;
            var range = volume.VolumeRange;
            int count = OriginalVolumeWriteCount(volume.Channels.Count, formatChannels, relativeDb, trackFirst);
            for (int channel = 0; channel < count; channel++)
            {
                float level = OriginalChannelVolume(range.MinDecibels, range.MaxDecibels, relativeDb, trackFirst, channel);
                try { volume.Channels[channel].VolumeLevel = level; }
                catch (COMException) { }
            }
        }
        catch (COMException) { }
    }

    internal static WaveFormat SelectExclusiveFormat(WaveFormat mix, int sampleRate, Func<WaveFormat, bool> supports)
    {
        if (sampleRate <= 0) throw new ArgumentOutOfRangeException(nameof(sampleRate));
        int channels = mix.Channels;
        // 独占播放沿用现有扬声器位置映射。普通单声道用前中置位 4，普通立体声用左右位的并集 3。
        int mask = channels switch { 1 => 4, 2 => 3, _ => 0 };
        if (mix is WaveFormatExtensible)
        {
            var header = WaveFormat.MarshalToPtr(mix);
            try { mask = Marshal.ReadInt32(header, 20); }
            finally { Marshal.FreeHGlobal(header); }
        }
        // Older mono/stereo drivers sometimes accept WAVEFORMATEX but reject its extensible equivalent.
        bool standardLayout = channels == 1 && mask is 0 or 4 || channels == 2 && mask is 0 or 3;
        // 候选保持所需采样率、声道数和掩码，只改变容器宽度、有效精度和编码。设备接受第一个候选时停止探测。
        (int Bits, int Valid, bool Float)[] candidates =
        [
            (32, 32, false), (32, 24, false), (24, 24, false), (32, 32, true), (64, 64, true),
            (32, 20, false), (24, 20, false), (32, 16, false), (16, 16, false), (8, 8, false)
        ];
        foreach (var (bits, valid, floating) in candidates)
        {
            var pointer = WaveFormat.MarshalToPtr(new WaveFormatExtensible(sampleRate, bits, channels));
            WaveFormat candidate;
            try
            {
                // 扩展头中偏移 18 放有效位数，20 放声道掩码，24 开始放子格式 GUID。声卡据子格式区分整数码和浮点位图。
                Marshal.WriteInt16(pointer, 18, (short)valid);
                Marshal.WriteInt32(pointer, 20, mask);
                Guid subtype = floating ? AudioMediaSubtypes.MEDIASUBTYPE_IEEE_FLOAT : AudioMediaSubtypes.MEDIASUBTYPE_PCM;
                Marshal.Copy(subtype.ToByteArray(), 0, pointer + 24, 16);
                candidate = WaveFormat.MarshalFromPtr(pointer);
            }
            finally { Marshal.FreeHGlobal(pointer); }
            if (supports(candidate)) return candidate;
            // 基本格式头无法表达独立有效位数和自定义扬声器映射，只有常见布局和满容器位宽才尝试它。
            if (standardLayout && valid == bits && (!floating || bits == 32))
            {
                var basic = floating ? WaveFormat.CreateIeeeFloatWaveFormat(sampleRate, channels)
                    : new WaveFormat(sampleRate, bits, channels);
                if (supports(basic)) return basic;
            }
        }
        throw new InvalidOperationException($"Exclusive playback has no supported PCM or float format at {sampleRate} Hz with {channels} channels. Select a supported sample rate or use Shared playback.");
    }

    private static string MasterVolumeAtOpen(MMDevice device)
    {
        try
        {
            // 这里只读 Windows 音量控制值与静音状态。它们记录端点设置，实际满量程电压仍由设备输出级和量程决定。
            var volume = device.AudioEndpointVolume;
            return $"(Windows master at open {volume.MasterVolumeLevel:0.##} dB, {(volume.Mute ? "muted" : "unmuted")})";
        }
        catch (Exception)
        {
            // Endpoint volume control is optional and independent of the audio stream.
            return "(Windows master at open unavailable)";
        }
    }

    private void OnEndpointStopped(object? sender, StoppedEventArgs args) => HandleEndpointStopped(sender, args.Exception);

    private void HandleEndpointStopped(object? sender, Exception? error)
    {
        // 确认停止事件属于本次流，通过原子标志只处理一次，随后停止另一个方向。两个方向按同一次测量会话管理。
        if (sender is null) return;
        bool input = sender == _wasapiCapture || sender == _originalCapture;
        if (!input && sender != _wasapiOut && sender != _originalPlayback || Interlocked.Exchange(ref _running, 0) == 0) return;
        if (error is WasapiSessionDisconnectedException &&
            (input ? OpenInputDeviceId : OpenOutputDeviceId) is { } deviceId)
            Volatile.Write(ref _sessionDisconnect, new(input, deviceId));
        _captureQueue?.Cancel();
        if (input)
        {
            _originalPlayback?.Stop();
            _wasapiOut?.Stop();
        }
        else
        {
            _originalCapture?.Stop();
            _wasapiCapture?.StopRecording();
        }
        StatusDescription = $"WASAPI endpoint stopped: {error?.Message ?? "stream ended"}";
        EngineStateChanged?.Invoke(StatusDescription);
    }

    private void OnCaptureDataAvailable(object? sender, WaveInEventArgs e)
    {
        // 捕获事件可能在停止过程中到达。仅处理当前对象的非空数据块，按本次打开时保存的格式解码。
        if (!IsRunning || sender != _wasapiCapture || _captureSamples is not {} samples || e.BytesRecorded == 0) return;
        AudioBlockCaptured?.Invoke(samples.DecodeBlock(e.Buffer, e.BytesRecorded, _inputChannels));
    }

    // 【端点样本编解码器 EndpointSamples】
    // 保留完整的 WaveFormat（含扬声器掩码与有效位深 ValidBits），负责两项核心转换：
    //   1) DecodeBlock：交错硬件字节流 (PCM 8/16/24/32-bit 或 IEEE float 32/64-bit) → 满幅 double[-1, 1]；
    //   2) EncodeBlock：满幅 double[-1, 1] → 硬件目标格式交错字节流。
    internal sealed class EndpointSamples
    {
        public WaveFormat Format { get; }
        // 有效精度位深 B（如 24-in-32 容器中 ValidBits = 24，BitsPerSample = 32）。
        public int ValidBits { get; }
        public string Description => $"{(floating ? "float" : "PCM")} {ValidBits}/{Format.BitsPerSample} bit";
        private readonly int bytesPerSample;
        private readonly bool floating;
        // 低位填充位数 = 容器位宽 - 有效位宽（例如 32 - 24 = 8 bit），编码时需左移对齐到容器高位。
        private readonly int paddingBits;
        // 二补码满幅标度 2^(B - 1)（如 16-bit 为 32768，24-bit 为 8388608）；浮点格式不使用此值。
        private readonly long fullScale;

        public EndpointSamples(WaveFormat format)
        {
            Format = format;
            int bits = format.BitsPerSample;
            var encoding = format.Encoding;
            // 扩展头 WAVEFORMATEXTENSIBLE 的外层 Encoding 固定为 Extensible，必须查看 SubFormat GUID
            // 才能分辨真实载荷是二补码整数 PCM 还是 IEEE 浮点数。
            if (format is WaveFormatExtensible ext)
            {
                if (ext.SubFormat == AudioMediaSubtypes.MEDIASUBTYPE_PCM) encoding = WaveFormatEncoding.Pcm;
                if (ext.SubFormat == AudioMediaSubtypes.MEDIASUBTYPE_IEEE_FLOAT) encoding = WaveFormatEncoding.IeeeFloat;
            }
            floating = encoding == WaveFormatEncoding.IeeeFloat;
            if (!(floating && bits is 32 or 64 || encoding == WaveFormatEncoding.Pcm && bits is 8 or 16 or 24 or 32)
                || format.Channels < 1 || format.BlockAlign != format.Channels * (bits / 8))
                throw new NotSupportedException($"Unsupported WASAPI mix format: {format}");
            bytesPerSample = bits / 8;
            ValidBits = ApxRemix.Core.Storage.ProjectFileService.InputPrecision(format);
            // 编码播放样本时按有效位量化，再左移到容器高位。
            paddingBits = bits - ValidBits;
            fullScale = floating ? 0 : 1L << (ValidBits - 1);
        }

        public StereoAudioBlock DecodeBlock(byte[] buffer, int count, int first, int second)
            => DecodeBlock(buffer, count, first == second ? [first] : [first, second]);

        public StereoAudioBlock DecodeBlock(byte[] buffer, int count, int[] inputChannels)
        {
            int frames = count / Format.BlockAlign;
            var channels = new double[inputChannels.Length][];
            for (int slot = 0; slot < channels.Length; slot++)
            {
                var lane = channels[slot] = new double[frames];
                int offset = inputChannels[slot] * bytesPerSample;
                for (int i = 0; i < frames; i++, offset += Format.BlockAlign)
                    lane[i] = Read(buffer, offset);
            }
            bool stereo = channels.Length > 1;
            return new StereoAudioBlock(channels[0], stereo ? channels[1] : (double[])channels[0].Clone(),
                Format.SampleRate, DateTime.UtcNow, HasIndependentDualChannels: stereo) { Channels = channels };
        }

        private double Read(byte[] buffer, int offset)
        {
            var sample = buffer.AsSpan(offset, bytesPerSample);
            // 1) 浮点格式直接按小端读出（32-bit float 或 64-bit double，本身已是数字满幅标度）；
            // 2) 整数 PCM 全部统一左对齐到 32 位有符号整数 int32 的高位：
            //    - 8-bit PCM 是无符号偏移码（128 表示 0），先减 128 再左移 24 位；
            //    - 16-bit PCM 按小端读 short 左移 16 位；
            //    - 24-bit PCM 三个小端字节拼装到高 24 位（最高字节 sample[2] 居第 31..24 位自动保留符号位）；
            //    - 32-bit PCM 直接按小端读 int32（包括 24-in-32 左对齐容器，低 8 位为 0 不影响符号与幅值）。
            //    最后统一除以 2^31 = 2147483648.0 映射到 [-1.0, +1.0)，与 APx 原版 Om 输入归一化完全一致。
            if (floating) return bytesPerSample == 4
                ? BinaryPrimitives.ReadSingleLittleEndian(sample) : BinaryPrimitives.ReadDoubleLittleEndian(sample);
            int aligned = bytesPerSample switch
            {
                1 => (sample[0] - 128) << 24,
                2 => BinaryPrimitives.ReadInt16LittleEndian(sample) << 16,
                3 => (sample[2] << 24) | (sample[1] << 16) | (sample[0] << 8),
                _ => BinaryPrimitives.ReadInt32LittleEndian(sample)
            };
            return aligned / 2147483648.0;
        }

        public void EncodeBlock(Span<byte> buffer, ReadOnlySpan<double> left, ReadOnlySpan<double> right,
            int first, int second)
        {
            // 按格式先将整块缓冲填静音（8-bit 无符号 PCM 的零电平是 128，其余格式为 0），
            // 再只覆盖映射的发生器通道，保证多声道声卡上未启用的其余物理输出口保持绝对静音。
            buffer.Fill(bytesPerSample == 1 ? (byte)128 : (byte)0);
            for (int i = 0; i < left.Length; i++)
            {
                int offset = i * Format.BlockAlign;
                Write(buffer[(offset + first * bytesPerSample)..], left[i]);
                if (second != first) Write(buffer[(offset + second * bytesPerSample)..], right[i]);
            }
        }

        private void Write(Span<byte> sample, double value)
        {
            // 浮点端点直接写原值（不在此处额外截断）；整数端点必须按二补码满幅裁剪与量化。
            if (floating)
            {
                if (bytesPerSample == 4) BinaryPrimitives.WriteSingleLittleEndian(sample, (float)value);
                else BinaryPrimitives.WriteDoubleLittleEndian(sample, value);
                return;
            }

            // 【二补码对称边界细节】
            // B 位有符号整数可表示 [-2^(B-1), +2^(B-1) - 1]，正满幅比负满幅少 1 个 LSB。
            // 因此先把输入限幅到 [-1, +1] 乘以 fullScale = 2^(B-1) 四舍五入（银行家舍入），
            // 正端再封顶在 fullScale - 1 防止溢出翻转成负满幅，最后左移 paddingBits 对齐到容器高位。
            // 例：24 有效位、32 位容器（paddingBits = 8）中的 +0.5 编码为 0x40000000。
            long quantized = (long)Math.Round(Math.Clamp(value, -1, 1) * fullScale);
            int word = (int)(Math.Min(quantized, fullScale - 1) << paddingBits);
            switch (bytesPerSample)
            {
                case 1: sample[0] = (byte)(word + 128); break;
                case 2: BinaryPrimitives.WriteInt16LittleEndian(sample, (short)word); break;
                case 3:
                    sample[0] = (byte)word;
                    sample[1] = (byte)(word >> 8);
                    sample[2] = (byte)(word >> 16);
                    break;
                case 4: BinaryPrimitives.WriteInt32LittleEndian(sample, word); break;
            }
        }
    }

    public void Stop()
    {
        // 先清活动标志并解除设备事件，再停止和释放流。如此停机期间的回调不会继续产生采集样本或触发端点停机联动。
        Interlocked.Exchange(ref _running, 0);
        Interlocked.Exchange(ref _captureQueue, null)?.Dispose();
        _originalCapture?.Dispose(); _originalCapture = null;
        _originalPlayback?.Dispose(); _originalPlayback = null;
        if (_wasapiCapture is not null)
        {
            _wasapiCapture.DataAvailable -= OnCaptureDataAvailable;
            _wasapiCapture.RecordingStopped -= OnEndpointStopped;
            try { _wasapiCapture.StopRecording(); } catch { }
            _wasapiCapture.Dispose();
            _wasapiCapture = null;
        }
        if (_wasapiOut is not null)
        {
            _wasapiOut.PlaybackStopped -= OnEndpointStopped;
            try { _wasapiOut.Stop(); } catch { }
            _wasapiOut.Dispose();
            _wasapiOut = null;
        }
        _outputDevice?.Dispose(); _outputDevice = null;
        _inputDevice?.Dispose(); _inputDevice = null;
        _openedInputId = _openedOutputId = null;
        Volatile.Write(ref _sessionDisconnect, null);
        _captureSamples = null;
        _inputChannels = [];
        InputBitDepths = null;
        InputBitDepth = null;
        StatusDescription = "WASAPI (Stopped)";
        EngineStateChanged?.Invoke(StatusDescription);
    }

    // 配置与一次性激励队列由同一把锁保护。控制线程提交快照，播放线程在一个完整缓冲内用同一设置生成样本。
    public void UpdateGenerator(GeneratorConfig config) { lock (_configLock) _generatorConfig = config.Clone(); }
    public void UpdateVirtualDut(VirtualDutConfig dutConfig) { }
    public void EnqueueOneShotExcitation(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null) => EnqueueTimedOneShot(monoSamples, preSilenceSamples,
            postSilenceSamples, enableCh1, enableCh2, secondChannelDelaySamples, secondChannelSamples, triggerFrame: 0);

    internal void EnqueueTimedOneShot(double[] monoSamples, int preSilenceSamples, int postSilenceSamples,
        bool enableCh1, bool enableCh2, int secondChannelDelaySamples, double[]? secondChannelSamples, int triggerFrame)
    {
        lock (_configLock)
        {
            _pendingOneShotLatencyFrames = null;
            _generator.EnqueueOneShot(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
                secondChannelDelaySamples, secondChannelSamples, null, triggerFrame: triggerFrame);
        }
    }
    public void ClearOneShotExcitation()
    {
        lock (_configLock)
        {
            _pendingOneShotLatencyFrames = null;
            _generator.ClearOneShot();
        }
    }
    public void Dispose() => Stop();

    // 【播放端波形提供者 GeneratorWaveProvider】
    // 挂接在 WasapiOut（共享/常规独占）或 OriginalWasapiStream（原版独占）的渲染回调上。
    // 每次硬件要求填充 count 字节时，在 _configLock 保护下推进发生器相位 + 应用输出 EQ，
    // 再在锁外执行整数/浮点交错编码，尽量缩短持有配置锁的时间。
    internal sealed class GeneratorWaveProvider(WasapiAudioEngine owner, WaveFormat format, int first, int second,
        ApxLoopbackOutputMixer? sessionMixer = null) : IWaveProvider
    {
        private readonly EndpointSamples samples = new(format);
        // 复用的双声道临时浮点缓冲与单通道编码平面，避免在实时音频渲染回调中反复触发 GC 分配。
        private double[] leftBuffer = [];
        private double[] rightBuffer = [];
        private byte[] plane = [];
        public WaveFormat WaveFormat => samples.Format;

        public int Read(byte[] buffer, int offset, int count)
        {
            // 端点以字节请求数据，发生器以整帧推进相位。只按可容纳的整帧数 frames 计算和返回。
            int frames = count / WaveFormat.BlockAlign;
            if (frames > leftBuffer.Length)
            {
                leftBuffer = new double[frames];
                rightBuffer = new double[frames];
            }
            var left = leftBuffer.AsSpan(0, frames);
            var right = rightBuffer.AsSpan(0, frames);
            bool useSecondOnMono;
            bool direct;
            var original = owner._outputPath?.WasapiUseOriginalPlayback == true;
            lock (owner._configLock)
            {
                var config = owner._generatorConfig;
                // 两个发生器通道映射到同一物理输出且仅第二路启用时，把第二路送到该端点。一次性激励拥有发生器时采用它自己的启用位。
                useSecondOnMono = first == second && (owner._generator.IsOneShotOwned
                    ? !owner._generator.OneShotCh1Enabled && owner._generator.OneShotCh2Enabled
                    : !config.Channel1Enabled && config.Channel2Enabled);
                if (original)
                    owner._generator.AsioPatterns!.SetOutputDepths(samples.ValidBits, samples.ValidBits);
                var eq = owner.PathEqualizers is { } session ? session.Output : owner._outputPath?.OutputEq;
                if (original)
                    owner._generator.FillAsioOutput(config, WaveFormat.SampleRate, left, right, owner._outputEq, eq);
                else
                {
                    owner._generator.FillBlock(config, WaveFormat.SampleRate, left, right);
                    owner._outputEq.Process(eq, WaveFormat.SampleRate, left, right);
                }
                // 当本帧恰好包含一次性 Chirp 触发点（OneShotTriggerOffset）且录放均处于原版独占模式时，
                // 按录放双方的双缓冲周期换算输入侧名义往返延迟帧数，交由下一次采集包附带上传。
                if (owner._generator.OneShotTriggerOffset is { } onset && owner._originalCapture is { ReportedBufferFrames: > 0 } input &&
                    owner._originalPlayback is { ReportedBufferFrames: > 0 } output)
                    owner._pendingOneShotLatencyFrames = WasapiSweepStart.InputOffsetFrames(onset, input.ReportedBufferFrames,
                        owner.ActualSampleRate, output.ReportedBufferFrames, WaveFormat.SampleRate);
                direct = owner._generator.RenderedDirectPcm;
            }
            // 先在浮点样本上应用输出均衡，再按端点容器格式量化和交错。这样每个启用声道只有一次整数编码。
            int bytes = frames * WaveFormat.BlockAlign;
            var destination = buffer.AsSpan(offset, bytes);
            if (original)
                WriteOriginalPcm(destination, useSecondOnMono ? right : left, right, direct);
            else
                samples.EncodeBlock(destination, useSecondOnMono ? right : left, right, first, second);
            return bytes;
        }

        // 【原版 Windows Audio 输出混音与 TPDF 抖动编码】
        // 严格对齐 APx 原版 DLL 行为：先按逻辑通道顺序 0..min(16, Channels)-1 推进抖动状态（即使某通道
        // 未映射到物理输出，只要启用了 dither 且非 direct PCM 模式，仍需推进其抖动序列以保持 PRNG 同步），
        // 随后将映射到的物理槽位写入目标交错字节流；24-in-32 等非满容器整数需左移 (32 - BitDepth) 对齐高位。
        private void WriteOriginalPcm(Span<byte> destination, ReadOnlySpan<double> left, ReadOnlySpan<double> right, bool direct)
        {
            var format = new AsioPcmFormat(WaveFormat.BitsPerSample / 8, samples.ValidBits, false, false);
            int planeBytes = left.Length * format.Bytes;
            if (plane.Length < planeBytes) plane = new byte[planeBytes];
            destination.Clear();
            var mixer = sessionMixer ?? WindowsMixer;
            bool dither = owner._outputPath!.WasapiOutputDither;
            lock (mixer)
            {
                // The DLL mixes complete logical planes in order, including planes removed by the map.
                // Only after mixing does it route the selected planes to the physical slots.
                for (int ch = 0; ch < Math.Min(16, WaveFormat.Channels); ch++)
                {
                    int slot = ch == 0 ? first : ch == 1 && second != first ? second : -1;
                    if (slot < 0 && (!dither || direct)) continue;
                    if (ch > 1)
                    {
                        mixer.AdvanceDither(ApxLoopbackOutputMixer.OutputDepth(format), left.Length);
                        continue;
                    }
                    mixer.Encode(format, ch == 0 ? left : right, plane, dither, direct);
                    if (slot < 0) continue;
                    int target = slot * format.Bytes;
                    for (int i = 0; i < planeBytes; i += format.Bytes, target += WaveFormat.BlockAlign)
                    {
                        if (format.Bytes == 4 && format.BitDepth < 32)
                        {
                            int word = BinaryPrimitives.ReadInt32LittleEndian(plane.AsSpan(i));
                            BinaryPrimitives.WriteInt32LittleEndian(destination[target..], word << (32 - format.BitDepth));
                        }
                        else
                            plane.AsSpan(i, format.Bytes).CopyTo(destination[target..]);
                    }
                }
            }
        }
    }
}

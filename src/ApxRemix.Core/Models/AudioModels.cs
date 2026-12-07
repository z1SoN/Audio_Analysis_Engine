// ============================================================================
// 《模块导读》AudioModels.cs —— APx Remix 音频测量内核核心数据契约总览
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：UI 设置面板、工程 JSON 反序列化（ProjectFileService）与声卡/WAV 音频驱动层。
//    - 下游：全部 DSP 信号发生器、流式实时仪表、FFT、扫频、Chirp 反卷积、声学响应、传递函数与序列引擎。
//    - 解决的问题：把整台音频分析仪的数据流划分为四类严格强类型契约：
//        (A) Config（配置契约）：描述“打算怎样连线、发什么波、用哪套滤波器”（如 SignalPathConfig / GeneratorConfig / AnalyzerFilterConfig）；
//        (B) Block / Snapshot（采集契约）：描述“硬件实际采到了哪些样本、采样率 Fs 是多少、样本坐标停在哪”（StereoAudioBlock / AudioCaptureSnapshot）；
//        (C) Reading / Result（结果契约）：描述“DSP 算出了哪些带物理单位的读数、是否有效/削波”（BenchMeterSnapshot / SpectrumAnalysisResult / FrequencyResponsePoint 等）；
//        (D) ProjectStateFile（工程持久化契约）：把可复现一次完整实验所需的全部配置与历史快照打包落盘。
//
// 2. 直观类比 → 为什么测量软件必须先定好数据契约？（具象消退）：
//    把一次音频测量想象成一次跨部门协作的精密物理实验：
//    “设备组”只管按采样时钟交付一盒盒双声道数字样本（StereoAudioBlock）；
//    “算法组”拿到样本和滤波/标定清单（AnalyzerFilterConfig + SignalPathConfig）算出物理读数（Reading）；
//    “显示/报告组”只按结果契约画图和判 PASS/FAIL。
//    如果没有统一的数据契约，就会出现致命事故：比如算法组把单声道复制出来的假右声道当成独立参考通道算 FRF，
//    或者 UI 误把“缺测点（NaN）”当成“0.0 dB”画在图上，或者输入/输出满量程电压不同却直接相减算错增益！
//    因此，阅读任何 DSP 算法前，先核对本文件里对应字段的物理量纲、单位与有效性标志是最省力的捷径。
//
// 3. 全文件统一物理标度约定：
//    - 采样率 Fs（Hz），采样间隔 Δt = 1 / Fs（s），FFT 频格间距 Δf = Fs / N（Hz/bin）；
//    - 数字满幅正弦峰值 = ±1.0（0 dBFS），对应线性有效值 RMS = 1 / √2 ≈ 0.70710678，
//      线性 RMS 转 dBFS 公式：L_dBFS = 20 · log10(√2 · RMS_linear)；
//    - 直流（DC）与瞬时峰值直接使用样本线性幅值（满幅 ±1.0 FS）。
//
// 4. 推荐阅读顺序（按数据流从左到右）：
//    (1) SignalPathConfig（硬件连线、通道映射、满量程电压标定与 Snapshot 深拷贝）；
//    (2) GeneratorConfig & AnalyzerFilterConfig（发生器激励参数 & 分析仪滤波/计权/判稳条件）；
//    (3) StereoAudioBlock & AudioCaptureSnapshot（实时音频块、单调样本序号与独立通道保护）；
//    (4) BenchMeterSnapshot / SpectrumAnalysisResult（实时仪表与 FFT 频谱结果）；
//    (5) FrequencySweepConfig / ContinuousSweepConfig / AcousticResponseConfig / TransferFunctionConfig；
//    (6) SequenceStepResult（Pass/Fail 裁决状态机）与 ProjectStateFile（整份工程快照）。
// ============================================================================
using System.Text.Json.Serialization;

namespace ApxRemix.Core.Models;

/// <summary>描述一个可用的本地音频设备（WASAPI 端点或 ASIO 驱动）。</summary>
// - Id：操作系统端点 ID 或驱动唯一标识；Name：用户可读设备名；Backend：所属驱动类型；
// - ChannelCount：设备报告的物理通道数；ChannelMask：Windows 多声道扬声器位掩码；IsDefaultEndpoint：是否为系统默认设备。
public sealed record AudioDeviceInfo(
    string Id,
    string Name,
    AudioBackendMode Backend,
    int ChannelCount = 2)
{
    public int ChannelMask { get; init; }
    public bool IsDefaultEndpoint { get; init; }
}

/// <summary>One endpoint's exclusive PCM format, including valid bits and container width.</summary>
// WASAPI 独占模式下的精确 PCM 协商格式：
// - SampleRate：采样率 Fs（Hz）；Channels：物理声道数；
// - BitDepth：有效精度位数（如 24 bit）；WordWidth：内存容器宽度（如 32 bit，即 24-in-32 对齐）。
public sealed record WasapiEndpointFormat(int SampleRate, int Channels, int BitDepth, int WordWidth);

// 单个 WASAPI 设备的记忆档案（切换设备再切回时自动恢复其独占格式、各通道软件音量 dB 与声道映射表）。
public sealed record WasapiDeviceProfile(WasapiEndpointFormat? Format, bool VolumeTrackCh1, double[] ChannelVolumesDb)
{
    public bool AutomaticMap { get; init; } = true;
    public int[]? ChannelMap { get; init; }
}

/// <summary>Signal Path Setup（信号路径设置）配置模型。</summary>
// 信号路径均衡曲线（InputEq / OutputEq）：按频率-增益折线表（BenchTrace，X=Hz, Y=dB）补偿话筒或声卡频响；
// TrackFirst = true 表示第 2 通道自动跟随第 1 通道的均衡曲线。
public sealed record PathEqCurve(bool Enabled, string Name, BenchTrace Table);
public sealed record PathEqSettings(bool TrackFirst, PathEqCurve First, PathEqCurve Second);

// ASIO 物理端口身份指纹：用于检测“上次工程保存的物理端口，今天重新插拔声卡后是否依然存在且格式匹配”。
public sealed record AsioPortIdentity(bool Input, int Index, string Name, int? Group, int? SampleType)
{
    public bool Matches(AsioPortIdentity? current) => current != null && Input == current.Input &&
        Index == current.Index && string.Equals(Name, current.Name, StringComparison.Ordinal) &&
        (Group is null || Group == current.Group) && (SampleType is null || SampleType == current.SampleType);
}

// 单个 ASIO 驱动的专属端口映射记忆：
// 测量层始终用逻辑名（Ch1, Ch2, ...）称呼波形，而声卡驱动按物理端子号（0, 1, ..., 15）索引；
// 把映射按驱动名存进字典，可做到多台声卡切换时各自保留独立的物理路由与缓冲帧数。
public sealed record AsioChannelMapping(bool Automatic, int Inputs, int Outputs,
    int Input1, int Input2, int Output1, int Output2, int BufferFrames = 0)
{
    public int[]? InputMap { get; init; }
    public int[]? OutputMap { get; init; }
    public AsioPortIdentity?[]? InputPorts { get; init; }
    public AsioPortIdentity?[]? OutputPorts { get; init; }
    public int? SampleRate { get; init; }
}

// 信号路径总配置（可变的设置类）：
// 生命周期与线程安全注意：UI 线程随时可能修改本对象属性，而音频回调与后台扫频运行在工作线程上；
// 因此任何需要跨线程或跨步骤稳定引用的地方，都必须先调用 Snapshot() 获取隔离副本，切忌直接共享引用！
public sealed class SignalPathConfig
{
    public const int MaxAsioChannels = 16;
    public const string WasapiNoDeviceId = "wasapi:none";
    public const string AsioNoDeviceId = "asio:none";

    // WASAPI 及 WAV 文件输入的 0 起算逻辑声道映射（Ch1 默认取索引 0，Ch2 默认取索引 1）；
    // ASIO 的物理通道映射则另存于下方 AsioInput*/AsioOutput* 及 AsioDeviceMappings 字典中。
    public int AudioInputCh1 { get; set; }
    public int AudioInputCh2 { get; set; } = 1;
    public int AudioOutputCh1 { get; set; }
    public int AudioOutputCh2 { get; set; } = 1;
    public PathEqSettings? InputEq { get; set; }
    public PathEqSettings? OutputEq { get; set; }
    public AudioBackendMode BackendMode { get; set; } = AudioBackendMode.Wasapi;
    public AudioOutputConnector? OutputConnector { get; set; }
    [System.Text.Json.Serialization.JsonIgnore]
    // 生效的输出连接器：旧工程可能未写 OutputConnector，此时自动按输入后端 BackendMode 推导默认输出。
    public AudioOutputConnector EffectiveOutput => OutputConnector ?? DefaultOutput(BackendMode);
    public static AudioOutputConnector DefaultOutput(AudioBackendMode input) => input switch
    {
        AudioBackendMode.VirtualSimulator => AudioOutputConnector.VirtualLoopback,
        AudioBackendMode.Wasapi => AudioOutputConnector.Wasapi,
        AudioBackendMode.Asio => AudioOutputConnector.Asio,
        AudioBackendMode.WavFile => AudioOutputConnector.ExternalSource,
        _ => throw new ArgumentOutOfRangeException(nameof(input))
    };

    // 请求的目标采样率 Fs（单位 Hz，默认 48000 Hz）与音频引擎单次回调块长（单位 samples，默认 1024 点）。
    // 物理换算：采样间隔 Δt = 1 / Fs；在 Fs = 48 kHz 下，1024 样本块对应时间跨度 = 1024 / 48000 ≈ 21.33 ms。
    // 初学者注意：此处只是“请求值”，声卡驱动可能协商出不同的真实 Fs，下游 DSP 应始终以 StereoAudioBlock.SampleRate 为准！
    public int SampleRate { get; set; } = 48000;
    public int BlockSize { get; set; } = 1024;

    // WASAPI 端点 ID、独占开关、独占格式、通道映射表、设备记忆字典、输出抖动（Dither）及软件通道音量（dB）。
    public string? WasapiOutputDeviceId { get; set; }
    public bool WasapiExclusivePlayback { get; set; }
    public string? WasapiInputDeviceId { get; set; }
    public bool WasapiExclusiveCapture { get; set; }
    public bool WasapiUseOriginalPlayback { get; set; }
    public WasapiEndpointFormat? WasapiInputFormat { get; set; }
    public WasapiEndpointFormat? WasapiOutputFormat { get; set; }
    public bool? WasapiInputAutoMap { get; set; }
    public bool? WasapiOutputAutoMap { get; set; }
    public int[]? WasapiInputMap { get; set; }
    public int[]? WasapiOutputMap { get; set; }
    public Dictionary<string, WasapiDeviceProfile> WasapiInputDeviceProfiles { get; set; } = new(StringComparer.OrdinalIgnoreCase);
    public Dictionary<string, WasapiDeviceProfile> WasapiOutputDeviceProfiles { get; set; } = new(StringComparer.OrdinalIgnoreCase);
    public bool WasapiOutputDither { get; set; } = true;
    public double[] WasapiInputChannelVolumesDb { get; set; } = [-6];
    public double[] WasapiOutputChannelVolumesDb { get; set; } = [-6];
    public bool WasapiInputVolumeTrackCh1 { get; set; } = true;
    public bool WasapiOutputVolumeTrackCh1 { get; set; } = true;

    // ASIO 驱动名称与输出抖动（Dither：向低位加入微弱 TPDF 噪声，将非线性量化谐波失真转化为平直白噪底）。
    public string? AsioDriverName { get; set; }
    [JsonPropertyName("AsioLoopbackOutputDither")]
    public bool AsioOutputDither { get; set; } = true;
    [JsonIgnore]
    public bool AsioLoopbackOutputDither { get => AsioOutputDither; set => AsioOutputDither = value; }

    // ASIO 物理通道映射、端口指纹、缓冲帧数（0=采用驱动默认）、时钟源名称及按驱动保存的映射字典。
    public int AsioInputCh1Index { get; set; } = 0;
    public int AsioInputCh2Index { get; set; } = 1;
    public int AsioOutputCh1Index { get; set; } = 0;
    public int AsioOutputCh2Index { get; set; } = 1;
    public bool? AsioAutoMapChannels { get; set; }
    // 输入测量表以驱动映射后的槽为源。null 对应 Auto Channels，允许多个逻辑通道引用同一槽。
    public int[]? AsioMeasurementSources { get; set; }
    public int[]? AsioInputMap { get; set; }
    public int[]? AsioOutputMap { get; set; }
    public AsioPortIdentity?[]? AsioInputPorts { get; set; }
    public AsioPortIdentity?[]? AsioOutputPorts { get; set; }
    public int AsioBufferFrames { get; set; }
    public string? AsioClockSource { get; set; }
    public Dictionary<string, string> AsioDeviceClocks { get; set; } = new(StringComparer.OrdinalIgnoreCase);
    public int? AsioInputChannelCount { get; set; }
    public int? AsioOutputChannelCount { get; set; }
    public Dictionary<string, AsioChannelMapping> AsioDeviceMappings { get; set; } = new(StringComparer.OrdinalIgnoreCase);

    // 生成线程安全的隔离快照：
    // MemberwiseClone() 只是浅拷贝，数组和 Dictionary 引用依然指向原对象；
    // 因此必须手动深拷贝所有可变数组与字典（映射表、设备档案、音量数组、输入文件列表），
    // 防止测量过程中 UI 修改列表引发集合并发修改异常或“前半帧旧映射、后半帧新映射”的撕裂问题。
    public SignalPathConfig Snapshot()
    {
        var copy = (SignalPathConfig)MemberwiseClone();
        copy.VirtualDut = VirtualDut.Snapshot();
        copy.AsioInputMap = AsioInputMap?.ToArray();
        copy.AsioMeasurementSources = AsioMeasurementSources?.ToArray();
        copy.AsioOutputMap = AsioOutputMap?.ToArray();
        copy.AsioInputPorts = AsioInputPorts?.ToArray();
        copy.AsioOutputPorts = AsioOutputPorts?.ToArray();
        copy.WasapiInputMap = WasapiInputMap?.ToArray();
        copy.WasapiOutputMap = WasapiOutputMap?.ToArray();
        copy.AsioDeviceMappings = AsioDeviceMappings.ToDictionary(pair => pair.Key, pair => pair.Value with
            { InputMap = pair.Value.InputMap?.ToArray(), OutputMap = pair.Value.OutputMap?.ToArray(),
                InputPorts = pair.Value.InputPorts?.ToArray(), OutputPorts = pair.Value.OutputPorts?.ToArray() }, StringComparer.OrdinalIgnoreCase);
        copy.AsioDeviceClocks = new(AsioDeviceClocks ?? new(), StringComparer.OrdinalIgnoreCase);
        copy.WasapiInputDeviceProfiles = CloneWasapiProfiles(WasapiInputDeviceProfiles);
        copy.WasapiOutputDeviceProfiles = CloneWasapiProfiles(WasapiOutputDeviceProfiles);
        copy.WasapiInputChannelVolumesDb = WasapiInputChannelVolumesDb?.ToArray() ?? [-6];
        copy.WasapiOutputChannelVolumesDb = WasapiOutputChannelVolumesDb?.ToArray() ?? [-6];
        copy.InputFileList = (string[])InputFileList.Clone();
        return copy;
    }

    private static Dictionary<string, WasapiDeviceProfile> CloneWasapiProfiles(Dictionary<string, WasapiDeviceProfile>? profiles) =>
        profiles?.ToDictionary(profile => profile.Key,
            profile => profile.Value with { ChannelVolumesDb = profile.Value.ChannelVolumesDb?.ToArray() ?? [-6],
                ChannelMap = profile.Value.ChannelMap?.ToArray() },
            StringComparer.OrdinalIgnoreCase) ?? new(StringComparer.OrdinalIgnoreCase);

    // 判断当前 ASIO 路由是否启用自动映射（旧工程未存该布尔值时，若四路索引仍为默认 0/1/0/1 则视为自动）。
    [JsonIgnore] public bool UsesAutoAsioMapping => AsioAutoMapChannels ??
        (AsioInputCh1Index == 0 && AsioInputCh2Index == 1 && AsioOutputCh1Index == 0 && AsioOutputCh2Index == 1);

    // 解析最终要向 ASIO 驱动申请打开的物理通道索引列表（最多 MaxAsioChannels = 16 路）：
    // 按优先级依次处理：(1) 自动映射 0..min(16, available)-1；(2) 新版显式通道数组 + 端口指纹一致性校验；
    // (3) 旧版单/双索引字段与通道数回退；任何越界、重复或端口失配均在启动引擎前明确报错。
    internal int[] ResolveAsioChannelList(bool input, int available, IReadOnlyList<AsioPortIdentity>? current = null)
    {
        string direction = input ? "input" : "output";
        if (available <= 0)
            throw new InvalidOperationException($"ASIO {direction} mapping is unavailable. The driver reports {available} channels.");
        if (UsesAutoAsioMapping)
            return Enumerable.Range(0, Math.Min(MaxAsioChannels, available)).ToArray();

        if ((input ? AsioInputMap : AsioOutputMap) is { Length: > 0 } map)
        {
            ValidateMappedList(map, available, input, "ASIO");
            if ((input ? AsioInputPorts : AsioOutputPorts) is { } saved)
            {
                if (saved.Length != map.Length)
                    throw new InvalidOperationException("ASIO channel map and port descriptions have different lengths.");
                for (int row = 0; row < map.Length; row++)
                    if (saved[row] is { } port && (port.Input != input || port.Index != map[row] ||
                        current == null || !current.Any(port.Matches)))
                        throw new InvalidOperationException($"ASIO {direction} Ch{row + 1}: saved port {port.Index + 1} ({port.Name}) is unavailable. Reassign it or enable Auto Map.");
            }
            return (int[])map.Clone();
        }

        int first = input ? AsioInputCh1Index : AsioOutputCh1Index;
        int second = input ? AsioInputCh2Index : AsioOutputCh2Index;
        int? count = input ? AsioInputChannelCount : AsioOutputChannelCount;
        if (count is < 1 or > MaxAsioChannels)
            throw new InvalidOperationException($"ASIO {direction} mapping is unavailable. The driver reports {available} channels.");
        if (count == 1)
        {
            if ((uint)first >= (uint)available)
                throw new InvalidOperationException($"ASIO {direction} mapping is unavailable. The driver reports {available} channels.");
            return [first];
        }
        if ((uint)first >= (uint)available || (uint)second >= (uint)available)
            throw new InvalidOperationException($"ASIO {direction} mapping is unavailable. The driver reports {available} channels.");
        if (count is int requested && requested > 2)
        {
            if (requested > available)
                throw new InvalidOperationException($"ASIO {direction} mapping is unavailable. The driver reports {available} channels.");
            var list = new List<int>(requested) { first };
            if (second != first) list.Add(second);
            for (int i = 0; i < available && list.Count < requested; i++)
                if (!list.Contains(i)) list.Add(i);
            return list.ToArray();
        }
        return first == second ? [first] : [first, second];
    }

    internal (int First, int Second) ResolveAsioChannels(bool input, int available, IReadOnlyList<AsioPortIdentity>? current = null)
    {
        var channels = ResolveAsioChannelList(input, available, current);
        return (channels[0], channels.Length == 1 ? channels[0] : channels[1]);
    }

    internal int[] ResolveWasapiChannelList(bool input, int available)
    {
        bool? automatic = input ? WasapiInputAutoMap : WasapiOutputAutoMap;
        int[] channels;
        if (automatic == true)
            channels = Enumerable.Range(0, Math.Clamp(available, 0, MaxAsioChannels)).ToArray();
        else if ((input ? WasapiInputMap : WasapiOutputMap) is { Length: > 0 } map)
            channels = (int[])map.Clone();
        else
        {
            int first = input ? AudioInputCh1 : AudioOutputCh1;
            int second = input ? AudioInputCh2 : AudioOutputCh2;
            if (available == 1 && second == 1) second = 0;
            channels = first == second ? [first] : [first, second];
        }
        ValidateMappedList(channels, available, input, "Windows");
        return channels;
    }

    private static void ValidateMappedList(int[] map, int available, bool input, string device)
    {
        if (map.Length == 0 || map.Length > MaxAsioChannels || map.Any(index => (uint)index >= (uint)available) || map.Distinct().Count() != map.Length)
            throw new InvalidOperationException($"{device} {(input ? "input" : "output")} channel map is unavailable. The device reports {available} channels.");
    }

    internal (int First, int Second) ResolveWasapiChannels(bool input, int available)
    {
        var map = ResolveWasapiChannelList(input, available);
        return (map[0], map.Length == 1 ? map[0] : map[1]);
    }

    // 旧项目可只保留单个路径。文件列表有值时优先使用列表，统一采样率模式只改变样本的时间解释。
    public string? InputWavFilePath { get; set; }
    public string[] InputFileList { get; set; } = [];
    public Storage.FileInputRateMode FileRateMode { get; set; }
    public int FixedFileRate { get; set; } = 48000;
    public bool LoopInputWav { get; set; } = true;

    // --- 物理标定与参考基准（连接数字域 dBFS 与真实模拟电压 Vrms / dBV / dBu / dBm / dB SPL 的桥梁）---
    // 物理换算示例：
    //   设输入满量程标定 FullScaleVoltageVrms = 2.0 Vrms（0 dBFS = 2.0 Vrms），
    //   实测正弦电平为 -6.02 dBFS，则输入端模拟电压 V_in = 2.0 × 10^(-6.02/20) ≈ 1.0 Vrms（0 dBV）。
    //   若输出满量程 OutputFullScaleVoltageVrms 与输入不同（例如 DAC 满幅 4 Vrms，ADC 满幅 2 Vrms），
    //   则真实物理电压增益必须同时计入两端标定：
    //     Gain_dB = L_in_dBFS - L_out_dBFS + 20 · log10(FullScaleVoltageVrms / OutputFullScaleVoltageVrms)。
    /// <summary>输入端满量程正弦有效值电压标定（0 dBFS = V_IN_FS_RMS）。</summary>
    public double FullScaleVoltageVrms { get; set; } = 2.0;

    /// <summary>输出端满量程正弦有效值电压标定（0 dBFS = V_OUT_FS_RMS）。</summary>
    public double OutputFullScaleVoltageVrms { get; set; } = 2.0;

    /// <summary>dBr 相对电平参考值（dBFS，由 Signal Path "Set dBr" 标定）。</summary>
    // 完整模拟/数字参考库（dBr A/B、dBm/Watts 负载电阻、SPL1/SPL2 校准等）；详见 SignalReferenceSettings.cs。
    public SignalReferenceSettings? References { get; set; }
    // 兼容快捷字段：dBr A / dBr B 零点（dBFS）、dBm 默认负载电阻（Ω，P = Vrms²/R）、Ch2 麦克风灵敏度（mV/Pa）。
    public double DbrReferenceDbfs { get; set; } = 0.0;
    public double DbrBReferenceDbfs { get; set; } = 0.0;
    public double DbmLoadOhms { get; set; } = 600;
    public double? Channel2MicSensitivityMvPerPa { get; set; }

    /// <summary>输入通道 Ch1/Ch2 灵敏度微调偏置（dB，对齐 APx500 Input Channel Gain）。</summary>
    // 输入微调增益（单位 dB）：作用于输入样本前按线性倍数 10^(GainDb / 20) 缩放该路波形，
    // 常用于补偿外部衰减器或前置放大器的固定增益，直接改变该路后续所有幅度读数。
    public double InputCh1GainDb { get; set; } = 0.0;
    public double InputCh2GainDb { get; set; } = 0.0;

    /// <summary>被测件标称延迟（秒，对齐 APx500 Device Under Test Delay）。</summary>
    public double DutDelaySeconds { get; set; } = 0.0;

    [JsonIgnore] public VirtualDutConfig VirtualDut { get; set; } = new();
}

/// <summary>虚拟被测件（DUT）物理仿真模型参数。</summary>
// 内置软件被测件（用于无硬件时的教学与回归验证）：可精确注入已知的增益、声道不平衡、采样点延迟、
// 二次/三次非线性谐波失真（%）、宽带白噪底（dBFS）以及带通滚降，生成完全可复现的标准测试响应。
public sealed class VirtualDutConfig
{
    public VirtualDutConfig Snapshot() => (VirtualDutConfig)MemberwiseClone();
    // GainDb：主通道增益（dB）；Channel2GainOffsetDb：Ch2 相对 Ch1 的电平偏差（dB）；
    // Channel2DelaySamples：Ch2 相对 Ch1 的额外延迟（单位 samples，物理时间 τ = Channel2DelaySamples / Fs 秒）。
    public double GainDb { get; set; } = 0.0;
    public double Channel2GainOffsetDb { get; set; } = -0.15;
    public double Channel2DelaySamples { get; set; } = 0.0;
    // 非线性失真与噪声参数：二次/三次谐波系数（%）、底噪（dBFS）、高低通截止频率（Hz）及带宽滤波总开关。
    public double SecondHarmonicPercent { get; set; } = 0.015;
    public double ThirdHarmonicPercent { get; set; } = 0.008;
    public double NoiseFloorDbfs { get; set; } = -105.0;
    public double HighPassCutoffHz { get; set; } = 15.0;
    public double LowPassCutoffHz { get; set; } = 18000.0;
    public bool EnableBandwidthFilter { get; set; } = true;
}

/// <summary>信号发生器实时参数配置。</summary>
// 描述发给被测件（DUT）的激励波形：改变本配置会即时影响 SignalGenerator 生成的下一批音频样本。
public sealed class GeneratorConfig
{
    // IsEnabled：发生器主输出开关；AutoOn：序列/扫频任务启动时是否自动打开输出、结束后恢复。
    public bool IsEnabled { get; set; } = true;
    public bool AutoOn { get; set; } = true;
    public GeneratorWaveform Waveform { get; set; } = GeneratorWaveform.Sine;
    // 主音与次音频率（单位 Hz；次音用于双音/互调等波形）。
    public double FrequencyHz { get; set; } = 1000.0;
    public double SecondaryFrequencyHz { get; set; } = 7000.0;
    // 电平与直流偏置（注意两者物理量纲的区别！）：
    // - LevelDbfs / Channel2LevelDbfs：交流激励电平（单位 dBFS，0 dBFS 对应满幅正弦峰值 1.0，默认 -6.0 dBFS ≈ 0.501 峰值）；
    // - DcOffsetFs / Channel2DcOffsetFs：叠加的直流偏置（单位线性满量程比例 FS，范围 [-1, +1]；
    //   当 LinkChannelLevels 为 true 或 Channel2DcOffsetFs 为 null 时，Ch2 自动沿用 Ch1 的直流偏置）。
    public double LevelDbfs { get; set; } = -6.0;
    public double DcOffsetFs { get; set; } = 0.0;
    public double? Channel2DcOffsetFs { get; set; }
    public bool EnableDither { get; set; }
    public bool LinkChannelLevels { get; set; } = true;
    public double Channel2LevelDbfs { get; set; } = -6.0;
    // 双音路由模式（Sum 叠加 / Split 分道）、次音相对主音电平比（dB）以及 Ch2 相对 Ch1 的相位偏置（单位 deg）。
    public DualToneRoutingMode DualToneMode { get; set; } = DualToneRoutingMode.Sum;
    public double DualToneSecondaryRatioDb { get; set; } = 0.0;
    public double Channel2PhaseOffsetDeg { get; set; } = 0.0;
    public bool Channel1Enabled { get; set; } = true;
    public bool Channel2Enabled { get; set; } = true;
    public bool InvertChannel2 { get; set; }
    // 文件回放波形参数：WAV 路径、是否循环、播放遍数、起始样本偏移（WaveformStartSample，单位源文件 samples）。
    public string? PlaybackWavFilePath { get; set; }
    public bool LoopPlaybackWav { get; set; } = true;
    public int WaveformPlayCount { get; set; } = 1;
    public long WaveformStartSample { get; set; }
    public GeneratorWaveSettings WaveSettings { get; set; } = new();
    public SineBurstSettings Burst { get; set; } = new();

    // 实际生效的 Ch2 输出电平（单位 dBFS）：开启声道联动时强制等于 Ch1 的 LevelDbfs，解除联动才取 Channel2LevelDbfs。
    public double EffectiveChannel2LevelDbfs => LinkChannelLevels ? LevelDbfs : Channel2LevelDbfs;

    // 克隆独立配置副本：供步进扫频或序列步骤在运行期间临时改频/改电平，测量结束或中止时无损恢复用户原设置。
    public GeneratorConfig Clone() => new()
    {
        IsEnabled = IsEnabled,
        AutoOn = AutoOn,
        Waveform = Waveform,
        FrequencyHz = FrequencyHz,
        SecondaryFrequencyHz = SecondaryFrequencyHz,
        LevelDbfs = LevelDbfs,
        DcOffsetFs = DcOffsetFs,
        Channel2DcOffsetFs = Channel2DcOffsetFs,
        EnableDither = EnableDither,
        LinkChannelLevels = LinkChannelLevels,
        Channel2LevelDbfs = Channel2LevelDbfs,
        DualToneMode = DualToneMode,
        DualToneSecondaryRatioDb = DualToneSecondaryRatioDb,
        Channel2PhaseOffsetDeg = Channel2PhaseOffsetDeg,
        Channel1Enabled = Channel1Enabled,
        Channel2Enabled = Channel2Enabled,
        InvertChannel2 = InvertChannel2,
        PlaybackWavFilePath = PlaybackWavFilePath,
        LoopPlaybackWav = LoopPlaybackWav,
        WaveformPlayCount = WaveformPlayCount,
        WaveformStartSample = WaveformStartSample,
        WaveSettings = WaveSettings,
        Burst = Burst
    };
}

/// <summary>Bench Mode 分析仪滤波、计权、陷波调谐、带通选择性、IMD 模式、THD 参考与稳定判定配置。</summary>
// 初学者核心认知：音频测量结果绝对离不开“测量带宽与计权前提”！
// 面对完全相同的一段 PCM 样本，选择“20 Hz~20 kHz Flat”与“20 Hz~20 kHz A-Weighting”或“不限低通”，
// 算出的 RMS 底噪与 THD+N 读数可能相差 10 dB 以上。本类正是完整定义分析仪前端滤波器组的契约。
public sealed class AnalyzerFilterConfig
{
    public AnalyzerFilterConfig Clone() => (AnalyzerFilterConfig)MemberwiseClone();

    // --- 带限高通/低通滤波与逐通道开关（截止频率单位 Hz）---
    // 默认 20 Hz (4阶 Butterworth HP) ~ 20 kHz (8阶 Butterworth LP) 构成经典人耳音频测量带宽。
    public double HighPassHz { get; set; } = 20.0;
    public HighPassFilterType HighPassType { get; set; } = HighPassFilterType.Butterworth4;
    public bool Ch1HighPassEnabled { get; set; } = true;
    public bool Ch2HighPassEnabled { get; set; } = true;
    public bool Ch1LowPassEnabled { get; set; } = true;
    public bool Ch2LowPassEnabled { get; set; } = true;
    public bool Ch1WeightingEnabled { get; set; } = true;
    public bool Ch2WeightingEnabled { get; set; } = true;
    // DFD 互调差频检测低通截止频率（Hz）与实时 IMD 计算开关。
    public double DfdMeterLowPassHz { get; set; } = 2000.0;
    public bool EnableRealtimeImd { get; set; } = true;
    public SweepSettlingConfig? DetailedSettling { get; set; }
    public double LowPassHz { get; set; } = 20000.0;
    public LowPassFilterType LowPassType { get; set; } = LowPassFilterType.Butterworth8;

    // 主信号路径计权（Weighting，影响总 RMS 电平）与失真残余路径计权（ResidualWeighting，影响 THD+N 残余 RMS）。
    public AnalyzerWeighting Weighting { get; set; } = AnalyzerWeighting.Flat;
    public AnalyzerWeighting ResidualWeighting { get; set; } = AnalyzerWeighting.Flat;
    public LevelDisplayUnit LevelUnit { get; set; } = LevelDisplayUnit.Dbfs;

    // --- 陷波器（THD+N 基波抑制）与窄带带通滤波器（Bandpass Level）调谐参数 ---
    // NotchTuningMode 控制陷波中心跟踪发生器、跟踪实测频率还是锁定在 FixedNotchFrequencyHz（Hz）；
    // Bandpass* 控制窄带带通滤波器的跟踪方式、中心频率（Hz）、Q 值或分数倍频程选择性（如 1/3 oct）。
    public NotchTuningMode NotchTuningMode { get; set; } = NotchTuningMode.Generator;
    public double FixedNotchFrequencyHz { get; set; } = 1000.0;
    public NotchTuningMode BandpassTuneMode { get; set; } = NotchTuningMode.Generator;
    public double BandpassCenterHz { get; set; } = 0.0;
    public double BandpassQ { get; set; } = 10.0;
    public BandpassSelectivity BandpassSelectivity { get; set; } = BandpassSelectivity.ThirdOctave;

    // --- 失真算法标准与口径 ---
    public ImdMeasurementStandard ImdStandard { get; set; } = ImdMeasurementStandard.Auto;
    public ImdMeasurementMode ImdMode { get; set; } = ImdMeasurementMode.D23;
    public ThdReferenceMode ThdReference { get; set; } = ThdReferenceMode.TotalRmsIec;

    // --- 实时仪表读数稳定判定（容差单位为 dB，连续点数为 SettlingPoints）---
    public SettlingAlgorithm SettlingMode { get; set; } = SettlingAlgorithm.Flat;
    public double SettlingToleranceDb { get; set; } = 0.05;
    public int SettlingPoints { get; set; } = 5;
    public AnalyzerReferenceChannel ReferenceChannel { get; set; } = AnalyzerReferenceChannel.None;
}

/// <summary>
/// 双通道实时音频采样块。
/// <paramref name="HasIndependentDualChannels"/> 明确标识左右声道是否来自真正独立的双路物理输入
/// （单声道 WAV 复制或 ASIO 同一物理输入映射到两路时为 false，阻止误用为双通道 FRF 参考）。
/// </summary>
// 硬件驱动回调或离线文件流向内核交付数据的最小传输单元（数据契约）：
// - Left / Right：本块 Ch1 / Ch2 的归一化线性样本数组（满幅 ±1.0，长度即块长 N_block）；
// - SampleRate：本块实际采样率 Fs（Hz），物理时长 = Left.Length / Fs 秒。
//   注意：所有时间推进必须按采样时钟累计样本数（Δt = 1/Fs），绝不能用系统墙钟或 UI 刷新率估算！
// - ReferenceLeft：可选的逐样本时间对齐的发生器同步参考波形（用于精确相位与传递函数测量）；
// - HasIndependentDualChannels：双通道独立性安全卫士（false 时禁止拿 Ch1/Ch2 算通道间相位或双通道 FRF）；
// - FileStartOffsets / GeneratorTriggerOffsets：本块内部出现的 WAV 文件首帧或发生器触发事件偏移索引（单位 samples）；
// - ExactPcm / DigitalPattern：标识是否来自精确整数 PCM 及期望数字码型（供位深与 BER 误码检测）；
// - StartsAsioOneShot / AsioRoundTripLatency / WasapiOneShotLatencyFrames：一次性回环/Chirp 采集的往返延迟元数据（samples）。
public sealed record StereoAudioBlock(
    double[] Left,
    double[] Right,
    int SampleRate,
    DateTime TimestampUtc,
    double[]? ReferenceLeft = null,
    bool HasIndependentDualChannels = true,
    int[]? FileStartOffsets = null,
    bool ExactPcm = false,
    DigitalPatternReference? DigitalPattern = null,
    bool StartsAsioOneShot = false,
    int? AsioRoundTripLatency = null,
    int[]? GeneratorTriggerOffsets = null,
    double? WasapiOneShotLatencyFrames = null)
{
    /// <summary>多通道采集样本（按逻辑映射顺序 Ch1..ChN；立体声后端可省略以沿用 Left/Right）。</summary>
    public double[][]? Channels { get; init; }
    /// <summary>每个逻辑输入通道的有效位深（与 <see cref="Channels"/> 同序）。</summary>
    public int[]? InputBitDepths { get; init; }
    public int ChannelCount => Channels?.Length ?? (HasIndependentDualChannels ? 2 : 1);
}

// 数字位测试的期望码型参考：Depth 为有效位数（bit），Constant = true 表示待比对的是固定不变的常量码字。
public sealed record DigitalPatternReference(double[]? Left, double[]? Right, int Depth, bool Constant);
// 数字位深仪表的统计口径：ActiveBits（统计发生跳变的活跃位）vs DataBits（统计最高非零有效数据位）。
public enum DigitalBitsMode { ActiveBits, DataBits }

/// <summary>带单调样本序号与独立通道元数据的环形缓冲快照。</summary>
// 为什么不直接把 StereoAudioBlock 丢给界面或 FFT？
// 因为驱动单次回调块通常只有 256~1024 点，而一次 16384 点 FFT 需要连续拼接十几块历史样本！
// AudioCaptureSnapshot 就是从环形缓冲里原子切出的一段连续历史窗口：
// - Left / Right / SyncReference：长度 N 的连续时域样本数组（及可选的逐样本同步参考）；
// - EndSampleIndex：本快照最后一个样本在当前采集会话中的“单调递增绝对样本坐标”（单位 samples），
//   因而窗口覆盖区间为 [EndSampleIndex - N, EndSampleIndex)；
//   扫频与判稳正是靠比对 EndSampleIndex，确保自己读到的是切换频率之后的新样本，而不是上一频点的旧残留！
// - SampleRate：实际采样率 Fs（Hz）；IsEngineRunning：采集引擎运行态；HasDualChannel：是否具备真双通道；
// - RealtimeReading / BenchReading / PanelReading / DigitalReading：随音频流同步产出的最新实时仪表读数；
// - GeneratorFileStarts：已换算为会话绝对样本坐标的文件回放首帧位置数组，可直接与快照起止区间比较对齐。
public sealed record AudioCaptureSnapshot(
    double[] Left,
    double[] Right,
    double[]? SyncReference,
    long EndSampleIndex,
    int SampleRate,
    bool IsEngineRunning,
    bool HasDualChannel = true,
    ApxRealtimeReading? RealtimeReading = null,
    Dsp.StreamingBenchReading? BenchReading = null,
    long[]? GeneratorFileStarts = null,
    Dsp.DigitalWordReading? DigitalReading = null)
{
    public Dsp.StreamingBenchReading? PanelReading { get; init; }
    /// <summary>多通道输入快照（大于 2 路时包含 Ch1..ChN；Ch1/Ch2 与 Left/Right 一致）。</summary>
    public double[][]? Channels { get; init; }
}

/// <summary>Continuous AP reading with its own acquisition timestamp; never an output-clock reference.</summary>
// 连续流式相位/仪表读数封装：自带独立的采集结束样本坐标 EndSampleIndex、Fs 与仪表刷新率 ReadingRateHz（Hz）。
public sealed record ApxRealtimeReading(Dsp.ApxPhaseReading Values, long EndSampleIndex, int SampleRate, double ReadingRateHz);

/// <summary>单通道 Level &amp; Gain 测量结果。</summary>
// 单次测量同时产出多种物理标度，避免界面切换单位时重复跑 DSP 或靠正弦假设反推峰值：
// - RmsDbfs：有效值电平（dBFS，20·log10(√2 · RMS_linear)）；
// - RmsVrms：结合输入满量程标定换算后的有效值电压（Vrms）；
// - PeakDbfs：滤波后的瞬时峰值电平（dBFS，20·log10(max|x[n]|)）；
// - GainDb：通道物理电压增益（dB，已计入输入/输出满量程电压比）；
// - MeasuredFrequencyHz：实测主信号频率（Hz）；
// - IsClipping：原始输入样本是否触及数字满幅削波门限（接近 ±1.0）；
// - DcLevelFs：直流分量（有符号线性满量程比例 FS，即样本算术均值）；
// - CrestFactorDb：峰均比 = 20·log10(Peak / RMS)（dB，纯正弦波理论值为 20·log10(√2) ≈ +3.0103 dB）；
// - RawPeakDbfs：滤波与去直流之前的原始采样峰值（dBFS），用于捕捉“含直流偏置导致的真实 ADC 削波”。
public sealed record ChannelLevelResult(
    double RmsDbfs,
    double RmsVrms,
    double PeakDbfs,
    double GainDb,
    double MeasuredFrequencyHz,
    bool IsClipping,
    double DcLevelFs = 0.0,
    double CrestFactorDb = 0.0,
    double RawPeakDbfs = -180.0);

/// <summary>双通道 Level &amp; Gain 测量结果。</summary>
// - InterChannelPhaseDeg：Ch2 相对 Ch1 的相位差（单位 deg，滞后为负）；
// - ChannelGainDeltaDb：声道电平平衡差 Ch2 - Ch1（单位 dB）。
public sealed record LevelAndGainResult(
    ChannelLevelResult Ch1,
    ChannelLevelResult Ch2,
    double InterChannelPhaseDeg,
    double ChannelGainDeltaDb);

/// <summary>单次谐波分量条目（H2~H20，受测量带宽限制）。</summary>
// - Order：谐波阶次 k（k = 2 为二次谐波 2·f0，k = 3 为三次谐波 3·f0，...）；
// - FrequencyHz：该谐波实际频率 k·f0（Hz）；
// - LevelDbfs：该谐波绝对电平（dBFS）；
// - RelativeToFundamentalDb：相对基波的抑制比（dBc，如 -95 dBc 表示比基波低 95 dB）。
public sealed record HarmonicComponent(
    int Order,
    double FrequencyHz,
    double LevelDbfs,
    double RelativeToFundamentalDb);

/// <summary>单通道 THD+N 测量结果。</summary>
// 概念区分（初学者必读）：
//   - THD+N（总谐波失真 + 噪声）：通过陷波滤除基波后，测量带宽内剩余的全部能量（谐波 + 宽带噪声 + 哼声）；
//   - Pure THD（纯谐波失真）：仅累加整数倍谐波 H2..Hn 的功率和，不含宽带本底噪声；
//   - SINAD（信纳比）：总信号功率与残余（噪声+失真）功率之比（单位 dB），在 IEC 口径下 SINAD ≈ -ThdNRatioDb。
// 物理单位：FundamentalFrequencyHz [Hz]、*Dbfs [dBFS]、*Percent [%]、*Db [dB]；
// 当信号过弱或无有效基波时，HasValidSignal = false 且 InvalidReason 给出具体原因。
public sealed record ThdNChannelResult(
    double FundamentalFrequencyHz,
    double FundamentalLevelDbfs,
    double ThdNRatioPercent,
    double ThdNRatioDb,
    double SinadDb,
    double ThdRatioPercent,
    double ThdRatioDb,
    double NoiseFloorDbfs,
    IReadOnlyList<HarmonicComponent> Harmonics,
    bool HasValidSignal = true,
    string? InvalidReason = null,
    double ThdNLevelDbfs = double.NaN);

/// <summary>双通道 THD+N 测量结果。</summary>
// 明确附带本次测量实际生效的分析带宽下限/上限（Hz），因为 THD+N 数值强依赖带宽。
public sealed record ThdNResult(
    ThdNChannelResult Ch1,
    ThdNChannelResult Ch2,
    double AnalysisBandwidthLowHz,
    double AnalysisBandwidthHighHz);

/// <summary>单通道互调失真（IMD）测量结果。</summary>
public sealed record ImdChannelResult(
    bool HasValidSignal,
    string StandardName,
    double ImdRatioPercent,
    double ImdRatioDb,
    string? InvalidReason = null);

/// <summary>双通道互调失真测量结果。</summary>
public sealed record ImdResult(ImdChannelResult Ch1, ImdChannelResult Ch2);

/// <summary>窄带带通电平双通道测量结果。</summary>
public sealed record BandpassLevelResult(
    double CenterFrequencyHz,
    double Ch1LevelDbfs,
    double Ch2LevelDbfs)
{
    public double Ch2CenterFrequencyHz { get; init; } = CenterFrequencyHz;
}

/// <summary>Bench Mode 读数稳定判定状态。</summary>
public sealed record SettlingStatus(
    bool IsSettled,
    int StableFrameCount,
    double LastDeltaDb,
    string Label);

/// <summary>Bench Mode 单帧综合仪表快照。</summary>
// 把同一次更新中的电平、失真和已启用的可选仪表一起交付。扫频记录某一点时，可直接取这组对应读数。
public sealed record BenchMeterSnapshot(
    LevelAndGainResult LevelAndGain,
    ThdNResult ThdPlusN,
    double WeightedCh1RmsDbfs,
    double WeightedCh2RmsDbfs,
    BandpassLevelResult? BandpassLevel = null,
    ImdResult? Imd = null)
{
    public (double Ch1, double Ch2)? PanelPhaseDegrees { get; init; }
}

/// <summary>FFT 派生分析结果。</summary>
// 基于 FFT 单边功率谱进一步积分统计得到的宽带/杂散指标：
// - IntegratedBandPowerDbfs：指定频段内功率总和（dBFS，需除以窗函数的噪声功率增益 S2 / ENBW 校正）；
// - NoiseDensityDbfsPerSqrtHz：归一化到 1 Hz 带宽的噪声幅度谱密度（单位 dBFS/√Hz，不随 FFT 长度 N 变化！）；
// - PeakToAverageDb：频谱峰均比（dB）；
// - SfdrDbc：无杂散动态范围（Spurious-Free Dynamic Range，主信号峰与次高寄生/谐波峰之差，单位 dBc）。
public sealed record FftDerivedMetrics(
    double IntegratedBandPowerDbfs,
    double NoiseDensityDbfsPerSqrtHz,
    double PeakToAverageDb,
    double SfdrDbc);

/// <summary>FFT 叠加对比参考曲线数据集。</summary>
public sealed record FftTraceDataset(
    string Label,
    double[] FrequenciesHz,
    double[] MagnitudeDbfs,
    string ColorHex);

/// <summary>Measurement Recorder 多指标时间序列采样点（携带指标类型以杜绝混单位；无效样本严格用 NaN 表示）。</summary>
// - ElapsedSeconds：相对本轮录制起点的物理时间（单位 s）；
// - Ch1Value / Ch2Value：当前主指标读数（具体物理单位由 MetricKind 决定，绝不隐式混用）；
// - RunIndex：追加（Append）模式下的录制轮次编号（从 1 开始）；
// - MetricsCh1 / MetricsCh2：在 MultiAll 全指标模式下同步存档的各路全量仪表数值数组。
public sealed record RecorderSamplePoint(
    double ElapsedSeconds,
    double Ch1Value,
    double Ch2Value,
    double Ch1ThdNDb = double.NaN,
    double Ch1FrequencyHz = double.NaN,
    int RunIndex = 1,
    bool IsCh1Valid = true,
    bool IsCh2Valid = true,
    RecorderMetricKind MetricKind = RecorderMetricKind.RmsLevelDbfs,
    double[]? MetricsCh1 = null, double[]? MetricsCh2 = null);

/// <summary>FFT 频谱峰值标注点。</summary>
public sealed record SpectrumPeakMarker(
    double FrequencyHz,
    double MagnitudeDbfs,
    string Label);

/// <summary>Signal Analyzer（FFT 频谱分析）单帧结果。</summary>
// - FrequenciesHz：单边频谱横轴 f_k = k · Fs / N（k = 0 .. N/2，单位 Hz）；
// - Ch1MagnitudeDbfs / Ch2MagnitudeDbfs：各频格幅度（dBFS，已按窗相干增益 CG 标定单频幅度，并对非 DC/Nyquist 频格做单边谱 ×2 能量补偿）；
// - FftSize（N）、SampleRate（Fs）、WindowType、FrequencyResolutionHz（Δf = Fs / N，单位 Hz/bin）。
//   初学者注意：更换窗函数会改变频谱泄漏和等效噪声带宽 ENBW（= S2 / CG²），但不会改变频格间距 Δf = Fs / N！
public sealed record SpectrumAnalysisResult(
    double[] FrequenciesHz,
    double[] Ch1MagnitudeDbfs,
    double[] Ch2MagnitudeDbfs,
    IReadOnlyList<SpectrumPeakMarker> TopPeaksCh1,
    int FftSize,
    int SampleRate,
    FftWindowType WindowType,
    double FrequencyResolutionHz,
    FftDerivedMetrics? DerivedCh1 = null)
{
    // 未经 dB 显示下限截断的线性相干峰值幅度平方（|A_k|^2）：
    // 为什么不能直接从 Ch1MagnitudeDbfs 反向 10^(dB/10) 做频段功率积分？
    // 因为显示曲线通常会把极小值钳位在 -180 dBFS 或 -200 dBFS，若拿截断后的 dB 做积分会引入人工假噪底！
    public double[] Ch1PeakPower { get; init; } = [];
    public double[] Ch2PeakPower { get; init; } = [];
    /// <summary>Bench FFT channels in mapping order, starting at Ch3.</summary>
    public SpectrumChannel[] AdditionalChannels { get; init; } = [];
}

public sealed record SpectrumChannel(double[] MagnitudeDbfs, double[] PeakPower);

/// <summary>
/// Stepped Sweep / Continuous Sweep / Acoustic Response / Transfer Function 通用测点模型。
/// <para>
/// - <see cref="IsValid"/> 为 false 时（如 FRF 无激励频段），图表在此处断线留空、CSV 标 N/A；
/// - <see cref="ActualGeneratorLevelDbfs"/>、<see cref="RegulationStatus"/> 与 <see cref="RegulationErrorDb"/> 精确记录逐点闭环调节的实际状态。
/// </para>
/// </summary>
[JsonNumberHandling(JsonNumberHandling.AllowNamedFloatingPointLiterals)]
// 所有扫频与传递函数结果共用的“单测点数据契约”：
// - FrequencyHz [Hz] 与 XValue [随 AxisType 为 Hz / dBFS / deg / FS]：测点坐标；
// - Ch1/Ch2LevelDbfs [dBFS]、Ch1/Ch2GainDb [dB]、Ch1/Ch2RelativeDb [相对参考频点的 dB]；
// - Ch1/Ch2PhaseDeg / MeasuredPhaseDeg [deg，滞后为负，无有效参考时为 null]；
// - Ch1/Ch2ThdNPercent [%] / Ch1/Ch2ThdNDb [dB]：该测点附带的失真读数（未测时为 NaN）；
// - Coherence：传递函数相干度 γ² ∈ [0, 1]（越接近 1 表示线性因果相关性越强，null 表示非 FRF 测量）；
// - IsValid：该测点是否有效（如 FRF 参考能量不足或步进扫频低于 MinValidSignalDbfs 时置 false）；
// - ActualGeneratorLevelDbfs / RegulationStatus / RegulationErrorDb：逐点闭环电平调节的实际激励与达标误差（dB）。
public sealed record FrequencyResponsePoint(
    double FrequencyHz,
    double Ch1LevelDbfs,
    double Ch2LevelDbfs,
    double Ch1GainDb,
    double Ch2GainDb,
    double Ch1RelativeDb,
    double Ch2RelativeDb,
    double? Ch1PhaseDeg,
    double? Ch2PhaseDeg,
    double? MeasuredPhaseDeg = null,
    double XValue = 0.0,
    double Ch1ThdNPercent = double.NaN,
    double Ch1ThdNDb = double.NaN,
    double? Coherence = null,
    bool IsValid = true,
    double ActualGeneratorLevelDbfs = double.NaN,
    RegulationOutcome RegulationStatus = RegulationOutcome.NotRequested,
    double RegulationErrorDb = 0.0,
    double Ch2ThdNPercent = double.NaN,
    double Ch2ThdNDb = double.NaN,
    double ExcitationToneDbfs = double.NaN,
    [property: JsonIgnore] BenchMeterSnapshot? MeterReading = null,
    double? InputRateHz = null, double? Ch1ErrorRate = null, double? Ch2ErrorRate = null)
{
    // 同一个扫点上保留记录分析的线性读数。工程文件已保存最终曲线，无须重复保存工作表。
    [JsonIgnore] public Dsp.SequenceToneReading? LeftWorksheet { get; init; }
    [JsonIgnore] public Dsp.SequenceToneReading? RightWorksheet { get; init; }
}

/// <summary>嵌套扫频单条子曲线数据集。</summary>
public sealed record SweepSeriesDataset(
    string Label,
    IReadOnlyList<FrequencyResponsePoint> Points,
    string ColorHex);

/// <summary>Stepped Sweep 扩展配置（含独立输入/输出物理电压标定与逐点调节策略）。</summary>
// 步进扫频实验的完整“脚本参数包”：依次规定
//   (1) 扫什么自变量（AxisType / SpacingMode / 起止值 / CustomPoints）；
//   (2) 每个点发波后怎么等稳、用哪种仪表读数（Settling / PreSweepDelayMs / ReadingWindowMs / StepTimeoutMs）；
//   (3) 如何归一化、算增益与相位（ReferenceFrequencyHz / Input & Output FullScale Vrms / PhaseReferenceMode）；
//   (4) 是否开启逐点闭环调节（EnableTargetRegulation）或双层嵌套扫频（EnableNestedSweep）。
public sealed class FrequencySweepConfig
{
    // 主轴自变量类型、步进分布规则（对数/线性/自定义/R10~R80）及默认纵轴显示指标。
    public SweepAxisType AxisType { get; set; } = SweepAxisType.Frequency;
    public SweepSpacingMode SpacingMode { get; set; } = SweepSpacingMode.Logarithmic;
    public SweepYMetric YMetric { get; set; } = SweepYMetric.RelativeDb;

    // 各主轴类型对应的起止范围：频率 [Hz]、电平 [dBFS]（配合固定测试音 Hz）、直流偏置 [FS]、相位 [deg]。
    public double StartFrequencyHz { get; set; } = 20.0;
    public double StopFrequencyHz { get; set; } = 20000.0;
    public double StartLevelDbfs { get; set; } = -60.0;
    public double StopLevelDbfs { get; set; } = -3.0;
    public double FixedFrequencyForLevelSweepHz { get; set; } = 1000.0;
    public double StartOffsetFs { get; set; } = -0.2;
    public double StopOffsetFs { get; set; } = 0.2;
    public double StartPhaseDeg { get; set; } = -180;
    public double StopPhaseDeg { get; set; } = 180;
    public SweepToneSource ToneSource { get; set; }
    public double CompanionToneHz { get; set; } = 7000;
    public double DualToneRatioDb { get; set; }

    // 测点数与时序控制（时间字段单位均为 ms）：
    // - PreSweepDelayMs：整轮扫频开始前的预等待；SettlingTimeMs / Settling：每步切换后的判稳参数；
    // - ReadingWindowMs：每点取样积分窗；PointIntervalMs：步间最小间隔。
    public int PointCount { get; set; } = 31;
    public double SweepLevelDbfs { get; set; } = -6.0;
    public int PreSweepDelayMs { get; set; } = 0;
    public int SettlingTimeMs { get; set; } = 50;
    public SweepSettlingConfig Settling { get; set; } = new();
    // Bench 每种仪表各有判稳参数。旧项目及单独调用扫频 API 时仍可只给 Settling。
    public Dictionary<BenchMeterKind, SweepSettlingConfig>? MeterSettling { get; set; }
    // 缺省或旧项目跟随第一声道。取消 Track First 才写入第二声道的一整份快照。
    public Dictionary<BenchMeterKind, SweepSettlingConfig>? SecondChannelSettling { get; set; }
    public double SettlingReadingTimeoutSeconds { get; set; } = 4;
    public bool CaptureBenchMeters { get; set; }
    [JsonIgnore] public bool CaptureSequenceWorksheet { get; set; }
    public bool UseClockedBandpass { get; set; }
    public bool SettleBandpassLevel { get; set; }
    public bool UseApxRealtimeReadings { get; set; }
    public int ReadingWindowMs { get; set; }
    public int PointIntervalMs { get; set; }

    // 外部源跟踪与频响平坦度（Deviation）/ 线性度（Linearity）统计区间参数（Hz / dBFS）。
    public InputChannelSelection TrackingChannel { get; set; } = InputChannelSelection.Channel1;
    public bool UseExternalFrequency { get; set; }
    public SweepYMetric? SecondaryMetric { get; set; }
    public double ReferenceFrequencyHz { get; set; } = 1000.0;
    public decimal DeviationMinHz { get; set; } = 20;
    public decimal DeviationMaxHz { get; set; } = 20000;
    public decimal LinearityReferenceDbfs { get; set; }
    public decimal RelativeMinHz { get; set; } = 20;
    public decimal RelativeMaxHz { get; set; } = 20000;
    public bool CenterRelativeInLimits { get; set; }
    public bool CenterLinearityInLimits { get; set; }
    public decimal LinearityMinDbfs { get; set; } = -120;
    public decimal LinearityMaxDbfs { get; set; }

    // 相位参考模式、有效信号最低门限（低于 MinValidSignalDbfs 判无效点）及单步判稳最长超时（ms）。
    public SweepPhaseReferenceMode PhaseReferenceMode { get; set; } = SweepPhaseReferenceMode.Auto;
    public double MinValidSignalDbfs { get; set; } = -100.0;
    public int StepTimeoutMs { get; set; } = 2500;

    /// <summary>扫频内嵌 THD+N 分析共用的分析仪带宽与计权设置（null 表示默认 20Hz–20kHz Flat）。</summary>
    public AnalyzerFilterConfig? AnalyzerFilter { get; set; }

    /// <summary>输入与输出满量程电压标定（用于统一物理电压增益 Gain = dBFS_in − dBFS_out + 20·log10(V_in / V_out)）。</summary>
    public double InputFullScaleVoltageVrms { get; set; } = 2.0;
    public double OutputFullScaleVoltageVrms { get; set; } = 2.0;

    // 自定义主轴测点数组（单位随 AxisType 解释，常由 ProjectFileService.ParseCustomSweepPoints 解析填入）。
    public double[]? CustomPoints { get; set; }

    /// <summary>逐点闭环电平调节配置与未达标处理策略。</summary>
    // 闭环调节逻辑：在每个频率点上自动调整发生器电平（限制在 [RegulationMinGeneratorDbfs, RegulationMaxGeneratorDbfs]），
    // 使被测输入电平逼近 TargetRegulatedLevelDbfs（误差 <= RegulationToleranceDb），或使 THD+N 逼近目标百分比。
    public bool EnableTargetRegulation { get; set; }
    public double TargetRegulatedLevelDbfs { get; set; } = -10.0;
    public double? TargetRegulatedThdnPercent { get; set; }
    public int? RegulationSearchSteps { get; set; }
    public double RegulationToleranceDb { get; set; } = 0.15;
    public double RegulationMaxGeneratorDbfs { get; set; } = -0.5;
    public double RegulationMinGeneratorDbfs { get; set; } = -90.0;
    public bool AbortOnRegulationFailure { get; set; }

    // 外层嵌套扫频参数（合法副轴组合见 SweepNesting.cs）：
    // CopyForNestedPass() 为外层每一档克隆一份内层参数，避免改写调用者的主配置。
    public bool EnableNestedSweep { get; set; }
    public BenchSweepSource SecondarySource { get; set; } = BenchSweepSource.GeneratorLevel;
    public double[]? SecondaryValues { get; set; }
    internal FrequencySweepConfig CopyForNestedPass() => (FrequencySweepConfig)MemberwiseClone();
    public double[] NestedLevelsDbfs { get; set; } = [-24.0, -12.0, -3.0];
}

/// <summary>Frequency Response / Stepped Sweep 汇总报告。</summary>
[JsonNumberHandling(JsonNumberHandling.AllowNamedFloatingPointLiterals)]
public sealed record FrequencyResponseSummary(
    IReadOnlyList<FrequencyResponsePoint> Points,
    double MinDeviationDb,
    double MaxDeviationDb,
    double FlatnessSpanDb,
    double? LowMinus3DbHz,
    double? HighMinus3DbHz,
    SweepPhaseReferenceMode EffectivePhaseReference = SweepPhaseReferenceMode.None,
    string PhaseReferenceDescription = "Phase N/A (No Sync Reference)",
    IReadOnlyList<SweepSeriesDataset>? NestedSeries = null,
    int RegulationUnmetCount = 0);

public sealed record CapturedSweep(string Label, DateTime TimeUtc, FrequencySweepConfig Settings, FrequencyResponseSummary Results)
{
    // 保存明确标志供后续识别来源，兼容旧工程只在标签中写下 Sequence Chirp 的记录。
    public bool IsSequenceResponse { get; init; }
    [JsonIgnore] public bool FromSequence => IsSequenceResponse || Label?.Contains(" · Sequence chirp · ", StringComparison.Ordinal) == true;
}

/// <summary>Continuous Sweep（Chirp 反卷积）配置参数。</summary>
// 快扫把多个离散音预排成一段波形，每点包括切换、等待和测量区间。这组设置同时决定驱动和回读切片。
public sealed record FastSweepOptions
{
    public SweepSpacingMode Spacing { get; init; } = SweepSpacingMode.Logarithmic;
    public int Points { get; init; } = 24;
    public string TableHz { get; init; } = "100, 200, 500, 1000, 2000, 5000";
    public bool AutoTime { get; init; } = true;
    public bool MeasureThdn { get; init; } = true;
    // 时间窗既能按周期定义，也能用毫秒指定。例如 100 Hz 的 2 周期需要 20 ms，1 kHz 的同一设置只需 2 ms。
    public double TransitionCycles { get; init; } = 1;
    public double DiscardCycles { get; init; } = 2;
    public double MeasureCycles { get; init; } = 10;
    public double TransitionMs { get; init; } = 1;
    public double DiscardMs { get; init; } = 2;
    public double MeasureMs { get; init; } = 12;
}

public enum ChirpCrosstalkMode { None, OneChannelDriven, OneChannelUndriven, HighSpeed }
public enum SweepGeneratorEqMode { None, Relative, Absolute }
public sealed record SweepChannelSettings
{
    public bool TrackFirst { get; init; } = true;
    public double LevelCh2Dbfs { get; init; } = -20;
    // 直流分量按数字满量程比例定义。EQ 保存频率表与相对或绝对模式，后续生成扫频时按该模式解释表值。
    public double DcCh1 { get; init; }
    public double DcCh2 { get; init; }
    public SweepGeneratorEqMode EqMode { get; init; }
    public string EqName { get; init; } = "Sweep EQ";
    public BenchTrace? EqTable { get; init; }
}

public sealed class ContinuousSweepConfig
{
    // 开环可先导出激励，再从外部录音分析，闭环可由当前引擎直接发波和采集。导频和 Fast Sweep 设置分别控制相关实验条件。
    public bool OpenLoop { get; set; }
    public SweepChannelSettings Channels { get; set; } = new();
    public ChirpCrosstalkMode CrosstalkMode { get; set; }
    public PilotSweepOptions Pilot { get; set; } = new();
    public FastSweepOptions FastSweep { get; set; } = new();
    public ContinuousSweepConfig Clone() => (ContinuousSweepConfig)MemberwiseClone();

    public double StartFrequencyHz { get; set; } = 20.0;
    public double StopFrequencyHz { get; set; } = 20000.0;
    // 扫过起止频率的时长用秒，前置段与响应尾部用毫秒。尾部保留激励结束后仍可能存在的延迟与衰减。
    public double DurationSeconds { get; set; } = 1.0;
    public double LevelDbfs { get; set; } = -6.0;
    public ContinuousChirpType ChirpType { get; set; } = ContinuousChirpType.ApChirp;
    public bool ExtractHarmonics { get; set; } = true;
    public int PreExcitationMs { get; set; } = 100;
    public int ResponseTailMs { get; set; } = 350;
    // Set by live capture when the raw arrays include the measured DC prefix.
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public int? LogChirpDcPrefixSamples { get; set; }
    public int OutputPoints { get; set; } = 200;
    public ContinuousPhaseMode PhaseMode { get; set; } = ContinuousPhaseMode.RelativeToCh1;
    public decimal? ExcessMinHz { get; set; } = 100m;
    public decimal? ExcessMaxHz { get; set; } = 10000m;
    public double InputFullScaleVoltageVrms { get; set; } = 2.0;
    public double OutputFullScaleVoltageVrms { get; set; } = 2.0;
}

// 开环测量可在扫频前发出导频。它的门限、时长和间隔约定录音端如何从一长串样本中找到正式激励。
public sealed record PilotSweepOptions
{
    public bool Enabled { get; init; }
    public double Frequency { get; init; } = 1000;
    public double LevelDbfs { get; init; } = -20;
    public double DurationMs { get; init; } = 200;
    public double SilenceMs { get; init; } = 100;
    public double AdditionalSilenceMs { get; init; }
    public int Iterations { get; init; } = 1;
    public bool CorrectFrequency { get; init; } = true;
    // 触发门限以 dBFS 保存，超时用秒。触发通道选择决定从哪个返回信号寻找导频。
    public double ThresholdDbfs { get; init; } = -60;
    public double TimeoutSeconds { get; init; } = 30;
    public string TriggerChannel { get; init; } = "Auto";
}

/// <summary>Continuous Sweep（ApChirp / LogChirp 反卷积 + Farina 谐波分离 + ETC）完整分析结果。</summary>
public sealed record ContinuousSweepResult(
    IReadOnlyList<FrequencyResponsePoint> ResponsePoints,
    double[] ImpulseResponse,
    // 冲激横轴以毫秒表示，估计延迟同时提供毫秒和样本数。两种单位可用采样率换算，例如 48 kHz 下 48 个样本对应 1 ms。
    double[] ImpulseTimeMs,
    double EstimatedDelayMs,
    int EstimatedDelaySamples,
    double PeakImpulseValue,
    int SampleRate,
    bool WasClipping = false,
    string SourceDescription = "",
    // 根据激励和分析条件记录可用的谐波、THD、残余、能量时间曲线等派生数据。空的可选项表示此次分析无此结果。
    IReadOnlyList<FrequencyResponsePoint>? Harmonic2Points = null,
    IReadOnlyList<FrequencyResponsePoint>? Harmonic3Points = null,
    IReadOnlyList<FrequencyResponsePoint>? ThdVsFreqPoints = null,
    double[]? EnergyTimeCurveDb = null,
    IReadOnlyList<FrequencyResponsePoint>? FastThdnPoints = null,
    double[]? Acquired = null, double[]? Reference = null,
    ChirpCrosstalkMode CrosstalkMode = ChirpCrosstalkMode.None, BenchTrace? Crosstalk = null, double[]? LeakageWaveform = null,
    ApxRemix.Core.Dsp.RubAndBuzzSweep? RubAndBuzz = null,
    Dictionary<int,BenchTrace>? ProductLevels = null, BenchTrace? GroupDelay = null, double? PilotShiftPercent = null,
    SweepSpectrum? MeasuredSpectrum = null)
{
    public int WaveformPretriggerSamples { get; init; }
    [System.Text.Json.Serialization.JsonIgnore]
    public SweepCrosstalkSpectrum? HighSpeedCrosstalk { get; init; }
}

// 高速串扰频谱（Crosstalk Spectrum）：
// 比较未激励通道的串扰泄漏幅度 Leakage[i] 与激励通道基波幅度 Fundamental[i]，
// 按 20 · log10(Leakage / Fundamental) 计算每个频率点的串扰隔离度（单位 dB，通常为很大的负值如 -90 dB）。
public sealed record SweepCrosstalkSpectrum(double[] Frequencies, double[] Leakage, double[] Fundamental)
{
    public BenchTrace? RelativeTo(SweepCrosstalkSpectrum? source)
    {
        if (source == null || !Frequencies.AsSpan().SequenceEqual(source.Frequencies)) return null;
        var db = new double[Frequencies.Length];
        for (int i = 0; i < db.Length; i++)
            db[i] = 20 * Math.Log10(Leakage[i] / source.Fundamental[i]);
        return new(Frequencies, db);
    }
}

public sealed record SweepSpectrum(double[] Frequencies, double[] GainDb, double[] LevelDbfs,
    double[] RelativeDb, double[] PhaseDeg);

/// <summary>Acoustic Response（声学响应）配置。</summary>
// 在连续扫频 Chirp 反卷积得到冲激响应 IR 的基础上，声学响应新增两项关键物理参数：
//   1. 麦克风灵敏度 MicSensitivityMvPerPa（单位 mV/Pa）：把输入电压 Vrms 换算为声压 Pa = Vrms / (Sens_mV/Pa · 1e-3)，
//      进而换算为声压级 dB SPL = 20 · log10(Pa / 20e-6)；
//   2. 准消声室时间窗（EnableIrWindow / WindowLeftMs / WindowRightMs）：在 IR 主直达峰前后截取短短几毫秒，
//      剔除墙壁/桌面较晚到达的房间反射声，从而在普通房间内模拟消声室频响。
//   3. RubBuzzHighPassFactor：扬声器异音（Rub & Buzz）高通跟踪倍频因子（默认 10× 基频，滤除基波及低阶谐波只查高次敲击杂音）。
public sealed class AcousticResponseConfig
{
    public double RubBuzzHighPassFactor {get;set;}=10;
    public AcousticResponseConfig Clone() => (AcousticResponseConfig)MemberwiseClone();
    public ContinuousSweepConfig Chirp { get; set; } = new();
    public double MicSensitivityMvPerPa { get; set; } = 10.0;
    public int Averages { get; set; } = 1;
    // 自动起点以检测到的 IR 直达声主峰为基准向前预留 WindowLeftMs（ms），向后保留 WindowRightMs（ms）；
    // 手动模式直接以 ManualWindowStartMs ~ WindowEndMs（ms）截断。
    public bool AutoWindowStart { get; set; } = true;
    public double ManualWindowStartMs { get; set; }
    public bool EnableIrWindow { get; set; } = true;
    public double WindowLeftMs { get; set; } = 1.5;
    public double WindowRightMs { get; set; } = 5.0;
    public double? WindowEndMs { get; set; }
    public InputChannelSelection InputChannel { get; set; } = InputChannelSelection.Channel1;
}

/// <summary>Acoustic Response 声学分析结果（记录由参考激励实测得到的真实参考电平，不受界面发生器滑块污染）。</summary>
// 同时交付加窗声压级（WindowedSplPoints，近似消声室直达声频响）与未加窗声压级（UnwindowedSplPoints，含房间反射），
// 方便直观对比房间反射梳状滤波效应。时间轴与延迟均以 ms 为单位。
public sealed record AcousticResponseResult(
    IReadOnlyList<FrequencyResponsePoint> WindowedSplPoints,
    IReadOnlyList<FrequencyResponsePoint> UnwindowedSplPoints,
    double[] ImpulseResponse,
    double[] ImpulseTimeMs,
    double DirectPeakTimeMs,
    double WindowStartMs,
    double WindowEndMs,
    double EstimatedDelayMs,
    double AveragePassbandSplDb,
    bool WasClipping = false,
    string SourceDescription = "",
    double ActualReferenceLevelDbfs = double.NaN,
    ContinuousSweepResult? Deconvolution = null,
    double[]? WindowWeights = null);

/// <summary>Transfer Function（Welch 双通道传递函数）配置。</summary>
// 开环/文件激励驱动与触发对齐参数（用于向 DUT 播放宽带噪声或音乐文件并同步录音求 FRF）。
public sealed record TransferFileSettings
{
    public GeneratorWaveform Stimulus { get; init; } = GeneratorWaveform.WhiteNoise;
    public string StimulusFile { get; init; } = "";
    public double StimulusLevel { get; init; } = -20;
    public double DcOffset { get; init; }
    public bool Drive { get; init; } = true;
    public bool DriveLeft { get; init; } = true;
    public bool DriveRight { get; init; } = true;
    public string Trigger { get; init; } = "Match";
    public InputChannelSelection TriggerChannel { get; init; }
    public double TriggerLevel { get; init; } = -30;
    public bool Rising { get; init; } = true;
    public double MatchThreshold { get; init; } = 0.5;
    public double TimeoutSec { get; init; } = 30;
    public string Align { get; init; } = "None";
    public bool SaveAcquisition { get; init; }
    public bool SaveImpulse { get; init; }
    public string AcquisitionPath { get; init; } = "";
    public string ImpulsePath { get; init; } = "";
    public bool ReplaceFiles { get; init; }
}

// 传递函数两路时间对齐策略（消除大延迟引起的窗内不重合，显著提升相干度 γ²）。
public enum TransferFunctionAlignMode { None, RelativeToRef, RelativeToInputChannel }

// Welch 分段重叠平均传递函数（FRF）核心参数：
// - CalculationMode：H1 / H2 / MagnitudeOnly（详见 MeasurementKind.cs）；
// - ReferenceFullScaleVoltageVrms / MeasurementFullScaleVoltageVrms：参考路与测量路各自满量程电压（Vrms），
//   用于把数字域比值还原为真实物理电压传递函数 H(f) = V_meas(f) / V_ref(f)；
// - FftSize（N）与 OverlapRatio（如 0.5 表示 50% 重叠，帧步进 = N/2 样本）：决定频率分辨率 Δf = Fs / N 与 Welch 平均段数；
// - MinReferencePowerDbfs / DynamicRangeBelowPeakDb：参考谱有效门限，用于屏蔽激励能量过低的频点（防止 H1 = G_xy / G_xx 出现 0/0 噪点爆炸，被屏蔽点标记 IsValid = false）。
public sealed class TransferFunctionConfig
{
    public TransferFunctionCalculationMode CalculationMode { get; set; } = TransferFunctionCalculationMode.H1;
    public double ReferenceFullScaleVoltageVrms { get; set; } = 1.0;
    public double MeasurementFullScaleVoltageVrms { get; set; } = 1.0;
    public int FftSize { get; set; } = 4096;
    public double OverlapRatio { get; set; } = 0.5;
    public FftWindowType WindowType { get; set; } = FftWindowType.Hann;
    public int Averages { get; set; }
    public TransferFunctionAlignMode AlignMode { get; set; } = TransferFunctionAlignMode.None;
    public int? ManualDelaySamples { get; set; }
    public double MinReferencePowerDbfs { get; set; } = -90.0;
    public double DynamicRangeBelowPeakDb { get; set; } = 45.0;
    public int OutputPoints { get; set; } = 200;
}

/// <summary>Transfer Function（FRF 幅相 + 相干度 γ² + 系统延迟）分析结果（明确区分参考有效、输出有效与延迟有效）。</summary>
public sealed record TransferSpectra(double[] Frequencies, double[] InputFftDbfs, double[] ReferenceFftDbfs,
    double[] InputPsd, double[] ReferencePsd, double[] LagMs, double[] Correlation);

// 将“参考路是否有信号（HasValidReference）”、“输出路是否有响应（HasValidOutput）”与“互相关延迟是否可信（HasValidDelay）”
// 拆分为三个独立状态位，避免单靠一个总布尔值掩盖故障定位线索。
public sealed record TransferFunctionResult(
    bool HasValidReference,
    string? InvalidReason,
    IReadOnlyList<FrequencyResponsePoint> FrfPoints,
    double MeanCoherence,
    double EstimatedDelayMs,
    double EstimatedDelaySamples,
    int ValidBandCount = 0,
    int TotalBandCount = 0,
    bool IsNarrowbandReference = false,
    string ReferenceRoutingDescription = "",
    bool HasValidOutput = true,
    bool HasValidDelay = true,
    string? OutputStatusNote = null,
    double[]? ImpulseResponse = null,
    TransferSpectra? Spectra = null);

/// <summary>Sequence Mode 单步自动化测量结果条目。</summary>
// Pass/Fail 裁决状态机（Verdict 优先级从高到低）：
//   1. AcquisitionFailed == true → "Error"（硬件断线/采集失败，绝不混同于正常 FAIL）；
//   2. Details 为空数组 → "No results"（步骤运行了但未勾选任何输出子项）；
//   3. 无明细且未设限值 → "Measured"（仅记录读数，不判合格与否）；
//   4. 存在 "No data" 子项且无明确 FAIL → "No data"（防止把缺测/全 NaN 误判为 PASS！）；
//   5. 其余按 Passed 输出 "PASS" 或 "FAIL"。
public sealed record SequenceStepResult(
    NavigationViewKind Measurement,
    string DisplayName,
    bool Passed,
    string SummaryText,
    string LimitDescription,
    bool HasLimit = true,
    bool AcquisitionFailed = false,
    SequenceResultDetail[]? Details = null, Guid? InstanceId = null)
{
    public string Verdict
    {
        get
        {
            if (AcquisitionFailed) return "Error";
            if (Details is { Length: 0 }) return "No results";
            if (Details is null && !HasLimit) return "Measured";
            if (Details?.Any(d => d.Verdict == "No data") == true && Details.All(d => d.Verdict != "FAIL"))
                return "No data";
            return Passed ? "PASS" : "FAIL";
        }
    }
}

// Sequence 步骤下的单项明细结果（例如“Level & Gain”步骤下的“Ch1 RMS Level”、“Ch2 RMS Level”、“Gain”各占一条明细）。
// HasComparableData = false 表示没有可用的结果数据或限值区间内没有可比较的数据点。
public sealed record SequenceResultDetail(string Name, string Reading, string Unit, string LimitDescription, bool Passed, bool HasLimit)
{
    public bool HasComparableData { get; init; } = true;
    public string Verdict => !HasComparableData ? "No data" : Passed ? "PASS" : "FAIL";
    public string DisplayReading => string.IsNullOrEmpty(Unit) ? Reading : $"{Reading} {Unit}";
}

public sealed record SequenceResultSettings(string Name, bool Included, BenchGraphLimitSettings? Limits,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] bool? Present = null);
public sealed record SequenceMultitoneSettings(int Tones, int FftLength, string PhaseScheme, Dictionary<string, int>? ToneIndices = null, bool FactorySignal = false);
public sealed record SequenceSweepRegulationSettings(bool Thdn, double ThdnPercent, InputChannelSelection? Channel,
    int Steps, double MinimumDbfs, double MaximumDbfs);
public sealed record SequenceStepSettings(NavigationViewKind Measurement, bool Included, List<SequenceResultSettings>? Results = null,
    bool Present = true, string? CustomName = null,
    Guid? InstanceId = null,
    SequenceInstanceSettings? Instance = null, System.Text.Json.JsonElement? LastReading = null);
// 旧版只保存每类一份配置。重复实例附带独立的页面设置和结果选择，历史裁决由 InstanceId 关联。
public sealed record SequenceInstanceSettings(Dictionary<string, System.Text.Json.JsonElement> Values,
    List<SequenceResultDisplay>? Graphs, bool? Selector, string? Result, Dictionary<string, int>? Tones = null);
public sealed record SequenceResultDisplay(NavigationViewKind Measurement, string Result, string? XUnit, string? YUnit,
    Dictionary<int, bool>? Channels);
public sealed record SequenceDisplaySettings(string LevelResult, string ThdResult, string SignalResult,
    string FrequencyResult, decimal DeviationFromHz, decimal DeviationToHz, bool ShowSecondChannel,
    InputChannelSelection ProductChannel, bool DefaultSelectorVisible = true,
    Dictionary<NavigationViewKind, bool>? SelectorVisibility = null, List<SequenceResultDisplay>? Graphs = null);

public sealed record BenchMeterSettings(BenchMeterKind Kind, LevelDisplayUnit Level, DistortionDisplayUnit Ratio, string FrequencyUnit,
    bool ShowBars = true, bool AutoScale = true, bool LogScale = false, double RangeMin = -80, double RangeMax = 5,
    double? Lower1 = null, double? Upper1 = null, double? Lower2 = null, double? Upper2 = null);

/// <summary>可持久化保存与重开的 APx Remix 工程文件快照（向后兼容旧版 JSON）。</summary>
// 工程文件根节点（对应磁盘 JSON 的顶层对象，由 ProjectFileService.SaveProject / LoadProject 存取）：
// 涵盖五大板块：
//   (1) 版本与模式元信息（SchemaVersion = "2.3" 用于跨版本兼容迁移；OperationMode 区分 Bench / Sequence）；
//   (2) 核心硬件与测量配置（SignalPath / Generator / Analyzer / Sweep / ContinuousSweep / AcousticResponse / TransferFunction）；
//   (3) Sequence 自动序列配置与上次报告（SequenceSteps / SequenceReport / SequenceDisplay 等）；
//   (4) Bench 实时工作区、历史数据集、监视器与仪表板布局（BenchWorkspaces / SweepDatasets / MonitorDisplay / BenchMeterSettings）；
//   (5) FFT 频谱与 Recorder 记录仪的触发、平均、门限与持续采集状态。
public sealed record SequencePathSnapshot(string Name, ProjectStateFile? Settings);

public sealed class ProjectStateFile
{
    // 活动路径保存在根节点以兼容旧工程。其余路径各自保存一份平面快照，禁止递归嵌套。
    public List<SequencePathSnapshot>? SequencePaths { get; set; }
    public int ActiveSequencePathIndex { get; set; }
    public string SchemaVersion { get; set; } = "2.3";
    public DateTime SavedAtUtc { get; set; } = DateTime.UtcNow;
    public AppOperationMode OperationMode { get; set; } = AppOperationMode.Bench;
    public BandpassSelectivity CatalogBandpassSelectivity { get; set; } = BandpassSelectivity.TwentyFourthOctave;
    public BandpassSelectivity SequenceSweepBandpassWidth { get; set; } = BandpassSelectivity.TwentyFourthOctave;
    public NotchTuningMode CatalogBandpassTuning { get; set; } = NotchTuningMode.Generator;
    public decimal CatalogBandpassFixedHz { get; set; } = 1000m;
    public InputChannelSelection CatalogLevelRatioReference { get; set; } = InputChannelSelection.Channel1;
    public decimal CatalogNoiseDelaySeconds { get; set; } = 0.30m;
    public decimal CatalogNoiseAcquisitionSeconds { get; set; } = 0.25m;
    public bool CatalogNoiseUsePathHighpass { get; set; }
    public bool CatalogNoiseUsePathLowpass { get; set; }
    // 保存 Sequence 选中步骤及每项限值；上次报告也可随工程保存，重新打开时仍只是历史读数。
    public List<SequenceStepSettings>? SequenceSteps { get; set; }
    public SequenceMultitoneSettings? SequenceMultitone { get; set; }
    // @doc ../../../../tests/artifacts/dec05-delay/README.md
    // DUT Delay 的发生序列与采集长度独立保存，旧项目缺省值来自 DelaySettingsKind。
    public decimal DelayAcquisitionSeconds { get; set; } = .5m;
    public string DelaySequenceType { get; set; } = "PRS";
    public int DelaySequenceLength { get; set; } = 16384;
    public string DelayNoiseShape { get; set; } = "Pink";
    // Signal Acquisition 不受 FFT 点数限制。旧工程没有这些设置时采用独立的记录参数。
    public int SequenceCaptureSamples { get; set; } = 16384;
    public int SequenceCaptureAverages { get; set; } = 1;
    public bool SequenceCaptureAppend { get; set; }
    public decimal DynamicRangeFrequencyHz { get; set; } = 997;
    public decimal DynamicRangeRatioDb { get; set; } = -60;
    public decimal DynamicRangeHighpassHz { get; set; }
    public decimal DynamicRangeLowpassHz { get; set; } = 20000;
    public AnalyzerWeighting DynamicRangeWeighting { get; set; } = AnalyzerWeighting.Ccir2k;
    public decimal DigitalErrorDurationSeconds { get; set; } = 10;
    public int DigitalErrorBitDepth { get; set; } = 24;
    public decimal DcSweepFrom { get; set; } = -.1m;
    public decimal DcSweepTo { get; set; } = .1m;
    public int DcSweepCount { get; set; } = 31;
    public decimal DcSweepDelay { get; set; } = .1m;
    public decimal DcSweepAcquisition { get; set; } = .333m;
    public InputChannelSelection SequenceCrosstalkSource { get; set; } = InputChannelSelection.Channel1;
    public ImdMeasurementStandard? SequenceImdStandard { get; set; }
    public ImdMeasurementMode? SequenceImdMode { get; set; }
    public SequenceSweepRegulationSettings? SequenceSweepRegulation { get; set; }
    public bool SequencePathIncluded { get; set; } = true;
    public List<SequenceStepResult>? SequenceReport { get; set; }
    public Guid? SequenceInstanceId { get; set; }
    public NavigationViewKind SequenceView { get; set; } = NavigationViewKind.LevelAndGain;
    public SequenceDisplaySettings? SequenceDisplay { get; set; }
    public decimal SequenceCrosstalkHz { get; set; } = 10000;
    public decimal SequenceRouteDelayMs { get; set; } = 200;
    public InputChannelSelection SequencePhaseReference { get; set; } = InputChannelSelection.Channel1;
    public SequencePhaseMeterRange SequencePhaseRange { get; set; } = SequencePhaseMeterRange.Minus90To270;
    public AnalyzerWeighting SequenceNoiseWeighting { get; set; } = AnalyzerWeighting.Flat;
    public bool IsDarkTheme { get; set; }
    // 测量如何连线、如何设置激励和分析由这些子模型恢复。界面显示、历史数据集与测量配置另有自己的状态字段。
    public SignalPathConfig SignalPath { get; set; } = new();
    public GeneratorConfig Generator { get; set; } = new();
    public AnalyzerFilterConfig Analyzer { get; set; } = new();
    public FrequencySweepConfig Sweep { get; set; } = new();
    public bool SweepUseRelativeDb { get; set; } = true;
    public bool SweepShowPhase { get; set; }
    public bool SweepShowChannel2 { get; set; } = true;
    public bool SweepRepeat { get; set; }
    public bool SweepAppend { get; set; }
    public List<CapturedSweep> SweepDatasets { get; set; } = new();
    public int ActiveSweepDataset { get; set; } = -1;
    public string GeneratorDisplayUnit { get; set; } = "dBFS";
    public Dictionary<string,string>? AccessoryPreset { get; set; }
    public MonitorDisplaySettings? MonitorDisplay { get; set; }
    public bool BenchMonitorsEnabled { get; set; } = true;
    public BenchMeasurementTab ActiveBenchTab { get; set; }
    public Dictionary<string, BenchWorkspaceSettings>? BenchWorkspaces { get; set; }
    public DigitalBitsMode BitsMeterMode { get; set; }
    public List<BenchMeterSettings>? BenchMeterSettings { get; set; }
    public List<BenchMeterKind> ActiveBenchMeters { get; set; } = new();

    // FFT 参数（含触发模式/门限/延时/超时/连续状态，旧文件缺失时走默认值）
    public int FftSize { get; set; } = 16384;
    public bool FftAcquisitionAuto { get; set; } = true;
    public int FftAcquisitionSamples { get; set; } = 16384;
    public FftWindowType FftWindow { get; set; } = FftWindowType.BlackmanHarris4;
    public bool FftMinHoldEnabled { get; set; }
    public bool FftPeakHoldEnabled { get; set; }
    public FftAverageMode FftAverageMode { get; set; } = FftAverageMode.Exponential;
    public int FftAverages { get; set; } = 4;
    // 触发源与触发通道选择在哪里找边沿。门限是线性满量程比例，延时以样本计，超时以秒计。
    public FftTriggerMode FftTriggerMode { get; set; } = FftTriggerMode.FreeRun;
    public InputChannelSelection FftTriggerChannel { get; set; } = InputChannelSelection.Channel1;
    public double FftTriggerThresholdLinear { get; set; } = 0.05;
    public int FftTriggerDelaySamples { get; set; } = 0;
    public double FftTriggerTimeoutSeconds { get; set; } = 10.0;
    public bool IsFftContinuous { get; set; } = true;

    // Continuous / Acoustic / Transfer / Recorder 完整操作设置
    public ContinuousSweepConfig ContinuousSweep { get; set; } = new();
    public ChirpExecutionMode ContinuousExecutionMode { get; set; } = ChirpExecutionMode.LiveEngine;
    public InputChannelSelection ContinuousInputChannel { get; set; } = InputChannelSelection.Channel1;
    public bool ContinuousOutputCh1 { get; set; } = true;
    public bool ContinuousOutputCh2 { get; set; } = true;
    // 开环参考和响应分别指向文件，供重新打开工程时找回同一对波形。活动输出开关用于本机驱动路径。
    public string? OpenLoopChirpWavPath { get; set; }
    public string? OpenLoopResponseWavPath { get; set; }

    public string? AcousticReferenceWavPath { get; set; }
    public string? AcousticResponseWavPath { get; set; }
    public AcousticResponseConfig AcousticResponse { get; set; } = new();
    public ChirpExecutionMode AcousticExecutionMode { get; set; } = ChirpExecutionMode.LiveEngine;
    public bool AcousticOutputCh1 { get; set; } = true;
    public bool AcousticOutputCh2 { get; set; } = true;

    public TransferFunctionConfig TransferFunction { get; set; } = new();
    public TransferFileSettings? TransferFiles { get; set; }
    // 路由决定哪路作为参考及响应。显示相干、相位或冲激的开关只改变要呈现的结果。
    public string TransferRouting { get; set; } = "Auto";
    public bool IsTransferContinuous { get; set; }
    public bool TransferShowCoherence { get; set; } = true;
    public bool TransferShowPhase { get; set; }
    public bool TransferShowImpulse { get; set; }

    public RecorderMetricKind RecorderMetric { get; set; } = RecorderMetricKind.MultiAll;
    // 记录仪的读数间隔以毫秒保存。触发等待、录音时长以秒保存，预延时以毫秒保存，便于按独立阶段复现。
    public decimal RecorderIntervalMs { get; set; } = 31.25m;
    public RecorderTriggerMode RecorderTriggerMode { get; set; } = RecorderTriggerMode.Immediate;
    public InputChannelSelection RecorderTriggerChannel { get; set; } = InputChannelSelection.Channel1;
    public double RecorderTriggerTimeoutSeconds { get; set; } = 30;
    public int RecorderPreDelayMs { get; set; }
    public double RecorderDurationSeconds { get; set; }
    public RecorderEdgeSlope RecorderSlope { get; set; }
    // 瞬时过阈值比较用线性满量程值和边沿方向，传统电平触发则用 dBFS 门限。两种门限分别保存。
    public double RecorderEdgeThreshold { get; set; } = 0.010;
    public double RecorderTriggerThresholdDbfs { get; set; } = -40.0;
    public bool RecorderAppendMode { get; set; } = true;
    public bool RecorderSettledOnly { get; set; }
    public bool RecorderShowFullHistory { get; set; }
    public bool RecorderShowChannel2 { get; set; } = true;
    public bool RecorderShowThdOverlay { get; set; } = true;
}

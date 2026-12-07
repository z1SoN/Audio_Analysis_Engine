// ============================================================================
// 《模块导读》IAudioEngine.cs — 音频采集与激励输出的统一引擎接口契约
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本文件是整个音频 I/O 层的核心抽象界面。上游由 AudioEngineManager 统一创建、
//    启动、切换和接收样本块；下游由多种具体引擎实现，包括真实硬件（WasapiAudioEngine、
//    AsioAudioEngine、ApxLoopbackAudioEngine）、纯软件虚拟回路（VirtualAudioEngine）、
//    离线文件流（WavFileAudioEngine）以及组合式双端路由（IndependentAudioRoute）。
// 2. 直观类比与数据契约：
//    可以把它想象成音频实验室里标准化的测量接口面板：无论背后连接的是真实声卡、
//    虚拟电路模型还是 WAV 录音文件，对外都统一把连续声音切成一包一包的 StereoAudioBlock
//    送出，上层 DSP 仪表（电平表、THD+N、FFT、扫频分析器）因此完全不需要关心底层硬件差异。
//    数值契约上，块内样本采用数字满幅标度（Full Scale, FS）：满幅正弦峰值 = 1.0（0 dBFS），
//    瞬时样本范围 [-1.0, +1.0]，相邻样本时间间隔为 Δt = 1 / Fs（Fs = ActualSampleRate）。
// 3. 推荐阅读顺序：
//    先看 IAudioEngine 的只读状态属性（理解采样率、位深、通道数与运行态）→ 再看数据面事件
//    AudioBlockCaptured 与控制面事件 EngineStateChanged → 最后看连续激励与一次性激励控制方法。
// ============================================================================
// AudioEngineManager 通过这一组操作启动引擎、更新激励和接收采集事件。硬件驱动、虚拟电路和 WAV 回放都交出 StereoAudioBlock，后面的仪表因此可以沿用同一条路径。
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

// ASIO 驱动主动向宿主上报的会话变更通知：例如驱动请求重置缓冲（Reset），
// 或外部字时钟/控制面板改变了硬件采样率（SampleRate，单位 Hz）。
public sealed record AsioSessionChange(string DriverName, AsioDriverChangeKind Kind, double? SampleRate = null)
{
    internal string Description => Kind == AsioDriverChangeKind.Reset ? "driver requested a reset" :
        $"driver clock changed to {SampleRate} Hz";
}

/// <summary>音频引擎统一接口（支持连续激励、一次性 Chirp 注入与 EOF 状态通知）。</summary>
public interface IAudioEngine : IDisposable
{
    // 当前引擎所属后端类型（WASAPI / ASIO / VirtualSimulator / WavFile）。
    AudioBackendMode BackendMode { get; }
    // 指示引擎当前是否处于采集或播放运行态（线程可见，供上层轮询或超时判断）。
    bool IsRunning { get; }
    // 仅对有限长度的离线输入（如非循环 WAV）有意义：完整交付最后一个真实样本后置为 true，
    // 通知下游分析器立即结算并输出尾段读数，而不必继续等待新数据块。
    bool HasReachedEof => false;
    // 输入采样率 Fs（单位 Hz）给出了双声道块内相邻两帧的时间尺度 Δt = 1 / Fs。
    // 输出采样率单独声明，因为录放端点可能分属不同硬件设备并各自运行在不同采样率下。
    int ActualSampleRate { get; }
    // 输入端有效量化位深（单位 bit，如 16/24/32/64；未知或未打开输入时为 null）。
    int? InputBitDepth => null;
    // 多通道输入各通道的有效位深列表（默认退化为单元素数组，ASIO 多通道驱动可分别上报）。
    int[]? InputBitDepths => InputBitDepth is { } depth ? [depth] : null;
    // 当前激活的输入/输出物理声道数（默认立体声 2 声道；单声道、纯输入或外部源可覆写）。
    int InputChannelCount => 2;
    int OutputChannelCount => 2;
    // 若底层是 ASIO 且驱动发出了重置或时钟跳变请求，此处返回最近一次变更信息。
    AsioSessionChange? AsioSessionChange => null;
    // 输出端采样率（单位 Hz）。连续发生器相位增量 ω = 2πf / OutputSampleRate 与一次性激励时长均按此速率换算。
    int OutputSampleRate { get; }
    // 指示当前输出管线是否仍有一段尚未播完的一次性激励（如 Log Chirp）。
    bool HasActiveOneShotExcitation { get; }
    // 面向界面与日志的人类可读状态摘要（包含端点名、采样率、位深或停止/EOF 原因）。
    string StatusDescription { get; }

    // 【数据面事件】每当采集端攒齐一包连续样本即触发。
    // 一个块里的 Left[i] 和 Right[i] 对应同一采集时刻 t_i = t_0 + i / Fs。
    // 块上还携带通道独立性标记（HasIndependentDualChannels）及可选的逐样本同步参考（ReferenceLeft）。
    // 注意：该事件通常在音频回调或后台采集线程中同步触发，订阅者应快速拷贝或入队，避免长耗时阻塞。
    event Action<StereoAudioBlock>? AudioBlockCaptured;

    /// <summary>当引擎自然到达文件末尾（WAV EOF）或因异常停止时触发。</summary>
    // 【控制面事件】与数据流分离：发生自然 EOF、设备拔出、会话断开或主动 Stop 时触发。
    event Action<string>? EngineStateChanged;

    // 启动时由信号路径（SignalPathConfig）决定端点、格式与通道映射，由发生器设置（GeneratorConfig）确定初始激励。
    // 虚拟 DUT 配置（UpdateVirtualDut）仅对内置电路模拟引擎生效，硬件与 WAV 引擎将其视为无操作。
    void Start(SignalPathConfig pathConfig, GeneratorConfig initialGenerator);
    void Stop();
    // 连续激励热更新：在不断开音频流的情况下平滑切换频率、电平、波形或通道使能。
    void UpdateGenerator(GeneratorConfig config);
    // 虚拟被测件参数热更新（增益、谐波、噪声底、滤波带宽、通道延迟等）。
    void UpdateVirtualDut(VirtualDutConfig dutConfig);

    /// <summary>
    /// 在当前运行的音频输出管线上排入一段一次性波形（例如 Continuous Sweep / Acoustic Response 的 Log Chirp）。
    /// 支持独立通道路由；播放完毕后自动输出静音直到调用方恢复常规发生器。
    /// </summary>
    // 【连续激励 vs 一次性激励】
    // 常规测量（如电平表、THD+N）使用无限循环的连续发生器；而脉冲响应或连续扫频需要发射一段
    // 精确长度的有限激励并捕捉其尾部衰减。调用本方法后，输出管线按顺序播完：
    //   [前置静音 preSilenceSamples] → [monoSamples / secondChannelSamples] → [后置静音 postSilenceSamples] → 静音保持，
    // 直到调用 ClearOneShotExcitation() 才把输出控制权交回常规发生器。
    // 注意：所有长度与延迟均以“输出采样点（samples）”为单位，而非毫秒。例如 48 kHz 下 480 点对应 10 ms。
    void EnqueueOneShotExcitation(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null);

    /// <summary>清除尚未播完的一次性激励并立即恢复常规发生器输出。</summary>
    void ClearOneShotExcitation();
}

// ============================================================================
// 《模块导读》IndependentAudioRoute.cs — 独立输入与独立输出的全双工组合路由
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类实现了 IAudioEngine，是“跨后端或单向路由”的适配器。当输入端和输出端并非同一
//    引擎时（例如：WASAPI 采集 + ASIO 播放、WAV 文件输入 + 独立发生器输出、或仅开启单向
//    输入/输出），AudioEngineManager.Start 会把两个独立的 IAudioEngine 装进此类，对外
//    伪装成一个统一的全双工引擎。
// 2. 直观类比与数据契约：
//    可以把本类想象成一台“独立信号源 + 独立示波器”拼装的测试台：左边盒子负责吐出激励，
//    右边盒子负责采样录音，两者各自用自己的晶振时钟驱动。即便二者标称采样率同为 48 kHz，
//    物理晶振间也存在几十 ppm 的微小频差，时间久了样本编号必然漂移。因此，本路由必须明确
//    剥离“逐样本同步参考”假设，只交付纯输入样本，并独立维护输入与输出两套采样率。
// 3. 推荐阅读顺序：
//    先看顶部的属性委派（理解状态与采样率分别归属输入还是输出）→ 再看 Start（静音启动防突波）
//    → 再看 ForwardInput（为何清空同步参考字段）→ 最后看 InputChanged / OutputChanged / Stop
//    （如何用原子标志和锁实现双向联动停机且不发生死锁或重复停止）。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

/// <summary>One acquisition clock and an optional, independently clocked playback endpoint.</summary>
public sealed class IndependentAudioRoute(IAudioEngine? input, IAudioEngine? output,
    AudioBackendMode disconnectedInputBackend) : IAudioEngine
{
    public IndependentAudioRoute(IAudioEngine input, IAudioEngine? output) : this(input, output, input.BackendMode) { }

    // 【属性委派规则】
    // 采集侧属性（ActualSampleRate、InputBitDepth、InputChannelCount、HasReachedEof）严格来自 input；
    // 播放侧属性（OutputSampleRate、OutputChannelCount、HasActiveOneShotExcitation）严格来自 output。
    // 就算两个设备都标称 48 kHz，独立时钟仍会随时间逐渐错开，下游不得把两者当作同源主时钟。
    public AudioBackendMode BackendMode => input?.BackendMode ?? disconnectedInputBackend;
    public AsioSessionChange? AsioSessionChange => input?.AsioSessionChange ?? output?.AsioSessionChange;
    // 只要至少存在一端且所有已存在的端都在运行，就认为组合路由处于运行态。
    public bool IsRunning => (input?.IsRunning ?? true) && (output?.IsRunning ?? true) && (input != null || output != null);
    public bool HasReachedEof => input?.HasReachedEof == true;
    public int ActualSampleRate => input?.ActualSampleRate ?? output?.OutputSampleRate ?? 48000;
    public int? InputBitDepth => input?.InputBitDepth;
    public int[]? InputBitDepths => input?.InputBitDepths;
    public int InputChannelCount => input?.InputChannelCount ?? 0;
    public int OutputChannelCount => output?.OutputChannelCount ?? 0;
    internal bool HasInput => input != null;
    public int OutputSampleRate => output?.OutputSampleRate ?? 0;
    internal IAudioEngine? OutputEngine => output;
    internal string? OpenWasapiOutputDeviceId => (output as WasapiAudioEngine)?.OpenOutputDeviceId;
    internal string? OpenWasapiInputDeviceId => (input as WasapiAudioEngine)?.OpenInputDeviceId;
    internal WasapiSessionDisconnect? WasapiSessionDisconnect =>
        (input as WasapiAudioEngine)?.SessionDisconnect ?? (output as WasapiAudioEngine)?.SessionDisconnect;
    public bool HasActiveOneShotExcitation => output?.HasActiveOneShotExcitation ?? false;
    public string StatusDescription => $"{input?.StatusDescription ?? $"{disconnectedInputBackend} (input disconnected)"} / {output?.StatusDescription ?? "External source (no output)"}";
    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;

    // 【状态字段与并发生命周期】
    // - active：原子运行标志（1 = 活跃，0 = 已停止或正在停止）。用于解决“输入与输出几乎同时出错”
    //   时的竞争，保证联动停机与 EngineStateChanged 事件最多触发一次。
    // - subscribed：记录是否已向子引擎挂接事件，防止重复订阅导致单块数据被转发两次。
    // - playbackLock / playbackOpened：串行化 output 的打开、热更新与关闭，防止输出已关闭后
    //   控制线程仍向其下发 UpdateGenerator，也防止 StopOutput 被并发调用两次。
    private int active;
    private bool subscribed;
    private readonly object playbackLock = new();
    private bool playbackOpened;

    public void Start(SignalPathConfig path, GeneratorConfig generator)
    {
        if (subscribed) Stop();
        // 【静音启动策略】先克隆一份关闭激励的配置（IsEnabled = false）依次启动输出与输入。
        // 只有确认两端都成功开启并处于运行态后，才调用 UpdateGenerator 放出真实波形。
        // 这样做有两个好处：一是避免输入尚未准备好时 DUT 就收到突发测试音；二是若输入端启动失败，
        // 不会让被测扬声器/功放白白响一下。
        var mute = generator.Clone();
        mute.IsEnabled = false;
        if (input != null)
        {
            input.AudioBlockCaptured += ForwardInput;
            input.EngineStateChanged += InputChanged;
        }
        if (output != null) output.EngineStateChanged += OutputChanged;
        subscribed = true;
        try
        {
            lock (playbackLock)
            {
                playbackOpened = output != null;
                output?.Start(path, mute);
            }
            input?.Start(path, mute);
            Interlocked.Exchange(ref active, 1);
            // 极端情况下，某端可能在 Start 刚返回时就立即停止（例如极短 WAV 或刚打开即断线），
            // 此处立刻检查运行态并走正常联动停机，而不是盲目打开发生器。
            if (input?.IsRunning == false) InputChanged(input.StatusDescription);
            else if (output?.IsRunning == false) OutputChanged(output.StatusDescription);
            else UpdateGenerator(generator);
        }
        catch
        {
            Stop();
            throw;
        }
    }

    // 【初学者易踩坑点：独立时钟不可假装同步】
    // 独立输入与输出分属两个时钟域，第 i 个采集样本与第 i 个播放样本之间没有确定的逐样本对应关系。
    // 因此转发数据块时必须把所有依赖同源时钟的元数据全部置空：
    //   ReferenceLeft（同步参考波形）、FileStartOffsets（发生器文件起播点）、
    //   DigitalPattern（逐比特数字码对照）、GeneratorTriggerOffsets（发生器同步触发点）、
    //   WasapiOneShotLatencyFrames（同引擎双工往返延迟估计）。
    // 这样下游 FFT 触发或 FRF 分析器就会明确知道“无同步参考”，不会算出似是而非的假相位。
    private void ForwardInput(StereoAudioBlock block) => AudioBlockCaptured?.Invoke(
        block with { ReferenceLeft = null, FileStartOffsets = null, DigitalPattern = null, GeneratorTriggerOffsets = null,
            WasapiOneShotLatencyFrames = null });

    private void InputChanged(string status)
    {
        // 输入结束（例如 WAV 读到 EOF 或录音设备断开）时，联动停止配对的输出引擎。
        // Interlocked.Exchange 原子把 active 从 1 翻为 0：若已被另一线程置 0，则直接返回避免重入。
        if (input?.IsRunning != false || Interlocked.Exchange(ref active, 0) == 0) return;
        StopOutput();
        EngineStateChanged?.Invoke(status);
    }

    private void OutputChanged(string status)
    {
        // 实际输出发生故障或被拔出时，也联动停止配对采集，保持本次测量会话状态一致。
        // 若处于外部激励模式（output == null），不会注册此回调，不会被误判为故障。
        if (output?.IsRunning != false || Interlocked.Exchange(ref active, 0) == 0) return;
        input?.Stop();
        EngineStateChanged?.Invoke(status);
    }

    public void Stop()
    {
        Interlocked.Exchange(ref active, 0);
        // 手动停止时必须先解除事件订阅，再停止输入与输出。
        // 否则 input.Stop() 触发 InputChanged，又会反向调 StopOutput() 并多发一次 EngineStateChanged。
        if (subscribed)
        {
            if (input != null)
            {
                input.AudioBlockCaptured -= ForwardInput;
                input.EngineStateChanged -= InputChanged;
            }
            if (output != null) output.EngineStateChanged -= OutputChanged;
            subscribed = false;
        }
        // 使用 try/finally 确保即使 input.Stop() 抛异常，输出端仍会被安全静音停止。
        try { input?.Stop(); }
        finally { StopOutput(); }
    }

    private void StopOutput()
    {
        lock (playbackLock)
        {
            // 输出锁把开流、热更新和停流串行化；借助 playbackOpened 标志，每次打开的输出只停止一次。
            if (!playbackOpened) return;
            playbackOpened = false;
            output!.Stop();
        }
    }

    public void UpdateGenerator(GeneratorConfig config)
    {
        lock (playbackLock)
            if (playbackOpened && Volatile.Read(ref active) != 0) output!.UpdateGenerator(config);
    }
    public void UpdateVirtualDut(VirtualDutConfig config) { }
    public void EnqueueOneShotExcitation(double[] monoSamples, int preSilenceSamples = 0, int postSilenceSamples = 0,
        bool enableCh1 = true, bool enableCh2 = true, int secondChannelDelaySamples = 0, double[]? secondChannelSamples = null)
    {
        // 一次性激励只排进当前输出引擎；前后静音与 Ch2 延迟全部按 output.OutputSampleRate 的样本数解释。
        if (output == null) throw new InvalidOperationException("External source has no generator output.");
        output.EnqueueOneShotExcitation(monoSamples,preSilenceSamples,postSilenceSamples,enableCh1,enableCh2,secondChannelDelaySamples,secondChannelSamples);
    }
    public void ClearOneShotExcitation() => output?.ClearOneShotExcitation();
    public void Dispose()
    {
        Stop();
        try { input?.Dispose(); }
        finally { output?.Dispose(); }
    }
}

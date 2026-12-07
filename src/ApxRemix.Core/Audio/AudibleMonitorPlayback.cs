// ============================================================================
// 《模块导读》AudibleMonitorPlayback.cs — 独立耳机/音箱可听监听的设备宿主
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类负责打开并管理一个独立的 Windows WASAPI 共享模式播放端点，把测量采集到的信号
//    （或陷掉基波后的 THD+N 残余噪声）送到工程师的耳机进行实时听诊。
//    上游由主界面/测量会话在用户开启监听时实例化，并把 AudioEngineManager 捕获的音频块
//    喂给暴露出的 Stream（AudibleMonitorStream）；下游驱动 NAudio 的 WasapiOut。
// 2. 直观类比与数据契约：
//    好比专业音频分析仪前面板上的“Monitor 耳机监听插孔”：它是一条完全旁路的单向支路，
//    绝不能反向污染主测量链路。为了保证安全，本类在打开声卡前执行严格的路由冲突校验
//    （ValidateRoute），彻底拦截“数字环回自激啸叫”和“混入测量激励输出”两类事故。
// 3. 推荐阅读顺序：
//    先看 ValidateRoute（理解两条防自激/防污染硬规则）→ 再看构造函数（解析默认端点、
//    构造 AudibleMonitorStream 与共享模式 WasapiOut）→ 最后看 Start 与 Dispose。
// ============================================================================
using ApxRemix.Core.Models;
using NAudio.CoreAudioApi;
using NAudio.Wave;

namespace ApxRemix.Core.Audio;

public sealed class AudibleMonitorPlayback : IDisposable
{
    // 独立的 Windows 渲染端点与共享模式播放器（生命周期由本类完全托管，Dispose 时一并释放）。
    private readonly MMDevice _output;
    private readonly WasapiOut _player;
    // 监听数据入口：上层在采集回调中调用 Stream.Write(block)，播放线程自动从 Stream.Read 拉取音频。
    public AudibleMonitorStream Stream { get; }
    public string OutputName => _output.FriendlyName;
    // 当耳机拔出或 Windows 音频服务中止播放时通知上层关闭监听开关。
    public event Action<string>? Interrupted;

    // 【监听路由安全门禁】
    // 规则 1：WAV 文件离线模式不支持可听监听（防止与离线高速/非实时分析语义混淆）；
    // 规则 2：若测量输入是某个渲染设备的 WASAPI Loopback（前缀 "loopback:"），禁止再把监听送到同一设备，
    //         否则监听声会经系统混音器立即回到测量输入，形成灾难性的数字正反馈啸叫；
    // 规则 3：若主测量输出走 WASAPI，禁止监听与测量共用同一渲染端点，否则共享混音器会把监听声
    //         叠加到发往被测件的测试正弦波上，直接破坏 THD+N 与电平测量结果。
    public static void ValidateRoute(AudioBackendMode backend, string? input, string? measurementOutput, string monitorOutput,
        AudioOutputConnector? outputConnector = null)
    {
        // 防止监听的声音重新进入测量链。同一个数字回环端点会收回自己的监听声，而与测量共用播放端点可能混入激励。
        if (backend == AudioBackendMode.WavFile) throw new InvalidOperationException("File input is unavailable for audible monitoring.");
        if (backend == AudioBackendMode.Wasapi && string.Equals(input,"loopback:"+monitorOutput,StringComparison.OrdinalIgnoreCase))
            throw new InvalidOperationException("Select a monitor output different from the loopback input.");
        if ((outputConnector ?? SignalPathConfig.DefaultOutput(backend)) == AudioOutputConnector.Wasapi &&
            string.Equals(measurementOutput,monitorOutput,StringComparison.OrdinalIgnoreCase))
            throw new InvalidOperationException("Select a separate monitor output so playback does not enter the measurement output.");
    }

    public AudibleMonitorPlayback(string? endpointId, SignalPathConfig path, int rate, AudibleMix mix)
    {
        if (path.BackendMode == AudioBackendMode.WavFile) throw new InvalidOperationException("File input is unavailable for audible monitoring.");
        // 没指定监听端点时采用 Windows 默认多媒体播放设备。
        // 【细节】若测量输出本身也配置为“默认设备”（空字符串），必须先把默认测量设备解析为真实设备 ID，
        // 才能用字符串比对准确发现“两者其实指向同一块声卡”。
        using var devices = new MMDeviceEnumerator();
        _output = endpointId == null ? devices.GetDefaultAudioEndpoint(DataFlow.Render, Role.Multimedia) : devices.GetDevice(endpointId);
        try
        {
            string? measurementOut = path.WasapiOutputDeviceId;
            if (path.EffectiveOutput == AudioOutputConnector.Wasapi && string.IsNullOrWhiteSpace(measurementOut))
            {
                using var defaultOut = devices.GetDefaultAudioEndpoint(DataFlow.Render,Role.Multimedia);
                measurementOut = defaultOut.ID;
            }
            ValidateRoute(path.BackendMode,path.WasapiInputDeviceId,measurementOut,_output.ID,path.EffectiveOutput);
            // 以当前采集采样率 Fs 构造监听流，再由共享模式 WasapiOut（事件驱动、40 ms 缓冲）送往耳机。
            // 使用 Shared 模式是因为监听只供人耳听辨，Windows 混音器会自动处理耳机硬件与 Fs 之间的重采样。
            Stream = new AudibleMonitorStream(rate) { Mix=mix };
            _player = new WasapiOut(_output,AudioClientShareMode.Shared,true,40);
            try
            {
                _player.Init(Stream);
                _player.PlaybackStopped += OnStopped;
            }
            catch { _player.Dispose(); throw; }
        }
        catch { _output.Dispose(); throw; }
    }
    public void Start() => _player.Play();
    private void OnStopped(object? sender, StoppedEventArgs e) => Interrupted?.Invoke(e.Exception?.Message ?? "Playback ended.");
    public void Dispose()
    {
        // 手动关闭监听前先解除 PlaybackStopped 订阅，避免正常释放被上层误报为“耳机意外中断”。
        _player.PlaybackStopped -= OnStopped;
        try { _player.Dispose(); } finally { _output.Dispose(); }
    }
}

// ============================================================================
// 《模块导读》OriginalWasapiStream.cs — Windows WASAPI 独占模式事件驱动底层流与实时泵
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本文件实现了面向高精度音频测量的 Windows WASAPI 独占（Exclusive）、事件驱动
//    （EventCallback）单端点音频流，以及支持单工/双工共享的实时线程事件泵
//    OriginalWasapiEventPump。上游仅由 WasapiAudioEngine 调用；下游直接对接 Windows
//    Core Audio COM 接口（IAudioClient / IAudioCaptureClient / IAudioRenderClient /
//    IAudioSessionControl）与多媒体实时调度库 avrt.dll（MMCSS "Pro Audio"）。
// 2. 直观类比与数据契约：
//    普通共享模式 WASAPI 相当于把声音送进 Windows 系统总调音台，经过浮点混音和重采样；
//    而本类建立的是“应用内存直通声卡硬件 DMA 缓冲”的独占直连管道，彻底绕开系统混音器，
//    实现位准确整数 PCM 传输与可预测的双缓冲往返延迟（供 Continuous Sweep 对齐使用）。
// 3. 推荐阅读顺序：
//    先看 OriginalWasapiStream 构造函数与 InitialDuration（理解独占缓冲对齐协商流程）
//    → 再看 CapturePort / PlaybackPort / StartDuplex（理解首包静音预热与双工单线程服务）
//    → 再看 Dispose / Finish / Release（理解跨线程 COM 资源安全释放）
//    → 最后看 OriginalWasapiEventPump（理解 MMCSS "Pro Audio" 线程与事件响应优先级）。
// ============================================================================
using System.Runtime.InteropServices;
using NAudio.CoreAudioApi;
using NAudio.CoreAudioApi.Interfaces;
using NAudio.Wave;

namespace ApxRemix.Core.Audio;

// Windows Audio measurement connector, one exclusive event-driven endpoint.
internal sealed class OriginalWasapiStream : IDisposable
{
    // Windows HRESULT: AUDCLNT_E_BUFFER_SIZE_NOT_ALIGNED。独占模式下若请求周期不满足驱动硬件对齐要求，
    // IAudioClient.Initialize 会返回该错误码，随后通过读取对齐后的 BufferSize 二次初始化即可成功。
    private const int BufferSizeNotAligned = unchecked((int)0x88890019);
    // EventCallback：由硬件周期中断触发内核事件 _bufferReady，避免定时器轮询抖动；
    // NoPersist：会话关闭后不向 Windows 持久化音量等会话状态。
    private const AudioClientStreamFlags Flags = AudioClientStreamFlags.EventCallback | AudioClientStreamFlags.NoPersist;

    // 【状态字段与跨线程释放契约】
    // _finished（工作线程退出时置 true）、_disposed（调用方 Dispose 时置 true）和 _released（COM 已释放）
    // 共同由 _gate 保护：只有当“工作线程已结束”与“调用方已请求释放”同时满足时才执行 Release()，
    // 防止主线程提前销毁正在被实时线程等待的 _bufferReady 句柄或 COM 客户端。
    private readonly object _gate = new();
    private readonly AutoResetEvent _bufferReady = new(false);
    private readonly AudioClient _client;
    private readonly bool _capture;
    private IAudioSessionControl? _session;
    private AudioSessionEventsCallback? _sessionEvents;
    private readonly OriginalWasapiDisconnect _disconnect;
    private OriginalWasapiEventPump? _pump;
    private bool _finished;
    private bool _disposed;
    private bool _released;
    public WaveFormat Format { get; }
    public int SampleRate => Format.SampleRate;
    // BufferFrames：驱动实际分配的硬件单次缓冲帧数；
    // ReportedBufferFrames：用于扫频往返延迟估算的名义缓冲帧数（见 WasapiSweepStart.InputOffsetFrames）。
    public int BufferFrames { get; }
    public int ReportedBufferFrames { get; }

    public OriginalWasapiStream(MMDevice device, WaveFormat format, bool capture)
    {
        Format = format;
        _capture = capture;
        // 监听 Windows 音频会话断连回调（如拔掉 USB 声卡或设备独占权被抢占），第一时间唤醒事件泵停止。
        _disconnect = new OriginalWasapiDisconnect(() => Volatile.Read(ref _pump)?.Stop());
        try
        {
            var rawClient = ActivateClient(device.ID);
            _client = new AudioClient(rawClient);
            // DefaultDevicePeriod 单位为 100 ns tick（10,000 ticks = 1 ms）；查询失败时回退到 3 ms（30,000 ticks）。
            long period;
            try { period = _client.DefaultDevicePeriod; }
            catch (COMException) { period = 30_000; }
            long duration = InitialDuration(format.SampleRate, period);
            try
            {
                // 独占事件驱动要求 bufferDuration 与 periodicity 传相同值（duration, duration）。
                Initialize(duration);
                ReportedBufferFrames = (int)(format.SampleRate * duration / TimeSpan.TicksPerSecond);
            }
            catch (COMException ex) when (ex.HResult == BufferSizeNotAligned)
            {
                // 【两步硬件对齐协商】驱动拒绝首次时长后，_client.BufferSize 会给出其要求的对齐帧数；
                // 将其换算回 100 ns tick 重新 Initialize 即可打开设备。
                int alignedFrames = _client.BufferSize;
                Initialize((long)alignedFrames * TimeSpan.TicksPerSecond / format.SampleRate);
                ReportedBufferFrames = alignedFrames;
            }
            BufferFrames = _client.BufferSize;
            if (BufferFrames <= 0) throw new InvalidOperationException("The exclusive audio endpoint returned an empty buffer.");
            // 把内核自动复位事件句柄交给 WASAPI：每次硬件 DMA 准备好可读写缓冲时，系统自动 Set 该事件。
            _client.SetEventHandle(_bufferReady.SafeWaitHandle.DangerousGetHandle());
            Marshal.ThrowExceptionForHR(rawClient.GetService(typeof(IAudioSessionControl).GUID, out var service));
            _session = (IAudioSessionControl)service;
            var events = new AudioSessionEventsCallback(_disconnect);
            Marshal.ThrowExceptionForHR(_session.RegisterAudioSessionNotification(events));
            _sessionEvents = events;
        }
        catch
        {
            Release();
            throw;
        }

        void Initialize(long duration) =>
            _client.Initialize(AudioClientShareMode.Exclusive, Flags, duration, duration, format, Guid.Empty);
    }

    // 计算独占流初始缓冲时长（单位：100 ns tick）：
    // 先把设备默认周期向上取整到整帧 periodFrames = ceil(Fs · devicePeriod / 1e7)，
    // 再取双倍周期 2 · periodFrames 换算回 tick，为双缓冲乒乓交换留足余量。
    internal static long InitialDuration(int sampleRate, long devicePeriod)
    {
        const long ticks = TimeSpan.TicksPerSecond;
        long periodFrames = checked((sampleRate * devicePeriod + ticks - 1) / ticks);
        return checked(2 * periodFrames * ticks) / sampleRate;
    }

    public void StartCapture(Action<byte[]?, int, int> packet, Action<Exception?> stopped)
    {
        lock (_gate) Start([CapturePort(packet, stopped)], [this]);
    }

    // 构造采集端口服务闭包：每次内核事件就绪时从 AudioCaptureClient 取出 DMA 指针，
    // 拷贝到托管 byte[] 后在 finally 中务必 ReleaseBuffer，否则硬件采集环会锁死停滞。
    private OriginalWasapiEventPump.Port CapturePort(Action<byte[]?, int, int> packet, Action<Exception?> stopped)
    {
        if (!_capture) throw new InvalidOperationException("This is a render endpoint.");
        return Port(() =>
        {
            var capture = _client.AudioCaptureClient;
            return () =>
            {
                var data = capture.GetBuffer(out int frames, out var flags);
                try { DeliverCapturePacket(data, frames, Format.BlockAlign, flags, packet); }
                finally { capture.ReleaseBuffer(frames); }
            };
        }, stopped);
    }

    internal static void DeliverCapturePacket(IntPtr data, int frames, int blockAlign, AudioClientBufferFlags flags,
        Action<byte[]?, int, int> packet)
    {
        // SamplesAcquired forwards a null plane for a missing pointer or an empty packet.
        // The pointer and length determine the payload even when SILENT is set.
        // 与 APx 原版 Windows Audio 一致：仅当非空指针且帧数 > 0 时拷贝原始字节；
        // 即使驱动置位 SILENT 标志，仍按真实指针与帧数转发有效载荷。
        byte[]? bytes = null;
        if (data != IntPtr.Zero && frames > 0)
        {
            bytes = new byte[checked(frames * blockAlign)];
            Marshal.Copy(data, bytes, 0, bytes.Length);
        }
        packet(bytes, frames, (int)flags);
    }

    public void StartPlayback(IWaveProvider provider, Action<Exception?> stopped)
    {
        lock (_gate) Start([PlaybackPort(provider, stopped)], [this]);
    }

    // 全双工启动：将播放端口与采集端口放进同一个 OriginalWasapiEventPump 单线程事件泵中，
    // 且把 output 排在 input 前面（先启渲染时钟，且事件竞争时优先服务渲染防爆音）。
    // 这样输出触发一次性 Chirp 与读取下一次采集包运行在同一线程内，建立起确定性的先后顺序。
    public static void StartDuplex(OriginalWasapiStream output, IWaveProvider provider,
        OriginalWasapiStream input, Action<byte[]?, int, int> packet, Action<OriginalWasapiStream, Exception?> stopped)
    {
        lock (output._gate)
        lock (input._gate)
        {
            Start([output.PlaybackPort(provider, ex => stopped(output, ex)), input.CapturePort(packet, ex => stopped(input, ex))],
                [output, input]);
        }
    }

    // 构造播放端口服务闭包：预分配固定大小的托管缓冲 bytes（BufferFrames * BlockAlign），
    // 启动前先向硬件预填一包全零静音（Priming），随后每次就绪从 provider 拉取发生器 PCM 写入 DMA。
    private OriginalWasapiEventPump.Port PlaybackPort(IWaveProvider provider, Action<Exception?> stopped)
    {
        if (_capture) throw new InvalidOperationException("This is a capture endpoint.");
        var bytes = new byte[checked(BufferFrames * Format.BlockAlign)];
        return Port(() =>
        {
            var render = _client.AudioRenderClient;
            // StartRender primes one complete zero-filled packet before starting the client.
            WritePacket(render, null);
            return () => WritePacket(render, provider);
        }, stopped);

        void WritePacket(AudioRenderClient render, IWaveProvider? source)
        {
            var destination = render.GetBuffer(BufferFrames);
            // 默认标记 Silent，只有完整把数据拷入 DMA 缓冲后才清为 None；若 provider.Read 抛异常，
            // finally 仍会归还静音缓冲，避免硬件重复播放残留脏数据发出刺耳啸叫。
            var flags = AudioClientBufferFlags.Silent;
            try
            {
                if (source != null)
                {
                    int used = source.Read(bytes, 0, bytes.Length);
                    bytes.AsSpan(used).Clear();
                }
                Marshal.Copy(bytes, 0, destination, bytes.Length);
                flags = AudioClientBufferFlags.None;
            }
            finally { render.ReleaseBuffer(BufferFrames, flags); }
        }
    }

    private OriginalWasapiEventPump.Port Port(Func<Action> prepare, Action<Exception?> stopped) =>
        new(_bufferReady, prepare, _client.Start, () => { _client.Stop(); _client.Reset(); },
            () => _disconnect.Error, Finish, stopped);

    private static void Start(OriginalWasapiEventPump.Port[] ports, OriginalWasapiStream[] streams)
    {
        foreach (var stream in streams)
        {
            ObjectDisposedException.ThrowIf(stream._disposed, stream);
            if (stream._pump != null) throw new InvalidOperationException("The exclusive stream has already started.");
        }
        var pump = new OriginalWasapiEventPump(ports);
        foreach (var stream in streams) Volatile.Write(ref stream._pump, pump);
        pump.Start();
    }

    private void Finish()
    {
        lock (_gate)
        {
            _finished = true;
            if (_disposed) Release();
        }
    }

    public void Stop() => Volatile.Read(ref _pump)?.Stop();

    public void Dispose()
    {
        OriginalWasapiEventPump? pump;
        lock (_gate)
        {
            if (_released) return;
            _disposed = true;
            if (_finished) { Release(); return; }
            pump = _pump;
            if (pump == null) { Release(); return; }
        }
        pump.Stop();
        pump.Join();
    }

    // 释放顺序遵循严格反向依赖：先反注册会话事件回调，再释放 COM 会话对象，
    // 最后释放 AudioClient 与内核事件句柄 _bufferReady，每一步都包在 try/finally 防资源泄漏。
    private void Release()
    {
        if (_released) return;
        _released = true;
        try
        {
            if (_sessionEvents != null) _session?.UnregisterAudioSessionNotification(_sessionEvents);
        }
        catch (COMException) { } // A disconnected Windows Audio service may already have released the session.
        finally
        {
            try
            {
                if (_session != null) Marshal.ReleaseComObject(_session);
            }
            finally
            {
                try { _client?.Dispose(); }
                finally { _bufferReady.Dispose(); }
            }
        }
    }

    // 【为何手写 COM 激活而非直接用 NAudio 的 MMDevice.AudioClient】
    // NAudio 的 AudioClient 封装隐藏了原始 IAudioClient.GetService 接口。这里通过 Windows MMDeviceEnumerator
    // CLSID 直接激活 IAudioClient，保证随后注册的 IAudioSessionControl 断连通知精确绑定在当前音频会话上。
    private static IAudioClient ActivateClient(string id)
    {
        var classId = new Guid("BCDE0395-E52F-467C-8E3D-C4579291692E");
        var enumerator = (IEndpointEnumerator)Activator.CreateInstance(Type.GetTypeFromCLSID(classId, throwOnError: true)!)!;
        try
        {
            Marshal.ThrowExceptionForHR(enumerator.GetDevice(id, out var endpoint));
            try
            {
                var iid = typeof(IAudioClient).GUID;
                Marshal.ThrowExceptionForHR(endpoint.Activate(ref iid, 1, IntPtr.Zero, out var client));
                return (IAudioClient)client;
            }
            finally { Marshal.ReleaseComObject(endpoint); }
        }
        finally { Marshal.ReleaseComObject(enumerator); }
    }

    [ComImport, Guid("A95664D2-9614-4F35-A746-DE8DB63617E6"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface IEndpointEnumerator
    {
        [PreserveSig] int EnumAudioEndpoints(int flow, uint mask, out IntPtr devices);
        [PreserveSig] int GetDefaultAudioEndpoint(int flow, int role, out IEndpoint device);
        [PreserveSig] int GetDevice([MarshalAs(UnmanagedType.LPWStr)] string id, out IEndpoint device);
    }

    [ComImport, Guid("D666063F-1587-4E43-81F1-B948E807363F"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface IEndpoint
    {
        [PreserveSig] int Activate(ref Guid iid, uint context, IntPtr activation,
            [MarshalAs(UnmanagedType.IUnknown)] out object client);
    }
}

// 封装 Windows 音频会话断开原因（如设备拔出、独占模式被抢占、音频服务重启等）。
internal sealed class WasapiSessionDisconnectedException(AudioSessionDisconnectReason reason)
    : InvalidOperationException($"Windows Audio session disconnected ({reason}).");

// Windows 会话事件接收器：仅关心 OnSessionDisconnected，记录首次断连异常后立即触发 wake() 终止事件泵。
internal sealed class OriginalWasapiDisconnect(Action wake) : IAudioSessionEventsHandler
{
    private Exception? _error;
    public Exception? Error => Volatile.Read(ref _error);
    public void OnSessionDisconnected(AudioSessionDisconnectReason reason)
    {
        var error = new WasapiSessionDisconnectedException(reason);
        if (Interlocked.CompareExchange(ref _error, error, null) == null) wake();
    }
    public void OnVolumeChanged(float volume, bool isMuted) { }
    public void OnDisplayNameChanged(string displayName) { }
    public void OnIconPathChanged(string iconPath) { }
    public void OnChannelVolumeChanged(uint channelCount, IntPtr newVolumes, uint channelIndex) { }
    public void OnGroupingParamChanged(ref Guid groupingId) { }
    public void OnStateChanged(AudioSessionState state) { }
}

// 【独占 WASAPI 实时事件泵】
// 负责在一条高优先级 "Pro Audio" 后台线程中循环等待内核事件（停机信号 + 各个端点的 DMA 就绪信号）。
// 注意：本线程只应做极轻量级的字节搬运与发生器填包，采集侧的重型 DSP 分析会立即交由 WasapiCaptureQueue 异步处理。
internal sealed class OriginalWasapiEventPump(OriginalWasapiEventPump.Port[] ports)
{
    internal sealed record Port(WaitHandle Ready, Func<Action> Prepare, Action Start, Action Stop,
        Func<Exception?> DisconnectError, Action Finished, Action<Exception?> ReportError);
    private readonly ManualResetEvent _stop = new(false);
    private readonly object _gate = new();
    private readonly Action[] _service = new Action[ports.Length];
    private Thread? _worker;
    private bool _done;

    public void Start()
    {
        int started = 0;
        try
        {
            // 先逐端口准备（获取 Render/CaptureClient、渲染端预填静音包），再按顺序启动硬件时钟。
            for (int i = 0; i < ports.Length; i++)
            {
                _service[i] = ports[i].Prepare();
                if (ports[i].DisconnectError() is { } error) throw error;
            }
            // 双工同开时按 ports 顺序先启动渲染时钟，再启动采集时钟。
            foreach (var port in ports) { port.Start(); started++; }
            _worker = new Thread(Run) { Name = "WASAPI exclusive audio", IsBackground = true };
            _worker.Start();
        }
        catch
        {
            _worker = null;
            for (int i = started - 1; i >= 0; i--)
            {
                // 启动中途失败时逆序回滚停止已启动的端口，同时保留原始启动异常向上抛出。
                try { ports[i].Stop(); } catch (Exception) { }
            }
            Finish();
            throw;
        }
    }

    private void Run()
    {
        int selected = 0;
        Exception? fault = null;
        IntPtr scheduler = IntPtr.Zero;
        try
        {
            // 向 Windows MMCSS（多媒体类调度服务）注册为 "Pro Audio" 实时音频线程并提升线程优先级，
            // 防止普通后台任务抢占 CPU 导致声卡 DMA 错过周期。
            scheduler = AvSetMmThreadCharacteristics("Pro Audio", out _);
            if (scheduler != IntPtr.Zero) AvSetMmThreadPriority(scheduler, 1);
            // WaitHandle.WaitAny 在多个事件同时就绪时总是返回最小下标，因此监听优先级严格为：
            //   0 = _stop（立刻响应停机） > 1 = render（优先喂饱 DAC 防爆音） > 2 = capture（取走 ADC 录音包）。
            WaitHandle[] events = [_stop, .. ports.Select(port => port.Ready)];
            while (true)
            {
                int signalled = WaitHandle.WaitAny(events);
                if (signalled == 0) break;
                selected = signalled - 1;
                // 0x88890018 = AUDCLNT_E_BUFFER_EMPTY：偶发事件唤醒但尚无完整采集包时属于正常现象，直接跳过等待下次。
                try { _service[selected](); }
                catch (COMException ex) when (ex.HResult == unchecked((int)0x88890018)) { } // No packet at this wake.
            }
        }
        catch (Exception ex) { fault = ex; }
        finally
        {
            if (scheduler != IntPtr.Zero) AvRevertMmThreadCharacteristics(scheduler);
            for (int i = 0; i < ports.Length; i++)
            {
                try { ports[i].Stop(); }
                catch (Exception ex)
                {
                    if (fault == null) { selected = i; fault = ex; }
                }
            }
            Finish();
        }
        // 优先上报明确的会话断连异常（如设备被拔出），其次再上报循环内捕获的运行时故障。
        foreach (var port in ports)
        {
            if (port.DisconnectError() is not { } disconnect) continue;
            port.ReportError(disconnect);
            return;
        }
        if (fault != null) ports[selected].ReportError(fault);
    }

    private void Finish()
    {
        lock (_gate) { _done = true; _stop.Dispose(); }
        foreach (var port in ports) port.Finished();
    }

    public void Stop()
    {
        lock (_gate) { if (!_done) _stop.Set(); }
    }

    public void Join()
    {
        var worker = _worker;
        // 防止工作线程自己在异常回调里调用 Dispose -> Join 导致自死锁。
        if (worker != Thread.CurrentThread) worker?.Join();
    }

    [DllImport("avrt.dll", CharSet = CharSet.Unicode, EntryPoint = "AvSetMmThreadCharacteristicsW", ExactSpelling = true)]
    private static extern IntPtr AvSetMmThreadCharacteristics(string taskName, out uint taskIndex);
    [DllImport("avrt.dll")]
    private static extern bool AvSetMmThreadPriority(IntPtr handle, int priority);
    [DllImport("avrt.dll")]
    private static extern bool AvRevertMmThreadCharacteristics(IntPtr handle);
}

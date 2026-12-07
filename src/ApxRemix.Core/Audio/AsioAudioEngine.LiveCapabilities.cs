// ============================================================================
// 《模块导读》AsioAudioEngine.LiveCapabilities.cs — 运行中 ASIO 驱动的同线程实时能力快照
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：UI 设置面板或测量会话管理器（在音频流运行期间，需要刷新驱动当前的通道、缓冲与时钟状态）。
//    - 下游：直接读取当前已打开的 NAudio AsioDriver COM 对象（属于 AsioAudioEngine 的 partial 分布类）。
//    - 解决的问题：在不中断当前音频流、且不违反 COM 单线程单元（STA）亲和性规则的前提下，
//      安全读取驱动的最新硬件能力快照。
//
// 2. 直观类比与底层契约（具象消退）：
//    - 绝大多数 Windows ASIO 驱动本质上是 STA（Single-Threaded Apartment）COM 组件，
//      就像一把只认“创建它的那条线程”作为钥匙的锁：如果后台线程直接去问驱动要时钟或通道表，
//      轻则报错，重则卡死或触发原生崩溃。
//    - 因此本模块记录了创建驱动时的托管线程 ID（_ownerThreadId），仅当调用方正好位于同一线程且驱动仍在运行
//      时才执行实时查询；否则返回 null，提醒上层回退到缓存能力。
//
// 3. 推荐阅读顺序：
//    _ownerThreadId 字段 -> ReadLiveCapabilities（线程亲和与运行态守卫） -> ReadDriverSnapshot（统一快照拼装）。
// ============================================================================
using NAudio.Wave.Asio;

namespace ApxRemix.Core.Audio;

public sealed partial class AsioAudioEngine
{
    // 记录在 StartDriver 中创建并初始化原生 COM 驱动的托管线程 ID。
    // 生命周期：随 StartDriver 写入，供后续同线程实时查询校验，不涉及跨帧音频处理。
    private int _ownerThreadId;

    /// <summary>Reads the open native driver on its creating thread. Returns null if that session is unavailable.</summary>
    // 在驱动创建线程上实时读取当前运行会话的硬件能力快照。
    // 返回值：若驱动未打开、流已停止、调用方不在创建线程、或查询过程中驱动同步触发了 Reset 导致停流，则返回 null。
    // 关键细节：
    //   1) 32 位 ApxLoopbackHost 拥有独立进程与独立会话，不在 OpenDrivers 表中，此处直接返回 null；
    //   2) 查询复用了启动时已缓存的 SupportedRates，避免运行期间反复调用 canSampleRate 惊扰硬件时钟锁相环；
    //   3) 查询返回前再次检查 open.IsRunning，因为某些驱动在回答 getChannels/getBufferSize 时可能同步发出 ResetRequest。
    public static AsioDriverCapabilities? ReadLiveCapabilities(string driver)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(driver);
        // The x86 loopback host owns a separate session outside OpenDrivers.
        lock (OpenDrivers)
        {
            if (!OpenDrivers.TryGetValue(driver, out var open) || !open.IsRunning ||
                open._ownerThreadId != Environment.CurrentManagedThreadId || open._driver is not { } native)
                return null;

            // The stream's actual buffers and formats remain in use until its owner reopens it.
            // A driver can deliver a reset synchronously while answering one of these queries.
            var snapshot = ReadDriverSnapshot(native, open._capabilities!.SupportedRates);
            return open.IsRunning ? snapshot : null;
        }
    }

    // 从已初始化的原生 AsioDriver 采集通道数、缓冲极限、逐通道信息与时钟表，组装为 AsioDriverCapabilities。
    // 同时被离线能力查询（GetDriverCapabilities）和在线快照（ReadLiveCapabilities）复用。
    private static AsioDriverCapabilities ReadDriverSnapshot(AsioDriver native, int[]? supportedRates = null)
    {
        native.GetChannels(out int inputCount, out int outputCount);
        native.GetBufferSize(out int min, out int max, out int preferred, out int step);
        var inputs = Enumerable.Range(0, inputCount).Select(i => native.GetChannelInfo(i, true)).ToArray();
        var outputs = Enumerable.Range(0, outputCount).Select(i => native.GetChannelInfo(i, false)).ToArray();
        return ReadCapabilities(native, inputs, outputs, new AsioBufferLimits(min, max, preferred, step), supportedRates);
    }
}

// ============================================================================
// 《模块导读》AsioCallbackSignals.cs — ASIO 异步驱动事件消息（asioMessage）协议解码与宿主通知桥
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：原生 ASIO 驱动在运行期间异步调用的回调 pasioMessage / psampleRateDidChange。
//    - 下游：AsioAudioEngine，用于响应驱动重置、外部采样率变更和硬件延迟刷新。
//    - 解决的问题：统一翻译 Steinberg ASIO 2.0 的整型消息选择器（Selector）。
//
// 2. 直观类比与数据契约（具象消退）：
//    - 可以把 asioMessage 想象成声卡驱动发给宿主的“控制信号电报”：当用户在声卡控制面板突然改了缓冲大小、
//      拔插了时钟线或外部 SPDIF 切换了采样率时，驱动会立即发来一封电报（selector 编号）。
//    - 协议核心编号（Steinberg ASIO 2.0 规范）：
//        selector == 1 (kAsioSelectorSupported)：驱动探询“你支持 value 号消息吗？”（返回 1 支持 / 0 不支持）
//        selector == 2 (kAsioEngineVersion)    ：回报本宿主实现的 ASIO 协议版本（返回 2 表示 ASIO 2.0）
//        selector == 3 (kAsioResetRequest)     ：驱动要求宿主停止并重新打开音频流（如缓冲长度已变）
//        selector == 6 (kAsioLatenciesChanged) ：驱动通知输入/输出硬件延迟已更新，需重新调用 getLatencies
//        selector == 7 (kAsioSupportsTimeInfo) ：确认支持带时间戳的 bufferSwitchTimeInfo 回调（返回 1）
//
// 3. 推荐阅读顺序：
//    AsioDriverChangeKind -> AsioCallbackSignals.Message。
// ============================================================================
using System;

namespace ApxRemix.Core.Audio
{
    // 描述由 ASIO 驱动主动发起的会话中断类型：要求重置流（Reset）或外部改变了采样率（RateChanged）。
    public enum AsioDriverChangeKind { Reset, RateChanged }

    internal static class AsioCallbackSignals
    {

        // 统一分发 Steinberg ASIO 2.0 的 asioMessage 回调。
        // 参数：
        //   selector — ASIO 消息类型编号；
        //   value    — 随消息附带的整数参数（在 selector == 1 时代表被探询的目标选择器编号）；
        //   reset    — 收到 kAsioResetRequest(3) 时触发的轻量通知回调（绝不可在内部同步调用 driver.Stop/Dispose！）；
        //   latency  — 收到 kAsioLatenciesChanged(6) 时触发的延迟刷新回调。
        // 关键设计细节：
        //   selector == 1 中刻意不声明支持 value == 4（kAsioBufferSizeChange），这样驱动在缓冲改变时会统一退化为
        //   发送 value == 3（kAsioResetRequest），由上层走完整的停流/重建路径，避免原地变更缓冲尺寸引发竞态。
        internal static int Message(int selector, int value, Action reset, Action latency)
        {
            switch (selector)
            {
                // 声明支持：2(EngineVersion)、3(ResetRequest)、5(ResyncRequest)、6(LatenciesChanged)、7(TimeInfo)、8(TimeCode)。
                case 1: return value == 2 || value == 3 || value == 5 || value == 6 || value == 7 || value == 8 ? 1 : 0;
                case 2: return 2;
                case 3: reset(); return 1;
                case 6: latency(); return 1;
                case 7: return 1;
                default: return 0;
            }
        }
    }
}

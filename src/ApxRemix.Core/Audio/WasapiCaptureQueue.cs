// ============================================================================
// 《模块导读》WasapiCaptureQueue.cs — WASAPI 独占采集线程与 DSP 分析线程的解耦队列
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类是专供 WASAPI 独占采集会话使用的单消费者 FIFO 异步队列。
//    上游由 WasapiAudioEngine 在 OriginalWasapiEventPump 高优先级实时线程中调用 Enqueue()
//    投递刚解码好的 StereoAudioBlock；下游由本类自建的后台线程（"WASAPI capture analysis"）
//    依次出队并调用 publish(packet)，推进 AudioEngineManager 的实时测量链、环形缓冲与录盘。
// 2. 直观类比与数据契约：
//    可以把它想象成行李转盘：高优先级的声卡硬件服务线程（"Pro Audio"）只负责把刚从声卡 DMA
//    缓冲搬出来的样本包丢上转盘（微秒级操作）就立刻返回响应下一次硬件中断；而耗时可能波动的
//    DSP 滤波、FFT、锁竞争与磁盘 WAV 写入则交给转盘另一端的后台线程从容处理。
//    为什么必须解耦？在 WASAPI 独占双工模式下，播放与录音共享同一个实时事件泵线程，单次硬件
//    周期往往只有 3~10 ms。若在事件泵里直接执行上层测量回调，哪怕偶发一次 15 ms 的 GC 或锁等待，
//    就会立刻导致声卡硬件缓冲溢出（录音丢帧）或渲染断音（播放爆音）。
// 3. 推荐阅读顺序：
//    全文仅 60 余行，从构造函数（消费者主循环）→ Enqueue（生产者无阻塞入队）→ Cancel / Dispose
//    （安全清空与防自死锁退出）顺序通读即可。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

// One exclusive capture session owns its queue. Measurements may run longer than a device period.
internal sealed class WasapiCaptureQueue : IDisposable
{
    // FIFO 音频块队列（同时兼作 Monitor.Wait / Monitor.Pulse 的锁对象）。
    private readonly Queue<StereoAudioBlock> _packets = new();
    // 独立的顺序消费线程，保证严格按照采集先后顺序向 AudioEngineManager 投递 StereoAudioBlock。
    private readonly Thread _consumer;
    // 停止标志（受 _packets 锁保护）；置为 true 后拒绝新包入队并唤醒等待中的消费线程退出。
    private bool _stopped;

    public WasapiCaptureQueue(Action<StereoAudioBlock> publish, Action<Exception> fault)
    {
        _consumer = new Thread(() =>
        {
            try
            {
                while (true)
                {
                    StereoAudioBlock packet;
                    lock (_packets)
                    {
                        // 队列为空且未停止时休眠等待，零 CPU 空转；被 Pulse 唤醒后用 while 复查条件防虚假唤醒。
                        while (!_stopped && _packets.Count == 0) Monitor.Wait(_packets);
                        if (_stopped) return;
                        packet = _packets.Dequeue();
                    }
                    // 【关键】在释放 _packets 锁之后才调用上层 publish(packet)，
                    // 确保即使上层测量耗时较长，硬件回调线程的 Enqueue() 也绝不会被阻塞。
                    publish(packet);
                }
            }
            catch (Exception ex)
            {
                // 若下游分析抛出未捕获异常，立刻取消队列并通知 WasapiAudioEngine 停流上报故障。
                Cancel();
                fault(ex);
            }
        }) { IsBackground = true, Name = "WASAPI capture analysis" };
        _consumer.Start();
    }

    // 生产者入口（由 WASAPI 实时事件泵线程调用）：O(1) 入队并唤醒消费者，立刻返回。
    public void Enqueue(StereoAudioBlock packet)
    {
        lock (_packets)
        {
            if (_stopped) return;
            _packets.Enqueue(packet);
            Monitor.Pulse(_packets);
        }
    }

    // 立即丢弃尚未处理的积压块并唤醒阻塞在 Monitor.Wait 上的消费线程，使其尽快退出循环。
    public void Cancel()
    {
        lock (_packets)
        {
            _stopped = true;
            _packets.Clear();
            Monitor.Pulse(_packets);
        }
    }

    public void Dispose()
    {
        Cancel();
        // 【防自死锁守卫】若某次故障路径是在 _consumer 线程自身的 fault(ex) 回调里间接触发 Dispose，
        // 不能调用 _consumer.Join() 自己等自己退出。
        if (Thread.CurrentThread != _consumer) _consumer.Join();
    }
}

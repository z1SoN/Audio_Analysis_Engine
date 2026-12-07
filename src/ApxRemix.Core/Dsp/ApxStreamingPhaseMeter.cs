// ============================================================================
// 《模块导读》 ApxStreamingPhaseMeter.cs —— 驱动任意分块到 20 Hz 固定报告窗口的相位表适配器
// ============================================================================
// 【内核定位】
//   - 上游：声卡回调（ASIO/WASAPI 块长常见为 64、128、256、480、512 样本，每次甚至可能不同）。
//   - 下游：ApxPhaseMeter 与对外发布的 Latest（ApxRealtimeReading 快照）。
//   - 解决的问题：硬件音频回调的块长与仪表读数率（20 readings/s，即每 50 ms 一读数）完全解耦。
//     如果每次回调直接 Read()，换个 ASIO 缓冲区大小就会改变 RMS 反馈门限的刷新节拍，
//     导致读数随驱动设置漂移；本类用固定长度环形/凑帧缓冲确保“外部不管怎么分块，内部读数一模一样”。
//
// 【直观类比 → 数据契约】
//   像一个容量固定为 Fs / 20 样本的量杯（48 kHz 下 2400 样本 = 50 ms）：
//   每次驱动倒进任意一口音频，凑满一整杯就统一交给 _meter.Process + Read 结算一次并倒空量杯，
//   多出来的余量留作下一杯的杯底。
//
// 【推荐阅读顺序】
//   1. 看构造函数：确认窗长 = Fs / 20（样本数）。
//   2. 看 Process 循环：理解 _pending 与 _processed 的含义（凑帧偏移 vs 全局绝对样本序号）。
// ============================================================================
// 相位表有自己的报告节奏，驱动回调的长度却由设备决定。这个外层凑齐报告区间再调用 ApxPhaseMeter，便于给实时采集与逐帧对照使用。
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>Reblocks arbitrary device callbacks into continuous 20 readings/s AP acquisitions.</summary>
public sealed class ApxStreamingPhaseMeter
{
    private readonly ApxPhaseMeter _meter;
    // 固定长度的凑帧缓冲区（容量 = Fs / 20 样本，对应 50 ms 报告窗口）。
    private readonly double[] _left, _right;
    private int _pending;     // 当前窗口已装入但尚未结算的样本数（0 <= _pending < _left.Length）
    private long _processed;  // 自流启动以来累计送入的全局样本总数（单位：samples），标定每次读数的时间坐标
    public int SampleRate { get; }
    public ApxRealtimeReading? Latest { get; private set; }

    // 以约每秒 20 次的节拍建表，缓冲长度按采样率整数除以 20 取样本数。
    public ApxStreamingPhaseMeter(int sampleRate)
    {
        SampleRate = sampleRate;
        _meter = new(sampleRate, 20);
        _left = new double[sampleRate / 20]; _right = new double[_left.Length];
    }

    // 音频回调可以任意分块（甚至单次传入大于或小于 50 ms 的数据）。
    // 左右声道同步填满一个报告缓冲，未填满的尾部留在 _left/_right[0.._pending) 等待下一次调用。
    // 【初学者易踩坑】若输入块不足一整窗，Latest 不会更新（首次满窗前为 null），这是正常的凑帧延迟。
    public void Process(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
    {
        int count = Math.Min(left.Length, right.Length);
        int offset = 0;
        while (offset < count)
        {
            int take = Math.Min(_left.Length - _pending, count - offset);
            left.Slice(offset, take).CopyTo(_left.AsSpan(_pending));
            right.Slice(offset, take).CopyTo(_right.AsSpan(_pending));
            _pending += take; offset += take; _processed += take;
            // 每满一窗才读取并更新 Latest。_processed 标出该读数结束在整个流中的样本位置。
            if (_pending == _left.Length)
            {
                _meter.Process(_left, _right);
                Latest = new(_meter.Read(), _processed, SampleRate, 20);
                _pending = 0;
            }
        }
    }
}

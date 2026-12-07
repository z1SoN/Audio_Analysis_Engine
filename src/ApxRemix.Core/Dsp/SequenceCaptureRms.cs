// ============================================================================
// 《模块导读：SequenceCaptureRms —— 数字文件采集包时钟与流式 RMS 检波器》
// ============================================================================
// 1. 模块定位：
//    本文件在离线文件（WAV）批次测量中，忠实复现实时音频采集卡按 1 ms 数据包持续泵送 PCM、
//    并在后台同步运行交流耦合滤波器与 4 Hz RMS 检波器的时序与数值行为。
//    - 上游调用方：SequenceFileThdBatch（用其发布的采集 RMS 作为常规 IEC THD+N 的分母，
//      并用 CompletedPacketEnd 对齐下一帧起点）。
//    - 下游依赖：ApxAcCouplingFilter（流式交流耦合高通）与 ApxRmsDetector（流式均方根检波器）。
//
// 2. 直观类比与数学模型：
//    硬件采集卡并非按“任意长度的帧”来工作，而是像节拍器一样每秒吐出 1000 个 1 ms 数据包：
//    - 非整数包长累加（Bresenham 思想）：当 Fs = 44100 Hz 时，1 ms = 44.1 个样本。
//      这里把 _basePacketSize = 44、_fractionalPacketSize = 0.1 拆开，跨包累加 _fractionalSamples，
//      每攒满 1.0 就让当前包变成 45 个样本，从而在长达数分钟的文件中保持采样时钟零漂移！
//    - 4 Hz 包络刷新：每经过 250 包（250 ms），读取一次 ApxRmsDetector 并乘 √2 换算为
//      “数字满幅正弦 = 1.0”刻度（因为满幅正弦的样本有效值为 1/√2）。
//
// 3. 状态字段与生命周期（极重要！）：
//    - _leftAc / _rightAc / _leftRms / _rightRms：四套跨包延续的流式滤波器与检波器内部记忆；
//    - _fractionalSamples / _packets / _lastPacketStart / _snapshot：采集推进游标与已发布快照；
//    - 整个文件测量周期内复用同一个实例，调用方每次传入同一份完整源 PCM 且 recordEnd 单调推进。
//
// 4. 初学者最易踩的时序卡点（第 79 行 vs 第 83 行）：
//    当第 250、500、… 包处理完毕时，本包生成的 _snapshot 先携带的是“此前已缓存的 _leftEnvelope /
//    _rightEnvelope”，随后第 83–87 行才从检波器刷新新包络——也就是说，该包末尾新算出的 RMS
//    要等到【下一包】的快照才对外可见！这严格对应原版硬件通道中 GetRmsLevels 在包发布前读取缓存的时序。
//
// 5. 初学者推荐阅读顺序：
//    先读构造函数里的 1 ms 包长拆分逻辑，再读 CompleteRecord 主循环中的小数余量结转与发布时序。
// ============================================================================
namespace ApxRemix.Core.Dsp;

/// <param name="Left">Left-channel digital RMS carried by the completion packet.</param>
/// <param name="Right">Right-channel digital RMS carried by the completion packet.</param>
/// <param name="CompletedPacketEnd">Exclusive end of the PCM consumed by that packet.</param>
internal readonly record struct SequenceCaptureRmsSnapshot(
    double Left, double Right, int CompletedPacketEnd);

/// <summary>Digital File acquisition RMS as carried by the packet that completes a Sequence record.</summary>
internal sealed class SequenceCaptureRms
{
    // 按每秒 1000 包推进采样时钟，累计 250 包更新一次电平。两声道各保存自己的滤波和检波历史。
    private const int PacketsPerSecond = 1000;
    private const int ReadingsPerSecond = 4;
    private const int PacketsPerReading = PacketsPerSecond / ReadingsPerSecond;

    private readonly int _basePacketSize;
    private readonly double _fractionalPacketSize;
    private readonly double[] _work;
    // 左右声道各自独立的流式状态：先经交流耦合高通去除直流，再送入 4 Hz RMS 检波器。
    private readonly ApxAcCouplingFilter _leftAc, _rightAc;
    private readonly ApxRmsDetector _leftRms, _rightRms;
    // 跨包持续演化的推进状态：小数样本余量、当前对外可见的包络读数、累计包数与上一包起点。
    private double _fractionalSamples;
    private double _leftEnvelope, _rightEnvelope;
    private int _packets;
    private int _lastPacketStart;
    private SequenceCaptureRmsSnapshot _snapshot;

    // 由采样率换算 1 ms 包长。以 44.1 kHz 为例，基本包有 44 点，小数部分积攒成额外的一点。
    internal SequenceCaptureRms(int sampleRate)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(sampleRate, PacketsPerSecond);
        double samplesPerPacket = sampleRate * .001;
        _basePacketSize = (int)samplesPerPacket;
        _fractionalPacketSize = samplesPerPacket - _basePacketSize;
        _work = new double[_basePacketSize + 1];
        // 采集过程中重复使用这四个有状态对象，使交流耦合和检波能跨包延续。
        _leftAc = new(sampleRate);
        _rightAc = new(sampleRate);
        _leftRms = new(sampleRate, ReadingsPerSecond);
        _rightRms = new(sampleRate, ReadingsPerSecond);
    }

    /// <summary>
    /// Use the same complete source PCM with each call. <paramref name="recordEnd"/>
    /// is the exclusive absolute end of the record. Calls can reuse the last completed
    /// packet and otherwise advance forward, processing the full completion packet.
    /// </summary>
    internal SequenceCaptureRmsSnapshot CompleteRecord(ReadOnlySpan<double> left, ReadOnlySpan<double> right, int recordEnd)
    {
        // recordEnd 是整段 PCM 的右开索引；左右等长才能沿用同一包时钟。
        if (left.Length != right.Length) throw new ArgumentException("The PCM channels must have the same length.", nameof(right));
        if (recordEnd <= _lastPacketStart || recordEnd > left.Length)
            throw new ArgumentOutOfRangeException(nameof(recordEnd));

        // 从上次完整包的末尾继续，直到包右边界覆盖请求的记录终点。
        while (_snapshot.CompletedPacketEnd < recordEnd)
        {
            int start = _snapshot.CompletedPacketEnd;
            int count = _basePacketSize;
            // 小数余量跨包留存；总数满一点就让当前包增长一点，采集中不会逐包丢掉这部分时间。
            _fractionalSamples += _fractionalPacketSize;
            if (_fractionalSamples >= 1)
            {
                count++;
                _fractionalSamples -= 1;
            }
            // 文件结尾只处理实际存在的样本。左、右依次借用工作缓冲，各自的检测器保存自己的状态。
            count = Math.Min(count, left.Length - start);
            var work = _work.AsSpan(0, count);
            _leftAc.Process(left.Slice(start, count), work);
            _leftRms.Process(work);
            _rightAc.Process(right.Slice(start, count), work);
            _rightRms.Process(work);

            // 先给这包的终点贴上此前已发布的电平；恰在本包末尾算出的新包络从下一包的快照才可见。
            int end = start + count;
            _lastPacketStart = start;
            _packets++;
            _snapshot = new(_leftEnvelope, _rightEnvelope, end);

            // GetRmsLevels snapshots the cached envelope before this packet publishes.
            // 每满四分之一秒读取检波器，乘 √2 把正弦的 RMS 换到数字正弦满幅刻度。
            if (_packets % PacketsPerReading == 0)
            {
                _leftEnvelope = _leftRms.Read() * Math.Sqrt(2.0);
                _rightEnvelope = _rightRms.Read() * Math.Sqrt(2.0);
            }
        }
        return _snapshot;
    }
}

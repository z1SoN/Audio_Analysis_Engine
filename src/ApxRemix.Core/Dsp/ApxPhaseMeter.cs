// ============================================================================
// 《模块导读》 ApxPhaseMeter.cs —— 独立双通道连续频率/相位表组合件
// ============================================================================
// 【内核定位】
//   - 上游：ApxStreamingPhaseMeter（重分块包装器）或单元测试/离线对标脚本。
//   - 下游：产出 ApxPhaseReading（双通道频率 Hz、上升沿时刻 s、交流线性 RMS 与 Ch2 相对 Ch1 相位 deg）。
//   - 解决的问题：把 APxRT 频率/相位支路的核心三件套（交流耦合 → 连续 RMS → 8% 迟滞过零）封装成
//     可独立测试的最小闭环，方便教学与逐级验证（不包含主路径的 HP/LP/计权滤波）。
//
// 【直观类比 → 数据流闭环】
//   两声道并行走完全相同的三条小流水线：
//     原始 PCM ─→ ApxAcCouplingFilter（隔直）─┬─→ ApxRmsDetector ──→ Read() × √2 ──┐
//                                             └─→ ApxFrequencyPhaseDetector ◄───────┘（下一帧 8% 门限反馈）
//   注意图中的反馈箭头：本帧过零检测使用的 8% 迟滞门限，取决于“上一帧”Read() 算出的等效正弦峰值。
//
// 【推荐阅读顺序】
//   1. 看字段清单：确认左右声道拥有完全独立的三套状态机实例与 _previousPeak 反馈缓存。
//   2. 看 Process 与 Read：观察“先推样本、后读数更新下一轮门限”的时序因果关系。
// ============================================================================
// 把两个交流调理器、RMS 检波器和过零检测器接成可单独验证的相位表。Process 推进采样，Read 结算读数；设备回调在何处切成一帧，由外层安排。
namespace ApxRemix.Core.Dsp;

/// <summary>
/// Independent reproduction of the original frequency/phase path: AcCoupling ->
/// continuous RMS envelope -> 8% hysteresis crossings -> sine interpolation ->
/// time/frequency-to-phase conversion. All states survive Process/Read calls.
/// Signal-path HP/LP/weighting belongs upstream, not inside this component.
/// </summary>
public sealed class ApxPhaseMeter
{
    private readonly int _sampleRate; // 采样率 Fs（Hz）
    // 双通道独立连续状态机（跨 Process / Read 永久保留，互不串扰）：
    private readonly ApxAcCouplingFilter _ac1, _ac2;
    private readonly ApxRmsDetector _rms1, _rms2;
    private readonly ApxFrequencyPhaseDetector _phase1 = new(), _phase2 = new();
    // 上一次 Read() 结算留下的等效正弦峰值（√2 · RMS_ac，线性幅值），用于设定下一次 Process 的 8% 迟滞门限。
    private double _previousPeak1, _previousPeak2;

    // 左右声道有各自的耦合、RMS 和计数状态。采样率 Fs（Hz）给交越计时，读数率 readingsPerSecond（Hz）参与确定 RMS 的动态响应。
    public ApxPhaseMeter(int sampleRate, double readingsPerSecond = 20)
    {
        _sampleRate = sampleRate;
        _ac1 = new(sampleRate); _ac2 = new(sampleRate);
        _rms1 = new(sampleRate, readingsPerSecond); _rms2 = new(sampleRate, readingsPerSecond);
    }

    // 同步处理相等长度的两通道时域采样（线性瞬时幅值，满幅正弦峰值 1.0）。
    // 先滤除直流，再从同一交流波形分别估幅和记录过零时刻。
    public void Process(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
    {
        if (left.Length != right.Length) throw new ArgumentException("Channel length mismatch.");
        var l = new double[left.Length]; var r = new double[right.Length];
        _ac1.Process(left, l); _ac2.Process(right, r);
        _rms1.Process(l); _rms2.Process(r);
        _phase1.ProcessBlock(l, _sampleRate, _previousPeak1);
        _phase2.ProcessBlock(r, _sampleRate, _previousPeak2);
    }

    // 报告一次交流线性 RMS 和亚采样交越时刻，同时为下一次处理留下峰值估计。乘 √2 依据正弦的峰值/RMS 关系。
    public ApxPhaseReading Read()
    {
        double rms1 = _rms1.Read(), rms2 = _rms2.Read();
        _previousPeak1 = rms1 * Math.Sqrt(2); _previousPeak2 = rms2 * Math.Sqrt(2);
        var a = _phase1.Read(); var b = _phase2.Read();
        // 两路都有频率估计时才有相对相位，以 Ch1 为参考，用 Ch1 频率把两路交越秒差转换成角度（deg，[-180°, 180°)）。
        return new(a.FrequencyHz, b.FrequencyHz, a.CrossingTimeSeconds, b.CrossingTimeSeconds, rms1, rms2,
            a.FrequencyHz > 0 && b.FrequencyHz > 0
                ? ApxFrequencyPhaseDetector.RelativePhaseDeg(a.CrossingTimeSeconds, b.CrossingTimeSeconds, a.FrequencyHz) : null);
    }
}

// 相位表读数快照：频率（Hz）、过零时刻（s）、线性 RMS（无量纲，满幅正弦 1/√2）、Ch2 相对 Ch1 相位（deg，[-180°, 180°)）。
public sealed record ApxPhaseReading(double Ch1FrequencyHz, double Ch2FrequencyHz, double Ch1CrossingTime,
    double Ch2CrossingTime, double Ch1RmsLinear, double Ch2RmsLinear, double? Ch2RelativeToCh1Deg);

// ============================================================================
// 《模块导读》 ApxFrequencyPhaseDetector.cs —— 8% 迟滞过零 + 正弦亚采样插值频率/相位检测器
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline（交流参考支路 _phase1/_phase2）、ApxPhaseMeter、
//           ApxRealtimeImdMeter（DFD 差频自动跟踪）、AudioMetricsAnalyzer（快照频率精修）。
//   - 下游：输出高频精度频率（Hz）与亚采样上升沿时刻（s），供双通道相位换算（deg）及陷波/带通调谐。
//   - 解决的问题：用 FFT 测频受限于窗长与频格分辨率 Δf = Fs/N（例如 48 kHz 下 50 ms 只有 20 Hz 一格），
//     而直接数样本符号变化又极易被零点附近的微小噪声抖动骗出大量假过零。
//     本类复刻硬件“施密特触发器 + 高速计时器”，把频率与相位精度推进到远低于单个采样周期 Δt 的亚采样级。
//
// 【直观类比 → 数学模型】
//   1. 8% 滞回迟滞防抖（施密特触发器状态机）：
//      门限 T = 0.08 × Peak_prev（来自上一读数的等效正弦峰值 √2 · RMS_ac）。
//      一次有效上升沿必须走完“先跌破 -T（布防 _armed = true）→ 由负跨零至非负（暂存夹逼点）→ 再冲过 +T（确认计数）”
//      三步闭环。零点附近的微弱噪声抖动永远无法同时摸到 -T 和 +T，从而彻底免疫误触发。
//   2. 正弦亚采样过零时刻插值（Interpolate）：
//      真实过零几乎总落在两个离散采样点之间。设过零前样本为 -Negative，过零后为 +Positive，
//      在过零附近局部近似为正弦 x(t) ≈ Peak · sin(2πf · Δτ)，反解距真实零点的时间偏移：
//          Δτ = arcsin(|x_near| / Peak) / (2πf)
//      从而把过零时刻精确定位到亚采样秒数（精度远超线性插值，因为正弦在过零附近有曲率）。
//   3. 频率与相对相位换算：
//      - 频率：f = _cycles / (t_crossing - t_anchor)（Hz），跨多周期求平均进一步压低单次测量噪声；
//      - 相对相位：Δφ = wrap_{[-180°, 180°)}( (t_ref - t_meas) · f_ref · 360° )（单位：度 deg）。
//        注意符号：被测通道较早过零（t_meas < t_ref）→ 差值为正 → 相位超前（+deg）。
//
// 【推荐阅读顺序】
//   1. 先看字段与 ProcessBlock：追踪 _armed / _hasAnchor / _cycles 状态机流转。
//   2. 再看 Read 与 Interpolate：理解为什么计算完精确过零时刻后要把 _anchor 移到该时刻。
//   3. 最后看 RelativePhaseDeg：核对相位正负号定义与 [-180°, +180°) 折叠边界。
// ============================================================================
// 这里解决的是时间问题。上游传来交流采样及上一读数的幅度尺度，本类保存合格上升沿的时刻和周期数；调用方再把两通道的时间差换成相位。
namespace ApxRemix.Core.Dsp;

/// <summary>
/// Independent port of APxRT 10.0.0.17 frequency/phase crossing detector.
/// Native addresses: 10007f60 (hysteresis/crossing capture), 10007ca1
/// (frequency refinement), 10007dfb (sine crossing interpolation).
/// The amplitude argument is the previous reading's RMS-equivalent sine peak.
/// </summary>
public sealed class ApxFrequencyPhaseDetector
{
    // 【跨块/跨报告期保留的状态】
    //   _armed：施密特触发器布防标志（信号已跌破 -threshold，正在等待下一次上穿零点并越过 +threshold）；
    //   _hasAnchor：是否已经捕获首个基准上升沿（首沿只立锚点，第二个沿起才有完整周期）；
    //   _hasCrossing：是否至少完成过一次有效周期；_hasFrequency：是否已有上一轮频率用于插值初值；
    //   _time：全局单调递增的采样时钟（单位：秒 s），每处理一个样本累加 Δt = 1/Fs；
    //   _previousSample：上一采样点幅值（跨音频块边界保留，避免块接缝漏掉过零！）；
    //   _anchor：上一报告期末端已精修的上升沿锚点时刻（单位：秒 s）；
    //   _frequency：上一报告期算出的频率（单位：Hz）；
    //   _cycles：自 _anchor 以来累计确认的完整上升沿周期数（每次 Read() 结算后清零）。
    private bool _armed, _hasAnchor, _hasCrossing, _hasFrequency;
    private double _time, _previousSample, _anchor, _frequency;
    private int _cycles;
    // _crossing：当前刚跨零、等待超过 +threshold 确认的候选点；_lastComplete：最近一次已确认完成的过零快照。
    private Crossing _crossing, _lastComplete;
    private readonly record struct Crossing(double Negative, double Positive, int Cycles,
        double Anchor, double End, double Peak, double SamplePeriod);

    // 连续流入口：直接对已经交流耦合（无直流）的 samples 查找上升过零。
    // previousReadingPeak 为上一报告期的等效正弦峰值（√2 · RMS_ac，线性幅值），用于设定 ±8% 迟滞门限。
    // 【初学者易踩坑】首帧之前若 previousReadingPeak 尚未建立（为 0），迟滞门限为 0，
    // 首帧之后门限才随信号幅度自适应抬起——这也是实时流结果依赖上一帧历史的典型原因之一。
    public void ProcessBlock(ReadOnlySpan<double> samples, int sampleRate, double previousReadingPeak)
        => ProcessBlock(samples, sampleRate, previousReadingPeak, 0);

    // 快照和连续流共用这个计数器。dc 是交越前要减去的偏置（线性幅值），_time 以秒跨包单调累加。
    private void ProcessBlock(ReadOnlySpan<double> samples, int sampleRate, double previousReadingPeak, double dc)
    {
        double period = 1.0 / sampleRate; // 采样间隔 Δt = 1 / Fs（秒）
        // 一次可信的上升沿需要先低于负门限、跨零，再高于正门限。门限取上一读数等效峰值的 8%，
        // 零附近轻微抖动时，符号可能变来变去，却难以完成这整段行程。
        double threshold = previousReadingPeak * 0.08;
        foreach (double sample in samples)
        {
            double value = sample - dc;
            _time += period;
            // 先跌过负门限才武装。仅在零附近来回抖动的信号无法反复完成整个门限序列。
            if (!_armed)
            {
                if (value < -threshold) _armed = true;
            }
            else
            {
                // 上一负样本和当前非负样本夹住了过零时刻，先保存二者幅度和时标，等正门限确认。
                if (value >= 0 && _previousSample < 0)
                    _crossing = new(-_previousSample, value, _cycles + 1, _anchor, _time, previousReadingPeak, period);
                if (value > threshold)
                {
                    _armed = false;
                    // 上一个锚点存在时才有周期可计。首次确认只建立计时起点，以后的确认把完整周期纳入估计。
                    if (_hasAnchor)
                    {
                        _cycles++;
                        _hasCrossing = true;
                        _lastComplete = _crossing;
                    }
                    else
                    {
                        _hasAnchor = true;
                        _anchor = _time;
                    }
                }
            }
            _previousSample = value;
        }
    }

    // 短记录先用 FFT 定位。若可见周期足够多（至少 4 个周期），才尝试用前半段和后半段之间的交越时差细化频率。
    // 输入：samples（线性幅值）、sampleRate（Fs，Hz）、dc（直流偏置）、peak（正弦峰值）、spectralHz（FFT 粗频，Hz）、binWidth（Δf = Fs/N，Hz）。
    internal static double RefineSnapshotFrequency(ReadOnlySpan<double> samples, int sampleRate, double dc,
        double peak, double spectralHz, double binWidth)
    {
        // Seed the same crossing-to-crossing clock used by the live meter. Two reads
        // give both ends of the second interval a sub-sample crossing timestamp.
        if (!(spectralHz > 0) || spectralHz * samples.Length < 4d * sampleRate) return spectralHz;
        var counter = new ApxFrequencyPhaseDetector();
        int middle = samples.Length / 2;
        counter.ProcessBlock(samples[..middle], sampleRate, peak, dc);
        var start = counter.Read();
        counter.ProcessBlock(samples[middle..], sampleRate, peak, dc);
        var end = counter.Read();
        // With noise or multiple tones the crossing counter can lock to another
        // component. In that case preserve the dominant spectral reading.
        // 后半段既要出现新的交越，又要与谱峰相差不超过一个频格 Δf，否则说明信号含多音/强噪，回退频域估计。
        return start.FrequencyHz > 0 && end.CrossingTimeSeconds > start.CrossingTimeSeconds &&
            Math.Abs(end.FrequencyHz - spectralHz) <= binWidth ? end.FrequencyHz : spectralHz;
    }

    // 【报告结算入口】
    //   - 返回：(FrequencyHz 单位 Hz, CrossingTimeSeconds 单位 s)；尚无完整周期时返回 (0, 0)。
    //   - 状态更新：仅将计时锚点 _anchor 推进到本次精修后的过零时刻 crossing，并把 _cycles 归零，
    //     而 _time、_armed、_previousSample 与 _frequency 继续跨报告期保留！
    // 以最近一次完成的交越为窗口末端，频率等于窗口内周期数除以经过的秒数。读取也会移动下一窗口的计时锚点。
    public (double FrequencyHz, double CrossingTimeSeconds) Read()
    {
        if (!_hasCrossing) return (0, 0);
        var c = _lastComplete;
        double initial = _hasFrequency ? _frequency : c.Cycles / (c.End - c.Anchor);
        double crossing = c.End - Interpolate(c, initial);
        _frequency = c.Cycles / (crossing - c.Anchor);
        _anchor = crossing;
        _hasFrequency = true;
        _cycles = 0;
        return (_frequency, crossing);
    }

    // 若局部波形近似正弦，靠近零点的样本满足 |x|/峰值 = sin(2πf·Δτ)。用它把整采样时标细分为秒。
    // 返回值：真实过零时刻距较晚采样点 c.End 向前倒退的秒数（范围 [0, Δt]）。
    private static double Interpolate(Crossing c, double frequency)
    {
        if (c.Peak == 0 || frequency == 0) return 0.5 * c.SamplePeriod;
        bool closerToCurrent = c.Negative > c.Positive;
        double small = closerToCurrent ? c.Positive : c.Negative;
        double ratio = small > c.Peak ? 1 : small / c.Peak;
        // 零点通常落在两个采样点之间。局部近似正弦时，|x|/峰值给出 sin(角度)，反正弦得弧度，
        // 再除以角速度 2πf，才得到离零点的秒数。若修正量超过一个采样间隔 Δt（例如强非正弦波形），改用两点直线插值。
        // 小幅度的一侧较接近交越。若反推时差超出两样本之间的区间，就用两端幅度的线性比例作回退。
        double correction = Math.Asin(ratio) / (2 * Math.PI * frequency);
        if (correction <= c.SamplePeriod)
            return closerToCurrent ? correction : c.SamplePeriod - correction;
        return c.SamplePeriod * c.Positive / (c.Positive + c.Negative);
    }

    // 相同频率下，测量声道较早过零代表相位超前。秒差乘参考 Hz 得周期差，再折回 [−180°, +180°)（单位：度 deg）。
    // 【初学者易踩坑】相位差天生以 360° 为周期缠绕（Phase Wrapping）：例如 +370° 与 +10° 读数完全相同，
    // 且当两通道频率不等时，相对相位会随时间持续滑动，此时以哪一通道作参考频率会影响换算角度。
    public static double RelativePhaseDeg(double referenceCrossing, double measuredCrossing, double referenceFrequency)
    {
        // 同频时，若被测上升沿早到 0.25 ms，在 1 kHz 下就是领先 0.25 周，即 +90°。
        // 下面折回半开区间 [−180°,180°)，因此只凭相位读数无法辨别相差的整周期数。
        double cycles = (referenceCrossing - measuredCrossing) * referenceFrequency;
        double degrees = (cycles - Math.Floor(cycles)) * 360;
        return degrees >= 180 ? degrees - 360 : degrees;
    }
}

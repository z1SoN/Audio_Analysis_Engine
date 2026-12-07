// ============================================================================
// 《模块导读：SequenceAcLevelSettler —— Sequence 交流电平逐帧判稳器》
// ============================================================================
// 1. 模块定位：
//    本文件实现 Sequence 模式下 Level & Gain 等交流电平测量的判稳状态机（Settling State Machine）。
//    - 上游调用方：Sequence 电平采集与步进扫频调度器（每产生一帧线性 RMS 电平就调用一次 Add）。
//    - 下游依赖：无外部 DSP 依赖，仅读取 SettlingAlgorithm 模式枚举。
//
// 2. 直观类比与数学模型：
//    当你给一台功放刚通上测试信号时，输出电平需要几十毫秒才能爬升并稳定下来。
//    本类就像一个盯着电平表读数的自动“守门员”：每次收到一段覆时 [end - duration, end]（单位：s，
//    以输入采样时钟计）的线性非负电平值 value 后，按所选算法判定何时“尘埃落定”：
//    - SettlingAlgorithm.None：不做判稳，收到第一条有效非负有限值立刻交付；
//    - SettlingAlgorithm.Average：固定时间窗平均，从最新帧倒推累计各帧时长满 200 ms，对入选帧求等权 RMS；
//    - 其他（默认交流判稳）：至少攒满 3 条读数，从最新值往回找连续落在 [0.99·value, 1.01·value]
//      （±1% 容差带）内的区间，一旦区间跨度 ≥ window = max(60 ms, stimulusCyclesSeconds) 即判稳；
//      若总耗时达到 10 × window 仍未稳，则触发超时兜底，取最近约 5 × window 区间求 RMS 并置 TimedOut=true。
//
// 3. 状态字段与生命周期：
//    - readings：保存历次有效读数的 (Start, Duration, Value)，跨帧累加直至 Finished 置位；
//    - Value / Finished / TimedOut：一旦 Finished 变为 true 即锁存最终结果，后续 Add 直接忽略；
//    - 无 Reset 方法，每次新测量点需创建新实例。
//
// 4. 初学者易踩的两个细节：
//    - 1e-12 浮点防抖：例如多个 0.05 s 帧相加可能得 0.19999999999999998，加 1e-12 避免误判未满 0.2 s；
//    - 等权均方根：Finish 中各条入选读数按 √(Σ v_i² / M) 等权合并，duration 仅用于框定入选区间，不作加权因子。
//
// 5. 初学者推荐阅读顺序：
//    先读构造函数字段与 Add 中的三条算法分支，再看末尾 Finish 的均方根合并逻辑。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>Sequence Level AC settling. All times are input sample-clock times in seconds.</summary>
public sealed class SequenceAcLevelSettler(SettlingAlgorithm algorithm, double stimulusCyclesSeconds)
{
    // 每个实例从空历史开始。window 用采样时钟的秒数衡量窗口，readings 留下每次读数覆盖的起点和时长。
    // APx500 State, default Level: 60 ms or three stimulus cycles, ±1%; Average: 200 ms.
    private readonly double window = Math.Max(.06, stimulusCyclesSeconds);
    private readonly List<(double Start, double Duration, double Value)> readings = [];
    // Value：锁存的线性有效值（与输入 value 单位相同；完成前为 NaN）；Finished/TimedOut：状态标志。
    public double Value { get; private set; } = double.NaN;
    public bool Finished { get; private set; }
    public bool TimedOut { get; private set; }

    // 送入一条覆盖 [end-duration, end] 的线性电平。Finished 一旦置位，后续采集就不能改写本次结果。
    public void Add(double value, double end, double duration)
    {
        // 非有限值或负值不能作为有效值参与平方平均，历史和计时都保持原样。
        if (Finished || !double.IsFinite(value) || value < 0) return;
        readings.Add((end - duration, duration, value));
        // 关闭判稳时第一条有效读数就能交付。
        if (algorithm == SettlingAlgorithm.None)
        {
            Value = value;
            Finished = true;
            return;
        }
        int first = readings.Count - 1;
        // Average 从最新一条往回累加各帧时长，满 200 ms 就对选中的电平求均方根。
        if (algorithm == SettlingAlgorithm.Average)
        {
            double elapsed = 0;
            for (; first >= 0; first--)
            {
                elapsed += readings[first].Duration;
                if (elapsed + 1e-12 < .2) continue;
                Finish(first, false);
                break;
            }
            return;
        }
        // 判稳至少需要三条记录。从当前电平往回找连续落在当前值 ±1% 内的区间。
        if (readings.Count < 3) return;
        for (; first >= 0; first--)
        {
            if (Math.Abs(readings[first].Value - value) > .01 * value) break;
            if (readings.Count - first >= 3 && end - readings[first].Start + 1e-12 >= window)
            {
                Finish(first, false);
                return;
            }
        }
        // 从首条记录算起已过十个窗口仍未判稳，退回到最近约五个窗口作超时读数。
        if (end - readings[0].Start + 1e-12 < 10*window) return;
        first = readings.Count - 1;
        while (first > 0 && end - readings[first].Start + 1e-12 < 5*window) first--;
        Finish(first, true);
    }

    // Finish 的 first 是纳入统计的最早一条。每条电平等权参与均方根，时长仅负责选择记录。
    private void Finish(int first, bool timeout)
    {
        double power = 0;
        for (int i = first; i < readings.Count; i++) power += readings[i].Value * readings[i].Value;
        Value = Math.Sqrt(power / (readings.Count - first));
        Finished = true;
        TimedOut = timeout;
    }
}

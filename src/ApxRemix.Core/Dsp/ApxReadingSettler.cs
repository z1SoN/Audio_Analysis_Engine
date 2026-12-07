// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// ============================================================================
// 《模块导读：ApxReadingSettler.cs —— 单路标量读数判稳状态机（APxRT 复刻）》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：SettlingTracker / BenchMeterSettlingBank 或扫频引擎，按固定读数率（readingsPerSecond）
//      逐次送入某一路仪表的线性读数（如线性 RMS、线性 THD+N、频率 Hz）。
//    - 下游：返回三态码（0 = 等待中, 1 = 已稳定, 2 = 超时）以及当前采信的标量读数 Value。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：测低频（如 20 Hz）时，一个正弦周期长达 50 ms；测高频（10 kHz）时只要 0.1 ms。
//      因此判稳不仅要“先盲等一小段时间（Delay）”让瞬态滚过去，还要按“固定毫秒 + 若干信号周期”
//      动态决定观察窗长度，再看窗口内所有历史读数是不是都贴近最新读数。
//    - 数学模型（三阶段判稳流程）：
//      (a) 超时门限：每到一笔读数，逻辑时钟累加 Δt_r = 1 / rate，一旦 _elapsed >= _timeout 立即返回 2；
//      (b) 盲等延时（Delay）：discard_count = ceil((DelayTimeMs/1000 + DelayCycles / f) · rate)，
//          前 discard_count 笔读数直接跳过不进窗口；
//      (c) 窗口判稳（长度 L = clamp(max(Points, ceil((SettlingTimeMs/1000 + SettlingCycles/f)·rate)), 1, 1250)）：
//          记最新读数为 v_now，动态容差 tol = max(v_now · relTol, Floor)：
//          * Flat 模式：要求窗内全部 L-1 个历史点均满足 |v_prev - v_now| <= tol 且无 NaN；
//            成立时返回 1 且 Value = v_now（不平均，保留最新值）；
//          * Average 模式：判稳只检查 L-1 笔历史，均值则跳过窗口内全部 NaN（含最新一笔）。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看字段（重点认识 1250 点环形缓冲 _window 与逻辑时钟 _elapsed）；
//    (2) 再通读唯一核心方法 Add(value, frequencyHz) 的 4 个返回分支；
//    (3) 特别留意第 57 行的容差比较：是“所有历史点都与最新点比较”，而非“相邻两点比较”。
// ============================================================================
// 扫频切换频率后，第一笔读数可能还带着前一频点的影响。这里根据连续到来的读数判断是否已满足稳定条件，使选取结果的规则可以脱离设备单独验证。
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APxRT 10.0.0.17 single-reading settler port. Addresses 10010800/10010970/
/// 10010b40/10010d70: ceil-to-reading counts, additive time/cycles, linear-unit
/// averaging, full-window Flat test, 1250-reading cap and timeout state.
/// Verified against the installed DLL; see settling-fixtures.csv.
/// </summary>
public sealed class ApxReadingSettler
{
    // ---- 配置常量（构造时锁定；切频点时由上层 new 新实例以彻底清零状态）----
    private readonly SweepSettlingConfig _config;
    private readonly double _rate;               // 读数率（readings/s）
    private readonly double _timeout;            // 最大允许等待时长（s）
    private readonly double _relativeTolerance;  // 相对容差（无量纲线性比例，如 1% 对应 0.01）

    // ---- 跨读数持久状态（生命周期：单个测量点从启动到稳定/超时）----
    private readonly double[] _window = new double[1250]; // 环形历史读数窗（最大容量 1250 点，与 APxRT 一致）
    private int _readings, _cursor;              // _readings：累计收到的总读数；_cursor：环形窗下一个写入下标
    private double _elapsed;                     // 基于 1/_rate 累加的确定性逻辑耗时（s），不依赖系统墙钟

    // 当前对外汇报的线性读数：
    //   - None 模式或 Flat 判稳成功时：等于最新一笔原始读数；
    //   - 满窗后 Average 或 Flat 超差时，取窗内非 NaN 点的均值。Flat 当前缺测直接报告 NaN。
    public double Value { get; private set; }

    // 判稳器接收定时产生的标量读数。读数率把等待秒数换成读数个数，超时也按同一时钟计算。
    public ApxReadingSettler(SweepSettlingConfig config, double readingsPerSecond, double timeoutSeconds)
    {
        _config = config;
        _rate = readingsPerSecond > 0 ? readingsPerSecond : throw new ArgumentOutOfRangeException(nameof(readingsPerSecond));
        _timeout = timeoutSeconds;
        // Preserve the original managed percentage -> dB -> native ratio path.
        // 数学上 10^(20·log10(1 + p/100) × 0.05) - 1 恒等于 p/100，但保留此往返路径可与原版浮点舍入完全一致。
        _relativeTolerance = Math.Pow(10, 20 * Math.Log10(1 + config.TolerancePercent / 100) * 0.05) - 1;
    }

    // 每次送入一个线性读数及当前 Hz。返回 0 表示继续收集，1 表示满足策略，2 表示已到超时时间。
    // 易踩坑点 1：Flat 判据并不是“相邻两帧差 < tol”——那样遇到缓慢单调漂移（每帧飘 0.5·tol，10 帧飘 5·tol）
    //             会误判为稳定！这里把窗口内每个历史点都直接和最新值 value 做差，彻底杜绝慢漂误判。
    // 易踩坑点 2：Floor（绝对线性容差下限）非常关键——当测底噪或极小失真时 value 接近 0，
    //             相对容差 value * _relativeTolerance 会趋近于 0 导致永远判不稳，此时 Floor 兜底放行。
    /// <returns>0 waiting, 1 settled, 2 timeout, matching APxRT SettlerState.</returns>
    public int Add(double value, double frequencyHz)
    {
        _elapsed += 1 / _rate;
        if (_elapsed >= _timeout) return 2;
        Value = value;
        _readings++;
        // APxRT 10010ed0 的 None 无历史可检查，状态直接通过，值原样透传（包括 NaN）。
        if (_config.Algorithm == SettlingAlgorithm.None) return 1;
        double period = frequencyHz == 0 ? 0 : 1 / frequencyHz;
        int delay = Count((_config.DelayTimeMs / 1000 + _config.DelayCycles * period) * _rate);
        if (_readings < delay) return 0;
        // 窗口既要容纳指定点数，也要覆盖规定的持续时间。环形写入保留最近的数据。
        int length = Math.Min(1250, Math.Max(_config.Points,
            Count((_config.SettlingTimeMs / 1000 + _config.SettlingCycles * period) * _rate)));
        length = Math.Max(1, length);
        _window[_cursor] = value;
        // APxRT 10010970 先写入原游标，再递增并越界归零。频率升高导致缩窗时，
        // 原游标可能已在短窗之外，取模会错误地从短窗中间开始读。
        if (++_cursor >= length) _cursor = 0;
        if (_readings - delay < length) return 0;
        // 10010d70 遇到当前缺测立即退出，但 NaN 已写入历史，会影响后续 L-1 帧。
        if (_config.Algorithm == SettlingAlgorithm.Flat && double.IsNaN(value)) return 0;
        // 以当前值为基准，容差取百分比允许量和绝对下限中较大者，低电平时仍有可用比较范围。
        bool finite = !double.IsNaN(value);
        // AP tests every preceding point against the newest reading, not merely
        // each adjacent pair. Floor and the relative limit are in linear units.
        double tolerance = Math.Max(value * _relativeTolerance, _config.Floor);
        double sum = finite ? value : 0;
        int count = finite ? 1 : 0;
        bool flat = finite;
        bool historyValid = true;
        // 扫描其余历史点，缺失值会使平坦判据失败，计算临时平均时跳过缺失项。
        for (int i = 0; i < length - 1; i++)
        {
            double previous = _window[(_cursor + i) % length];
            if (double.IsNaN(previous)) { flat = historyValid = false; continue; }
            sum += previous;
            count++;
            if (Math.Abs(previous - value) > tolerance) flat = false;
        }
        // 10010d20 分开计算平均和状态。10010b40 对全部有效点求平均，
        // 10010c60 只看历史，因此首次缺测当帧仍可能通过，到下一帧才转为等待。
        Value = _config.Algorithm == SettlingAlgorithm.Flat && flat
            ? value : count == 0 ? double.NaN : sum / count;
        return (_config.Algorithm == SettlingAlgorithm.Average ? historyValid : flat) ? 1 : 0;
    }

    // 将非负的读数个数近似向上取整，并限定在历史缓冲区容量以内。
    private static int Count(double value) => Math.Min(1250, (int)(value + 0.999999999999));
}

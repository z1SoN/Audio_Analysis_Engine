// ============================================================================
// 《模块导读：SettlingTracker.cs —— 仪表读数判稳适配器与多通道判稳管理银行》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：Bench 实时仪表或扫频步进控制器送来的逐帧标量读数（dBFS 或线性值）。
//    - 下游：核心判稳状态机 ApxReadingSettler（执行严格对齐 APxRT 的线性判稳逻辑），
//      以及 UI 状态指示灯（SETTLING / SETTLED / TIMEOUT (T) / NO SIGNAL）。
//    - 核心职责：把界面友好的“dB 容差 / 稳定帧数”参数和“多仪表×多声道并行判稳”组织好，
//      避免 UI 层直接操心线性/对数单位换算与重复复位。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：站在体重秤上刚踩上去时指针会左右摇晃，要等它晃幅小于一格并且稳住几秒，
//      才算“读数已稳（Settled）”。音频测试里切换频率/电平时，功放滤波器和仪表检波器
//      都需要过渡时间，判稳器就是帮仪器自动“盯指针”的裁判。
//    - 单位换算公式：界面设置的 dB 容差 Δ_dB 换算为线性相对容差百分比：
//          TolerancePercent = (10^(Δ_dB / 20) - 1) × 100%
//      实时输入的 dB 读数先转为线性值 v = 10^(dB / 20) 喂给 ApxReadingSettler，
//      再将判稳器给出的线性平均/锁定值转回 dBFS 存入 AveragedValue。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 SettlingTracker.Update 与 Reset，理解 dB <-> 线性值的双向包装；
//    (2) 再去读 ApxReadingSettler.cs 了解内部环形窗口与 Flat/Average 判定细节；
//    (3) 最后看文件底部的 BenchMeterSettlingBank，理解 Bench 扫频为何要为每个“仪表+声道”独立判稳。
// ============================================================================
// 界面使用 dB 和稳定帧数，底层判定器接受线性读数。支持完整 APx 逐仪表判稳参数（时间/周期延时、判稳窗、Floor 与超时 T 标记）。
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>UI adapter: dB or linear readings to the verified AP linear-reading settler.</summary>
public sealed class SettlingTracker
{
    // 不可变快照：用于按值比较 ConfigureDetailed 的入参是否真的发生了变化，
    // 防止 UI 每帧刷新都把判稳器误复位，导致永远卡在 SETTLING。
    private readonly record struct DetailedSettlingSnapshot(
        SettlingAlgorithm Algorithm,
        double DelayTimeMs,
        double DelayCycles,
        double SettlingTimeMs,
        double SettlingCycles,
        int Points,
        double TolerancePercent,
        double Floor);

    // ---- 判稳配置与跨帧状态（仅在 Configure/ConfigureDetailed 参数变化、信号丢失或显式 Reset() 时清零）----
    private double _toleranceDb;                   // 简版配置的 dB 容差（dB）
    private int _points;                           // 所需判稳点数（readings）
    private SettlingAlgorithm _algorithm;          // 判稳算法（None / Flat / Average）
    private SweepSettlingConfig? _detailedConfig;  // 完整 APxRT 判稳配置（为空时使用简版配置）
    private DetailedSettlingSnapshot? _detailedSnapshot;
    private double _readingRateHz = 1.0;           // 读数到达速率（readings/s，用于把时间 ms 换算为读数个数）
    private double _timeoutSeconds = double.PositiveInfinity; // 判稳超时上限（s）
    private ApxReadingSettler _settler = null!;    // 实际执行线性判稳算法的内核实例
    private double? _previous;                     // 上一帧的 dB 读数，用于计算界面展示的帧间跳动量 delta（dB）
    private int _count;                            // 当前已累计接收的有效读数计数（上限截断在 _points）
    public double AveragedValue { get; private set; } = double.NaN; // 判稳器当前给出的平滑/锁定读数（dBFS）
    public bool TimedOut { get; private set; }     // 是否已触发超时（APx 习惯在报表数值旁标“T”记号）

    public SettlingTracker(double toleranceDb = 0.05, int requiredStableFrames = 5,
        SettlingAlgorithm algorithm = SettlingAlgorithm.Flat)
    {
        _toleranceDb = toleranceDb; _points = requiredStableFrames; _algorithm = algorithm;
        Reset();
    }

    // 简版配置入口（常用于 Bench 实时面板的快速容差设置），参数未变时不触发 Reset。
    public void Configure(SettlingAlgorithm algorithm, double toleranceDb, int requiredPoints)
    {
        if (_detailedConfig is null && _algorithm == algorithm && _toleranceDb == toleranceDb && _points == requiredPoints) return;
        _detailedConfig = null;
        _detailedSnapshot = null;
        _algorithm = algorithm; _toleranceDb = toleranceDb; _points = requiredPoints;
        _readingRateHz = 1.0;
        _timeoutSeconds = double.PositiveInfinity;
        Reset();
    }

    /// <summary>使用完整 APxRT 判稳参数（时间/周期延时、判稳时间/周期、点数、相对容差 %、线性下限 Floor、读数率与超时秒数）。仅在参数实际改变时复位。</summary>
    public void ConfigureDetailed(SweepSettlingConfig config, double readingRateHz, double timeoutSeconds)
    {
        double rate = readingRateHz > 0 ? readingRateHz : 1.0;
        double timeout = timeoutSeconds > 0 ? timeoutSeconds : double.PositiveInfinity;
        var snap = new DetailedSettlingSnapshot(
            config.Algorithm,
            config.DelayTimeMs,
            config.DelayCycles,
            config.SettlingTimeMs,
            config.SettlingCycles,
            Math.Max(1, config.Points),
            config.TolerancePercent,
            config.Floor);
        if (_detailedSnapshot == snap && _readingRateHz == rate && _timeoutSeconds == timeout)
            return;

        _detailedSnapshot = snap;
        _detailedConfig = new SweepSettlingConfig
        {
            Algorithm = snap.Algorithm,
            DelayTimeMs = snap.DelayTimeMs,
            DelayCycles = snap.DelayCycles,
            SettlingTimeMs = snap.SettlingTimeMs,
            SettlingCycles = snap.SettlingCycles,
            Points = snap.Points,
            TolerancePercent = snap.TolerancePercent,
            Floor = snap.Floor
        };
        _algorithm = snap.Algorithm;
        _points = snap.Points;
        _readingRateHz = rate;
        _timeoutSeconds = timeout;
        Reset();
    }

    // 喂入一帧新的 dB 读数与当前信号频率（Hz，供按周期数折算延时和判稳窗）。
    // 易踩坑点：低于 -150 dBFS 或 NaN 被视为“无信号”，会立刻 Reset 清空历史窗口，
    //           防止恢复信号后把静音期间的读数混入判稳平均。
    public SettlingStatus Update(double currentDb, double frequencyHz = 1000.0)
    {
        if (!double.IsFinite(currentDb) || currentDb <= -150)
        {
            Reset(); return new(false, 0, double.NaN, "NO SIGNAL");
        }
        double delta = _previous is { } previous ? Math.Abs(currentDb - previous) : 0;
        _previous = currentDb;
        int state = _settler.Add(Math.Pow(10, currentDb / 20), frequencyHz > 0 ? frequencyHz : 1000.0);
        AveragedValue = SignalGeneratorDsp.LinearToDbfs(_settler.Value);
        TimedOut = state == 2;
        _count = Math.Min(_count + 1, Math.Max(1, _points));
        string label = state switch { 1 => "SETTLED", 2 => "TIMEOUT (T)", _ => "SETTLING" };
        return new(state == 1, _count, delta, label);
    }

    // 清空历史读数并按当前配置重建底层 ApxReadingSettler（在切频点、切量程或重开测量时调用）。
    public void Reset()
    {
        _count = 0; _previous = null; AveragedValue = double.NaN; TimedOut = false;
        var cfg = _detailedConfig ?? new SweepSettlingConfig
        {
            Algorithm = _algorithm,
            DelayTimeMs = 0,
            DelayCycles = 0,
            SettlingTimeMs = 0,
            SettlingCycles = 0,
            Points = Math.Max(1, _points),
            TolerancePercent = (Math.Pow(10, Math.Max(0, _toleranceDb) / 20) - 1) * 100,
            Floor = 0
        };
        _settler = new(cfg, _readingRateHz, _timeoutSeconds);
    }
}

/// <summary>
/// Bench 逐仪表、逐声道独立判稳银行（对齐 APxRT InitSettling / AddNewReadingToSettler / GetSettledValues）。
/// </summary>
// 设计动机：在一次 Bench 扫频中，电平表、频率表、THD+N 表的稳定速度各不相同（例如 THD+N 陷波器过渡慢，
// 电平表稳定快），且 Ch1 与 Ch2 可能独立波动。Bank 用 (Meter, Channel) 键管理各自的 ApxReadingSettler，
// 只有当所有已注册的 (仪表, 声道) 都返回 State == 1（AllSettled）或任一超时（AnyTimedOut）时才推进到下一频点。
public sealed class BenchMeterSettlingBank
{
    private readonly Dictionary<(BenchMeterKind Meter, int Channel), ApxReadingSettler> _settlers = new();
    private readonly Dictionary<(BenchMeterKind Meter, int Channel), (int State, double Value)> _latest = new();

    public void Configure(BenchMeterKind meter, int channel, SweepSettlingConfig config,
        double readingsPerSecond, double timeoutSeconds)
    {
        var key = (meter, channel);
        _settlers[key] = new ApxReadingSettler(config, readingsPerSecond, timeoutSeconds);
        _latest[key] = (0, double.NaN);
    }

    // 送入线性单位读数（如线性 RMS、Hz 或线性 THD+N 比值）；未配置的仪表直接透传并视为已稳（State = 1）。
    public (int State, double Value) AddReading(BenchMeterKind meter, int channel, double linearValue, double frequencyHz)
    {
        var key = (meter, channel);
        if (!_settlers.TryGetValue(key, out var settler))
            return (1, linearValue);
        int state = settler.Add(linearValue, frequencyHz);
        var result = (state, settler.Value);
        _latest[key] = result;
        return result;
    }

    public (int State, double Value) GetLatest(BenchMeterKind meter, int channel) =>
        _latest.TryGetValue((meter, channel), out var value) ? value : (0, double.NaN);

    public bool AllSettled => _latest.Count > 0 && _latest.Values.All(v => v.State == 1);
    public bool AnyTimedOut => _latest.Values.Any(v => v.State == 2);
}

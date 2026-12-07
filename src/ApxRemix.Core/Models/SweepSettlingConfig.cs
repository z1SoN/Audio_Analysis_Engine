// ============================================================================
// 《模块导读》SweepSettlingConfig.cs —— 步进扫频与实时仪表的判稳（Settling）参数契约
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：FrequencySweepConfig.Settling、AnalyzerFilterConfig.DetailedSettling 与扫频设置面板。
//    - 下游：读数判稳器（SettlingDetector）与步进扫频逐点采控循环。
//    - 解决的问题：每当发生器从一个频率/电平切换到下一个测点时，被测件（DUT）、ADC/DAC 缓冲
//      以及分析仪 IIR 滤波器都会产生暂态振铃（transient）；本配置精确定义“先盲等多久、再如何
//      判断连续读数已经平稳收敛”的数学判据。
//
// 2. 直观类比 → 判稳时序与收敛模型（具象消退）：
//    就像用电子秤称重：刚把物体放上去时秤盘会上下晃动，必须先等它停下来（Delay 盲等期），
//    然后连续盯住屏幕看几个读数（Points），如果它们彼此波动都在 ±1% 以内（TolerancePercent）
//    才记下数值；如果晃了半天还不停，到最长时限（SettlingTime / 超时）就按规则收尾。
//
//    关键物理细节——为什么同时需要“毫秒”和“周期数”两种时间？
//      - 固定毫秒（DelayTimeMs）：用于覆盖与频率无关的固定延迟（如 USB/ASIO 硬件往返延迟）；
//      - 固定周期数（DelayCycles）：等待时间 T = DelayCycles / f。低频周期长（20 Hz 下 3 周期 = 150 ms），
//        高频周期短（10 kHz 下 3 周期 = 0.3 ms）。两者通常取较大值或叠加，从而兼顾低频稳态与高频速度。
//
// 3. 推荐阅读顺序：
//    依次阅读：Algorithm（判稳算法）→ Delay（先盲等）→ SettlingTime/Cycles（最大判稳窗）
//    → Points / TolerancePercent / Floor（收敛窗口、相对容差与近零底限）。
// ============================================================================
namespace ApxRemix.Core.Models;

/// <summary>AP Bench settling controls; tolerance is percent, floor is linear full scale.</summary>
// 步进扫频/Bench 判稳配置（对齐 APx500 Settling 控件组）：
// 初学者最容易踩的两个坑：
//   1. 单位差异：这里的 TolerancePercent 是“线性幅值百分比（%）”，默认 1%（≈ 0.086 dB），
//      而 AnalyzerFilterConfig.SettlingToleranceDb 是“分贝差（dB）”，阅读不同调用点时要注意核对量纲；
//   2. 近零放大效应：当信号极微弱（如测底噪或高抑制带阻）趋近 0 时，相对百分比变化 |Δx| / |x| 会因分母极小
//      而剧烈抖动、永远无法判稳；因此必须引入 Floor（线性满量程底限，默认 1e-6 ≈ -120 dBFS）作为绝对变化下界保护。
public sealed class SweepSettlingConfig
{
    // 判稳算法选择（None = 不判稳，仅走延时；Average = 滑动平均判稳；Flat = 平坦度极差判稳，APx 默认）。
    public SettlingAlgorithm Algorithm { get; set; } = SettlingAlgorithm.Flat;

    // 切换激励后的初始盲等（跳过硬件管道延迟与滤波器剧烈暂态）：
    // - DelayTimeMs：固定盲等时长（单位 ms，默认 20 ms）；
    // - DelayCycles：按当前测试音频率折算的盲等周期数（单位 cycles，对应时间 = DelayCycles / f 秒，默认 3 周期）。
    public double DelayTimeMs { get; set; } = 20;
    public double DelayCycles { get; set; } = 3;

    // 判稳阶段的时间控制（单位分别为 ms 和 cycles）：
    // 在无算法（None）或最小判稳时长约束下，决定读数观察窗口的时长下限/步长。
    public double SettlingTimeMs { get; set; } = 60;
    public double SettlingCycles { get; set; }

    // 收敛窗口与波动判据：
    // - Points：参与平稳性判断的连续读数点数（默认 3 个连续读数）；
    // - TolerancePercent：允许的最大相对波动百分比（单位 %，默认 1%，即线性值波动不超过 ±1%）；
    // - Floor：绝对容差保护底限（单位：线性满量程比例 FS，默认 0.000001 = 10^-6，对应 -120 dBFS），
    //          读数低于或波动小于此底限时不再因极小分母导致误判“未稳定”。
    public int Points { get; set; } = 3;
    public double TolerancePercent { get; set; } = 1;
    public double Floor { get; set; } = 0.000001;
}

// ============================================================================
// 《模块导读》SignalReferenceSettings.cs —— 物理量纲参考基准与声电单位换算契约
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：Signal Path Setup 中的“References（参考值）”标定面板与 SignalPathConfig.References。
//    - 下游：所有需要把数字满量程（dBFS）换算成物理电压/功率/相对电平/声压级（Vrms、dBV、dBu、
//      dBr A/B、dBm、Watts、dB SPL1/2）的仪表、扫频和闭环调节模块。
//    - 解决的问题：把“数字世界的无量纲小数 [-1.0, +1.0]”锚定到“真实物理世界的电压（V）、
//      功率（W/dBm）和声压（Pa/dB SPL）”，同时严格区分模拟域与数字域两套参考库。
//
// 2. 直观类比 → 精确物理换算公式（具象消退）：
//    ADC/DAC 就像一把没有刻度的尺子，只能告诉你“当前信号占满格的几分之几”（dBFS）。
//    要想读出“实际是多少伏特或多少分贝声压”，必须先标定这把尺子的“满格电压”
//    （输入端 InputRef = FullScaleVoltageVrms，输出端 OutputRef = OutputFullScaleVoltageVrms），
//    再套用以下统一的物理换算链（设数字满幅正弦峰值 = 1.0，线性 RMS = √((1/N) Σ x[n]^2)）：
//      (1) 线性 RMS → dBFS：
//            L_dBFS = 20 · log10(√2 · RMS_linear)         （满幅正弦 RMS = 1/√2 ≈ 0.7071 → 0 dBFS）
//      (2) dBFS → 模拟有效值电压 Vrms（锚定满量程电压 V_FS_rms）：
//            V_rms = V_FS_rms · 10^(L_dBFS / 20)
//            注意：输入与输出的 V_FS_rms 可独立标定，因此真实物理电压增益为
//            Gain_dB = L_in_dBFS - L_out_dBFS + 20 · log10(V_in_FS / V_out_FS)。
//      (3) Vrms → dBV / dBu（常见专业/消费音频电压分贝标尺）：
//            L_dBV = 20 · log10(V_rms / 1.0 V)            （以 1 Vrms 为 0 dBV）
//            L_dBu = 20 · log10(V_rms / 0.77459667 V)     （以 1 mW @ 600 Ω 对应电压 √0.6 ≈ 0.7746 Vrms 为 0 dBu）
//      (4) Vrms → dBm / Watts（电功率标尺，依赖负载电阻 R，单位 Ω）：
//            P_W   = V_rms^2 / R_watts                    （常见扬声器负载 R = 8 Ω 或 4 Ω）
//            L_dBm = 10 · log10((V_rms^2 / R_dbm) / 0.001)（以 1 mW 为 0 dBm，默认 R_dbm = 600 Ω）
//      (5) 相对参考 dBr A / dBr B（自定义零点）：
//            L_dBr = 20 · log10(A_meas / A_ref) + Offset  （模拟域 A_ref 用 Vrms，数字域用线性 FS 比例）
//      (6) 声压级 dB SPL（麦克风输入校准，人耳听阈参考声压 p_0 = 20 µPa）：
//            若麦克风在已知校准声压级 L_cal（如 94 dB SPL = 1 Pa）下测得幅值为 A_cal（Spl1 / Spl2），
//            则任意实测幅值 A_meas 对应的声压级为：
//            L_SPL = L_cal + 20 · log10(A_meas / A_cal)
//
// 3. 推荐阅读顺序：
//    (1) ReferenceDomain（模拟域 vs 数字域）→ (2) ReferenceBank（单域的 A/B/SPL1/SPL2/Generator 基准库）
//    → (3) RegulationOptions（闭环查找目标工作点的搜索范围）→ (4) SignalReferenceSettings（总配置）。
// ============================================================================
namespace ApxRemix.Core.Models;

// 参考域枚举：决定 ReferenceBank 里的数值是按模拟电压（Vrms）解释，还是按数字满量程比例（FS，1.0 = 0 dBFS）解释。
public enum ReferenceDomain { Analog, Digital }

// 单个参考域（Analog 或 Digital）的基准数值库：
// - 在 Analog 库中：A、B、Spl1、Spl2、Generator 的物理单位均为 Vrms（有效值伏特）；
// - 在 Digital 库中：上述字段的物理单位均为无量纲满量程比例（线性 FS，例如 1.0 对应 0 dBFS，0.1 对应 -20 dBFS）。
// 为什么要把模拟库与数字库分开存？因为当用户把信号路径在模拟口与数字口之间切换时，两套基准互不覆盖，
// 避免把“1.0 Vrms”错误地当成“1.0 FS（0 dBFS）”导致 20 dB 以上的换算偏差。
public sealed record ReferenceBank
{
    // dBr A / dBr B 相对电平参考基准及附加偏置（OffsetA / OffsetB 单位为 dB）：
    // 例如设 A = 1.0 Vrms, OffsetA = 0 dB，则读数 0 dBrA 等价于 1.0 Vrms。
    public double A { get; init; } = 1;
    public double OffsetA { get; init; }
    public double B { get; init; } = 1;
    public double OffsetB { get; init; }

    // 声压级校准点 1 / 2（对应 LevelDisplayUnit.DbSpl1 / DbSpl2，常用于双麦克风各自校准）：
    // - Spl1 / Spl2：在已知校准声源（如 94 dB SPL = 1 Pa 活塞发声器）下记录到的参考幅值
    //   （模拟域默认 0.01 Vrms 即 10 mV/Pa 麦克风灵敏度；数字域为对应线性满量程比例）；
    // - Spl1Level / Spl2Level：对应的已知声压级（单位 dB SPL，默认 94 dB SPL = 1 Pa RMS）。
    public double Spl1 { get; init; } = 0.01;
    public double Spl1Level { get; init; } = 94;
    public double Spl2 { get; init; } = 0.01;
    public double Spl2Level { get; init; } = 94;

    // 发生器相对电平参考（dBrG，模拟域单位 Vrms，数字域单位线性 FS；默认 0.1 ≈ -20 dBFS）。
    public double Generator { get; init; } = 0.1;
}

// 闭环目标调节（Regulation）参数：
// 用于自动在 [StartDbfs, StopDbfs] 发生器激励区间内迭代搜索，寻找使输入读数达到目标值的工作点
// （典型应用：在 1 kHz 下自动扫出“功放输出失真 THD+N 恰好达到 1% 时的最大不失真输出电平”）。
// - Metric / Goal / Channel：监控的指标名、目标类型及目标通道选择策略；
// - StartDbfs / StopDbfs：发生器搜索电平的起止边界（单位 dBFS）；
// - Intervals：每次搜索划分的步进区间数；
// - FrequencyHz：搜索时的测试音频率（单位 Hz）；
// - TargetThdnPercent：目标 THD+N 百分比阈值（单位 %，默认 1% 即 -40 dB）。
public sealed record RegulationOptions
{
    public string Metric { get; init; } = "RMS Level";
    public string Goal { get; init; } = "Target value";
    public string Channel { get; init; } = "Specific channel";
    public double StartDbfs { get; init; } = -40;
    public double StopDbfs { get; init; } = -6;
    public int Intervals { get; init; } = 2;
    public double FrequencyHz { get; init; } = 1000;
    public double TargetThdnPercent { get; init; } = 1;
}

// 信号路径参考基准总配置：
// 初学者重点理解：修改本类里的任何参考值（如切换 600 Ω → 8 Ω 或修改 dBr 零点），
// 都只改变“如何把同一份数字样本翻译成物理读数”，绝不会改变硬件采集到的原始 PCM 样本。
public sealed record SignalReferenceSettings
{
    public RegulationOptions Regulation { get; init; } = new();

    // 模拟域与数字域两套独立参考库；Input / Output 分别指明当前输入端与输出端激活的是哪个域。
    public ReferenceBank Analog { get; init; } = new();
    public ReferenceBank Digital { get; init; } = new();
    public ReferenceDomain Input { get; init; }
    public ReferenceDomain Output { get; init; }

    // 功率换算所用的负载电阻（单位 Ω）：
    // 由 P = V_rms^2 / R 可知，同一电压在更小阻值上的功率更大（例如 2.83 Vrms 在 8 Ω 上为 1 W，在 4 Ω 上为 2 W）。
    // - InputDbmOhms / OutputDbmOhms：dBm 换算负载阻值（音频线路标准传统上为 600 Ω）；
    // - InputWattsOhms / OutputWattsOhms：Watts 换算负载阻值（功放/扬声器测试常用 8 Ω 或 4 Ω）。
    public double InputDbmOhms { get; init; } = 600;
    public double OutputDbmOhms { get; init; } = 600;
    public double InputWattsOhms { get; init; } = 8;
    public double OutputWattsOhms { get; init; } = 8;

    // 声学输出参考（用于人工嘴/参考扬声器按目标声压级驱动输出）：
    // - AcousticOutput：是否启用声学输出单位换算；
    // - AcousticPascalsPerVolt：发声换能器灵敏度（单位 Pa/V，将驱动电压 Vrms 映射为输出声压 Pa）；
    //   声压级换算公式：L_SPL = 20 · log10((V_rms · AcousticPascalsPerVolt) / 20e-6)；
    // - AcousticFrequencyHz / AcousticTargetSpl：声学输出校准频率（Hz）与目标参考声压级（dB SPL，默认 94 dB SPL = 1 Pa）。
    public bool AcousticOutput { get; init; }
    public double AcousticPascalsPerVolt { get; init; } = 1;
    public double AcousticFrequencyHz { get; init; } = 1000;
    public double AcousticTargetSpl { get; init; } = 94;

    // 参考频率（单位 Hz，默认 1000 Hz），用于 dBr / 相对频响归一化的基准频率。
    public double FrequencyHz { get; init; } = 1000;
}

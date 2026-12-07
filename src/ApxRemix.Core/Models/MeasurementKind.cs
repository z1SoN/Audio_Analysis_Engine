// ============================================================================
// 《模块导读》MeasurementKind.cs —— 全内核测量模式、算法口径与物理单位枚举字典
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：UI 下拉框、左侧导航栏、工程 JSON（经 JsonStringEnumConverter 按名字读写）。
//    - 下游：几乎所有 DSP 算法分支、音频引擎路由器与结果格式化器。
//    - 解决的问题：给全系统所有有限离散选项（工作模式、测量类型、滤波器拓扑、计权曲线、
//      加窗函数、IMD 标准、THD 参考口径、FRF 估计器等）建立统一词汇表，做到“选什么就走哪条数学公式”。
//
// 2. 直观类比 → 核心概念分界（具象消退）：
//    初学者最先要分清的，是本文件开头的 AppOperationMode —— Bench 实时模式 vs Sequence 批次模式：
//    - Bench Mode（工作台实时模式）：像把真实示波器、失真仪、频谱仪一字排开在实验台上，
//      由连续流式音频回调和固定仪表节拍持续驱动，随时拖动发生器滑块就能实时看读数变化；
//    - Sequence Mode（自动序列模式）：像产线自动化测试脚本，按步骤清单依次“切激励 → 等稳 →
//      采一段有限长度的记录 → 算指标 → 比对 Pass/Fail 限值 → 出测试报告”。
//    特别提醒：同名测量（例如 THD+N、Frequency Response）在 Bench 与 Sequence 下可能走不同的
//    采集与滤波路径，读代码和核对读数时务必先确认当前属于哪种模式！
//
// 3. 推荐阅读顺序：
//    (1) 工作模式与导航（AppOperationMode / NavigationViewKind / BenchMeasurementTab / BenchMeterKind）；
//    (2) 扫频与采集控制（SweepPhaseReferenceMode / RegulationOutcome / ChirpExecutionMode / FftTriggerMode）；
//    (3) 单位与测量口径（LevelDisplayUnit / AnalyzerWeighting / ThdReferenceMode / ImdMeasurementStandard）；
//    (4) 引擎与核心 DSP 算法选择（AudioBackendMode / GeneratorWaveform / FftWindowType / TransferFunctionCalculationMode）。
// ============================================================================
namespace ApxRemix.Core.Models;

/// <summary>APx500 两大核心工作模式（Bench Mode / Sequence Mode）。</summary>
// Bench 由连续流式采集与仪表时钟驱动（适合交互式调试与实时观测）；
// Sequence 按预设步骤依次取得有限长度记录并汇总 Pass/Fail 报告（适合可复现的批次自动化验证）。
public enum AppOperationMode
{
    Bench,
    Sequence
}

/// <summary>Sequence Mode 左侧导航栏的视图/测量项类型。</summary>
// 编号约定（向后兼容契约）：
//   - 0 ~ 8（SignalPathSetup .. InterchannelPhase）保留早期工程文件的原始枚举整数值；
//   - 106 起的新增条目与 APx500 原版 MeasurementType 枚举对齐（采用 100 + 原版枚举值的映射规则）。
public enum NavigationViewKind
{
    SignalPathSetup,
    LevelAndGain,
    ThdPlusN,
    SignalAnalyzer,
    FrequencyResponse,
    SequenceReport,
    SignalToNoiseRatio,
    CrosstalkOneChannelUndriven,
    InterchannelPhase,
    // Keep the original project-file values above. New catalog entries use 100 + APx MeasurementType.
    CrosstalkOneChannelDriven = 106,
    CrosstalkCustom = 108,
    DCLevel = 110,
    ContinuousSweep = 111,
    BandpassFrequencySweep = 112,
    SteppedFrequencySweep = 113,
    SteppedLevelSweep = 114,
    BandpassLevelSweep = 115,
    MeasurementRecorder = 117,
    MetadataRecorder = 118,
    MultitoneAnalyzer = 119,
    RegulatedFrequencySweep = 120,
    MaxOutput = 121,
    MaxOutputBurst = 122,
    Cmrr = 123,
    CmrrIec = 124,
    Noise = 125,
    Frequency = 126,
    DigitalErrorRate = 127,
    DynamicRange = 128,
    AcousticResponse = 129,
    DimImd = 130,
    Imd = 131,
    ImdLevelSweep = 132,
    DimLevelSweep = 133,
    BandpassLevel = 134,
    PassFail = 135,
    Sinad = 136,
    QpeakNoise = 137,
    NoiseRecorder = 138,
    ImdFrequencySweep = 139,
    CrosstalkFrequencySweepOneChannelUndriven = 140,
    CrosstalkFrequencySweepOneChannelDriven = 141,
    CrosstalkFrequencySweepCustom = 142,
    Psr = 143,
    PsrSweep = 144,
    Pesq = 145,
    PesqAverage = 146,
    Polqa = 147,
    PolqaAverage = 148,
    CompareEncodedBitstream = 149,
    DcLevelSweep = 150,
    VddRamp = 151,
    ModulatedNoise = 152,
    ImpedanceThieleSmall = 153,
    LoudspeakerProductionTest = 154,
    DcLevelDcx = 155,
    ResistanceDcx = 156,
    JitterFrequencySweep = 157,
    JitterLevelSweep = 158,
    LevelRatio = 159,
    SampleRate = 160,
    TedsData = 161,
    SignalAcquisition = 162,
    DutDelay = 163,
    TransferFunction = 164,
    AnsiS322ImdFrequencySweep = 165,
    Iec60118ImdFrequencySweep = 166,
}

// Sequence 相位仪表的角度折返显示区间（三者数学上相差 360° 的整数倍，仅决定在哪个角度处发生跳变）：
// - Minus90To270：[-90°, +270°)（APx500 通道间相位表默认，适合观察接近 0° 或 180° 反相的被测件不乱跳）；
// - Minus180To180：(-180°, +180°]（经典主值区间）；
// - ZeroTo360：[0°, 360°)。
public enum SequencePhaseMeterRange { Minus90To270, Minus180To180, ZeroTo360 }

/// <summary>Bench Mode 中央主工作区激活的测量面板。</summary>
public enum BenchMeasurementTab
{
    FftSpectrum,       // 实时 FFT 频谱分析仪（Signal Analyzer）
    SteppedSweep,      // 步进扫频/扫电平/扫相位（Stepped Sweep）
    Recorder,          // 随时间记录仪表曲线（Measurement Recorder）
    ContinuousSweep,   // 连续扫频 / Chirp 反卷积（Continuous Sweep）
    AcousticResponse,  // 声学响应（麦克风 SPL + IR 截断窗）
    TransferFunction,  // 双通道传递函数（Welch FRF + 相干度 γ²）
    SignalPath         // 信号路径设置面板
}

/// <summary>Bench Mode 可动态添加/移除的实时仪表类型。</summary>
// 这些实时仪表共用底层流式分析引擎输出的 BenchMeterSnapshot，每块仪表只负责取出自己对应的物理量并按单位格式化。
public enum BenchMeterKind
{
    RmsLevel,          // 有效值电平（RMS，受滤波与计权影响）
    Gain,              // 物理电压增益（dB，已考虑输入/输出各自满量程电压 V_FS）
    ThdPlusNRatio,     // 总谐波失真加噪声比（THD+N Ratio，% 或 dB）
    ThdPlusNLevel,     // 总谐波失真加噪声绝对残余电平（dBFS / Vrms 等）
    Sinad,             // 信纳比 SINAD = Total / (Noise + Distortion)（dB，约等于 -THD+N_dB）
    PureThd,           // 纯谐波失真（仅计入 H2..Hn 整数倍谐波，不含宽带本底噪声）
    BandpassLevel,     // 窄带带通滤波器输出电平（抑制带外噪声与谐波，专测单频分量）
    ImdRatio,          // 互调失真比（IMD Ratio，SMPTE / CCIF / DFD / DIM）
    Frequency,         // 实测主信号频率（Hz）
    PeakLevel,         // 瞬时峰值电平（Peak，用于判断削波裕量）
    NoiseFloor,        // 去除基波和谐波后的宽带本底噪声电平
    InterChannelPhase, // 通道间相位差（Ch2 相对 Ch1，单位 deg）
    DcLevel,           // 直流偏置分量（DC Level，线性满量程比例或 mV）
    CrestFactor,       // 峰均比 Crest Factor = 20·log10(Peak / RMS)（dB；纯正弦为 +3.01 dB）
    ChannelBalance,    // 立体声道平衡度（Ch2 - Ch1 电平差，单位 dB）
    RmsLevelRatio,     // 两通道 RMS 电平比（单位 dB）
    InputSampleRate,   // 实测输入时钟采样率 Fs（Hz）
    Bits,              // 数字有效位深检测（Active Bits / Data Bits）
    DigitalErrorRate   // 数字码型误码率（Digital Error Rate / BER）
}

/// <summary>步进扫频相位参考模式（滞后为负，通道差折返至 [−180°, +180°)）。</summary>
// 相位永远是“相对量”——没有参考信号就谈不上相位。
// - Auto：双输入频率扫频采用 Ch2 相对 Ch1，其他轴优先采用同步激励参考；
// - SynchronousExcitation：相对本机发出的逐样本同步参考波形（需要后端提供对齐的 SyncReference）；
// - Ch2RelativeToCh1：以 Ch1 为参考，测量 Ch2 相对 Ch1 的相位差（要求 HasIndependentDualChannels = true）；
// - None：无有效相位参考（相位结果置 null）。
public enum SweepPhaseReferenceMode
{
    Auto,
    SynchronousExcitation,
    Ch2RelativeToCh1,
    None
}

/// <summary>逐点电平闭环调节结果状态（严格区分未启用、已达标、触及幅值上限与未收敛）。</summary>
// 闭环调节的四种终态彼此含义完全不同，不可混为一谈：
// Converged 才算真正达到目标；LimitReached 说明被测件增益不够或发生器已顶到安全限幅；NotConverged 说明反馈不稳定。
public enum RegulationOutcome
{
    /// <summary>未启用逐点调节。</summary>
    NotRequested,

    /// <summary>实测电平收敛至目标容差内（达标）。</summary>
    Converged,

    /// <summary>发生器触及允许输出上限/下限仍无法达到目标电平（未达标）。</summary>
    LimitReached,

    /// <summary>迭代耗尽仍未收敛至目标容差内（未达标）。</summary>
    NotConverged
}

/// <summary>Continuous Sweep 与 Acoustic Response 的测量来源模式（清晰隔离实测、开环与虚拟演示）。</summary>
public enum ChirpExecutionMode
{
    /// <summary>实测当前活跃音频后端（播放真实一次性 Chirp 并采集完整响应；拔线/无信号时明确失败，绝不回退仿真）。</summary>
    LiveEngine,

    /// <summary>开环 WAV 文件分析（先导出激励 Chirp WAV，再导入外部录制响应 WAV 反卷积）。</summary>
    OpenLoopWav,

    /// <summary>旧工程的演示模式标记，打开时迁移到 LiveEngine。</summary>
    VirtualDemo
}

/// <summary>连续扫频的相位参考及显示方式。</summary>
// 连续扫频经反卷积得到冲激响应 IR 后，相位可通过不同数学变换呈现：
// - IrPeakAligned：以冲激响应主峰位置作为时间零点 t=0（消除了整体纯传输延迟引起的线性相移）；
// - Wrapped：折返相位，限制在 (-180°, +180°] 内；
// - Unwrapped：解卷绕连续相位，消除 ±180° 处的 360° 跳变，便于观察群延迟斜率；
// - RelativeToCh1：Ch2 相对 Ch1 的相位差；
// - Excess：超额相位 = 总相位 - 最小相位（通过 Hilbert 变换由幅频特性推出最小相位），反映非最小相位延迟与全通特性。
public enum ContinuousPhaseMode
{
    IrPeakAligned,
    Wrapped,
    Unwrapped,
    RelativeToCh1,
    Excess
}

/// <summary>单输入测量通道选择（用于 Acoustic Response 等指定麦克风输入路）。</summary>
public enum InputChannelSelection
{
    Channel1,
    Channel2
}

/// <summary>Analyzer 陷波器调谐模式。</summary>
// 测 THD+N 时，必须用极窄陷波器把基波 f0 干净地“挖掉”，剩下的能量才是谐波 + 噪声。
// 陷波中心频率如何跟踪 f0？
// - Generator：直接跟踪本机信号发生器的设定频率（闭环测试最快最稳）；
// - Measured：跟踪输入端实测到的基波频率（适合测试外部 CD 机/蓝牙等独立信号源）；
// - Fixed：锁定在用户手工指定的固定频率（FixedNotchFrequencyHz），不随信号漂移。
public enum NotchTuningMode
{
    Generator,
    Measured,
    Fixed
}

/// <summary>Analyzer 仪表参考通道选择。</summary>
public enum AnalyzerReferenceChannel
{
    None,
    Channel1,
    Channel2
}

/// <summary>双音发生器路由模式。</summary>
// - Sum：把两个音调在每路内线性叠加输出（用于单通道互调测试）；
// - Split：Ch1 仅输出主音，Ch2 仅输出次音（用于声道分离或双频对比测试）。
public enum DualToneRoutingMode
{
    Sum,
    Split
}

/// <summary>FFT 采集触发模式。</summary>
// 触发决定“从连续采样流里的哪一个精确样本点开始截取 N 点 FFT 窗口”：
// - FreeRun：自由连续采集，不等边沿；
// - RisingEdge / FallingEdge：当触发通道波形向上/向下穿过阈值门限时触发；
// - PositiveZeroCrossing：波形由负变正过零点触发（稳定锁定周期信号起始相位）；
// - Generator：与本机发生器内部周期/突发事件同步触发。
public enum FftTriggerMode
{
    FreeRun,
    RisingEdge,
    FallingEdge,
    PositiveZeroCrossing,
    Generator
}

/// <summary>FFT 频谱平均模式。</summary>
// 多帧频谱平均用于压低随机噪声波动或捕捉峰值包络（注意：前两种在功率谱域平均，Synchronous 在时域复数平均）：
// - None：单帧瞬时频谱，不做平均；
// - Exponential：指数加权滑动平均（IIR 平滑，响应快且持续运行）；
// - Linear：等权算术平均指定帧数 N_avg（噪声方差降低为 1 / N_avg）；
// - Synchronous：时域同步平均（先对时域波形逐样本相加再做 FFT，要求严格触发对齐，可真正压低非相干噪声底）；
// - MaximumHold / MinimumHold：每个频格保留历史最大值/最小值包络。
public enum FftAverageMode
{
    None,
    Exponential,
    Linear,
    Synchronous,
    MaximumHold,
    MinimumHold
}

/// <summary>步进扫频自变量类型。</summary>
// 决定步进扫频实验的横轴（自变量 X）改变的是哪一个物理量：频率（Hz）、电平（dBFS）、相位（deg）还是直流偏置（FS）。
public enum SweepAxisType
{
    Frequency,
    Level,
    Phase,
    GeneratorOffset
}

// 扫频时驱动发生器的音调来源类型（常规单音或双音/IMD/DFD 中的某一频率参数）。
public enum SweepToneSource
{
    Sine,
    DualToneA,
    DualToneB,
    ImdFrequency1,
    ImdFrequency2,
    DfdMeanFrequency,
    DfdDifferenceFrequency
}

/// <summary>步进扫频横轴步进分布方式。</summary>
// - Logarithmic：对数等比步进（相邻点比值恒定，人耳与波特图最常用，如 20 Hz~20 kHz）；
// - Linear：线性等差步进（相邻点差值恒定，扫电平 dBFS、扫相位 deg 或窄带精细扫描常用）；
// - CustomTable：完全按用户提供的自定义点表执行；
// - R10 / R20 / R40 / R80：ISO 3 优先数（Renard 雷纳德数系），每十倍频程按标准声学网格取 10/20/40/80 点
//   （如 100, 125, 160, 200, 250, 315, 400, 500, 630, 800, 1000 Hz 对应 R10 近似 1/3 倍频程中心频率）。
public enum SweepSpacingMode
{
    Logarithmic,
    Linear,
    CustomTable,
    R10,
    R20,
    R40,
    R80
}

/// <summary>步进扫频纵轴展示指标。</summary>
public enum SweepYMetric
{
    RelativeDb,
    GainDb,
    LevelDbfs,
    ThdPlusNPercent,
    ThdPlusNDb
}

/// <summary>Bench Mode Measurement Recorder 跟踪指标枚举。</summary>
public enum RecorderMetricKind
{
    RmsLevelDbfs,
    ThdPlusNDb,
    FrequencyHz,
    MultiAll,
    PeakLevelDbfs,
    BandpassLevelDbfs,
    ThdNLevelDbfs,
    SinadDb,
    CrestFactorDb,
    DcLevelMv,
    GainDb,
    PhaseDeg,
    ImdRatioPercent,
    RmsLevelRatioDb,
    InputSampleRate,
    ErrorRate
}

/// <summary>Recorder 触发启动方式。</summary>
// 记录仪按触发条件选开始时刻；需要过阈值时还要指定上升或下降方向。
public enum RecorderTriggerMode
{
    Immediate,
    LevelAboveThreshold,
    LevelBelowThreshold,
    PositiveZeroCrossing,
    Generator,
    InstantaneousLevel
}

public enum RecorderEdgeSlope { Rising, Falling }

/// <summary>分析仪电平显示单位。</summary>
// 所有单位均从数字满量程 dBFS 结合 SignalPathConfig（FullScaleVoltageVrms）与 SignalReferenceSettings 换算得到：
// - Dbfs：数字满量程分贝（0 dBFS = 峰值 1.0 的满幅正弦，线性 RMS = 1/√2 ≈ 0.7071）；
// - Vrms：模拟有效值电压（V_rms = V_FS · 10^(dBFS/20)）；
// - Dbv：相对 1.0 Vrms 的电压分贝（20·log10(V_rms / 1.0)）；
// - Dbu：相对 0.77459667 Vrms（即 1 mW @ 600 Ω）的电压分贝；
// - Dbr / DbrB：相对用户自定义参考 A / B 的相对分贝；
// - Dbm：相对 1 mW（在指定负载电阻 R 上）的功率分贝；
// - DbSpl / DbSpl1 / DbSpl2：声压级（相对 20 µPa 听阈，通过麦克风灵敏度 mV/Pa 或校准点 Spl1/Spl2 换算）；
// - Watts：电功率瓦数（V_rms^2 / R_watts）。
public enum LevelDisplayUnit
{
    Dbfs,
    Vrms,
    Dbv,
    Dbu,
    Dbr,
    DbrB,
    Dbm,
    DbSpl,
    DbSpl1,
    DbSpl2,
    Watts
}

/// <summary>失真比仪表显示单位（百分比或 dB）。</summary>
// 换算关系：Ratio_dB = 20 · log10(Ratio_Percent / 100)。例如 1% = -40 dB，0.1% = -60 dB，0.001% = -100 dB。
public enum DistortionDisplayUnit
{
    Percent,
    Db
}

/// <summary>示波器残余波形增益模式（对齐 APx500 ResidualDisplay：Off / x1 / x10 / x100 / x1K / x10K / x100K）。</summary>
// 失真残余往往比基波小 60~100 dB（千分之一到十万分之一），在示波器上肉眼几乎是一条直线；
// 通过线性放大 x10 ~ x100K 即可把微弱的谐波、交越毛刺或底噪清晰展开。
public enum ResidualDisplayGain
{
    Off = 0,
    X1 = 1,
    X10 = 10,
    X100 = 100,
    X1K = 1000,
    X10K = 10000,
    X100K = 100000
}

/// <summary>分析仪计权与去加重滤波器类型（对齐 APx500 WtFilterType）。</summary>
// 计权滤波器位于 RMS/失真检波之前，按人耳听觉灵敏度或广播去加重曲线对不同频段加权：
// - Flat：平直不计权（所有通带内频率权重 0 dB）；
// - AWeighting / BWeighting / CWeighting：IEC 61672 声级计计权（A 计权模拟低声压人耳曲线，大幅衰减低频嗡声与超高频）；
// - Ccir1k / Ccir2k：ITU-R BS.468 广播噪声计权（分别在 1 kHz / 2 kHz 处归一化为 0 dB，在 6.3 kHz 处有明显提升）；
// - Deemphasis50us / 75us（及叠加 A 计权版本）：模拟 FM 广播/CD 去加重一阶低通网络（50 µs 欧洲/中国，75 µs 北美）；
// - Ccitt / CMessage：电话语音通带噪声计权曲线（聚焦 300 Hz~3.4 kHz 话音带）。
public enum AnalyzerWeighting
{
    Flat,
    AWeighting,
    CWeighting,
    Ccir1k,
    Ccir2k,
    Deemphasis50us,
    Deemphasis75us,
    BWeighting,
    Deemphasis50usA,
    Deemphasis75usA,
    Ccitt,
    CMessage
}

/// <summary>分析仪高通滤波器拓扑（对齐 APx500 HP4 Butterworth 与 HP5 Elliptic 高通）。</summary>
// Butterworth4（4 阶巴特沃斯）通带最平坦；Elliptic5（5 阶椭圆）阻带滚降更陡峭（可更彻底滤除 50/60 Hz 交流哼声）。
public enum HighPassFilterType
{
    Butterworth4,
    Elliptic5
}

/// <summary>分析仪低通滤波器拓扑（对齐 APx500 LP8 Butterworth 与 AES17 砖墙低通）。</summary>
// - Butterworth8：8 阶巴特沃斯（通带平坦，-48 dB/oct 滚降）；
// - Aes17：AES17 标准陡峭砖墙低通（用于阻挡 Class-D 功放高频开关载波或 DAC 镜频噪声进入音频测量）；
// - Elliptic8：8 阶椭圆低通（过渡带极窄）。
public enum LowPassFilterType
{
    Butterworth8,
    Aes17,
    Elliptic8
}

/// <summary>带通电平表选择性（对齐 APx500 6阶 Butterworth 1/3、1/6、1/12、1/24 倍频程带通）。</summary>
// 枚举整数值 N 表示 1/N 倍频程宽度（N 越大带宽越窄、对邻频干扰抑制越强，但建立稳态时间越长）；
// SecondOrderQ10 (=0) 表示经典二阶固定品质因数 Q = 10 带通滤波器。
public enum BandpassSelectivity
{
    ThirdOctave = 3,
    OneOctave = 1,
    NinthOctave = 9,
    SixthOctave = 6,
    TwelfthOctave = 12,
    TwentyFourthOctave = 24,
    SecondOrderQ10 = 0
}

/// <summary>互调失真测量标准（对齐 APx500 IMDType：SMPTE / CCIF / DFD）。</summary>
// 不同标准检测非线性互调边带的位置不同：
// - Smpte / Mod：低频调制高频，测量高频附近的调幅边带 f_H ± k·f_L；
// - Ccif / Dfd：高频双音（如 19 + 20 kHz），测量落入低频带的差频产物 f2 - f1、2f1 - f2 等；
// - DimEmulation：动态互调失真（方波 + 正弦波，专测功放压摆率/瞬态互调 TIM）；
// - Iec60118：助听器标准互调测试。
public enum ImdMeasurementStandard
{
    Auto,
    Smpte,
    Ccif,
    Dfd,
    DimEmulation,
    Mod,
    Iec60118
}

/// <summary>DFD / CCIF 互调产物阶次组合（对齐 APx500 IMDMode：d2 / d3 / d23 / d25）。</summary>
// D2=仅二阶差频（f2-f1）；D3=仅三阶产物（2f1-f2, 2f2-f1）；D23=二三阶合并；D25=二至五阶合并。
public enum ImdMeasurementMode
{
    D2,
    D3,
    D23,
    D25
}

/// <summary>THD 分母参考标准（对齐 APx500 默认总 RMS 参考与 IEEE 基波参考）。</summary>
// 初学者重点注意：当失真很小时（< 1%），两者数值几乎一致；但当失真较大（如 10% 以上）时，
// TotalRmsIec（分母 = √(基波² + 谐波² + 噪声²)）永远 <= 100%，而 FundamentalIeee（分母 = 仅基波）可大于 100%。
public enum ThdReferenceMode
{
    /// <summary>APx500 默认（IEC）：THD = Harmonics / Total RMS。</summary>
    TotalRmsIec,

    /// <summary>IEEE 标准：THD = Harmonics / Fundamental RMS。</summary>
    FundamentalIeee
}

/// <summary>读数稳定判定算法（对齐 APx500 TimeDomainFilters.SettlingType）。</summary>
// - None：不做收敛检测，按固定时间等待后直接取数；
// - Average：对连续若干帧读数求均值并检验均值变化是否落入容差；
// - Flat：检验最近 Points 个读数的极差（最大与最小之差）是否都在容差以内（APx500 默认）。
public enum SettlingAlgorithm
{
    None,
    Average,
    Flat
}

/// <summary>连续扫频激励波形类型（对齐 APx500 ApChirp 与标准对数 LogChirp）。</summary>
// - ApChirp / LogChirp：瞬时频率随时间指数增长的连续扫频正弦，通过反卷积一次性解出冲激响应 IR 与 Farina 谐波；
// - FastSweep：把多个离散频率正弦按预设周期数首尾拼接成一段连续激励，兼顾扫频速度与单音 THD+N 测量。
public enum ContinuousChirpType
{
    ApChirp,
    LogChirp,
    FastSweep
}

// 连续扫频核心计算的执行方：Local 为本机纯托管 DSP 引擎，Bx71Usb 为外接硬件/USB 加速通道。
public enum ContinuousSweepComputeBackend
{
    Local,
    Bx71Usb
}

/// <summary>音频引擎后端模式。</summary>
// 决定原始 PCM 采样流的物理来源与时钟基准：
// - VirtualSimulator：旧版内部数学仿真回环（加载旧工程时已自动迁移至 APx ASIO Loopback）；
// - Wasapi：Windows 原生音频会话接口（支持共享/独占模式）；
// - Asio：专业低延迟声卡驱动接口（支持精确多通道映射与往返延迟同步）；
// - WavFile：离线音频文件流后端（按 InputFilePlan 逐块喂给分析链路）。
public enum AudioBackendMode
{
    VirtualSimulator,
    Wasapi,
    Asio,
    WavFile
}

// 输出连接器路由（允许“输入来自 WAV 文件或外部源，输出设为 ExternalSource”等解耦组合）。
public enum AudioOutputConnector
{
    VirtualLoopback, Wasapi, Asio, ExternalSource
}

/// <summary>信号发生器波形类型。</summary>
// 涵盖单音/双音正弦、方波、多音（Multitone）、互调（SMPTE/CCIF/DIM）、随机噪声（白噪/粉噪/IEC/EN 节目噪声）、
// 文件回放（WavPlayback）、突发正弦（SineBurst）以及数字接口位测试码型（ConstantValue/WalkingOnes/WalkingZeros/BitTest）。
public enum GeneratorWaveform
{
    Sine,
    DualTone,
    Square,
    Multitone,
    ImdSmpte,
    ImdCcif,
    WhiteNoise,
    PinkNoise,
    WavPlayback,
    SineBurst,
    Dim30,
    Dim100,
    DimB,
    DimB8,
    IecProgrammeNoise,
    EnProgrammeNoise,
    SineVarPhase,
    ConstantValue,
    WalkingOnes,
    WalkingZeros,
    BitTest
}

/// <summary>FFT 分析所用的时域加窗函数类型。</summary>
// 有限长度 N 点截断会产生频谱泄漏，不同窗函数在“主瓣宽度（频率分辨力）”与“旁瓣衰减（动态范围）”之间权衡：
// - Rectangular / NoneMoveToBinCenter：矩形窗（ENBW = 1.0 bin，主瓣最窄但旁瓣高 -13 dB，仅适合整周期同步信号）；
// - Hann：汉宁窗（经典通用窗，ENBW = 1.5 bin，旁瓣 -31.5 dB）；
// - FlatTop：平顶窗（主瓣很宽但扇贝损失 < 0.02 dB，最适合精确读取非整周期单音的峰值幅度）；
// - BlackmanHarris / BlackmanHarris4 / Equiripple / Dolph150~250：高动态范围低旁瓣窗（旁瓣抑制可达 -92 dB 到 -250 dB，
//   专为 24-bit 高精度音频测超低失真谐波而设，防止强基波旁瓣淹没 -120 dBc 的微弱谐波）。
public enum FftWindowType
{
    Hann,
    BlackmanHarris,
    FlatTop,
    Rectangular,
    BlackmanHarris4,
    Equiripple,
    Dolph150,
    Dolph200,
    Dolph250,
    NoneMoveToBinCenter
}

/// <summary>APx transfer function estimators.</summary>
// 双通道传递函数（FRF）的三种频域估计器（记参考输入为 X，被测输出为 Y，自谱为 G_xx / G_yy，互谱为 G_xy / G_yx）：
// - H1 = G_xy / G_xx：假设噪声主要出现在输出端 Y，对输出噪声无偏（声学/电学最常用）；
// - H2 = G_yy / G_yx：假设噪声主要出现在输入参考端 X，对输入噪声无偏（共振峰附近更准确）；
// - MagnitudeOnly = √(G_yy / G_xx)：仅比较两路自谱幅度比，丢弃相位信息（不依赖两路时间对齐）。
// 注：当相干度 γ² = |G_xy|² / (G_xx · G_yy) → 1（高信噪比线性系统）时，H1、H2 与 MagnitudeOnly 幅值完全收敛一致。
public enum TransferFunctionCalculationMode
{
    H1,
    H2,
    MagnitudeOnly
}

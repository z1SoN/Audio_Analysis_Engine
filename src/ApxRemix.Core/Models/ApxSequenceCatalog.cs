// ============================================================================
// 《模块导读》ApxSequenceCatalog.cs —— Sequence 模式测量项内置目录与位标志分类
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：APx500 10.0 的 Add Measurement（添加测量）对话框分类规范。
//    - 下游：Sequence 模式的左侧测量浏览器、添加测量弹窗以及项目导航视图映射。
//    - 解决的问题：把几十种音频测量（电平、THD+N、扫频、串扰、声学、语音感知等）
//      整理成“稳定内部 ID + 展示名称 + 多标签分类”的只读目录契约。
//
// 2. 直观类比 → 数据契约（具象消退）：
//    就像实验室仪器柜里的工具目录：一把“声学响应”工具既属于“扫频抽屉”，也属于
//    “失真抽屉”和“声学抽屉”。与其复制三份条目，不如给每条目录贴上一组二进制位标志
//    （[Flags] 枚举），用按位或（|）把一个测量同时挂到多个分类标签页下。
//
// 3. 推荐阅读顺序：
//    (1) 先看 ApxSequenceCategory 的 2 的幂次位编码（1, 2, 4, 8, ...）；
//    (2) 再看 ApxSequenceCatalogEntry 如何分离机器识别的 Id 与人类阅读的 Name；
//    (3) 最后浏览 ApxSequenceCatalog.Categories（标签顺序）与 All（完整候选表）。
// ============================================================================
using Group = ApxRemix.Core.Models.ApxSequenceCategory;

namespace ApxRemix.Core.Models;

// [Flags] 位标志枚举：每个分类独占一个二进制位（2^0 到 2^7）。
// 为什么用位运算？因为一个测量常跨越多个领域（例如 AcousticResponse 同时属于 Sweeps、Distortion、Acoustic），
// 通过 (entry.Category & targetTab) != 0 即可在 O(1) 时间内判断某条目是否应出现在指定分类页。
// 注意：本目录列出的是 APx500 10.0 内置候选全集；连接真实硬件后，实际可用集合还会随设备能力与已安装选件增减。
[Flags]
public enum ApxSequenceCategory
{
    None = 0,       // 0b0000_0000：未归类
    Basic = 1,      // 0b0000_0001：基础常用测量（电平、频响、THD+N、SNR、相位等）
    Meters = 2,     // 0b0000_0010：单点/实时仪表类测量（直流、RMS 噪声、频率、串扰等）
    Sweeps = 4,     // 0b0000_0100：扫描类测量（步进扫频、连续扫频、电平扫描、记录仪等）
    Distortion = 8, // 0b0000_1000：非线性失真类测量（THD+N、IMD、DIM、多音等）
    Crosstalk = 16, // 0b0001_0000：声道串扰类测量（单路激励/单路未激励/自定义）
    Perceptual = 32,// 0b0010_0000：听觉感知语音质量评估（PESQ / POLQA）
    Acoustic = 64,  // 0b0100_0000：电声/扬声器测量（声学响应、阻抗与 Thiele-Small、产线测试等）
    All = 128       // 0b1000_0000：全部测量总表页（几乎所有条目都会按位或上 Group.All）
}

// 单条目录元数据（不可变 record）：
// - Id：程序内部、工程文件与原版 SDK 对接使用的稳定标识符（不随界面语言改变）；
// - Name：展示给用户的英文标准名称（与 APx500 Add Measurement 对话框资源对齐）；
// - Category：按位组合的分类掩码，决定此测量出现在哪些 UI 选项卡中。
public sealed record ApxSequenceCatalogEntry(string Id, string Name, ApxSequenceCategory Category);

/// <summary>
/// Built-in candidates for the APx500 10.0 Add Measurement dialog. Connected devices expose
/// their available subset through GetAllMeasurementNames, which also includes installed custom measurements.
/// </summary>
public static class ApxSequenceCatalog
{
    // 选项卡的展示顺序：APx500 对话框总是把 All 放在第一位，其余按原版 MeasurementGroup 枚举顺序排列。
    // 使用 Array.AsReadOnly 封装成只读视图，防止调用方在运行期意外篡改静态目录。
    public static IReadOnlyList<ApxSequenceCategory> Categories { get; } = Array.AsReadOnly<Group>(
        [Group.All, Group.Basic, Group.Meters, Group.Sweeps, Group.Distortion, Group.Crosstalk, Group.Perceptual, Group.Acoustic]);

    // 以下条目按 Id/英文显示名对齐 APx500 10.0.0.17 的 MeasurementGroups.Groups / GetAvailableMeasurements。
    // 初学者容易混淆的点：
    //   1. Id 与 NavigationViewKind 的枚举成员名大多一致，但目录里的项并非全部都有纯本地 DSP 实现，
    //      部分项目在连接原版硬件/SDK 时通过 NativeSequenceTarget 委派执行。
    //   2. 这里仅是“菜单索引”，不含任何测量参数或采样数据；具体配置存放在 ProjectStateFile 与各 *Config 模型中。
    public static IReadOnlyList<ApxSequenceCatalogEntry> All { get; } = Array.AsReadOnly<ApxSequenceCatalogEntry>(
    [
        new("AcousticResponse", "Acoustic Response", Group.Sweeps | Group.Distortion | Group.Acoustic | Group.All),
        new("AnsiS322ImdFrequencySweep", "ANSI S3.22 IMD Frequency Sweep", Group.Sweeps | Group.Distortion | Group.Acoustic | Group.All),
        new("BandpassFrequencySweep", "Bandpass Frequency Sweep", Group.Sweeps | Group.All),
        new("BandpassLevel", "Bandpass Level", Group.Meters | Group.All),
        new("BandpassLevelSweep", "Bandpass Level Sweep", Group.Sweeps | Group.All),
        new("Cmrr", "CMRR", Group.Meters | Group.All),
        new("CmrrIec", "CMRR IEC", Group.Meters | Group.All),
        new("CompareEncodedBitstream", "Compare Encoded Bitstream to Reference", Group.All),
        new("ContinuousSweep", "Continuous Sweep", Group.Sweeps | Group.Distortion | Group.Crosstalk | Group.All),
        new("CrosstalkFrequencySweepCustom", "Crosstalk Sweep, Custom", Group.Sweeps | Group.Crosstalk | Group.All),
        new("CrosstalkFrequencySweepOneChannelDriven", "Crosstalk Sweep, One Channel Driven", Group.Sweeps | Group.Crosstalk | Group.All),
        new("CrosstalkFrequencySweepOneChannelUndriven", "Crosstalk Sweep, One Channel Undriven", Group.Sweeps | Group.Crosstalk | Group.All),
        new("CrosstalkCustom", "Crosstalk, Custom", Group.Meters | Group.Crosstalk | Group.All),
        new("CrosstalkOneChannelDriven", "Crosstalk, One Channel Driven", Group.Meters | Group.Crosstalk | Group.All),
        new("CrosstalkOneChannelUndriven", "Crosstalk, One Channel Undriven", Group.Basic | Group.Meters | Group.Crosstalk | Group.All),
        new("DCLevel", "DC Level", Group.Meters | Group.All),
        new("DcLevelDcx", "DC Level (DCX)", Group.Meters | Group.All),
        new("DcLevelSweep", "DC Level Sweep", Group.Sweeps | Group.All),
        new("DigitalErrorRate", "Digital Error Rate", Group.All),
        new("DimImd", "DIM", Group.Meters | Group.Distortion | Group.All),
        new("DimLevelSweep", "DIM Level Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("DutDelay", "DUT Delay", Group.Basic | Group.All),
        new("DynamicRange", "Dynamic Range - AES17", Group.Meters | Group.All),
        new("Frequency", "Frequency", Group.Meters | Group.All),
        new("FrequencyResponse", "Frequency Response", Group.Basic | Group.Sweeps | Group.All),
        new("Iec60118ImdFrequencySweep", "IEC 60118-0 IMD Frequency Sweep", Group.Sweeps | Group.Distortion | Group.Acoustic | Group.All),
        new("Imd", "IMD (DFD/MOD/SMPTE/CCIF)", Group.Meters | Group.Distortion | Group.All),
        new("ImdFrequencySweep", "IMD (DFD/MOD/SMPTE/CCIF) Frequency Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("ImdLevelSweep", "IMD (DFD/MOD/SMPTE/CCIF) Level Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("ImpedanceThieleSmall", "Impedance/Thiele-Small", Group.Acoustic | Group.All),
        new("SampleRate", "Input Sample Rate", Group.Meters | Group.All),
        new("InterchannelPhase", "Interchannel Phase", Group.Basic | Group.Meters | Group.All),
        new("JitterFrequencySweep", "Jitter Frequency Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("JitterLevelSweep", "Jitter Level Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("LevelAndGain", "Level and Gain", Group.Basic | Group.Meters | Group.All),
        new("LevelRatio", "Level Ratio", Group.Meters | Group.All),
        new("LoudspeakerProductionTest", "Loudspeaker Production Test", Group.Acoustic | Group.All),
        new("MaxOutput", "Maximum Output", Group.Meters | Group.All),
        new("MaxOutputBurst", "Maximum Output (CEA-2006)", Group.Meters | Group.All),
        new("MeasurementRecorder", "Measurement Recorder", Group.Sweeps | Group.Distortion | Group.All),
        new("MetadataRecorder", "Metadata Recorder", Group.Sweeps | Group.All),
        new("ModulatedNoise", "Modulated Noise", Group.Meters | Group.Distortion | Group.Acoustic | Group.All),
        new("MultitoneAnalyzer", "Multitone Analyzer", Group.Distortion | Group.All),
        new("QpeakNoise", "Noise (Q-peak per ITU-R BS.468-4)", Group.Meters | Group.All),
        new("Noise", "Noise (RMS)", Group.Meters | Group.All),
        new("NoiseRecorder", "Noise Recorder (RMS)", Group.Sweeps | Group.All),
        new("PassFail", "Pass/Fail", Group.All),
        new("Pesq", "PESQ", Group.Perceptual | Group.All),
        new("PesqAverage", "PESQ (Averaged)", Group.Perceptual | Group.All),
        new("Polqa", "POLQA", Group.Perceptual | Group.All),
        new("PolqaAverage", "POLQA (Averaged)", Group.Perceptual | Group.All),
        new("Psr", "PSR", Group.Meters | Group.All),
        new("PsrSweep", "PSR Frequency Sweep", Group.Sweeps | Group.All),
        new("RegulatedFrequencySweep", "Regulated Frequency Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("ResistanceDcx", "Resistance (DCX)", Group.Meters | Group.All),
        new("SignalAcquisition", "Signal Acquisition", Group.All),
        new("SignalAnalyzer", "Signal Analyzer", Group.All),
        new("SignalToNoiseRatio", "Signal to Noise Ratio", Group.Basic | Group.Meters | Group.All),
        new("Sinad", "SINAD", Group.Meters | Group.Distortion | Group.All),
        new("SteppedFrequencySweep", "Stepped Frequency Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("SteppedLevelSweep", "Stepped Level Sweep", Group.Sweeps | Group.Distortion | Group.All),
        new("TedsData", "TEDS Data", Group.Acoustic | Group.All),
        new("ThdN", "THD+N", Group.Basic | Group.Meters | Group.Distortion | Group.All),
        new("TransferFunction", "Transfer Function", Group.Acoustic | Group.All),
        new("VddRamp", "Vdd Ramp", Group.All)
    ]);
}


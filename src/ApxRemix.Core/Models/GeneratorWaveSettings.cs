// ============================================================================
// 《模块导读》GeneratorWaveSettings.cs —— 信号发生器进阶波形与数字测试码型参数
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：GeneratorConfig（挂载在其 WaveSettings 属性下）与界面发生器设置面板。
//    - 下游：音频信号发生器（SignalGenerator）、互调失真（IMD）分析仪与数字误码/位深测试。
//    - 解决的问题：统一管理双音/互调测试（SMPTE / DIN / CCIF-DFD）的频率与幅度比规则、
//      文件播放通道映射，以及数字通路位测试（Constant / Walking 1s / Walking 0s / BitTest）的位宽截断。
//
// 2. 直观类比 → 数学模型（具象消退）：
//    互调失真（IMD）就像同时按下钢琴的一低一高两个琴键，检查功放是否“串味”生出新的杂音频率；
//    不同国际标准规定了不同的双音频率组合与响度配比：
//    - SMPTE 4:1：60 Hz 低音（幅度 1）+ 7 kHz 高音（幅度 0.25，即比低音小 12.04 dB）；
//    - DIN 4:1：250 Hz + 8 kHz（幅度比 4:1）；
//    - CCIF / DFD：由中心频率 f_mean 与差频 Δf 反推等幅双音 f_A = f_mean - Δf/2, f_B = f_mean + Δf/2。
//    数字码型测试则像往串口发特定比特图案（如逐位走 1），检查传输链路的每一位有没有卡死或被截断。
//
// 3. 推荐阅读顺序：
//    (1) 先看 GeneratedSignal 与 SmpteStimulus 枚举；
//    (2) 再看 Tones() 与 CanGenerateTones() 如何根据采样率 Fs 和奈奎斯特频率 Fs/2 校验双音合法性；
//    (3) 最后看 TruncateWord() 的 32 位左对齐位掩码运算。
// ============================================================================
namespace ApxRemix.Core.Models;

// 双通道发生器的逻辑成分选择：A 代表主音/成分 A，B 代表次音/成分 B（例如两路分别输出不同频率或相位）。
public enum GeneratedSignal { A, B }

// SMPTE / DIN 互调失真激励的幅度配比标准（低频分量幅度 : 高频分量幅度）：
// - Smpte4To1：经典 4:1（高音幅度 = 低音的 0.25 倍，约 -12.04 dB）；
// - Smpte10To1：10:1（高音幅度 = 0.1 倍，-20 dB）；
// - Smpte1To1：等幅 1:1；
// - Din：德国工业标准 DIN（默认 250 Hz + 8000 Hz，幅度比 4:1）。
public enum SmpteStimulus { Smpte4To1, Smpte10To1, Smpte1To1, Din }

// 信号发生器专属进阶参数（不可变 record，通常作为 GeneratorConfig.WaveSettings 的值对象）：
public sealed record GeneratorWaveSettings
{
    // A、B 是发生器内部的两组参数源，Ch1 与 Ch2 可独立绑定到 A 或 B，
    // 用于双频、可变相位、互调等需要两通道差异激励的场景；
    // FileCh1 / FileCh2 是 WAV 文件回放时的源声道编号，注意此处采用面向用户的 1 起算编号（1=左, 2=右）。
    public GeneratedSignal FreqCh1 { get; init; }
    public GeneratedSignal FreqCh2 { get; init; } = GeneratedSignal.B;
    public GeneratedSignal PhaseCh1 { get; init; }
    public GeneratedSignal PhaseCh2 { get; init; } = GeneratedSignal.B;
    public GeneratedSignal ImdCh1 { get; init; }
    public GeneratedSignal ImdCh2 { get; init; } = GeneratedSignal.B;
    public int FileCh1 { get; init; } = 1;
    public int FileCh2 { get; init; } = 2;

    // --- 数字接口测试码型参数（ConstantValue / WalkingOnes / WalkingZeros / BitTest）---
    // - DigitalBits：有效码字位宽（8~24 bit，默认 24 bit）；
    // - SamplesPerStep：步进码型（如 Walking Ones）每移动 1 个比特保持多少个采样点（单位 samples）；
    // - TrackConstant：为 true 时，Ch2 的常量码字自动跟踪 Ch1；
    // - ConstantCh1 / ConstantCh2：32 位有符号整数表示的常量码型（高位左对齐，0x40000000 对应正半满幅 +0.5 FS）。
    public int DigitalBits { get; init; } = 24;
    public int SamplesPerStep { get; init; } = 1;
    public bool TrackConstant { get; init; } = true;
    public int ConstantCh1 { get; init; } = 0x40000000;
    public int ConstantCh2 { get; init; } = 0x40000000;

    // --- 互调失真（IMD）激励参数（频率单位均为 Hz）---
    public SmpteStimulus SmpteType { get; init; } = SmpteStimulus.Smpte4To1;
    public DualToneRoutingMode ImdMode { get; init; }
    public double SmpteLowHz { get; init; } = 60;
    public double SmpteHighHz { get; init; } = 7000;
    public double DinLowHz { get; init; } = 250;
    public double DinHighHz { get; init; } = 8000;
    // 默认保留 19.5 kHz 中心频 + 1 kHz 差频（即经典 19 kHz + 20 kHz CCIF/DFD 双音），兼顾旧工程默认值兼容。
    public double DfdMeanHz { get; init; } = 19500;
    public double DfdDifferenceHz { get; init; } = 1000;

    // 根据当前 IMD 波形类型计算实际双音频率与幅度比：
    // 返回值：(A = 低音频率 Hz, B = 高音频率 Hz, BtoA = 高音相对低音的线性幅度比)。
    // 数学关系：
    //   - CCIF/DFD：f_A = f_mean - Δf/2，f_B = f_mean + Δf/2，等幅 BtoA = 1.0；
    //     例如 19500 Hz ± 500 Hz = (19000 Hz, 20000 Hz)，其二阶差频产物正好落在 1000 Hz。
    //   - DIN：(DinLowHz, DinHighHz, 0.25)；
    //   - SMPTE：(SmpteLowHz, SmpteHighHz, 1.0 / 0.1 / 0.25)。
    public (double A,double B,double BtoA) Tones(GeneratorWaveform wave) => wave switch
    {
        GeneratorWaveform.ImdCcif => (DfdMeanHz-DfdDifferenceHz/2,DfdMeanHz+DfdDifferenceHz/2,1),
        _ when SmpteType == SmpteStimulus.Din => (DinLowHz,DinHighHz,.25),
        _ => (SmpteLowHz,SmpteHighHz,SmpteType switch {SmpteStimulus.Smpte1To1=>1,SmpteStimulus.Smpte10To1=>.1,_=>.25})
    };

    // 奈奎斯特采样定理边界检查（rate 即采样率 Fs，单位 Hz）：
    // 离散时间信号所能无混叠表示的最高频率严格小于 Fs / 2（奈奎斯特频率）。
    // 因此必须满足 0 < f_A < f_B < Fs / 2；例如在 Fs = 44100 Hz 时 19+20 kHz 合法，但若 Fs = 32000 Hz（Fs/2 = 16 kHz）就会混叠。
    public bool CanGenerateTones(GeneratorWaveform wave,int rate)
    {
        var (a,b,_)=Tones(wave);
        return a>0 && b>a && b<rate*.5;
    }

    // 判断波形是否属于数字位测试码型（这类波形绕过模拟幅度缩放语义，直接按精确整数码字输出）。
    public static bool IsDigital(GeneratorWaveform w) =>
        w is GeneratorWaveform.BitTest or GeneratorWaveform.ConstantValue or GeneratorWaveform.WalkingOnes or GeneratorWaveform.WalkingZeros;

    // 32 位左对齐码字截断（保留最高 DigitalBits 位，低位全部清零）：
    // 数学与位运算原理：C# 中 -1 的补码是全 1（0xFFFFFFFF）；
    // 当 DigitalBits = 24 时，32 - 24 = 8，(-1 << 8) = 0xFFFFFF00；
    // 按位与之后，高 24 位原样保留，低 8 位清零。音频数字接口（I2S / AES3 / ASIO Int32）均采用高位对齐格式，
    // 这样做可以精准验证接收链路在 8~24 bit 范围内是否存在位丢失或抖动噪声污染。
    public int TruncateWord(int word) => word & (-1 << (32-Math.Clamp(DigitalBits,8,24)));
}

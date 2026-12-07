// ============================================================================
// 《模块导读》SweepNesting.cs —— 嵌套扫频（Nested Sweep）主/副轴组合规则与单位映射
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：Bench Stepped Sweep 配置界面、BenchWorkspaceSettings 与 FrequencySweepConfig。
//    - 下游：步进扫频执行器（双层嵌套循环调度器）以及多曲线图例/坐标标签格式化器。
//    - 解决的问题：规定在“双变量扫描实验”中，给定内层主轴变量（Primary）后，
//      外层副轴（Secondary）合法的候选变量有哪些，以及每种扫描变量对应的物理单位是什么。
//
// 2. 直观类比 → 逻辑约束模型（具象消退）：
//    嵌套扫频就像编程里的两层 for 循环：
//      for (外层副轴 = -24, -12, -3 dBFS)      // 例如切换 3 个输入电平档位
//          for (内层主轴 = 20 Hz .. 20 kHz)    // 每个档位跑一条完整频响曲线
//    最终在同一张图上画出 3 条叠加曲线（曲线族）。
//    显然，外层循环和内层循环绝不能修改同一个旋钮（例如内外层同时扫频率会互相覆盖）；
//    而且当主轴是外部未知信号源（ExternalFrequency）时，本机无法主动控制扫描节奏，因此不允许嵌套。
//
// 3. 推荐阅读顺序：
//    先看 BenchSweepSource 枚举涵盖的全部可扫描物理量，再看 Options() 的互斥过滤规则，最后看 Unit()。
// ============================================================================
namespace ApxRemix.Core.Models;

// Bench 步进扫频支持的所有扫描激励源（既可作主轴，也可在满足互斥条件时作嵌套副轴）：
// - GeneratorFrequency / Level / Phase / Offset：常规单音的频率（Hz）、电平（dBFS）、声道相位差（°）、直流偏置（FS）；
// - ExternalFrequency：外部信号源扫频（本机仅被动跟踪输入频率）；
// - DualToneA / DualToneB：双音信号的两个独立频率（Hz）；
// - ImdFrequency1 / ImdFrequency2：SMPTE/DIN 互调双音的低频/高频（Hz）；
// - DfdMeanFrequency / DfdDifferenceFrequency：CCIF/DFD 互调的中心频率与两音差频（Hz）。
public enum BenchSweepSource
{
    GeneratorFrequency, GeneratorLevel, GeneratorPhase, GeneratorOffset,
    ExternalFrequency, DualToneA, DualToneB, ImdFrequency1, ImdFrequency2,
    DfdMeanFrequency, DfdDifferenceFrequency
}

public static class SweepNesting
{
    // 根据已选定的内层主轴（primary），返回合法的外层嵌套副轴候选列表：
    // 规则推导：
    //   1. 主轴为 ExternalFrequency 时，系统不掌控扫描步进，直接返回空数组（禁止嵌套）；
    //   2. 默认允许以幅度类/相位类参数（Level / Offset / Phase）作外层，并剔除与 primary 相同的项，
    //      防止内外两层循环同时改写同一个发生器属性；
    //   3. 对成对出现的双音频率参数（如 DualToneA ↔ DualToneB、DFD 中心频 ↔ DFD 差频），
    //      额外允许把“另一半频率参数”作为外层副轴（例如外层改变 DFD 差频，内层扫中心频）；
    //      若主轴是非频率参数（如扫电平），则允许把 GeneratorFrequency 加入副轴，实现“多频率电平扫描曲线族”。
    public static BenchSweepSource[] Options(BenchSweepSource primary)
    {
        if (primary == BenchSweepSource.ExternalFrequency) return [];
        var sources = new List<BenchSweepSource> { BenchSweepSource.GeneratorLevel, BenchSweepSource.GeneratorOffset, BenchSweepSource.GeneratorPhase };
        sources.Remove(primary);
        var otherTone = primary switch
        {
            BenchSweepSource.DualToneA => BenchSweepSource.DualToneB,
            BenchSweepSource.DualToneB => BenchSweepSource.DualToneA,
            BenchSweepSource.ImdFrequency1 => BenchSweepSource.ImdFrequency2,
            BenchSweepSource.ImdFrequency2 => BenchSweepSource.ImdFrequency1,
            BenchSweepSource.DfdMeanFrequency => BenchSweepSource.DfdDifferenceFrequency,
            BenchSweepSource.DfdDifferenceFrequency => BenchSweepSource.DfdMeanFrequency,
            _ => BenchSweepSource.GeneratorFrequency
        };
        if (otherTone != primary) sources.Add(otherTone);
        return sources.ToArray();
    }

    // 返回每种扫描源对应的标准物理单位字符串，供界面输入框校验与多曲线图例（如 "-12 dBFS" / "1000 Hz"）统一复用：
    // - GeneratorOffset → "FS"（有符号数字满量程比例，范围 [-1, +1]）
    // - GeneratorLevel  → "dBFS"（相对数字满幅的对数电平）
    // - GeneratorPhase  → "°"（声道相位差，单位度 deg）
    // - 其余频率类源    → "Hz"
    public static string Unit(BenchSweepSource source) => source switch
    {
        BenchSweepSource.GeneratorOffset => "FS",
        BenchSweepSource.GeneratorLevel => "dBFS",
        BenchSweepSource.GeneratorPhase => "°",
        _ => "Hz"
    };
}

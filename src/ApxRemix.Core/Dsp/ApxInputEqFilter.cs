// ============================================================================
// 《模块导读》 ApxInputEqFilter.cs —— 双槽位实时 IIR 输入均衡器（APxRT SetEqFilter）
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline.ProcessPacket（紧接在通道增益微调与滤波前 Raw Peak 统计之后）。
//   - 下游：交流参考支路（频相检测）与主带宽/计权链路——因此本均衡器对整条实时测量链全部下游仪表生效。
//   - 解决的问题：在模拟前端或声学测量中补偿传声器/前置放大器的频响偏差，或串联两级自定义 IIR 滤波。
//
// 【直观类比 → 数学模型】
//   就像调音台输入通道最前端串联的 2 个可独立旁路的均衡器插件槽（Slot 0 → Slot 1）。
//   每个槽位内含左/右两套独立状态的 StreamingIirCascade（每节 B0 = 1，整体乘 overallGain），
//   传递函数为 H(z) = overallGain · Π_i (1 + b1_i·z⁻¹ + b2_i·z⁻²) / (1 + a1_i·z⁻¹ + a2_i·z⁻²)。
//
// 【推荐阅读顺序】
//   1. 看 Slot 定义：理解“分声道开关 On1/On2”与“左右独立状态 Left/Right”。
//   2. 看 SetEqFilter：重点留意同阶更新时调用 CopyHistoryFrom 保留延迟历史的工程细节。
// ============================================================================
namespace ApxRemix.Core.Dsp;

/// <summary>
/// APxRT 10.0.0.17 原生输入均衡器（SetEqFilter，APxRT.c 10004e70 / 1000e3b0）。
/// 维护两个独立槽位（index = 0、1），每个槽位为任意阶实系数 Biquad 级联，支持逐声道使能，
/// 在过零频相检测与主带宽滤波之前原地作用于输入波形。
/// </summary>
public sealed class ApxInputEqFilter
{
    // 单个均衡槽位状态：
    //   - On1 / On2：左、右声道各自的使能开关；关闭时跳过滤波（但原有实例保留）。
    //   - Left / Right：各声道独立的 IIR 级联状态机，跨音频块保留 DF2T 延迟寄存器。
    private sealed class Slot
    {
        public bool On1;
        public bool On2;
        public StreamingIirCascade Left = StreamingIirCascade.Bypass();
        public StreamingIirCascade Right = StreamingIirCascade.Bypass();
    }

    // 固定 2 个串联槽位（index = 0 先执行，index = 1 后执行），对齐 APxRT 双 EQ 槽位架构。
    private readonly Slot[] _slots = [new(), new()];

    /// <summary>
    /// 配置指定槽位（0 或 1）的 IIR Biquad 均衡器系数，对齐 <c>TwoChannelMeasurer.SetEqFilter</c>。
    /// 每节传递函数为 <c>(1 + b1·z⁻¹ + b2·z⁻²) / (1 + a1·z⁻¹ + a2·z⁻²)</c>，整体乘 <paramref name="overallGain"/>。
    /// </summary>
    // 参数说明：
    //   - order：滤波器总阶数（偶数，sectionCount = order / 2；<= 1 时退化为直通 Bypass）。
    //   - b1, b2, a1, a2：长度至少为 sectionCount 的各节系数数组。
    //   - overallGain：整条级联的线性总增益（无量纲）。
    //   - index：槽位号（仅支持 0 或 1）；on1 / on2：Ch1 / Ch2 使能标志。
    public void SetEqFilter(int order, double[] b1, double[] b2, double[] a1, double[] a2,
        double overallGain, int index, bool on1, bool on2)
    {
        if (index is < 0 or > 1)
            throw new ArgumentOutOfRangeException(nameof(index), "APxRT SetEqFilter supports slot 0 or 1.");
        int sectionCount = order / 2;
        var slot = _slots[index];
        slot.On1 = on1;
        slot.On2 = on2;
        if (sectionCount <= 0)
        {
            slot.Left = StreamingIirCascade.Bypass();
            slot.Right = StreamingIirCascade.Bypass();
            return;
        }
        var sections = new StreamingIirCascade.BiquadCoeffs[sectionCount];
        for (int i = 0; i < sectionCount; i++)
            sections[i] = new(1.0, b1[i], b2[i], a1[i], a2[i]);

        bool sameOrder = slot.Left.SectionCount == sectionCount;
        var nextLeft = new StreamingIirCascade(sections, overallGain, useApxStateOrder: true);
        var nextRight = new StreamingIirCascade(sections, overallGain, useApxStateOrder: true);
        // APxRT 1000e3b0: 同阶更新系数时保留已有延迟历史，仅在阶数改变时重建滤波节。
        // 【为什么同阶保留历史】实时微调 EQ 曲线时若清零延迟寄存器，输出波形会出现瞬时台阶脉冲。
        if (sameOrder)
        {
            nextLeft.CopyHistoryFrom(slot.Left);
            nextRight.CopyHistoryFrom(slot.Right);
        }
        slot.Left = nextLeft;
        slot.Right = nextRight;
    }

    // 依次按槽位 0 → 槽位 1 原地处理左、右声道时域样本（线性瞬时幅值，满幅正弦峰值 1.0）。
    public void ProcessInPlace(Span<double> left, Span<double> right)
    {
        for (int i = 0; i < _slots.Length; i++)
        {
            var slot = _slots[i];
            if (slot.On1 && !slot.Left.IsBypass) slot.Left.ProcessInPlace(left);
            if (slot.On2 && !slot.Right.IsBypass) slot.Right.ProcessInPlace(right);
        }
    }

    // 清空两个槽位所有声道的 DF2T 延迟寄存器，但保留已安装的系数与使能开关。
    public void Reset()
    {
        foreach (var slot in _slots)
        {
            slot.Left.Reset();
            slot.Right.Reset();
        }
    }
}

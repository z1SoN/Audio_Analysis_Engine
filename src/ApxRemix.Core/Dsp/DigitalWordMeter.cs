// ============================================================================
// 《模块导读：DigitalWordMeter.cs —— 数字音频原始码字、位活动与整字错误率监视器》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：刚从音频输入接口（ASIO / 数字口 / 环回）收到的原始 StereoAudioBlock
//      （必须位于任何 EQ、增益缩放、计权滤波或重采样之前，确保比特位原封不动）。
//    - 下游：UI 层的“数字字监视灯（32 位二进制/十六进制指示灯：Data / Activity）”与
//      “数字环回错误率（Word Error Rate）”面板。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：它就像把 32 颗小 LED 探针直接焊在数字音频总线的 32 根数据线上：
//      * Data 展示最近一个采样点的 32 位电平（1 亮 0 灭）；
//      * Activity 展示过去 250 ms 内哪几位曾经发生过 0/1 翻转（一眼看出当前音频究竟是
//        16-bit 还是 24-bit：16-bit 音频只有高 16 位在闪，低 16 位恒灭！）；
//      * ErrorRate 在已知参考码流（DigitalPattern）时统计错字比例：badWords / period。
//    - 数学表达：
//      * 浮点还原 32-bit 有符号码字：w[n] = (uint)(int)clamp(round(x[n] · 2³¹), -2³¹, 2³¹ - 1)；
//      * 窗口位翻转掩码：Activity = OR_{n=0..M-1} (w[n] XOR w[0])，其中 M = round(Fs / 4) ≈ 250 ms。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看顶部两个只读记录结构 DigitalWordChannel / DigitalWordReading，认清对外数据契约；
//    (2) 再看 DigitalWordMeter.Add（理解 250 ms 跨块窗口累计与边界结算）；
//    (3) 最后看内部 struct Channel 的 Add/End 与底部 ToWord 换算。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// 单声道数字字读数：
//   - Data：最新一个样本还原出的 32 位高位对齐 PCM 码字（无符号视图，便于按位显示）；
//   - Activity：最近一个完整 250 ms 窗口内曾发生 0<->1 翻转的比特掩码（1 表示活动，0 表示静默/卡死）；
//   - ErrorRate：最近窗口内整字不匹配的样本比例（范围 [0, 1]，无参考码流或被禁用时为 null）。
public readonly record struct DigitalWordChannel(uint? Data, uint? Activity, double? ErrorRate);
// 双声道汇总读数（ExactPcm 标记采集链路是否为无损逐位直通）。
public readonly record struct DigitalWordReading(int SampleRate, bool ExactPcm, DigitalWordChannel Left, DigitalWordChannel Right);

/// <summary>Input word monitors before any EQ, gain, weighting or resampling.</summary>
public sealed class DigitalWordMeter
{
    // 单声道统计状态机（值类型，随窗口边界结算，在采样率/ExactPcm/声道模式改变时整体清零）。
    private struct Channel
    {
        private uint first, changes;  // 本窗口首字 w[0] 与累计异或变化掩码
        private int badWords;         // 本窗口与期望码字不一致的样本数（按整字计，单字错多位也只算 1 个错字）
        private bool valid, hasReference; // 本窗口所有样本是否均在 [-1, 1] 有效范围内 / 是否具备可比对参考
        private uint? data, activity; // 最新字（逐样本刷新）与已结算的活动掩码（满 250 ms 才刷新）
        private double? errorRate;    // 已结算的整字错误率（满 250 ms 才刷新）
        // Data 随新样本更新。Activity 与错误率依赖报告窗口，缺失参考时无法提供错误率。
        public readonly DigitalWordChannel Reading => new(data,activity,hasReference ? errorRate : null);

        // 从归一化样本恢复 32 位字。以窗口第一个字为参照，对每一位检查它是否曾翻转。
        // 易踩坑点：为何常量全 0 或有效位全 1 时要主动关闭错误率（hasReference = false）？
        //           因为网线/光纤断开、硬件静音或 ADC 饱和也会持续送出全 0 或全 1，
        //           若此时报告“0% 误码率”会给工程师造成“链路完好”的危险错觉。
        public void Add(double sample,double[]? reference,int i,DigitalPatternReference? pattern,bool start)
        {
            data=ToWord(sample);
            if (start)
            {
                first=data.GetValueOrDefault(); changes=0; badWords=0;
                valid=true; hasReference=true;
            }
            // XOR 把不同的位标为 1，OR 将变化累积到窗口末尾。无法转换的样本使本窗活动统计失效。
            if (data is uint word) changes |= word ^ first;
            else valid=false;
            // 仅针对可用的参考模式比较整字。某些全零或有效位全一的常量模式在这里禁用错误率。
            uint? expected=reference != null && i < reference.Length ? ToWord(reference[i]) : null;
            if (expected == null || pattern == null) { hasReference=false; return; }
            int shift=32-Math.Clamp(pattern.Depth,1,32);
            uint allOnes=uint.MaxValue << shift;
            if (pattern.Constant && (expected.Value==0 || expected.Value==allOnes)) hasReference=false;
            if (data!=expected) badWords++;
        }
        // 活动掩码标示窗口内曾改变的位。错误率是错误样本字数除以字数，每个错字只计一次。
        public void End(int count)
        {
            activity=valid ? changes : null;
            errorRate=valid && hasReference ? (double)badWords/count : null;
        }
    }
    // ---- 跨块保持的窗口状态 ----
    private int rate, cursor;   // 当前 Fs（Hz）与本 250 ms 窗口内已累计的样本数
    private bool exact, dual;   // 链路精确 PCM 标志与是否独立双声道
    private Channel left, right;
    // 将当前两路的状态连同采样率、精确 PCM 标识一起交给显示层。没有独立第二声道时右侧使用缺省值。
    public DigitalWordReading Reading => new(rate,exact,left.Reading,dual ? right.Reading : default);

    // 按采样率换算约 250 ms 的统计窗口。是否有独立右声道、字精度标识或采样率改变都会开始新窗。
    public void Add(StereoAudioBlock block)
    {
        if (block.SampleRate<=0) return;
        if (rate!=block.SampleRate || exact!=block.ExactPcm || dual!=block.HasIndependentDualChannels)
        {
            cursor=0; left=default; right=default; rate=block.SampleRate;
            exact=block.ExactPcm; dual=block.HasIndependentDualChannels;
        }
        int period=Math.Max(1,(int)Math.Round(rate/4.0));
        for (int i=0, count=Math.Min(block.Left.Length,block.Right.Length);i<count;i++)
        {
            var reference=block.DigitalPattern;
            left.Add(block.Left[i],reference?.Left,i,reference,cursor==0);
            if (dual) right.Add(block.Right[i],reference?.Right,i,reference,cursor==0);
            // 音频块可以跨越报告边界。恰好收满才结算活动和错误率，余下样本自然进入下一窗。
            if (++cursor==period)
            {
                left.End(period); right.End(period); cursor=0;
            }
        }
    }

    // 将 [−1,1] 换算为有符号 32 位定点数后保留位图。+1 饱和到最大正数，越界或非有限输入返回缺失。
    private static uint? ToWord(double sample)
    {
        if (!double.IsFinite(sample) || sample is < -1 or > 1) return null;
        return unchecked((uint)(int)Math.Clamp(Math.Round(sample*2147483648.0),int.MinValue,int.MaxValue));
    }
}

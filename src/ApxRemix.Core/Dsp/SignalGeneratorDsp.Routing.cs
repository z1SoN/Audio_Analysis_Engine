// ============================================================================
// 《模块导读：SignalGeneratorDsp.Routing.cs —— 数字位图激励与双音通道路由》
//
// 1. 模块定位（上游 / 下游）：
//    - 作为 SignalGeneratorDsp 的 partial 分部文件，承接 FillBlock 里的两类专用分支：
//      (a) FillDigitalPattern：直接产出逐位精确的数字音频测试码字（绕过增益/EQ/抖动），
//          下游对接硬件数字接口（AES/EBU、S/PDIF、I²S）以及接收端的 DigitalWordMeter / ApxBitErrorAnalyzer；
//      (b) FillTwoTones：为 DualTone / SMPTE IMD / CCIF IMD 提供 Sum（两音混和）与 Split（左右分路）路由。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 数字码字就像向数字电缆发“已知密电”：BitTest 使用 24 位线性反馈移位寄存器（LFSR，
//      生成多项式掩码 0x8C76EF），Walking Ones/Zeros 让单个 1 或 0 逐位走过有效字长，
//      接收端只要核对前后样本间的位递推关系，就能揪出任何一位翻转、短路或卡死。
//    - 双音路由遵循峰值预算：两正弦相加的最大瞬时峰值可达 1 + ratio，因此 Sum 模式除以 (1 + ratio)
//      以保证总峰值恰好等于设定电平 amplitude，不产生削波。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看状态字段与 ResetPattern（了解切图样时为何要重置移位寄存器起点）；
//    (2) 再看 FillDigitalPattern（重点理解 24-bit 码字左对齐到 32-bit 有符号整数再除以 2³¹ 的无损封装）；
//    (3) 最后看 FillTwoTones 的 Sum 与 Split 归一化区别。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

public sealed partial class SignalGeneratorDsp
{
    // ---- 数字测试图样跨块状态（仅在停用、切换波形类型或调用 Reset() 时由 ResetPattern 复位）----
    private GeneratorWaveform _patternKind;  // 上一块输出的数字图样种类，用来判断用户是否刚切换图样
    private uint _bitTestState;              // 24 位 LFSR 移位寄存器当前状态（非零种子 0xFFFFFE，确保不陷入全 0 死锁）
    private long _walkPosition;              // Walking Ones/Zeros 当前步进位置（单位：samples），跨块连续推进

    // 重新选择测试图样时恢复初始位状态，让接收端有确定的起点去辨认位移和丢位。
    private void ResetPattern(GeneratorWaveform waveform)
    {
        _patternKind=waveform;
        _bitTestState=0xfffffe;
        _walkPosition=0;
    }

    // 生成逐位精确的数字接口测试码字：
    //   - BitTest：24 位 LFSR 伪随机码流，最高位（bit 23 = 0x800000）为 1 时左移并异或多项式 0x8C76EF
    //     （与 ApxBitErrorAnalyzer 的 32 位多项式 0x8C76EF00 高 24 位完全对应！）；
    //   - WalkingOnes / WalkingZeros：每隔 repeat 个样本将活动比特向左移动一位，循环扫描整个 bits 位宽；
    //   - ConstantValue：输出用户指定的固定十六进制字（可设置 Ch2 跟随或独立）。
    // 易踩坑点：为何除以 2³¹（2147483648.0）而不是 2³¹ - 1？
    //   IEEE 754 double 有 53 位尾数，足以无损精确表示所有 32 位有符号整数除以 2³¹ 后的定点小数
    //   （范围 [-1.0, 1.0 - 2⁻³¹]），接收端乘回 2³¹ 即可逐位还原原始整数码字。
    private void FillDigitalPattern(GeneratorConfig config,Span<double> left,Span<double> right)
    {
        var settings=config.WaveSettings;
        int bits=Math.Clamp(settings.DigitalBits,8,24);
        int repeat=Math.Max(1,settings.SamplesPerStep);
        long period=(long)repeat*bits;
        int a=settings.TruncateWord(settings.ConstantCh1);
        int b=settings.TrackConstant ? a : settings.TruncateWord(settings.ConstantCh2);
        const double fullScale=2147483648.0;
        // 直接构造数字码字。Bit Test 按状态产生图样，Walking 模式让一位沿字长移动；Walking Zeros 再按位取反。
        for(int i=0;i<left.Length;i++)
        {
            if (config.Waveform==GeneratorWaveform.BitTest)
            {
                // 24-bit CRC feedback, aligned to the high bits of a signed PCM word.
                // 反馈移位寄存器根据最高位选择是否异或抽头掩码，截成 24 位后左对齐到 32 位 PCM 字。
                uint taps=(_bitTestState&0x800000)!=0 ? 0x8c76efu : 0;
                _bitTestState=((_bitTestState<<1)^taps)&0xffffff;
                a=b=settings.TruncateWord(unchecked((int)(_bitTestState<<8)));
            }
            else if(config.Waveform!=GeneratorWaveform.ConstantValue)
            {
                int word=1<<(int)((_walkPosition/repeat)%bits);
                if(config.Waveform==GeneratorWaveform.WalkingZeros) word=~word;
                a=b=word<<(32-bits);
                if(++_walkPosition>=period) _walkPosition=0;
            }
            // 带符号的 32 位码字除以 2³¹ 得归一化 PCM。整字图样这样可沿用浮点音频接口，同时保留各有效位。
            left[i]=config.Channel1Enabled ? a/fullScale : 0;
            right[i]=config.Channel2Enabled ? b/fullScale : 0;
        }
    }

    // 双音合成与立体声路由（服务于 DualTone、SMPTE IMD、CCIF IMD）：
    //   - incA, incB：A/B 两音的数字角频率增量（rad/sample），驱动公共的 _phasePrimary / _phaseSecondary；
    //   - ratio：B 音相对 A 音的线性幅度比（例如 SMPTE 4:1 时 ratio = 0.25，CCIF 1:1 时 ratio = 1.0）；
    //   - routing == Split：左右声道各自输出单个音（按 first/second 映射），B 音按 amplitude * ratio 缩放；
    //   - routing == Sum：两音按 (sin φ₁ + ratio·sin φ₂) / (1 + ratio) 叠加，保证合成峰值严格等于 amplitude。
    private void FillTwoTones(GeneratorConfig cfg,double incA,double incB,double ratio,DualToneRoutingMode routing,
        GeneratedSignal first,GeneratedSignal second,double amp1,double amp2,double phase2,Span<double> left,Span<double> right)
    {
        double Sample(GeneratedSignal route,double amplitude,double phase)
        {
            // 分路时每路各取一个音，求和时按 1+ratio 缩放。两个正弦偶尔会峰值同向，相加仍要服从总幅度预算。
            if (routing==DualToneRoutingMode.Split)
                return route==GeneratedSignal.A ? amplitude*Math.Sin(_phasePrimary+phase) :
                    Math.Min(1,amplitude*ratio)*Math.Sin(_phaseSecondary+phase);
            return amplitude*(Math.Sin(_phasePrimary+phase)+ratio*Math.Sin(_phaseSecondary+phase))/(1+ratio);
        }
        // 两个振荡器每采样各推进一次，两路输出只是在公共振荡器上取不同的音和相位。
        for(int i=0;i<left.Length;i++)
        {
            left[i]=cfg.Channel1Enabled ? Sample(first,amp1,0) : 0;
            right[i]=cfg.Channel2Enabled ? Sample(second,amp2,phase2) : 0;
            _phasePrimary=WrapPhase(_phasePrimary+incA);
            _phaseSecondary=WrapPhase(_phaseSecondary+incB);
        }
    }
}

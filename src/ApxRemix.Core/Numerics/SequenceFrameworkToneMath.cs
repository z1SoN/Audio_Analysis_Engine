// ============================================================================
// 《模块导读》SequenceFrameworkToneMath.cs — .NET Framework 原生单音相位、扣除与残差陷波内核
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件由 .NET Framework v4.0.30319 csc.exe 同时编入所有 3 个独立数值子进程
//      （SequenceBinWorker.exe [x86]、SequenceDesktopWorker.exe [x64]、SequenceX87Worker.exe [x86]）。
//    - 上游：SequenceBinWorker.ToneMath.cs（操作码 -6/-7/-8）与 SequenceX87Worker.cs（命令 2/3/4）。
//    - 下游：.NET Framework 4.x 运行时数学库（在 32 位 x86 下由 Legacy JIT 降级为 80 位 x87 硬件指令）。
//
// 2. 直观类比与核心原理（具象消退）：
//    - 在失真（THD+N / SINAD）与残差分析中，基波往往比噪声和谐波高出 100 dB 以上（能量差 10^10 倍）。
//      要测出藏在巨浪底下的微弱杂波，需要三步手术刀式操作：
//      (1) BinPhase：精确算出基波在帧起点的正弦相位 phase = atan2(Im, Re) + π/2 - π·δ；
//      (2) SubtractSine：在时域用拟合正弦逐点相减，消掉绝大部分基波能量；
//      (3) ApplyResidualNotch：针对残差功率谱，在 [0.5·f0, 2·f0] 范围内套用一个 6 阶模拟原型
//          带阻（陷波）滤波器——中心 ±3 频格直接归零，边缘频格按 3 对共轭极点与三重零点的
//          连续时间 s 域传递函数幅值平方 |H(j·2π·k/f0)|² 衰减，干净抹去基波窗主瓣残余而保留 2 次及以上谐波。
//
// 3. 为什么看似普通的 40 行 C# 还要独立放到 .NET Framework 进程里编译？
//    - 请看 BinPhase 的 `angle + Math.PI / 2.0 - Math.PI * fractionalBin` 与 SubtractSine 的
//      `Math.Sin(phase) * amplitude`：在 32 位 .NET Framework 下，JIT 把 Math.Atan2 / Math.Sin
//      编译成 x87 的 FPATAN / FSIN，其 64 位扩展精度结果直接留在 ST(0) 寄存器里参与紧随其后的
//      加法或乘法，之后才舍入为 53 位 double。同样一行 C# 在 64 位 .NET 8 下会走 SSE2 提前 53 位舍入！
//
// 4. 推荐阅读顺序：
//    BinPhase -> SubtractSine -> ApplyResidualNotch（重点看 6 阶 s 域陷波传递函数与边界取整规则）。
// ============================================================================
using System;
using System.Numerics;

internal static class SequenceFrameworkToneMath
{
    // Keep the complete phase expression in the same x86 floating-point context.
    // 功能：由单频复频格 (Im, Re) 与基频分数频格偏移计算帧起点 (n = 0) 的正弦初相（单位：rad）。
    // 数学公式：phase = atan2(Im, Re) + π/2 - π · fractionalBin
    //   - +π/2：将 DFT 的余弦基准转换为正弦基准 sin(θ) = cos(θ - π/2)；
    //   - -π·fractionalBin：扣除对称加窗下非整周期信号相对帧中心的线性相位偏移。
    internal static double BinPhase(double imaginary, double real, double fractionalBin)
    {
        double angle = Math.Atan2(imaginary, real);
        return angle + Math.PI / 2.0 - Math.PI * fractionalBin;
    }

    // 功能：就地从时域样本数组中扣除拟合的基波正弦，输出时域残差。
    // 参数与物理量：
    //   - samples：原始时域采样 x[0..N-1]（linear peak），就地覆写为残差；
    //   - rms：拟合基波的有效值（linear RMS），乘 √2 还原为峰值 amplitude；
    //   - phase：起点正弦初相（rad），逐点累加步长 step = 2π · cycles / N（rad/sample）；
    //   - cycles：帧内基波总周期数（cycles = f0 · N / Fs）。
    internal static void SubtractSine(double[] samples, double rms, double phase, double cycles)
    {
        double amplitude = rms * Math.Sqrt(2.0);
        double step = cycles * 2.0 * Math.PI / samples.Length;
        for (int i = 0; i < samples.Length; i++, phase += step) samples[i] -= Math.Sin(phase) * amplitude;
    }

    // 功能：对单边残差功率谱 power（linear power）就地施加中心在基波处的 6 阶模拟原型陷波器。
    // 参数与物理量：
    //   - power：单边功率谱数组 P[0..M-1]（linear power），就地缩放；
    //   - fundamentalBin：基波分数频格位置（单位：bin，即 f0 / Δf）；≤ 0 时无法定频，直接返回。
    // 滤波边界与传递函数模型：
    //   1. 作用频带：仅覆盖基频的一半至两倍 [ceil(0.5·f0_bin), floor(2·f0_bin)]，
    //      确保不衰减 2 次及以上谐波（k ≥ 2·f0_bin 处于通带边缘或之外）；
    //   2. 中心硬清零区：中心取最近整数格 center = Round(fundamentalBin)（默认银行家舍入 ToEven），
    //      [center - 3, center + 3] 共 7 格直接置零（gain = 0），消除基波主瓣残余；
    //   3. 过渡带 s 域 6 阶模拟陷波响应（以无量纲频率比 r = k / fundamentalBin 归一化，基频处 r = 1）：
    //      令 s = j·2πr，则 s² = -(2πr)²，陷波传递函数为：
    //        |H(s)| = |s² + 39.47860224|³ / (|s² - 1.4414s + 19.5226| · |s² - 2.9152s + 79.8613| · |s² - 5.65s + 39.4855|)
    //      其中 39.47860224 ≈ (2π)²，在 r = 1 处分子产生三重陷波零点；3 个二阶分母为模拟带阻极点对，
    //      使通带平坦、过渡带陡峭；
    //   4. 因输入是功率谱（幅值的平方），最终对 power[k] 乘以 gain * gain。
    internal static void ApplyResidualNotch(double[] power, double fundamentalBin)
    {
        if (fundamentalBin <= 0) return;
        // 陷波只作用在 [0.5·f0, 2·f0] 闭区间内；中心取最近整数格，中心及左右各 3 格强制零增益。
        int first = Math.Max(0, (int)Math.Ceiling(fundamentalBin * 0.5));
        int last = Math.Min(power.Length - 1, (int)Math.Floor(fundamentalBin * 2));
        int center = (int)Math.Round(fundamentalBin);
        const int halfWidth = 3;
        for (int k = first; k <= last; k++)
        {
            double gain = 0;
            if (k < center - halfWidth || k > center + halfWidth)
            {
                // 过渡带格用 r = k / fundamentalBin 作归一化频率，计算 6 阶 s 域陷波幅频响应 |H(j·2πr)|。
                double ratio = k / fundamentalBin;
                var s = new Complex(0, ratio * (Math.PI * 2));
                double s2 = -ratio * ratio * (Math.PI * 2) * (Math.PI * 2);
                gain = Math.Pow(Math.Abs(s2 + 39.47860224), 3);
                gain /= (s2 + s * -1.4414 + 19.5226).Magnitude;
                gain /= (s2 + s * -2.9152 + 79.8613).Magnitude;
                gain /= (s2 + s * -5.65 + 39.4855).Magnitude;
            }
            // 从幅值增益转为功率增益需平方；[first, last] 区间之外的频格不进入循环，原样保留功率。
            power[k] *= gain * gain;
        }
    }
}

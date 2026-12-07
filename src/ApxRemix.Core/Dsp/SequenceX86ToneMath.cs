// ============================================================================
// 《模块导读》SequenceX86ToneMath.cs — 纯托管 x87 浮点行为模拟（相位与正弦扣除）
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本类是 SequenceBinEstimator.ToneMath.cs 在“非桌面（x86 工作表）模式且既无 MKL 子进程、
//      又无 SequenceX87Worker.exe（例如跨平台/Linux/精简部署）”时的纯托管兜底实现。
//    - 上游：SequenceBinEstimator.BinPhase / TrySubtractSine。
//    - 下游：SequenceX87FixedPoint（160 位小数定点大整数算术内核）。
//
// 2. 直观类比与核心原理（为什么要用 160 位大整数算 atan2 和 sin？）：
//    - 传统 32 位 x86 处理器上的 x87 协处理器内部寄存器有 64 位有效数字（比 IEEE 754 double 的
//      53 位多出 11 位“隐藏保护位”）。在 32 位 .NET Framework JIT 下：
//      * Math.Atan2(y, x) + Math.PI / 2：FPATAN 指令先产出 64 位有效精度结果，与 π/2 在 x87
//        栈上相加后再按 53 位舍入为 double，最后减去 Math.PI * fractionalBin；
//      * Math.Sin(phase) * amplitude：FSIN 指令产出 64 位有效精度正弦值，直接留在寄存器里
//        与 amplitude 相乘后才舍入为 53 位 double，再从 samples[i] 中扣除。
//    - 在 64 位 .NET 8（SSE2）里，Math.Atan2 和 Math.Sin 返回时就已经提前砍成 53 位了，丢失了那
//      11 位中间精度！本类借助 BigInteger 160 位定点运算精确重现“先保留 64 位有效数字、经下一步
//      运算后再舍入到 53 位 binary64”的精确硬件舍入路径，无需任何外部 32 位进程即可在任意平台复现结果。
//
// 3. 推荐阅读顺序：
//    BinPhase（模拟 FPATAN + π/2 的 64->53 位舍入链）
//    -> SubtractSine（模拟 FSIN × amplitude 的 64->53 位舍入链）
//    -> Atan2 & Ratio（160 位定点反正切：π/4 区间缩减 + 80 项泰勒级数）。
// ============================================================================
using System.Globalization;
using System.Numerics;
using static ApxRemix.Core.Dsp.SequenceX87FixedPoint;

namespace ApxRemix.Core.Dsp;

internal static class SequenceX86ToneMath
{
    // 数学常量 π 的 160 位二进制小数定点表示（即 floor(π · 2^160) 的十六进制值，约 48 位十进制精度）。
    // Binary64HalfPi 则是标准 double 常量 Math.PI / 2 精确转换到 2^-160 刻度后的值，
    // 之所以不用 Pi >> 1，是因为 x87 代码中相加的常数正是双精度字面量 Math.PI / 2！
    private static readonly BigInteger Pi = BigInteger.Parse("3243F6A8885A308D313198A2E03707344A4093822", NumberStyles.HexNumber, CultureInfo.InvariantCulture);
    private static readonly BigInteger Binary64HalfPi = FromDouble(Math.PI / 2);

    // 功能：模拟 x86 .NET Framework 在 x87 栈上计算单音起始正弦相位 phase = atan2(Im, Re) + π/2 - π·δ（rad）。
    // 参数与物理量：
    //   - imaginary / real：复频格虚部与实部（线性复幅值）；
    //   - fractionalBin：相对整数频格的分数偏移 δ（单位：bin）；
    //   - 返回值：记录起点正弦相位（单位：rad）。
    internal static double BinPhase(double imaginary, double real, double fractionalBin)
    {
        // 非有限输入（±∞ 或 NaN）直接回退标准 Math.Atan2，保持 IEEE 754 特殊值语义。
        if (!double.IsFinite(imaginary) || !double.IsFinite(real))
            return Math.Atan2(imaginary, real) + Math.PI / 2 - Math.PI * fractionalBin;

        // The x86 worksheet adds the constant to the 64-significand-bit FPATAN
        // result. The x87 then rounds the addition and subtraction to 53 bits.
        // 关键舍入链：
        //   1. Atan2 输出舍入到 64 位有效数字（模拟 x87 FPATAN）；
        //   2. 在扩展精度下加上 Binary64HalfPi，再统一舍入到 53 位有效数字（模拟 x87 FADD 后按 53-bit PC 舍入）；
        //   3. 最后在标准 binary64 中减去 Math.PI * fractionalBin。
        var angle = Atan2(imaginary, real);
        double position = Math.ScaleB((double)RoundToSignificand(angle + Binary64HalfPi, 53), -FractionBits);
        return position - Math.PI * fractionalBin;
    }

    // 功能：模拟 x86 x87 浮点栈就地扣除基波正弦：samples[i] -= sin(phase + i·Δφ) * (rms · √2)。
    // 参数与物理量：
    //   - samples：时域采样序列（linear peak），就地更新为残差；
    //   - rms：基波有效值（linear RMS），乘 √2 换算为正弦峰值 amplitude；
    //   - phase：初相（rad）；
    //   - cycles：帧内基波周期总数（cycles = f0 · N / Fs），单步相位增量 step = 2π·cycles / N（rad/sample）。
    internal static void SubtractSine(Span<double> samples, double rms, double phase, double cycles)
    {
        double amplitude = rms * Math.Sqrt(2);
        double step = cycles * 2 * Math.PI / samples.Length;
        for (int i = 0; i < samples.Length; i++, phase += step)
        {
            // 当 |phase| < 2^-53（≈ 1.11e-16）时 sin(phase) == phase 到 64 位精度以上，或遇到非有限数时直接用 Math.Sin。
            if (!double.IsFinite(amplitude) || !double.IsFinite(phase) || Math.Abs(phase) < 1.1102230246251565e-16)
            {
                samples[i] -= Math.Sin(phase) * amplitude;
                continue;
            }

            // Keep the estimated 64-bit FSIN significand through the multiply.
            // The rounded binary64 product feeds the separate subtraction.
            // 保留 64 位有效精度的 Sine(phase) 直接进入宽整数乘法，再把乘积舍入成 53 位 double 供减法使用。
            samples[i] -= Multiply(Sine(phase), amplitude);
        }
    }

    // 功能：以 160 位小数定点精度计算 atan2(imaginary, real)，最后按 64 位有效数字舍入（模拟 x87 FPATAN）。
    // 数学加速技巧（二次区间缩减）：
    //   1. 先取 r = min(|x|, |y|) / max(|x|, |y|) ∈ [0, 1]，确保只算第一八分圆；
    //   2. 若 r > 0.5，利用恒等式 atan(r) = π/4 + atan((r - 1)/(r + 1)) 换元，
    //      把自变量绝对值进一步压缩到 |r'| ≤ 1/3（严格小于 1/2），令泰勒级数指数级快速收敛；
    //   3. 展开 Gregory-Leibniz 级数：atan(r) = r - r³/3 + r⁵/5 - r⁷/7 + ...，
    //      因 |r'| ≤ 1/2，第 80 项的余项小于 (1/2)^161 < 2^-160，完全低于定点分辨率；
    //   4. 逐层撤销 π/4 换元、|y|>|x| 的 π/2 互补以及实虚符号，恢复完整四象限角 (-π, π]。
    private static BigInteger Atan2(double imaginary, double real)
    {
        double y = Math.Abs(imaginary), x = Math.Abs(real);
        var ratio = Ratio(Math.Min(x, y), Math.Max(x, y));
        // 比值超过 0.5 时平移到 π/4 附近求余角，大幅缩小级数自变量。
        bool aroundQuarterPi = ratio > (One >> 1);
        if (aroundQuarterPi) ratio = ((ratio - One) << FractionBits) / (ratio + One);

        // |ratio| <= 1/2, so the remaining series after term 80 is below 2^-160.
        // 递推 r − r³/3 + r⁵/5 − …；最多 80 轮，若当前项已截断为 0 则提前终止。
        var square = (ratio * ratio) >> FractionBits;
        var term = ratio;
        var radians = term;
        for (int i = 1; i <= 80 && !term.IsZero; i++)
        {
            term = -((term * square) / One);
            radians += term / (2 * i + 1);
        }

        // 先撤销 π/4 换元，再依 |y| 与 |x| 大小及原始符号还原所在象限，最后舍入至 64 位有效数（FPATAN 精度）。
        if (aroundQuarterPi) radians += Pi >> 2;
        if (y > x) radians = (Pi >> 1) - radians;
        if (double.IsNegative(real)) radians = Pi - radians;
        if (double.IsNegative(imaginary)) radians = -radians;
        return RoundToSignificand(radians, 64);
    }

    // 功能：精确计算两个正 double 的商 (numerator / denominator) 在 2^-160 定点刻度下的整数值。
    // 原理：先将分子分母各自无损拆解为 (53-bit 整数尾数 × 2^指数)，通过移位对齐到 2^160 后做整数除法，
    //       避免先做 binary64 除法引入提前舍入误差。
    private static BigInteger Ratio(double numerator, double denominator)
    {
        if (numerator == 0) return BigInteger.Zero;
        var (n, numeratorExponent) = Decompose(numerator);
        var (d, denominatorExponent) = Decompose(denominator);
        int shift = FractionBits + numeratorExponent - denominatorExponent;
        return shift < 0 ? BigInteger.Zero : ((BigInteger)n << shift) / d;
    }

}

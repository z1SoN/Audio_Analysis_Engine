// ============================================================================
// 《模块导读》SequenceX87FixedPoint.cs — 160 位定点算术实现的 Intel x87 浮点模拟器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本类为纯托管环境（无外部 32 位 x87 进程时）提供软件级 Intel x87 80 位扩展精度
//      （64 位有效数字）三角函数（FCOS / FSIN）及 IEEE 754 binary64（53 位）舍入算子。
//    - 上游：SequenceX86ToneMath（相位与正弦扣除）及纯托管 x86 余弦和窗生成路径。
//    - 下游：.NET 内置大整数类型 System.Numerics.BigInteger。
//
// 2. 直观类比与核心原理（具象消退）：
//    - 把普通 double（53 位有效数字）想象成最小刻度 1 毫米的尺子，而 x87 内部寄存器是最小刻度
//      1/2048 毫米（64 位有效数字）的游标卡尺。为了在没有 x87 硬件指令的 64 位环境里复现这把
//      游标卡尺的每一次进位和舍入，本类干脆造了一把拥有 160 位二进制小数的“超级显微尺”
//      （每个 BigInteger 值 V 实际代表实数 V · 2^-160），算出远超 64 位精度的真值后，再严格按
//      IEEE 754“最近偶数舍入（Round-to-Nearest-Even）”依次截断到 64 位（x87 指令输出）
//      与 53 位（写回 binary64 内存）。
//    - 细节考古（Intel SDM Vol. 1 §8.3.8）：
//      真实 Intel x87 硬件执行 FSIN/FCOS 象限规约时，使用的并非无限精度的 π/2，而是固化在芯片
//      微码里的 66 位有效数字常数！大角度（例如几百上千个周期的 phase）规约时，必须使用完全相同
//      的 66 位 HalfPi 常数，才能让相位漂移与真实 x87 硬件丝毫不差。
//
// 3. 推荐阅读顺序：
//    先看定点数约定（FractionBits / One / HalfPi）
//    -> Trig（66 位 π/2 象限规约 + 21 项 Horner 泰勒展开 + 64 位舍入）
//    -> Multiply / Decompose（64 位定点 × 53 位 double -> 53 位最近偶数舍入）
//    -> RoundToSignificand / RoundRight / TaylorTerms（基础舍入与级数初始化）。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

internal static class SequenceX87FixedPoint
{
    // 定点标度约定：所有 BigInteger 定点数隐含缩放因子 2^-160（即 Q?.160 格式）。
    // 例如 One = 1 << 160 精确代表实数 1.0。160 位小数足以让 21 项泰勒级数与多步乘加的截断误差
    // 远低于最终要保留的 64 位 / 53 位有效精度（彻底消除双重舍入风险）。
    internal const int FractionBits = 160;
    internal static readonly BigInteger One = BigInteger.One << FractionBits;
    // Intel SDM Vol. 1 §8.3.8. The x87 reduction constant has 66 significant bits.
    // 精确复现 Intel x87 微码内置的 66 位 π/2 常量（高位 64 位 0xc90fdaa22168c234 拼上低位比特），
    // 再左移对齐到 2^-160 定点刻度；正弦与余弦 21 项泰勒系数表在类加载时一次性预计算并永久复用。
    private static readonly BigInteger HalfPi = (((BigInteger)0xc90fdaa22168c234UL << 4) + 12) << (FractionBits - 67);
    private static readonly BigInteger[] CosineTerms = TaylorTerms(sine: false), SineTerms = TaylorTerms(sine: true);

    // 功能：模拟 x87 FCOS 指令。输入角度 angle（rad），返回舍入至 64 位有效数字的 2^-160 定点余弦值。
    internal static BigInteger Cosine(double angle) => Trig(angle, sine: false);
    // 功能：模拟 x87 FSIN 指令。输入角度 angle（rad），返回舍入至 64 位有效数字的 2^-160 定点正弦值。
    internal static BigInteger Sine(double angle) => Trig(angle, sine: true);

    // 功能：统一实现 x87 64 位有效精度的 sin/cos 计算。
    // 计算步骤：
    //   1. 象限规约：求最接近 |angle| 的 π/2 整数倍 quadrant，使余角 reduced ∈ [-π/4, π/4]；
    //   2. 确定分支：sector = quadrant mod 4。偶数象限保持原函数，奇数象限 sin/cos 互换；
    //   3. 泰勒求值：以 reduced² 为自变量做 Horner 嵌套乘加（余弦用偶次项，正弦用奇次项并最后乘 reduced）；
    //   4. 符号与舍入：按原角度符号与所在象限恢复正负号，并舍入到 64 位有效数字（模拟 x87 寄存器精度）。
    private static BigInteger Trig(double angle, bool sine)
    {
        var argument = FromDouble(Math.Abs(angle));
        var quadrant = (argument + (HalfPi >> 1)) / HalfPi;
        var reduced = argument - quadrant * HalfPi;
        int sector = (int)(quadrant & 3);
        // 象限奇偶决定在 [-π/4, π/4] 内展开 sin 还是 cos；两者均以 reduced² 为核心自变量。
        bool sinePolynomial = (sector & 1) == (sine ? 0 : 1);
        var terms = sinePolynomial ? SineTerms : CosineTerms;
        var square = (reduced * reduced) >> FractionBits;
        var value = terms[^1];
        // Horner 法逐级乘加，每次乘法后右移 FractionBits 回到 2^-160 刻度；正弦为奇函数，末了多乘一次 reduced。
        for (int i = terms.Length - 2; i >= 0; i--)
            value = terms[i] + ((square * value) >> FractionBits);
        if (sinePolynomial) value = (value * reduced) >> FractionBits;
        // 结合原角度正负及象限还原最终符号（sin 为奇函数、cos 为偶函数），舍入至 64 位有效精度。
        bool negate = sine ? ((sector & 2) != 0) != (angle < 0) : sector is 1 or 2;
        return RoundToSignificand(negate ? -value : value, 64);
    }

    // 功能：计算“64 位有效精度定点数 value × 53 位 binary64 浮点数 factor”，并将乘积一次性舍入为 binary64。
    // 为什么要这样算？
    //   若先把 value 转成 double 再乘 factor，会经历“64->53->乘法->53”两次舍入；
    //   而真实 x87 是在 64 位寄存器中直接与 factor 相乘，再统一做一次 53 位舍入。
    //   这里先做无损宽整数乘法 product = value * significand，再一次性按 53 位做最近偶数舍入并还原 2 的幂次。
    internal static double Multiply(BigInteger value, double factor)
    {
        var (significand, exponent) = Decompose(Math.Abs(factor));
        var product = value * significand;
        int shift = Math.Max(0, (int)BigInteger.Abs(product).GetBitLength() - 53);
        double rounded = Math.ScaleB((double)RoundRight(product, shift), exponent - FractionBits + shift);
        return double.IsNegative(factor) ? -rounded : rounded;
    }

    // 功能：将 IEEE 754 binary64 浮点数无损转换到 2^-160 刻度定点整数（绝对值 < 2^-160 的极小位会被移出归零）。
    internal static BigInteger FromDouble(double value)
    {
        var (significand, exponent) = Decompose(Math.Abs(value));
        BigInteger fixedPoint = (BigInteger)significand << (FractionBits + exponent);
        return value < 0 ? -fixedPoint : fixedPoint;
    }

    // 功能：将非负有限 double 按 IEEE 754 位格式精确拆解为“无符号整数尾数 Significand × 2^Exponent”。
    // 位布局规则：
    //   - 正规数（exponent != 0）：带隐含最高位 1（53 位有效数），指数偏置 1023 + 52 = 1075；
    //   - 次正规数（exponent == 0）：无隐含位，固定指数为 1 - 1023 - 52 = -1074。
    internal static (ulong Significand, int Exponent) Decompose(double value)
    {
        ulong bits = BitConverter.DoubleToUInt64Bits(value);
        int exponent = (int)(bits >> 52);
        ulong fraction = bits & 0x000f_ffff_ffff_ffffUL;
        return exponent == 0 ? (fraction, -1074) : ((1UL << 52) | fraction, exponent - 1075);
    }

    // 功能：把定点整数 value 的有效二进制位宽裁剪并最近偶数舍入到 bits 位（如 64 位或 53 位），
    //       舍入后再左移回原来的 2^-160 定点刻度（低位补零）。
    internal static BigInteger RoundToSignificand(BigInteger value, int bits)
    {
        int shift = Math.Max(0, (int)BigInteger.Abs(value).GetBitLength() - bits);
        return RoundRight(value, shift) << shift;
    }

    // 功能：带符号大整数右移 shift 位，严格遵循 IEEE 754 默认舍入模式“最近偶数舍入（Round-to-Nearest-Even）”。
    // 判定规则：比较被截断的低位余数 lower 与半格 half = 2^(shift-1)：
    //   - lower > half：向上进 1；
    //   - lower == half（正好卡在中点）：仅当保留部分 upper 为奇数时进 1，使其变为偶数；
    //   - lower < half：直接舍去。
    private static BigInteger RoundRight(BigInteger value, int shift)
    {
        if (shift == 0) return value;
        BigInteger absolute = BigInteger.Abs(value);
        BigInteger upper = absolute >> shift;
        BigInteger lower = absolute - (upper << shift);
        BigInteger half = BigInteger.One << (shift - 1);
        if (lower > half || lower == half && !upper.IsEven) upper++;
        return value.Sign < 0 ? -upper : upper;
    }

    // 功能：预生成 21 项泰勒级数定点系数（sin 对应 (-1)^i / (2i+1)!，cos 对应 (-1)^i / (2i)!）。
    // 精度保证：当 |reduced| ≤ π/4 时，第 21 项之后的首个被省略项小于 (π/4)^42 / 42! < 2^-170，
    //           远小于 2^-160 的定点分辨率，确保级数截断误差为零。
    private static BigInteger[] TaylorTerms(bool sine)
    {
        // |reduced| <= pi/4. The first omitted term is below 2^-170.
        var terms = new BigInteger[21];
        BigInteger factorial = 1;
        for (int i = 0; i < terms.Length; i++)
        {
            int degree = 2 * i + (sine ? 1 : 0);
            if (i > 0) factorial *= (degree - 1) * degree;
            terms[i] = ((i & 1) == 0 ? One : -One) / factorial;
        }
        return terms;
    }
}

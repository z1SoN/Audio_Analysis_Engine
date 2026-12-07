// ============================================================================
// 《模块导读：SequenceCosineWindow —— 对齐 x87 与 x64 舍入时机的余弦和窗生成器》
// ============================================================================
// 1. 模块定位：
//    本文件专门负责生成 Hann、3 项 Blackman-Harris 和 4 项 Blackman-Harris 三种经典余弦和窗
//    的原始未归一化系数。
//    - 上游调用方：FftEngine.CreateWindow（在没有直接通过原生工作端取得原始窗时调用）。
//    - 下游依赖：SequenceX87FixedPoint（高精度定点余弦与乘法）、SequenceX87Client（x87 子进程）、
//      SequenceBinEstimator.DesktopWorksheet（当前线程的工作表架构路由标志）。
//
// 2. 为什么这短短三行余弦公式值得独立成一个文件？
//    对初学者而言，0.5 + 0.5·cos(x) 看起来在任何电脑上都一样。但在高精度音频测量（动辄
//    -140 dBFS 以下的深陷波残差与分数频格取整边界）里，CPU 架构的舍入时机差异会暴露出来：
//    - 传统 32 位 x86 路径：硬件 x87 FPU 的 FCOS 指令先产出 80 位扩展精度余弦，紧接着在 80 位
//      寄存器里乘以权重（如 0.48829）后，才第一次舍入存回 64 位 double；
//    - 现代 64 位 x64 桌面路径：SSE/标量余弦先舍入为 64 位 double，再与 double 权重相乘。
//    本文件通过 Term(cosine, weight) 一行代码精准复现这两种不同的舍入时机，使纯托管路径
//    在没有原生 MKL 运行库时，也能和对应位数的原版工作表逐比特贴合。
//
// 3. 数学模型（周期余弦和窗）：
//    相位 x_i = i · (2π / N) - π ∈ [-π, π)，将窗口中心对准 x = 0（cos(0) = 1，窗顶在中间）：
//    - Hann：            0.5     + 0.5     cos(x)
//    - BlackmanHarris：  0.42    + 0.5     cos(x) + 0.08    cos(2x)
//    - BlackmanHarris4： 0.35875 + 0.48829 cos(x) + 0.14128 cos(2x) + 0.01168 cos(3x)
//
// 4. 初学者推荐阅读顺序：
//    直接通读 Generate 方法，重点对照第 20–21 行 Term 局部函数在 desktop 为 true/false 时的区别。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;
using static ApxRemix.Core.Dsp.SequenceX87FixedPoint;

namespace ApxRemix.Core.Dsp;

// The x86 window expression consumes the extended FCOS result before storing
// a binary64 weighted term. Rounding cos(x) to double first changes the taper.
internal static class SequenceCosineWindow
{
    // 按点生成余弦和窗。长度决定整圈的角步长，窗类型决定每个角频率分量的权重。
    internal static double[] Generate(int length, FftWindowType type)
    {
        bool desktop = SequenceBinEstimator.DesktopWorksheet;
        // 非桌面配置可直接取 x87 子进程的窗口；下面的定点余弦用于进程内生成。
        if (!desktop && SequenceX87Client.TryWindow(length, type, out double[] x87))
            return x87;
        // On x64 the scalar cosine is stored at binary64 before multiplication.
        // 桌面先把余弦变为 double 再乘权重，另一配置让权重先参与定点乘积，取舍低位的时机会不同。
        double Term(BigInteger cosine, double weight) =>
            desktop ? Multiply(cosine, 1) * weight : Multiply(cosine, weight);
        var values = new double[length];
        double step = 2 * Math.PI / length;
        for (int i = 0; i < length; i++)
        {
            // 令记录中点对应零弧度，项的相位为 x、2x、3x；Hann、三项窗和四项窗分别选取相应项。
            double x = i * step - Math.PI;
            var c = Cosine(x);
            values[i] = type switch {
                FftWindowType.Hann => 0.5 + Term(c, 0.5),
                FftWindowType.BlackmanHarris => 0.42 + Term(c, 0.5) + Term(Cosine(2*x), 0.08),
                FftWindowType.BlackmanHarris4 => 0.35875 + Term(c, 0.48829)
                    + Term(Cosine(2*x), 0.14128) + Term(Cosine(3*x), 0.01168),
                _ => throw new ArgumentOutOfRangeException(nameof(type))
            };
        }
        return values;
    }

}

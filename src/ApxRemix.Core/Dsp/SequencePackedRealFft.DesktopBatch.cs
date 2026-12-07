// ============================================================================
// 《模块导读》SequencePackedRealFft.DesktopBatch.cs — 桌面版大长度混合基打包实数 FFT
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是 SequencePackedRealFft 的分部类，专门在纯托管 C# 环境下为 64 位桌面工作表
//      常用的 7 种大采集长度（8064、11200、12000、12288、24000、32768、65536）提供
//      与原版 x64 数值库逐层分解计划一致的打包实数 FFT。
//    - 上游：Sequence 频谱分析/扫频采集模块在桌面模式且未挂接外部 MKL 时调用。
//    - 下游：输出长度为 N/2 + 1 的单边复频谱 X[0..N/2]（Δf = Fs / N）。
//
// 2. 直观类比与核心原理（具象消退）：
//    - 同样长度的积木可以按不同顺序拆装：例如 24000 点实序列打包成 12000 个复数，
//      可分解为 5 × 4 × 3 × 5 × 5 × 8（叶节点为 8 点）；11200 打包成 5600 = 7 × 4 × 5 × 5 × 8。
//      这些包含质因子 3、5、7 的长度在 44.1 kHz / 48 kHz / 96 kHz 采样体系下对应整毫秒采集窗口
//      （例如 24000 点 @ 48 kHz = 0.5 s，Δf = 2 Hz；12000 点 = 0.25 s，Δf = 4 Hz）。
//    - 与 .Twiddles.cs 把小长度旋转因子硬编码成几百行数组不同，这里长度动辄数万点，
//      因此内置了 DesktopBatchPhaseGrids：用 FMA（融合乘加）多阶多项式实时生成
//      [0, π/4] 第一八分圆相位网格并静态缓存（部分大表使用 Lazy 延迟初始化），
//      运行时通过 BatchRoot 的 8 重对称折叠还原整圆旋转因子 W_N^k = e^{-j2πk/N}。
//
// 3. 推荐阅读顺序：
//    ForwardDesktopBatch（7 种长度的因子分解表 + 解包）
//    -> ForwardDesktopBatchStages（按 radices 列表逐层递归 + 3/4/5/7/8 基蝶形）
//    -> BatchRoot（八分圆折叠）
//    -> BatchRadixThree / Five / Seven（质数基蝶形的对称配对优化）
//    -> DesktopBatchPhaseGrids（FMA 多项式相位表生成与 π/4 边界余角规约）。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

internal static partial class SequencePackedRealFft
{
    // 功能：检查采集长度 N 是否拥有专门对齐桌面版 x64 分解次序的大批量打包 FFT 计划。
    internal static bool SupportsDesktopBatch(int length) =>
        length is 8064 or 11200 or 12000 or 12288 or 24000 or 32768 or 65536;

    // 功能：对支持的 7 种大长度实样本执行桌面版打包实数 FFT，输出 N/2 + 1 个单边复频格 X[0..N/2]。
    // 各长度的“打包复点数 N/2 = 外层基数乘积 × 叶节点点数”分解一览：
    //   -  8064 -> N/2 =  4032 = 7 × 4 × 3 × 3 × 16（16 点双路实数叶）
    //   - 11200 -> N/2 =  5600 = 7 × 4 × 5 × 5 ×  8（8 点混合叶）
    //   - 12000 -> N/2 =  6000 = 5 × 3 × 5 × 5 × 16（16 点双路实数叶）
    //   - 12288 -> N/2 =  6144 = 3 × 4 × 4 × 4 × 4 × 8（8 点混合叶）
    //   - 24000 -> N/2 = 12000 = 5 × 4 × 3 × 5 × 5 × 8（8 点混合叶）
    //   - 32768 -> N/2 = 16384 = 8 × 4 × 8 × 8 ×  8（8 点纯 2 幂叶）
    //   - 65536 -> N/2 = 32768 = 8 × 8 × 8 × 8 ×  8（8 点纯 2 幂叶）
    internal static Complex[] ForwardDesktopBatch(ReadOnlySpan<double> input)
    {
        int length = input.Length;
        // 列出从最外层到最内层的合并基数序列，拆完后剩下的最小块交由 8 点或 16 点叶节点收尾。
        ReadOnlySpan<int> radices = length switch
        {
            8064 => [7, 4, 3, 3],
            11200 => [7, 4, 5, 5],
            12000 => [5, 3, 5, 5],
            12288 => [3, 4, 4, 4, 4],
            24000 => [5, 4, 3, 5, 5],
            32768 => [8, 4, 8, 8],
            65536 => [8, 8, 8, 8],
            _ => throw new ArgumentOutOfRangeException(nameof(input))
        };
        // 第一阶段：获取第一八分圆相位表，将相邻两实点打包成复样本 z[m] = x[2m] + j·x[2m+1]，
        // 按 radices 顺序执行 N/2 点复数 FFT。
        var phaseGrid = DesktopBatchPhaseGrids.Get(length);
        var packed = new Complex[length / 2];
        ForwardDesktopBatchStages(input, 0, 2, packed, radices, phaseGrid, length);

        // 第二阶段：实数谱解包（推导同 SequencePackedRealFft.Forward）。
        // 直流 X[0] 与奈奎斯特 X[N/2] 由 packed[0] 的实虚和/差直接得到；
        // N/4 格直接共轭（对 2 的幂显式用 0.0 - Im 保持与桌面参考一致的 ±0.0 符号）；
        // 其余内部格 k 与 mirror = N/2 - k 成对解包。
        int half = length / 2, quarter = length / 4;
        var result = new Complex[half + 1];
        result[0] = new(packed[0].Real + packed[0].Imaginary, 0);
        result[half] = new(packed[0].Real - packed[0].Imaginary, 0);
        result[quarter] = BitOperations.IsPow2(length)
            ? new(packed[quarter].Real, 0.0 - packed[quarter].Imaginary)
            : Complex.Conjugate(packed[quarter]);
        for (int k = 1; k < quarter; k++)
        {
            // 将 k 与 N/2−k 的复数分量分离，乘 W_N^k 补足奇样本的 1 采样延时，同时求出这对正频格。
            int mirror = half - k;
            Complex left = packed[k], right = packed[mirror];
            double u = left.Real - right.Real, v = left.Imaginary + right.Imaginary;
            Complex root = BatchRoot(phaseGrid, length, k);
            double e = 0.5 * root.Real, f = 0.5 * (1 + root.Imaginary);
            double real = e * v + f * u, imaginary = f * v - e * u;
            result[k] = new(right.Real + real, imaginary - right.Imaginary);
            result[mirror] = new(left.Real - real, imaginary - left.Imaginary);
        }
        return result;
    }

    // 功能：递归执行桌面批处理计划的每一级混合基分解（时间抽取 DIT）。
    // 参数说明：
    //   - radices：剩余未展开的基数切片，每深入一层就消耗 radices[0]；
    //   - phaseGrid / length：原始实长度 N 对应的第一八分圆相位表及基准点数 N。
    private static void ForwardDesktopBatchStages(ReadOnlySpan<double> input, int offset, int stride,
        Span<Complex> output, ReadOnlySpan<int> radices, ReadOnlySpan<Complex> phaseGrid, int length)
    {
        // 叶节点分支：所有外层基数展开完毕，按剩余点数与是否 2 的幂选择对应底层叶内核。
        if (radices.IsEmpty)
        {
            if (output.Length == 16)
                ForwardMixedLeaf(input, offset, stride, output);
            else if (BitOperations.IsPow2(length))
                ForwardPacked(input, offset, stride, output, [], desktop: true);
            else
                ForwardBatchLeaf8(input, offset, stride, output);
            return;
        }

        // 将当前子序列按 radix 路时间抽取，子谱紧凑写入 output 的相邻切片，方便下一阶段按同一 k 合并。
        int radix = radices[0];
        int width = output.Length / radix;
        for (int part = 0; part < radix; part++)
            ForwardDesktopBatchStages(input, offset + part * stride, stride * radix,
                output.Slice(part * width, width), radices[1..], phaseGrid, length);

        // 合并阶段：当前复子变换长度为 M = output.Length，其单位根 W_M^m 对应整圆网格上的索引 m * (N / M)。
        // 给第 part 路乘上 W_M^{part · k} 补偿起始采样偏移，再调用对应质数/合数基蝶形写回。
        int phaseStep = length / output.Length;
        Span<Complex> values = stackalloc Complex[8];
        for (int k = 0; k < width; k++)
        {
            values[0] = output[k];
            for (int part = 1; part < radix; part++)
                values[part] = output[k + width * part] * BatchRoot(phaseGrid, length, part * phaseStep * k);

            // 每个蝶形输出按跨度 width 写入 output[k + m*width]，形成供上一层读取的标准频谱顺序。
            var destination = output[k..];
            switch (radix)
            {
                case 3: BatchRadixThree(values, destination, width); break;
                case 4:
                    (destination[0], destination[width], destination[2 * width], destination[3 * width])
                        = RadixFour(values[0], values[1], values[2], values[3]);
                    break;
                case 5: BatchRadixFive(values, destination, width); break;
                case 7: BatchRadixSeven(values, destination, width); break;
                case 8: RadixEight(values, destination, width, scaleFirst: true); break;
            }
        }
    }

    // 功能：利用圆周 8 重对称性，由 [0, π/4] 第一八分圆复数表还原任意索引 index ∈ [0, N) 的 W_N^index。
    // 折叠顺序：
    //   1. 半圆折叠 (index > N/2)：W_N^{N-i} = conj(W_N^i) -> 虚部取反（正弦变正）；
    //   2. 象限折叠 (index > N/4)：W_N^{N/2-i} = (-Re, Im) -> 实部取反（余弦变负）；
    //   3. 八分圆折叠 (index > N/8)：cos(π/2-θ) = sinθ, -sin(π/2-θ) = -cosθ -> (Re, Im) 变为 (-Im, -Re)。
    private static Complex BatchRoot(ReadOnlySpan<Complex> phaseGrid, int length, int index)
    {
        int half = length / 2, quarter = length / 4, octant = length / 8;
        // 依次按半圆、象限、八分圆折叠，记录每次镜像标志，查表后再按逆序恢复符号。
        bool positiveSine = index > half;
        if (positiveSine) index = length - index;
        bool negativeCosine = index > quarter;
        if (negativeCosine) index = half - index;
        bool reflect = index > octant;
        if (reflect) index = quarter - index;

        // The 12000-point plan reads every other point of the 24000-point grid.
        // 12000 与 24000 恰好 1:2 整除，共用 24000 的相位表且下标乘 2，省内存并保证完全一致的舍入。
        Complex root = phaseGrid[length == 12000 ? 2 * index : index];
        if (reflect) root = new(-root.Imaginary, -root.Real);
        return new(negativeCosine ? -root.Real : root.Real, positiveSine ? -root.Imaginary : root.Imaginary);
    }

    // 功能：非 2 的幂混合计划专用的 8 点打包复数叶节点。
    // 与主文件 RadixEight 的细微差别：
    //   此处将 1/√2 常量取标准最近舍入值 0.7071067811865476，并在最终重组前先对奇数路差值分别缩放，
    //   以严格对齐混合基计划底层叶内核的浮点运算顺序。
    private static void ForwardBatchLeaf8(ReadOnlySpan<double> input, int offset, int stride, Span<Complex> output)
    {
        Span<Complex> x = stackalloc Complex[8];
        for (int i = 0; i < x.Length; i++)
        {
            int index = offset + i * stride;
            x[i] = new(input[index], input[index + 1]);
        }

        // This mixed-plan leaf rounds rotated components before the final combinations.
        // 45° 旋转因子 1/√2；先将相隔 4 点的输入 (0,4)、(2,6)、(1,5)、(3,7) 配对求初阶和差。
        const double root = 0.7071067811865476;
        Complex evenAc = x[0] + x[4], evenBd = x[2] + x[6];
        Complex evenDifference = x[0] - x[4], evenOther = x[6] - x[2];
        Complex oddAc = x[1] + x[5], oddBd = x[3] + x[7];
        Complex p = Scale(x[1] - x[5], root), q = Scale(x[7] - x[3], root);
        Complex sum = p + q, difference = q - p;
        Complex first = evenDifference + sum, third = evenDifference - sum;
        Complex firstRotation = Rotate(evenOther + difference), thirdRotation = Rotate(difference - evenOther);
        // 偶、奇子序列最终组合，输出 8 个正向 DFT 频格。
        Complex even = evenAc + evenBd, odd = oddAc + oddBd;
        Complex second = evenAc - evenBd, secondRotation = Rotate(oddBd - oddAc);
        output[0] = even + odd;
        output[1] = first - firstRotation;
        output[2] = second - secondRotation;
        output[3] = third - thirdRotation;
        output[4] = even - odd;
        output[5] = thirdRotation + third;
        output[6] = secondRotation + second;
        output[7] = firstRotation + first;
    }

    // 功能：3 点复数 DFT 蝶形（质数基对称配对优化）。
    // 原理：因为 W_3^1 与 W_3^2 共轭，把 x[1], x[2] 合并为和 sum 与差 diff：
    //   cos(2π/3) = -0.5,  -sin(2π/3) = -√3/2 ≈ -0.8660254037844386
    //   Y[0] = x[0] + sum
    //   Y[1] = (x[0] - 0.5·sum) + j·(-√3/2)·(x[1] - x[2])
    //   Y[2] = (x[0] - 0.5·sum) - j·(-√3/2)·(x[1] - x[2])
    private static void BatchRadixThree(ReadOnlySpan<Complex> x, Span<Complex> output, int step)
    {
        Complex sum = x[1] + x[2], difference = Scale(x[1] - x[2], -0.8660254037844386);
        Complex center = x[0] + Scale(sum, -0.5);
        output[0] = sum + x[0];
        output[step] = new(center.Real - difference.Imaginary, center.Imaginary + difference.Real);
        output[2 * step] = new(center.Real + difference.Imaginary, center.Imaginary - difference.Real);
    }

    // 功能：5 点复数 DFT 蝶形（Winograd / Rader 对称配对形式）。
    // 原理：将共轭对称的输入对 (x[1], x[4]) 与 (x[2], x[3]) 分别求两对和 (a, b) 与差 (d, e)，
    //   仅需两组三角常量：
    //     c1 = cos(2π/5),  c2 = cos(4π/5)
    //     s1 = -sin(2π/5), s2 = -sin(4π/5)
    //   余弦投影 (p, q) 与正弦投影 (u, v) 经 ±j 组合，成对写出 (1,4) 与 (2,3) 频格。
    private static void BatchRadixFive(ReadOnlySpan<Complex> x, Span<Complex> output, int step)
    {
        const double c1 = 0.30901699437494745, c2 = -0.8090169943749473;
        const double s1 = -0.9510565162951535, s2 = -0.5877852522924732;
        Complex a = x[4] + x[1], b = x[3] + x[2];
        Complex d = x[1] - x[4], e = x[2] - x[3];
        // 两套余弦投影与两套正弦投影交叉组合，正反格的虚旋转符号相反；第 0 格为全体直流和。
        Complex p = new((a.Real * c1 + b.Real * c2) + x[0].Real,
            (b.Imaginary * c2 + a.Imaginary * c1) + x[0].Imaginary);
        Complex q = (Scale(a, c2) + Scale(b, c1)) + x[0];
        Complex u = Scale(d, s1) + Scale(e, s2), v = Scale(d, s2) - Scale(e, s1);
        output[0] = (a + b) + x[0];
        output[step] = new(p.Real - u.Imaginary, p.Imaginary + u.Real);
        output[2 * step] = new(q.Real - v.Imaginary, q.Imaginary + v.Real);
        output[3 * step] = new(q.Real + v.Imaginary, q.Imaginary - v.Real);
        output[4 * step] = new(p.Real + u.Imaginary, p.Imaginary - u.Real);
    }

    // 功能：7 点复数 DFT 蝶形（三对共轭对称输入配对优化）。
    // 常量含义：
    //   c1 = cos(2π/7),  c2 = cos(4π/7),  c3 = cos(6π/7)
    //   s1 = -sin(2π/7), s2 = -sin(4π/7), s3 = -sin(6π/7)
    // 通过将 (x[1],x[6])、(x[2],x[5])、(x[3],x[4]) 拆为和 (a,b,c) 与差 (d,e,f)，
    // 把原本 49 次复乘大幅缩减为 18 次实数标量乘加，成对输出 (1,6)、(2,5)、(3,4) 频格。
    private static void BatchRadixSeven(ReadOnlySpan<Complex> x, Span<Complex> output, int step)
    {
        const double c1 = 0.6234898018587336, c2 = -0.22252093395631434, c3 = -0.900968867902419;
        const double s1 = -0.7818314824680298, s2 = -0.9749279121818236, s3 = -0.43388373911755823;
        Complex a = x[1] + x[6], b = x[2] + x[5], c = x[3] + x[4];
        Complex d = x[1] - x[6], e = x[2] - x[5], f = x[3] - x[4];
        // 循环置换三个角度的余弦系数构建 p1,p2,p3；对差分量作有符号正弦投影 u1,u2,u3，成对写出结果。
        Complex p1 = ((Scale(a, c1) + Scale(b, c2)) + Scale(c, c3)) + x[0];
        Complex p2 = ((Scale(a, c2) + Scale(b, c3)) + Scale(c, c1)) + x[0];
        Complex p3 = x[0] + ((Scale(a, c3) + Scale(b, c1)) + Scale(c, c2));
        Complex u1 = (Scale(d, s1) + Scale(e, s2)) + Scale(f, s3);
        Complex u2 = (Scale(d, s2) - Scale(e, s3)) - Scale(f, s1);
        Complex u3 = (Scale(d, s3) - Scale(e, s1)) + Scale(f, s2);
        output[0] = ((a + b) + c) + x[0];
        output[step] = new(p1.Real - u1.Imaginary, u1.Real + p1.Imaginary);
        output[2 * step] = new(p2.Real - u2.Imaginary, u2.Real + p2.Imaginary);
        output[3 * step] = new(p3.Real - u3.Imaginary, u3.Real + p3.Imaginary);
        output[4 * step] = new(u3.Imaginary + p3.Real, p3.Imaginary - u3.Real);
        output[5 * step] = new(u2.Imaginary + p2.Real, p2.Imaginary - u2.Real);
        output[6 * step] = new(u1.Imaginary + p1.Real, p1.Imaginary - u1.Real);
    }

    // ------------------------------------------------------------------------
    // 内部静态缓存类：DesktopBatchPhaseGrids
    // 功能：为 7 种大批量桌面长度生成并缓存第一八分圆 [0, π/4] 的正向旋转因子表 W_N^k = cos(θ) - j·sin(θ)。
    // 状态与生命周期：
    //   - 静态只读表：8064、11200、24000（12000 与之共享）在类首次加载时即初始化；
    //   - 延迟加载表（Lazy）：12288、32768、65536 仅在真正用到对应长度时按需生成一次，
    //     整个进程生命周期内跨帧永久复用且线程安全。
    // 为什么不直接调用 Math.Cos / Math.Sin？
    //   因为不同 C 运行时（CRT）或 .NET 版本的三角函数库在末位（1 ULP）上可能与参考库存在细微差异。
    //   这里复刻了固定阶数的 Horner + FMA 多项式逼近及 π/4 边界余角规约，确保相位表按位一致。
    // ------------------------------------------------------------------------
    private static class DesktopBatchPhaseGrids
    {
        private static readonly Complex[] Grid8064 = GenerateFirstOctant(8064);
        private static readonly Complex[] Grid11200 = GenerateFirstOctant(11200);
        private static readonly Complex[] Grid24000 = GenerateFirstOctant(24000);
        private static readonly Lazy<Complex[]> Grid12288 = new(() => GenerateFirstOctant(12288));
        private static readonly Lazy<Complex[]> Grid32768 = new(() => GenerateFirstOctant(32768));
        private static readonly Lazy<Complex[]> Grid65536 = new(() => GenerateFirstOctant(65536));

        // 12000 与 24000 共用 Grid24000（步长取 2）；其他长度各自持有独立的第一八分圆网格。
        internal static ReadOnlySpan<Complex> Get(int length) => length switch
        {
            8064 => Grid8064,
            11200 => Grid11200,
            12288 => Grid12288.Value,
            32768 => Grid32768.Value,
            65536 => Grid65536.Value,
            _ => Grid24000
        };

        // 采样 θ_i = i · (2π / N)，i = 0 .. N/8（覆盖 [0, π/4] 含两端点），供整圆 8 重折叠复用。
        private static Complex[] GenerateFirstOctant(int length)
        {
            var result = new Complex[length / 8 + 1];
            double step = Math.Tau / length;
            for (int i = 0; i < result.Length; i++)
                result[i] = Phase(i * step);
            return result;
        }

        // Each polynomial is evaluated from highest degree to lowest, rounding once per FMA.
        // 余弦极小极大逼近多项式系数（偶函数：cos(x) ≈ 1 - x²/2 + x⁴·P_cos(x²)），按 x² 的降幂排列。
        private static ReadOnlySpan<double> CosineCoefficients =>
        [
            -1.1382639816236089e-11, 2.0876146382372144e-09, -2.7557317272344893e-07,
            2.4801587298767044e-05, -0.0013888888888887398, 0.041666666666666664
        ];

        // 正弦极小极大逼近多项式系数（奇函数：sin(x) ≈ x + x³·P_sin(x²)），按 x² 的降幂排列。
        private static ReadOnlySpan<double> SineCoefficients =>
        [
            1.5918144304485914e-10, -2.5051132068021698e-08, 2.7557316103728802e-06,
            -0.00019841269836761127, 0.0083333333333309497, -0.16666666666666666
        ];

        // 功能：计算角度 x ∈ [0, π/4]（rad）处的正向旋转因子 e^{-jx} = cos(x) - j·sin(x)。
        // 分段策略：
        //   - x < 2^-27：二阶项低于 binary64 精度，直接返回 (1, -x)；
        //   - x < 2^-13：仅保留二次/三次泰勒首项并用单次 FMA 舍入；
        //   - 一般区间：用 6 阶多项式 + FMA 求 cos(x) 与 sin(x)，在 π/4 端点改走象限规约路径。
        private static Complex Phase(double x)
        {
            if (x < 1.0 / (1 << 27)) return new(1, -x);
            if (x < 1.0 / (1 << 13))
                return new(Math.FusedMultiplyAdd(-x, x * 0.5, 1),
                    -Math.FusedMultiplyAdd(-(x * x * x), 1.0 / 6, x));

            double square = x * x;
            double cos = Math.FusedMultiplyAdd(
                Math.FusedMultiplyAdd(Polynomial(square, CosineCoefficients), square, -0.5), square, 1);
            // 接近或触及 π/4 边界时另行用余角规约求正弦；返回的虚部始终取负号（-sin(x)）以符合正向 FFT 约定。
            double sin = x < Math.PI / 4
                ? Math.FusedMultiplyAdd(x * square, Polynomial(square, SineCoefficients), x)
                : SineAtOctantBoundary(x);
            return new(cos, -sin);
        }

        // 功能：在 x ≈ π/4 边界处按参考库的象限规约方式计算 sin(x) = cos(x - π/2)。
        // 数值技巧（Cody-Waite 高低双字拆分）：
        //   直接算 x - Math.PI/2 会损失 π/2 的低位精度。这里把 π/2 拆成高位 Math.PI/2、
        //   中位 tail (6.1232e-17) 与更低尾项 (-8.478e-32)，先求主余角 reduced 与补偿残差 low，
        //   再把一阶微扰 (-reduced * low) 并入余弦多项式，确保端点 1/√2 的末位精确一致。
        private static double SineAtOctantBoundary(double x)
        {
            // In the reference the sine at the rounded pi/4 boundary uses quadrant reduction.
            const double halfPiTail = 6.1232339957367574e-17;
            double high = x - Math.PI / 2, reduced = high - halfPiTail;
            double low = ((high - reduced) - halfPiTail) - 8.4784276603688985e-32;
            double square = reduced * reduced, half = 0.5 * square, near = 1 - half;
            double error = Math.FusedMultiplyAdd(-reduced, low, (1 - near) - half);
            return Math.FusedMultiplyAdd(Polynomial(square, CosineCoefficients), square * square, error) + near;
        }

        // 按从高次到低次的 Horner 嵌套法求多项式值，每一步使用硬件 FMA 指令只做一次最终舍入。
        private static double Polynomial(double x, ReadOnlySpan<double> coefficients)
        {
            double value = coefficients[0];
            foreach (double coefficient in coefficients[1..])
                value = Math.FusedMultiplyAdd(value, x, coefficient);
            return value;
        }
    }
}

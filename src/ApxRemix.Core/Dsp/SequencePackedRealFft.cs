// ============================================================================
// 《模块导读》SequencePackedRealFft.cs — Sequence 专用“打包实数 FFT”核心内核
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本类（由 4 个 partial 文件组成：主干 .cs、混合基 .Mixed.cs、桌面大批量 .DesktopBatch.cs、
//      旋转因子表 .Twiddles.cs）在纯托管 C# 环境中精确复刻实数正向离散傅里叶变换（Real-to-Complex FFT）。
//    - 上游：无外部 MKL 运行库时，Sequence 频谱与基频估计管线对特定常用帧长 N 调用本内核。
//    - 下游：输出长度为 N/2 + 1 的单边复频谱 X[0..N/2]（频率分辨率 Δf = Fs / N，
//            第 k 格对应 f_k = k · Fs / N），供窗泄漏扣除、功率谱计算及残差陷波使用。
//
// 2. 直观类比与核心数学原理（为什么实数序列可以“打包”成一半长度来算？）：
//    - 想象两列完全对称的火车（实信号的正频率与负频率呈共轭对称：X[N-k] = X*[k]）。
//      如果把 N 个实数补零成 N 个复数直接做 N 点复数 FFT，几乎一半的算力和内存都在算冗余镜像。
//    - “实数打包（Packed Real FFT）”的巧思是把偶下标和奇下标拼成一个长度为 N/2 的复序列：
//        z[m] = x[2m] + j · x[2m + 1],   m = 0, 1, ..., N/2 - 1
//      先做一次 N/2 点复数 FFT 得到 Z[0..N/2 - 1]。由于偶部与奇部都是实序列，
//      利用复频谱的共轭对称性，仅凭 Z[k] 与其镜像 Z[N/2 - k] 就能瞬间拆分出偶、奇两路各自的频谱：
//        Z_even[k] = 1/2 · (Z[k] + Z*[N/2 - k])
//        Z_odd[k]  = -j/2 · (Z[k] - Z*[N/2 - k])
//      最后把奇序列相对偶序列晚 1 个采样点（Δt）的时延补上相位旋转因子 W_N^k = e^{-j2πk/N}：
//        X[k]       = Z_even[k] + W_N^k · Z_odd[k]
//        X[N/2 - k] = Z_even*[k] - W_N^{-k} · Z_odd*[k]
//      这样只需做一次 N/2 点复数 FFT 再加 O(N) 步解包，就能以近乎一半的开销得到完整单边谱！
//
// 3. 为什么还要区分 desktop (x64) 与非 desktop (x86) 的基数分解与舍入顺序？
//    - 数学上任意基数分解（Radix-4 vs Radix-8）得到的 DFT 理论值完全相同，但 IEEE 754 binary64
//      的加法与乘法不满足结合律。在 100+ dB 动态范围或残差陷波边界处，舍入顺序差 1 ULP 就可能
//      影响极端用例。本文件严格保留了原版参考计划的递归基数（如桌面版使用 8×8×8 / 8×8×4×8）
//      及 45° 旋转的先缩放/后缩放次序（scaleFirst）。
//
// 4. 推荐阅读顺序：
//    Forward（总控：打包 FFT -> 共轭解包）
//    -> ForwardPacked（递归 Cooley-Tukey 分解与合并）
//    -> RadixEight / RadixFour（基础蝶形单元）
//    -> Root / Sine（四分之一正弦表还原整圆旋转因子 W_N^k）。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

internal static partial class SequencePackedRealFft
{
    // 八点蝶形中的 45°（π/4）旋转只需交换分量、加减和乘 1/√2。
    // 注意末位数字为 ...46 而非标准最邻近双精度 ...57，保留该精确 binary64 位模式以匹配参考计划舍入。
    private const double InverseRootTwo = 0.70710678118654746;

    // 2048 点的 x86 与桌面计划连单位脉冲的复谱也有位差，不能混用。
    // @doc ../../../../tests/artifacts/dec05-tone/README.md
    // 其余更长的桌面批处理长度（8064~65536）见 DesktopBatch.cs，其他任意长度由上层转通用 FFT 内核。
    public static bool Supports(int length, bool desktop) =>
        length is 1024 or 1536 or 4096 || (!desktop && length == 2048);

    // W_2048^k = W_4096^(2k)。只在第一次使用时抽取偶数网格，保留原旋转角的舍入。
    private static readonly Lazy<double[]> X86Sine2048 = new(() =>
    {
        var grid = new double[513];
        for (int k = 0; k < grid.Length; k++) grid[k] = QuarterSine4096[2 * k];
        return grid;
    });

    // 功能：对长度为 N 的实数时域序列 input 执行正向打包实数 FFT，返回单边复频谱 X[0..N/2]。
    // 参数与物理量：
    //   - input：实数时域样本 x[0..N-1]（通常已加窗；单位与输入一致，FFT 本身不做 1/N 缩放）；
    //   - desktop：true 表示匹配 64 位桌面工作表计划（特定层改用 Radix-8 且用 DesktopSineGrid4096）；
    //              false 表示匹配 32 位工作表计划（4、8 或 16 点叶节点）。
    //   - 返回值：长度 N/2 + 1 的复数数组，X[k] = Σ_{n=0}^{N-1} x[n] · e^{-j2πkn/N}。
    //             注意：未乘单边谱 ×2 系数，直流 X[0] 与奈奎斯特 X[N/2] 均为纯实数（虚部 = 0）。
    public static Complex[] Forward(ReadOnlySpan<double> input, bool desktop)
    {
        int length = input.Length;
        // 根表以原始长度 N 为基准：
        //   - 1024：查第一象限正弦表 QuarterSine1024；
        //   - 1536：传空 Span 作为标记，转走 3×256 混合基路径及 MixedOctant 八分圆表；
        //   - 4096：按 desktop 选择 x64 或 x86 对应的四分之一正弦表。
        ReadOnlySpan<double> sine = length switch
        {
            1024 => QuarterSine1024,
            1536 => [],
            2048 when !desktop => X86Sine2048.Value,
            4096 => desktop ? DesktopSineGrid4096 : QuarterSine4096,
            _ => throw new ArgumentOutOfRangeException(nameof(input))
        };
        int half = length / 2;
        int quarter = length / 4;
        var packed = new Complex[half];
        bool mixed = length == 1536;
        // 第一阶段：计算 N/2 点打包复序列 z[m] = x[2m] + j·x[2m+1] 的复数 FFT，结果写入 packed[0..N/2-1]。
        // 1536 先做外层 3 路混合基拆解；二次幂长度直接从 offset=0、stride=2 开始递归抽取偶奇对。
        if (mixed)
            ForwardMixed(input, packed, desktop);
        else
            ForwardPacked(input, 0, 2, packed, sine, desktop);

        // 第二阶段：实数谱解包（Unpacking）——将偶/奇交错打包的复谱 Z[0..N/2-1] 还原为实信号单边谱 X[0..N/2]。
        // Convert the complex FFT of interleaved even/odd samples to the real spectrum.
        // The order of products, sums and differences is significant at notch boundaries.
        var spectrum = new Complex[half + 1];
        // 特殊频格 1：k = 0（直流 DC）与 k = N/2（奈奎斯特 Nyquist）。
        // Z[0] = Σ x[2m] + j·Σ x[2m+1]，故实虚相加得所有点之和（DC），实虚相减得偶减奇（Nyquist）。
        Complex first = packed[0];
        spectrum[0] = new Complex(first.Imaginary + first.Real, 0);
        spectrum[half] = new Complex(first.Real - first.Imaginary, 0);
        // 特殊频格 2：k = N/4（四分之一采样率）。此处镜像格 mirror = N/2 - N/4 = N/4 恰好是自身，
        // 且 W_N^{N/4} = -j，代入解包公式化简为 X[N/4] = conj(Z[N/4])。
        // 保留 0.0 - middlePhase 与 -middlePhase 的区别是为了在 middlePhase == 0 时精确保持 IEEE 754 的 ±0.0 符号。
        double middlePhase = packed[quarter].Imaginary;
        spectrum[quarter] = new Complex(packed[quarter].Real, mixed ? -middlePhase : 0.0 - middlePhase);
        // 一般频格：成对解包 k 与 mirror = N/2 - k（1 ≤ k < N/4）。
        // 记 left = Z[k] = a + jb，right = Z[N/2-k] = c + jd，root = W_N^k = cosθ - j·sinθ（其中 θ = 2πk/N）。
        // 令 u = a - c，v = b + d，e = 0.5·cosθ，f = 0.5·(1 - sinθ) = 0.5·(1 + root.Imaginary)：
        //   real      = e·v + f·u = 0.5·(a - c) + 0.5·[cosθ·(b + d) - sinθ·(a - c)]
        //   imaginary = f·v - e·u = 0.5·(b + d) - 0.5·[sinθ·(b + d) + cosθ·(a - c)]
        // 于是：
        //   spectrum[k]      = (c + real) + j·(imaginary - d) = Z_even[k] + W_N^k · Z_odd[k]
        //   spectrum[mirror] = (a - real) + j·(imaginary - b) = Z_even*[k] - W_N^{-k} · Z_odd*[k]
        // 这种合并写法只用一次查表、4 次乘法就同时算出对称的两个正频格，且严格固定乘加顺序。
        for (int k = 1; k < quarter; k++)
        {
            // k 与 N/2−k 两个打包格共同确定一对实 FFT 输出。旋转因子补上相邻奇采样相对偶采样的一点延时。
            int mirror = half - k;
            Complex left = packed[k], right = packed[mirror];
            double u = left.Real - right.Real;
            double v = left.Imaginary + right.Imaginary;
            Complex root = Root(sine, k, desktop);
            double e = 0.5 * root.Real;
            double f = 0.5 * (1 + root.Imaginary);
            double real = e * v + f * u;
            double imaginary = f * v - e * u;
            spectrum[k] = new Complex(right.Real + real, imaginary - right.Imaginary);
            spectrum[mirror] = new Complex(left.Real - real, imaginary - left.Imaginary);
        }
        return spectrum;
    }

    // 功能：Cooley-Tukey 时间抽取（DIT）递归复数 FFT，直接从原始实数组按步长读取打包复数。
    // 参数说明：
    //   - input：原始实数时域数组 x[0..N-1]；
    //   - offset / stride：在原始实数组中的起始下标与相邻打包复数的跨度（最外层为 offset=0, stride=2）；
    //                      每个打包复数由相邻两实点 (input[index], input[index + 1]) 组成；
    //   - output：当前子变换的连续输出切片，长度为当前子问题复点数 M；
    //   - sine / desktop：旋转因子表与模式标志。
    private static void ForwardPacked(ReadOnlySpan<double> input, int offset, int stride,
        Span<Complex> output, ReadOnlySpan<double> sine, bool desktop)
    {
        // 递归终止叶节点：
        //   - M = 16（出现在 1536 = 2×3×256 或特定 4 的幂分解终点）：交给双路 16 点实 FFT 叶子（Mixed.cs）；
        //   - M = 8：直接抽取 8 个打包复数，用纯加减与 45° 旋转的 8 点蝶形收尾。
        // 2048 点 x86 实变换打包成 1024 = 4^5 个复点。最后 16 点仍按复数基四分解，
        // 拆成两次实数 FFT 会改变舍入，进而让 floor(2·bin) 跨格。1536 点保留原叶节点。
        if (output.Length == 4)
        {
            Span<Complex> values = stackalloc Complex[4];
            for (int i = 0; i < values.Length; i++)
            {
                int index = offset + i * stride;
                values[i] = new Complex(input[index], input[index + 1]);
            }
            (output[0], output[1], output[2], output[3]) = RadixFour(values[0], values[1], values[2], values[3]);
            return;
        }
        if (output.Length == 16 && sine.IsEmpty)
        {
            ForwardMixedLeaf(input, offset, stride, output);
            return;
        }
        if (output.Length == 8)
        {
            Span<Complex> values = stackalloc Complex[8];
            for (int i = 0; i < values.Length; i++)
            {
                int index = offset + i * stride;
                values[i] = new Complex(input[index], input[index + 1]);
            }

            RadixEight(values, output, outputStride: 1, scaleFirst: false);
            return;
        }

        // Desktop uses 8 × 8 × 8 or 8 × 8 × 4 × 8 from the first pass upward.
        // 决定本层分支基数 radix：常规/x86 路径一律按 Radix-4 分成 4 路；
        // 桌面 1024（M=512 -> 8×8×8）与 4096（M=2048 -> 8×4×8×8）在指定层改用 Radix-8。
        // 每路按 stride * radix 跳点抽取，把长度为 width = M / radix 的子谱依次存入 output 的连续子段。
        int radix = desktop && !sine.IsEmpty && output.Length is (64 or 512 or 2048) ? 8 : 4;
        int width = output.Length / radix;
        for (int part = 0; part < radix; part++)
            ForwardPacked(input, offset + part * stride, stride * radix, output.Slice(part * width, width), sine, desktop);

        // 旋转因子查表步长换算：
        // 根表整圈对应原始实长度 length（即 4 * quarter），而当前复子变换长度为 M = output.Length，
        // 复子变换的单位根 W_M^k = e^{-j2πk/M} = e^{-j2π(k·step)/length} = W_length^{k·step}，
        // 因此 step = length / M。
        int length = sine.IsEmpty ? MixedLength : 4 * (sine.Length - 1);
        int step = length / output.Length;
        if (radix == 8)
        {
            // 八路合并：第 part 路子序列在时域相对第 0 路延迟了 part 个抽样单位，
            // 故在频域乘以旋转因子 W_M^{part · k} 对齐相位，再送入 8 点蝶形并按跨度 width 写回。
            // 注意这里 scaleFirst: true，与叶节点的 false 区分，以保留桌面版外层阶段的浮点舍入顺序。
            Span<Complex> terms = stackalloc Complex[8];
            for (int k = 0; k < width; k++)
            {
                terms[0] = output[k];
                int index = k * step;
                for (int part = 1; part < terms.Length; part++)
                    terms[part] = output[k + part * width] * Root(sine, part * index, desktop);
                RadixEight(terms, output[k..], width, scaleFirst: true);
            }
            return;
        }

        // 四路合并：第 0~3 路分别乘以 1、W_M^k、W_M^{2k}、W_M^{3k}，经 4 点蝶形后按跨度 width 写回。
        for (int k = 0; k < width; k++)
        {
            int index = k * step;
            Complex a = output[k];
            Complex b = output[k + width] * Root(sine, index, desktop);
            Complex c = output[k + 2 * width] * Root(sine, 2 * index, desktop);
            Complex d = output[k + 3 * width] * Root(sine, 3 * index, desktop);
            (output[k], output[k + width], output[k + 2 * width], output[k + 3 * width]) = RadixFour(a, b, c, d);
        }
    }

    // 功能：原地/跨步 8 点复数 DFT 蝶形单元。
    // 数学分解：
    //   把 8 个输入拆成偶下标 (0,2,4,6) 和奇下标 (1,3,5,7)，各自做 4 点 DFT 得 (a,b,c,d) 与 (e,f,g,h)；
    //   再给奇路乘上 8 次单位根：
    //     W_8^0 = 1,
    //     W_8^1 = (1 - j)/√2  -> f * (1 - j)/√2 = (f + Rotate(f)) / √2
    //     W_8^2 = -j          -> Rotate(g)
    //     W_8^3 = (-1 - j)/√2 -> h * (-1 - j)/√2 = -(h - Rotate(h)) / √2
    //   最后将偶路与旋转后的奇路相加得前 4 格、相减得后 4 格，按 outputStride 间隔写入 output。
    private static void RadixEight(ReadOnlySpan<Complex> values, Span<Complex> output, int outputStride, bool scaleFirst)
    {
        var (a, b, c, d) = RadixFour(values[0], values[2], values[4], values[6]);
        var (e, f, g, h) = RadixFour(values[1], values[3], values[5], values[7]);
        // 45° 旋转在代数上满足 (f + Rotate(f)) * c == f*c + Rotate(f*c)，但在浮点运算中：
        //   - scaleFirst = true：先乘 ±1/√2 舍入后再做实虚加减（匹配桌面版高层合并阶段）；
        //   - scaleFirst = false：先做实虚加减再统一乘 ±1/√2（匹配 8 点叶节点阶段）。
        if (scaleFirst)
        {
            // Later desktop passes round the two products before recombining the lanes.
            f = Scale(f, InverseRootTwo);
            h = Scale(h, -InverseRootTwo);
            f += Rotate(f);
            h -= Rotate(h);
        }
        else
        {
            f = Scale(f + Rotate(f), InverseRootTwo);
            h = Scale(h - Rotate(h), -InverseRootTwo);
        }
        // W_8^2 = -j 仅需无误差的分量交换与取反；前后 4 格共享同一对中间量 (a..d) ± (e..h)。
        g = Rotate(g);
        output[0] = a + e;
        output[outputStride] = b + f;
        output[2 * outputStride] = c + g;
        output[3 * outputStride] = d + h;
        output[4 * outputStride] = a - e;
        output[5 * outputStride] = b - f;
        output[6 * outputStride] = c - g;
        output[7 * outputStride] = d - h;
    }

    // 功能：4 点复数 DFT 蝶形单元（完全无需浮点乘法）。
    // 数学公式：
    //   因为 4 次单位根仅有 {1, -j, -1, +j}，记 u = a+c, w = a-c, v = b+d, q = -j(b-d)，
    //   则 X[0] = u+v, X[1] = w+q, X[2] = u-v, X[3] = w-q。
    private static (Complex, Complex, Complex, Complex) RadixFour(Complex a, Complex b, Complex c, Complex d)
    {
        Complex u = a + c, w = a - c;
        Complex v = b + d, q = Rotate(b - d);
        return (u + v, w + q, u - v, w - q);
    }

    // 功能：将复数顺时针旋转 90°（即乘以 -j = e^{-jπ/2}）。
    // 代数关系：(x + jy) · (-j) = y - jx，无任何舍入误差。
    private static Complex Rotate(Complex value) => new(value.Imaginary, -value.Real);

    // 功能：复数乘以纯实数增益，等价于对实部与虚部同步缩放，相位保持不变（gain < 0 时反向 180°）。
    private static Complex Scale(Complex value, double gain) => new(value.Real * gain, value.Imaginary * gain);

    // 功能：根据第一象限正弦表恢复正向 FFT 旋转因子 W_N^index = e^{-j2π·index/N} = cos(θ) - j·sin(θ)。
    // 参数说明：
    //   - sine：第一象限正弦表（长度 quarter + 1，对应 0..π/2）；若为空则转 1536 点混合基查表；
    //   - index：相位网格索引（代表角度 θ = index · π / (2·quarter)）。
    // 易错细节：
    //   cos(θ) = sin(θ + π/2)，在网格上即索引加 quarter。在 Radix-8 阶段，index 最大可达 7/8 整圈，
    //   此时 index + quarter 会超过一整圈（4 * quarter），因此当 index >= 3 * quarter 时减去 3 * quarter 折回第一象限。
    private static Complex Root(ReadOnlySpan<double> sine, int index, bool desktop)
    {
        if (sine.IsEmpty)
            return MixedRoot(index, desktop);
        int quarter = sine.Length - 1;
        // An eight-way stage can rotate the cosine beyond one full turn.
        // 最后一个象限（3π/2 ≤ θ < 2π）的余弦索引向前绕回第一象限，保持查表下标落在 [0, 4*quarter)。
        if (index >= 3 * quarter)
            return new Complex(Sine(sine, index - 3 * quarter, quarter), -Sine(sine, index, quarter));
        return new Complex(Sine(sine, index + quarter, quarter), -Sine(sine, index, quarter));
    }

    // 功能：利用正弦函数的象限对称性，由第一象限表 [0..quarter] 还原完整圆周 [0..4*quarter) 上的 sin(θ)。
    // 四个象限映射规则：
    //   - 第 0 象限 [0, π/2)   ：+sin(θ)         ->  sine[index]
    //   - 第 1 象限 [π/2, π)   ：+sin(π - θ)     ->  sine[2*quarter - index]
    //   - 第 2 象限 [π, 3π/2)  ：-sin(θ - π)     -> -sine[index - 2*quarter]
    //   - 第 3 象限 [3π/2, 2π) ：-sin(2π - θ)    -> -sine[4*quarter - index]
    private static double Sine(ReadOnlySpan<double> sine, int index, int quarter)
    {
        return (index / quarter) switch
        {
            0 => sine[index],
            1 => sine[2 * quarter - index],
            2 => -sine[index - 2 * quarter],
            _ => -sine[4 * quarter - index]
        };
    }
}

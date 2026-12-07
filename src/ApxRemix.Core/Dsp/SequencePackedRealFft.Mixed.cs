// ============================================================================
// 《模块导读》SequencePackedRealFft.Mixed.cs — 1536 点混合基打包 FFT 与 16 点实数叶内核
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是 SequencePackedRealFft 的分部类，专门服务两类任务：
//      (a) 1536 点（非 2 的幂：1536 = 2 × 3 × 256）打包实数 FFT 的外层 Radix-3 拆解与合并；
//      (b) 16 点打包复数叶节点（ForwardMixedLeaf + ForwardReal16），同时被 1536 点路径及
//          DesktopBatch.cs 中的若干混合基长度（如 8064、11200、12288 等）复用。
//    - 为什么音频测量常出现 1536（或 12000、24000）这类非 2 的幂长度？
//      因为 48 kHz 采样率下，1536 = 32 ms（恰好 1/31.25 s），而 48000 / 1536 = 31.25 Hz
//      能与常见标准测试频率（如 1 kHz = 32 × 31.25 Hz）形成精准整周期对齐，彻底避免频谱泄漏！
//
// 2. 直观类比与核心原理（具象消退）：
//    - 把 768 点复数 FFT 看作三只步调错开三分之一节拍的乐队（每只 256 人）：
//      先各自排练（3 次 256 点 Radix-4 FFT），最后按 120° 相位差（三次单位根 W_3 = -1/2 ± j√3/2）
//      合奏成完整的 768 点打包复谱。
//    - 而在最底层的 16 点叶节点，利用傅里叶变换的线性性：
//        FFT(re + j·im) = FFT(re) + j · FFT(im)
//      把 16 个打包复数的实部和虚部分别做一次纯实数 16 点 FFT（ForwardReal16），
//      再把结果按 (Re_r - Im_i) + j·(Re_i + Im_r) 拼回去，精确复现底层库第一级实数内核的舍入次序。
//
// 3. 推荐阅读顺序：
//    ForwardMixed（768 = 3 × 256 外层三路蝶形）
//    -> MixedRoot（第一八分圆复数表镜像还原整圆旋转因子）
//    -> ForwardMixedLeaf & ForwardReal16（16 点双路实数叶节点）。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

internal static partial class SequencePackedRealFft
{
    // 1536 个实点打包成 768 个复点，其中 768 = 3 × 256 = 3 × 4 × 4 × 16。
    // 因此最外层先按基数 3 拆分，内层再按 4 × 4 递归直至 16 点叶节点。
    private const int MixedLength = 1536;

    // 功能：计算 1536 点实输入对应的 768 点打包复数 FFT（结果写入 packed[0..767]）。
    // 参数说明：
    //   - input：长度为 1536 的实数时域样本 x[0..1535]；
    //   - packed：长度为 768 的输出缓冲，供 Forward(...) 的第二阶段解包为 769 点单边谱；
    //   - desktop：选择桌面版（x64）或非桌面版（x86）的 1536 点八分圆旋转因子表。
    private static void ForwardMixed(ReadOnlySpan<double> input, Span<Complex> packed, bool desktop)
    {
        // 三路子序列分别抽取第 0、1、2 组打包复数（在原实数组中起点为 0, 2, 4，跨度为 3 × 2 = 6），
        // 各求长度 width = 256 的子谱，紧密存放在 packed 的三个连续 256 点区间内。
        int width = packed.Length / 3;
        for (int part = 0; part < 3; part++)
            ForwardPacked(input, 2 * part, 6, packed.Slice(part * width, width), [], desktop);

        // Radix-3 合并蝶形：
        // 第 1 路、第 2 路先乘旋转因子 W_768^k = W_1536^{2k} 与 W_768^{2k} = W_1536^{4k} 对齐时间起点，
        // 再与三次单位根 W_3^1 = -1/2 - j√3/2、W_3^2 = -1/2 + j√3/2 组合：
        //   Y[k]         = a + (b + c)
        //   Y[k + width] = a - 0.5(b + c) + j·(-√3/2)·(b - c)
        //   Y[k+2*width] = a - 0.5(b + c) - j·(-√3/2)·(b - c)
        // 注意：若记 difference = (-√3/2)·(b - c) = dr + j·di，则 +j·difference = -di + j·dr，
        // 恰好对应下方的 (center.Real - difference.Imaginary, center.Imaginary + difference.Real)。
        const double negativeRootThreeOverTwo = -0.8660254037844386;
        for (int k = 0; k < width; k++)
        {
            Complex a = packed[k];
            Complex b = packed[k + width] * MixedRoot(2 * k, desktop);
            Complex c = packed[k + 2 * width] * MixedRoot(4 * k, desktop);
            // b、c 的和给两侧输出提供相同的中心偏移，差提供符号相反的正交旋转项；第 0 支路直接求和。
            Complex sum = b + c;
            Complex center = a + Scale(sum, -0.5);
            Complex difference = Scale(b - c, negativeRootThreeOverTwo);
            packed[k] = sum + a;
            packed[k + width] = new(center.Real - difference.Imaginary, center.Imaginary + difference.Real);
            packed[k + 2 * width] = new(center.Real + difference.Imaginary, center.Imaginary - difference.Real);
        }
    }

    // 功能：利用圆周的 8 重对称性，从仅存储 [0, π/4]（第一八分圆）的表格恢复整圈旋转因子 W_1536^index。
    // 折叠流程（逐步把 index ∈ [0, 1536) 压缩到 [0, 192]）：
    //   1. 下半圆 (index > 768) 折叠到上半圆：sin 变正（正变换原为 -sin）；
    //   2. 左半圆 (index > 384) 折叠到右半圆：cos 变负；
    //   3. π/4 以上 (index > 192) 沿 y=x 对称折回 [0, π/4]：互换 cos 与 sin（注意表里存的是 (cos, -sin)）。
    private static Complex MixedRoot(int index, bool desktop)
    {
        bool negativeSine = index <= MixedLength / 2;
        if (!negativeSine)
            index = MixedLength - index;
        bool negativeCosine = index > MixedLength / 4;
        if (negativeCosine)
            index = MixedLength / 2 - index;
        bool reflect = index > MixedLength / 8;
        if (reflect)
            index = MixedLength / 4 - index;
        // 表项成对交错保存 (cos θ, -sin θ)；若经过 π/4 镜像，则 (cos(π/2-θ), -sin(π/2-θ)) = (sinθ, -cosθ) = (-(-sinθ), -cosθ)。
        ReadOnlySpan<double> octant = desktop ? DesktopMixedOctant : MixedOctant;
        double cos = octant[2 * index], sin = octant[2 * index + 1];
        if (reflect)
            (cos, sin) = (-sin, -cos);
        return new Complex(negativeCosine ? -cos : cos, negativeSine ? sin : -sin);
    }

    // 功能：16 点打包复数叶节点。
    // 数学原理：
    //   输入是 16 个复样本 z[m] = r[m] + j·g[m]（分别取自原始实数组的 offset + m*stride 与 offset + 1 + m*stride）。
    //   由 DFT 线性性：Z[k] = R[k] + j·G[k] = (Re(R[k]) - Im(G[k])) + j·(Im(R[k]) + Re(G[k]))。
    //   分别对实部序列 r 与虚部序列 g 调用 16 点纯实数 FFT 后再线性组合。
    private static void ForwardMixedLeaf(ReadOnlySpan<double> input, int offset, int stride, Span<Complex> output)
    {
        // This first stage computes separate 16-point real FFTs of the two packed lanes.
        Span<Complex> real = stackalloc Complex[16];
        Span<Complex> imag = stackalloc Complex[16];
        ForwardReal16(input, offset, stride, real);
        ForwardReal16(input, offset + 1, stride, imag);
        for (int k = 0; k < output.Length; k++)
            output[k] = new(real[k].Real - imag[k].Imaginary, imag[k].Real + real[k].Imaginary);
    }

    // 功能：专用 16 点实数正向 DFT，输出完整 16 点复频谱 spectrum[0..15]（含共轭补齐的负频格）。
    // 算法分解（4 × 4 实数基四分解）：
    //   第 1 步：把 16 个实样本分成 4 组（part = 0..3），每组取相隔 4 点的 4 个实数 (a, b, c, d)，
    //            算出每组 4 点实 DFT 的三个独立分量：
    //              dc[part]      = (a+c) + (b+d)  （第 0 格，实数）
    //              nyquist[part] = (a+c) - (b+d)  （第 2 格，实数）
    //              real[part] + j·imag[part] = (a-c) + j·(d-b) （第 1 格，复数；第 3 格为其共轭）
    //   第 2 步：利用 cos(π/4)=h、sin(π/8)=l、cos(π/8)=c8 将 4 组子谱分别合并为：
    //              - dc[0..3]      -> 频格 0, 4, 8
    //              - nyquist[0..3] -> 频格 2, 6
    //              - (real, imag)  -> 频格 1, 3, 5, 7
    //   第 3 步：利用实数序列频谱共轭对称性 spectrum[16 - k] = conj(spectrum[k]) 补齐 9..15 格。
    private static void ForwardReal16(ReadOnlySpan<double> input, int offset, int stride, Span<Complex> spectrum)
    {
        Span<double> dc = stackalloc double[4], nyquist = stackalloc double[4];
        Span<double> real = stackalloc double[4], imag = stackalloc double[4];
        for (int part = 0; part < 4; part++)
        {
            int start = offset + part * stride;
            double a = input[start], b = input[start + 4 * stride];
            double c = input[start + 8 * stride], d = input[start + 12 * stride];
            double ac = a + c, bd = b + d;
            dc[part] = ac + bd;
            nyquist[part] = ac - bd;
            real[part] = a - c;
            imag[part] = d - b;
        }

        // 三个旋转常数对应 16 次单位根的关键角度：π/4（45°）与 π/8（22.5°）。
        const double h = 0.7071067811865476;  // cos(π/4) = sin(π/4) = √2 / 2
        const double l = 0.3826834323650898;  // sin(π/8) = cos(3π/8)
        const double c8 = 0.9238795325112867; // cos(π/8) = sin(3π/8)
        double dcEven = dc[0] + dc[2], dcOdd = dc[1] + dc[3];
        spectrum[0] = new(dcEven + dcOdd, 0);
        spectrum[4] = new(dc[0] - dc[2], dc[3] - dc[1]);
        spectrum[8] = new(dcEven - dcOdd, 0);

        // 局部交替和（各组奈奎斯特分量）决定频格 2 和 6；局部正交分量经 W_16^1, W_16^2, W_16^3 旋转后合并为奇数格 1,3,5,7。
        double p1 = nyquist[1] * h, p3 = nyquist[3] * h;
        double pSum = p1 + p3, pDifference = p1 - p3;
        spectrum[2] = new(nyquist[0] + pDifference, -(nyquist[2] + pSum));
        spectrum[6] = new(nyquist[0] - pDifference, nyquist[2] - pSum);

        double r1 = c8 * real[1] + l * imag[1], i1 = c8 * imag[1] - l * real[1];
        double r2 = h * real[2] + h * imag[2], i2 = h * imag[2] - h * real[2];
        double r3 = l * real[3] + c8 * imag[3], i3 = l * imag[3] - c8 * real[3];
        double evenRealSum = real[0] + r2, evenRealDifference = real[0] - r2;
        double evenImagSum = imag[0] + i2, evenImagDifference = imag[0] - i2;
        double oddRealSum = r1 + r3, oddRealDifference = r3 - r1;
        double oddImagSum = i1 + i3, oddImagDifference = i1 - i3;
        spectrum[1] = new(evenRealSum + oddRealSum, evenImagSum + oddImagSum);
        spectrum[3] = new(evenRealDifference - oddImagDifference, oddRealDifference - evenImagDifference);
        spectrum[5] = new(evenRealDifference + oddImagDifference, evenImagDifference + oddRealDifference);
        spectrum[7] = new(evenRealSum - oddRealSum, oddImagSum - evenImagSum);
        // 实值输入在负频率处是正频率的复共轭，补齐 9..15 格即可供上一层当完整 16 点复谱合并。
        for (int k = 1; k < 8; k++)
            spectrum[16 - k] = Complex.Conjugate(spectrum[k]);
    }
}

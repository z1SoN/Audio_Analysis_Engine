// ============================================================================
// 《模块导读》SequenceBinEstimator.ToneMath.cs — Sequence 单音相位、正弦扣除与残差陷波调度器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是 SequenceBinEstimator 的分部类（partial class），专门负责 Sequence 测量中
//      与单音（Tone）相关的三项关键数值运算：
//      (a) BinPhase：由复频格 (Re, Im) 与分数频格偏移推算时域起始正弦相位（单位：rad）；
//      (b) TrySubtractSine：按拟合的 RMS、初相与周期数，从时域样本中就地扣除基波正弦；
//      (c) TryApplyResidualNotch：在频域功率谱上围绕基波施加 6 阶模拟原型残差陷波。
//    - 上游：Sequence 频域单音/失真/残差分析流程（如 THD+N、SINAD、残差频谱测量）。
//    - 下游：三级数值执行后端：
//        第 1 级（最高优先）：独立 MKL/Framework 数值子进程（SequenceBinWorker / SequenceDesktopWorker，
//                             操作码 -6 / -7 / -8）；
//        第 2 级（非桌面 x86 配置）：轻量级 32 位 x87 子进程（SequenceX87Client -> SequenceX87Worker.exe）；
//        第 3 级（纯托管兜底）：非桌面配置使用 160 位定点 x87 模拟器（SequenceX86ToneMath）；
//                             桌面配置直接使用标准 binary64 数学函数或交还上层常规实现。
//
// 2. 直观类比与核心原理（具象消退）：
//    - 把这三项运算想象成“消除主唱声音以听清背景底噪”的卡拉 OK 消音器：必须先极其精确地
//      量出基波的初始相位与幅度，再逐点相减，最后在频域用陷波器扫除残余泄漏。
//    - 之所以不直接全用本进程的 Math.Sin / Math.Atan2，是因为在 32 位 .NET Framework（x86）
//      环境下，JIT 会把三角函数编译到 80 位扩展精度 x87 浮点栈上，而现代 64 位 .NET 8（x64）
//      使用 64 位 SSE2 指令。当残差比基波小 100~140 dB 时，正弦相减或陷波边缘仅仅 1 ULP
//      （最低有效位）的舍入差别就会放大为残差功率的可观测偏移。本文件按当前工作表模式
//      （DesktopWorksheet）自动选择与目标运行环境舍入语义一致的计算后端。
//
// 3. 推荐阅读顺序：
//    先读 BinPhase -> TrySubtractSine -> TryApplyResidualNotch（看三级降级链路），
//    最后看 TryProcessToneVector（理解二进制管道帧的打包与回写协议）。
// ============================================================================
using System.Runtime.InteropServices;

namespace ApxRemix.Core.Dsp;

internal static partial class SequenceBinEstimator
{
    // 功能：由单个复频格的 (Im, Re) 方向及基频偏离整数格的分数距离，推算记录起点 (n = 0) 的正弦初相。
    // 参数与物理量：
    //   - imaginary / real：目标整数频格 k 处复频谱 X[k] 的虚部与实部（无量纲线性复幅值）；
    //   - fractionalBin：基波真实位置相对整数格的分数偏移 δ ∈ [-0.5, 0.5]（单位：bin）；
    //   - 返回值：时域正弦模型 A·sin(2π·cycles·n/N + phase) 的起始相位 phase（单位：rad）。
    // 数学公式：
    //   phase = atan2(Im, Re) + π/2 - π · δ
    //   其中 +π/2 将 DFT 默认的余弦参考系（cos）转换为正弦参考系（sin(θ) = cos(θ - π/2)），
    //   -π·δ 补偿非整周期采样时矩形/对称窗中心相对于 n=0 起点的半帧线性相位偏移。
    // 初学者易错点：
    //   参数顺序是 (imaginary, real) 而不是 (real, imaginary)，与标准 Math.Atan2(y, x) 保持一致！
    internal static double BinPhase(double imaginary, double real, double fractionalBin)
    {
        Span<double> values = stackalloc double[] { imaginary, real, fractionalBin };
        // 优先使用工作进程（操作码 -6）的标量结果。无 MKL 目录时，非桌面配置（x86 工作表）
        // 依次回退到独立 32 位 x87 进程（SequenceX87Client）与纯托管定点模拟器（SequenceX86ToneMath）。
        var native = Vector(-6, values, 1);
        if (native != null) return native[0];
        if (!DesktopWorksheet)
        {
            if (SequenceX87Client.TryPhase(imaginary, real, fractionalBin, out double phase)) return phase;
            return SequenceX86ToneMath.BinPhase(imaginary, real, fractionalBin);
        }
        // 桌面回退用 binary64 的 Math.Atan2 保留完整四象限角；加 π/2 改为正弦参考，再扣掉分数格相位偏移。
        return Math.Atan2(imaginary, real) + Math.PI / 2 - Math.PI * fractionalBin;
    }

    // 功能：在原时域样本缓冲中就地减去拟合的单频基波正弦，得到去除基波后的时域残差。
    // 参数与物理量：
    //   - samples：输入为原始时域采样序列 x[0..N-1]（linear peak，满幅 ±1.0），就地覆写为残差；
    //   - rms：拟合基波的有效值（linear RMS，满幅正弦为 1/√2 ≈ 0.70710678）；
    //   - phase：记录起点 n=0 处的正弦初相（rad）；
    //   - cycles：基波在整帧 N 个样本内包含的总周期数（即 cycles = f0 · N / Fs = 基波分数频格号）；
    //   - 返回值：true 表示 samples 缓冲已被本方法就地更新为残差；
    //            false 仅在桌面模式且无外部工作进程时返回，由上层改走常规纯托管正弦相减路径。
    // 数学公式：
    //   samples[n] -= (√2 · rms) · sin(phase + n · 2π · cycles / N),  n = 0 .. N-1
    internal static bool TrySubtractSine(Span<double> samples, double rms, double phase, double cycles)
    {
        if (TryProcessToneVector(-7, samples, stackalloc double[] { rms, phase, cycles })) return true;
        // 桌面模式无 MKL 工作进程时返回 false 交给上层常规 binary64 算法；
        // 非桌面 x86 模式则继续尝试独立 x87 子进程或进程内 160 位定点 x87 模拟。
        if (DesktopWorksheet) return false;
        if (!SequenceX87Client.TrySubtractSine(samples, rms, phase, cycles))
            SequenceX86ToneMath.SubtractSine(samples, rms, phase, cycles);
        return true;
    }

    // 功能：按分数基频位置 fundamentalBin，对单边功率谱数组 power 就地施加残差陷波器。
    // 参数与物理量：
    //   - power：单边功率谱数组（单位：linear power，即线性幅值的平方），就地覆写；
    //   - fundamentalBin：基波所在的分数频格位置（单位：bin，对应 f0 / Δf）；
    //   - 返回值：true 表示外部工作进程（操作码 -8 或 x87 进程）已完成就地陷波；
    //            false 表示两个可选子进程均未接手，由上层纯托管实现继续处理。
    internal static bool TryApplyResidualNotch(Span<double> power, double fundamentalBin)
        => TryProcessToneVector(-8, power, stackalloc double[] { fundamentalBin })
            || !DesktopWorksheet && SequenceX87Client.TryApplyNotch(power, fundamentalBin);

    // 功能：向长驻 MKL/Framework 数值子进程发送“标量参数 + 向量数据”就地变换请求，并写回等长结果。
    // 二进制请求帧格式（小端序）：
    //   [Int32 opcode] [Int32 values.Length] [double[] arguments] [double[] values]
    // 二进制应答帧格式：
    //   [double[values.Length] transformedValues]
    // 生命周期与安全边界：
    //   - 无状态工具方法；当 ActiveLibraryDirectory == null（未配置外部 MKL 目录）时直接返回 false，
    //     绝不修改 values。
    //   - 只有通过 Run(...) 读满全部 values.Length * 8 字节后才 CopyTo 覆盖 values，
    //     避免管道中断导致的半截响应污染调用方数据。
    private static bool TryProcessToneVector(int opcode, Span<double> values, ReadOnlySpan<double> arguments)
    {
        if (ActiveLibraryDirectory == null) return false;
        using var message = new MemoryStream(checked((values.Length + arguments.Length) * sizeof(double) + 8));
        using var writer = new BinaryWriter(message);
        writer.Write(opcode);
        writer.Write(values.Length);
        writer.Write(MemoryMarshal.AsBytes(arguments));
        writer.Write(MemoryMarshal.AsBytes(values));
        // 读齐与输入等长的结果才回写调用方的缓冲，避免把半条响应当成完整计算。
        var reply = Run(message, checked(values.Length * sizeof(double)));
        MemoryMarshal.Cast<byte, double>(reply).CopyTo(values);
        return true;
    }
}

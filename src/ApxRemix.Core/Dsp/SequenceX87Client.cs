// ============================================================================
// 《模块导读》SequenceX87Client.cs — 32 位 .NET Framework x87 轻量数值子进程客户端
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本类是主进程（64 位 .NET 8）访问独立 32 位辅助进程 SequenceX87Worker.exe 的客户端代理。
//    - 上游：Sequence 窗生成逻辑及 SequenceBinEstimator.ToneMath.cs（仅在非桌面 x86 模式且
//            无外部 MKL 运行库时启用）。
//    - 下游：SequenceWorkerChannel（匿名管道通信） -> SequenceX87Worker.exe（不依赖 MKL，仅依赖
//            Windows 内置 32 位 .NET Framework 4.x 运行时）。
//
// 2. 直观类比与核心原理（为什么需要一个“无 MKL”的 32 位 x87 子进程？）：
//    - 如果说 SequenceBinWorker.exe 是“带全套 Intel MKL 大机床的 32 位车间”，那么
//      SequenceX87Worker.exe 就是一台极轻量、零外部 DLL 依赖的“x87 便携算盘”。
//    - 当用户本机没有安装 APx / Intel MKL 时，FFT 可以由纯托管 SequencePackedRealFft 接管，
//      但余弦和窗（Hann / Blackman-Harris）、复相位（Atan2）、正弦扣除（Sin）与残差陷波这 4 项
//      操作在 32 位 .NET Framework 下依赖硬件 x87 80 位扩展精度指令序列。
//      把仅有的这 4 类极少量操作跨管道交给真实 32 位 .NET Framework 进程执行，既快又精确，
//      且完全不依赖任何第三方原生库。
//
// 3. 协议操作码速查（与 Numerics/SequenceX87Worker.cs 严格一一对应）：
//    - 命令 1：生成余弦和窗权重（1=Hann, 2=BlackmanHarris, 3=BlackmanHarris4）；
//    - 命令 2：单音相位 BinPhase(Im, Re, fractionalBin) -> 1 个 double（rad）；
//    - 命令 3：时域正弦扣除 SubtractSine(samples, rms, phase, cycles) -> 原地覆写 N 个 double；
//    - 命令 4：频域残差陷波 ApplyResidualNotch(power, fundamentalBin) -> 原地覆写 M 个 double。
//
// 4. 推荐阅读顺序：
//    先看 4 个静态状态字段（可用性探测 + 进程锁 + 常驻进程句柄），
//    再依次看 TryWindow / TryPhase / TrySubtractSine / TryApplyNotch -> Transform / Run。
// ============================================================================
using System.Diagnostics;
using System.Runtime.InteropServices;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// The x86 .NET Framework JIT evaluates these C# expressions on the x87.
// Only the operations whose instruction/rounding sequence differs cross the pipe.
internal static class SequenceX87Client
{
    // 状态字段与生命周期：
    //   - Executable / Available：进程启动时一次性探测 Windows 平台及同目录 SequenceX87Worker.exe 是否存在；
    //   - Gate：互斥锁，串行化所有并发测量线程对同一常驻子进程管道的访问，防止字节帧交错；
    //   - process：长驻子进程句柄，跨帧复用；首次请求时懒启动，异常时由 SequenceWorkerChannel 自动销毁重建。
    private static readonly string Executable = Path.Combine(AppContext.BaseDirectory, "SequenceX87Worker.exe");
    private static readonly bool Available = OperatingSystem.IsWindows() && File.Exists(Executable);
    private static readonly object Gate = new();
    private static Process? process;

    // 功能：向 32 位 x87 子进程请求生成长度为 length 的余弦和窗系数数组（无量纲时域权重 w[0..N-1]）。
    // 返回值：true 表示成功取得 x87 舍入的窗系数；false 表示子进程不可用（上层转 SequenceX87FixedPoint 纯托管计算）。
    internal static bool TryWindow(int length, FftWindowType type, out double[] values)
    {
        values = [];
        if (!Available) return false;
        int kind = type switch {
            FftWindowType.Hann => 1,
            FftWindowType.BlackmanHarris => 2,
            FftWindowType.BlackmanHarris4 => 3,
            _ => throw new ArgumentOutOfRangeException(nameof(type))
        };
        // 命令 1 请求帧：[Int32 op=1][Int32 length][Int32 kind]（共 12 字节）；
        // 应答帧：[double[length] windowWeights]。
        using var request = new MemoryStream(12);
        using var writer = new BinaryWriter(request);
        writer.Write(1);
        writer.Write(length);
        writer.Write(kind);
        values = MemoryMarshal.Cast<byte, double>(Run(request, length)).ToArray();
        return true;
    }

    // 功能：命令 2 请求单个复频格的正弦初相（单位：rad）。
    // 请求帧：[Int32 op=2][Int32 length=1][double imaginary][double real][double fraction]（共 32 字节）；
    // 应答帧：[double phase]。
    internal static bool TryPhase(double imaginary, double real, double fraction, out double phase)
    {
        phase = double.NaN;
        if (!Available) return false;
        using var request = new MemoryStream(32);
        using var writer = new BinaryWriter(request);
        writer.Write(2);
        writer.Write(1);
        writer.Write(imaginary);
        writer.Write(real);
        writer.Write(fraction);
        phase = BitConverter.ToDouble(Run(request, 1));
        return true;
    }

    // 功能：命令 3 按基波有效值（linear RMS）、初相（rad）和帧内周期数，从时域样本就地扣除拟合正弦。
    internal static bool TrySubtractSine(Span<double> samples, double rms, double phase, double cycles)
        => Transform(3, samples, [rms, phase, cycles]);

    // 功能：命令 4 对单边功率谱数组 power（linear power）就地施加中心在 fundamentalBin（bin）的残差陷波。
    internal static bool TryApplyNotch(Span<double> power, double fundamentalBin)
        => Transform(4, power, [fundamentalBin]);

    // 功能：通用的“标量参数 + 等长向量就地变换”协议封装（供命令 3 和命令 4 复用）。
    // 请求帧格式：[Int32 operation][Int32 values.Length][double[] arguments][double[] values]
    // 应答帧格式：[double[values.Length] transformedValues]，完整读齐后覆写回 values。
    private static bool Transform(int operation, Span<double> values, ReadOnlySpan<double> arguments)
    {
        if (!Available) return false;
        using var request = new MemoryStream(checked(8 + (arguments.Length + values.Length) * sizeof(double)));
        using var writer = new BinaryWriter(request);
        writer.Write(operation);
        writer.Write(values.Length);
        writer.Write(MemoryMarshal.AsBytes(arguments));
        writer.Write(MemoryMarshal.AsBytes(values));
        MemoryMarshal.Cast<byte, double>(Run(request, values.Length)).CopyTo(values);
        return true;
    }

    // 功能：在互斥锁 Gate 保护下通过 SequenceWorkerChannel 完成一次同步管道收发。
    // 注意 libraryDirectory 传 null：x87 子进程不加载任何外部 MKL DLL，仅使用系统 32 位 .NET Framework。
    private static byte[] Run(MemoryStream message, int length)
    {
        lock (Gate)
            return SequenceWorkerChannel.Run(ref process, Executable, null, message, checked(length * sizeof(double)));
    }
}

// ============================================================================
// 《模块导读：SequenceBinEstimator.Chirp —— 对数扫频（Chirp）原生工作端原语》
// ============================================================================
// 1. 模块定位：
//    本文件是 SequenceBinEstimator 的分部类（partial class），把“对数扫频波形生成”
//    这一独立数值原语（操作码 -10）从通用频域原语文件中解耦出来。
//    - 上游调用方：ContinuousSweepAnalyzer（生成 APx 规范的对数扫频激励与内部参考扫频）。
//    - 下游依赖：SequenceBinEstimator.Run（复用当前线程选定的 x86/x64 常驻工作子进程与管道锁）。
//
// 2. 协议参数与物理意义：
//    当本机存在对应架构的 MKL 运行库时，本方法将扫频参数按固定二进制顺序序列化发送给工作进程，
//    并读回 length 个 64 位双精度时域样本（单位：线性满幅，峰值 1.0）：
//    - length：待生成的时域总采样点数 N；
//    - t0 / t3：扫频起始时间（通常为负的前导预留 -preTime）与有效扫频时长（单位：s）；
//    - f1 / f2 / f3：扫频特征起止及尾部频率参数（单位：Hz）；
//    - step：采样时间步长 Δt = 1 / Fs（单位：s）；
//    - signalEndTime：信号总截断时刻（单位：s）；
//    - rightTaperStart：可选的右端渐弱起始时刻（单位：s）；先写入 bool 存在标志再按需写入 double，
//      确保管道读写字节数严格对齐，不会把下一条消息的字节错读进来。
//    若无可用原生库，直接返回 null，由上游走纯托管 C# 对数扫频生成公式。
//
// 3. 初学者推荐阅读顺序：
//    对照 SequenceBinEstimator.cs 顶部的操作码总表，直接通读 GenerateChirp 的打包顺序即可。
// ============================================================================
namespace ApxRemix.Core.Dsp;

internal static partial class SequenceBinEstimator
{
    // 把扫频发生器参数送往所选工作进程，返回 length 个时域样本。缺少运行库时由调用者选其他生成路径。
    internal static double[]? GenerateChirp(int length, double t0, double t3, double f1, double f2, double f3, double step,
        double signalEndTime, double? rightTaperStart)
    {
        if (ActiveLibraryDirectory == null) return null;
        using var message = new MemoryStream();
        using var writer = new BinaryWriter(message);
        // 负操作码区分扫频命令与按正帧长开头的测频命令；随后各量按工作端的读取顺序写入。
        writer.Write(-10);
        writer.Write(length);
        writer.Write(t0);
        writer.Write(t3);
        writer.Write(f1);
        writer.Write(f2);
        writer.Write(f3);
        writer.Write(step);
        writer.Write(signalEndTime);
        // 先传右端渐弱起点是否存在，仅存在时再传其数值，避免工作端读错下一条消息。
        writer.Write(rightTaperStart.HasValue);
        if (rightTaperStart.HasValue) writer.Write(rightTaperStart.Value);
        return Doubles(Run(message, checked(length * sizeof(double))));
    }
}

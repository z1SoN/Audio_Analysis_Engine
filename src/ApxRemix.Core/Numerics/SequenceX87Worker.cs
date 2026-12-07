// ============================================================================
// 《模块导读》SequenceX87Worker.cs — 零外部依赖的 32 位 .NET Framework x87 轻量数值子进程
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件与 SequenceFrameworkToneMath.cs 一起，由 .NET Framework v4.0.30319 csc.exe
//      显式编译为 32 位 x86 可执行文件 SequenceX87Worker.exe（完全不依赖 Intel MKL）。
//    - 上游：主进程 Dsp/SequenceX87Client.cs（在非桌面 x86 工作表模式且未配置 MKL 时启用）。
//    - 下游：32 位 Windows .NET Framework Legacy JIT -> Intel x87 80 位扩展精度浮点硬件指令
//            （FCOS、FSIN、FPATAN 等）。
//
// 2. 直观类比与核心设计（具象消退）：
//    - 本进程是主进程身边的“纯硬件 x87 迷你计算器”：
//      当运行环境缺少第三方 MKL DLL 时，FFT 已由纯托管 SequencePackedRealFft 完成，
//      但仍有 4 项小开销运算（余弦和窗生成、单音相位、正弦扣除、残差陷波）在 32 位 x86
//      环境下受 x87 64 位扩展有效数字影响。主进程经 64 KB 缓冲的标准输入/输出二进制管道，
//      将这 4 项命令发给本常驻进程，由真正的 x87 指令原汁原味算出结果后回传。
//    - 启动自检铁律：Main 第一行即检查 `if (Environment.Is64BitProcess) return 1;`。
//      如果被误编译为 AnyCPU/x64 跑在 64 位进程里，JIT 会改用 SSE2 而失去 x87 语义，
//      因此进程宁可立即报错退出，也绝不悄悄返回错误的舍入结果。
//
// 3. 协议操作码速查（与 Dsp/SequenceX87Client.cs 严格一一对应）：
//    - 帧头固定为：[Int32 operation][Int32 length（必须 > 0）]
//    - op = 1（WriteWindow）：附带 [Int32 kind (1=Hann, 2=BlackmanHarris, 3=BlackmanHarris4)]，
//                             回传 length 个未归一化窗权重 double；
//    - op = 2（BinPhase）：   length 必须为 1，附带 [double Im][double Re][double fraction]，
//                             回传 1 个起始正弦相位 double（rad）；
//    - op = 3（SubtractSine）：附带 [double rms][double phase][double cycles][double[length] samples]，
//                             回传 length 个残差样本 double；
//    - op = 4（ApplyResidualNotch）：附带 [double fundamentalBin][double[length] power]，
//                             回传 length 个陷波后功率格 double。
//
// 4. 推荐阅读顺序：
//    Main（32 位断言 -> 64 KB 缓冲管道循环 -> 4 条命令分派 -> 错误走 stderr 防污染 stdout）
//    -> WriteWindow / WindowValue（理解为什么不能把 Math.Cos 存进临时 double 变量）。
// ============================================================================
using System;
using System.IO;

// Compiled as x86 .NET Framework IL. The JIT lowers Math.Cos, Math.Sin and
// Math.Atan2 to x87 instructions. APx's x86 worksheet uses the same instruction path.
internal static class SequenceX87Worker
{
    // 功能：32 位常驻子进程入口。使用 64 KB BufferedStream 包装标准流以显著降低大量 double 逐项读写的系统调用开销。
    // 返回码契约：0 = 宿主正常关闭管道（EOF）；1 = 位数不符或发生协议/运行异常（诊断文本仅输出至 stderr）。
    private static int Main()
    {
        // 硬性架构断言：必须以 32 位 x86 进程运行，确保 .NET Framework JIT 生成 x87 浮点指令。
        if (Environment.Is64BitProcess) return 1;
        try
        {
            using (var input = new BinaryReader(new BufferedStream(Console.OpenStandardInput(), 65536)))
            using (var output = new BinaryWriter(new BufferedStream(Console.OpenStandardOutput(), 65536)))
            {
                // 常驻循环：每轮读取 [operation, length] 帧头；在帧边界遇到 EOF 代表主进程正常关闭，返回 0 退出。
                while (true)
                {
                    int operation;
                    try { operation = input.ReadInt32(); }
                    catch (EndOfStreamException) { return 0; }
                    int length = input.ReadInt32();
                    if (length <= 0) throw new InvalidDataException("Expected a positive length.");
                    switch (operation)
                    {
                        // 命令 1：按窗类型（1~3）生成 length 点未归一化余弦和窗系数。
                        case 1:
                            WriteWindow(length, input.ReadInt32(), output);
                            break;
                        // 命令 2：由单个复频格 (Im, Re) 与分数频格偏移计算帧起点正弦相位（rad）。
                        case 2:
                            if (length != 1) throw new InvalidDataException("Expected one phase result.");
                            output.Write(SequenceFrameworkToneMath.BinPhase(input.ReadDouble(), input.ReadDouble(), input.ReadDouble()));
                            break;
                        // 命令 3：按拟合基波 RMS、初相（rad）和帧内周期数，从时域样本就地扣除正弦并回传残差。
                        case 3:
                            double rms = input.ReadDouble(), phase = input.ReadDouble(), cycles = input.ReadDouble();
                            double[] samples = ReadVector(input, length);
                            SequenceFrameworkToneMath.SubtractSine(samples, rms, phase, cycles);
                            WriteVector(output, samples);
                            break;
                        // 命令 4：围绕基波分数频格对单边功率谱就地施加 6 阶残差陷波并回传功率数组。
                        case 4:
                            double fundamentalBin = input.ReadDouble();
                            double[] power = ReadVector(input, length);
                            SequenceFrameworkToneMath.ApplyResidualNotch(power, fundamentalBin);
                            WriteVector(output, power);
                            break;
                        default:
                            throw new InvalidDataException("Unknown x87 operation.");
                    }
                    // 每完成一条完整命令立刻冲刷 64 KB 输出缓冲，唤醒主进程的 ReadExactlyAsync。
                    output.Flush();
                }
            }
        }
        // 错误隔离原则：错误信息绝不能写入 stdout（二进制数值通道），必须写向 stderr 并返回非零码，
        // 触发主进程 SequenceWorkerChannel 立刻销毁异常通道。
        catch (Exception error)
        {
            Console.Error.WriteLine(error.Message);
            return 1;
        }
    }

    // 功能：生成周期型余弦和窗权重并顺序写入输出流（采样相位 phase = index · 2π/N - π ∈ [-π, π)）。
    // 窗编号约定：1 = Hann（2 项），2 = BlackmanHarris（3 项），3 = BlackmanHarris4（4 项）。
    private static void WriteWindow(int length, int kind, BinaryWriter output)
    {
        if (kind < 1 || kind > 3) throw new InvalidDataException("Unknown x87 window.");
        double step = 2 * Math.PI / length;
        for (int index = 0; index < length; index++)
        {
            double phase = index * step - Math.PI;
            output.Write(WindowValue(kind, phase));
        }
    }

    // Keep each transcendental result adjacent to its multiply. Storing it in
    // binary64 before multiplying discards the x87 register's extra precision.
    // 功能：在 x87 80 位寄存器栈上直接求余弦和窗单点权重（无量纲）。
    // 关键细节（初学者易踩坑）：
    //   切勿把 `Math.Cos(phase)` 提取到 `double c = Math.Cos(phase)` 局部变量！
    //   若存入 binary64 局部变量，x87 就会提前把 64 位有效数字截断成 53 位，破坏与原版 x86 工作表的末位对齐。
    private static double WindowValue(int kind, double phase)
    {
        switch (kind)
        {
            case 1: return 0.5 + Math.Cos(phase) * 0.5;
            case 2: return 0.42 + Math.Cos(phase) * 0.5 + Math.Cos(2 * phase) * 0.08;
            default: return 0.35875 + Math.Cos(phase) * 0.48829
                + Math.Cos(2 * phase) * 0.14128 + Math.Cos(3 * phase) * 0.01168;
        }
    }

    // 功能：从带缓冲二进制输入流逐个读取 length 个 double（小端序）。
    private static double[] ReadVector(BinaryReader input, int length)
    {
        var values = new double[length];
        for (int index = 0; index < length; index++) values[index] = input.ReadDouble();
        return values;
    }

    // 功能：将全部 double 按原顺序写入带缓冲二进制输出流（最终由外层循环统一 Flush）。
    private static void WriteVector(BinaryWriter output, double[] values)
    {
        foreach (double value in values) output.Write(value);
    }
}

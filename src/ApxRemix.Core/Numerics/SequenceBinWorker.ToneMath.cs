// ============================================================================
// 《模块导读》SequenceBinWorker.ToneMath.cs — 数值子进程单音运算操作码分派器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是独立数值子进程 SequenceBinWorker 的分部类，专门承接操作码 -6、-7、-8，
//      将二进制协议流解析为强类型参数后，委托给同进程内编译的 SequenceFrameworkToneMath 执行。
//    - 上游：SequenceBinWorker.Transforms.cs（TransformOperation 的 default 分支）
//            <- 主进程 Dsp/SequenceBinEstimator.ToneMath.cs。
//    - 下游：Numerics/SequenceFrameworkToneMath.cs（由当前 32 位 x86 或 64 位 x64 的
//            .NET Framework JIT 原生执行，自动匹配对应架构的 x87 / SSE2 浮点舍入行为）。
//
// 2. 协议速查（小端序二进制流，Flush 由外层 TransformOperation 统一执行）：
//    - opcode -6（BinPhase）：
//        请求：[Int32 -6][Int32 3][double Im][double Re][double fractionalBin]
//        应答：[double phase（rad）]
//    - opcode -7（SubtractSine）：
//        请求：[Int32 -7][Int32 N][double rms][double phase][double cycles][double[N] samples]
//        应答：[double[N] residualSamples]
//    - opcode -8（ApplyResidualNotch）：
//        请求：[Int32 -8][Int32 M][double fundamentalBin][double[M] power]
//        应答：[double[M] notchedPower]
//
// 3. 推荐阅读顺序：
//    本文件仅含单一分派方法 ToneMathOperation，对照 Dsp/SequenceBinEstimator.ToneMath.cs
//    和 Numerics/SequenceFrameworkToneMath.cs 一起看即可完整闭环。
// ============================================================================
using System.IO;

internal static partial class SequenceBinWorker
{
    // 功能：分派单音相位（-6）、时域正弦扣除（-7）与频域残差陷波（-8）三条操作码。
    // 注意：本方法写完应答数据后不单独调用 output.Flush()，由调用方 TransformOperation 统一冲刷管道。
    private static void ToneMathOperation(int operation, int length, BinaryReader input, BinaryWriter output)
    {
        switch (operation)
        {
            // 操作码 -6：输入为 3 个标量 (Im, Re, fractionalBin)，回传 1 个起始正弦相位 double（rad）。
            case -6:
                if (length != 3) throw new InvalidDataException("Expected complex bin and fractional bin");
                output.Write(SequenceFrameworkToneMath.BinPhase(input.ReadDouble(), input.ReadDouble(), input.ReadDouble()));
                break;
            // 操作码 -7：读取基波 RMS（linear）、初相（rad）、帧内周期数及 N 点时域样本，就地减正弦后回传 N 点残差。
            case -7:
                double rms = input.ReadDouble(), phase = input.ReadDouble(), cycles = input.ReadDouble();
                var samples = ReadVector(input, length);
                SequenceFrameworkToneMath.SubtractSine(samples, rms, phase, cycles);
                WriteVector(output, samples, length);
                break;
            // 操作码 -8：读取基波分数频格位置（bin）及单边功率谱（linear power），原地施加陷波后回传等长功率谱。
            case -8:
                double fundamentalBin = input.ReadDouble();
                var power = ReadVector(input, length);
                SequenceFrameworkToneMath.ApplyResidualNotch(power, fundamentalBin);
                WriteVector(output, power, length);
                break;
            default: throw new InvalidDataException("Unknown transform operation");
        }
    }
}

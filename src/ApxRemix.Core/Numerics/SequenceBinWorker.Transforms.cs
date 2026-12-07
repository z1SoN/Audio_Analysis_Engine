// ============================================================================
// 《模块导读》SequenceBinWorker.Transforms.cs — 数值子进程全量负操作码变换总调度台
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是独立数值子进程 SequenceBinWorker 的“操作码交换机”，负责解析所有负操作码
//      （-1 ~ -15）的二进制请求帧，调用 MKL DFTI/VML/BLAS 或共享算法内核完成计算并回传二进制结果。
//    - 上游：SequenceBinWorker.Main（检测到首字段 < 0 时调用 TransformOperation）。
//    - 下游：Intel MKL（ForwardReal / vdSqrt / vzMul / cblas_dscal）、SequenceResponseKernel.Design、
//            GenerateChirp（.Chirp.cs）、ToneMathOperation（.ToneMath.cs）。
//
// 2. 直观类比与协议总览（具象消退）：
//    - 可以把本文件看作“DSP 数值服务总控台”的指令手册——主进程把待算的窗、FFT、功率谱、扫频、
//      反卷积等重计算打包成带负编号的包裹投进管道，这里拆包、执行、封装回传：
//        *  -1 ：计算完整窗参数（直流校正、单音峰值校正、能量归一化窗序列、直流泄漏复模板）；
//        *  -2 ：MKL 实数正向 FFT（N 点实样本 -> N/2 + 1 个交错复频格）；
//        *  -3 ：交错复频谱 -> 功率谱 |X[k]|²（vzAbs 后逐点平方）；
//        *  -4 ：实数向量批量开方（vdSqrt）；
//        *  -5 ：生成原始未归一化时域窗序列；
//        * -6~-8：转交 ToneMathOperation（相位 / 正弦扣除 / 残差陷波）；
//        * -10 ：生成对数扫频 Chirp（GenerateChirp）；
//        * -11 ：频域反卷积求脉冲响应：IFFT(FFT(acquired) · inverse) / N；
//        * -12 ：频响均衡取模：|bins · multiplier|；
//        * -14 ：在自定义相位区间 [start, stop) 等间隔采样等波纹（Equiripple）窗；
//        * -15 ：设计 Chirp 反卷积逆滤波核与均衡校正谱（SequenceResponseKernel.Design）。
//
// 3. 初学者易错点：
//    - 不同操作码中，帧头的第 2 个字段 length 含义不同（有时是时域点数 N，有时是复频格数，
//      有时是交错 double 槽数 2M），且 MKL 的逆 FFT（DftiComputeBackward）默认不做 1/N 归一化，
//      必须在 -11 分支里显式调用 ScaleInverse(..., 1.0 / length, ...)！
//
// 4. 推荐阅读顺序：
//    先扫一遍 TransformOperation 的 switch 分支（建立操作码全景图），
//    再细看 WindowParameters（理解窗增益 CG / S2 与直流泄漏模板的精确公式）与 ForwardReal / I/O 辅助函数。
// ============================================================================
using System;
using System.IO;
using System.Numerics;
using System.Runtime.InteropServices;
using ApxRemix.Core.Dsp;

internal static partial class SequenceBinWorker
{
    // 补充 MKL P/Invoke：
    //   - vdSqrt：实数向量批量开方；
    //   - vzMul：交错复数向量逐元素复乘（用于频域反卷积与频率响应均衡）；
    //   - ScaleInverse（别名映射至 cblas_dscal）：给未归一化的 MKL 逆变换补乘 1/N。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern void vdSqrt(int count, double[] input, [Out] double[] output);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern void vzMul(int count, double[] a, double[] b, [Out] double[] output);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl, EntryPoint = "cblas_dscal")]
    private static extern void ScaleInverse(int count, double scale, [In, Out] double[] data, int stride);

    // 功能：从二进制输入流精确读取 length 个 double。
    // 防御边界：若底层管道短读（字节数不足），绝不把残缺数组交给 DSP 计算，立刻抛出 EndOfStreamException。
    private static double[] ReadVector(BinaryReader input, int length)
    {
        byte[] bytes = input.ReadBytes(checked(length * sizeof(double)));
        if (bytes.Length != length * sizeof(double)) throw new EndOfStreamException();
        var values = new double[length];
        Buffer.BlockCopy(bytes, 0, values, 0, bytes.Length);
        return values;
    }

    // 功能：将 values 的前 count 个 double 打包为原始字节块写入输出管道。
    // 注意必须显式传 count：例如 MKL 原地实 FFT 缓冲常比原始长度多出 2 个槽位（N+2），不能误写出多余槽位。
    private static void WriteVector(BinaryWriter output, double[] values, int count)
    {
        byte[] bytes = new byte[checked(count * sizeof(double))];
        Buffer.BlockCopy(values, 0, bytes, 0, bytes.Length);
        output.Write(bytes);
    }

    // 功能：调用 MKL DFTI 执行 N 点原地实数正向 FFT，返回交错单边复频谱 [Re0, Im0, ..., Re_{N/2}, Im_{N/2}]。
    // 数组长度变化：输入 N 个实样本，先扩容到 2 * (N/2 + 1) 个 double 以容纳 N/2 + 1 个复频格（未做 1/N 缩放）。
    private static double[] ForwardReal(double[] values)
    {
        int n = values.Length;
        Array.Resize(ref values, 2 * (n / 2 + 1));
        IntPtr plan;
        Check(DftiCreateDescriptor(out plan, 36, 33, 1, n));
        try
        {
            Check(DftiCommitDescriptor(plan));
            Check(DftiComputeForward(plan, values));
        }
        // 无论变换成功或异常，都确保释放非托管 DFTI 描述符，避免长驻子进程发生原生内存泄漏。
        finally { Check(DftiFreeDescriptor(ref plan)); }
        return values;
    }

    // 功能：从输入流读取 count 个交错复数（每项 2 个 double：先实部后虚部）并组装为 Complex[]。
    private static Complex[] ReadComplex(BinaryReader input, int count)
    {
        var raw = ReadVector(input, 2 * count);
        var values = new Complex[count];
        for (int k = 0; k < count; k++) values[k] = new Complex(raw[2*k],raw[2*k+1]);
        return values;
    }

    // 功能：将 Complex[] 拆回交错 double 数组（先实部后虚部）写入输出流，与 ReadComplex 严格对称。
    private static void WriteComplex(BinaryWriter output, Complex[] values)
    {
        var raw = new double[values.Length * 2];
        for (int k = 0; k < values.Length; k++)
        {
            raw[2*k] = values[k].Real;
            raw[2*k+1] = values[k].Imaginary;
        }
        WriteVector(output,raw,raw.Length);
    }

    // 功能：响应操作码 -1，一次性计算窗的能量归一化权重与直流/单音标定参数。
    // 物理量与数学公式（记原始窗为 w[0..N-1]，相干增益 CG = (1/N)Σw，噪声功率增益 S2 = (1/N)Σw²）：
    //   1. 能量归一化增益 gain = √(2 / (N · Σ w²)) = √(2 / (N² · S2))，使单边功率谱满足 Parseval 能量守恒；
    //   2. 直流校正系数 dcCorrection = 1 / (Σ w · gain) = 1 / (N · CG · gain)：
    //      将加窗 FFT 的 X[0] 乘以 dcCorrection 即可精确还原时域直流偏置；
    //   3. 单音幅值/RMS 校正系数 peakCorrection = √2 / (Σ w · gain)：
    //      用于从加窗单音主峰复幅值换算精确正弦幅值；
    //   4. 直流泄漏模板 dcShape[0..2*width-1]：全 1 信号加归一化窗后的低频主瓣复频谱再乘 dcCorrection，
    //      测量时直接用 X[k] -= X[0] · dcShape[k] 即可把直流泄漏从主瓣邻格干净扣掉。
    private static void WindowParameters(int n, string type, int width, BinaryWriter output)
    {
        double[] coefficients = GenerateWindow(n, type);
        double sum = 0;
        foreach (double w in coefficients) sum += w;
        double gain = Math.Sqrt(2 / (n * cblas_ddot(n, coefficients, 1, coefficients, 1)));
        double dcCorrection = 1 / (sum * gain);
        // 应答布局：[double dcCorrection][double peakCorrection][double[n] normalizedWindow][double[2*width] dcLeakageTemplate]
        output.Write(dcCorrection);
        output.Write(Math.Sqrt(2) / (sum * gain));
        for (int i = 0; i < n; i++) coefficients[i] *= gain;
        WriteVector(output, coefficients, n);
        // 全 1 直流信号加窗恰等于窗本身；对其进行正向实 FFT 并缩放前 width 个复频格（2*width 个 double）即得直流模板。
        var dcShape = ForwardReal(coefficients);
        for (int i = 0; i < 2 * width; i++) dcShape[i] *= dcCorrection;
        WriteVector(output, dcShape, 2 * width);
    }

    // 功能：所有负操作码（-1 ~ -15）的统一入口与应答冲刷点。
    private static void TransformOperation(int operation, BinaryReader input, BinaryWriter output)
    {
        int length = input.ReadInt32();
        switch (operation)
        {
            // -1：完整窗标定参数与直流模板（length = 帧长 N）。
            case -1:
                WindowParameters(length, input.ReadString(), input.ReadInt32(), output);
                break;
            // -2：实数正向 FFT（length = N；返回 2*(N/2 + 1) 个交错 double 复频谱）。
            case -2:
                var fft = ForwardReal(ReadVector(input, length));
                WriteVector(output, fft, fft.Length);
                break;
            // -3：复频谱转功率谱（length = 交错 double 槽数 2M；先 vzAbs 求线性模再平方，返回 M 个功率值）。
            case -3:
                var samples = ReadVector(input, length);
                var power = new double[length / 2];
                vzAbs(power.Length, samples, power);
                for (int k = 0; k < power.Length; k++) power[k] *= power[k];
                WriteVector(output, power, power.Length);
                break;
            // -4：实数向量批量开方（length = 元素数）；-5：原始未归一化时域窗（length = N）。
            case -4:
                var roots = new double[length];
                vdSqrt(length, ReadVector(input, length), roots);
                WriteVector(output, roots, length);
                break;
            case -5:
                var windowType = input.ReadString();
#if DESKTOP_WORKSHEET
                // 普通余弦窗无需 MKL；但 Dolph 窗内部使用 DFTI 逆变换，因此在这里按需锁死单线程 MKL。
                if (windowType == "Dolph150" || windowType == "Dolph200" || windowType == "Dolph250")
                    InitializeDesktopMkl();
#endif
                WriteVector(output, GenerateWindow(length, windowType), length);
                break;
            // -10：生成对数扫频激励信号（length = 扫频总样本点数）。
            case -10:
                GenerateChirp(length, input, output);
                break;
            // -11：频域反卷积求脉冲响应 h[n] = IFFT(FFT(y[n]) · H_inv[k]) / N（length = 时域采集块长 N）。
            // 物理意义：将采集到的被测件扫频响应 y[n] 转入频域，逐频格乘上参考逆滤波核 inverse，
            //           再做实逆 FFT 并除以 N，即可把漫长的扫频波形压缩成尖锐的时域脉冲响应（IR）！
            case -11:
                var acquired = ForwardReal(ReadVector(input,length));
                var inverse = ReadVector(input,acquired.Length);
                vzMul(acquired.Length / 2, acquired, inverse, acquired);
                IntPtr plan;
                Check(DftiCreateDescriptor(out plan, 36, 33, 1, length));
                try
                {
                    // MKL DFTI 逆变换默认不带 1/N 因子，必须显式调用 ScaleInverse 除以 N，最后仅回传前 N 点有效时域值。
                    Check(DftiCommitDescriptor(plan));
                    Check(DftiComputeBackward(plan, acquired));
                    ScaleInverse(length, 1.0 / length, acquired, 1);
                }
                finally { Check(DftiFreeDescriptor(ref plan)); }
                WriteVector(output,acquired,length);
                break;
            // -12：频响均衡并取线性幅值 |bins[k] · multiplier[k]|（length = 复频格数 M；返回 M 个线性幅值）。
            case -12:
                var bins = ReadVector(input,2 * length);
                var multiplier = ReadVector(input,2 * length);
                vzMul(length,bins,multiplier,bins);
                var magnitude = new double[length];
                vzAbs(length,bins,magnitude);
                WriteVector(output,magnitude,length);
                break;
            // -14：在自定义相位范围 [start, stop)（单位：rad）按等角步长采样等波纹（Equiripple）窗（不含右端点）。
            // 常用于非对称或截断加窗（如声学脉冲响应的左右独立时间窗）。
            case -14:
                double start = input.ReadDouble(), stop = input.ReadDouble();
                double step = (stop - start) / length;
                var taper = new double[length];
                for (int i = 0; i < length; i++) taper[i] = i * step + start;
                for (int i = 0; i < length; i++) taper[i] = Coefficient("Equiripple",taper[i]);
                WriteVector(output,taper,length);
                break;
            // -15：反卷积核与频响均衡谱设计（length = 原始反卷积 FFT 长度 N）。
            // 输入两段 N/2+1 点复半谱（referenceFft 与 driveFft），经共享内核 SequenceResponseKernel.Design
            // 计算后依次写回 inverse（N/2+1 点）与 equalizer（(N/2+1)/2 + 1 点）。
            case -15:
                double fs = input.ReadDouble(), firstHz = input.ReadDouble(), lastHz = input.ReadDouble();
                bool digital = input.ReadBoolean();
                int count = length / 2 + 1;
                Complex[] kernel, equalizer;
                SequenceResponseKernel.Design(length,fs,firstHz,lastHz,digital,ReadComplex(input,count),
                    ReadComplex(input,count),out kernel,out equalizer);
                WriteComplex(output,kernel);
                WriteComplex(output,equalizer);
                break;
            // 其余操作码（-6 / -7 / -8）交给单音数学分派器；全部写出完成后统一 Flush 管道。
            default: ToneMathOperation(operation, length, input, output); break;
        }
        output.Flush();
    }
}

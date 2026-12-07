// ============================================================================
// 《模块导读》SequenceBinWorker.Chirp.cs — MKL 向量化对数扫频（Log Chirp）生成器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件是独立数值子进程 SequenceBinWorker 的分部类，负责响应操作码 -10，
//      在目标架构（32/64 位）的 Intel MKL 向量数学库（VML/BLAS）上生成精确的对数扫频激励信号。
//    - 上游：SequenceBinWorker.Transforms.cs（操作码 -10） <- 主进程连续扫频（Continuous Sweep /
//            Acoustic Response）测量激励合成器。
//    - 下游：输出长度为 length 的单位峰值（±1.0）对数扫频时域序列，供回放及后续反卷积使用。
//
// 2. 直观类比与核心数学模型（Farina 指数/对数扫频公式）：
//    - 对数扫频听起来是一道“每秒升高相同八度音程”的平滑哨声（如 20 Hz -> 20 kHz）：
//      它的瞬时频率随时间呈指数增长：
//        f(t) = f1 · (f3 / f1)^{t / t3}   （单位：Hz，其中 t=0 时频率为 f1，t=t3 时频率为 f3）
//    - 对瞬时角频率 2π·f(t) 积分即可得到瞬时相位（单位：rad）：
//        φ(t) = 2π · [f1 · t3 / ln(f3 / f1)] · [(f3 / f1)^{t / t3} - 1] + φ0
//      其中初相偏移 φ0 使 t = t0（左侧渐入起点，通常 t0 < 0）处恰好满足 φ(t0) = 0，
//      保证波形从零点平滑起振，避免起播瞬间的咔哒声（Click）。
//    - 两端渐入/渐出包络：在 [t0, 0] 与 [t2, signalEndTime] 上施加平方升余弦窗
//      w(θ) = ((1 + cos θ) / 2)²（即 Hann² 窗），进一步抑制端点频谱涟漪。
//
// 3. 为什么要调用这么多零碎的 MKL vdLinearFrac / cblas_dscal 而不是直接写一个 for 循环？
//    - MKL 的 VML 向量函数（vdPow、vdSin、vdCos、vdLinearFrac 等）在内部 SIMD 向量化实现上
//      有特定的分段逼近与舍入点。保持与原版一致的分步向量流水线顺序，能让生成的每一颗扫频采样
//      点在末位精度上与原版 MKL 链路严格对齐。
//
// 4. 推荐阅读顺序：
//    GenerateChirp（读取扫频时间/频率端点 -> 生成载波 -> 施加左右端包络）
//    -> ChirpCarrier & ChirpInitialPhase（指数积分相位与 MKL 向量正弦流水线）
//    -> ApplyChirpTaper（Hann² 渐入/渐出包络）。
// ============================================================================
using System;
using System.IO;
using System.Runtime.InteropServices;

internal static partial class SequenceBinWorker
{
    // Intel MKL VML / BLAS 向量运算 P/Invoke：
    // vdLinearFrac 计算逐元素有理线性变换 y[i] = (scaleA·a[i] + shiftA) / (scaleB·b[i] + shiftB)；
    // 当 scaleB = 0, shiftB = 1 时即退化为纯仿射变换 y[i] = scaleA·a[i] + shiftA（用于向量整体加偏移或填充常量）。
    // unsafe 指针重载允许对托管数组中间切片（经 fixed 固定后）零拷贝原地运算。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int vdLinearFrac(int count, double[] a, double[] b, double scaleA, double shiftA, double scaleB, double shiftB, double[] result);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static unsafe extern int vdLinearFrac(int count, double* a, double* b, double scaleA, double shiftA, double scaleB, double shiftB, double* result);
    // 向量逐点幂（vdPow）、正弦（vdSin）、余弦（vdCos）、平方（vdSqr）；后三者用于生成正弦载波与两端 Hann² 包络。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int vdPow(int count, double[] a, double[] b, double[] result);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int vdSin(int count, double[] a, double[] result);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int vdCos(int count, double[] a, double[] result);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int vdSqr(int count, double[] a, double[] result);
    // vdMul 为向量逐元素相乘，cblas_dscal 为向量整体乘标量常数 alpha。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static unsafe extern int vdMul(int count, double* a, double* b, double* result);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern void cblas_dscal(int count, double alpha, double[] vector, int increment);

    // 功能：响应操作码 -10，生成完整对数扫频激励并写回管道。
    // 协议输入参数（按读取顺序）与物理量：
    //   - t0（s）：扫频起始物理时间（含左侧渐入段，通常 t0 ≤ 0，t = 0 为有效起始频 f1 时刻）；
    //   - t3（s）：名义扫频总时长（从 f1 扫至 f3 的时间跨度）；
    //   - f1, f2, f3（Hz）：有效起始频率、右侧渐出起点频率、终止频率；
    //   - step（s）：采样间隔 Δt = 1 / Fs；
    //   - signalEndTime（s）：信号物理结束时刻；
    //   - hasExplicitT2（bool）及可选 t2（s）：是否显式给出右侧渐出起点时间；否则按对数律反推 t2 = t3·ln(f2/f1)/ln(f3/f1)。
    private static void GenerateChirp(int length, BinaryReader input, BinaryWriter output)
    {
        double t0 = input.ReadDouble(), t3 = input.ReadDouble();
        double f1 = input.ReadDouble(), f2 = input.ReadDouble(), f3 = input.ReadDouble();
        double step = input.ReadDouble();
        double signalEndTime = input.ReadDouble();
        // 有显式右侧渐弱起点就采用它，否则由 f2 在对数扫频中的位置反推出对应的物理时刻 t2（s）。
        double t2 = input.ReadBoolean() ? input.ReadDouble() : t3 / Math.Log(f3 / f1) * Math.Log(f2 / f1);
        var times = new double[length];
        for (int i = 0; i < length; i++) times[i] = t0 + i * step;

        double[] signal = ChirpCarrier(t0, t3, f1, f3, times);
        // 换算左侧渐入段 [t0, 0] 与右侧渐出段 [t2, signalEndTime] 的样本点数，
        // 注意左右两端传给 ApplyChirpTaper 的 (from, to) 方向相反：
        //   - 左端 (from=0.0, to=t0)：t=t0 时 θ=π -> cos=-1 -> w=0，t=0 时 θ=0 -> cos=1 -> w=1（渐入）；
        //   - 右端 (from=rightStart, to=signalEndTime)：t=rightStart 时 θ=0 -> w=1，t=end 时 θ=π -> w=0（渐出）。
        int left = (int)Math.Floor((0.0 - t0) / step);
        if (left > 0) ApplyChirpTaper(times, signal, 0, left, 0.0, t0);
        double rightStart = signalEndTime - (signalEndTime - t2);
        int right = (int)Math.Floor((signalEndTime - rightStart) / step);
        if (right > 0) ApplyChirpTaper(times, signal, length - right, right, rightStart, signalEndTime);
        WriteVector(output, signal, length);
    }

    // 功能：生成未加两端包络的纯对数扫频正弦载波 sin(φ(t))（单位峰值 ±1.0）。
    // 数学公式：
    //   ratio  = f3 / f1
    //   basis  = ratio^(1 / t3)              （每秒频率倍增底数）
    //   factor = 2π · f1 · t3 / ln(ratio)    （积分相位缩放系数，rad）
    //   φ(t)   = factor · (basis^t - 1) + 2π · ChirpInitialPhase(...)
    //   x(t)   = sin(φ(t))
    private static double[] ChirpCarrier(double t0, double t3, double f1, double f3, double[] times)
    {
        // ratio 是首尾频率比，basis 是一秒的频率倍率；factor 把积分换算成弧度。
        double ratio = f3 / f1;
        double factor = Math.PI * 2.0 * f1 * t3 / Math.Log(ratio);
        double basis = Math.Pow(ratio, 1.0 / t3);
        double initial = Math.PI * 2.0 * ChirpInitialPhase(t0, t3, f1, f3);
        int n = times.Length;
        var signal = new double[n];
        var phaseTimes = (double[])times.Clone();

        // Reproduce the original vector stages with the same MKL. Keep the affine stages separate so each output rounds at the same point.
        // 严格分步执行 MKL 向量流水线：
        //   1. signal 填充常量 basis；
        //   2. phaseTimes 经恒等线性变换对齐；
        //   3. signal = basis ^ phaseTimes（vdPow）；
        //   4. signal = signal - 1（vdLinearFrac）；
        //   5. signal = signal * factor（cblas_dscal）；
        //   6. signal = signal + initial（vdLinearFrac）；
        //   7. signal = sin(signal)（vdSin）。
        vdLinearFrac(n, signal, signal, 1, basis, 0, 1, signal);
        vdLinearFrac(n, phaseTimes, phaseTimes, 1, 0, 0, 1, phaseTimes);
        vdPow(n, signal, phaseTimes, signal);
        vdLinearFrac(n, signal, signal, 1, -1, 0, 1, signal);
        cblas_dscal(n, factor, signal, 1);
        vdLinearFrac(n, signal, signal, 1, initial, 0, 1, signal);
        vdSin(n, signal, signal);
        return signal;
    }

    // 功能：计算零初相补偿周期数（单位：cycles，调用方再乘 2π 转为 rad）。
    // 目的：因为从物理时刻 t = t0 开始采样，直接套积分公式在 t = t0 处的相位并非 0；
    //       加上本补偿后恰好满足 φ(t0) = 0，确保首样本从 0 电平无跳变起步。
    private static double ChirpInitialPhase(double t0, double t3, double f1, double f3)
    {
        double ratio = f3 / f1;
        return f1 * t3 / Math.Log(ratio) * (1.0 - Math.Pow(ratio, t0 / t3));
    }

    // 功能：对 signal[start .. start + count - 1] 施加平方升余弦（Hann²）渐入/渐出包络。
    // 数学公式：
    //   θ(t) = π · (t - from) / (to - from) ∈ [0, π]
    //   w(t) = ((1 + cos θ(t)) / 2)² ∈ [0, 1]
    //   signal[i] *= w(t_i)
    // 安全细节：使用 fixed 固定托管数组内存地址，防止 GC 在原生 MKL 指针运算期间移动数组。
    private static unsafe void ApplyChirpTaper(double[] times, double[] signal, int start, int count, double from, double to)
    {
        var weights = new double[count];
        fixed (double* t = &times[start], values = &signal[start], w = weights)
        {
            // 依次做：t - from -> ×π -> /(to - from) -> cos -> 0.5·cos + 0.5 -> 平方 -> 逐点乘入载波。
            vdLinearFrac(count, t, t, 1, 0 - from, 0, 1, w);
            cblas_dscal(count, Math.PI, weights, 1);
            cblas_dscal(count, 1.0 / (to - from), weights, 1);
            vdCos(count, weights, weights);
            vdLinearFrac(count, weights, weights, 0.5, 0.5, 0, 1, weights);
            vdSqr(count, weights, weights);
            vdMul(count, values, w, values);
        }
    }
}

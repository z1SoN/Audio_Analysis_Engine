// ============================================================================
// 《模块导读》SequenceBinWorker.cs — 独立 .NET Framework 4.x MKL 数值子进程主入口
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件及同目录下 3 个 partial 文件（.Transforms.cs、.Chirp.cs、.ToneMath.cs）
//      与 SequenceFrameworkToneMath.cs、SequenceResponseKernel.cs 一起，由
//      .NET Framework v4.0.30319 的 csc.exe 独立编译为两个外部可执行文件：
//        * SequenceBinWorker.exe     （32 位 x86，载入 32 位 mkl_rt.dll，供普通/便携工作表使用）
//        * SequenceDesktopWorker.exe （64 位 x64，开启 #define DESKTOP_WORKSHEET，载入 64 位
//                                     mkl_rt.dll 并锁死单线程 MKL_Set_Num_Threads(1)，供桌面工作表使用）
//    - 上游：主进程（64 位 .NET 8）通过 SequenceWorkerChannel 经标准输入/输出匿名管道发送二进制帧。
//    - 下游：Intel Math Kernel Library（mkl_rt.dll：BLAS cblas_ddot、DFTI 实数 FFT、VML vzAbs 等）。
//
// 2. 直观类比与核心原理（为什么需要独立子进程？）：
//    - 把本进程看作主程序旁边的“恒温高精度实验室”：
//      (1) 32 位 vs 64 位原生库隔离：64 位 .NET 8 主进程不能同进程加载 32 位 mkl_rt.dll；
//      (2) 浮点舍入语义隔离：32 位 .NET Framework JIT 使用 80 位 x87 栈，本进程原生跑在对应
//          位数的 CLR 与 MKL 上，无需软件模拟即可复现每一位的运算与舍入。
//    - 进程启动后进入无限循环（Main）：每次先读一个 Int32 字段 n：
//        * n >= 0：代表“基频频格重心估计（Estimate）”命令，n 即时域 PCM 采样点数 N；
//        * n < 0 ：代表负操作码（-1 ~ -15），转交给 TransformOperation(...) 分派窗参数、FFT、
//                  功率谱、开方、对数扫频 Chirp、反卷积核设计、相位/正弦扣除/残差陷波等运算；
//        * 遇到 EOF（主进程关闭管道）：安静退出。
//
// 3. 推荐阅读顺序：
//    Main（常驻管道循环与协议入口）
//    -> GenerateWindow / Coefficient / GenerateDolphWindow（8 种常用测量窗的精确构造）
//    -> Estimate（加窗 -> 能量归一化 -> MKL 实 FFT -> 直流主瓣扣除 -> 功率重心基频估计）。
// ============================================================================
// 此进程仅做数值计算。它与 AP 的对照进程分开编译，按工作表所在进程的位数载入通用 Intel MKL。
using System;
using System.IO;
using System.Runtime.InteropServices;

internal static partial class SequenceBinWorker
{
    // 以下 P/Invoke 导入由所选架构（32 位或 64 位）的 mkl_rt.dll 实际执行，托管代码只负责内存布局与调用顺序。
    // cblas_ddot(n, w, 1, w, 1) 计算窗序列与自身的点积 Σ w[i]^2，用于窗噪声功率增益 S2 = (1/N) Σ w[i]^2 的能量归一化。
    private const string Mkl = "mkl_rt.dll";
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern double cblas_ddot(int n, double[] x, int incX, double[] y, int incY);
    // Intel MKL DFTI 生命周期标准四步：CreateDescriptor -> CommitDescriptor -> ComputeForward/Backward -> FreeDescriptor。
    // 本文件统一使用参数 precision=36 (DFTI_DOUBLE), domain=33 (DFTI_REAL), dimension=1。
    // 注意：实数原地正向 FFT 的输出为交错单边复谱 [Re0, Im0, Re1, Im1, ..., Re_{N/2}, Im_{N/2}]，
    // 缓冲长度至少需要 2 * (N/2 + 1)（偶数 N 即 N + 2）个 double。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int DftiCreateDescriptor(out IntPtr descriptor, int precision, int domain, int dimension, int n);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int DftiCommitDescriptor(IntPtr descriptor);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int DftiComputeForward(IntPtr descriptor, [In, Out] double[] buffer);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int DftiComputeBackward(IntPtr descriptor, [In, Out] double[] buffer);
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern int DftiFreeDescriptor(ref IntPtr descriptor);
    // vzAbs 对 count 个交错复数（每项占 2 个 double）批量求复模 |z| = √(Re² + Im²)，
    // 输出为线性幅值，若要功率谱还需逐项平方。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern void vzAbs(int count, double[] complex, [Out] double[] magnitude);

    // MKL DFTI 状态码检查：0 表示成功，非零立刻抛异常终止本次错误帧，避免垃圾数据被当作有效测量值回传。
    private static void Check(int status)
    {
        if (status != 0) throw new InvalidOperationException("DFTI status " + status);
    }

    // 功能：给定对称角相位 phase ∈ [-π, π)（单位：rad），计算单点未归一化时域窗权重 w(phase)（无量纲）。
    // 数学形式：
    //   - Rectangular：恒为 1（主瓣最窄但旁瓣仅 -13 dB）；
    //   - Hann / BlackmanHarris(3项) / BlackmanHarris4(4项)：标准余弦和窗 Σ a_m · cos(m·phase)；
    //   - FlatTop / Equiripple：把 cos(m·phase) 切比雪夫展开成关于 c = cos(phase) 的多项式，
    //     仅调用一次 Math.Cos(phase) 再按 Horner 嵌套求值（FlatTop 主瓣平顶，专为单音幅值精度优化）。
    // 浮点考古细节：
    //   Hann / BlackmanHarris 分支特意不把 Math.Cos(phase) 存入局部 double 变量，
    //   在 32 位 x86 JIT 下这会让 cos 的 64 位有效精度结果留在 x87 栈上直接乘权重系数，避免提前 53 位截断。
    private static double Coefficient(string window, double phase)
    {
        switch (window)
        {
            case "Rectangular": return 1;
            // 在 x86 中先将 cos 存入一个 double，再重新载入，会舍掉寄存器的额外有效位。
            case "Hann": return 0.5 + Math.Cos(phase)*0.5;
            case "BlackmanHarris": return 0.42 + Math.Cos(phase)*0.5 + Math.Cos(2*phase)*0.08;
            case "BlackmanHarris4": return 0.35875 + Math.Cos(phase)*0.48829 + Math.Cos(2*phase)*0.14128 + Math.Cos(3*phase)*0.01168;
            // FlatTop 和等波纹（Equiripple）将多倍角余弦等价化为 cos(phase) 的多项式，一次求余弦即可算完全部系数。
            case "FlatTop":
                double c=Math.Cos(phase);
                return -0.05828331947022 + c*(0.15550277475633 + c*(0.49819630174675 +
                    c*(0.34465939386184 + c*0.05990373024506)));
            case "Equiripple":
                double u=Math.Cos(phase);
                return 0.06372625603133489 + u*(0.23940452419651895 + u*(0.35000203221155923 +
                    u*(0.24817008904762164 + u*(0.08582735035413477 + u*(0.01242535720360149 + u*0.0004443909552289012)))));
            default: throw new InvalidDataException("Unknown window");
        }
    }

    // 功能：生成长度为 length 的未归一化周期型（periodic）时域窗数组 w[0..N-1]。
    // 相位采样公式：phase_i = i · (2π / N) - π，i = 0..N-1（左闭右开，满足周期 FFT 的平移对称性）。
    // Dolph150 / 200 / 250 属于频域等波纹旁瓣衰减（150/200/250 dB）的 Dolph-Chebyshev 窗，转专用路径生成。
    private static double[] GenerateWindow(int length, string window)
    {
        switch (window)
        {
            case "Dolph150": return GenerateDolphWindow(length, 150.0);
            case "Dolph200": return GenerateDolphWindow(length, 200.0);
            case "Dolph250": return GenerateDolphWindow(length, 250.0);
        }
        var taper = new double[length];
        double step = 2 * Math.PI / length;
        for (int i = 0; i < length; i++) taper[i] = Coefficient(window, i * step - Math.PI);
        return taper;
    }

    // 功能：构造指定旁瓣衰减 attenuation（单位：dB，如 150/200/250 dB）的 Dolph-Chebyshev 时域窗。
    // 数学原理：
    //   1. 切比雪夫多项式 T_M(x) 在 |x| ≤ 1 上等幅振荡（构成 -attenuation dB 的等高旁瓣），
    //      在 |x| > 1 上按 cosh(M·arccosh(x)) 急剧上升（构成极窄主瓣），其中阶数 M = length - 1，
    //      拉伸因子 β = cosh(arccosh(10^{attenuation/20}) / M)；
    //   2. 在频域采样 W[k] = (-1)^k · T_M(β·cos(πk/M))，其中交替符号 (-1)^k 施加半帧线性相移，
    //      令逆 FFT 后的时域窗峰值居中于帧中央而非两端；
    //   3. 交由 MKL 执行 M 点实逆 FFT 回到时域，将首项折半并镜像复制到末项，构成对称的 length 点窗；
    //   4. 超过设计上限 gridLimit = 312000 时，先构造 312000 点基准窗，再对内部点线性插值、端点按长度比缩放。
    private static double[] GenerateDolphWindow(int length, double attenuation)
    {
        // Chebyshev 频域多项式的逆变换生成 Dolph 窗。超过基准频格后在两端点之间作线性插值。
        const int gridLimit = 312000;
        if (length > gridLimit)
        {
            double[] grid = GenerateDolphWindow(gridLimit, attenuation);
            var expanded = new double[length];
            for (int i = 1; i < length - 1; i++)
            // 用目标点位置映回设计网格，整数位置直接取值，其余在两邻点间线性插值，两端另按长度比缩放。
            {
                double position = ((gridLimit - 3.0) * i + length - gridLimit) / (length - 3.0);
                int lower = (int)Math.Floor(position);
                expanded[i] = position == lower ? grid[lower] :
                    (position - lower) * grid[lower + 1] + (lower + 1 - position) * grid[lower];
            }
            expanded[0] = expanded[length - 1] = grid[0] * length / gridLimit;
            return expanded;
        }

        // 将 dB 衰减恢复为线性幅值比 10^(A/20)，求切比雪夫缩放参数 β；
        // x = β·cos(kπ/M) > 1 落在主瓣双曲区（用 cosh），|x| ≤ 1 落在旁瓣等波纹区（用 cos）。
        int order = length - 1;
        double beta = Math.Cosh(InverseCosh(Math.Pow(10.0, attenuation / 20.0)) / order);
        int lastHyperbolicBin = (int)Math.Floor(order / Math.PI * Math.Acos(1.0 / beta));
        double step = Math.PI / order;
        var response = new double[2 * (1 + order / 2)];
        double sign = 1.0;
        // 每格交替变号相当于给频谱叠加 e^{-jπk} 线性相位，使逆变换后的时域窗峰值居中。
        for (int k = 0; k <= order / 2; k++)
        {
            double x = beta * Math.Cos(step * k);
            response[2 * k] = sign * (k <= lastHyperbolicBin ? Math.Cosh(order * InverseCosh(x)) : Math.Cos(order * Math.Acos(x)));
            sign = -sign;
        }
        // 交由 MKL 实逆变换（DFTI_DOUBLE=36, DFTI_REAL=33）回到时间域；
        // 释放描述符后折半首端权重并复制到末端，凑齐 length 个对称时域窗样本。
        IntPtr plan;
        Check(DftiCreateDescriptor(out plan, 36, 33, 1, order));
        try
        {
            Check(DftiCommitDescriptor(plan));
            Check(DftiComputeBackward(plan, response));
        }
        finally { Check(DftiFreeDescriptor(ref plan)); }
        response[0] *= 0.5;
        response[order] = response[0];
        if (response.Length != length) Array.Resize(ref response, length);
        return response;
    }

    // 功能：求反双曲余弦 arccosh(x) = ln(x + √(x² - 1))（适用前提 x ≥ 1），.NET Framework 4.x 无内置 Math.Acosh。
    private static double InverseCosh(double x)
    {
        return Math.Log(x + Math.Sqrt(x * x - 1.0));
    }

    // 功能：对单帧原始时域 PCM 执行“加窗 -> 实 FFT -> 直流主瓣扣除 -> 功率谱 -> 峰位与功率重心估频”。
    // 参数与物理量：
    //   - pcm：长度为 N 的原始时域采样（linear peak，满幅 ±1.0）；
    //   - window：窗名称（如 "Hann"、"BlackmanHarris4"、"Dolph200" 等）；
    //   - count：参与搜索的有效单边频格数（≤ N/2 + 1）；
    //   - width：窗主瓣半宽（单位：bin），同时决定直流泄漏扣除范围与峰值重心累加半径；
    //   - hint：外部指定的中心峰格提示（bin）；< 0 表示自动扫描 [0..count-1] 找功率最大格；
    //   - 输出写回管道：[Int32 peak（整数峰格号）][double centroid（功率加权分数频格，乘 Δf = Fs/N 即为估计频率 Hz）]。
    private static void Estimate(double[] pcm, string window, int count, int width, int hint, BinaryWriter output)
    {
        int n = pcm.Length;
        // 第 1 步：生成窗并计算能量归一化增益 gain = √(2 / (N · Σ w[i]²)) = √(2 / (N² · S2))。
        // 这样加窗后做未缩放 FFT 再取模平方，单边频谱的功率和恰好满足 Parseval 能量守恒（正弦 RMS² = 总单边功率）。
        var taper = GenerateWindow(n, window);
        double sum = 0;
        for (int i = 0; i < n; i++) sum += taper[i];
        // 顺序细节：先标定窗再变换。理论上把 gain 移到 FFT 之后重心相同，但浮点舍入会改变每格末位。
        double gain = Math.Sqrt(2/(n*cblas_ddot(n,taper,1,taper,1)));
        var signal = new double[n+2];
        var dcShape = new double[n+2];
        for (int i=0; i<n; i++)
        {
            dcShape[i] = taper[i]*gain;
            signal[i] = dcShape[i]*pcm[i];
        }
        // 第 2 步：复用同一实 FFT 计划，分别对直流模板（全 1 信号加窗 = dcShape）与加窗信号做正向变换。
        IntPtr plan;
        Check(DftiCreateDescriptor(out plan, 36, 33, 1, n)); // DFTI_DOUBLE=36, DFTI_REAL=33
        try
        {
            Check(DftiCommitDescriptor(plan));
            Check(DftiComputeForward(plan,dcShape));
            Check(DftiComputeForward(plan,signal));
        }
        finally { Check(DftiFreeDescriptor(ref plan)); }
        // 第 3 步：直流主瓣泄漏扣除。
        // 信号中的直流偏置 DC 乘以窗后，能量不仅落在 k=0，还会泄漏进低频主瓣邻格 1..width-1。
        // 已知 dcBin = X[0] = DC · Σ(w[i]·gain)，故按比例 dcBin / (sum·gain) 扣除模板复频谱 dcShape，
        // 仅清理主瓣以内，保持主瓣以外高频格的原始舍入不被扰动。
        double dcBin = signal[0], inverseDc = 1/(sum*gain);
        signal[0] = 0;
        for (int i=1;i<2*Math.Min(width,n/2+1);i++)
            signal[i] -= dcBin*(dcShape[i]*inverseDc);
        // 第 4 步：单边功率谱计算。先 vzAbs 求模再平方得 P[k] = |X[k]|²；
        // 因为单边谱能量增益里隐含了正负频率合并的 ×2，而直流 (k=0) 和奈奎斯特 (k=N/2) 没有共轭镜像，故各折半 (×0.5)。
        var power = new double[count];
        vzAbs(count,signal,power);
        for (int i=0;i<count;i++) power[i] *= power[i];
        power[0] *= 0.5;
        if (count==n/2+1) power[count-1] *= 0.5;
        // 第 5 步：寻找峰格（或采用调用方提示 hint），围绕 peak 在对称半径 radius 内算功率重心：
        //   centroid = (Σ k · P[k]) / (Σ P[k]) （单位：bin，乘以 Δf = Fs / N 即得估计基频 Hz）。
        int peak = hint;
        if (peak<0)
        {
            peak=0;
            for (int k=1;k<count;k++) if (power[k]>power[peak]) peak=k;
        }
        // 若 peak 靠近 0 或 count-1 边界，必须对称缩窄半径，防止左右不对称引入系统性重心偏移！
        int radius = Math.Min(width, Math.Min(peak,count-1-peak));
        double mass=0, moment=0;
        for (int k=peak-radius;k<=peak+radius;k++)
        {
            mass += power[k];
            moment += power[k]*k;
        }
        // 应答先写 Int32 整数峰格再写 double 分数重心，并立即 Flush 唤醒主进程读取。
        output.Write(peak);
        output.Write(moment/mass);
        output.Flush();
    }

#if DESKTOP_WORKSHEET
    // 桌面 64 位版本（SequenceDesktopWorker.exe）专属初始化：
    // 强制把 MKL 线程数锁为 1，消除多线程并行归约次序波动带来的非确定性 1 ULP 差异。
    // 状态字段 desktopMklInitialized 跨帧保持，整个子进程生命周期仅执行一次。
    [DllImport(Mkl, CallingConvention = CallingConvention.Cdecl)]
    private static extern void MKL_Set_Num_Threads(int count);
    private static bool desktopMklInitialized;

    private static void InitializeDesktopMkl()
    {
        if (desktopMklInitialized) return;
        MKL_Set_Num_Threads(1);
        desktopMklInitialized = true;
    }
#endif
    // 功能：常驻子进程主循环。持续从标准输入读取二进制命令帧、执行计算并将结果写回标准输出。
    // 性能细节：操作码 -5（普通余弦窗的纯标量生成）不需要触碰 MKL，因此桌面版避开提前加载 MKL，
    //          直到首条真正需要 MKL 的命令到达时再调用 InitializeDesktopMkl()。
    public static void Main()
    {
        using (var input=new BinaryReader(Console.OpenStandardInput()))
        using (var output=new BinaryWriter(Console.OpenStandardOutput()))
        {
            while (true)
            {
                // 帧头约定：读取首 4 字节 Int32。
                //   - EOF：主进程正常关闭管道，子进程优雅退出；
                //   - n < 0：操作码，转入 TransformOperation(...) 处理（见 .Transforms.cs / .Chirp.cs / .ToneMath.cs）；
                //   - n >= 0：直接走基频重心估计 Estimate(...)，n 即本帧时域 PCM 采样点数 N。
                int n;
                try { n=input.ReadInt32(); } catch (EndOfStreamException) { return; }
#if DESKTOP_WORKSHEET
                if (n != -5) InitializeDesktopMkl();
#endif
                if (n < 0)
                {
                    TransformOperation(n, input, output);
                    continue;
                }
                // 按约定顺序读取窗型、频带点数、主瓣半宽、峰位提示与原始 PCM 字节块；
                // 若读取字节数不足，说明管道异常截断，立即抛出 EndOfStreamException 中止进程。
                string window=input.ReadString();
                int count=input.ReadInt32(), width=input.ReadInt32(), hint=input.ReadInt32();
                var pcm=new double[n];
                byte[] bytes=input.ReadBytes(checked(n*sizeof(double)));
                if (bytes.Length!=n*sizeof(double)) throw new EndOfStreamException();
                Buffer.BlockCopy(bytes,0,pcm,0,bytes.Length);
                Estimate(pcm,window,count,width,hint,output);
            }
        }
    }
}

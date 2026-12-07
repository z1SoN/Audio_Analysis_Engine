// ============================================================================
// 《模块导读》ChirpResultMath.cs —— 对数扫频（Farina 法）结果解析数学内核
// ============================================================================
// 【在内核中的定位】
// - 上游：ContinuousSweepAnalyzer.AnalyzeDeconvolution 完成频域反卷积、得到居中脉冲
//   响应 centeredIr 与线性频谱 linearSpec 后，将全部精密后处理交由本模块完成；
//   ChirpCrosstalk 也会调用本模块的 FitPolynomial5 扣除串扰切片基底。
// - 下游：输出子采样传播延迟（ms）、展开/超额/相对相位曲线（deg）、归一化互相关曲线、
//   精确代数群延迟（ms），以及 H2、H3、THD 与 H2..H20 各次谐波产物电平谱（dBFS）。
// - 解决的核心问题：一次几秒钟的连续指数扫频（Log Chirp）经过反卷积后，为什么能同时
//   解出线性系统频响、子采样延迟、群延迟与 2..20 次全部谐波失真？本模块实现了支撑这一
//   奇迹的全部核心数学工具。
//
// 【直观类比 -> 数学模型（Farina 指数扫频谐波自动分离定理）】
// 想象一个按指数律加速吹响的哨子：瞬时频率 f(t) = f_1 · e^{t / L}，其中时间常数
//     L = T / ln(f_end / f_1)  （单位：秒/奈培，Neper = e 倍频程）
// 设被测非线性系统产生第 k 次谐波（k = 2, 3, ..., 20）：在时刻 t，激励发出的频率是 f(t)，
// 而系统产生的第 k 次谐波瞬时频率为 k · f(t)。
// 关键奇迹来了！由于是指数函数，乘以常数 k 等价于在时间轴上平移一个常数 Δt_k：
//     k · f(t) = k · f_1 · e^{t / L} = f_1 · e^{(t + L · ln k) / L} = f(t + L · ln k)
// 也就是说：在任意时刻 t，第 k 次谐波的频率，正好等于原始扫频在 **未来 Δt_k = L · ln(k) 秒**
// 之后才会扫到的频率！
// 因此，当我们用原始扫频的逆滤波器 X^{-1}(ω) 对整段录音做反卷积时：
//   - 线性基波（k = 1，ln 1 = 0）精准压缩在脉冲响应的主峰位置 t = 0（居中缓冲的 half 处）；
//   - 第 k 次谐波被逆滤波器“提前压缩”，整整齐齐地落在主峰**左侧（负时间轴）**提前
//     Δt_k = L · ln(k) 秒的位置（例如 k=2 在 -0.693·L 处，k=3 在 -1.099·L 处）！
//   - 并且第 k 次谐波的切片频谱位于其**发射频率轴 k·f** 上，因此做完 FFT 后必须用
//     SimpleBoxcarDecimation 按每 k 个频格合并平均，才能重新映射回激励基频轴 f！
//
// 此外，本模块还包含三个教科书级的 DSP 精密算法：
// 1. 子采样峰定位（PeakInterp）：127 抽头 Kaiser(β=10.4) 加窗 sinc 256 相位表 + 二分搜索，
//    定位精度 < 1/256 采样点（48 kHz 下约 0.08 µs）；
// 2. 精确代数群延迟（GroupDelay）：利用傅里叶微分性质 τ_g(ω) = -dφ/dω = Re{FFT(n·h[n]) / FFT(h[n])}，
//    无需易出错的相位展开与有限差分求导；
// 3. 扩展内部参考（ExtendLogChirpReference）：保持原扫频速率 L 不变，把内部逆滤波参考的
//    高频渐弱段延伸到 f_2 以上，确保 k·f 落在 f_2..Fs/2 之间的高阶谐波不被右端淡出窗压扁。
//
// 【推荐阅读顺序】
// 1. 先读 ExtractContinuousHarmonics（最核心：Farina 负时间轴切窗 -> 去趋势 -> 非对称窗 FFT
//    -> Boxcar 压缩 -> 还原绝对电平与 IEC/IEEE THD）；
// 2. 再读 ExtendLogChirpReference 与 SimpleBoxcarDecimation 理解高频谐波为什么不会失真；
// 3. 最后读 PeakInterp（子采样寻峰）、GroupDelay（代数群延迟）与 PhaseTraces（相位模式）。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

public static class ChirpResultMath
{
    // 127 抽头（左右各 63 + 中心 1）加窗 sinc 插值核，按 256 档小数相位预计算查表（无运行时状态，纯只读常量表）
    private const int InterpHalfLen = 63;
    private const int InterpTapCount = 2 * InterpHalfLen + 1;
    private const int InterpPhases = 256;
    private static readonly double[,] SincInterpTable = BuildSincInterpTable();

    // 预构建 [257 × 127] Kaiser(β=10.4) 加窗 sinc 多相插值表。
    // 第 p 行代表偏移 frac = p / 256 采样点的插值核权重：h_p[j] = sinc((j - 63) - frac) · w_Kaiser，并归一化总和为 1。
    private static double[,] BuildSincInterpTable()
    {
        // 对齐 APx500 AudioPrecision.Processing.Interpolation.Interp（127 抽头加窗 sinc，256 档子采样相位表）。
        // 采用 Kaiser(β=10.4) 窗截断 sinc（旁瓣抑制约 -100 dB），按每档和归一化，可在 [0, 1] 相位上达到 < 1/256 采样点精度。
        const double beta = 10.4;
        const double halfSpan = InterpHalfLen + 0.5;
        double invI0Beta = 1.0 / BesselI0(beta);
        var table = new double[InterpPhases + 1, InterpTapCount];
        for (int p = 0; p <= InterpPhases; p++)
        {
            if (p == 0) { table[p, InterpHalfLen] = 1.0; continue; }
            if (p == InterpPhases) { table[p, InterpHalfLen + 1] = 1.0; continue; }
            double frac = (double)p / InterpPhases;
            double sum = 0.0;
            for (int j = 0; j < InterpTapCount; j++)
            {
                double x = (j - InterpHalfLen) - frac;
                double sinc = Math.Abs(x) < 1e-12 ? 1.0 : Math.Sin(Math.PI * x) / (Math.PI * x);
                double u = x / halfSpan;
                double w = Math.Abs(u) <= 1.0 ? BesselI0(beta * Math.Sqrt(1.0 - u * u)) * invI0Beta : 0.0;
                double tap = sinc * w;
                table[p, j] = tap;
                sum += tap;
            }
            if (sum != 0.0)
                for (int j = 0; j < InterpTapCount; j++) table[p, j] /= sum;
        }
        return table;
    }

    // 零阶第一类修正贝塞尔函数 I_0(x) = Σ_{k=0}^∞ [(x/2)^k / k!]^2，用于生成 Kaiser 窗权重。
    private static double BesselI0(double x)
    {
        double sum = 1.0, term = 1.0, y = 0.25 * x * x;
        for (int k = 1; k < 40; k++)
        {
            term *= y / (k * k);
            sum += term;
            if (term <= 1e-16 * sum) break;
        }
        return sum;
    }

    /// <summary>
    /// 对齐 APx500 <c>Interp.PeakInterp</c>：围绕整采样峰值从 0.5 步长二分细化至 1/256 采样点，
    /// 用 127 抽头加窗 sinc 评估绝对幅值极大点，返回子采样峰值位置（单位：samples）。
    /// </summary>
    internal static double PeakInterp(ReadOnlySpan<double> dataIn, int peakIndex)
    {
        if (dataIn.Length == 0) return 0.0;
        int n = dataIn.Length;
        int idx = Math.Clamp(peakIndex, 0, n - 1);

        // 在任意实数采样位置 pos 处用预建 Kaiser-sinc 查表重建连续冲激响应幅值
        static double Eval(ReadOnlySpan<double> data, double pos)
        {
            int len = data.Length;
            int baseIdx = (int)Math.Floor(pos);
            int phase = (int)Math.Round((pos - baseIdx) * InterpPhases, MidpointRounding.AwayFromZero);
            if (phase >= InterpPhases) { baseIdx++; phase -= InterpPhases; }
            else if (phase < 0) { baseIdx--; phase += InterpPhases; }
            if (phase == 0) return (uint)baseIdx < (uint)len ? data[baseIdx] : 0.0;

            double acc = 0.0;
            int start = baseIdx - InterpHalfLen;
            for (int j = 0; j < InterpTapCount; j++)
            {
                int src = start + j;
                if ((uint)src < (uint)len) acc += SincInterpTable[phase, j] * data[src];
            }
            return acc;
        }

        // 8 轮粗到细三点搜索：step = 1/2, 1/4, 1/8, ..., 1/256，比较左/中/右三点绝对值并向最大处收拢
        double bestPos = idx;
        for (double step = 0.5; step >= 1.0 / InterpPhases; step *= 0.5)
        {
            double c0 = bestPos - step;
            double c1 = bestPos;
            double c2 = bestPos + step;
            double v0 = Math.Abs(Eval(dataIn, c0));
            double v1 = Math.Abs(Eval(dataIn, c1));
            double v2 = Math.Abs(Eval(dataIn, c2));
            if (v0 > v1 && v0 >= v2) bestPos = c0;
            else if (v2 > v1 && v2 > v0) bestPos = c2;
        }
        return bestPos;
    }

    /// <summary>
    /// 对齐 APx500 <c>BoxcarDecimator.SimpleBoxcarDecimation</c>：
    /// 将第 k 次谐波在发射频率轴 k·f 上的幅值谱按每 k 格做等权盒式平均并压缩到激励基频轴 f。
    /// </summary>
    // 【为什么第 k 次谐波谱要做 k 倍 Boxcar 抽取？】
    // 激励为 f 时，第 k 次谐波实际发出的频率是 k·f，所以在 FFT 频谱里它位于第 k·j 个频格附近；
    // 当我们希望在横轴为“激励基频 f”（第 j 格）上绘制第 k 次谐波曲线时，每推进 1 个基频格，
    // 发射频率就推进 k 个频格。对连续 k 格做盒式平均既完成了坐标轴 k:1 压缩，又顺带抑制了单格噪声起伏。
    internal static double[] SimpleBoxcarDecimation(ReadOnlySpan<double> spectrum, int decimationFactor, bool padToFullLength = true)
    {
        if (decimationFactor <= 1) return spectrum.ToArray();
        int n = spectrum.Length;
        int outCount = n / decimationFactor;
        var output = new double[padToFullLength ? n : outCount];
        double inv = 1.0 / decimationFactor;
        int src = 0;
        for (int j = 0; j < outCount; j++)
        {
            double sum = 0.0;
            for (int k = 0; k < decimationFactor; k++) sum += spectrum[src++];
            output[j] = sum * inv;
        }
        return output;
    }

    /// <summary>
    /// 拟合 5 阶多项式（对称横轴归一化到 [-1, 1] 保证数值条件数稳定），用于 APx500 <c>OPPE837xSG</c> 串扰切片基底扣除。
    /// </summary>
    // 【为什么必须把横轴 i ∈ [0, n-1] 归一化到 x ∈ [-1, +1]？】
    // 范德蒙德矩阵 A^T A 包含 x^10 项；若直接用原始采样下标 i（可达上百），i^10 会高达 10^20，
    // 与常数项 1 相差 20 个数量级，双精度浮点下正规方程直接病态失效！归一化到 [-1, +1] 后所有幂次均在 O(1) 量级。
    internal static double[] FitPolynomial5(ReadOnlySpan<double> values)
    {
        int n = values.Length;
        if (n <= 6) return values.ToArray();
        const int m = 6; // 5 阶多项式含 c0..c5 共 6 个系数
        var ata = new double[m, m];
        var aty = new double[m];
        var xp = new double[m];
        double invHalf = 2.0 / (n - 1);
        for (int i = 0; i < n; i++)
        {
            double x = i * invHalf - 1.0;
            xp[0] = 1.0;
            for (int p = 1; p < m; p++) xp[p] = xp[p - 1] * x;
            double y = values[i];
            for (int r = 0; r < m; r++)
            {
                aty[r] += xp[r] * y;
                for (int c = r; c < m; c++) ata[r, c] += xp[r] * xp[c];
            }
        }
        for (int r = 1; r < m; r++)
            for (int c = 0; c < r; c++) ata[r, c] = ata[c, r];

        // 部分主元高斯消元求解 6×6 正规方程 (A^T A)·coef = A^T y
        for (int k = 0; k < m; k++)
        {
            int pivot = k;
            double maxAbs = Math.Abs(ata[k, k]);
            for (int r = k + 1; r < m; r++)
            {
                double a = Math.Abs(ata[r, k]);
                if (a > maxAbs) { maxAbs = a; pivot = r; }
            }
            if (maxAbs < 1e-18) continue;
            if (pivot != k)
            {
                for (int c = k; c < m; c++) (ata[k, c], ata[pivot, c]) = (ata[pivot, c], ata[k, c]);
                (aty[k], aty[pivot]) = (aty[pivot], aty[k]);
            }
            double invDiag = 1.0 / ata[k, k];
            for (int r = k + 1; r < m; r++)
            {
                double factor = ata[r, k] * invDiag;
                for (int c = k + 1; c < m; c++) ata[r, c] -= factor * ata[k, c];
                aty[r] -= factor * aty[k];
            }
        }
        var coef = new double[m];
        for (int r = m - 1; r >= 0; r--)
        {
            double sum = aty[r];
            for (int c = r + 1; c < m; c++) sum -= ata[r, c] * coef[c];
            coef[r] = Math.Abs(ata[r, r]) > 1e-18 ? sum / ata[r, r] : 0.0;
        }

        // 用霍纳法则（Horner's Method）高效回代求每一点的多项式拟合值
        var fitted = new double[n];
        for (int i = 0; i < n; i++)
        {
            double x = i * invHalf - 1.0;
            double val = coef[m - 1];
            for (int p = m - 2; p >= 0; p--) val = val * x + coef[p];
            fitted[i] = val;
        }
        return fitted;
    }

    /// <summary>
    /// 将已测得的展开相位（单位：度 deg）按所选模式转换为显示曲线：
    /// <list type="bullet">
    /// <item><c>Unwrapped</c>：保留完整连续展开角；</item>
    /// <item><c>Wrapped</c>：折叠回 (-180°, +180°]；</item>
    /// <item><c>RelativeToCh1</c>：Ch1 输出 0° 参考线，Ch2 输出首点已对齐的通道间相位差；</item>
    /// <item><c>Excess</c>（超额相位）：在真实线性频率轴（Hz）上拟合直线扣除纯传播延迟斜率，突出非线性相移。</item>
    /// </list>
    /// </summary>
    public static (BenchTrace? Channel1, BenchTrace? Channel2) PhaseTraces(ContinuousPhaseCapture measured,
        ContinuousPhaseMode mode, double? fitMinHz = null, double? fitMaxHz = null)
    {
        if (mode == ContinuousPhaseMode.RelativeToCh1)
        {
            var first = measured.Channel1;
            var second = measured.Channel2;
            // APx500 Difference uses the first shared bin to shift the entire trace by at most one turn.
            // Keep exactly ±180° and preserve subsequent winding, including differences above 360°.
            static BenchTrace RelativeTrace(double[] hz, double[] values)
            {
                if (values.Length > 0 && Math.Abs(values[0]) > 180)
                {
                    double shift = 360 * Math.Sign(values[0]);
                    for (int i = 0; i < values.Length; ++i) values[i] -= shift;
                }
                return new(hz, values);
            }

            if (first == null) return (null, null);
            var ch1Zero = new BenchTrace(first.X, new double[first.X.Length]);
            if (second == null) return (ch1Zero, null);
            if (first.X.AsSpan().SequenceEqual(second.X))
            {
                var values = new double[first.X.Length];
                for (int i = 0; i < values.Length; i++) values[i] = second.Y[i] - first.Y[i];
                return (ch1Zero, RelativeTrace(second.X, values));
            }
            // Staggered channels can cross different FFT padding boundaries. Use only the
            // shared measured bins when subtracting their unwrapped phases.
            // 错时立体声采集的两通道可能跨不同 FFT 补零帧长，双指针归并求公共频率栅格后再相减。
            var commonHz = new List<double>(); var difference = new List<double>();
            for (int a = 0, b = 0; a < first.X.Length && b < second.X.Length;)
            {
                if (first.X[a] < second.X[b]) a++;
                else if (first.X[a] > second.X[b]) b++;
                else { commonHz.Add(first.X[a]); difference.Add(second.Y[b++] - first.Y[a++]); }
            }
            return commonHz.Count == 0 ? (ch1Zero, null) : (ch1Zero, RelativeTrace(commonHz.ToArray(), difference.ToArray()));
        }

        BenchTrace? Display(BenchTrace? trace)
        {
            // 原始展开相位保留整圈数；Wrapped 折叠回 (-180°, +180°]；
            // 其余（如 Excess 超额相位）则在线性 Hz 轴上最小二乘拟合直线并扣除。
            if (trace == null || mode == ContinuousPhaseMode.Unwrapped) return trace;
            if (mode == ContinuousPhaseMode.Wrapped)
                return new(trace.X, Array.ConvertAll(trace.Y, FrequencyResponseSweeper.NormalizeAngleDeg));
            // Fit absolute phase against frequency (Hz), independent of the displayed logarithmic axis.
            // 【初学者易错点】音频频响图横轴通常按对数（log f）绘制，但纯时间延迟 τ 的相位滞后
            // φ(f) = -360°·f·τ 是在“线性频率 f（Hz）”上呈直线，在对数图上看起来像一条陡峭下弯的指数曲线！
            // 因此最小二乘拟合必须在原始 Hz 轴上进行，斜率 slope 的物理含义是 -360°·τ（单位：deg/Hz）。
            var fit = Enumerable.Range(0, trace.X.Length).Where(i => double.IsFinite(trace.Y[i]) &&
                trace.X[i] >= (fitMinHz ?? 0) && trace.X[i] <= (fitMaxHz ?? double.PositiveInfinity)).ToArray();
            if (fit.Length < 2) return null;
            double meanX = fit.Average(i => trace.X[i]), meanY = fit.Average(i => trace.Y[i]);
            double variance = fit.Sum(i => Math.Pow(trace.X[i] - meanX, 2));
            if (variance == 0) return null;
            double slope = fit.Sum(i => (trace.X[i] - meanX) * (trace.Y[i] - meanY)) / variance;
            return new(trace.X, trace.Y.Select((y, i) => y - (meanY + slope * (trace.X[i] - meanX))).ToArray());
        }
        return (Display(measured.Channel1), Display(measured.Channel2));
    }

    /// <summary>
    /// 计算参考波形与录音波形的归一化线性互相关曲线：
    /// 横轴为有符号时间滞后（ms，正值表示录音晚于参考），纵轴为相关系数（无量纲，范围 [-1, +1]）。
    /// </summary>
    public static BenchTrace CrossCorrelation(double[] reference, double[] recording, int rate)
    {
        int length = checked(reference.Length + recording.Length - 1);
        if (reference.Length == 0 || recording.Length == 0 || rate < 1) throw new ArgumentException("Missing sweep data.");
        // 补零至 N >= L_ref + L_rec - 1 的 2 的幂，将循环相关转化为严格线性互相关
        int n = checked((int)BitOperations.RoundUpToPowerOf2((uint)length));
        var x = new Complex[n];
        var y = new Complex[n];
        // 频域 Y[k]·conj(X[k]) 逆变换得到全部平移量下的未归一化内积，除以能量几何平均 √(Σx² · Σy²) 即得 [-1, +1] 相关系数。
        double xx = 0, yy = 0;
        for (int i = 0; i < reference.Length; i++) { x[i] = reference[i]; xx += reference[i] * reference[i]; }
        for (int i = 0; i < recording.Length; i++) { y[i] = recording[i]; yy += recording[i] * recording[i]; }
        FftEngine.ForwardInPlace(x);
        FftEngine.ForwardInPlace(y);
        for (int i = 0; i < n; i++) y[i] *= Complex.Conjugate(x[i]);
        FftEngine.InverseInPlace(y);
        double norm = Math.Sqrt(xx * yy);
        double[] time = new double[length], coefficient = new double[length];
        for (int i = 0; i < length; i++)
        {
            // 按时间滞后从小到大排布：lag ∈ [-(L_ref - 1), +(L_rec - 1)]
            int lag = i - reference.Length + 1;
            time[i] = 1000.0 * lag / rate;
            coefficient[i] = norm > 0 ? Math.Clamp(y[(lag + n) % n].Real / norm, -1, 1) : double.NaN;
        }
        return new(time, coefficient);
    }

    // -d(arg H)/dω = Re{FFT(n*h)/FFT(h)} in samples. Include the physical time
    // origin of the stored IR, even when the graph phase was aligned to its peak.
    /// <summary>
    /// 用傅里叶时间矩代数公式计算系统群延迟（Group Delay）：
    /// 横轴为频率 <paramref name="frequencies"/>（Hz），纵轴为群延迟（单位：ms，已加回冲激响应物理起点 <paramref name="originMs"/>）。
    /// </summary>
    // 【为什么用 Re{FFT(n·h) / FFT(h)} 而不是直接对相位曲线求差分 -Δφ/Δω？】
    // 设脉冲响应的傅里叶变换为 H(ω) = Σ_n h[n]·e^{-jωn} = |H(ω)|·e^{jφ(ω)}。
    // 两边对数字角频率 ω 求导：
    //   dH/dω = -j · Σ_n (n · h[n]) · e^{-jωn} = -j · FFT(n · h)
    // 另一方面按极坐标求导：
    //   dH/dω = (d|H|/dω + j · |H| · dφ/dω) · e^{jφ}  =>  (dH/dω) / H = (1/|H|)·d|H|/dω + j · dφ/dω
    // 两式联立，两边乘以 j 取实部，立刻得到著名的 Smith / Oppenheim 代数群延迟公式：
    //   τ_g(ω) = -dφ/dω = Re{ FFT(n · h[n]) / FFT(h[n]) }   （单位：samples）
    // 它的巨大优势：完全绕开相位 ±180° 缠绕跳变与有限差分放大的数值噪声，一步给出解析精度！
    public static BenchTrace GroupDelay(double[] impulse, double originMs, int rate, double[] frequencies, double[]? gate = null, Complex[]? responseSpectrum = null)
    {
        int n = responseSpectrum?.Length ?? (int)BitOperations.RoundUpToPowerOf2((uint)Math.Max(4096, impulse.Length * 2));
        var h = responseSpectrum ?? new Complex[n];
        var moment = new Complex[n];
        // 同时准备加窗后的 h[n] 与时间加权矩序列 n·h[n]
        for (int i = 0; i < impulse.Length; i++)
        {
            double sample = impulse[i] * (gate is null ? 1 : gate[i]);
            if (responseSpectrum == null) h[i] = sample;
            moment[i] = sample * i;
        }
        if (responseSpectrum == null) SequenceTransform.Forward(h);
        SequenceTransform.Forward(moment);
        var delay = new double[frequencies.Length];
        for (int i = 0; i < delay.Length; i++)
        {
            // 将目标频率映射至最近频格；当 |H(k)| 极小（深陷波零点附近）时相位导数奇异，置 NaN；
            // 其余频格将样本群延迟乘以 1000/Fs 换算为 ms，并加回传入 IR 数组首样本的物理时刻 originMs。
            int bin = (int)Math.Round(frequencies[i] * n / rate);
            delay[i] = bin is > 0 && bin < n / 2 && h[bin].Magnitude > 1e-8
                ? originMs + 1000.0 / rate * (moment[bin] / h[bin]).Real : double.NaN;
        }
        return new(frequencies, delay);
    }

    // Fit the generator's carrier to the supplied reference before extending its
    // upper taper. An unrelated or resampled reference keeps its measured inverse.
    // 【为什么提取 Log Chirp 谐波前要构建“高频延伸的内部参考”？】
    // 实际发出的外部参考扫频在截止频率 f2 之上（f2..f3）就施加了余弦平方淡出窗归零。
    // 但是当基频扫到 f = 0.6·f2 时，它的 2 次谐波已经发射到了 2·f = 1.2·f2（落在淡出区甚至 f3 之上）！
    // 如果用外部参考直接做逆滤波，f2 以上分母 X(k) 迅速趋零并触发限幅，导致高频段谐波的逆响应变形。
    // 本方法先验证外部参考确实匹配本机 LogChirp 载波（最小二乘拟合误差 < 1e-8 并求得精确幅度 gain），
    // 再按完全相同的扫频时间常数 L（period）把内部参考沿指数律延伸到 min(Fs/2, f3·orders)，
    // 使高阶谐波在发射频率 k·f 处依然拥有平坦、未衰减的精确逆滤波器！
    internal static double[]? ExtendLogChirpReference(ReadOnlySpan<double> reference, int acquisitionLength,
        int sampleRate, ContinuousSweepConfig config, out double gain, out double[]? externalReference,
        bool stateReference = false)
    {
        gain = 0;
        externalReference = null;
        double f1 = Math.Clamp(config.StartFrequencyHz, 5.0, sampleRate * .40);
        double f2 = Math.Max(f1 + 10.0, ContinuousSweepAnalyzer.CheckStopFrequency(config.StopFrequencyHz, sampleRate));
        double f3 = ContinuousSweepAnalyzer.LogChirpEndFrequency(f1, f2, sampleRate);
        double duration = Math.Clamp(config.DurationSeconds, .1, 15.0);
        // period 即 Farina 扫频常数 L = T / ln(f3 / f1)（单位：s/Neper），Time(f) = L·ln(f / f1)
        double period = duration / Math.Log(f3 / f1);
        double Time(double hz) => period * Math.Log(hz / f1);
        double orders = Math.Clamp(Math.Floor(Math.Pow(f3 / f1, acquisitionLength / (2 * duration * sampleRate)) - .25), 2.0, 20.0);
        // ChirpParams.ChirpSignal uses the same sweep rate for the external and internal references.
        double fadeAt = Time(f2);
        double internalFadeAt = Time(Math.Max(f2, Math.Min(sampleRate * .5 / 1.1, f2 * orders)));
        double internalEnd = Time(Math.Min(sampleRate * .5, f3 * orders));
        int externalCount = Math.Max(2048, (int)Math.Round(duration * sampleRate));
        int internalCount = (int)Math.Round(internalEnd * sampleRate, MidpointRounding.AwayFromZero);
        if ((!stateReference && internalCount <= externalCount) || externalCount > reference.Length) return null;

        // 余弦平方淡出窗：[0.5 + 0.5·cos(π·u)]²，与 ContinuousSweepAnalyzer.GenerateLogChirp 完全一致
        static double Fade(double time, double begin, double end)
        {
            if (time <= begin) return 1;
            if (time >= end) return 0;
            double window = .5 + .5 * Math.Cos(Math.PI * (time - begin) / (end - begin));
            return window * window;
        }

        var original = new double[externalCount];
        var extended = new double[internalCount];
        bool eq = config.Channels.EqMode != SweepGeneratorEqMode.None;
        if (eq && !FrequencyGainTable.ValidTable(config.Channels.EqTable)) return null;
        double hz = f1, step = Math.Exp(1.0 / (period * sampleRate)), phase = Math.Tau * f1 * period;
        for (int i = 0; i < Math.Max(externalCount, internalCount); i++, hz *= step)
        {
            double t = (double)i / sampleRate;
            double sample = Math.Sin(phase * (Math.Exp(t / period) - 1));
            if (eq) sample *= SignalGeneratorDsp.DbfsToLinearPeak(FrequencyGainTable.GainAtHz(config.Channels.EqTable!, hz));
            if (i < externalCount) original[i] = sample * Fade(t, fadeAt, duration);
            if (i < internalCount) extended[i] = sample * Fade(t, internalFadeAt, internalEnd);
        }

        // 用决定系数残差 1 - R² < 1e-8 检验传入的 reference 是否真的由同参数标准 LogChirp 生成（允许任意直流偏置与缩放 gain）
        int first = 0;
        while (first < reference.Length && reference[first] == 0) first++;
        int offset = -1;
        double best = 1e-8;
        double sx = 0, xx = 0;
        foreach (double x in original)
        {
            sx += x;
            xx += x * x;
        }
        double variance = xx - sx * sx / externalCount;
        // The carrier starts at zero with no generator DC offset. Test both
        // interpretations of the first nonzero sample after optional padding.
        // 由于 sin(0) = 0，载波的第 0 个采样点恰好为 0，因此在跳过前导静音后同时尝试 first 与 first - 1 作为起点。
        foreach (int start in new[] { 0, first, Math.Max(0, first - 1) })
        {
            if (reference.Length - start < externalCount || variance <= 0) continue;
            double sy = 0, yy = 0, xy = 0;
            for (int k = 0; k < externalCount; k++)
            {
                double y = reference[start + k];
                sy += y;
                yy += y * y;
                xy += original[k] * y;
            }
            double energy = yy - sy * sy / externalCount;
            double covariance = xy - sx * sy / externalCount;
            if (energy <= 0) continue;
            double error = 1 - covariance * covariance / (variance * energy);
            if (error >= best) continue;
            best = error;
            offset = start;
            gain = covariance / variance;
        }
        if (offset < 0) return null;
        if (stateReference)
        {
            for (int i = 0; i < extended.Length; i++) extended[i] *= gain;
            for (int i = 0; i < original.Length; i++) original[i] *= gain;
            externalReference = original;
            return extended;
        }

        // Retain real samples and add only the fitted generator's taper difference.
        // This keeps actual padding, quantization and DC in the reference.
        // 保留真实参考的原始样本（含真实前导填充、量化与直流），仅叠加“延伸尾部 − 原渐弱尾部”的增量差。
        var result = new double[Math.Max(reference.Length, offset + internalCount)];
        reference.CopyTo(result);
        for (int i = 0; i < internalCount; i++)
            result[offset + i] += gain * (extended[i] - (i < externalCount ? original[i] : 0));
        return result;
    }

    internal readonly record struct ContinuousHarmonicResults(
        IReadOnlyList<FrequencyResponsePoint>? H2,
        IReadOnlyList<FrequencyResponsePoint>? H3,
        IReadOnlyList<FrequencyResponsePoint>? Thd,
        Dictionary<int, BenchTrace> ProductLevels);

    /// <summary>
    /// 对齐 APx500 <c>ChirpParams.GetHarmonic</c> → <c>GetHarmRespCore</c>（<c>FftWithAsymWin</c> + <c>BoxcarDecimator</c>）
    /// → <c>ReprocessImpulseResults.ReprocessThd</c> → <c>Distortion.ComputeDistortion</c>（默认 IEC 比值，合并 H2..MaxHarmNum）。
    /// 一次性输出 H2、H3、THD（Ratio/Level）与 H2..H20 各阶产物电平，消除多处重复提取的分歧。
    /// </summary>
    // 【Farina 对数扫频谐波分离全流程拆解】
    // 1. 计算扫频时间常数 L（以采样点计：samplesPerNeper = ⌊T·Fs⌋ / ln(fEnd / f1)）；
    // 2. 在居中脉冲响应 centeredIr 中，基波主峰位于 peakInFullIr，而第 k 次谐波（k = 2..20）
    //    必然提前 Δn_k = round(samplesPerNeper · ln(k)) 个采样点落在主峰左侧（负时间轴）！
    //    并且相邻谐波 k+1 与 k 越来越近（因为 ln(k+1) - ln(k) ≈ 1/k），因此为第 k 阶分配的
    //    互不重叠切片区间为：[peak - L·ln(k + 0.25), peak - L·ln(k - 0.25)]；
    // 3. 对每个切片先扣除 1 阶线性趋势（消除相邻脉冲拖尾的直流与斜率基底），再围绕谐波峰施加
    //    非对称冲激窗（前 90% / 后 95%），补零至 harmFftLen 做 FFT 得到幅值谱 rawMag；
    // 4. 用 SimpleBoxcarDecimation(rawMag, order) 将“发射频率轴 k·f”压缩回“激励基频轴 f”；
    // 5. 由于反卷积谱给出的是 Y_k(k·f) / X(k·f)（无量纲比值），最后乘回激励在 k·f 处的线性峰值
    //    电平，得到第 k 阶谐波的真实绝对电平（dBFS），再汇总 H2..maxHarmNum 算出 THD。
    internal static ContinuousHarmonicResults ExtractContinuousHarmonics(
        double[] centeredIr,
        int peakInFullIr,
        int acqLen,
        Complex[] linearSpec,
        int linFftLen,
        int sampleRate,
        ContinuousSweepConfig config,
        IReadOnlyList<FrequencyResponsePoint> linearPoints,
        Func<double, double> excitationLevelAtHz,
        bool useIecRatio = true,
        int? harmonicSampleCount = null)
    {
        double f1 = Math.Clamp(config.StartFrequencyHz, 5.0, sampleRate * 0.40);
        double f2 = Math.Max(f1 + 10.0, ContinuousSweepAnalyzer.CheckStopFrequency(config.StopFrequencyHz, sampleRate));
        double fEnd = config.ChirpType == ContinuousChirpType.ApChirp
            ? Math.Min(sampleRate * 0.49, f2 * 1.05)
            : ContinuousSweepAnalyzer.LogChirpEndFrequency(f1, f2, sampleRate);
        double duration = Math.Clamp(config.DurationSeconds, 0.1, 15.0);
        int fftSize = centeredIr.Length;

        // 扫频跨度不足 2.2 倍频（略大于 1 个倍频程）时连 2 次谐波都没有足够分离空间，直接返回空
        if (fEnd / f1 < 2.2 || linearPoints.Count == 0)
            return new(null, null, null, new Dictionary<int, BenchTrace>());

        // 对齐 APx500 ChirpParams ctor L28283-28284 与 ffLE9lvl5G L28659：
        // maxHarmNum 取决于“半缓冲长度 acqLen/2 最多能无绕回容纳多少阶提前脉冲”：
        //   L · ln(maxHarmNum + 0.25) <= acqLen / 2  =>  maxHarmNum = floor((fEnd/f1)^(acqLen / (2·T·Fs)) - 0.25)
        int maxHarmNum = Math.Clamp(
            (int)Math.Floor(Math.Pow(fEnd / f1, (double)acqLen / (2.0 * duration * sampleRate)) - 0.25),
            2, 20);
        // samplesPerNeper = L · Fs（每增长 e 倍频率对应的采样点数）
        double samplesPerNeper = Math.Floor(duration * sampleRate) / Math.Log(fEnd / f1);
        int harmFftLen = SequenceTransform.NextLength(Math.Max((harmonicSampleCount ?? acqLen) >> 3, 1024), allowShort: true);
        int harmHalfBins = harmFftLen / 2 + 1;

        var decimatedByOrder = new Dictionary<int, double[]>(20);

        for (int order = 2; order <= 20; order++)
        {
            // 第 order 次谐波的左边界（更早，靠近 order+1）、理论中心与右边界（更晚，靠近 order-1）
            int leftOffset = (int)Math.Round(samplesPerNeper * Math.Log(order + 0.25), MidpointRounding.AwayFromZero);
            int centerOffset = (int)Math.Round(samplesPerNeper * Math.Log(order), MidpointRounding.AwayFromZero);
            int rightOffset = (int)Math.Round(samplesPerNeper * Math.Log(order - 0.25), MidpointRounding.AwayFromZero);
            int startIdx = peakInFullIr - leftOffset;
            int endIdx = peakInFullIr - rightOffset;
            int sliceLen = endIdx - startIdx + 1;
            int peakInSlice = leftOffset - centerOffset;
            bool inBounds = startIdx >= 0 && endIdx < fftSize;
            // 对于短尾响采集（如测试中仅补少量尾样本），高于 maxHarmNum 的高阶谐波在循环卷积中绕回尾部远端，仍可安全提取单阶产物；
            // THD 汇总严格按 APx500 MaxHarmNum 上限执行。
            if (!inBounds && (order <= maxHarmNum || leftOffset >= fftSize - 64))
                continue;
            if (sliceLen < 4 || peakInSlice < 0 || peakInSlice >= sliceLen)
                continue;

            var slice = new double[sliceLen];
            if (inBounds)
                Array.Copy(centeredIr, startIdx, slice, 0, sliceLen);
            else
                for (int i = 0; i < sliceLen; i++)
                    slice[i] = centeredIr[((startIdx + i) % fftSize + fftSize) % fftSize];
            // 扣除切片内的直流偏置与线性斜率，防止极低频泄漏抬高谐波本底
            SubtractLinearTrend(slice);

            // 对齐 APx500 FftWithAsymWin.KvSOGjdaHk：超出 harmFftLen 时围绕峰值裁切，不足时补零至 harmFftLen
            int sliceStart = sliceLen > harmFftLen
                ? Math.Clamp(peakInSlice - harmFftLen / 2, 0, sliceLen - harmFftLen)
                : 0;
            int used = Math.Min(sliceLen, harmFftLen);
            var asymWin = SequenceFrequencyResponse.CreateImpulseWindow(used, peakInSlice - sliceStart, 0.90, 0.95);
            var buf = new Complex[harmFftLen];
            for (int i = 0; i < used; i++)
                buf[i] = new Complex(slice[sliceStart + i] * asymWin[i], 0.0);
            SequenceTransform.Forward(buf);

            var rawMag = new double[harmHalfBins];
            for (int k = 0; k < harmHalfBins; k++) rawMag[k] = buf[k].Magnitude;

            // 将发射频率轴 k·f 的幅值谱按 order 倍盒式抽取，映射回激励基频轴 f
            decimatedByOrder[order] = SimpleBoxcarDecimation(rawMag, order, padToFullLength: true);
        }

        if (decimatedByOrder.Count == 0)
            return new(null, null, null, new Dictionary<int, BenchTrace>());

        double harmDf = (double)sampleRate / harmFftLen;
        double linDf = (double)sampleRate / linFftLen;
        int linMaxBin = linFftLen / 2 - 1;
        double nyquist = sampleRate * 0.5;
        bool useHarmonicAxis = config.OutputPoints == 0;
        bool useIndexedIecFundamental = useIecRatio && useHarmonicAxis && config.ChirpType == ContinuousChirpType.LogChirp;
        // ReprocessThd passes the entire swept Level array to ComputeDistortion.
        // Its IEC denominator pairs array endpoints before the invalid high harmonics are dropped.
        int firstHarmonicBin = Math.Max(1, (int)Math.Floor(f1 * (1.0 / sampleRate) * harmFftLen));
        int lastHarmonicBin = Math.Min(harmFftLen / 2 - 1, (int)Math.Ceiling(f2 * (1.0 / sampleRate) * harmFftLen));
        int firstLevelBin = Math.Max(1, (int)Math.Floor(f1 * (1.0 / sampleRate) * linFftLen));
        int lastLevelBin = Math.Min(linFftLen / 2, (int)Math.Ceiling(f2 * (1.0 / sampleRate) * linFftLen));
        double levelIndexStep = (double)(lastLevelBin - firstLevelBin) / Math.Max(1, lastHarmonicBin - firstHarmonicBin);

        // 从已抽取的谐波谱中按激励频率 freqHz（或精确格点 exactBin）读出相对幅值 |Y_k(k·f) / X(k·f)|
        double SampleDecimated(double[] dec, int order, double freqHz, int exactBin)
        {
            int maxValidBin = (harmFftLen / 2 - 1) / order;
            if (maxValidBin < 1) return double.NaN;
            if (exactBin >= 1)
                return exactBin <= maxValidBin ? dec[exactBin] : double.NaN;
            double pos = freqHz / harmDf;
            if (pos < 0.5 || pos > maxValidBin + 0.5) return double.NaN;
            int lo = Math.Clamp((int)Math.Floor(pos), 1, maxValidBin);
            int hi = Math.Min(lo + 1, maxValidBin);
            double frac = Math.Clamp(pos - lo, 0.0, 1.0);
            return dec[lo] + frac * (dec[hi] - dec[lo]);
        }

        // 从线性频谱 linearSpec 中线性插值查询基频 freqHz 处的基波相对幅值 |H(f)|
        double FundamentalMagAt(double freqHz)
        {
            double pos = Math.Clamp(freqHz / linDf, 1.0, linMaxBin);
            int lo = (int)pos;
            double a = linearSpec[lo].Magnitude;
            if (pos != lo && lo + 1 <= linMaxBin)
                a += (pos - lo) * (linearSpec[lo + 1].Magnitude - a);
            return double.IsFinite(a) && a > 1e-12 ? a : 1e-12;
        }

        // 对齐 APx500 HarmonicAxis (LXAOjjqXmJk)：全分辨率模式 (OutputPoints == 0) 使用 harmFftLen 精确整数频格
        // [floor(F1/harmDf) .. floor((Fs/4 - eps)/harmDf)]，各阶截断于 order * f < Fs/2（而非 f2/2）；
        // 稀疏输出模式 (OutputPoints > 0) 保持与请求频率网格兼容。
        double[] frequencies;
        int[] exactBins;
        bool[] pointValid;
        if (useHarmonicAxis)
        {
            int startBin = Math.Max(1, (int)Math.Floor(f1 / harmDf));
            int endBin = Math.Min((harmFftLen / 2 - 1) / 2, (int)Math.Floor(f2 / harmDf));
            if (endBin < startBin)
                return new(null, null, null, new Dictionary<int, BenchTrace>());
            int count = endBin - startBin + 1;
            frequencies = new double[count];
            exactBins = new int[count];
            pointValid = new bool[count];
            for (int i = 0; i < count; i++)
            {
                int bin = startBin + i;
                exactBins[i] = bin;
                frequencies[i] = bin * harmDf;
                pointValid[i] = true;
            }
        }
        else
        {
            frequencies = new double[linearPoints.Count];
            exactBins = new int[linearPoints.Count];
            pointValid = new bool[linearPoints.Count];
            for (int i = 0; i < linearPoints.Count; i++)
            {
                frequencies[i] = linearPoints[i].FrequencyHz;
                exactBins[i] = -1;
                pointValid[i] = linearPoints[i].IsValid;
            }
        }

        var productLevels = new Dictionary<int, BenchTrace>(decimatedByOrder.Count);
        var productArrays = new Dictionary<int, double[]>(decimatedByOrder.Count);
        foreach (int order in decimatedByOrder.Keys)
        {
            var arr = new double[frequencies.Length];
            Array.Fill(arr, double.NaN);
            productArrays[order] = arr;
        }

        var h2List = new List<FrequencyResponsePoint>(frequencies.Length);
        var h3List = new List<FrequencyResponsePoint>(frequencies.Length);
        var thdList = new List<FrequencyResponsePoint>(frequencies.Length);

        for (int i = 0; i < frequencies.Length; i++)
        {
            double f = frequencies[i];
            int exactBin = exactBins[i];
            bool validBin = pointValid[i];
            // 基波绝对输出（线性峰值 FS）= |H(f)| · A_exc(f)
            double fundMag = FundamentalMagAt(f);
            double fundExcitationDbfs = excitationLevelAtHz(Math.Clamp(f, f1, f2));
            double fundLinearFs = fundMag * SignalGeneratorDsp.DbfsToLinearPeak(fundExcitationDbfs);

            double sumSqFs = 0.0;
            bool anyValid = false;
            double h2RatioDb = double.NaN, h2LevelDbfs = double.NaN;
            bool h2Valid = false;
            double h3RatioDb = double.NaN, h3LevelDbfs = double.NaN;
            bool h3Valid = false;

            foreach (var (order, dec) in decimatedByOrder)
            {
                double targetHz = order * f;
                // 超过奈奎斯特 Fs/2 的谐波在采样时已发生混叠，不能计入该阶读数
                if (!validBin || targetHz >= nyquist || (!useHarmonicAxis && targetHz > f2))
                    continue;

                double relMag = SampleDecimated(dec, order, f, exactBin);
                if (!double.IsFinite(relMag)) continue;

                // 【关键单位换算】反卷积在发射频率 targetHz = order·f 处除以了 X(order·f)，
                // 因此 relMag = |Y_order(order·f) / X(order·f)|。乘回激励在 targetHz 处的线性峰值
                // 即还原出该谐波的绝对线性峰值（FS），20·log10 得 dBFS。
                double harmExcitationDbfs = excitationLevelAtHz(Math.Clamp(targetHz, f1, f2));
                double harmLinearFs = relMag * SignalGeneratorDsp.DbfsToLinearPeak(harmExcitationDbfs);
                double harmLevelDbfs = 20.0 * Math.Log10(Math.Max(harmLinearFs, 1e-15));
                productArrays[order][i] = harmLevelDbfs;

                if (order <= maxHarmNum)
                {
                    sumSqFs += harmLinearFs * harmLinearFs;
                    anyValid = true;
                }

                if (order == 2)
                {
                    h2Valid = true;
                    h2LevelDbfs = harmLevelDbfs;
                    h2RatioDb = 20.0 * Math.Log10(Math.Max(harmLinearFs / Math.Max(fundLinearFs, 1e-15), 1e-15));
                }
                else if (order == 3)
                {
                    h3Valid = true;
                    h3LevelDbfs = harmLevelDbfs;
                    h3RatioDb = 20.0 * Math.Log10(Math.Max(harmLinearFs / Math.Max(fundLinearFs, 1e-15), 1e-15));
                }
            }

            // 汇总 THD 绝对电平（dBFS）与失真比（IEC：√(ΣH² / (F² + ΣH²))；IEEE：√(ΣH² / F²)）
            double thdLevelDbfs = anyValid ? 20.0 * Math.Log10(Math.Max(Math.Sqrt(sumSqFs), 1e-15)) : double.NaN;
            double thdRatio = double.NaN;
            double thdFundamental = fundLinearFs;
            if (useIndexedIecFundamental)
            {
                int levelBin = firstLevelBin + (int)Math.Round((exactBin - firstHarmonicBin) * levelIndexStep);
                double levelHz = Math.Clamp(levelBin * linDf, f1, f2);
                thdFundamental = linearSpec[levelBin].Magnitude * SignalGeneratorDsp.DbfsToLinearPeak(excitationLevelAtHz(levelHz));
            }
            if (anyValid && (useIndexedIecFundamental || thdFundamental > 1e-15))
            {
                double fundamentalSq = thdFundamental * thdFundamental;
                double denomSq = useIecRatio ? sumSqFs + fundamentalSq : fundamentalSq;
                thdRatio = Math.Sqrt(sumSqFs / denomSq);
            }
            double thdDb = anyValid && double.IsFinite(thdRatio) ? 20.0 * Math.Log10(Math.Max(thdRatio, 1e-15)) : double.NaN;
            double thdPct = anyValid && double.IsFinite(thdRatio) ? thdRatio * 100.0 : double.NaN;

            h2List.Add(new FrequencyResponsePoint(f, h2LevelDbfs, h2LevelDbfs, h2RatioDb, h2RatioDb, h2RatioDb, h2RatioDb, null, null, null, XValue: f, IsValid: h2Valid));
            h3List.Add(new FrequencyResponsePoint(f, h3LevelDbfs, h3LevelDbfs, h3RatioDb, h3RatioDb, h3RatioDb, h3RatioDb, null, null, null, XValue: f, IsValid: h3Valid));
            thdList.Add(new FrequencyResponsePoint(f, thdLevelDbfs, thdLevelDbfs, thdDb, thdDb, thdDb, thdDb, null, null, null, XValue: f, Ch1ThdNPercent: thdPct, Ch1ThdNDb: thdDb, IsValid: anyValid));
        }

        foreach (var (order, arr) in productArrays)
        {
            if (arr.Any(double.IsFinite))
                productLevels[order] = new BenchTrace(frequencies, arr);
        }

        bool hasH2 = decimatedByOrder.ContainsKey(2);
        bool hasH3 = decimatedByOrder.ContainsKey(3);
        return new(hasH2 ? h2List : null, hasH3 ? h3List : null, anyHasValid(thdList) ? thdList : null, productLevels);

        static bool anyHasValid(List<FrequencyResponsePoint> list)
        {
            for (int i = 0; i < list.Count; i++) if (list[i].IsValid) return true;
            return false;
        }
    }

    // 对齐 APx500 ChirpParams.GetHarmonic 的 1 阶多项式最小二乘去趋势：
    // 将居中横轴 x_i = i - (n-1)/2（满足 Σx_i = 0）代入正规方程，均值与斜率自动解耦：
    //   mean = (1/n) Σ y_i，slope = (Σ x_i·y_i) / (Σ x_i²)，就地扣除切片内的直流底座与线性斜坡。
    internal static void SubtractLinearTrend(double[] slice)
    {
        int n = slice.Length;
        if (n < 2) return;
        double mid = 0.5 * (n - 1);
        double sumY = 0, sumXY = 0, sumXX = 0;
        for (int i = 0; i < n; i++)
        {
            double x = i - mid;
            sumY += slice[i];
            sumXY += x * slice[i];
            sumXX += x * x;
        }
        double mean = sumY / n;
        double slope = sumXX > 0 ? sumXY / sumXX : 0;
        for (int i = 0; i < n; i++)
            slice[i] -= mean + slope * (i - mid);
    }
}

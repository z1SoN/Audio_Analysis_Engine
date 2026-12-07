// ============================================================================
// 《模块导读》 ApxAnsiWeighting.cs —— APxRT 11 种听觉/通信计权与去加重 IIR 滤波器设计器
// ============================================================================
// 【内核定位】
//   - 上游：StreamingBenchPipeline（主通路计权 _wt1/_wt2）、DigitalResidualMeter（残余计权）、
//           AudioMetricsAnalyzer（CCITT / C-Message 频域模拟功率响应查询）。
//   - 下游：产出独立的 StreamingIirCascade（useApxStateOrder = true）供实时逐采样滤波。
//   - 解决的问题：听觉计权标准（A/B/C、CCIR-468、CCITT、C-Message）和广播去加重（50µs/75µs）
//     原本定义在连续模拟 s 平面；如果直接套普通双线性变换，高频在 44.1/48 kHz 下会被严重频率压缩变形。
//     本类复刻 APxRT 的混合数字设计法，在全听音带（20 Hz ~ Fs/2）把幅频误差压到极低。
//
// 【直观类比 → 数学模型】
//   人耳对不同频率的敏感度像一副带凹槽和凸起的“声音眼镜”：A 计权压低极低频与极高频，
//   CCIR-468 在 6.3 kHz 处大幅抬升 +12.2 dB 以暴露人耳最厌恶的高频底噪。
//   APxRT 独创的数字化设计分为三步（对应 Calculate 方法）：
//     1. 极点映射（冲激不变法）：把模拟极点 s_p 按 z_p = exp(s_p · Δt)（Δt = 1/Fs）直接映入 z 平面，
//        精准保持模拟系统的阻尼与自然衰减率，不存在双线性变换的高频极点扭曲；
//     2. 分子优化（Nelder-Mead 无梯度单形法）：保留前几节的直流零点 (1 - z⁻¹)^m，
//        将最后 1~2 节的分子系数 (B1, B2) 作为优化变量，在 20 Hz 到 Fs/2 的 101 个对数频点上
//        最小化最大 dB 误差（切比雪夫极小极大准则：min max_i |10·log10(|H_dig|² / |H_ana|²)|）；
//     3. 标称参考频率归一化：在标准参考点（如 1 kHz、2 kHz、800 Hz 或 DC）精确缩放总增益，
//        使该参考点处的稳态幅度严格等于 OverallGain（通常为 1.0，即 0.000 dB）。
//
// 【推荐阅读顺序】
//   1. 先看 GetSpec：浏览全部 11 种计权的模拟极点（单位：模拟角频率 rad/s，即 Ω = 2πf）。
//   2. 再看 Create 与 Designs 缓存：理解“静态系数按 (Fs, Weight) 全局缓存，但动态状态每声道独占”。
//   3. 最后看 Calculate 与 FitNelderMead：理解冲激不变极点 + 101 频点极小极大拟合全过程。
// ============================================================================
using System.Collections.Concurrent;
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APxRT 10.0.0.17 实时计权与去加重滤波器完整复刻（覆盖全部 11 种 WtFilterType）。
/// 对应 APxRT.c：AnsiWeightingFilter (100127e0/10013b70)、CcirFilter (10013590)、
/// CCITTFilter (100128a0)、CMessageFilter (10013020)、DeemphasisFilter (10013a80)、
/// DeemphasisAwtFilter (10013980) 及 IirFromAnalogProto 单形优化器 (1000ad90/100097b0/10011710)。
/// </summary>
internal static class ApxAnsiWeighting
{
    // 模拟单节规格：Pole1/Pole2/Imaginary 均为模拟角频率（单位 rad/s，负实部表示稳定衰减）；
    // 若 Imaginary != 0 表示共轭复极点对 Pole1 ± j·Imaginary；若 Pole2 == 0 表示一阶实极点。
    private readonly record struct AnalogStage(double Pole1, double Pole2, int ZerosAtOrigin, double Imaginary = 0);
    // FittedSections：末尾有几节的分子 (B1, B2) 交由 Nelder-Mead 优化器拟合（CCITT 为 2 节即 4 维，其余为 1 节即 2 维）。
    private readonly record struct PrototypeSpec(AnalogStage[] Stages, int FittedSections, double ReferenceHz, double OverallGain);
    private readonly record struct Design(StreamingIirCascade.BiquadCoeffs[] Sections, double Gain);

    // 线程安全设计缓存：Nelder-Mead 优化耗时相对较长，相同 (采样率 Fs, 计权类型) 只需计算一次系数并永久复用。
    private static readonly ConcurrentDictionary<(int Rate, AnalyzerWeighting Weight), Design> Designs = new();

    // IEC 61672-1 / ANSI S1.4 标准模拟角频率极点（rad/s）：
    //   -76618.525 ≈ -2π × 12194.217 Hz（高频双极点）
    //   -129.427   ≈ -2π × 20.599 Hz（低频双极点）
    //   -4636.125 / -676.402 ≈ -2π × 737.86 Hz / -2π × 107.65 Hz（A 计权中频极点）
    //   -995.885   ≈ -2π × 158.49 Hz（B 计权中频极点）
    private static readonly AnalogStage AnsiHigh = new(-76618.52508695953, -76618.52508695953, 2);
    private static readonly AnalogStage AnsiLow = new(-129.42731529303637, -129.42731529303637, 0);
    private static readonly AnalogStage AnsiMidA = new(-4636.125122258764, -676.4015487589464, 2);
    private static readonly AnalogStage AnsiMidB = new(-995.8848711879644, 0, 1);

    private static PrototypeSpec? GetSpec(AnalyzerWeighting weighting) => weighting switch
    {
        AnalyzerWeighting.AWeighting => new([AnsiHigh, AnsiMidA, AnsiLow], 1, 1000.0, 1.0),
        AnalyzerWeighting.BWeighting => new([AnsiHigh, AnsiMidB, AnsiLow], 1, 1000.0, 1.0),
        AnalyzerWeighting.CWeighting => new([AnsiHigh, AnsiLow], 1, 1000.0, 1.0),
        AnalyzerWeighting.Ccir1k => new(
        [
            new(-25903.701161964338, -62675.17014007283, 1),
            new(-18743.746620223184, -18743.746620223184, 0, 62460.15671371604),
            new(-23615.535228758155, -23615.535228758155, 0, 36379.90898596716)
        ], 1, 1000.0, 1.0),
        AnalyzerWeighting.Ccir2k => new(
        [
            new(-25903.701161964338, -62675.17014007283, 1),
            new(-18743.746620223184, -18743.746620223184, 0, 62460.15671371604),
            new(-23615.535228758155, -23615.535228758155, 0, 36379.90898596716)
        ], 1, 2000.0, 1.0),
        // APxRT 100128a0 CCITTFilter: 6 sections, 2 dynamically fitted numerators, ref = 800 Hz.
        AnalyzerWeighting.Ccitt => new(
        [
            new(-4257.61235457667, -585.846148593471, 2),
            new(-1125.81740971204, -1125.81740971204, 2, 1707.37194927851),
            new(-2921.37811768207, -2921.37811768207, 0, 5845.69608723553),
            new(-5282.91893850458, -5282.91893850458, 0, 14421.9191513711),
            new(-3853.72378407296, -3853.72378407296, 0, 21107.1711110092),
            new(-3788.88180907736, -3788.88180907736, 0, 26107.7485960876)
        ], 2, 800.0, 1.0),
        // APxRT 10013020 CMessageFilter: 4 sections, 1 dynamically fitted numerator, ref = 1000 Hz.
        AnalyzerWeighting.CMessage => new(
        [
            new(-4017.0, -4017.0, 2, 21575.0),
            new(-1502.0, -1502.0, 1, 1267.0),
            new(-2439.0, -2439.0, 0, 5336.0),
            new(-4690.0, -4690.0, 0, 15267.0)
        ], 1, 1000.0, 1.0),
        // APxRT 10013a80 DeemphasisFilter: 1 section, pole -1/tau, ref = 0 Hz (DC).
        AnalyzerWeighting.Deemphasis50us => new([new(-1.0 / 50e-6, 0, 0)], 1, 0.0, 1.0),
        AnalyzerWeighting.Deemphasis75us => new([new(-1.0 / 75e-6, 0, 0)], 1, 0.0, 1.0),
        // APxRT 10013980 DeemphasisAwtFilter: 3 A-wt sections + 1 De-emphasis pole, ref = 1000 Hz, overall gain 0.9541 / 0.9047.
        // 注：0.9541 ≈ 1/√(1 + (2π·1000·50µs)²)，0.9047 ≈ 1/√(1 + (2π·1000·75µs)²)，
        // 表示在 1 kHz 处 A 计权为 0 dB 而去加重级本身已有轻微衰减。
        AnalyzerWeighting.Deemphasis50usA => new([AnsiHigh, AnsiMidA, AnsiLow, new(-1.0 / 50e-6, 0, 0)], 1, 1000.0, 0.9541),
        AnalyzerWeighting.Deemphasis75usA => new([AnsiHigh, AnsiMidA, AnsiLow, new(-1.0 / 75e-6, 0, 0)], 1, 1000.0, 0.9047),
        _ => null
    };

    // 给每条信号通路创建独立的滤波状态。相同采样率和计权可以共用系数，不能共用某一声道的历史样本。
    internal static StreamingIirCascade Create(AnalyzerWeighting weighting, int sampleRate)
    {
        if (weighting == AnalyzerWeighting.Flat || sampleRate <= 0)
            return StreamingIirCascade.Bypass();

        var spec = GetSpec(weighting);
        if (spec is null)
            return StreamingIirCascade.CreateWeightingFilter(weighting, sampleRate);

        var design = Designs.GetOrAdd((sampleRate, weighting), static key => Calculate(key.Rate, GetSpec(key.Weight)!.Value));
        return new StreamingIirCascade(design.Sections, design.Gain, useApxStateOrder: true);
    }

    // 输入 frequencyHz（Hz），返回模拟原型在该频率的归一化稳态功率响应 |H(j·2πf)|²（线性功率比，无量纲）。
    /// <summary>按 APxRT 模拟原型精确计算任意计权在指定频率处的归一化功率响应 |H(jω)|²。</summary>
    internal static double EvaluateAnalogPowerGain(double frequencyHz, AnalyzerWeighting weighting)
    {
        if (weighting == AnalyzerWeighting.Flat) return 1.0;
        var spec = GetSpec(weighting);
        if (spec is null) return 1.0;
        double refPow = EvaluateAnalogRawPower(spec.Value.Stages, spec.Value.ReferenceHz * Math.Tau);
        if (refPow <= 0) return 0.0;
        double pow = EvaluateAnalogRawPower(spec.Value.Stages, frequencyHz * Math.Tau);
        double gainSq = spec.Value.OverallGain * spec.Value.OverallGain;
        return (pow / refPow) * gainSq;
    }

    // 在虚轴 s = jΩ（Ω = 2πf，rad/s）上直接求所有模拟零极点节的乘积模平方 |H(jΩ)|²。
    private static double EvaluateAnalogRawPower(AnalogStage[] stages, double omega)
    {
        var s = new Complex(0, omega);
        Complex h = Complex.One;
        foreach (var p in stages)
        {
            Complex den = s - new Complex(p.Pole1, p.Imaginary);
            if (p.Pole2 != 0) den *= s - new Complex(p.Pole2, -p.Imaginary);
            Complex num = p.ZerosAtOrigin switch { 2 => s * s, 1 => s, _ => Complex.One };
            h *= num / den;
        }
        return Power(h);
    }

    // 目标是让数字滤波器在 20 Hz ~ Fs/2 的 101 个对数频点上的相对功率响应紧贴模拟原型。
    private static Design Calculate(int rate, PrototypeSpec spec)
    {
        var prototype = spec.Stages;
        int fittedCount = spec.FittedSections;
        int fixedCount = prototype.Length - fittedCount;
        var sections = new StreamingIirCascade.BiquadCoeffs[prototype.Length];
        double dt = 1d / rate; // 采样间隔 Δt = 1 / Fs（单位：秒）

        // 【步骤 1】模拟极点按冲激不变映射 z = exp(p · Δt)；
        // 前 fixedCount 节按原点零点个数设数字零点 (1 - z⁻¹)^m，后 fittedCount 节分子 (B1, B2) 先置 0 待优化。
        for (int i = 0; i < prototype.Length; i++)
        {
            var stage = prototype[i];
            double a1, a2;
            if (stage.Imaginary != 0)
            {
                var pole = Complex.Exp(new Complex(stage.Pole1, stage.Imaginary) * dt);
                a1 = -2 * pole.Real;
                a2 = Power(pole);
            }
            else
            {
                double pole1 = Math.Exp(stage.Pole1 * dt);
                double pole2 = stage.Pole2 == 0 ? 0 : Math.Exp(stage.Pole2 * dt);
                a1 = -(pole1 + pole2);
                a2 = pole1 * pole2;
            }
            if (i < fixedCount)
            {
                sections[i] = new(1, -stage.ZerosAtOrigin, stage.ZerosAtOrigin == 2 ? 1 : 0, a1, a2);
            }
            else
            {
                sections[i] = new(1, 0, 0, a1, a2);
            }
        }

        // 【步骤 2】在 20 Hz ~ Fs/2 之间按对数均匀取 101 个锚点频率，预计算模拟目标功率与当前基础数字功率。
        // APxRT 1000ad90 compares 101 logarithmic frequencies from 20 Hz through Nyquist.
        const int lastPoint = 100;
        const double anchor = 20 * Math.Tau;
        double ratio = Math.PI * rate / anchor;
        var target = new (Complex Z, Complex Z2, double AnalogPower, double DigitalPower)[lastPoint + 1];
        var reference = Response(spec.ReferenceHz * Math.Tau);
        for (int i = 0; i <= lastPoint; i++)
        {
            var point = Response(anchor * Math.Pow(ratio, i / (double)lastPoint));
            target[i] = (point.Z, point.Z2, point.AnalogPower / reference.AnalogPower, point.DigitalPower / reference.DigitalPower);
        }

        // 1000ad90 L7205-7217: 用 Nyquist 频点的幅值比初始化所有待拟合节的 (b1, b2) = (seed, -seed)
        // 直观解释：在 Nyquist 处 z = -1, z² = 1，分子 1 + b1·(-1) + b2·1 = 1 - 2·seed = edgeGain，
        // 刚好让优化起点就在高频端点精准贴合模拟值，避免陷入不良局部最优。
        double edgeGain = Math.Sqrt(target[^1].AnalogPower / target[^1].DigitalPower);
        double seed = (1 - edgeGain) / 2;
        int dim = fittedCount * 2;
        var start = new double[dim];
        for (int s = 0; s < fittedCount; s++)
        {
            start[2 * s] = seed;
            start[2 * s + 1] = -seed;
        }

        var fitted = FitNelderMead(start, Score);
        for (int s = 0; s < fittedCount; s++)
        {
            sections[fixedCount + s] = sections[fixedCount + s] with
            {
                B1 = fitted[2 * s],
                B2 = fitted[2 * s + 1]
            };
        }

        // 【步骤 3】计算最终数字滤波器在 ReferenceHz 处的幅度增益，反算出使该点等于 OverallGain 的总缩放系数。
        double gain = 1;
        for (int i = 0; i < sections.Length; i++)
        {
            var c = sections[i];
            var numerator = c.B1 * reference.Z + Complex.One + c.B2 * reference.Z2;
            var denominator = c.A1 * reference.Z + Complex.One + c.A2 * reference.Z2;
            gain *= Math.Sqrt(Power(numerator) / Power(denominator));
        }
        return new(sections, spec.OverallGain / gain);

        // 目标函数：评估候选分子系数 x 在 101 个频点上的最大绝对 dB 偏差（单位：dB，越小越贴合模拟曲线）。
        double Score(double[] x)
        {
            double refNumPow = 1.0;
            for (int s = 0; s < fittedCount; s++)
                refNumPow *= Power(Complex.One + x[2 * s] * reference.Z + x[2 * s + 1] * reference.Z2);
            double inverseReference = 1.0 / refNumPow;
            double worst = 0;
            foreach (var point in target)
            {
                double numPow = 1.0;
                for (int s = 0; s < fittedCount; s++)
                    numPow *= Power(Complex.One + x[2 * s] * point.Z + x[2 * s + 1] * point.Z2);
                double error = Math.Abs(10 * Math.Log10(point.DigitalPower * numPow * inverseReference / point.AnalogPower));
                if (error > worst) worst = error;
            }
            return worst;
        }

        (Complex Z, Complex Z2, double AnalogPower, double DigitalPower) Response(double omega)
        {
            var s = new Complex(0, omega);
            var z = Complex.FromPolarCoordinates(1, -omega * dt);
            var z2 = z * z;
            Complex analog = Complex.One, digital = Complex.One;
            for (int i = 0; i < sections.Length; i++)
            {
                var p = prototype[i];
                var c = sections[i];
                Complex analogDenominator = s - new Complex(p.Pole1, p.Imaginary);
                if (p.Pole2 != 0) analogDenominator *= s - new Complex(p.Pole2, -p.Imaginary);
                Complex analogNumerator = p.ZerosAtOrigin switch { 2 => s * s, 1 => s, _ => Complex.One };
                analog *= analogNumerator / analogDenominator;
                digital *= (Complex.One + c.B1 * z + c.B2 * z2) / (Complex.One + c.A1 * z + c.A2 * z2);
            }
            return (z, z2, Power(analog), Power(digital));
        }
    }

    private static double Power(Complex value) => value.Real * value.Real + value.Imaginary * value.Imaginary;

    // 通用 N 维 Nelder-Mead 单形（变形虫）无梯度优化器：
    //   在 N 维参数空间维护 N+1 个顶点构成的单形，每轮迭代把目标值最差的顶点沿其余顶点质心做
    //   反射（Reflection）→ 扩张（Expansion）→ 外/内收缩（Contraction）→ 整体向最优点萎缩（Shrink），
    //   直到所有顶点函数值的样本方差收敛到 < 1e-18 或达到 5000 轮上限。
    // （严格对齐 APxRT 10011710 / 100115b0：索引跟踪 best/secondWorst/worst、无排序、shrink 不更新 best）
    private static double[] FitNelderMead(double[] start, Func<double[], double> score)
    {
        int n = start.Length;
        int m = n + 1;
        var vertices = new double[m][];
        var values = new double[m];

        vertices[0] = (double[])start.Clone();
        values[0] = score(vertices[0]);
        int bestIdx = 0, worstIdx = 0, secondWorstIdx = 0;
        double bestVal = values[0], worstVal = values[0], secondWorstVal = values[0];

        for (int i = 1; i < m; i++)
        {
            var pt = (double[])start.Clone();
            pt[i - 1] = pt[i - 1] == 0.0 ? 0.00025 : pt[i - 1] * 1.05;
            vertices[i] = pt;
            double f = score(pt);
            values[i] = f;
            if (bestVal <= f)
            {
                if (f <= worstVal)
                {
                    if (secondWorstVal < f && f < worstVal)
                    {
                        secondWorstVal = f;
                        secondWorstIdx = i;
                    }
                }
                else
                {
                    secondWorstVal = worstVal;
                    secondWorstIdx = worstIdx;
                    worstVal = f;
                    worstIdx = i;
                }
            }
            else
            {
                bestVal = f;
                bestIdx = i;
            }
        }

        static double SampleVariance(double[] f)
        {
            double f0 = f[0];
            double sum = 0.0, sumSq = 0.0;
            for (int i = 1; i < f.Length; i++)
            {
                double d = f[i] - f0;
                sum += d;
                sumSq += d * d;
            }
            return Math.Abs((sumSq - sum * sum / f.Length) / (f.Length - 1));
        }

        double variance = SampleVariance(values);
        int iter = 1;
        var centroid = new double[n];
        var reflected = new double[n];
        var expanded = new double[n];
        var contracted = new double[n];

        while (variance >= 1e-18 && iter <= 5000)
        {
            Array.Clear(centroid);
            for (int i = 0; i < m; i++)
            {
                if (i == worstIdx) continue;
                var vi = vertices[i];
                for (int j = 0; j < n; j++) centroid[j] += vi[j];
            }
            for (int j = 0; j < n; j++)
            {
                centroid[j] /= n;
                reflected[j] = 2.0 * centroid[j] - vertices[worstIdx][j];
            }

            double fRefl = score(reflected);
            if (bestVal <= fRefl && fRefl < secondWorstVal)
            {
                Array.Copy(reflected, vertices[worstIdx], n);
                values[worstIdx] = fRefl;
                int prevSec = secondWorstIdx;
                worstVal = secondWorstVal;
                worstIdx = secondWorstIdx;
                secondWorstVal = bestVal;
                secondWorstIdx = bestIdx;
                for (int i = 0; i < m; i++)
                {
                    if (i != bestIdx && i != prevSec && secondWorstVal < values[i])
                    {
                        secondWorstVal = values[i];
                        secondWorstIdx = i;
                    }
                }
            }
            else if (fRefl < bestVal)
            {
                for (int j = 0; j < n; j++)
                    expanded[j] = (centroid[j] - vertices[worstIdx][j]) * 2.0 + centroid[j];
                double fExp = score(expanded);
                bestIdx = worstIdx;
                int prevSec = secondWorstIdx;
                if (fRefl <= fExp)
                {
                    Array.Copy(reflected, vertices[worstIdx], n);
                    values[worstIdx] = fRefl;
                    bestVal = fRefl;
                }
                else
                {
                    Array.Copy(expanded, vertices[worstIdx], n);
                    values[worstIdx] = fExp;
                    bestVal = fExp;
                }
                worstIdx = secondWorstIdx;
                worstVal = secondWorstVal;
                secondWorstVal = bestVal;
                secondWorstIdx = bestIdx;
                for (int i = 0; i < m; i++)
                {
                    if (i != bestIdx && i != prevSec && secondWorstVal < values[i])
                    {
                        secondWorstVal = values[i];
                        secondWorstIdx = i;
                    }
                }
            }
            else
            {
                bool doShrink = false;
                if (fRefl >= secondWorstVal)
                {
                    if (worstVal <= fRefl)
                    {
                        for (int j = 0; j < n; j++)
                            contracted[j] = (vertices[worstIdx][j] + centroid[j]) / 2.0;
                        double fIc = score(contracted);
                        if (worstVal <= fIc)
                        {
                            doShrink = true;
                        }
                        else
                        {
                            Array.Copy(contracted, vertices[worstIdx], n);
                            values[worstIdx] = fIc;
                            worstVal = fIc;
                            if (fIc <= secondWorstVal)
                            {
                                if (fIc < bestVal)
                                {
                                    bestIdx = worstIdx;
                                    bestVal = fIc;
                                }
                                int prevSec = secondWorstIdx;
                                worstVal = secondWorstVal;
                                worstIdx = secondWorstIdx;
                                secondWorstVal = bestVal;
                                secondWorstIdx = bestIdx;
                                for (int i = 0; i < m; i++)
                                {
                                    if (i != bestIdx && i != prevSec && secondWorstVal < values[i])
                                    {
                                        secondWorstVal = values[i];
                                        secondWorstIdx = i;
                                    }
                                }
                            }
                        }
                    }
                    else
                    {
                        for (int j = 0; j < n; j++)
                            contracted[j] = (reflected[j] + centroid[j]) / 2.0;
                        double fOc = score(contracted);
                        if (fRefl <= fOc)
                        {
                            doShrink = true;
                        }
                        else
                        {
                            Array.Copy(contracted, vertices[worstIdx], n);
                            values[worstIdx] = fOc;
                            worstVal = fOc;
                            if (fOc <= secondWorstVal)
                            {
                                if (fOc < bestVal)
                                {
                                    bestIdx = worstIdx;
                                    bestVal = fOc;
                                }
                                int prevSec = secondWorstIdx;
                                worstVal = secondWorstVal;
                                worstIdx = secondWorstIdx;
                                secondWorstVal = bestVal;
                                secondWorstIdx = bestIdx;
                                for (int i = 0; i < m; i++)
                                {
                                    if (i != bestIdx && i != prevSec && secondWorstVal < values[i])
                                    {
                                        secondWorstVal = values[i];
                                        secondWorstIdx = i;
                                    }
                                }
                            }
                        }
                    }
                }
                else
                {
                    doShrink = true;
                }

                if (doShrink)
                {
                    secondWorstVal = bestVal;
                    worstVal = bestVal;
                    secondWorstIdx = bestIdx;
                    worstIdx = bestIdx;
                    for (int i = 0; i < m; i++)
                    {
                        if (i == bestIdx) continue;
                        var vi = vertices[i];
                        var vb = vertices[bestIdx];
                        for (int j = 0; j < n; j++)
                            vi[j] = (vb[j] + vi[j]) / 2.0;
                        double f = score(vi);
                        values[i] = f;
                        if (worstVal < f)
                        {
                            secondWorstVal = worstVal;
                            secondWorstIdx = worstIdx;
                            worstVal = f;
                            worstIdx = i;
                        }
                        if (secondWorstVal < f && f < worstVal)
                        {
                            secondWorstVal = f;
                            secondWorstIdx = i;
                        }
                    }
                }
            }

            variance = SampleVariance(values);
            iter++;
        }

        return vertices[bestIdx];
    }
}

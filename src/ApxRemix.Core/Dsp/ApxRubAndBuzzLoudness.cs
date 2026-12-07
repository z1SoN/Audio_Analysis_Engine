// ============================================================================
// 《模块导读》Dsp/ApxRubAndBuzzLoudness.cs —— Rub & Buzz 心理声学感知响度（Zwicker/Bark）与倒谱谐波结构（EHS）模型
// ============================================================================
// 【在内核中的定位】
// - 上游：RubAndBuzzAnalyzer.ComputeSliceLoudnessPhons() 与产线扬声器异音感知判据模块。
// - 下游：纯数学心理声学模型库，仅依赖 StreamingIirCascade、FftEngine 与 SequenceTransform。
// - 解决的核心问题：物理电信号上的异音幅度相同，在不同频段和不同背景声掩蔽下，人耳听到的刺耳程度截然不同。
//   本模块把客观频谱映射为人耳主观“可听异音响度（Sone）”与“周期性异音谐波结构强度（EHS）”，避免产线误杀或漏检。
//
// 【直观类比 -> 听觉生理与数学流水线】
// - 想象声波穿过耳朵的 5 个关卡：
//   1. 外耳/中耳滤波（ApplyEarWeighting）：耳道在 ~3.3 kHz 存在自然共振放大（+6.5 dB），两端衰减；
//   2. 耳蜗基底膜临界频带分桶（ApplyAuditoryFilterBands）：人耳对频率不是线性分辨，而是按 Bark 尺度
//      z = 7·arcsinh(f / 650) 分成等宽的临界频带（此处细分至 0.25 Bark）；
//   3. 非对称频率掩蔽扩散（ApplyFrequencySpreading）：低频强音向高频侧的掩蔽拖尾远比向低频侧平缓，
//      且电平越高向上掩蔽越强（模拟耳蜗行波特性）；
//   4. 特定响度与总响度积分（CalculateLoudness / CalculatePartialLoudness）：遵循 Zwicker 幂律压缩（指数 0.23），
//      结合安静听阈与内耳生理底噪，给出绝对总响度（Sone）或相对良品的“多余异音部分响度”；
//   5. 误差谐波结构（CalculateErrorHarmonicStructure, EHS）：对数谱再做 IFFT 得到“倒谱（Cepstrum）”，
//      专门捕捉由周期性擦圈激起的一排等间距高次谐波梳状结构！
//
// 【初学者推荐阅读顺序】
// 1. 顺着听觉链依次阅读 ApplyEarWeighting → ConvertFrequencyAxisToBarkAxis → ApplyAuditoryFilterBands →
//    ApplyFrequencySpreading → CalculateLoudness；
// 2. 再读 CalculatePartialLoudness，体会如何对比“被测扬声器”与“掩蔽参考”算出异音到底多响；
// 3. 最后读 CalculateErrorHarmonicStructure，理解“频谱的频谱（倒谱）”为何能从噪声里揪出周期性异音。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 Rub &amp; Buzz 感知响度模型独立复刻（对齐 <c>AudioPrecision.Processing.Measurements.RubAndBuzzLoudness.PerceputalModels</c>）。
/// 包含外耳/中耳频响计权、Bark 临界频带划分（0.25 Bark 步进）、内耳本底噪声、非对称频率掩蔽扩散、
/// ISO/Zwicker 特定响度与总响度（Sone）、部分响度及误差谐波结构（EHS）。
/// </summary>
public static class ApxRubAndBuzzLoudness
{
    // 外耳与中耳声学传递函数计权（Terhardt 经典经验公式）：
    // A(f_kHz) [dB] = -2.184·f^(-0.8) + 6.5·exp(-0.6·(f - 3.3)^2) - 0.001·f^3.6
    // 其中中间高斯项刻画人耳外耳道 ~3.3 kHz 处的共振增强（对高频擦音极其敏感的原因之一）。
    // 输入 spectrum 为单边线性幅度谱，输出为经人耳前置滤波后的线性幅度谱。
    public static double[] ApplyEarWeighting(ReadOnlySpan<double> spectrum, double sampleRate)
    {
        if (spectrum.IsEmpty) return [];
        if (!double.IsFinite(sampleRate) || sampleRate <= 0.0) return spectrum.ToArray();
        double df = sampleRate / (2.0 * spectrum.Length);
        var result = new double[spectrum.Length];
        for (int i = 0; i < spectrum.Length; i++)
        {
            double fKhz = i * df / 1000.0;
            double db = -2.184 * Math.Pow(fKhz, -0.8)
                + 6.5 * Math.Exp(-0.6 * Math.Pow(fKhz - 3.3, 2.0))
                - 0.001 * Math.Pow(fKhz, 3.6);
            result[i] = spectrum[i] * Math.Pow(10.0, db / 20.0);
        }
        return result;
    }

    // 反双曲正弦 arcsinh(x) = ln(x + √(x² + 1))，用于线性频率 Hz 到听觉 Bark 尺度的非线性映射。
    public static double HArcsin(double x) => Math.Log(x + Math.Sqrt(x * x + 1.0));

    // 将线性频率轴（Hz）映射至听觉 Bark 临界频带轴：z(f) = 7 · arcsinh(f / 650)（单位 Bark）。
    // 低频处（< 500 Hz）近乎线性，高频处近乎对数，精确对应耳蜗基底膜上等距神经纤维的频率排布。
    public static double[] ConvertFrequencyAxisToBarkAxis(ReadOnlySpan<double> freqAxis)
    {
        var bark = new double[freqAxis.Length];
        for (int i = 0; i < freqAxis.Length; i++)
            bark[i] = Math.Max(0.0, 7.0 * HArcsin(freqAxis[i] / 650.0));
        return bark;
    }

    // 反算每个 0.25 Bark 子带对应的物理中心频率（Hz）：f = 650 · sinh(z_mid / 7)，覆盖 80 Hz–18 kHz 听觉范围。
    public static double[] FindCenterFrequencyOfBarkSubdivisions(int numSubdivisions)
    {
        if (numSubdivisions <= 0) return [];
        var centers = new double[numSubdivisions];
        const double step = 0.25;
        var bounds = ConvertFrequencyAxisToBarkAxis([80.0, 18000.0]);
        for (int i = 0; i < numSubdivisions; i++)
        {
            double lo = bounds[0] + i * step;
            double hi = Math.Min(bounds[0] + (i + 1) * step, bounds[1]);
            double mid = 0.5 * (hi - lo) + lo;
            centers[i] = 650.0 * Math.Sinh(mid / 7.0);
        }
        return centers;
    }

    // 听觉临界滤波器组分桶：将 91.7 Hz–17.7 kHz 内的单边频谱按每 0.25 Bark 一档（从 1 Bark 起）累加合并。
    public static double[] ApplyAuditoryFilterBands(ReadOnlySpan<double> freqAxis, ReadOnlySpan<double> inputSpectrum)
    {
        if (freqAxis.IsEmpty) return [];
        var bark = ConvertFrequencyAxisToBarkAxis(freqAxis);
        int count = (int)Math.Ceiling(4.0 * (bark[^1] - 1.0));
        if (count <= 0) return [];
        var bands = new double[count];
        for (int i = 0; i < inputSpectrum.Length; i++)
        {
            if (freqAxis[i] < 91.7 || freqAxis[i] > 17700.0) continue;
            int idx = (int)Math.Min((bark[i] - 1.0) * 4.0, count - 1);
            if (idx >= 0) bands[idx] += inputSpectrum[i];
        }
        return bands;
    }

    // 生成内耳生理本底噪声曲线（随频率降低而上升，刻画低频段人耳自身血液/肌肉微弱噪声对静听阈的限制）。
    public static double[] GenerateInnerEarNoise(int numBarkSubBands)
    {
        var noise = new double[numBarkSubBands];
        var centers = FindCenterFrequencyOfBarkSubdivisions(numBarkSubBands);
        for (int i = 0; i < numBarkSubBands; i++)
            noise[i] = 1.4560000000000002 * Math.Pow(centers[i] / 1000.0, -0.8);
        return noise;
    }

    // 非对称频率掩蔽扩散（耳蜗激励图 Excitation Pattern）：
    // 对每个 0.25 Bark 子带 j，其声能按非对称三角斜率向其他子带 i 扩散：
    // - 向低频侧（i < j）：斜率恒陡峭（lowerSlope = +27 dB/Bark，高频很难掩蔽低频）；
    // - 向高频侧（i >= j）：斜率取决于频率和声压级 upperSlope = min(0, -24 - 230/f_j + 0.2·L_dB)，
    //   声级 L_dB 越大斜率越平缓（强低频很容易掩蔽上方高频！）；
    // - 跨频带叠加采用非线性的 p = 0.4 幂律求和（(Σ spread^p)^(1/p)），最后用第二重循环做归一化以保持标度一致。
    public static double[] ApplyFrequencySpreading(ReadOnlySpan<double> barkBands)
    {
        if (barkBands.IsEmpty) return [];
        const double lowerSlope = 27.0;
        const double barkStep = 0.25;
        const double p = 0.4;
        int n = barkBands.Length;
        var excitation = new double[n];
        var centers = FindCenterFrequencyOfBarkSubdivisions(n);

        for (int i = 0; i < n; i++)
        {
            double sum = 0.0;
            for (int j = 0; j < n; j++)
            {
                double levelDb = 20.0 * Math.Log10(barkBands[j]);
                double upperSlope = Math.Min(0.0, -24.0 - 230.0 / centers[j] + 0.2 * levelDb);
                double spread = Math.Pow(10.0, 0.1 * (levelDb + barkStep * (i - j) * (i < j ? lowerSlope : upperSlope)));
                sum += Math.Pow(spread, p);
            }
            excitation[i] = Math.Pow(sum, 1.0 / p);
        }

        for (int k = 0; k < n; k++)
        {
            double normSum = 0.0;
            for (int l = 0; l < n; l++)
            {
                double upperSlope = Math.Min(0.0, -24.0 - 230.0 / centers[l]);
                double spread = Math.Pow(10.0, 0.1 * (barkStep * (k - l) * (k < l ? lowerSlope : upperSlope)));
                normSum += Math.Pow(spread, p);
            }
            excitation[k] /= Math.Pow(normSum, 1.0 / p);
        }
        return excitation;
    }

    // Zwicker / ISO 532B 特定响度（Specific Loudness, sone/Bark）与总响度（Total Loudness, sone）计算：
    // - excitations：经频率扩散后的各 0.25 Bark 子带激励强度；
    // - eTq：安静听阈激励（Threshold in Quiet）；thresholds：听觉掩蔽因子 s(f)；
    // - 压缩指数 alpha = 0.23（Steven 幂律：声强增加 10 dB 约等于主观响度翻倍），
    //   末尾将所有子带正向特定响度累加并乘以子带积分系数（≈ 0.22018）即得总响度 totalLoudness（单位 Sone）。
    public static double[] CalculateLoudness(ReadOnlySpan<double> excitations, out double[] thresholds, out double totalLoudness)
    {
        totalLoudness = 0.0;
        if (excitations.IsEmpty)
        {
            thresholds = [];
            return [];
        }
        int n = excitations.Length;
        var centers = FindCenterFrequencyOfBarkSubdivisions(n);
        const double alpha = 0.23;
        const double c = 1.07664;
        var specific = new double[n];
        thresholds = new double[n];
        for (int i = 0; i < n; i++)
        {
            double eTq = Math.Pow(10.0, 0.364 * Math.Pow(centers[i] / 1000.0, -0.8));
            thresholds[i] = Math.Pow(10.0, 0.1 * (-2.0 - 2.05 * Math.Atan(centers[i] / 4000.0)
                - 0.75 * Math.Atan(Math.Pow(centers[i] / 1600.0, 2.0))));
            specific[i] = c * Math.Pow(eTq / (thresholds[i] * 10000.0), alpha)
                * (Math.Pow(1.0 - thresholds[i] + thresholds[i] * (excitations[i] / 4.0000000000000007e-10) / eTq, alpha) - 1.0);
            if (double.IsFinite(specific[i]))
                totalLoudness += Math.Max(0.0, specific[i]);
        }
        totalLoudness *= 0.22018348623853212;
        return specific;
    }

    // 部分响度（Partial Loudness）：计算存在背景/参考激励 eRef 掩蔽时，被测响应 eResp 中超出的“可感知异音特定响度”。
    // 物理含义：当 eResp 仅略高于 eRef 时，系数 beta 接近 1，背景声产生强掩蔽使部分响度趋近 0；
    // 当机械异音在某 Bark 频带显著突出（eResp >> eRef）时，beta → 0 掩蔽解除，异音响度清晰暴露。
    public static double[] CalculatePartialLoudness(ReadOnlySpan<double> eResp, ReadOnlySpan<double> eRef,
        ReadOnlySpan<double> earNoiseCurve, ReadOnlySpan<double> threshResp, ReadOnlySpan<double> threshRef)
    {
        int n = eResp.Length;
        if (n == 0 || eRef.Length != n || earNoiseCurve.Length != n || threshResp.Length != n || threshRef.Length != n)
            return [];
        const double c = 0.107664;
        var result = new double[n];
        for (int i = 0; i < n; i++)
        {
            double beta = Math.Exp(-1.5 * (eResp[i] - eRef[i]) / eRef[i]);
            result[i] = c * Math.Pow(earNoiseCurve[i] / threshResp[i], 0.23)
                * (Math.Pow(1.0 + Math.Max(threshResp[i] * eResp[i] - threshRef[i] * eRef[i], 0.0)
                    / (earNoiseCurve[i] + threshRef[i] * eRef[i] * beta), 0.23) - 1.0);
        }
        return result;
    }

    // 误差谐波结构（EHS, Error Harmonic Structure）—— 基于倒谱（Cepstrum）的周期性异音检测指标：
    // 为什么用倒谱？扬声器每次振膜运动到极值发生一次擦碰，就会在频谱上产生一排间距严格等于激励频率 f_stim 的
    // 高次谐波“梳齿”。对幅度谱取对数（把乘性包络变成加性慢趋势）→ 零相高通去掉平滑频响轮廓 → 加 Hann 窗做 IFFT
    // 得到“倒谱（Cepstrum）”，这排等间距梳齿的能量就会全部汇聚到倒频率 targetQuef = Fs / (2 · f_stim) 处形成尖峰！
    // 若该峰高于全倒谱 RMS 且经高频（> 1 kHz）听觉敏感度修正后，即输出 EHS 强度读数。
    public static double CalculateErrorHarmonicStructure(ReadOnlySpan<double> inputSpectrum, double sampleRate, double stimulusHz)
    {
        if (inputSpectrum.IsEmpty) return 0.0;
        int n = inputSpectrum.Length;
        // 1. 取自然对数谱并去均值
        var logSpec = new double[n];
        double mean = 0.0;
        for (int i = 0; i < n; i++)
        {
            logSpec[i] = Math.Log(inputSpectrum[i] + double.Epsilon);
            mean += logSpec[i];
        }
        mean /= n;
        for (int i = 0; i < n; i++) logSpec[i] -= mean;

        // 2. 零相 4 阶高通滤除扬声器本身的平滑频响轮廓，只保留快速起伏的谐波梳齿
        var hp4 = StreamingIirCascade.CreateButterworthHighPass(4, 100.0, 48000);
        ZeroPhaseButterworthHp4(hp4, logSpec);

        // 3. 加 Hann 窗后做逆 FFT 求取倒谱幅值 |IFFT(logSpec)|，再高通滤除低倒频慢包络
        var win = FftEngine.CreateWindow(n, FftWindowType.Hann).Coefficients;
        var buf = new Complex[n];
        for (int i = 0; i < n; i++) buf[i] = new Complex(logSpec[i] * win[i], 0.0);
        SequenceTransform.Inverse(buf);

        var cepstrum = new double[n];
        for (int i = 0; i < n; i++) cepstrum[i] = buf[i].Magnitude;
        hp4.Reset();
        ZeroPhaseButterworthHp4(hp4, cepstrum);

        // 4. 在对应基音周期的倒频率位置 targetQuef 邻域搜索主峰，并进行高频衰减加权与 RMS 显著性判决
        int targetQuef = (int)(sampleRate / (stimulusHz * 2.0));
        if (targetQuef < 5 || targetQuef >= n / 2) return 0.0;

        double peak = cepstrum[targetQuef];
        int halfWidth = SequenceTransform.HalfWidth(FftWindowType.Hann);
        int end = Math.Min(n / 2, targetQuef + halfWidth);
        for (int m = targetQuef; m < end; m++)
            if (cepstrum[m] >= peak) peak = cepstrum[m];

        if (stimulusHz > 1000.0)
            peak *= Math.Pow(-5.2631578947368424e-5 * (stimulusHz - 1000.0) + 1.0, 3.0);

        double sumSq = 0.0;
        for (int i = 0; i < n; i++) sumSq += cepstrum[i] * cepstrum[i];
        if (!(peak > Math.Sqrt(sumSq / n))) return 0.0;
        return peak * sampleRate / 192000.0;
    }

    // 前后双向零相位 4 阶 Butterworth 高通滤波（对齐 APx500 实现细节：正反向两次扫描共享同一滤波器状态而不做中间复位）。
    private static void ZeroPhaseButterworthHp4(StreamingIirCascade filter, double[] data)
    {
        // APx PerceputalModels.CalculateErrorHarmonicStructure (Om.decompiled.cs:24717-24736):
        // forward pass and reversed pass share the same filter instance without intermediate Reset().
        filter.ProcessInPlace(data);
        Array.Reverse(data);
        filter.ProcessInPlace(data);
        Array.Reverse(data);
    }
}

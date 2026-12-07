// ============================================================================
// 《模块导读：ApxMoveToBinCenter.cs —— FFT 频格中心同步重采样（消除频谱泄漏）》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：异步采集到的一段时域录音（如手机、蓝牙耳机、独立播放器回放测试音，其晶振时钟与
//      分析仪时钟存在数十至数百 ppm 偏差，导致主频没有恰好落在 FFT 整数频格中心）。
//    - 下游：多音分析（Multitone）或无窗（矩形窗）高动态范围 FFT 频谱仪。
//    - 核心职责：通过微小比例（±3% 以内）的高精度重采样，把主音及其所有整倍谐波同步“拉正”到
//      FFT 整数频格中心，从而无需加宽主瓣的窗函数即可实现零频谱泄漏分析。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：用固定长度的尺子去量一串正弦波，如果尺子里恰好装下整数个波峰（如 100.000 个周期），
//      首尾拼成圆环时严丝合缝，FFT 谱线像针一样细；若装下 100.3 个周期，首尾拼接出现断崖，
//      能量就会像裙摆一样向四周频格泄漏，把 -110 dB 的谐波彻底淹没。把采样时钟微调 100/100.3 倍，
//      尺子里就重新严丝合缝地装下整 100 个周期。
//    - 数学模型：
//      (a) 粗定位 + 亚频格质心：用 BlackmanHarris4 加窗 FFT 定位峰值频格 peakBin（忽略 DC 附近 <= 4 bin），
//          对其主瓣功率谱求能量质心得到精确小数频格 exactBin；
//      (b) 重采样步进比：ratio = peakBin / exactBin ∈ [0.97, 1.03]；
//          当新序列按步长 ratio 取样 y[i] = x(i · ratio) 时，原频率 f_exact 被缩放至
//              f_new = f_exact · ratio = (exactBin · Δf) · (peakBin / exactBin) = peakBin · Δf（严格整数频格！）；
//      (c) 抗混叠核：64 相 × 140 抽头 Kaiser 窗（β = 14，阻带抑制 > 120 dB，归一化截止 0.94）多相 Sinc 表，
//          在相邻 4 个相位行间用 4 点重心拉格朗日插值计算任意小数相位核，兼顾极高信噪比与计算速度。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 CalculateMinimumAcqLength 与 IsFrequencyWithinTolerance，了解前置条件与 ±3% 同步容差；
//    (2) 再看 ComputeFrequencyRatio 与 MoveToBinCenter，理顺“测频偏 -> 求 ratio -> 重采样”三步曲；
//    (3) 最后精读 Resample 与 BuildPolyphaseSincTable，理解多相滤波器 + 4 点拉格朗日相位插值。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 <c>MoveToBinCenterLibrary</c> 独立复刻。
/// 当信号主峰落在 FFT 频格中心的 ±3% 容差内时，通过 140 抽头 Kaiser 窗 Sinc 抗混叠重采样
/// 将主峰精确搬移至整数频格中心，从而允许无窗（矩形窗）FFT 获得零频谱泄漏的高动态范围频谱。
/// </summary>
public static class ApxMoveToBinCenter
{
    public const int SrcFirLen = 140;            // 重采样 FIR 卷积核总抽头数
    public const double SrcFirHalfLen = 69.0;    // 核中心偏移（抽头索引 0..139，中心位于 69.0 附近）
    public const double FftLenMultiplier = 1.03; // 对应最大 +3% 步进比所需的源样本余量系数

    private const int PolyphaseCount = 64;       // 将 1 个采样间隔细分为 64 个基础多相相位
    private const double KaiserBeta = 14.0;      // Kaiser 窗形状参数 β = 14 -> 旁瓣衰减 > 120 dB（匹配 24-bit 音频底噪）
    // 懒加载多相系数表（只读，多线程共享安全，首次重采样时构建一次）。
    private static readonly Lazy<double[,]> PolyphaseTable = new(BuildPolyphaseSincTable);

    /// <summary>对齐 <c>MoveToBinCenterLibrary.CalculateMinimumAcqLength</c>。</summary>
    // 返回为输出 desiredFftLength 点同步波形而必须提前采集的最少原始样本数：
    // 既要满足 140 抽头 FIR 卷积不越界（N + 140），也要满足最大步进 ratio = 1.03 时的读指针跨度（1.03·N）。
    public static int CalculateMinimumAcqLength(int desiredFftLength)
    {
        if (desiredFftLength <= 0) return 0;
        return Math.Max(desiredFftLength + SrcFirLen, (int)(FftLenMultiplier * desiredFftLength + 0.5));
    }

    /// <summary>对齐 <c>MoveToBinCenterLibrary.CheckIfFreqWithinTolerance</c>（±3% 整数频格容差）。</summary>
    // 检查实测频率 measuredHz（Hz）是否落在某个整数频格 f_k = k · Δf（Δf = Fs / N）的 ±3% 范围内。
    // 易踩坑点：为何规定 ±3%？因为当 k >= 17 时，相邻两个频格间隔不到 6%，任何频率都落在某频格 ±3% 内；
    //           该检查主要拦截低频端（k 很小）频率偏移过大、需要极端拉伸采样率的情形。
    public static bool IsFrequencyWithinTolerance(double measuredHz, double sampleRate, int fftLength)
    {
        if (!(measuredHz > 0) || !(sampleRate > 0) || fftLength < 16) return false;
        double df = sampleRate / fftLength;
        for (int k = 1; df * k <= sampleRate * 0.5; k++)
        {
            double target = df * k;
            if (measuredHz >= target * 0.97 && measuredHz <= target * 1.03)
                return true;
        }
        return false;
    }

    /// <summary>对齐 <c>MoveToBinCenterLibrary.ComputeFrequencyRatio</c>（BlackmanHarris4 加窗质心求 peakBin / exactBin）。</summary>
    // 从 k >= 5 起搜寻功率谱最大峰（避开直流与 4 项 BlackmanHarris 窗主瓣半宽泄漏区），
    // 用主瓣功率加权质心估计亚频格坐标 exactBin，返回重采样步进比 ratio = peakBin / exactBin。
    public static double? ComputeFrequencyRatio(ReadOnlySpan<double> samples, FftWindowType windowType = FftWindowType.BlackmanHarris4)
    {
        int n = samples.Length;
        if (n < 16 || n % 2 != 0) return null;
        var window = SequenceFftWindow.Get(n, windowType);
        var fft = window.Transform(samples);
        var pow = SequenceFftWindow.Power(fft, n, n / 2 + 1);
        int peakBin = -1;
        double peakVal = 0.0;
        for (int k = 5; k <= n / 2; k++)
        {
            if (pow[k] > peakVal) { peakVal = pow[k]; peakBin = k; }
        }
        if (peakBin <= 0) return null;
        double exactBin = SequenceTransform.Centroid(pow, peakBin, window.HalfWidth);
        if (!(exactBin > 0)) return null;
        return peakBin / exactBin;
    }

    /// <summary>
    /// 对齐 <c>MoveToBinCenterLibrary.MoveToBinCenter</c>：检测主峰并在 ±3% 范围内重采样至整数频格中心。
    /// </summary>
    // 输入：data（长度须 >= CalculateMinimumAcqLength(desiredLength)）、desiredLength = 目标 FFT 长度 N、sampleRate = Fs（Hz）。
    // 输出：重采样后的时域序列（可直接送入无窗 FFT）以及 out srcRatio（实际采用的重采样步进比）。
    public static double[] MoveToBinCenter(ReadOnlySpan<double> data, int desiredLength, double sampleRate, out double? srcRatio)
    {
        int minLen = CalculateMinimumAcqLength(desiredLength);
        if (data.Length < minLen)
            throw new ArgumentException($"MoveToBinCenter requires at least {minLen} samples for FFT length {desiredLength}.", nameof(data));

        var probe = data[..desiredLength];
        // 全 NaN 常量保护（与原版一致）
        if (double.IsNaN(data[0]))
        {
            bool allSame = true;
            for (int i = 1; i < data.Length; i++)
                if (!double.IsNaN(data[i])) { allSame = false; break; }
            if (allSame)
            {
                srcRatio = null;
                return probe.ToArray();
            }
        }

        // 检查主频 > 4 bin 且在整数频格 ±3% 内
        var probeWin = SequenceFftWindow.Get(desiredLength, FftWindowType.BlackmanHarris4);
        var probePow = SequenceFftWindow.Power(probeWin.Transform(probe), desiredLength, desiredLength / 2 + 1);
        int peakBin = -1;
        double peakVal = 0.0;
        for (int k = 1; k <= desiredLength / 2; k++)
        {
            if (probePow[k] > peakVal) { peakVal = probePow[k]; peakBin = k; }
        }
        double exactBin = peakBin > 0 ? SequenceTransform.Centroid(probePow, peakBin, probeWin.HalfWidth) : 0.0;
        double measuredHz = exactBin * sampleRate / desiredLength;
        if (exactBin <= 4.0 || !IsFrequencyWithinTolerance(measuredHz, sampleRate, desiredLength))
            throw new InvalidOperationException("Dominant synchronous frequency not detected within ±3% of an FFT bin center.");

        int outLen = Math.Min(data.Length - SrcFirLen, (int)(data.Length / FftLenMultiplier + 0.5));
        srcRatio = ComputeFrequencyRatio(probe);
        if (!srcRatio.HasValue || Math.Abs(srcRatio.Value - 1.0) <= 1e-12)
            return data[..outLen].ToArray();
        if (srcRatio.Value > 1.03 || srcRatio.Value < 0.97)
            throw new InvalidOperationException($"Computed SRC ratio {srcRatio.Value:F6} exceeds ±3% synchronous tolerance.");

        return Resample(data, srcRatio.Value, outLen);
    }

    /// <summary>
    /// 64 相 × 140 抽头多相 Sinc + 4 点拉格朗日相位插值重采样器（对齐 APx <c>MoveToBinCenterLibrary</c> / <c>MultitoneLibrary</c> 内部 SRC）。
    /// </summary>
    // 工作原理：
    //   对每个输出点 i，源坐标 pos = i · ratio 拆为整数部分 idx 和子相位 phase = (pos - idx) · 64 ∈ [0, 64)。
    //   子相位再拆为整数相位行 pInt 与小数 pFrac ∈ [0, 1)：
    //     * 若 pFrac == 0，直接拷贝表行 table[pInt + 1, :]；
    //     * 否则在相邻 4 个相位行 {pInt, pInt+1, pInt+2, pInt+3} 上用重心拉格朗日公式（Barycentric Lagrange，
    //       节点 {-1, 0, 1, 2}，重心权重 w = {-1/6, 1/2, -1/2, 1/6}）三次插值出该精确小数相位的 140 抽头核，
    //       再与 input[idx .. idx + 139] 做点积。
    //   易踩坑点：注意这里存在约 SrcFirHalfLen = 69 样本的固定群延时（纯线性相位偏移），
    //             不影响幅度谱与谐波间相对相位，但做绝对时间对齐时须计入该群延时。
    public static double[] Resample(ReadOnlySpan<double> input, double ratio, int outputLength)
    {
        if (outputLength <= 0) return [];
        if (Math.Abs(ratio - 1.0) <= 1e-12)
        {
            var copy = new double[outputLength];
            input[..Math.Min(input.Length, outputLength)].CopyTo(copy);
            return copy;
        }
        var table = PolyphaseTable.Value;
        var output = new double[outputLength];
        Span<double> kernel = stackalloc double[SrcFirLen];

        // 4-point Lagrange weights on {-1, 0, 1, 2}
        const double w0 = -1.0 / 6.0, w1 = 0.5, w2 = -0.5, w3 = 1.0 / 6.0;

        for (int i = 0; i < outputLength; i++)
        {
            double pos = i * ratio;
            int idx = (int)pos;
            double phase = (pos - idx) * PolyphaseCount; // [0, 64)
            int pInt = (int)phase;
            double pFrac = phase - pInt;
            if (pInt >= PolyphaseCount) { pInt = PolyphaseCount; pFrac = 0.0; }

            if (pFrac == 0.0)
            {
                int row = pInt + 1;
                for (int t = 0; t < SrcFirLen; t++) kernel[t] = table[row, t];
            }
            else
            {
                double l0 = w0 / (pFrac + 1.0);
                double l1 = w1 / pFrac;
                double l2 = w2 / (pFrac - 1.0);
                double l3 = w3 / (pFrac - 2.0);
                double invSum = 1.0 / (l0 + l1 + l2 + l3);
                for (int t = 0; t < SrcFirLen; t++)
                {
                    kernel[t] = (l0 * table[pInt, t] + l1 * table[pInt + 1, t]
                        + l2 * table[pInt + 2, t] + l3 * table[pInt + 3, t]) * invSum;
                }
            }

            double acc = 0.0;
            int maxT = Math.Min(SrcFirLen, input.Length - idx);
            for (int t = 0; t < maxT; t++)
                acc += input[idx + t] * kernel[t];
            output[i] = acc;
        }
        return output;
    }

    // 预计算多相抗混叠 Sinc 表（67 行 × 140 列）：
    //   为何是 PolyphaseCount + 3 = 67 行？因为 4 点拉格朗日插值需要覆盖 [-1, 0, 1, 2] 四个邻近相位，
    //   多出 row=0（-1/64）、row=65（64/64）与 row=66（65/64）三行护栏，查表时就无需任何边界分支判断。
    //   每行独立归一化使其抽头之和严格等于 1.0，保证各相位直流增益一致、不引入相位调制纹波。
    private static double[,] BuildPolyphaseSincTable()
    {
        // Rows 0..66 correspond to fractional shifts (-1..65) / 64 so row (p+1) has shift p/64.
        // Cutoff slightly below Nyquist (0.94) avoids aliasing even for ratio up to 1.03.
        const double cutoff = 0.94;
        var table = new double[PolyphaseCount + 3, SrcFirLen];
        double i0Beta = BesselI0(KaiserBeta);
        for (int row = 0; row < PolyphaseCount + 3; row++)
        {
            double shift = (row - 1) / (double)PolyphaseCount; // -1/64 .. 65/64
            double sum = 0.0;
            for (int t = 0; t < SrcFirLen; t++)
            {
                double x = t - SrcFirHalfLen - shift;
                double sinc = Math.Abs(x) < 1e-12 ? cutoff : Math.Sin(Math.PI * cutoff * x) / (Math.PI * x);
                double u = x / (SrcFirHalfLen + 1.0);
                double win = Math.Abs(u) >= 1.0 ? 0.0 : BesselI0(KaiserBeta * Math.Sqrt(1.0 - u * u)) / i0Beta;
                double v = sinc * win;
                table[row, t] = v;
                sum += v;
            }
            double inv = sum != 0 ? 1.0 / sum : 1.0;
            for (int t = 0; t < SrcFirLen; t++) table[row, t] *= inv;
        }
        return table;
    }

    // 第一类零阶修正贝塞尔函数 I₀(x) = Σ_{k=0..∞} ((x/2)^k / k!)²，用于构造 Kaiser 窗。
    private static double BesselI0(double x)
    {
        double sum = 1.0, term = 1.0;
        double half = 0.5 * x;
        for (int k = 1; k <= 30; k++)
        {
            term *= (half / k) * (half / k);
            sum += term;
            if (term < 1e-16 * sum) break;
        }
        return sum;
    }
}

// ============================================================================
// 《模块导读》SweepReferenceLevels.cs —— 从参考扫频波形反推逐频激励电平曲线
// ============================================================================
// 【在内核中的定位】
// - 上游：ContinuousSweepAnalyzer.AnalyzeDeconvolution 在反卷积得到系统传递函数
//   H(f) = Y(f)/X(f) 后，需要把“增益（dB）”还原成“绝对响应电平（dBFS）”，并在
//   声学 SPL 测量中与外部参考 WAV 的实际电平对齐。
// - 下游：返回 BenchTrace(频率 Hz, 激励峰值电平 dBFS)，供 FrequencyGainTable 插值查询。
// - 解决的核心问题：扫频激励未必是全频带恒幅的（例如开启了 Sweep Generator EQ 预均衡，
//   或者外部导入的开环参考 WAV 带有自定义幅度包络和直流偏置）。如果只用整段波形的单一
//   RMS 标定，EQ 扫频在各频率处的响应绝对电平就会算错。
//
// 【直观类比 -> 数学模型】
// 扫频信号在任意单个周期内都非常接近一条正弦波 y[n] ≈ C + A·cos(ωn + φ)。
// 我们像示波器“逐周期测峰峰值”一样，扫描整条参考波形：
// 1. 找局部波峰与波谷，并用峰顶三点抛物线插值估计子采样峰时刻 t_peak，由相邻两峰间隔
//    求瞬时频率 f = Fs / Δt_peak；
// 2. 在极值附近利用三点解析正交反演（Extremum）恢复连续波形的真实波峰 y_max 和波谷
//    y_min——即使在接近奈奎斯特频率（每周期仅 2~3 个点）也不会因采样点没踩中峰顶而低估；
// 3. 用 A = (y_max - y_min) / 2 提取交流峰值，天然抵消任意恒定直流偏置 C；
// 4. 将全部周期的 20·log10(A) 归入 1/12 倍频程频带并取中位数抗离群点，最后判断激励
//    是否近似平坦：平坦时返回单点常值，非平坦时保留完整逐频包络曲线。
//
// 【推荐阅读顺序】
// 先看 Measure 主循环如何定位波谷/波峰、估算瞬时频率并分频带取中位数，
// 再看文件底部的 Extremum 推导三点正交还原连续正弦极值的闭式公式。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

internal static class SweepReferenceLevels
{
    /// <summary>
    /// 逐周期测量参考扫频波形的实际交流激励电平（单位：dBFS，0 dBFS 对应正弦峰值 1.0）。
    /// 返回的 <see cref="BenchTrace"/> 横轴为频率（Hz），纵轴为激励电平（dBFS）；
    /// 若检测不到至少 3 个有效 1/12 倍频程频带，则返回 <c>null</c>。
    /// </summary>
    // Measure each cycle of the actual reference. A DC offset cancels between its extrema.
    // Three sampled points around each extremum recover its amplitude even near Nyquist.
    public static BenchTrace? Measure(ReadOnlySpan<double> samples,int rate,double startHz,double stopHz)
    {
        if (samples.Length < 4 || startHz <= 0 || stopHz <= startHz) return null;
        int low=0, high=samples.Length-1;
        // 第 1 步：剥离首尾纯静音填充，再向内收缩 guard（最多 5 ms 或有效长度的 5%），
        // 避开激励两端的淡入淡出过渡窗，只分析有效扫频区间。
        while (low < high && samples[low] == 0) low++;
        while (high > low && samples[high] == 0) high--;
        int guard = Math.Min(rate/200,(high-low)/20);
        low = Math.Max(1,low+guard);
        high = Math.Min(samples.Length-2,high-guard);

        // 按 1/12 倍频程频带索引（半音网格）收集每个周期的电平（dBFS）
        var bands = new SortedDictionary<int,List<double>>();
        int previous=-1, trough=-1;
        double previousTime=0;
        for (int i=low;i<=high;i++)
        {
            // 记录最近一次局部波谷索引（允许左侧相等以兼容平台状离散极小值）
            if (samples[i] <= samples[i-1] && samples[i] < samples[i+1]) trough=i;
            // 仅在检测到局部波峰时触发一次“完整周期”测量
            if (samples[i] < samples[i-1] || samples[i] <= samples[i+1]) continue;

            // 第 2 步：三点抛物线插值估计连续波峰的子采样时刻（单位：sample）。
            // 对过 (-1, y_{-1}), (0, y_0), (+1, y_{+1}) 的二次函数求导置零：
            //   δ = (y_{-1} - y_{+1}) / (2 · (y_{-1} - 2y_0 + y_{+1}))
            // 注意在波峰处曲率 curvature < 0，因此符号方向正确。
            double curvature = samples[i-1] - 2*samples[i] + samples[i+1];
            double peakTime = i + (samples[i-1]-samples[i+1])/(2*curvature);

            // 要求两次波峰之间确实夹着一个波谷（trough > previous），确保是一个完整的交替周期
            if (previous >= 0 && trough > previous)
            {
                // 瞬时频率 f = Fs / Δt_samples（Hz）
                double hz = rate / (peakTime-previousTime);
                if (hz >= startHz && hz <= stopHz && hz < rate*.49)
                {
                    // 第 3 步：利用当前数字角频率 ω = 2π·f/Fs，分别反演连续波峰与波谷的真实值。
                    // 取 (peak - bottom) / 2 得到交流正弦峰值幅度（线性 FS）：
                    // 若波形叠加了任意固定直流偏置 C，peak 与 bottom 同时加 C，相减后 C 精确抵消。
                    double w = 2*Math.PI*hz/rate;
                    double peak = Extremum(samples,i,w);
                    double bottom = Extremum(samples,trough,w);
                    double amplitude = (peak-bottom)*.5;
                    if (amplitude>1e-9 && double.IsFinite(amplitude))
                    {
                        // 第 4 步：按 1/12 倍频程归入频带：band = round(12 · log2(f / startHz))。
                        // 后续对每个频带取中位数，可彻底免疫单个异常峰（如相位突变或截断边沿）的拉偏。
                        int band = (int)Math.Round(12*Math.Log2(hz/startHz));
                        if (!bands.TryGetValue(band,out var values)) bands.Add(band,values=[]);
                        values.Add(20*Math.Log10(amplitude));
                    }
                }
            }
            previous=i;
            previousTime=peakTime;
        }
        if (bands.Count<3) return null;
        var hzAxis = new double[bands.Count];
        var db = new double[bands.Count];
        int j=0;
        foreach (var (band,values) in bands)
        {
            values.Sort();
            hzAxis[j] = startHz*Math.Pow(2,band/12.0);
            db[j++] = values[values.Count/2];
        }
        // Full cycles supply the sine level without the partial-cycle bias of an RMS
        // over the whole sweep. Exclude the tapered edge bands of a uniform source.
        // 第 5 步：剔除首尾各 1 个可能受窗边缘影响的频带，计算内部频带的 90%–10% 分位差。
        // 若起伏 < 0.35 dB，判定为平坦无 EQ 激励，压缩成单点中位代表值，避免微小测量抖动引入锯齿；
        // 否则（如开启了 Sweep EQ），保留完整逐频参考曲线供上层插值。
        var inner = db.Skip(1).SkipLast(1).Order().ToArray();
        if (inner[(inner.Length-1)*9/10]-inner[(inner.Length-1)/10] < .35)
            return new([hzAxis[0]], [inner[inner.Length / 2]]);
        return new(hzAxis,db);
    }

    // 【三点精确还原连续正弦极值的数学推导】
    // 假设在采样点 i 附近局部模型为：
    //     y[i + k] = C + a·cos(k·ω) + b·sin(k·ω)，其中 k ∈ {-1, 0, +1}，ω = 2πf/Fs。
    // 代入 k = -1, 0, +1 可得：
    //     y[i] = C + a
    //     (y[i-1] + y[i+1]) / 2 = C + a·cos(ω)
    //     (y[i+1] - y[i-1]) / 2 = b·sin(ω)
    // 两式相减立刻解出正交分量与直流基底：
    //     a = (y[i] - (y[i-1] + y[i+1])/2) / (1 - cos(ω))   （代码中的 cosine）
    //     b = (y[i+1] - y[i-1]) / (2·sin(ω))                （代码中的 sine）
    //     C = y[i] - a
    // 因此连续正弦波的真实交流幅度为 √(a² + b²)，极值方向与 a 同号（波峰 a > 0，波谷 a < 0），
    // 真实连续极值 = C + sign(a)·√(a² + b²)。
    // 【初学者易错点】高频接近 Fs/2 时每周期只有 2~3 个样本，离散最大值可能比真实峰值低 3 dB 以上；
    // 本公式在频率未达奈奎斯特（sin(ω) != 0）时对纯正弦是解析精确的，不存在离散欠采样低估。
    private static double Extremum(ReadOnlySpan<double> samples,int i,double w)
    {
        // 局部近似单频正弦时，可由中央及左右样本反推正交分量，再求连续波形的极值。直接拿离散最高点通常会低估峰值。
        double center = samples[i];
        double cosine = (center - .5*(samples[i-1]+samples[i+1]))/(1-Math.Cos(w));
        double sine = (samples[i+1]-samples[i-1])/(2*Math.Sin(w));
        return center-cosine+Math.CopySign(Math.Sqrt(cosine*cosine+sine*sine),cosine);
    }
}

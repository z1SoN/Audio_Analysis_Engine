// ============================================================================
// 《模块导读》ChirpCrosstalk.cs —— 连续扫频立体声串扰提取（高速错时法与双遍功率比法）
// ============================================================================
// 【在内核中的定位】
// - 上游：ContinuousSweepAnalyzer.AnalyzeDeconvolution 得到的居中脉冲响应 centeredIr
//   （高速错时模式），或两次独立单通道驱动采集的时域波形（标准双遍串扰模式）。
// - 下游：SweepCrosstalkSpectrum 与 BenchTrace(频率 Hz, 串扰比 dB，负值越小隔离度越好)。
// - 解决的核心问题：如何用一次几秒钟的连续扫频同时测出左右声道频响与声道间串扰？
//   如果左右声道完全同时发相同的 Chirp，串到隔壁通道的信号和本通道直通信号在时域
//   脉冲响应上会完全叠在同一个脉冲里分不开！
//
// 【直观类比 -> 数学模型】
// 1. 高速错时串扰（Staggered / High-Speed Crosstalk）：
//    故意让右声道的 Chirp 比左声道晚出发一段固定时间（例如错开 offsetSamples 个样本）。
//    在左声道录音相对左声道激励反卷积后，脉冲响应 centeredIr 里会出现两个分离的脉冲：
//    - 位置 directPeak：左声道自己的直通脉冲响应 h_direct[n]；
//    - 位置 directPeak + offsetSamples：右声道串漏过来的脉冲响应 h_xtalk[n]！
//    如果简单地把直通窗在串扰峰之前一刀切短，会大幅牺牲直通通道的低频分辨率。
//    APx500（OPPE837xSG）的巧妙做法见 ExciseStaggeredImpulse：
//    只围绕串扰峰截取 ±1 ms 的窄切片 -> 拟合 5 阶多项式扣除平滑基底（直通脉冲的缓慢拖尾）
//    -> 在频域只把扫频通带内的串扰能量清零，把多项式基底 + 带外高频无缝“缝回”原 IR！
//    这样既干净提取出了串扰切片，又保住了直通通道的完整线性窗长。
// 2. 双遍功率比（Ratio）：
//    若串扰测量分两遍进行（一遍只驱动本声道得 driven，一遍只驱动邻声道得 leakage），
//    两遍采集可能有不同硬件延迟。Ratio 对两段波形做同长度 FFT 后，在每个目标频率周围
//    ±1/48 倍频程内积分功率并求 10·log10(P_leak / P_direct)，对跨遍延迟与相位完全免疫。
//
// 【推荐阅读顺序】
// 先看 ExciseStaggeredImpulse（原位外科手术式剥离串扰峰），再看 FromExcisedImpulse
// （把串扰切片变换到频域并与直通幅值配对），最后看简化回退版 FromStaggeredImpulse 与双遍版 Ratio。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

public static class ChirpCrosstalk
{
    /// <summary>
    /// 对齐 APx500 <c>ChirpParams.OPPE837xSG</c>：
    /// 在居中冲激响应中围绕错开通道的串扰峰截取 ±1 ms（<c>2·⌊Fs/1000⌋</c> 样本），
    /// 拟合 5 阶多项式扣除平滑基底后分离带内串扰脉冲，并将基底与带外高频残余写回原冲激响应，
    /// 使直通通道保持完整线性窗长而不被串扰峰截短。
    /// </summary>
    /// <remarks>
    /// 参数说明：<paramref name="centeredIr"/> 为居中脉冲响应（若 <paramref name="removeFromImpulse"/> 为 <c>true</c>，将被就地修补）；
    /// <paramref name="directPeak"/> 为本通道直通主峰索引；<paramref name="offsetSamples"/> 为干扰通道相对本通道的错开样本数（有符号）；
    /// 返回去除 5 阶多项式基底后的 ±1 ms 串扰切片（线性时域幅值）。
    /// </remarks>
    internal static double[]? ExciseStaggeredImpulse(double[] centeredIr, int directPeak, int offsetSamples, int sampleRate, double stopHz, bool removeFromImpulse = true)
    {
        if (offsetSamples == 0 || sampleRate <= 0) return null;
        // 切片半宽取 1 ms（即 ⌊Fs / 1000⌋ 样本，下限 8 点），总宽 2 ms
        int halfWidth = Math.Max(8, (int)Math.Floor(sampleRate / 1000.0));
        int len = halfWidth * 2;
        int start = directPeak + offsetSamples - halfWidth;
        if (start < 0 || start + len > centeredIr.Length) return null;

        // 第 1 步：拷出 ±1 ms 切片，拟合 5 阶平滑多项式代表此处重叠的“本通道直通拖尾基底”，
        // 相减后 detrended 即为纯净的串扰瞬态脉冲。
        var slice = new double[len];
        Array.Copy(centeredIr, start, slice, 0, len);
        var poly = ChirpResultMath.FitPolynomial5(slice);
        var detrended = new double[len];
        for (int i = 0; i < len; i++) detrended[i] = slice[i] - poly[i];

        if (!removeFromImpulse) return detrended;

        // 第 2 步：若需清理原 IR，把 detrended 变到频域，只把扫频通带内（约 0.8·f2 以内）的
        // 频格清零以切除带内串扰能量，同时保留带外高频噪声特征，避免在时域留下生硬的“平滑补丁”台阶。
        var spec = new Complex[len];
        for (int i = 0; i < len; i++) spec[i] = new Complex(detrended[i], 0.0);
        SequenceTransform.Forward(spec);

        int f2Bin = (int)Math.Ceiling(stopHz / sampleRate * len);
        int zeroBins = Math.Clamp((int)Math.Min(Math.Floor(0.8 * f2Bin), f2Bin - 5), 0, len / 2 + 1);
        for (int k = 0; k < zeroBins; k++)
        {
            spec[k] = Complex.Zero;
            // 共轭对称负频格须成对清零，确保逆变换结果仍为严格实数
            if (k > 0 && k < len - k) spec[len - k] = Complex.Zero;
        }
        SequenceTransform.Inverse(spec);

        // 第 3 步：把“带外残余 + 5 阶多项式基底”无缝写回原 IR，直通通道后续可用完整长窗做 FFT。
        for (int i = 0; i < len; i++)
            centeredIr[start + i] = spec[i].Real + poly[i];

        return detrended;
    }

    /// <summary>
    /// 对齐 APx500 <c>ChirpParams.GetXtalkSum</c> 与 <c>ReprocessImpulseResults.ReprocessXtalk</c>：
    /// 对切除出的串扰冲激切片施加 TrackPeak Equiripple 非对称窗并变换至 <c>harmFftLen</c>，
    /// 与直通线性响应幅值逐频求比（自 max(1000 Hz, startHz) 至 stopHz）。
    /// </summary>
    internal static SweepCrosstalkSpectrum? FromExcisedImpulse(
        double[] xtalkSlice,
        Complex[] linearSpec,
        int linFftLen,
        int harmFftLen,
        int sampleRate,
        double startHz,
        double stopHz,
        Func<double, double> excitationDb)
    {
        if (xtalkSlice.Length < 4 || harmFftLen < 64) return null;
        // 串扰脉冲中心位于切除切片正中，施加非对称冲激窗后补零至 harmFftLen 做 FFT
        int peakInSlice = xtalkSlice.Length / 2;
        int sliceStart = xtalkSlice.Length > harmFftLen
            ? Math.Clamp(peakInSlice - harmFftLen / 2, 0, xtalkSlice.Length - harmFftLen)
            : 0;
        int used = Math.Min(xtalkSlice.Length, harmFftLen);
        var asymWin = SequenceFrequencyResponse.CreateImpulseWindow(used, peakInSlice - sliceStart, 0.90, 0.95);

        var buf = new Complex[harmFftLen];
        for (int i = 0; i < used; i++)
            buf[i] = new Complex(xtalkSlice[sliceStart + i] * asymWin[i], 0.0);
        SequenceTransform.Forward(buf);

        // 【为什么串扰频率下限固定截在 max(1000 Hz, startHz)？】
        // 因为切除切片仅宽 ±1 ms（总长 2 ms），其主瓣频率分辨率约为 1 / 0.002 s = 500 Hz；
        // 低于 1 kHz 时 ±1 ms 窗内连完整周期都装不下，5 阶多项式扣基底也会把低频串扰一并扣掉，
        // 所以高速错时串扰的有效频段从 1 kHz 起步（对齐 APx500 规范）。
        double minHz = Math.Max(1000.0, startHz);
        int halfBins = harmFftLen / 2;
        int firstBin = Math.Clamp((int)Math.Floor(minHz / sampleRate * harmFftLen), 1, halfBins);
        int lastBin = Math.Clamp((int)Math.Ceiling(stopHz / sampleRate * harmFftLen), firstBin, halfBins);
        int count = lastBin - firstBin + 1;
        if (count <= 0) return null;

        double harmDf = (double)sampleRate / harmFftLen;
        double skipFactor = (double)linFftLen / harmFftLen;
        var freqs = new double[count];
        var leakage = new double[count];
        var fundamental = new double[count];

        for (int i = 0; i < count; i++)
        {
            int k = firstBin + i;
            double hz = k * harmDf;
            freqs[i] = hz;
            // ReprocessImpulse samples RawMag at the nearest linear FFT bin. Both
            // magnitudes must retain the channel's excitation level before pairing ports.
            // 串扰 FFT（长度 harmFftLen）与直通线性 FFT（长度 linFftLen）栅格疏密不同，
            // 按比例 skipFactor = linFftLen / harmFftLen 映射到最接近的直通频格；
            // 两者各自乘回本通道激励线性峰值 amplitude，便于上层跨端口配对（例如 Ch1->Ch2 与 Ch2->Ch1 互比）。
            int bin = Math.Min((int)Math.Round(k * skipFactor, MidpointRounding.AwayFromZero), linFftLen / 2);
            double amplitude = SignalGeneratorDsp.DbfsToLinearPeak(excitationDb(hz));
            leakage[i] = buf[k].Magnitude * amplitude;
            fundamental[i] = linearSpec[bin].Magnitude * amplitude;
        }
        return new(freqs, leakage, fundamental);
    }

    /// <summary>
    /// 简化版错时串扰计算（回退路径）：分别以直通峰与串扰峰为中心，用半径 <c>|offset|/2</c> 的对称渐变窗
    /// 截取两段互不重叠的脉冲响应，再通过 <see cref="Ratio"/> 计算逐频串扰比（dB）。
    /// </summary>
    public static BenchTrace FromStaggeredImpulse(double[] impulse, int directPeak, int offset, double[] frequencies, int sampleRate)
    {
        int radius = Math.Abs(offset) / 2;
        // 每窗半径取两峰样本间距绝对值的一半向下取整，偶数间距时相邻窗恰在零权重端点相遇。
        // 注意：若被测系统的冲激响应拖尾长于 |offset|/2，直通拖尾仍可能渗入串扰窗抬高本底。
        if (radius < 2 || 2 * radius >= impulse.Length) throw new ArgumentOutOfRangeException(nameof(offset));
        double[] Gated(int center)
        {
            var output = new double[2 * radius + 1];
            for (int i = -radius; i <= radius; i++)
            {
                // 分段平顶余弦渐变窗（Tukey 形态）：中心一半宽度为 1.0，外侧一半余弦平滑滚降至 0，
                // 减轻矩形截断边沿带来的频谱旁瓣扩散。
                double edge = Math.Max(0, 2.0 * Math.Abs(i) / radius - 1);
                double taper = 0.5 + 0.5 * Math.Cos(Math.PI * edge);
                output[i + radius] = impulse[(center + i + 2 * impulse.Length) % impulse.Length] * taper;
            }
            return output;
        }
        return Ratio(Gated(directPeak), Gated(directPeak + offset), frequencies, sampleRate);
    }

    // Compare the same input with its own output excited and with only the other output excited.
    // Band power avoids phase cancellation when the two sweeps have different capture latencies.
    /// <summary>
    /// 计算同一输入通道在“本通道受激（<paramref name="driven"/>）”与“仅另一通道受激（<paramref name="leakage"/>）”
    /// 两种采集下的串扰比（单位：dB，等于 <c>10·log10(P_leak / P_driven)</c>）。
    /// </summary>
    public static BenchTrace Ratio(double[] driven, double[] leakage, double[] frequencies, int sampleRate)
    {
        int length = (int)BitOperations.RoundUpToPowerOf2((uint)Math.Max(driven.Length, leakage.Length));
        if (length < 2 || sampleRate <= 0) throw new ArgumentException("Two complete sweep captures are required.");
        double[] Power(double[] samples)
        {
            var fft = new Complex[length];
            // 两路补零到完全相同的 FFT 长度 N，保证相同频格下标 k 对应完全相同的物理频率 f_k = k·Fs/N。
            for (int i = 0; i < samples.Length; i++) fft[i] = samples[i];
            FftEngine.ForwardInPlace(fft);
            var power = new double[length / 2 + 1];
            for (int i = 0; i < power.Length; i++) power[i] = fft[i].Magnitude * fft[i].Magnitude;
            return power;
        }
        var direct = Power(driven);
        var coupled = Power(leakage);
        double RatioAt(double frequency)
        {
            // 在目标频率附近 ±1/48 倍频程内分别积分泄漏功率与直通功率。
            // 【为什么积分功率而不是做复频谱相除？】
            // 两次独立录放之间可能存在几毫秒的驱动延迟差异，在频域表现为快速旋转的线性相位；
            // 直接比较带内非相干功率和 |X[k]|²，既避免了跨采集相位差，又能平滑局部频格噪声。
            // 功率比转 dB 使用系数 10·log10（而非幅值比的 20·log10）；直通功率为零时返回 NaN。
            double center = frequency * length / sampleRate;
            int low = Math.Clamp((int)Math.Round(center * Math.Pow(2, -1.0 / 48)), 1, direct.Length - 1);
            int high = Math.Clamp((int)Math.Round(center * Math.Pow(2, 1.0 / 48)), low, direct.Length - 1);
            double reference = 0, leak = 0;
            for (int i = low; i <= high; i++) { reference += direct[i]; leak += coupled[i]; }
            return reference > 0 ? 10 * Math.Log10(leak / reference) : double.NaN;
        }
        return new(frequencies, Array.ConvertAll(frequencies, RatioAt));
    }
}

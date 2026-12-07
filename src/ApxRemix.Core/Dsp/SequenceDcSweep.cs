using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// DC Level Sweep 的单点输入是未扣直流的数字记录。返回有符号瞬时满幅比例 D 和满幅正弦基准的交流 FS。
public static class SequenceDcSweep
{
    public static int Length(int rate, double seconds)
    {
        if (rate <= 0 || seconds is < .1 or > 10 || !double.IsFinite(seconds))
            throw new ArgumentOutOfRangeException(nameof(seconds));
        return SequenceTransform.NextLength(Math.Max(4096, checked((int)Math.Ceiling(seconds * rate))));
    }

    public static (double Dc, double Noise) Read(ReadOnlySpan<double> samples, int rate,
        double highpass = 0, double lowpass = 0, LowPassFilterType lowpassType = LowPassFilterType.Butterworth8,
        AnalyzerWeighting weighting = AnalyzerWeighting.Flat)
    {
        if (samples.Length < 4096 || rate <= 0) throw new ArgumentException("DC sweep record is too short or has no sample rate.");
        // State 86097、Om 22249：先从 Hann 复谱取出 DC，再按窗的复数主瓣形状扣除泄漏。
        // 测得的 Noise Level 是剩余整带有效值，不再进行基波陷波或 THD 分解。
        var window = SequenceFftWindow.Get(samples.Length, FftWindowType.Hann);
        var bins = window.Transform(samples);
        double dc = bins[0].Real * window.DcCorrection;
        window.SubtractDc(bins);
        var power = SequenceFftWindow.Power(bins, samples.Length, bins.Length);
        if (highpass > 0 || lowpass > 0 || weighting != AnalyzerWeighting.Flat)
            for (int k = 0; k < power.Length; k++)
                power[k] *= AudioMetricsAnalyzer.ComputeAnalyzerPowerGain(k * (double)rate / samples.Length,
                    highpass, lowpass, weighting, rate, lowpassType);
        return (dc, Math.Sqrt(2.0 * power.Sum()));
    }
}

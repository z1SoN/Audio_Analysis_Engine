using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// Sequence 的三条串扰路径共享等波纹窗。选路用时域交流能量，算比值时只积同一频带。
// 输入为已校准的同步 PCM。Ratios 是线性幅度比，源通道没有串扰读数，保留 NaN。
public sealed record SequenceCrosstalkReading(double[] Ratios, int NextLength, int[] Peaks, int CenterBin);

public static class SequenceCrosstalk
{
    public static SequenceCrosstalkReading Analyze(double[][] samples, int rate, bool fromOne,
        int? undriven = null, double frequencyHz = double.NaN)
    {
        int n = samples.Length == 0 ? 0 : samples[0].Length;
        if (samples.Length < 2 || n < 32 || samples.Any(s => s.Length != n) || rate <= 0)
            throw new ArgumentException("Crosstalk requires at least two synchronous input records.");
        if (undriven.HasValue && (fromOne || (uint)undriven.Value >= samples.Length ||
            !(frequencyHz > 0 && frequencyHz < rate / 2.0)))
            throw new ArgumentException("Select one undriven input and an in-band frequency.");

        var window = SequenceFftWindow.Get(n, FftWindowType.Equiripple);
        int width = window.HalfWidth;
        int[] peaks = new int[samples.Length];
        bool[] noise = new bool[samples.Length];
        var levels = new double[samples.Length];
        var ratios = Enumerable.Repeat(double.NaN, samples.Length).ToArray();
        int selected = undriven ?? SelectByEnergy(samples, fromOne);
        double[] Transform(int channel, bool subtractDc, bool classify)
        {
            var bins = window.Transform(samples[channel]);
            if (subtractDc) window.SubtractDc(bins);
            var power = SequenceFftWindow.Power(bins, n, n / 2 + 1);
            int peak = peaks[channel] = Array.IndexOf(power, power.Max());
            if (classify) noise[channel] = IsNoise(power, peak, width);
            return power;
        }

        int center;
        if (fromOne)
        {
            // CrosstalkFromOneChannel 只对最强交流输入扣除直流窗主瓣。所有泄漏均跟随其实测峰格。
            var source = Transform(selected, true, true);
            center = peaks[selected];
            double reference = Level(source, center, width);
            for (int ch = 0; ch < samples.Length; ch++)
            {
                if (ch == selected) continue;
                var leak = Transform(ch, false, true);
                if (reference > 0) ratios[ch] = Level(leak, center, width) / reference;
            }
        }
        else
        {
            // Into 的源通道不参与噪声剔除。自动模式按峰格投票，同票取先出现者。
            // 手动模式只把泄漏带锁在命令频率，分母仍使用每路实测峰带的算术平均。
            var sources = Enumerable.Range(0, samples.Length).Where(ch => ch != selected).ToArray();
            foreach (int ch in sources)
            {
                var power = Transform(ch, false, false);
                levels[ch] = Level(power, peaks[ch], width);
            }
            center = undriven.HasValue ? (int)Math.Round(frequencyHz / rate * n)
                : sources.GroupBy(ch => peaks[ch]).OrderByDescending(g => g.Count()).First().Key;
            // 原版在测量泄漏前用整张峰格表做筛选，此时未驱动行的格号与幅值均初始化为零。
            double reference = undriven.HasValue ? levels.Sum() / sources.Length
                : levels.Where((_, ch) => peaks[ch] == center).Average();
            var victim = Transform(selected, false, true);
            if (reference > 0) ratios[selected] = Level(victim, center, width) / reference;
        }
        var usable = peaks.Where((_, ch) => !noise[ch]).ToArray();
        // AcqLen.Level 以整数格决定下一次真采集的点数，不能给短帧补零代替。
        int next = usable.Length == 0 ? (int)Math.Ceiling(.05 * rate) :
            Math.Min(SequenceTransform.NextLength((int)((width + 1) / 5.0 * rate), true),
                usable.Min() < width ? checked(4 * n) :
                SequenceTransform.NextLength(Math.Max(1024, n * width / usable.Min()), true));
        return new(ratios, next, peaks, center);
    }

    private static int SelectByEnergy(double[][] samples, bool strongest)
    {
        int index = 0;
        double best = strongest ? 0 : double.PositiveInfinity;
        for (int i = 0; i < samples.Length; i++)
        {
            double mean = samples[i].Average(), sum = 0;
            foreach (double v in samples[i]) sum += (v - mean) * (v - mean);
            // 自动未驱动通道排除完全静音的未接端口。全零时 AP 回到首通道。
            if (strongest ? sum > best : sum > 0 && sum < best) (index, best) = (i, sum);
        }
        return index;
    }

    private static double Level(double[] power, int bin, int width)
    {
        double sum = 0;
        for (int k = Math.Max(1, bin - width); k <= Math.Min(power.Length - 1, bin + width); k++) sum += power[k];
        return Math.Sqrt(2 * sum);
    }

    private static bool IsNoise(double[] power, int peak, int width)
    {
        double bin = SequenceTransform.Centroid(power, peak, width);
        if (!double.IsFinite(bin)) return true;
        double signal = Level(power, (int)Math.Round(bin), width);
        if (!(signal > 0)) return true;
        // XfrmObj 在副本上屏蔽两端及 1 到 19 次谐波，剩余功率按频格位置加权。
        var residual = (double[])power.Clone();
        Array.Clear(residual, 0, width);
        Array.Clear(residual, residual.Length - width, width);
        for (int order = 1; order < 20; order++)
        {
            int k = (int)Math.Round(bin * order);
            int start = Math.Max(0, k - width), end = Math.Min(residual.Length - 1, k + width);
            if (start <= end) Array.Clear(residual, start, end - start + 1);
        }
        double noise = 0;
        for (int i = 0; i < residual.Length; i++) noise += residual[i] * i / (residual.Length - 1);
        return !(Math.Sqrt(2 * noise) / signal <= .25);
    }
}

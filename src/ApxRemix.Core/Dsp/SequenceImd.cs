using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/dec05-imd/README.md
// 一根柱的位置由两个基波系数决定，频率为 A·f1+B·f2。掩蔽柱保留位置和 NaN。
public readonly record struct ImdProduct(int A, int B)
{
    public int Order => Math.Abs(A) + Math.Abs(B);
}

public sealed record SequenceImdChannel(double LowHz, double HighHz, double Ratio, double[] ProductRatios,
    double NoiseRatio, int ResolutionBin)
{
    // 来自同一帧首个 XfrmPow 的数字 RMS，供扫电平的实测横轴使用。
    public double RmsLevel { get; init; }
}
public sealed record SequenceImdReading(ImdProduct[] Products, SequenceImdChannel[] Channels, int NextLength);

public static class SequenceImd
{
    // @doc ../../../../tests/artifacts/dec05-imd-sweeps/README.md
    // IMD 的默认 Average 在一条记录内覆盖 200 ms。BH4 失真分析至少需要 2·4+1.5 个周期。
    public static int SweepFrameLength(int rate, double frequency)
    {
        if (rate <= 0 || !(frequency > 0 && double.IsFinite(frequency))) throw new ArgumentOutOfRangeException();
        double duration = Math.Max(9.5 / frequency, .2 / .999);
        return SequenceTransform.NextLength(Math.Max(1024, checked((int)Math.Ceiling(duration * rate))));
    }

    // 频差类有两个低频分量，调幅类先列低音再列围绕高音的九格。次序来自 Dfd、Mod、Smpte。
    private static readonly ImdProduct[] Difference =
        [new(-1,1), new(-2,2), new(3,-2), new(2,-1), new(1,0), new(0,1), new(-1,2), new(-2,3)];
    private static readonly ImdProduct[] Modulation =
        [new(1,0), new(-4,1), new(-3,1), new(-2,1), new(-1,1), new(0,1), new(1,1), new(2,1), new(3,1), new(4,1)];

    public static SequenceImdReading Analyze(double[][] samples, int rate, ImdMeasurementStandard standard, ImdMeasurementMode mode)
    {
        if (rate <= 0 || samples.Length == 0 || samples[0].Length < 16 || samples[0].Length % 2 != 0 ||
            samples.Any(ch => ch.Length != samples[0].Length)) throw new ArgumentException("IMD needs aligned even-length records.");
        bool difference = standard switch
        {
            ImdMeasurementStandard.Ccif or ImdMeasurementStandard.Dfd or ImdMeasurementStandard.Iec60118 => true,
            ImdMeasurementStandard.Smpte or ImdMeasurementStandard.Mod => false,
            _ => throw new ArgumentOutOfRangeException(nameof(standard))
        };
        int n = samples[0].Length;
        var window = SequenceFftWindow.Get(n, FftWindowType.BlackmanHarris4);
        var products = difference ? Difference : Modulation;
        var channels = samples.Select(x => Channel(x, rate, standard, mode, window, products, difference)).ToArray();

        // AcqLen.ComputeAcqLen 按所有有效声道中最窄的频差或最低调制频率决定下一条记录。
        // 噪声比超限只屏蔽本声道。所需记录超过 5 Hz 下限对应的最大长度时整帧均无效。
        int minBin = 2 * window.HalfWidth;
        var signal = channels.Where(c => c.NoiseRatio <= .25).ToArray();
        int next;
        bool invalid = false;
        if (signal.Length == 0) next = (int)Math.Round(.05 * rate);
        else
        {
            int bin = signal.Min(c => c.ResolutionBin);
            int max = SequenceTransform.NextLength((int)((minBin + 1) / 5.0 * rate), allowShort: true);
            next = bin < minBin ? 4 * n : SequenceTransform.NextLength(Math.Max(1024, n * minBin / bin), allowShort: true);
            if (next > max) { invalid = true; next = max; }
        }
        for (int i = 0; i < channels.Length; i++)
        {
            var ch = channels[i];
            if (!invalid && ch.NoiseRatio <= .25) continue;
            Array.Fill(ch.ProductRatios, double.NaN);
            channels[i] = ch with { LowHz = double.NaN, HighHz = double.NaN, Ratio = double.NaN };
        }
        return new((ImdProduct[])products.Clone(), channels, next);
    }

    private static SequenceImdChannel Channel(double[] samples, int rate, ImdMeasurementStandard standard,
        ImdMeasurementMode mode, SequenceFftWindow window, ImdProduct[] products, bool difference)
    {
        int n = samples.Length, width = window.HalfWidth;
        bool smpte = standard == ImdMeasurementStandard.Smpte;
        var spectrum = window.Transform(samples);
        window.SubtractDc(spectrum);
        // LowpassToLastBin 返回清零起点，含 Nyquist。选第二峰前在副本上遮去第一峰的整个主瓣。
        int stop = Math.Min(n / 2, (int)Math.Floor((double)n / rate * 62000) + 3);
        Array.Clear(spectrum, stop, spectrum.Length - stop);
        var power = SequenceFftWindow.Power(spectrum, n, spectrum.Length);
        double rms = Math.Sqrt(power.Sum()) * Math.Sqrt(2);
        var masked = (double[])power.Clone();
        int first = Peak(masked);
        ClearBand(masked, first, width, 1);
        int second = Peak(masked);
        double noise = SecondPeakNoise(masked, second, width);
        int low = Math.Min(first, second), high = Math.Max(first, second);
        // 原版 SMPTE 在四项窗不校正，其他模式调用同一个 Frequency.ComputeFrequency(correct:true)。
        double Center(int peak)
        {
            double bin = SequenceTransform.Centroid(power, peak, width);
            return smpte ? bin : bin - SequenceToneMeasurement.CentroidBias(bin - peak);
        }
        double f1 = Center(low), f2 = Center(high);
        var values = new double[products.Length];
        if (!double.IsFinite(f1) || !double.IsFinite(f2))
            return new(double.NaN, double.NaN, double.NaN, values, double.PositiveInfinity, 0) { RmsLevel = rms };
        double a1 = Band(power, low, width, !smpte), a2 = Band(power, high, width, !smpte);
        var measured = power;
        if (!smpte)
        {
            // 原时域数据逐音扣除。相位由原复谱求出，正弦用索引乘步进，不能累加相位或先去直流。
            var residual = (double[])samples.Clone();
            void Subtract(double bin, double amplitude)
            {
                double phase = SequenceToneMeasurement.ComputePhaseCore(spectrum, bin);
                double step = Math.Tau * (bin / n);
                for (int i = 0; i < n; i++) residual[i] -= amplitude * Math.Sin(step * i + phase);
            }
            Subtract(f1, a1);
            Subtract(f2, a2);
            measured = SequenceFftWindow.Power(window.Transform(residual), n, spectrum.Length);
        }
        // 两侧分量先按同阶相加后再平方。单边项只贡献自己的平方。基波柱不参与总失真。
        Span<double> sums = stackalloc double[6];
        sums.Clear();
        for (int i = 0; i < products.Length; i++)
        {
            var p = products[i];
            int bin = (int)Math.Round(p.A * f1 + p.B * f2);
            if (smpte) values[i] = Band(power, bin, width, false) / a2;
            else if (p.Order == 1) values[i] = (p.A == 1 ? a1 : a2) / a2 * (difference ? .5 : 1);
            else
            {
                bool enabled = standard == ImdMeasurementStandard.Iec60118 ? i is 0 or 3 : mode switch
                {
                    ImdMeasurementMode.D2 => p.Order == 2, ImdMeasurementMode.D3 => p.Order == 3,
                    ImdMeasurementMode.D23 => p.Order is 2 or 3, ImdMeasurementMode.D25 => true,
                    _ => throw new ArgumentOutOfRangeException(nameof(mode))
                };
                if (!enabled) { values[i] = double.NaN; continue; }
                double ratio = Band(measured, bin, width, true) / a2;
                sums[p.Order] += ratio;
                values[i] = standard == ImdMeasurementStandard.Dfd ? .5 * ratio : ratio;
            }
        }
        double total = 0;
        foreach (double sum in sums) total += sum * sum;
        double ratioTotal = smpte ? Envelope(spectrum, f2 / n * rate, rate, n, window)
            : Math.Sqrt(total) * (standard == ImdMeasurementStandard.Dfd ? .5 : 1);
        int resolution = (int)((difference ? f2 / n - f1 / n : f1 / n) * n);
        return new(f1 / n * rate, f2 / n * rate, ratioTotal, values, noise, resolution) { RmsLevel = rms };
    }

    // SMPTE 的总读数从解析信号包络获得。四个额外频格与原版 BandpassWeightingFilter 的半开区间一致。
    private static double Envelope(Complex[] spectrum, double carrier, int rate, int n, SequenceFftWindow window)
    {
        var analytic = new Complex[n];
        int start = Math.Max(0, (int)Math.Floor((double)n / rate * (carrier - 500)) - 3);
        int stop = Math.Min(n / 2, (int)Math.Floor((double)n / rate * (carrier + 500)) + 3);
        for (int i = start; i < stop; i++) analytic[i] = i == 0 ? spectrum[i] : 2 * spectrum[i];
        SequenceTransform.Inverse(analytic, stableRoots: true);
        var envelope = Array.ConvertAll(analytic, z => Math.Sqrt(z.Real * z.Real + z.Imaginary * z.Imaginary));
        var power = SequenceFftWindow.Power(window.Transform(envelope), n, spectrum.Length);
        double dc = 0, modulation = 0;
        for (int i = 0; i < window.HalfWidth; i++) dc += power[i];
        for (int i = window.HalfWidth + 4; i < power.Length; i++) modulation += power[i];
        return dc > 0 ? Math.Sqrt(2 * modulation / dc) : 0;
    }

    private static int Peak(double[] power)
    {
        int peak = 0;
        for (int i = 1; i < power.Length; i++) if (power[i] > power[peak]) peak = i;
        return peak;
    }

    private static double Band(double[] power, int center, int width, bool digital)
    {
        double sum = 0;
        for (int i = Math.Max(1, center - width); i <= Math.Min(power.Length - 1, center + width); i++) sum += power[i];
        return Math.Sqrt(digital ? 2 * sum : sum);
    }

    private static void ClearBand(double[] power, int center, int width, int minimum = 0)
    {
        int first = Math.Max(minimum, center - width), last = Math.Min(power.Length - 1, center + width);
        if (last >= first) Array.Clear(power, first, last - first + 1);
    }

    private static double SecondPeakNoise(double[] power, int peak, int width)
    {
        double bin = SequenceTransform.Centroid(power, peak, width);
        if (!double.IsFinite(bin)) return double.PositiveInfinity;
        double level = Band(power, (int)Math.Round(bin), width, false);
        // XfrmObj 传入副峰中心格的功率作为 NoiseCore 的 firstPeakLevel，原式会再次平方。
        level = Math.Sqrt(power[peak] * power[peak] + level * level);
        Array.Clear(power, 0, width);
        Array.Clear(power, power.Length - width, width);
        for (int order = 1; order < 20; order++) ClearBand(power, (int)Math.Round(order * bin), width);
        double noise = 0;
        for (int i = 0; i < power.Length; i++) noise += power[i] * ((double)i / (power.Length - 1));
        return level > 0 ? Math.Sqrt(noise) / level : double.PositiveInfinity;
    }
}

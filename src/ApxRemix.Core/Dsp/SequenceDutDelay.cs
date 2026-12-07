using System.Numerics;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/dec05-delay/README.md
// DelaySettingsKind 的三个结果共用同一份输入。相关横轴按 DUT 延迟递增，波形轴相对采集触发点。
public sealed record DutDelayReading(double[] Seconds, double[] LagSeconds, double[][] Correlation,
    double[] TimeSeconds, double[][] Samples);

public static class SequenceDutDelay
{
    // APx500 PsuedoNoiseSignal.Generate 的 PRS 是随机正负虚谱的逆变换，MLS 是移位寄存器。
    // 两种激励均先形成整段白序列，再任选一次零初态的四节粉红滤波。seed 仅供重复实验。
    public static double[] Generate(string sequence, int length, string shape, int? seed = null)
    {
        if (length is not (16384 or 32768 or 65536 or 131072)) throw new ArgumentOutOfRangeException(nameof(length));
        double[] wave = new double[length];
        if (sequence == "PRS")
        {
            var random = new Random(seed ?? unchecked((int)DateTime.Now.Ticks));
            var bins = new Complex[length];
            for (int k = 0; k < length; k++)
                bins[k] = new(0, Math.Cos(Math.Round(random.NextDouble()) * Math.PI));
            FftEngine.InverseInPlace(bins, stableRoots: true);
            double peak = bins.Max(value => Math.Abs(value.Real));
            for (int i = 0; i < length; i++) wave[i] = bins[i].Real / peak;
        }
        else if (sequence == "MLS")
        {
            // 2^m 个样本超过 m 位寄存器的完整周期 2^m−1，因此原版选 m+1 位。
            // PrimitivePolynomial 中的抽头 i 对应向前回看 i 个样本，位 1 对应幅值 −1。
            ReadOnlySpan<int> taps = length switch
            {
                16384 => [15, 1], 32768 => [16, 15, 13, 4], 65536 => [17, 3], _ => [18, 7]
            };
            Array.Fill(wave, -1.0, 0, taps[0]);
            for (int i = taps[0]; i < length; i++)
            {
                double value = 1;
                foreach (int tap in taps) value *= wave[i - tap];
                wave[i] = value;
            }
        }
        else throw new ArgumentOutOfRangeException(nameof(sequence));
        if (shape == "White") return wave;
        if (shape != "Pink") throw new ArgumentOutOfRangeException(nameof(shape));
        // PinkFilter(1) 的四个二阶节。反馈系数按分母符号存储，转置直接二型每节独立清零。
        Filter(0.3740529574539675, -0.002596749381799425, -0.027560817474025952, -0.411821760576458, -0.0663712944860441);
        Filter(1, -1.58017403308897, 0.617076233493207, -1.72824859127948, 0.743721867889574);
        Filter(1, -1.92557252976987, 0.926690850864133, -1.95257796300235, 0.953028943333014);
        Filter(1, -1.99089907596273, 0.990909023416796, -1.99612175255077, 0.996123151703015);
        return wave;

        void Filter(double b0, double b1, double b2, double a1, double a2)
        {
            double s1 = 0, s2 = 0;
            for (int i = 0; i < wave.Length; i++)
            {
                double x = wave[i], y = b0 * x + s1;
                s1 = -a1 * y + b1 * x + s2;
                s2 = -a2 * y + b2 * x;
                wave[i] = y;
            }
        }
    }

    // 同采样率分支。调用方先按独立的起播标记截取输入，不能用待测响应的峰值对齐。
    // triggerPosition 只改变 Acquired Waveform 的横轴，不从原版相关延迟再扣一次。
    public static DutDelayReading Analyze(double[] reference, double[][] samples, int rate,
        double triggerPosition = 0, CancellationToken token = default)
    {
        if (rate <= 0) throw new ArgumentOutOfRangeException(nameof(rate));
        if (reference.Length == 0 || samples.Length == 0 || samples[0].Length == 0 ||
            samples.Any(ch => ch.Length != samples[0].Length)) throw new ArgumentException("Expected non-empty aligned channels.");
        int count = samples[0].Length, size = checked(reference.Length + count - 1);
        int n = checked((int)BitOperations.RoundUpToPowerOf2((uint)size));
        var x = new Complex[n];
        double energy = 0;
        for (int i = 0; i < reference.Length; i++) { x[i] = reference[i]; energy += reference[i] * reference[i]; }
        token.ThrowIfCancellationRequested();
        FftEngine.ForwardInPlace(x, stableRoots: true);
        var lags = new double[size];
        var time = new double[count];
        for (int i = 0; i < size; i++) lags[i] = (i - reference.Length + 1) / (double)rate;
        for (int i = 0; i < count; i++) time[i] = (i - triggerPosition) * (1.0 / rate);
        var delays = new double[samples.Length];
        var correlations = new double[samples.Length][];
        var y = new Complex[n];
        for (int c = 0; c < samples.Length; c++)
        {
            token.ThrowIfCancellationRequested();
            Array.Clear(y);
            double inputEnergy = 0;
            for (int i = 0; i < count; i++) { y[i] = samples[c][i]; inputEnergy += samples[c][i] * samples[c][i]; }
            // 原版 X·conj(Y)，随后对 lags 取负并逆序。这里保留原处理方向和严格大于的选峰次序。
            FftEngine.ForwardInPlace(y, stableRoots: true);
            for (int i = 0; i < n; i++) y[i] = x[i] * Complex.Conjugate(y[i]);
            FftEngine.InverseInPlace(y, stableRoots: true);
            double scale = 1 / Math.Sqrt(energy * inputEnergy);
            var row = correlations[c] = new double[size];
            double best = 0;
            int winner = count - 1;
            for (int lag = 1 - count; lag < reference.Length; lag++)
            {
                double r = y[lag < 0 ? n + lag : lag].Real * scale;
                row[reference.Length - 1 - lag] = r;
                if (Math.Abs(r) > best) { best = Math.Abs(r); winner = -lag; }
            }
            delays[c] = winner / (double)rate;
        }
        return new(delays, lags, correlations, time, samples);
    }
}

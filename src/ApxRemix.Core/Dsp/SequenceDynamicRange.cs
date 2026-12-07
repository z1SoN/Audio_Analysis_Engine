using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/dec05-dynamic-range/README.md
// 两段都按满幅正弦 = 1 的数字标度。参考量为全部交流有效值，弱信号分母包含谐波和噪声。
public readonly record struct DynamicRangeReading(double Signal, double Residual)
{
    public double Decibels => Signal > 0 && Residual > 0 ? 20 * Math.Log10(Signal / Residual) : double.NaN;
}

public sealed record SequenceDynamicRange(int Rate, AnalyzerWeighting Weighting = AnalyzerWeighting.Ccir2k,
    double LowpassHz = 20000, double PathHighpassHz = 0, double PathButterworthHz = 0,
    AnalyzerWeighting PathWeighting = AnalyzerWeighting.Flat, double ResidualHighpassHz = 0)
{
    // State 的自由运行采集取至少 1024 点，再向上取 Om 支持的 FFT 长度。
    public int RecordLength(bool external) =>
        SequenceTransform.NextLength(Math.Max(1024, (int)Math.Ceiling(Rate * (external ? .2 : .1))));

    public double Signal(ReadOnlySpan<double> pcm) => Analyze(pcm, false, null).RmsLevel;
    public double Residual(ReadOnlySpan<double> pcm, double? generatorHz) => Analyze(pcm, true, generatorHz).ThdNLevel;

    private SequenceToneReading Analyze(ReadOnlySpan<double> pcm, bool weak, double? generatorHz)
    {
        // State.oN6TW1e85lO 把频率除以 Nyquist 作为 freqHint，采用同步正弦扣除；
        // 调用 AnalyzeFiltered 时频率参数用 Hz。低通阻带到 150 dB，斜率 1000 dB/dec。
        double cutoff = LowpassHz > 0 ? LowpassHz : Rate * .5;
        double bandwidth = Math.Min(1, cutoff * Math.Pow(10, .15) / (Rate * .5));
        bool previous = SequenceBinEstimator.DesktopWorksheet;
        SequenceBinEstimator.DesktopWorksheet = true;
        try
        {
            double binWidth = (double)Rate / pcm.Length;
            double first = Math.Max(0, Math.Floor(ResidualHighpassHz / binWidth) + 1 - (int)Math.Max(1, ResidualHighpassHz / 100));
            double stop = Math.Ceiling(ResidualHighpassHz * Math.Pow(10, -.15) / binWidth);
            double ResidualGain(double hz)
            {
                double gain = Weighting switch
                {
                    AnalyzerWeighting.Ccir2k or AnalyzerWeighting.Ccir1k => CcirPower(hz, Weighting == AnalyzerWeighting.Ccir1k),
                    _ => AudioMetricsAnalyzer.ComputeWeightingPowerGain(hz, Weighting)
                };
                if (ResidualHighpassHz <= 0 || hz >= first * binWidth) return gain;
                if (hz < stop * binWidth) return 0;
                double amplitude = Math.Pow(hz / ResidualHighpassHz, 50);
                return gain * amplitude * amplitude;
            }
            return SequenceToneMeasurement.AnalyzeFiltered(pcm, Rate, PathHighpassHz, PathButterworthHz, cutoff,
                PathWeighting, AnalyzerWeighting.Flat, dcCoupled: false, bandwidthFraction: bandwidth,
                frequencyHintHz: generatorHz, residualPowerGain: weak ? ResidualGain : null);
        }
        finally { SequenceBinEstimator.DesktopWorksheet = previous; }
    }

    // Om 的 CCIR-2k 在 Hz 与 dB 之间作 PCHIP 插值，CCIR-1k 在同一曲线上平移 5.6 dB。
    // 这组频点来自 10.0.0.17 的 WtFilterWrapper，不能用 Bench 实时模拟原型代替。
    private static readonly double[] Hertz = [7.88,15.75,31.5,63,100,200,400,800,1000,2000,3150,4000,5000,
        6300,7100,8000,9000,10000,12500,14000,16000,20000,31500,96000,1000000];
    private static readonly double[] Db = [-47.5,-41.5,-35.5,-29.5,-25.4,-19.4,-13.4,-7.5,-5.6,0,3.4,4.9,6.1,
        6.6,6.4,5.8,4.5,2.5,-5.6,-10.9,-17.3,-27.8,-48.3,-100.6,-300];
    private static readonly double[] Slope = FitSlopes();

    private static double[] FitSlopes()
    {
        var h = new double[Hertz.Length - 1];
        var d = new double[h.Length];
        var result = new double[Hertz.Length];
        for (int i = 0; i < d.Length; i++)
        {
            h[i] = Hertz[i + 1] - Hertz[i];
            d[i] = (Db[i + 1] - Db[i]) / h[i];
        }
        // 转折点的导数为零。其余内部点采用相邻割线斜率的加权调和平均。
        for (int i = 1; i < result.Length - 1; i++)
        {
            double a = d[i - 1], b = d[i];
            if (a * b <= 0) continue;
            double span = h[i - 1] + h[i], scale = Math.Max(Math.Abs(a), Math.Abs(b));
            double left = (h[i - 1] + span) / (3 * span), right = (h[i] + span) / (3 * span);
            result[i] = Math.Min(Math.Abs(a), Math.Abs(b)) / (left * a / scale + right * b / scale);
        }
        // 此固定表的端部均单调，单侧三点导数与端部割线同号。
        result[0] = ((2 * h[0] + h[1]) * d[0] - h[0] * d[1]) / (h[0] + h[1]);
        result[^1] = ((2 * h[^1] + h[^2]) * d[^1] - h[^1] * d[^2]) / (h[^1] + h[^2]);
        return result;
    }

    private static double CcirPower(double frequency, bool oneKhz)
    {
        int index = Array.BinarySearch(Hertz, frequency);
        int i = Math.Clamp((index < 0 ? ~index : index) - 1, 0, Hertz.Length - 2);
        double width = Hertz[i + 1] - Hertz[i], dx = frequency - Hertz[i];
        double secant = (Db[i + 1] - Db[i]) / width;
        double a = (secant - Slope[i]) / width, b = (Slope[i + 1] - secant) / width;
        double db = (((b - a) / width * dx + (2 * a - b)) * dx + Slope[i]) * dx + Db[i];
        return Math.Pow(10, (db + (oneKhz ? 5.6 : 0)) / 10);
    }
}

// 文件与外部源没有已知的切换时间。先确认正弦，再从下一条记录开始搜索信号电平跨越。
// State 的两个搜索阶段都以任一通道大于 10 倍为门限，触发后仍纳入三条完整记录。
public sealed class DynamicRangeDetector
{
    private double[]? _maximum, _minimum, _residual;
    private int _tail = -1;
    public bool WaitingForTone => _maximum == null;
    public bool Complete => _tail == 0;
    public bool CollectingTail => _tail > 0;

    public void Push(ReadOnlySpan<DynamicRangeReading> channels)
    {
        if (Complete) throw new InvalidOperationException("Dynamic range acquisition is complete.");
        if (channels.IsEmpty) throw new ArgumentException("No input channels.");
        if (_maximum == null)
        {
            foreach (var sample in channels)
            {
                if (!(Math.Max(sample.Signal, sample.Residual) / Math.Min(sample.Signal, sample.Residual) > 10)) continue;
                _maximum = new double[channels.Length];
                _minimum = Enumerable.Repeat(double.MaxValue, channels.Length).ToArray();
                _residual = Enumerable.Repeat(double.MaxValue, channels.Length).ToArray();
                break;
            }
            return;
        }
        if (channels.Length != _maximum.Length) throw new InvalidOperationException("Input channel count changed.");
        bool crossed = false;
        for (int i = 0; i < channels.Length; i++)
        {
            _maximum[i] = Math.Max(_maximum[i], channels[i].Signal);
            _minimum![i] = Math.Min(_minimum[i], channels[i].Signal);
            _residual![i] = Math.Min(_residual[i], channels[i].Residual);
            crossed |= _maximum[i] / _minimum[i] > 10;
        }
        if (_tail > 0) _tail--;
        else if (crossed) _tail = 3;
    }

    public DynamicRangeReading[] Finish()
    {
        if (!Complete) throw new InvalidOperationException("Dynamic Range needs alternating signal and residual levels followed by three more records.");
        return _maximum!.Select((level, i) => new DynamicRangeReading(level, _residual![i])).ToArray();
    }
}

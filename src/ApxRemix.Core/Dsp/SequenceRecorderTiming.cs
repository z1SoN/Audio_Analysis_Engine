using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/dec05-seqrec/README.md
// 以输入样本为时钟。Measurement 连续等长分段，Noise 在相邻触发间留出重新布防的时间。
public readonly record struct SequenceRecorderTiming(int Rate, double Period, int Length, int Count, bool Noise)
{
    public int Start(int point) => Noise ? checked((int)Math.Round(point * Period * Rate)) : checked(point * Length);
    public int Samples => checked(Start(Count - 1) + Length);

    public static SequenceRecorderTiming Create(int rate, double readings, double seconds, bool noise)
    {
        if (rate <= 0 || !double.IsFinite(readings) || readings <= 0 || !double.IsFinite(seconds) || seconds <= 0)
            throw new ArgumentOutOfRangeException(nameof(rate));
        double period = 1 / readings;
        int length = checked((int)Math.Ceiling(period * rate));
        if (noise)
        {
            // Om GoodDurationBelow(256, 0.95 * T)。复用现有 GoodLengths 点数表，
            // 二分找不超过目标值的最后一种支持长度，不把采样间隔也缩到窗长。
            // ComputePrevGoodLength 的第一档实测为 512，低于首档时返回首档。
            int target = Math.Max(512, (int)Math.Floor(.95 * period * rate));
            int lo = 512, hi = target;
            while (lo < hi)
            {
                int mid = (lo + hi + 1) / 2;
                if (SequenceTransform.NextLength(mid, true) <= target) lo = mid;
                else hi = mid - 1;
            }
            length = lo;
        }
        // Noise 在当前窗结束达到扫掠时长且至少两笔时停止。Measurement 的普通音频
        // 工作表只处理完整记录，末段不足一窗的编码/录音尾部不作为新的测量点。
        int count = noise ? Math.Max(2, checked((int)Math.Ceiling((seconds - (double)length / rate) / period)) + 1)
            : Math.Max(1, checked((int)Math.Floor(seconds * readings)));
        return new(rate, period, length, count, noise);
    }
}

public static partial class SequenceToneMeasurement
{
    // State 115058–115080 根据陷波跟踪方式选窗。44.1 kHz 每秒 20 笔为 2205 点，
    // 不能为迎合普通偶数帧入口而跳过样本或把下一帧的第一个样本提前借用。
    public static SequenceToneReading AnalyzeRecorder(ReadOnlySpan<double> samples, int rate, bool noise,
        double hp, double lp, double aes17, AnalyzerWeighting input, AnalyzerWeighting residual,
        double? generatorHz, double? fixedHz, bool dcCoupled)
    {
        var window = noise ? FftWindowType.Hann : generatorHz.HasValue || fixedHz.HasValue
            ? FftWindowType.Equiripple : FftWindowType.BlackmanHarris;
        return AnalyzeCore(samples, rate, hp, lp, aes17, input, noise ? AnalyzerWeighting.Flat : residual,
            window, true, dcCoupled, 1, generatorHz, fixedHz, 20, AnalyzerWeighting.Flat, 0,
            excludeNyquist: false, allowOddLength: true);
    }
}


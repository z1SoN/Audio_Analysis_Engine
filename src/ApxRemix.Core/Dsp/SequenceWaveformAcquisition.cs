namespace ApxRemix.Core.Dsp;

// @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
// 一次 Start 拥有一组独立的逐样本平均器。原版 Signal Acquisition 没有频谱分析级，允许奇数长度。
public sealed class SequenceWaveformAcquisition(int rate, int averages, int? positiveCrossingChannel)
{
    private sealed class State
    {
        internal double[]? Data;
        internal int Count;
        internal bool Invalid;
    }

    private State[]? history;

    public (double[] Time, double[][] Waveform) Push(double[][] frame)
    {
        if (rate <= 0 || averages < 1 || frame.Length == 0 || frame[0].Length < 256 ||
            frame.Any(c => c.Length != frame[0].Length))
            throw new ArgumentException("Signal Acquisition requires at least 256 synchronous samples per channel.");
        if (positiveCrossingChannel is int index && (uint)index >= frame.Length)
            throw new ArgumentException("Trigger channel is not present.");
        history ??= frame.Select(_ => new State()).ToArray();
        if (history.Length != frame.Length || history[0].Data is { } first && first.Length != frame[0].Length)
            throw new InvalidOperationException("Input format changed during acquisition.");

        // 过零时刻取本次未经平均的触发通道。预触发点仍显示在负时间，其他触发从零开始。
        double zero = positiveCrossingChannel is int ch ? SequenceSignalAnalyzer.InterpolatePositiveZeroCrossing(frame[ch]) : 0;
        var output = new double[frame.Length][];
        for (int i = 0; i < frame.Length; i++)
        {
            var state = history[i];
            SequenceSignalAnalyzer.Accumulate(ref state.Data, ref state.Count, ref state.Invalid, frame[i],
                averages, SequenceAverage.Synchronous);
            output[i] = (double[])state.Data!.Clone();
        }
        double dt = 1.0 / rate;
        var time = new double[frame[0].Length];
        for (int k = 0; k < time.Length; k++) time[k] = k * dt - zero * dt;
        return (time, output);
    }
}

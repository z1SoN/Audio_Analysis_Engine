namespace ApxRemix.Core.Dsp;

// Only AudioEngineManager's panel pipelines allocate this history. The same
// ring lock protects the input callback and reads of the latest complete packet.
internal sealed class MonitorSampleHistory
{
    private const int Capacity = 65536;
    private readonly double[][] _channels = [new double[Capacity], new double[Capacity]];
    private int _cursor;
    internal int Count { get; private set; }

    internal void Append(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
    {
        int first = Math.Min(Capacity - _cursor, left.Length);
        left[..first].CopyTo(_channels[0].AsSpan(_cursor));
        right[..first].CopyTo(_channels[1].AsSpan(_cursor));
        left[first..].CopyTo(_channels[0]);
        right[first..].CopyTo(_channels[1]);
        _cursor = (_cursor + left.Length) % Capacity;
        Count = Math.Min(Capacity, Count + left.Length);
    }

    internal double[] Read(int channel, int count, int trailing)
    {
        int start = (_cursor + Capacity - trailing - count) % Capacity;
        int first = Math.Min(Capacity - start, count);
        var samples = new double[count];
        _channels[channel].AsSpan(start, first).CopyTo(samples);
        _channels[channel].AsSpan(0, count - first).CopyTo(samples.AsSpan(first));
        return samples;
    }
}

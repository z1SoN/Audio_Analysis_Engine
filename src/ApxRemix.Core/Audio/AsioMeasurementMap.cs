using ApxRemix.Core.Models;

namespace ApxRemix.Core.Audio;

// @doc ../../../../tests/artifacts/dec05-asio/README.md
// 标准 ASIO 回调与 APx 专用回环进程在解码后使用同一张逻辑表。下标是打开的槽号，非物理端口号。
internal static class AsioMeasurementMap
{
    public static int[]? Freeze(int[]? sources)
    {
        if (sources is { Length: 0 or > SignalPathConfig.MaxAsioChannels } ||
            sources?.Any(s => (uint)s >= SignalPathConfig.MaxAsioChannels) == true)
            throw new InvalidOperationException("ASIO measurement channels and sources must be in the range 1–16.");
        return sources?.ToArray();
    }

    public static int[] Depths(int[] depths, int[]? sources) =>
        sources?.Select(i => i < depths.Length ? depths[i] : 0).ToArray() ?? depths;

    public static double[][] CopyChannels(double[][] slots, int[]? sources)
    {
        if (sources == null) return slots;
        var logical = new double[sources.Length][];
        for (int i = 0; i < sources.Length; i++)
        {
            // EQ 和输入校准均可原地修改数组，因此不能让重复源共用后续的存储。
            int source = sources[i];
            if (source < slots.Length) logical[i] = (double[])slots[source].Clone();
            else
            {
                logical[i] = new double[slots[0].Length];
                Array.Fill(logical[i], double.NaN);
            }
        }
        return logical;
    }
}

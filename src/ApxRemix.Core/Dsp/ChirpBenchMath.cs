// ============================================================================
// 《模块导读》ChirpBenchMath.cs —— 连续扫频衍生结果（平坦度偏差与自定义谐波组合）
// ============================================================================
// 【在内核中的定位】
// - 上游：ContinuousSweepAnalyzer / ChirpResultMath 提取出的基础幅频曲线（fundamental）
//   以及各阶独立谐波产物电平谱（H2..H20，单位 dBFS）。
// - 下游：Bench Chirp 面板上的衍生结果曲线与仪表读数（如 Deviation ±dB 平坦度、
//   自定义阶次组合如“H2+H3+H5”的失真电平或失真比 %）。
// - 解决的核心问题：一次 Chirp 扫频已经把 H2..H20 的绝对产物电平全部解出来了，用户
//   事后切换“只看偶次谐波”“切换 IEC/IEEE 分母口径”“打开 Normalized 归一化谐波”或
//   “改变通带平坦度统计上下限”时，无需重新发声采集，只需在此模块做纯数学重组。
//
// 【直观类比 -> 数学模型】
// 1. Deviation（带内偏差）：在选定频段 [MinHz, MaxHz] 内（含端点插值）找幅频响应的
//    最大值 Y_max 与最小值 Y_min，按 APx500 口径报告对称半跨度 0.5·(Y_max - Y_min)（±dB）。
// 2. Distortion（任意谐波集合合成）：
//    - 功率求和：若选定谐波集合 S ⊆ {2..20}，第 k 阶在基频 f 处的电平为 L_k(f)（dB），
//      则总谐波相对功率和 P = Σ_{k∈S} 10^{(L_k(f) - L_ref) / 10}（绝对电平模式无 L_ref）；
//    - 归一化（Normalized）与非归一化之分：
//      * 非归一化（常规失真比）：L_ref = L_fund(f)，即把 f 激发出的第 k 次谐波（落在 k·f）
//        除以基频 f 处的基波输出；
//      * 归一化（Normalized，常用于扬声器等频响不平坦器件）：L_ref = L_fund(k·f)，即除以
//        器件在发射频率 k·f 处的线性响应，剥离扬声器在 k·f 处的共振峰对谐波读数的放大！
//    - IEC vs IEEE 失真比定义：
//      * IEEE（相对纯基波）：THD% = 100 · √P
//      * IEC（相对基波+谐波总有效值）：THD% = 100 · √(P / (1 + P))
//
// 【推荐阅读顺序】
// 依次阅读 SelectedOrders（解析阶次列表）、Deviation（通带平坦度）、Distortion（功率合成与口径换算）。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

public static class ChirpBenchMath
{
    /// <summary>
    /// 解析用户选择的谐波阶次：单阶模式返回 <c>[Order]</c>，求和模式解析逗号/分号/空格分隔的
    /// 阶次字符串并去重排序（有效范围 2..20；含非法项时返回空数组）。
    /// </summary>
    public static int[] SelectedOrders(BenchChirpResultSettings settings)
    {
        if (!settings.Sum) return [settings.Order];
        var orders = new SortedSet<int>();
        foreach (var part in settings.Orders.Split([',', ';', ' '], StringSplitOptions.RemoveEmptyEntries))
        {
            if (!int.TryParse(part, out int order) || order is < 2 or > 20) return [];
            orders.Add(order);
        }
        return orders.ToArray();
    }

    /// <summary>
    /// 计算幅频曲线 <paramref name="level"/>（横轴 Hz，纵轴 dB）在指定通带 <c>[MinHz, MaxHz]</c> 内的
    /// 对称偏差值 <c>0.5 · (max - min)</c>（单位：±dB），对齐 APx500 <c>DeviationMeterKind</c> 口径。
    /// </summary>
    public static BenchTrace? Deviation(BenchTrace level, BenchChirpResultSettings settings)
    {
        double value = DeviationDb(level, settings.MinHz, settings.MaxHz);
        return double.IsNaN(value) ? null : new([1], [value]);
    }

    // @doc ../../../../tests/artifacts/measurement-validation/dec05/README.md
    // APx500.State 的 DeviationMeterKind 由所有频响结果共用。输入为 Hz 与 dB，
    // 只在真实覆盖范围内补两端插值，不外推，不把无效频格两侧直接连起来。
    public static double DeviationDb(BenchTrace level, double lo, double hi)
    {
        if (!(lo <= hi) || level.X.Length != level.Y.Length) return double.NaN;
        double min = double.PositiveInfinity, max = double.NegativeInfinity;
        void Include(double y)
        {
            if (double.IsNaN(y)) return;
            min = Math.Min(min, y);
            max = Math.Max(max, y);
        }
        for (int i = 0; i < level.X.Length; i++)
            if (level.X[i] >= lo && level.X[i] <= hi) Include(level.Y[i]);
        Include(InterpolateDb(level, lo));
        Include(InterpolateDb(level, hi));
        if (min > max) return double.NaN;
        return min == max ? 0 : (max - min) / 2;
    }

    // Om.LogXLogYInterpolate 对线性幅度取对数，等价于在 log(Hz) 上对 dB 插值。
    // Relative Level 在没有插值时回退到最近点；Deviation 忽略超界端点。
    public static double InterpolateDb(BenchTrace level, double hz, bool nearest = false)
    {
        var x = level.X;
        var y = level.Y;
        if (x.Length == 0 || x.Length != y.Length || !double.IsFinite(hz)) return double.NaN;
        int step = x[^1] > x[0] ? 1 : -1;
        int first = step == 1 ? 0 : x.Length - 1, last = x.Length - 1 - first;
        if (hz >= x[first] && hz <= x[last])
        {
            for (int i = first; i != last + step; i += step)
            {
                if (x[i] == hz && !double.IsNaN(y[i])) return y[i];
                if (!(x[i] >= hz)) continue;
                if (i != first && x[i - step] > 0 && double.IsFinite(y[i - step]) && double.IsFinite(y[i]))
                    return y[i - step] + (y[i] - y[i - step]) * Math.Log(hz / x[i - step]) / Math.Log(x[i] / x[i - step]);
                break;
            }
        }
        if (!nearest) return double.NaN;
        double distance = double.PositiveInfinity, result = double.NaN;
        for (int i = 0; i < x.Length; i++)
        {
            double delta = hz > 0 && x[i] > 0 ? Math.Abs(Math.Log(x[i] / hz)) : Math.Abs(x[i] - hz);
            if (delta < distance) (distance, result) = (delta, y[i]);
        }
        return result;
    }

    /// <summary>
    /// 按 <paramref name="settings"/> 组合选定谐波阶次（单阶或多阶功率求和），输出失真曲线。
    /// <paramref name="ratio"/> 为 <c>false</c> 时输出绝对合成电平（dBFS）；
    /// 为 <c>true</c> 时输出失真比（%，按 <c>settings.Iec</c> 区分 IEC / IEEE，按 <c>settings.Normalized</c> 区分发射频点归一化）。
    /// </summary>
    public static BenchTrace? Distortion(BenchTrace fundamental, Func<int, BenchTrace?> measuredProduct,
        BenchChirpResultSettings settings, bool ratio)
    {
        var orders = SelectedOrders(settings);
        var spectra = orders.Select(measuredProduct).ToArray();
        if (orders.Length == 0 || spectra.Any(t => t is null)) return null;
        // A normalized product is referenced to the fundamental at that product's emitted frequency.
        // 将基波曲线按频率升序整理，供后续对任意激励频率 f 或谐波发射频率 k·f 插值查询基波参考电平。
        var sorted = fundamental.X.Zip(fundamental.Y).Where(p => double.IsFinite(p.Second)).OrderBy(p => p.First).ToArray();
        var reference = new BenchTrace(sorted.Select(p => p.First).ToArray(), sorted.Select(p => p.Second).ToArray());
        if (reference.X.Length == 0) return null;
        var x = spectra[0]!.X;
        if (spectra.Any(s => s!.Y.Length != x.Length || !s.X.AsSpan().SequenceEqual(x))) return null;
        var y = new double[x.Length];
        int lastFinite = -1;
        for (int i = 0; i < x.Length; i++)
        {
            double power = 0;
            bool anyFinite = false;
            for (int k = 0; k < orders.Length; k++)
            {
                double db = spectra[k]!.Y[i];
                if (!double.IsFinite(db)) continue;
                if (ratio)
                {
                    // 【初学者最容易混淆的 Normalized 选项】
                    // 假设扬声器在 1 kHz 处输出 80 dB，在 3 kHz 处有个 +10 dB 的盆分裂共振峰（90 dB）。
                    // 激励 1 kHz 时其 3 次谐波（落在 3 kHz）也会被这个共振峰放大 10 dB：
                    // - Normalized = false：除以 1 kHz 处的基波（80 dB），反映实际听感中的谐波占比；
                    // - Normalized = true ：除以 3 kHz 处的基波（90 dB），反映换能器本身的非线性失真程度。
                    double hz = settings.Normalized ? x[i] * orders[k] : x[i];
                    if (settings.Normalized && (hz < reference.X[0] || hz > reference.X[^1])) continue;
                    db -= FrequencyGainTable.GainAtHz(reference, Math.Clamp(hz, reference.X[0], reference.X[^1]));
                }
                // 不同阶谐波彼此正交，合成有效值须在功率域（10^(dB/10)）相加，绝不能把 dB 直接相加
                power += Math.Pow(10, db / 10);
                anyFinite = true;
            }
            if (anyFinite)
            {
                // 绝对电平：10·log10(Σ 10^(L_k/10))（单位 dBFS）；
                // 百分比失真比：IEEE 为 100·√P，IEC 为 100·√(P/(1+P))（当失真很小时两者几乎相同，大失真时 IEC 永远 < 100%）。
                y[i] = !ratio ? 10 * Math.Log10(power) : 100 * Math.Sqrt(settings.Iec ? power / (1 + power) : power);
                if (double.IsFinite(y[i])) lastFinite = i;
            }
            else y[i] = double.NaN;
        }
        if (lastFinite < 0) return null;
        // 裁掉高频末尾全为 NaN 的超奈奎斯特区域（例如 2·f >= Fs/2 之后没有有效谐波）
        return lastFinite == x.Length - 1 ? new(x, y) : new(x[..(lastFinite + 1)], y[..(lastFinite + 1)]);
    }
}

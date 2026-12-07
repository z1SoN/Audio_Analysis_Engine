// ============================================================================
// 《模块导读：ScopeTrace.cs —— 示波器 64 抽头 Sinc 波形重建与亚采样上升沿触发》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：实时采集环回缓冲中截取出的一帧时域 PCM 波形（double[]，单位：线性满幅 FS）。
//    - 下游：Bench 示波器视图（Scope View）渲染层，用于把离散采样点画成稳定、平滑的连续曲线。
//    - 核心职责：解决数字示波器最核心的两个问题——“波形怎么稳住不左右乱晃（触发）”和
//      “高频信号每周期只有几个采样点，直接连折线严重失真怎么办（带限 Sinc 重建）”。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：老式模拟示波器靠“触发电路”在波形每次向上穿过零线时才开始扫描，
//      于是屏幕上的正弦波像被钉子钉住一样静止不动；但数字采样只在整数时刻拍照，
//      真正过零的瞬间几乎总是落在两个采样点之间（小数时刻），若只对齐到整数样本，高频波就会抖动 ±0.5 样本。
//    - 数学模型（香农-奈奎斯特插值定理 + 加窗截断）：
//      对带限信号 x(t)，任意连续时刻 pos（单位：samples）的精确重建为
//          x(pos) = Σ x[n] · sinc(pos - n)
//      工程上将无限长 sinc 截断为 2·Radius = 64 抽头并乘 Blackman 窗（阻带旁瓣约 -58 dB），
//      把 [0, 1) 分数相位离散为 Phases = 512 份预先建表，查询时再对相邻两相位线性插值，
//      实现 O(64) 乘加的高精度亚采样重建；触发查找则在过零区间内做 15 次二分，达到 2⁻¹⁵ 样本分辨率。
//      （注：当屏幕时基拉得很宽、单像素包含多个样本时，渲染层另需按像素柱保留局部峰谷以防混叠丢波峰；
//        本类专门提供高精度重建与触发起点锁定。）
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 CreateWeights（理解 64 抽头 × 512 相 Blackman-Sinc 查表怎么构造）；
//    (2) 再看 Interpolate（理解任意小数坐标的卷积求和与边界权重归一化）；
//    (3) 最后看 FindStart（理解为何倒序找最新上升沿，以及快速线性法 vs. Sinc 二分法的区别）。
// ============================================================================
namespace ApxRemix.Core.Dsp;

public static class ScopeTrace
{
    // 插值核单侧半径（单位：samples），总抽头数 = 2 * Radius = 64 抽头（覆盖 [center - 31, center + 32]）。
    public const int Radius = 32;
    // 将 1 个采样间隔等分为 512 个预计算相位档位（表含 513 行，涵盖相位 0/512 到 512/512 以便线性插值）。
    private const int Phases = 512;
    // 静态只读查表（无可变运行态，多线程并发读取完全安全）。
    private static readonly double[][] Weights = CreateWeights();

    // 为示波显示预计算分数采样位置的插值核。带限波形可用 sinc 重建，用有限长度的窗把计算限制在附近样本。
    // 数学公式：
    //   设查询位置相对中心样本偏移 frac = p / Phases ∈ [0, 1]，第 k 个抽头对应样本索引 offset = k - (Radius - 1)，
    //   则该样本距查询点的距离 x = frac - offset = p/Phases + Radius - 1 - k。
    //   Blackman 窗：w(x) = 0.42 + 0.5·cos(πx / Radius) + 0.08·cos(2πx / Radius)（|x| <= Radius），
    //   核权重：h(x) = w(x) · sin(πx) / (πx)，x = 0 处按极限赋 1.0。
    private static double[][] CreateWeights()
    {
        var table = new double[Phases + 1][];
        for (int p = 0; p <= Phases; p++)
        {
            var row = table[p] = new double[2 * Radius];
            for (int k = 0; k < row.Length; k++)
            {
                // x 是查询位置距该采样点的间隔数。x=0 时 sinc 的极限为 1，直接赋值避免 0/0。
                double x = (double)p / Phases + Radius - 1 - k;
                double a = Math.PI * x;
                double window = .42 + .5 * Math.Cos(a / Radius) + .08 * Math.Cos(2 * a / Radius);
                row[k] = x == 0 ? 1 : window * Math.Sin(a) / a;
            }
        }
        return table;
    }

    // 在以样本数表示的位置上估计波形幅度。整数索引直接取原样本，范围外用 NaN 表明没有数据。
    // 输入：data（线性样本数组）、position（连续样本坐标，单位 samples，范围 [0, data.Length - 1]）。
    // 输出：重建后的瞬时幅度（线性值，越界或非有限输入返回 NaN）。
    // 易踩坑点：靠近数组两端（< 32 点）时卷积窗会被截断，若不除以实际用到的权重和 weights，
    //           直流信号在波形边缘就会出现错误跌落；最后一步 sum / weights 正是直流增益保真校正。
    public static double Interpolate(double[] data, double position)
    {
        if (!double.IsFinite(position) || position < 0 || position > data.Length - 1) return double.NaN;
        int center = (int)Math.Floor(position);
        double phase = (position - center) * Phases;
        int p = Math.Min((int)phase, Phases - 1);
        if (phase == 0) return data[center];
        int start = center - Radius + 1;
        double blend = phase - p, sum = 0, weights = 0;
        // 只使用记录内的有效邻点，在相邻两个预计算相位间平滑过渡，再除以实际权重之和，使常量输入保持常量。
        for (int i = Math.Max(0, start); i < Math.Min(data.Length, start + 2 * Radius); i++)
        {
            int k = i - start;
            double w = Weights[p][k] + blend * (Weights[p + 1][k] - Weights[p][k]);
            sum += w * data[i];
            weights += w;
        }
        return sum / weights;
    }

    // Both traces use this same position on the capture clock, including when Ch2 triggers.
    // 在可显示完整时间跨度的位置中倒序找最近的上升交越。指定电平优先，否则以整段均值为触发电平。
    // 参数：
    //   - reference：触发源声道的时域波形（Ch1 或 Ch2），注意双声道示波器必须共用此返回的 Start，
    //                才能忠实反映 Ch1 与 Ch2 之间的真实相位差；
    //   - span：屏幕计划显示的时间窗宽度（单位：samples，例如 2 ms @ 48 kHz = 96 samples）；
    //   - interpolate：false = 两点线性求交（极快，适合低频）；true = 对 Sinc 重建曲线做 15 次二分求交（精度 1/32768 样本）；
    //   - level：可选触发电平（线性满幅值）；传 NaN 时自动取整段波形均值（即“交流耦合自动过零触发”）。
    // 返回：(Start 亚采样触发起点 samples, Locked 是否成功锁定到有效上升沿)。
    public static (double Start, bool Locked) FindStart(double[] reference, double span, bool interpolate, double level = double.NaN)
    {
        if (!(span > 0) || span >= reference.Length - 1) return (0,false);
        // spare 是能保证右侧还能完整画出 span 长度波形的最晚起点；
        // margin 在首尾各留出最多 Radius=32 样本的保护带，确保触发点附近做 64 抽头 Sinc 插值时不碰边界截断。
        int spare = reference.Length - 1 - (int)Math.Ceiling(span);
        if (spare <= 0) return (0, false);
        int margin = Math.Min(Radius, (spare - 1) / 2);
        int last = spare - margin;
        double mean = double.IsFinite(level) ? level : reference.Average();
        for (int i = last; i > margin; i--)
        {
            double a = reference[i - 1], b = reference[i];
            // 严格上升沿判定：前一点低于触发电平、当前点达到或高于触发电平。
            if (!(a < mean && b >= mean)) continue;
            // 先用相邻样本定位交越区间。快速路径按两点直线求交点，插值路径对重建的波形二分细化位置。
            if (!interpolate) return (i - 1 + (mean - a) / (b - a), true);
            double lo = i - 1, hi = i;
            // 15 次二分将区间长度从 1 sample 压缩至 2⁻¹⁵ ≈ 0.00003 sample，足以锁死 20 kHz 正弦波纹丝不动。
            for (int n = 0; n < 15; n++)
            {
                double mid = (lo + hi) / 2;
                if (Interpolate(reference, mid) < mean) lo = mid; else hi = mid;
            }
            return ((lo + hi) / 2, true);
        }
        // 无合适交越时仍提供可显示完整波形的起点，Locked 告知调用方此次未锁定。
        return (last, false);
    }
}

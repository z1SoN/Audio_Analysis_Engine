// ============================================================================
// 《模块导读：ApxOptimumRegulator.cs —— 自动稳压调节与无导数极值优化器》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：自动测试序列（如“扫频稳压 Regulation”——在每个频点自动调节发生器输出电平 x，
//      使 DUT 输出恰好达到目标电平，即最小化 |Y_dut(x) - Y_target|；“寻找最小 THD+N 最佳工作电平”；
//      或扬声器 Thiele-Small 多参数非线性曲线拟合）。
//    - 下游：通过回调 evaluate(x, out data) 驱动信号发生器与测量引擎采样并返回目标标量值，
//      最终输出最优自变量 OptimalX、最优目标值 OptimalY、附带测量结果 Data 以及完整搜索历史 History。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：想象你蒙着眼睛在一条山谷里找最低点（不能用微积分求坡度，只能靠脚踩测海拔）：
//      (a) 一维 Brent 搜索（RegulateOptimum）：先大步跨着探路，一旦发现“左高、中高、右高”
//          的凹谷三点括号 [a, b]，就优先用三点拟合抛物线直接跳向谷底（超线性快速收敛）；
//          若抛物线步子太激进跑出括号或进展太慢，自动退回稳健的黄金分割步（0.381966 比例收缩）。
//      (b) 多维 Nelder-Mead 单形法（NelderMead）：在 N 维地形上放一个 N+1 顶点的多面体
//          （二维就是三角形），每步把海拔最高的“最差顶点”沿其余顶点质心翻跟头（反射/扩张/收缩），
//          像阿米巴虫一样一路翻滚并收紧到谷底。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看顶部的数据模型（OptimizationObjective / OptimizationPoint / OptimumRegulationResult）；
//    (2) 再读 RegulateOptimum：分“1. 粗扫找括号 + 三等分加密”与“2. 50 步 Brent 精修”两阶段；
//    (3) 最后读 NelderMead，对照“反射 -> 扩张 -> 外/内收缩 -> 整体压缩”四条分支理解单形演进。
// ============================================================================
namespace ApxRemix.Core.Dsp;

// 优化方向：极小化（如最小化失真或目标电平误差）或极大化（如寻找最大输出功率/最大信噪比；内部取负号统一按极小化求解）。
public enum OptimizationObjective { Minimize, Maximize }

// 搜索轨迹中的单次采样记录（X 为调节量如发生器电平，Y 为原始未翻转符号的测量值）。
public sealed record OptimizationPoint(double X, double Y);

// 一维极值调节结果：含最优 X、原始方向上的最优 Y、该点附带的完整测量结构体 Data、全部探索点历史及是否收敛标志。
public sealed record OptimumRegulationResult<TZData>(
    double OptimalX,
    double OptimalY,
    TZData Data,
    OptimizationPoint[] History,
    bool Converged);

/// <summary>
/// APx500 10.0.0.17 极值调节器与无导数优化器独立复刻（对齐 <c>AudioPrecision.Processing.Regulation.Optimization</c>
/// 与 <c>OptimumRegulation&lt;ZDataType&gt;</c>：Brent 黄金分割/抛物线插值一维搜索 + N 维 Nelder-Mead 单形求解器）。
/// </summary>
public static class ApxOptimumRegulator
{
    // 黄金分割补数：(3 - √5) / 2 ≈ 0.38196601125（即 1 - 1/φ），用于在抛物线插值不可靠时保证区间稳健收缩。
    private static readonly double GoldenRatioComplement = 0.5 * (3.0 - Math.Sqrt(5.0));

    // 目标函数委托：输入控制量 x，执行一次物理/仿真测量，返回标量目标值并通过 out 参数带回该点的详细测量数据。
    public delegate double EvalWithData<TZData>(double x, out TZData data);

    /// <summary>对齐 <c>Optimization.BrentMin</c> / <c>OptimumRegulation.Regulate</c>。</summary>
    // 参数说明：
    //   - xStart / xStop：搜索区间的两个端点（如发生器电平 -40 dBFS 到 0 dBFS，允许反向传入）；
    //   - initialSteps：第一阶段均匀粗扫的等分数（至少 2）；
    //   - absTol / relTol：收敛终止的绝对/相对容差（两者皆 0 时自动回退 relTol = 1e-4）；
    //   - measurementsPerPoint：同一 x 重复测量次数取平均，用于压低实测噪声波动；
    //   - objective：极小化或极大化。
    // 易踩坑点：
    //   1) EvalCached 对已测过的精确坐标做了字典缓存，避免反复折腾真实硬件；
    //   2) 若目标函数在 [xStart, xStop] 上严格单调（极值就在端点），经两次 3 倍加密仍未出现内部凹谷时，
    //      直接返回较优端点并标记 Converged = true。
    public static OptimumRegulationResult<TZData> RegulateOptimum<TZData>(
        EvalWithData<TZData> evaluate,
        double xStart,
        double xStop,
        int initialSteps = 10,
        double absTol = 0.0,
        double relTol = 0.0001,
        int measurementsPerPoint = 1,
        OptimizationObjective objective = OptimizationObjective.Minimize)
    {
        if (xStart == xStop)
            throw new ArgumentException("Search bounds xStart and xStop must differ.");
        initialSteps = Math.Max(2, initialSteps);
        measurementsPerPoint = Math.Max(1, measurementsPerPoint);

        var history = new List<OptimizationPoint>();
        var cacheY = new Dictionary<double, double>();
        var cacheZ = new Dictionary<double, TZData>();

        double EvalCached(double x, out TZData z)
        {
            if (cacheY.TryGetValue(x, out double cached) && cacheZ.TryGetValue(x, out var cz))
            {
                z = cz;
                return cached;
            }
            double sum = 0.0;
            z = default!;
            for (int m = 0; m < measurementsPerPoint; m++)
            {
                double raw = evaluate(x, out z);
                if (!double.IsFinite(raw)) throw new InvalidOperationException($"Non-finite evaluation at x={x}.");
                history.Add(new(x, raw));
                sum += raw;
            }
            double avg = sum / measurementsPerPoint;
            double obj = objective == OptimizationObjective.Minimize ? avg : -avg;
            cacheY[x] = obj;
            cacheZ[x] = z;
            return obj;
        }

        // 1. 粗扫描寻找包含极小值的三点括号 [a, b]：
        //    沿步长 step 前进，一旦出现 fPrev > fCurr < fNext，即确认区间 [xPrev, xNext] 内必存在局部极小值。
        double fStart = EvalCached(xStart, out TZData bestZ);
        double xPrev = xStart, fPrev = fStart;
        double step = (xStop - xStart) / initialSteps;
        double xCurr = xStart + step;
        double fCurr = EvalCached(xCurr, out bestZ);
        double a = xStart, b = xStop;
        bool bracketed = false;

        for (int i = 2; i <= initialSteps; i++)
        {
            if (fCurr >= fPrev)
                continue;
            double xNext = xStart + i * step;
            double fNext = EvalCached(xNext, out bestZ);
            if (fNext > fCurr)
            {
                bracketed = true;
                a = xPrev;
                b = xNext;
                break;
            }
            xPrev = xCurr; fPrev = fCurr;
            xCurr = xNext; fCurr = fNext;
        }

        // 若首次粗扫未形成凹谷括号，最多执行两轮 3 倍步长加密探测（跳过 k % 3 == 0 的已测旧节点），
        // 以防狭窄的谐振谷或急剧拐点从粗网格缝隙漏掉；仍未找到则采信较优端点。
        if (!bracketed)
        {
            double fStop = EvalCached(xStop, out bestZ);
            double edgeX = fStart < fStop ? xStart : xStop;
            double edgeF = Math.Min(fStart, fStop);
            double refinedF = edgeF;
            int steps = initialSteps;
            for (int pass = 1; pass < 3 && !bracketed; pass++)
            {
                steps *= 3;
                step = (xStop - xStart) / steps;
                for (int k = 1; k < steps; k++)
                {
                    if (k % 3 == 0) continue;
                    double xProbe = xStart + k * step;
                    refinedF = EvalCached(xProbe, out bestZ);
                    if (refinedF < edgeF)
                    {
                        b = xProbe - step;
                        a = xProbe + (3 - k % 3) * step;
                        bracketed = true;
                        break;
                    }
                }
            }
            if (!bracketed)
            {
                double finalY = objective == OptimizationObjective.Minimize ? edgeF : -edgeF;
                return new(edgeX, finalY, cacheZ[edgeX], history.ToArray(), true);
            }
        }

        // 2. Brent 抛物线 + 黄金分割精修（最多 50 步，精确对齐 Optimization.BrentMin / VUjKrqHGfM，Om.decompiled.cs:4606-4790）
        //    状态变量含义：
        //      - [a, b]：当前严格包含极小值的有效括号区间；
        //      - x：目前函数值最小的最优点；w：次优点；v：上一次的 w；
        //      - d：当前步长，e：倒数第二步的步长（用于判断抛物线步是否确实比历史步缩小了一半以上）；
        //      - 常量 1.4901161193847656e-8 = √(ε_double) = 2⁻²⁶，是双精度下 Brent 法的理论精度极限。
        double effAbsTol = absTol;
        double effRelTol = relTol;
        if (effAbsTol == 0.0 && effRelTol == 0.0) effRelTol = 1e-4;
        if (absTol == 0.0 && a * b < 0.0) effAbsTol = 1e-6 * (b - a);

        double x = a + GoldenRatioComplement * (b - a);
        double w = x, v = x;
        double fx = EvalCached(x, out bestZ);
        double fw = fx, fv = fx;
        double d = 0.0, e = 0.0;
        double loBound = Math.Min(xStart, xStop);
        double hiBound = Math.Max(xStart, xStop);
        if (a > b) (a, b) = (b, a);
        bool converged = false;

        for (int iter = 1; iter <= 50; iter++)
        {
            double xm = 0.5 * (a + b);
            double tol1 = 1.4901161193847656e-8 * Math.Abs(x);
            double tol2 = 2.0 * tol1;
            if (Math.Abs(x - xm) > tol2 - 0.5 * (b - a))
            {
                double p = 0.0, q = 0.0, r = 0.0;
                if (Math.Abs(e) > tol1)
                {
                    // 过三点 (v, fv), (w, fw), (x, fx) 拟合二次抛物线，求其顶点相对 x 的偏移量 d = p / q。
                    r = (x - w) * (fx - fv);
                    q = (x - v) * (fx - fw);
                    p = (x - v) * q - (x - w) * r;
                    q = 2.0 * (q - r);
                    if (q > 0.0) p = -p; else q = -q;
                    r = e;
                    e = d;
                }

                double u;
                // 仅当抛物线试探点落在 (a, b) 内且步长严格小于前两步步长的一半时才采纳，否则切回黄金分割步保证收敛。
                if (Math.Abs(p) < 0.5 * Math.Abs(q * r) && p > q * (a - x) && p < q * (b - x))
                {
                    d = p / q;
                    u = x + d;
                    if (u - a < tol2 || b - u < tol2) d = x < xm ? tol1 : -tol1;
                }
                else
                {
                    e = (x < xm ? b : a) - x;
                    d = GoldenRatioComplement * e;
                }

                u = x + (Math.Abs(d) >= tol1 ? d : (d > 0.0 ? tol1 : -tol1));
                u = Math.Clamp(u, loBound, hiBound);
                double fu = EvalCached(u, out TZData zu);

                if (fu <= fx)
                {
                    if (u < x) b = x; else a = x;
                    v = w; fv = fw;
                    w = x; fw = fx;
                    x = u; fx = fu; bestZ = zu;
                }
                else
                {
                    if (u < x) a = u; else b = u;
                    if (fu <= fw || w == x) { v = w; fv = fw; w = u; fw = fu; }
                    else if (fu <= fv || v == x || v == w) { v = u; fv = fu; }
                }
            }

            // 按调用方指定的绝/相对容差检查括号半宽是否已足够小。
            double stopTol = effAbsTol + effRelTol * Math.Abs(x);
            double xmPost = 0.5 * (a + b);
            if (Math.Abs(x - xmPost) <= 2.0 * stopTol - 0.5 * (b - a))
            {
                converged = true;
                break;
            }
        }

        double reportedY = objective == OptimizationObjective.Minimize ? fx : -fx;
        return new(x, reportedY, bestZ, history.ToArray(), converged);
    }

    /// <summary>对齐 <c>Optimization.NelderMead</c>（5% 初始单形步长、方差 &lt; tol² 或单形尺寸 &lt; 1e-12 终止）。</summary>
    // N 维无导数单形极小化：
    //   1) 初始化：以 x0 为顶点 0，其余 n 个顶点分别沿第 j 个坐标轴偏移 +5%（该维为 0 时取 0.00025），形成 n+1 顶点单形；
    //   2) 每轮计算除最差点 worst 外的质心 centroid，然后依次尝试标准 Nelder-Mead 几何操作：
    //      - 反射（α = 1）：reflected = 2·centroid - worst；若优于次差点且不优于最优点，直接替换 worst；
    //      - 扩张（γ = 2）：若反射打破最优纪录，沿同一方向再迈一步看能否更低；
    //      - 收缩（ρ = 0.5）：反射不佳时，若反射优于 worst 则做外收缩（向 reflected 靠拢），否则做内收缩（向 worst 靠拢）；
    //      - 压缩（σ = 0.5）：收缩仍无改善时，将除最优点 best 外的所有顶点向 best 减半靠拢。
    public static double[] NelderMead(Func<double[], double> f, ReadOnlySpan<double> x0,
        double tol, int maxIterations, out double finalValue, out int iterations, out bool converged)
    {
        int n = x0.Length;
        int m = n + 1;
        double tolSq = tol * tol;
        var simplex = new double[m][];
        var fvals = new double[m];
        simplex[0] = x0.ToArray();
        fvals[0] = f(simplex[0]);

        for (int j = 1; j < m; j++)
        {
            simplex[j] = x0.ToArray();
            simplex[j][j - 1] = x0[j - 1] != 0.0 ? 1.05 * x0[j - 1] : 0.00025;
            fvals[j] = f(simplex[j]);
        }

        iterations = 0;
        var centroid = new double[n];
        while (iterations <= maxIterations)
        {
            FindExtrema(fvals, out int best, out int worst, out int secondWorst);
            double variance = SampleVariance(fvals);
            double size = SimplexDiameter(simplex);
            if (size < 1e-12 || variance < tolSq || fvals[best] == fvals[worst])
            {
                finalValue = fvals[best];
                converged = true;
                return (double[])simplex[best].Clone();
            }

            Array.Clear(centroid);
            for (int i = 0; i < m; i++)
            {
                if (i == worst) continue;
                for (int k = 0; k < n; k++) centroid[k] += simplex[i][k];
            }
            for (int k = 0; k < n; k++) centroid[k] /= n;

            var reflected = new double[n];
            for (int k = 0; k < n; k++) reflected[k] = 2.0 * centroid[k] - simplex[worst][k];
            double fRef = f(reflected);

            if (fRef >= fvals[best] && fRef < fvals[secondWorst])
            {
                simplex[worst] = reflected;
                fvals[worst] = fRef;
            }
            else if (fRef < fvals[best])
            {
                var expanded = new double[n];
                for (int k = 0; k < n; k++) expanded[k] = centroid[k] + 2.0 * (centroid[k] - simplex[worst][k]);
                double fExp = f(expanded);
                if (fExp < fRef) { simplex[worst] = expanded; fvals[worst] = fExp; }
                else { simplex[worst] = reflected; fvals[worst] = fRef; }
            }
            else
            {
                bool contracted = false;
                var trial = new double[n];
                if (fRef < fvals[worst])
                {
                    for (int k = 0; k < n; k++) trial[k] = 0.5 * (reflected[k] + centroid[k]);
                    double fCon = f(trial);
                    if (fCon < fRef) { simplex[worst] = trial; fvals[worst] = fCon; contracted = true; }
                }
                else
                {
                    for (int k = 0; k < n; k++) trial[k] = 0.5 * (simplex[worst][k] + centroid[k]);
                    double fCon = f(trial);
                    if (fCon < fvals[worst]) { simplex[worst] = trial; fvals[worst] = fCon; contracted = true; }
                }
                if (!contracted)
                {
                    for (int i = 0; i < m; i++)
                    {
                        if (i == best) continue;
                        for (int k = 0; k < n; k++) simplex[i][k] = 0.5 * (simplex[best][k] + simplex[i][k]);
                        fvals[i] = f(simplex[i]);
                    }
                }
            }
            iterations++;
        }

        FindExtrema(fvals, out int bestFinal, out _, out _);
        finalValue = fvals[bestFinal];
        converged = false;
        return (double[])simplex[bestFinal].Clone();
    }

    // 找出当前单形顶点的最优（最小值）、最差（最大值）和次差下标。
    private static void FindExtrema(double[] vals, out int best, out int worst, out int secondWorst)
    {
        best = 0; worst = 0;
        for (int i = 1; i < vals.Length; i++)
        {
            if (vals[i] < vals[best]) best = i;
            if (vals[i] > vals[worst]) worst = i;
        }
        secondWorst = best;
        for (int i = 0; i < vals.Length; i++)
        {
            if (i != best && i != worst && vals[i] > vals[secondWorst]) secondWorst = i;
        }
    }

    // 计算各顶点目标函数值的无偏样本方差（当所有顶点海拔差极小时说明已到达谷底或平坦区）。
    private static double SampleVariance(double[] vals)
    {
        double mean = 0.0;
        for (int i = 0; i < vals.Length; i++) mean += vals[i];
        mean /= vals.Length;
        double ss = 0.0;
        for (int i = 0; i < vals.Length; i++) { double d = vals[i] - mean; ss += d * d; }
        return vals.Length > 1 ? Math.Abs(ss / (vals.Length - 1)) : 0.0;
    }

    // 计算单形相对缩放后的 L∞ 直径（归一化防止大坐标量级下 1e-12 门限失效）。
    private static double SimplexDiameter(double[][] simplex)
    {
        int n = simplex[0].Length;
        double scale = 0.0;
        for (int k = 0; k < n; k++) scale = Math.Max(scale, Math.Abs(simplex[0][k]));
        double maxDist = 0.0;
        for (int i = 1; i < simplex.Length; i++)
            for (int k = 0; k < n; k++)
                maxDist = Math.Max(maxDist, Math.Abs(simplex[i][k] - simplex[0][k]));
        return maxDist / Math.Max(1.0, scale);
    }
}

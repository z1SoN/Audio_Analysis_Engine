// ============================================================================
// 《模块导读：SineFit.cs —— IEEE 1057 风格加窗最小二乘正弦拟合与基波剥离》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：AudioMetricsAnalyzer 等离线/帧级失真分析器，传入一段有限长录音 samples（长度 N）、
//      粗估基波频格位置 initialBins（= f₀ / Δf = f₀ · N / Fs）以及窗函数权重数组 weights。
//    - 下游：返回拟合出的正弦参数（频率 bins、余弦幅值 a、正弦幅值 b、直流 dc），
//      并可通过 Result.Residual 逐点扣除基波与直流，得到纯净的失真 + 噪声时域残差供后续频谱/RMS 统计。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：想象你手头有一段“纯音 + 杂音”的波形，直接去 FFT 里擦掉 1 根谱线经常擦不干净
//      （因为频率落在两个频格之间会产生频谱泄漏）；换个思路，直接在时域里配出一根频率、幅度和相位
//      严丝合缝的“克隆正弦波”，然后逐点相减，剩下的就全是谐波和底噪！
//    - 数学模型（加权最小二乘 + 高斯-牛顿非线性迭代）：
//      设以记录中点为时间零点的归一化坐标 t_i = (i - N/2) / N ∈ [-0.5, 0.5)，模型为：
//          y_hat[i] = a · cos(2π · bins · t_i) + b · sin(2π · bins · t_i) + dc
//      目标为最小化加窗残差平方和 J = Σ w[i]² · (samples[i] - y_hat[i])²：
//      * 固定频率（3 参数线性最小二乘）：直接对 (a, b, dc) 建 3×3 正规方程 (Jᵀ W J) Δθ = Jᵀ W e，一轮求精确解；
//      * 自由频率（4 参数高斯-牛顿）：第 1 轮先求 (a, b, dc) 初值，第 2~7 轮加入关于频率 bins 的雅可比导数
//            ∂y_hat/∂(bins) = 2π · t_i · (-a·sin θ_i + b·cos θ_i)
//        迭代精修，直到频率步进 < 10⁻¹¹ bin。
//      * 参数还原：正弦峰值 A = √(a² + b²)，有效值 RMS = A / √2，中点处相位 φ = atan2(-b, a)。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 Result 与 Result.Residual（记住时间零点取在 i = N/2 处）；
//    (2) 再精读 Fit 的 7 轮主循环（重点看第 1 轮 3 维线性 -> 后续 4 维频率雅可比的切换逻辑）；
//    (3) 最后看底部 Solve（带列主元的高斯-约当消元法）。
// ============================================================================
// 要用一段有限录音估计失真，基波可能落在两个 FFT 格之间。先在时域拟合基波并生成逐点残差，AudioMetricsAnalyzer 就可以继续统计残差中的谐波与噪声。
namespace ApxRemix.Core.Dsp;

/// <summary>Windowed least-squares sine removal for distortion measurements.</summary>
internal static class SineFit
{
    // 拟合结果记录：
    //   - FrequencyBins：整段长度 N 内包含的信号周期数（与真实频率关系：f₀ = FrequencyBins · Fs / N）；
    //   - Cosine (a) / Sine (b)：记录中点处正交分解的余弦/正弦线性幅值（合峰值 A = √(a² + b²)）；
    //   - Dc：拟合得到的线性直流偏置（FS）。
    internal sealed record Result(double FrequencyBins, double Cosine, double Sine, double Dc)
    {
        // 用拟合得到的余弦、正弦和直流重建同长度波形，再逐点相减。残余保留未被这个单音模型解释的成分。
        public double[] Residual(ReadOnlySpan<double> samples)
        {
            var residual = new double[samples.Length];
            double step = 2 * Math.PI * FrequencyBins / samples.Length;
            for (int i = 0; i < samples.Length; i++)
            {
                // 相位零点取记录中点，须与求解时的时间基准相同。FrequencyBins 表示这段记录内经过的周期数。
                double angle = step * (i - samples.Length / 2.0);
                residual[i] = samples[i] - Cosine * Math.Cos(angle) - Sine * Math.Sin(angle) - Dc;
            }
            return residual;
        }
    }

    // 在粗估频率附近寻找使加窗残差平方和最小的单音与直流。输入权重应与样本一一对应。
    // 易踩坑点 1（为何把时间零点选在记录中点 i = N/2？）：
    //   因为对称窗函数下，cos(θ) 是偶函数、sin(θ) 是奇函数，而导数项 t·(-a·sin θ + b·cos θ) 恰好翻转奇偶性，
    //   中点对称化让正规方程矩阵的非对角耦合项大幅趋近于 0，数值条件数比从 i = 0 起算好几个数量级！
    // 易踩坑点 2：若输入的 initialBins 偏离真实频率超过 ±0.5 bin，高斯-牛顿可能落入旁瓣局部极小，
    //             因此调用前应先用加窗 FFT 定位主峰频格作为 initialBins。
    public static Result Fit(ReadOnlySpan<double> samples, double initialBins, double[] weights, bool fixedFrequency)
    {
        double bins = initialBins, a = 0, b = 0, dc = 0;
        Span<double> basis = stackalloc double[4];
        for (int iteration = 0; iteration < 7; iteration++)
        {
            // 第一轮先求三个线性参数。有非零振幅后才能从相位随时间的变化估计频率修正。
            int dimensions = iteration == 0 || fixedFrequency ? 3 : 4;
            var normal = new double[dimensions, dimensions + 1];
            for (int i = 0; i < samples.Length; i++)
            {
                double time = (i - samples.Length / 2.0) / samples.Length;
                double angle = 2 * Math.PI * bins * time;
                double c = Math.Cos(angle), s = Math.Sin(angle);
                basis[0] = c; basis[1] = s; basis[2] = 1;
                // 第四列是波形对频率格数的导数，表示频率略变时该点改变多少。各列与误差按窗平方累加成正规方程。
                basis[3] = 2 * Math.PI * time * (-a * s + b * c);
                double error = samples[i] - a * c - b * s - dc;
                double weight = weights[i] * weights[i];
                for (int row = 0; row < dimensions; row++)
                {
                    normal[row, dimensions] += weight * basis[row] * error;
                    for (int col = 0; col < dimensions; col++)
                        normal[row, col] += weight * basis[row] * basis[col];
                }
            }
            // 求解得到的是参数增量，累加到上一轮解。奇异时保留已取得的解，固定频率只需一次线性求解。
            if (!Solve(normal, dimensions)) break;
            a += normal[0, dimensions]; b += normal[1, dimensions]; dc += normal[2, dimensions];
            if (dimensions == 4)
            {
                // 将每一步限制在四分之一格，累计限制在粗估的半格邻域，使迭代始终围绕同一候选峰。
                double correction = Math.Clamp(normal[3, dimensions], -0.25, 0.25);
                bins = Math.Clamp(bins + correction, initialBins - 0.5, initialBins + 0.5);
                if (Math.Abs(correction) < 1e-11) break;
            }
            else if (fixedFrequency) break;
        }
        return new Result(bins, a, b, dc);
    }

    // 用带主元的消元法处理增广矩阵。成功时最后一列就是各未知量的解。
    private static bool Solve(double[,] matrix, int n)
    {
        for (int column = 0; column < n; column++)
        {
            // 先用本列绝对值最大的可选元素作除数。若其仍太小，数据不足以可靠地区分这些参数。
            int pivot = column;
            for (int row = column + 1; row < n; row++)
                if (Math.Abs(matrix[row, column]) > Math.Abs(matrix[pivot, column])) pivot = row;
            if (Math.Abs(matrix[pivot, column]) < 1e-20) return false;
            for (int j = column; j <= n; j++)
                (matrix[pivot, j], matrix[column, j]) = (matrix[column, j], matrix[pivot, j]);
            double scale = matrix[column, column];
            // 主元行除到主元为 1，再从其余各行减去相应倍数，逐列把左侧化为单位矩阵。
            for (int j = column; j <= n; j++) matrix[column, j] /= scale;
            for (int row = 0; row < n; row++)
            {
                if (row == column) continue;
                double factor = matrix[row, column];
                for (int j = column; j <= n; j++) matrix[row, j] -= factor * matrix[column, j];
            }
        }
        return true;
    }
}

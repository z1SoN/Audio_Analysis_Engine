// ============================================================================
// 《模块导读：DigitalResidualMeter.cs —— 数字域时域陷波与 THD+N 残余 RMS 仪表》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：StreamingBenchPipeline 主路径送来的时域工作缓冲（workspace），此时已做完主带宽过滤，
//      且主电平与 DC/Peak 已经采集完毕（因为本类的 Process 会就地改写 workspace！）。
//    - 下游：输出“挖掉基波后的失真 + 噪声”线性 RMS 值，交由 StreamingBenchReading 与主路径交流 RMS
//      作比值计算 THD+N（% 或 dB）：THD+N = Residual_RMS / TotalAC_RMS。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：测一根 1 kHz 音叉的杂音，单凭耳朵会被响亮的 1 kHz 基音盖住；如果戴上一副
//      “只把 1 kHz 声音精确消掉 100 dB、放行其他所有频率”的超级耳塞，剩下的声音音量就是 THD+N 残余。
//    - 数学模型（6 阶切比雪夫 I 型数字带阻陷波器 + 计权 + 连续 RMS 检波）：
//      (a) 对目标基波频率 f₀ 及其半频下边带 f₀/2 分别做双线性预畸变：
//              w = tan(π·f₀ / Fs),   edge = tan(π·f₀ / (2·Fs)),   BW = w² / edge - edge
//      (b) 从 3 阶 0.01 dB 通带纹波切比雪夫低通原型出发，经模拟带阻变换得到 6 个共轭极点，
//          再经双线性变换 (1 + s)/(1 - s) 映射到 z 平面单位圆内，组成 3 节级联二阶节（6 阶 IIR）；
//      (c) 每节分子均为 1 - 2·cos(2π·f₀ / Fs)·z⁻¹ + z⁻²，在单位圆上 z = e^(±jω₀) 处有 3 重零点，
//          稳态下对基波 f₀ 的理论抑制趋于无穷大，而 2f₀、3f₀ 等谐波落在通带内几乎无衰减。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 Process 的 4 步流水线：陷波 -> 计权 -> 条件去直流 -> 连续 RMS 检波；
//    (2) 再看 DesignNotch，体会如何从 3 阶低通原型推导 3 节（6 阶）数字带阻滤波器；
//    (3) 留意第 36 行的 0.01% 重建死区：避免基波测频微小抖动频繁重置滤波器状态。
// ============================================================================
// 输入是主路径的波形，输出是陷波和残余计权后的线性 RMS。StreamingBenchReading 另取交流参考来算 THD+N 百分比，所以在这里还看不到最终表头的分母。
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>Digital-domain residual from a tuned sixth-order notch and a continuous RMS detector.</summary>
internal sealed class DigitalResidualMeter
{
    private readonly int _sampleRate;
    // ---- 跨块持续运行的状态（生命周期：持续流式运行；仅在频偏 > 0.01% 或计权切换时重建对应级）----
    private readonly ApxRmsDetector _rms;            // 残余支路专用连续 RMS 检波器（跨块积分，Read() 读出报告周期结果）
    private readonly ApxAcCouplingFilter _residualAc;// 当主路径处于 DC 耦合时，专门在残余支路补做交流耦合（抑制直流偏置）
    private StreamingIirCascade _notch = StreamingIirCascade.Bypass();  // 当前调谐的 3 节（6 阶）基波陷波器
    private StreamingIirCascade _weight = StreamingIirCascade.Bypass(); // 残余支路计权滤波器（如 A-wt / ITU-R / Flat）
    private AnalyzerWeighting _weighting;            // 已构建的计权类型缓存，用于检测变更
    private double _center;                          // 当前陷波器中心频率缓存（Hz）

    // 单声道残余仪表默认使用 Bench 的常规刷新节拍。
    public DigitalResidualMeter(int sampleRate) : this(sampleRate, StreamingBenchPipeline.DefaultReadingsPerSecond) { }

    // 按采样率和报告速率建立 RMS 检波，给残余通路单独分配交流耦合状态。
    public DigitalResidualMeter(int sampleRate, double readingsPerSecond)
    {
        _sampleRate = sampleRate;
        _rms = new(sampleRate, readingsPerSecond);
        _residualAc = new(sampleRate);
    }

    internal void SetReadingRate(double readingsPerSecond) => _rms.SetReadingRate(readingsPerSecond);

    // 输入是上游已处理的工作区，按顺序就地陷波、计权、条件交流耦合，最后送入持续运行的 RMS 检波器。
    // 参数：
    //   - workspace：时域样本缓冲（线性满幅值），【注意：本方法会就地覆写其内容】；
    //   - centerHz：陷波中心频率 f₀（Hz，通常由实时频率计追踪或用户固定指定）；
    //   - weighting：残余通路计权方式；
    //   - dcCoupled：主通路是否开启了直流耦合（true 时残余支路须额外高通去直流，否则静态 DC 会伪装成巨大 THD+N）。
    // 易踩坑点：每次重建 _notch 都会从零初态启动，IIR 滤波器会有数十毫秒的冲激过渡尾音，
    //           因此判稳器（ApxReadingSettler）在换频后必须等待残余读数收敛。
    public void Process(Span<double> workspace, double centerHz, AnalyzerWeighting weighting, bool dcCoupled)
    {
        double center = Math.Clamp(centerHz, 5, _sampleRate * 0.495);
        // 中心变化超过相对阈值才换陷波器，新实例从空历史开始。很小的波动可沿用上次滤波状态。
        if (Math.Abs(center - _center) > 0.0001 * _center)
        {
            _notch = DesignNotch(center, _sampleRate);
            _center = center;
        }
        // 计权类型改变才单独重建计权级，两个滤波器可以在不同包边界切换。
        if (weighting != _weighting)
        {
            _weight = ApxAnsiWeighting.Create(weighting, _sampleRate);
            _weighting = weighting;
        }
        // 设输入含 1 kHz 基波和 3 kHz 谐波。陷波中心对准 1 kHz 后，留下的 3 kHz 和带内噪声一起进入 RMS。
        // 调错中心，漏过的基波也会被计入残余。这解释了同一电路为何会随调谐设置显示不同的 THD+N。
        _notch.ProcessInPlace(workspace);
        _weight.ProcessInPlace(workspace);
        // 主路径开直流档时，直流参与主电平；在这条残余支路上再交流耦合，稳定的直流偏置会被压下。
        // 若把这个步骤挪到分路之前，主电平的定义也会随之改变。
        // 主通路处于直流耦合时在残余支路另行抑制直流，防止偏置进入失真加噪声幅值。
        if (dcCoupled) _residualAc.Process(workspace, workspace);
        _rms.Process(workspace);
    }

    // 读出从上次报告至今的检波结果，单位仍是线性样本幅度（linear RMS，0 dBFS 正弦对应 1/√2）。
    public double Read() => _rms.Read();

    // 将这段工作区处理并立即出数。连续分块调用 Process 后统一 Read 可控制报告边界。
    public double Measure(Span<double> workspace, double centerHz, AnalyzerWeighting weighting, bool dcCoupled)
    {
        Process(workspace, centerHz, weighting, dcCoupled);
        return Read();
    }

    // 以目标 Hz 设计三节带阻。预畸变同时约束中心及其半频边缘，使数字频率轴上的带宽可控。
    // 数学推导要点：
    //   1) 3 阶切比雪夫 I 型（纹波 Rp = 0.01 dB -> ε² = 10^(0.01/10) - 1），
    //      原型极点由双曲参数 μ = asinh(1/ε) / 3 确定：一个实极点 -sinh(μ) 与一对共轭极点；
    //   2) 模拟低通 -> 带阻变换：s_lp = BW · s / (s² + w²)，等价于解二次方程 s² - (BW/p)·s + w² = 0，
    //      每个原型极点 p 裂变为一对带阻极点 s = (BW/(2p)) ± √((BW/(2p))² - w²)；
    //   3) 双线性变换 z = (1 + s)/(1 - s) 映射为 3 节二阶数字滤波器，每节按 z=1（直流）归一增益为 1，
    //      最后整体乘以 √(√ripple) = 10^(0.01/40) 使通带纹波居中于 0 dB。
    private static StreamingIirCascade DesignNotch(double center, int fs)
    {
        // Third-order 0.01 dB Chebyshev prototype. Prewarp the notch and its
        // lower half-frequency edge before the analog bandstop substitution.
        double w = Math.Tan(Math.PI * center / fs);
        double edge = Math.Tan(Math.PI * center / (2 * fs));
        // 双线性变换使数字频率与原型频率呈 tan 关系，先把中心和下边缘换到同一原型坐标。
        // 带阻变换的两边缘满足 下边缘×上边缘=w²，所以这里用 w²/edge 求上边缘，再求两边缘之差。
        double bandwidth = w * w / edge - edge;
        double ripple = Math.Pow(10, 0.01 / 10);
        double mu = Math.Asinh(1 / Math.Sqrt(ripple - 1)) / 3;
        // 三阶切比雪夫原型的极点经过带阻变换，每个原型极点产生两个带阻极点。
        var complexPole = new Complex(-Math.Sinh(mu) / 2, Math.Cos(Math.PI / 6) * Math.Cosh(mu));
        Complex middle = bandwidth / (2 * complexPole);
        Complex offset = Complex.Sqrt(middle * middle - w * w);
        Complex realMiddle = -bandwidth / (2 * Math.Sinh(mu));
        Complex realOffset = Complex.Sqrt(realMiddle * realMiddle - w * w);
        // 将已预畸变的模拟根映到 z 平面，左半平面的极点映入单位圆。
        Complex Map(Complex analog) => (1 + analog) / (1 - analog);
        // 每节分子是 1−2cos(ω₀)z⁻¹+z⁻²。把中心频率对应的 z=e^(jω₀) 代入就得到零，
        // 中心正弦因此在稳态被抑制。极点控制邻近频率的衰减，也决定输入突变后要多久才能稳定。
        // 单位圆上的共轭零点位于目标角频率，分子在该正弦频率处为零。
        double b1 = -2 * Math.Cos(2 * Math.PI * center / fs);
        // 将一对已映射极点组合成实系数分母。按 z=1 处的分子分母之和定出该节直流增益。
        StreamingIirCascade.BiquadCoeffs Section(Complex first, Complex second)
        {
            Complex p = Map(first), q = Map(second);
            double a1 = -(p + q).Real, a2 = (p * q).Real;
            double gain = (1 + a1 + a2) / (2 + b1);
            return new(gain, gain * b1, gain, a1, a2);
        }
        Complex high = middle + offset, low = middle - offset;
        return new([
            Section(high, Complex.Conjugate(high)),
            Section(low, Complex.Conjugate(low)),
            Section(realMiddle + realOffset, realMiddle - realOffset)
        ], Math.Sqrt(Math.Sqrt(ripple)));
    }
}

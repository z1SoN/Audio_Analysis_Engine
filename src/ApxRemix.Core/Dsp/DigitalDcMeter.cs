// ============================================================================
// 《模块导读：DigitalDcMeter.cs —— 数字域直流电平（DC）与瞬时峰值（Peak）仪表》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：StreamingBenchPipeline 主路径（经过输入耦合、带宽限制、计权滤波之后，但在基波陷波之前）。
//    - 下游：Bench 仪表盘的“DC Level（有符号，FS）”与“Peak Level（无符号，FS/dBFS）”读数。
//    - 核心职责：在同一个逐样本循环内，同时测量“极低频直流偏置”和“未经低通削峰的瞬时最大幅值”。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：就像同时接了一块“响应很慢的直流电压表”（过滤掉交流正弦，只看中心线偏了多少）
//      和一块“带峰值保持针的快速峰表”（不管正负方向，抓住瞬间最高尖峰）。
//    - 数学模型：
//      * 直流支路：采用 2 阶 Butterworth 窄带低通（转置直接 II 型结构，截止带宽约 2 Hz）：
//            H(z) = scale · (1 + 2·z⁻¹ + z⁻²) / (1 + _a1·z⁻¹ + _a2·z⁻²)
//        其中低通系数通过全通频变映射从原型极点 prototype = (√2 - 1)² ≈ 0.171572875 映射而来，
//        再用 scale = (1 + _a1 + _a2) / 4 保证直流（z = 1）处严格单位增益 1.0。
//        在一个报告周期内对滤波输出求均值，进一步抑制残留低频纹波。
//      * 峰值支路：_peak = max_n |x[n]|（直接取主路径原始样本，不经 2 Hz 低通）。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看构造函数里的低通系数与 _scale 直流归一化推导；
//    (2) 再看 Process 中的转置直接 II 型差分方程（_z1, _z2 更新）；
//    (3) 最后看 Read：重点区分“哪些变量清零（_sum, _peak, _count），哪些变量保留（_z1, _z2）”。
// ============================================================================
// 主路径经过带宽和计权选择后，从同一段波形读取有符号的直流和无符号的峰值。StreamingBenchPipeline 先取这两项，之后才在工作缓冲中压低基波。
namespace ApxRemix.Core.Dsp;

/// <summary>Signed DC reading after the main signal path, averaged across one reporting interval.</summary>
internal sealed class DigitalDcMeter
{
    // 二阶低通滤波器分母系数（_a1, _a2）与直流增益校准系数（_scale），仅由采样率 Fs 决定。
    private readonly double _a1, _a2, _scale;
    // ---- 跨报告周期持续保留的状态 ----
    // 二阶转置直接 II 型（Transposed Direct Form II）滤波器延迟单元。
    // 重要生命周期：Read() 不会清零 _z1, _z2，确保跨帧低通响应连续不产生瞬态冲击。
    private double _z1, _z2;
    // ---- 单个报告周期内的累加器（每次调用 Read() 后立即清零）----
    private double _sum, _peak; // _sum：未乘 _scale 的直流低通输出和；_peak：无符号绝对峰值（线性 FS，0 ~ 1.0）
    private int _count;         // 本报告周期内已累加的样本数

    // 以采样率折算直流通道的窄带低通。慢变分量可以保留，交流成分随时间衰减。
    // 系数来源：对 2 阶低通原型的频率变换（warp = sin(π/4 - π·bw/2) / sin(π/4 + π·bw/2)，
    // prototype = 3 - 2√2 = (√2 - 1)² ≈ 0.17157287525381），得到截止频率极低、在音频段快速滚降的二阶低通。
    public DigitalDcMeter(int sampleRate)
    {
        double bandwidth = 4.0 / sampleRate;
        double warp = Math.Sin((0.5 - bandwidth) * (Math.PI / 2)) / Math.Sin((0.5 + bandwidth) * (Math.PI / 2));
        double prototype = 0.17157287525381;
        double norm = 1 / (1 + (warp * warp) * prototype);
        _a1 = -2 * warp * (1 + prototype) * norm;
        _a2 = (warp * warp + prototype) * norm;
        // 用常量 C 检查增益。稳态下三个输入项加成 (1+2+1)C，反馈移到左边得到 (1+a1+a2)y=4C。
        // 乘下面的系数，恒定输入最后便按原幅值读出。刚加台阶时，稳态等式还不成立。
        // 稳态直流输入时所有延时项相等，分子三项之和为 4。用其与分母和的比值校准直流增益。
        _scale = (1 + _a1 + _a2) / 4;
    }

    // 一路记录未经本级低通的绝对峰值，另一路累加低通后的有符号输出，得到两个不同物理含义的读数。
    // 转置直接 II 型差分方程（未乘 _scale，待 Read 时一次性乘出以减少逐样本乘法）：
    //   y[n]    = x[n] + _z1[n-1]
    //   _z1[n]  = 2·x[n] - _a1·y[n] + _z2[n-1]
    //   _z2[n]  = x[n] - _a2·y[n]
    // 易踩坑点：初学者常误以为“求直流直接把这一帧所有样本平均就行”。但如果帧长不是交流正弦的整数周期，
    //           直接算术平均会残留显著的周期截断泄漏误差；先过极窄带 2 阶低通再平均，可把 20 Hz~20 kHz 交流压到极低。
    public void Process(ReadOnlySpan<double> samples)
    {
        foreach (double x in samples)
        {
            // 峰值看当前样本的绝对值，负尖峰也能刷新它。DC 保留符号，并用 _z1、_z2 承接之前的样本。
            // 所以同一个负台阶能让峰值立刻变大，同时让 DC 读数逐帧向负值移动。
            _peak = Math.Max(_peak, Math.Abs(x));
            double y = x + _z1;
            _sum += y;
            _z1 = -_a1 * y + _z2 + 2 * x;
            _z2 = x - _a2 * y;
        }
        _count += samples.Length;
    }

    // 以样本数归一并恢复直流增益。报告后清掉峰值与累计和，低通的记忆跨读数延续。
    // 返回值单位：Dc 为有符号线性满幅值（-1.0 ~ +1.0 FS），Peak 为无符号线性满幅值（0 ~ 1.0 FS）。
    public (double Dc, double Peak) Read()
    {
        var result = (_count == 0 ? 0 : _sum * (_scale / _count), _peak);
        _count = 0;
        _sum = _peak = 0;
        return result;
    }
}

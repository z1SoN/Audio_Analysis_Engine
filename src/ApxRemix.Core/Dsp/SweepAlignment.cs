// ============================================================================
// 《模块导读》SweepAlignment.cs —— 扫频波形的线性互相关时间对齐工具
// ============================================================================
// 【在内核中的定位】
// - 上游：开环（Open-Loop）或异步录放测试（如外部播放扫频 WAV、独立录音采集）的
//   参考波形 reference 与实测录音 recording。
// - 下游：Fast Sweep 切片提取、连续扫频对齐等需要知道“录音相对参考晚了多少样本”的步骤。
// - 解决的核心问题：数字录音机按下录制与播放器开始发声几乎不可能在同一微秒对齐，
//   且硬件驱动/ADC/DAC/声学传播还会带来未知延迟。如果不先求准时间起点偏移，
//   后续按时间表切片就会把相邻频点或静音切进分析窗，造成严重误差。
//
// 【直观类比 -> 数学模型】
// 把参考扫频波形 x[n] 和录音波形 y[n] 想象成两条印在透明胶片上的曲线：我们把 x[n]
// 沿着 y[n] 一格一格左右滑动，每滑动 τ 个采样点，就把重叠部分逐点相乘再累加，得到
// 线性互相关函数：
//     R_yx[τ] = Σ_n y[n] · x[n - τ]
// 当 τ 恰好等于真实系统延迟（recording 晚到 τ 个样本）时，两段扫频波形严丝合缝地
// 重合，|R_yx[τ]| 出现尖锐的主峰。
// 直接按定义滑动计算需要 O(L_x · L_y) 次乘法（几秒音频可达百亿次运算）；利用维纳-辛钦
// 定理与卷积定理，在补零至长度 N >= L_x + L_y - 1 的频域中只需一次乘法：
//     R_yx[τ] = IFFT( FFT(y) · conj(FFT(x)) )
// 即可在 O(N log N) 内一次性算出全部正负延迟 τ 的相关值。
//
// 【推荐阅读顺序】
// 本文件仅含单个静态入口 FindDelay：先看补零长度 N 的确定，再看频域共轭相乘，
// 最后看循环缓冲区中正负 lag 的索引映射与绝对值寻峰逻辑。
// ============================================================================
// 录音第零点通常与发出扫频的第零点不同。这里把两条波形换到频域求相关，给切窗步骤一个以录音采样点为单位的延迟，避免把前一个频点切进来。
using System.Numerics;

namespace ApxRemix.Core.Dsp;

public static class SweepAlignment
{
    /// <summary>
    /// 通过补零 FFT 线性互相关的绝对峰值，估计录音相对参考波形的有符号样本延迟（单位：samples）。
    /// 正值表示录音晚于参考到达；负值表示录音早于参考开始。
    /// </summary>
    public static int FindDelay(ReadOnlySpan<double> reference, ReadOnlySpan<double> recording)
    {
        // 【线性相关 vs 循环相关的避坑关键】
        // FFT 直接相乘对应的是“循环相关”（头尾相连绕圈）。若不充分补零，录音末尾的能量会
        // 绕回开头与参考头部发生混叠污染。
        // 必须将 FFT 长度 N 补零到至少 L_ref + L_rec - 1，并向上取整到 2 的幂供基二 FFT 使用，
        // 才能使循环相关与严格的线性互相关在所有有效偏移量上完全等价。
        long length = (long)reference.Length + recording.Length - 1;
        if (reference.IsEmpty || recording.IsEmpty || length > (1 << 29))
            throw new ArgumentException("Alignment requires two nonempty waveforms that fit in an FFT.");
        int n = (int)BitOperations.RoundUpToPowerOf2((uint)length);
        var stimulus = new Complex[n];
        var capture = new Complex[n];
        for (int i = 0; i < reference.Length; i++) stimulus[i] = reference[i];
        for (int i = 0; i < recording.Length; i++) capture[i] = recording[i];

        // 变换到频域：X[k] = FFT(reference)，Y[k] = FFT(recording)
        FftEngine.ForwardInPlace(stimulus);
        FftEngine.ForwardInPlace(capture);

        // 频域共轭相乘：Y[k] · X*[k] 对应时域互相关 Σ y[n]·x[n - lag]。
        // 注意共轭必须加在参考 X[k] 上：这样正的 lag 才代表 recording 滞后于 reference。
        for (int i = 0; i < n; i++) capture[i] *= Complex.Conjugate(stimulus[i]);
        FftEngine.InverseInPlace(capture);

        double peak = 0;
        int best = 0;
        // 【正负 lag 在 FFT 缓冲中的排布】
        // - lag >= 0（录音晚到）：存放在索引 capture[lag]（范围 0 .. recording.Length - 1）；
        // - lag < 0（录音早于参考开始，或存在前导截断）：因模 N 周期性，存放在缓冲末尾
        //   capture[lag + n]（范围 n - reference.Length + 1 .. n - 1）。
        // 只搜索两段信号存在实际重叠的区间 (-reference.Length, recording.Length - 1]。
        for (int lag = recording.Length - 1; lag > -reference.Length; lag--)
        {
            // 【为什么取绝对值 Math.Abs？】
            // 许多反相放大器、平衡线接反或特定声学极性会让录音波形整体乘以 -1。
            // 此时正确延时处会出现很深的负峰；取绝对值既能兼容同相也能兼容反相系统。
            // 注意：此处估计的是整段录音的单一常数延迟；若收发两端时钟不同源存在采样率漂移，
            // 录音末尾仍会残留随时间线性累积的微小相位/时间误差。
            double value = Math.Abs(capture[lag < 0 ? lag + n : lag].Real);
            if (value > peak) { peak = value; best = lag; }
        }
        if (peak == 0) throw new ArgumentException("Silent signals have no identifiable delay.");
        return best;
    }
}

// ============================================================================
// 《模块导读：VirtualDutProcessor.cs —— 软件仿真“虚拟待测音频设备（Virtual DUT）”》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：SignalGeneratorDsp 生成的立体声激励块（leftIn / rightIn）。
//    - 下游：测量引擎的采集分析管线（Bench 实时仪表、FFT、THD+N、扫频等）。
//    - 核心职责：在没有真实硬件声卡或功放时，用软件级联模拟一台物理特性完全可控的被测设备，
//      既供初学者直观观察“调高二次谐波 / 加低通滤波 / 加通道延时后各项仪表怎么变”，
//      也供自动化回归测试验证后端仪表读数与已知真值是否一致。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：它是一台装在代码里的“透明可调功放”，信号从左到右依次经过 5 级物理电路：
//      [A. 增益级] -> [B. 一阶 RC 高/低通频响] -> [C. 右路分数延时线] -> [D. 谐波失真级] -> [E. 热噪声 + ADC 削波]。
//    - 关键数学模型：
//      * 一阶高/低通：采用带频率预畸变 k = tan(π·f_c / Fs) 的双线性变换，精确保证 f_c 处幅频响应为 -3.01 dB；
//      * 精确谐波注入：利用切比雪夫（Chebyshev）多项式 T₂(u) = 2u² - 1 与 T₃(u) = 4u³ - 3u，
//        对标称峰值归一后的正弦精确叠加指定百分比的 2 次、3 次谐波，而不会顺带改变基波幅度；
//      * 高斯热噪声：Box-Muller 变换将均匀分布转为 N(0, 1)，按满幅正弦 RMS（1/√2）标尺换算 σ。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看字段声明（理解滤波器 1 阶记忆、256 点环形延时线、Box-Muller 备用样本）；
//    (2) 再顺着 ProcessBlock 的 Step A ~ Step E 走一遍完整信号链；
//    (3) 最后看 NextGaussian 理解 Box-Muller 为什么一次生成一对正态样本。
// ============================================================================
// 把可设置的增益、滤波、延时等作用在生成的波形上，构成虚拟被测电路。测试预先知道设置的变化，就能检查后端能否从采样反推出对应读数。
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// 虚拟被测件（Virtual DUT）信号链路处理器。
/// <para>
/// 在“内置虚拟环回仿真”模式下，模拟一台具有可调通带增益、高/低通频响滚降、
/// 可控二/三次谐波失真（采用 Chebyshev 正交多项式实现精准谐波注入）、
/// 通道间增益/延时偏差以及宽带高斯白噪声底噪的真实音频设备。
/// </para>
/// </summary>
public sealed class VirtualDutProcessor
{
    // ---- 跨块保留的线性系统记忆（由 Reset() 清零）----
    // 双通道一阶高通/低通滤波器的前一步输入 x[n-1] 与输出 y[n-1] 状态，
    // 跨块保留才能保证分块处理与整段连续处理在数学上完全等价。
    private double _hpX1L, _hpY1L, _hpX1R, _hpY1R;
    private double _lpX1L, _lpY1L, _lpX1R, _lpY1R;

    // 通道 2 的环形缓冲（Circular Buffer）有 256 点。
    // 为线性插值读取 idx0 和 idx1 = idx0 + 1 预留 2 个位置后，ProcessBlock 把可设置延时限制到 254 samples。
    private readonly double[] _ch2DelayLine = new double[256];
    private int _delayWriteIndex;

    // 固定种子的随机数发生器与 Box-Muller 备用正态样本（跨 Reset 保留，详见 Reset 注释）。
    // Box–Muller 产生标准正态变量，按指定标准差缩放后给出目标噪声 RMS；有限记录的实测 RMS 会随机波动。
    private readonly Random _rng = new(987654321);
    private bool _hasSpareGaussian;
    private double _spareGaussian;

    /// <summary>
    /// 将输入立体声激励信号通过虚拟 DUT 模型处理，生成仿真采集信号。
    /// </summary>
    /// <param name="config">虚拟 DUT 物理参数。</param>
    /// <param name="referenceInputPeak">
    /// 当前激励信号的标称峰值幅度（线性值），用于校准 Chebyshev 二/三次谐波注入百分比，
    /// 当非线性级接收到幅度匹配的纯正弦时，对应的二、三次谐波与基波的幅度比分别等于该级设定值。
    /// </param>
    /// <param name="sampleRate">采样率（Hz）。</param>
    /// <param name="leftIn">输入左声道（激励信号）。</param>
    /// <param name="rightIn">输入右声道（激励信号）。</param>
    /// <param name="leftOut">输出左声道（仿真采集信号）。</param>
    /// <param name="rightOut">输出右声道（仿真采集信号）。</param>
    public void ProcessBlock(
        VirtualDutConfig config,
        double referenceInputPeak,
        int sampleRate,
        ReadOnlySpan<double> leftIn,
        ReadOnlySpan<double> rightIn,
        Span<double> leftOut,
        Span<double> rightOut)
    {
        int count = Math.Min(Math.Min(leftIn.Length, rightIn.Length), Math.Min(leftOut.Length, rightOut.Length));

        // 1. 计算通带线性增益（dB -> 线性电压倍率：G = 10^(Gain_dB / 20)）
        // 用 10^(dB/20) 把电压增益换成样本乘数；右路单独附加增益偏差，后面才有可控的通道不平衡。
        double gainL = Math.Pow(10.0, config.GainDb / 20.0);
        double gainR = Math.Pow(10.0, (config.GainDb + config.Channel2GainOffsetDb) / 20.0);

        // 2. 双线性变换计算一阶高通与一阶低通滤波器系数（精确保证截止频率处 -3.01 dB）
        //    模拟原型：H_hp(s) = s / (s + Ω_c)，H_lp(s) = Ω_c / (s + Ω_c)。
        //    代入带预畸变的双线性映射 s = (1/k) · (1 - z⁻¹) / (1 + z⁻¹)，其中 k = tan(π·f_c / Fs)，
        //    化简即得差分方程：y[n] = b0·x[n] + b1·x[n-1] - a1·y[n-1]。
        double hpFc = Math.Clamp(config.HighPassCutoffHz, 0.5, sampleRate * 0.45);
        double lpFc = Math.Clamp(config.LowPassCutoffHz, 50.0, sampleRate * 0.48);

        // 一阶高通去低频、低通去高频。按当前 Fs 计算数字系数，使设置的截止频率以 Hz 表示，前一输入及输出保存在各路独立状态中。
        double kHp = Math.Tan(Math.PI * hpFc / sampleRate);
        double hpB0 = 1.0 / (1.0 + kHp);
        double hpB1 = -hpB0;
        double hpA1 = (kHp - 1.0) / (1.0 + kHp);

        double kLp = Math.Tan(Math.PI * lpFc / sampleRate);
        double lpB0 = kLp / (1.0 + kLp);
        double lpB1 = lpB0;
        double lpA1 = (kLp - 1.0) / (1.0 + kLp);

        // 3. 谐波注入系数（将百分比 % 转换为相对基波的线性幅度比）
        double h2 = Math.Clamp(config.SecondHarmonicPercent, 0.0, 20.0) / 100.0;
        double h3 = Math.Clamp(config.ThirdHarmonicPercent, 0.0, 20.0) / 100.0;

        // 4. 高斯白噪声标准差（AES17 / 全书统一 FS 约定：0 dBFS 正弦 RMS = 1/√2，因此线性噪声 RMS σ = 10^(dBFS/20) / √2）
        //    易踩坑点：此处 σ 是全带宽 [0, Fs/2] 的总噪声 RMS；若分析端只看 20 Hz~20 kHz 带宽或单个 FFT 频格，
        //    测得的带内底噪会比配置值更低（按 √(BW / (Fs/2)) 折算）。
        // 噪声设置按满幅正弦 RMS 标尺换算为样本标准差。每路独立加噪，随后分析器看到的底噪取决于分析带宽。
        double noiseSigma = Math.Pow(10.0, config.NoiseFloorDbfs / 20.0) / Math.Sqrt(2.0);

        // 5. 通道 2 分数延时量（单位：samples；时间延时 Δt_ch2 = delaySamples / Fs，对应相移 -360°·f·Δt_ch2）
        double delaySamples = Math.Clamp(config.Channel2DelaySamples, 0.0, _ch2DelayLine.Length - 2);

        // 为每个通道建立有效参考幅值（防止静音时除零）
        double refPeakL = Math.Max(referenceInputPeak * gainL, 1e-6);
        double refPeakR = Math.Max(referenceInputPeak * gainR, 1e-6);
        bool applyHarmonics = referenceInputPeak > 1e-5 && (h2 > 0.0 || h3 > 0.0);

        for (int i = 0; i < count; i++)
        {
            // ---- Step A: 应用通带增益 ----
            double sL = leftIn[i] * gainL;
            double sR = rightIn[i] * gainR;

            // ---- Step B: 应用一阶高/低通频响滤波器 ----
            if (config.EnableBandwidthFilter)
            {
                // 高通级联（Ch1 & Ch2）：y[n] = hpB0·x[n] + hpB1·x[n-1] - hpA1·y[n-1]
                double yHpL = hpB0 * sL + hpB1 * _hpX1L - hpA1 * _hpY1L;
                _hpX1L = sL;
                _hpY1L = yHpL;

                double yHpR = hpB0 * sR + hpB1 * _hpX1R - hpA1 * _hpY1R;
                _hpX1R = sR;
                _hpY1R = yHpR;

                // 低通级联（Ch1 & Ch2）：y[n] = lpB0·x[n] + lpB1·x[n-1] - lpA1·y[n-1]
                double yLpL = lpB0 * yHpL + lpB1 * _lpX1L - lpA1 * _lpY1L;
                _lpX1L = yHpL;
                _lpY1L = yLpL;

                double yLpR = lpB0 * yHpR + lpB1 * _lpX1R - lpA1 * _lpY1R;
                _lpX1R = yHpR;
                _lpY1R = yLpR;

                sL = yLpL;
                sR = yLpR;
            }

            // ---- Step C: 通道 2 可选分数延时（用于仿真通道间相位差 / 群延时差）----
            _ch2DelayLine[_delayWriteIndex] = sR;
            // 从环形延时线读出比写入位置更早的样本。非整数延迟在相邻两点间线性插值，得到近似的亚样本通道时差。
            // 初学者提示：线性插值在小数部分 frac = 0.5 时对接近 Fs/2 的高频会有轻微幅值滚降，在音频通带内可近似纯延时。
            if (delaySamples > 1e-6)
            {
                double readPos = _delayWriteIndex - delaySamples;
                if (readPos < 0)
                    readPos += _ch2DelayLine.Length;
                int idx0 = (int)Math.Floor(readPos) % _ch2DelayLine.Length;
                int idx1 = (idx0 + 1) % _ch2DelayLine.Length;
                double frac = readPos - Math.Floor(readPos);
                sR = _ch2DelayLine[idx0] * (1.0 - frac) + _ch2DelayLine[idx1] * frac;
            }
            _delayWriteIndex = (_delayWriteIndex + 1) % _ch2DelayLine.Length;

            // ---- Step D: Chebyshev 正交多项式注入精确二/三次谐波 ----
            // 为什么不用普通的 u² 和 u³ 而用切比雪夫多项式？
            //   因为 sin³(θ) = (3/4)·sin(θ) - (1/4)·sin(3θ)，直接加 u³ 会顺带改变基波幅度！
            //   而切比雪夫多项式满足：
            //     T₂(sin θ) = 2·sin²(θ) - 1 = -cos(2θ)    （纯二次谐波，无直流偏置！注意 u² 本身有 +0.5 直流，减 1 恰好抵消）
            //     T₃(sin θ) = 4·sin³(θ) - 3·sin(θ) = -sin(3θ)（纯三次谐波，不改变基波幅度！）
            // 利用恒等式：2*sin²(θ)-1 = -cos(2θ)，4*sin³(θ)-3*sin(θ) = -sin(3θ)
            // 当进入多项式的是无直流、峰值恰等于归一参考的一只正弦时，这两项只生成对应阶次。预先经过滤波衰减的音调或多音输入不满足这一条件。
            if (applyHarmonics)
            {
                // 若 u=cos θ，则 2u²−1=cos 2θ，4u³−3u=cos 3θ。以参考峰值归一后使用这些多项式，可给测试正弦注入可预期的二、三次分量。
                double uL = sL / refPeakL;
                double distL = h2 * (2.0 * uL * uL - 1.0) + h3 * (4.0 * uL * uL * uL - 3.0 * uL);
                sL += distL * refPeakL;

                double uR = sR / refPeakR;
                double distR = h2 * (2.0 * uR * uR - 1.0) + h3 * (4.0 * uR * uR * uR - 3.0 * uR);
                sR += distR * refPeakR;
            }

            // ---- Step E: 叠加宽带高斯白噪声并模拟 ADC 满量程削波（Hard Clipping at ±1.0 FS）----
            if (noiseSigma > 0.0)
            {
                sL += NextGaussian() * noiseSigma;
                sR += NextGaussian() * noiseSigma;
            }

            leftOut[i] = Math.Clamp(sL, -1.0, 1.0);
            rightOut[i] = Math.Clamp(sR, -1.0, 1.0);
        }
    }

    /// <summary>清空滤波器与延时线历史状态（通常在切换采样率或重新扫频时调用）。</summary>
    public void Reset()
    {
        // 清空两路滤波与分数延时历史。随机数发生器和已保留的高斯样本跨 Reset 延续，多次模拟仍可能得到不同的有限时长噪声。
        _hpX1L = _hpY1L = _hpX1R = _hpY1R = 0.0;
        _lpX1L = _lpY1L = _lpX1R = _lpY1R = 0.0;
        Array.Clear(_ch2DelayLine);
        _delayWriteIndex = 0;
    }

    /// <summary>使用 Box-Muller 变换生成标准正态分布 N(0,1) 随机数。</summary>
    // 数学原理：给定独立均匀分布 U₁, U₂ ~ U(0, 1)，令 R = √(-2·ln U₁)、Θ = 2π·U₂，
    // 则 Z₀ = R·cos(Θ) 与 Z₁ = R·sin(Θ) 相互独立且均服从标准正态分布 N(0, 1)。
    // 每次算出一对，本次返回 Z₀，把 Z₁ 缓存在 _spareGaussian 留给下次调用，省去一半对数与三角运算。
    private double NextGaussian()
    {
        if (_hasSpareGaussian)
        {
            _hasSpareGaussian = false;
            return _spareGaussian;
        }

        // Box–Muller 变换将两个均匀随机数换成两个高斯样本；保留一个给下次调用，避免重复计算同一对随机量。
        double u1 = Math.Max(_rng.NextDouble(), 1e-12);
        double u2 = _rng.NextDouble();
        double mag = Math.Sqrt(-2.0 * Math.Log(u1));
        _spareGaussian = mag * Math.Sin(2.0 * Math.PI * u2);
        _hasSpareGaussian = true;
        return mag * Math.Cos(2.0 * Math.PI * u2);
    }
}

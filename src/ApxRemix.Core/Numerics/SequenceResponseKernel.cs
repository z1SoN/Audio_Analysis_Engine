// ============================================================================
// 《模块导读》SequenceResponseKernel.cs — 连续扫频（Chirp）反卷积逆滤波核与均衡校正谱设计
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本文件采用“源码共享编译”策略：既直接编入主进程托管库 ApxRemix.Core（.NET 8），
//      又由 .NET Framework 4.x csc.exe 编入独立数值子进程（操作码 -15），确保纯托管路径与
//      MKL 子进程路径执行完全一致的运算顺序。
//    - 上游：连续扫频（Continuous Sweep / Acoustic Response）测量在播放对数扫频前/后，
//            调用 Design(...) 根据参考激励谱构造反卷积滤波器。
//    - 下游：输出两组复频谱：
//        (1) inverse（长度 N/2 + 1）：供操作码 -11 在频域与采集信号相乘再逆 FFT，提取脉冲响应 h[n]；
//        (2) correction（长度 (N/2 + 1)/2 + 1）：供操作码 -12 校正截窗后的脉冲响应频谱，还原平坦幅频曲线。
//
// 2. 直观类比与核心数学原理（具象消退）：
//    - 把对数扫频反卷积想象成“把拉长的胶片压缩回一张清晰底片”：
//      若被测系统传递函数为 H(f)，输入扫频激励为 X_ref(f)，采集到 Y(f) = H(f) · X_ref(f)。
//      理论上只需在频域乘以逆滤波器 H_inv(f) = 1 / X_ref(f)，就能抵消扫频本身的幅相特征，
//      再做逆 FFT 即可还原系统的时域脉冲响应 h[n]！
//    - 但工程上有两个经典陷阱，本文件用非常巧妙的数学手段一并解决：
//      陷阱 1（带外除零噪声爆炸）：在扫频范围 [startHz, stopHz] 以外，|X_ref(f)| 极小，
//        直接取倒数 1 / X_ref(f) 会把带外底噪放大成天文数字！
//        对策（正则化限幅）：低频带外限幅为 low 格逆增益的 100 倍，高频带外限幅为 high 格的 1.1 倍；
//        超限时对实部和虚部同比例缩小，从而限制幅度爆炸的同时完整保留原有相位！
//      陷阱 2（零延迟脉冲卡在帧首尾导致加窗困难）：直接逆 FFT 时，t = 0 的主脉冲会出现在下标 0，
//        其前导振铃（causal/pre-ringing）会循环回卷到数组末尾 N-1！
//        对策（半帧循环平移）：利用 DFT 频移/时移定理，频域乘以 (-1)^k = e^{-jπk} 等价于时域循环
//        平移 N/2 样本，把零延迟脉冲稳稳挪到帧正中央！
//        注意细节：开头 scale 本身带了负号（-1 或 -1/√2），最后一步把所有偶数格再取反，相当于乘以
//        -(-1)^k；两个负号相抵后总效果恰好是 +(-1)^k（正极性 + 半帧居中平移）！
//
// 3. 推荐阅读顺序：
//    直接顺着 Design 方法的四段结构阅读：
//    (1) 原始复倒数求逆 -> (2) 带外幅度限幅保相 -> (3) 偶频格抽取均衡谱 -> (4) 偶格反号实现半帧居中。
// ============================================================================
using System;
using System.Numerics;

namespace ApxRemix.Core.Dsp
{
    // 此文件同时编入托管 Core 和 x86/x64 数值子进程，让两条路径严格复用同一套设计顺序。
    internal static class SequenceResponseKernel
    {
        // 功能：设计对数扫频反卷积逆滤波核 inverse 与截断频响均衡校正谱 correction。
        // 参数与物理量：
        //   - n：反卷积 FFT 长度 N（样本数），频率分辨率 Δf = fs / n；
        //   - fs：采样率 Fs（Hz）；
        //   - startHz / stopHz：扫频有效通带起止频率（Hz）；
        //   - digital：true 表示数字域满幅刻度（scale = -1，峰值 1.0）；
        //              false 表示模拟 RMS 刻度（scale = -1/√2，与正弦 RMS 对应）；
        //   - referenceFft：长度 N/2 + 1 的参考扫频单边复频谱（用于求反卷积逆核）；
        //   - driveFft：长度 N/2 + 1 的实际驱动激励单边复频谱（用于计算带内残留波动的均衡校正）；
        //   - inverse（输出）：长度 N/2 + 1 的反卷积逆复频谱（含半帧循环平移相移）；
        //   - correction（输出）：长度 (N/2 + 1)/2 + 1 的频响均衡校正复频谱（对应减半长度的响应 FFT）。
        internal static void Design(int n, double fs, double startHz, double stopHz, bool digital,
            Complex[] referenceFft, Complex[] driveFft, out Complex[] inverse, out Complex[] correction)
        {
            // 第 1 步：构造原始复数逆响应 inverse[k] = scale / referenceFft[k]，同时抵消参考扫频的幅度与群延迟相位。
            // 注意 scale 中的负号将在第 4 步“偶格取反”时抵消，最终得到正极性、零延迟居中的脉冲响应。
            var scale = new Complex(digital ? -1 : -1 / Math.Sqrt(2), 0);
            inverse = new Complex[n / 2 + 1];
            var magnitude = new double[inverse.Length];
            for (int k = 0; k < inverse.Length; k++)
            {
                inverse[k] = scale / referenceFft[k];
                magnitude[k] = inverse[k].Magnitude;
            }
            // 第 2 步：将通带边界频率（Hz）换算为整数频格索引（k = Round(f / Fs · N)，采用远离零的四舍五入），
            // 并由边界处的逆增益确定低频停带（×100）与高频停带（×1.1）的正则化上限。
            int low = (int)Math.Round(startHz / fs * n, MidpointRounding.AwayFromZero);
            int high = (int)Math.Round(stopHz / fs * n, MidpointRounding.AwayFromZero);
            double lowLimit = magnitude[low] * 100;
            double highLimit = magnitude[high] * 1.1;
            // 带外参考信号很弱，直接取倒数会剧烈放大噪声。
            // 对超限频格按 gain = limit / |inverse[k]| 等比例压缩实虚部（只限幅、不改相角）；带内不设上限。
            for (int k = 0; k < inverse.Length; k++)
            {
                double limit = k <= low ? lowLimit : k > high ? highLimit : double.PositiveInfinity;
                if (magnitude[k] > limit)
                {
                    double gain = limit / magnitude[k];
                    inverse[k] = new Complex(inverse[k].Real * gain, inverse[k].Imaginary * gain);
                }
            }
            // 第 3 步：构造均衡校正谱 correction（必须在第 4 步施加半帧移位之前计算！）。
            // 后续对提取出的脉冲响应加窗截断为 N/2 点再做 FFT 时，其第 k 格恰好对应原 N 点谱的第 2k（偶数）格。
            // correction[k] = scale / (driveFft[2k] · inverse[2k]) 用来消除带外限幅及实际激励与参考之间的微小幅相偏差。
            correction = new Complex[inverse.Length / 2 + 1];
            for (int k = 0; k < correction.Length; k++)
                correction[k] = scale / (driveFft[2*k] * inverse[2*k]);

            // 第 4 步：施加半帧循环时移（将脉冲响应主峰从下标 0 移至下标 N/2）。
            // 数学等价：原 inverse 含因子 (-1)，再将所有偶数格 k = 0, 2, 4, ... 取反等价于乘以 -(-1)^k，
            // 合起来总因子为 (-1) · (-(-1)^k) = +(-1)^k = e^{-jπk}，即正极性 + 精确 N/2 样本循环右移。
            for (int k = 0; k < inverse.Length; k += 2)
                inverse[k] = new Complex(-inverse[k].Real, -inverse[k].Imaginary);
        }
    }
}

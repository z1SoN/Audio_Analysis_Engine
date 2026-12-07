// ============================================================================
// 《模块导读》 SignalPathEqualizer.cs —— 基于倒谱法的最小相位 FIR 任意曲线均衡器
// ============================================================================
// 【内核定位】
//   - 上游：音频引擎（输出路径或输入路径的 Signal Path EQ 任意频率-增益表）。
//   - 下游：实时音频流或信号发生器/采集缓冲区（原地改写左右声道 PCM 样本）。
//   - 解决的问题：用户给出一张任意形状的“频率 (Hz) → 增益 (dB)”校准表（如扬声器/麦克风校准曲线），
//     需要将其变成一个既贴合幅度曲线、又引入最小群延迟、还能在任意短回调块上连续运行的实时滤波器。
//
// 【直观类比 → 数学模型】
//   - 为什么用“最小相位”而不是线性相位 FIR？线性相位对称 FIR 会把 2048 个抽头的一半（1024 样本）
//     变成固定前置延迟，还会产生“预振铃（Pre-ringing）”；最小相位滤波器把能量尽可能集中在冲激响应最前端，
//     响应最快且因果自然。
//   - 倒谱（Cepstrum）最小相位重建公式：
//       已知目标对数幅度 ln|H(k)|，根据因果最小相位系统的 Hilbert 变换关系，
//       1) IFFT{ ln|H(k)| } 得到实倒谱 c[q]；
//       2) 施加因果折叠窗：q = 0 和 q = N/2 不变，正倒频 1..N/2-1 乘 2，负倒频清零；
//       3) FFT 得到 ln|H(k)| + j·φ_min(k)，再取复指数 exp(·) 即得最小相位复频响 H_min(k)；
//       4) IFFT 截取前 2048 点作为 FIR 核 h[n]，再补零到 4096 点做 FFT 频域快速卷积。
//   - 重叠相加法（Overlap-Add, OLA）：
//       长度 L ≤ 2048 的输入段与长度 M = 2048 的卷积核做线性卷积，结果最长 L + M - 1 ≤ 4095 < 4096，
//       因此 4096 点圆周卷积绝不发生时域混叠；多出来的 M - 1 = 2047 点“卷积余尾”存入 _tail，
//       在下一块到来时逐点累加，从而在任意块长（哪怕只有 32 点）下与无限长连续卷积完全等价。
//
// 【推荐阅读顺序】
//   1. 先看 Channel 构造函数：追踪 4 步 FFT/IFFT 倒谱最小相位重建流程。
//   2. 再看 Channel.Process：追踪 _tail 数组如何在块与块之间无缝传递卷积余尾。
// ============================================================================
using System.Numerics;
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

// Independent minimum-phase realization of a frequency/gain table. Overlap-add keeps the
// response continuous across device callbacks, including callbacks smaller than the kernel.
public sealed class SignalPathEqualizer
{
    // 2048 抽头 FIR 核的卷积余尾长度 M - 1 = 2047 样本（单位：samples）。
    public const int TailLengthSamples = 2047;

    private sealed class Channel
    {
        // Taps = 2048（FIR 冲激响应长度 M），Size = 4096（FFT 长度 N = 2M，保证线性卷积不混叠）。
        private const int Taps = TailLengthSamples + 1, Size = Taps * 2;
        private readonly Complex[] _spectrum=new Complex[Size]; // 预计算的 4096 点 FIR 核频谱 H[k]
        private readonly Complex[] _work=new Complex[Size];     // 复用的 FFT 工作缓冲区（避免回调热路径分配）
        // 重叠相加状态寄存器：保存尚未输出的后 2047 点卷积拖尾；跨回调持续延续，直到曲线或采样率改变重建 Channel。
        private readonly double[] _tail=new double[Taps-1];
        private readonly double? _flat;                         // 若整条 EQ 曲线恒定，退化为标量线性增益（零延迟、极快）

        // 将频率（Hz）和增益（dB）表转换成可流式卷积的单声道滤波器。曲线恒定时直接乘线性系数。
        public Channel(BenchTrace curve,int rate)
        {
            if (!FrequencyGainTable.ValidTable(curve) || curve.Y.Any(v=>Math.Abs(v)>100))
                throw new ArgumentException("EQ requires a valid frequency table with gains between −100 and 100 dB.");
            if (curve.Y.All(v=>v==curve.Y[0])) { _flat=Math.Pow(10,curve.Y[0]/20); return; }
            // 第 1 步：构造共轭对称的对数幅度谱 ln|H(f)| = Gain_dB · ln(10)/20（利用 Min(i, Size-i) 镜像正负频率）。
            // 正负频率使用相同目标幅度，把 dB 换成自然对数幅度，供倒谱法重建最小相位响应。
            for (int i=0;i<Size;i++)
            {
                double hz=Math.Min(i,Size-i)*(double)rate/Size;
                _spectrum[i]=FrequencyGainTable.GainAtHz(curve,Math.Max(hz,1))*Math.Log(10)/20;
            }
            // 第 2 步：对数幅度逆变换得到实倒谱。正倒频项加倍，负倒频项清零，零项与中点保留，
            // 再正变换回频域，实部仍为 ln|H|，虚部自然浮现出唯一对应的最小相位 φ_min(ω)。
            FftEngine.InverseInPlace(_spectrum);
            for(int i=1;i<Taps;i++) _spectrum[i]*=2;
            Array.Clear(_spectrum,Taps+1,Taps-1);
            FftEngine.ForwardInPlace(_spectrum);
            // 第 3 步：取复指数 exp(ln|H| + jφ_min) 恢复复传递函数，再变回时域并截取前 2048 个因果抽头。
            // 【适用前提】截断到 2048 点（在 48 kHz 下约 42.7 ms，频率分辨率 Δf ≈ 23.4 Hz）意味着极窄的尖峰/低频急剧拐折会略有平滑。
            for(int i=0;i<Size;i++) _spectrum[i]=Complex.Exp(_spectrum[i]);
            FftEngine.InverseInPlace(_spectrum);
            Array.Clear(_spectrum,Taps,Taps);
            // 第 4 步：将补零后的 4096 点 FIR 核变换回频域并缓存，后续每块只需做频域逐点相乘。
            FftEngine.ForwardInPlace(_spectrum);
        }

        // 以块卷积处理任意长度音频，同时保存上批样本的卷积尾部。输出保持与输入相同的点数和单位（线性瞬时幅值）。
        public void Process(Span<double> samples)
        {
            if (_flat is {} factor)
            {
                for(int i=0;i<samples.Length;i++) samples[i]*=factor;
                return;
            }
            for(int offset=0;offset<samples.Length;offset+=Taps)
            {
                // 每段最多 2048 点，补零到 4096 点，因此与 2048 点冲激响应卷积时无需让尾部绕回开头。
                int count=Math.Min(Taps,samples.Length-offset);
                Array.Clear(_work);
                for(int i=0;i<count;i++) _work[i]=samples[offset+i];
                FftEngine.ForwardInPlace(_work);
                for(int i=0;i<Size;i++) _work[i]*=_spectrum[i];
                FftEngine.InverseInPlace(_work);
                // 【初学者易踩坑】即使本次回调极短（例如 count = 64 < 2047），下面三行依然严格正确：
                //   1. 先把全部 2047 点旧余尾加到 _work[0..2046]；
                //   2. 只写出前 count 点作为本次输出；
                //   3. 把从 _work[count] 开始的 2047 点（既包含本次新产生的余尾，也包含上次还没播完的旧余尾）整体左移回 _tail！
                for(int i=0;i<_tail.Length;i++) _work[i]+=_tail[i];
                for(int i=0;i<count;i++) samples[offset+i]=_work[i].Real;
                for(int i=0;i<_tail.Length;i++) _tail[i]=_work[i+count].Real;
            }
        }
    }

    // 配置与采样率缓存：仅当设置对象或采样率 Fs 发生变化时才重新设计 FIR 核并重置卷积尾。
    private PathEqSettings? _settings;
    private int _rate;
    private Channel? _left, _right;

    // 设置或采样率改变时重新设计滤波器。跟踪第一声道（TrackFirst）只共用目标曲线，左右卷积尾部仍由独立实例保存。
    public void Process(PathEqSettings? settings,int rate,Span<double> left,Span<double> right)
    {
        if (settings!=_settings || rate!=_rate)
        {
            var other=settings?.TrackFirst==true ? settings.First : settings?.Second;
            _left=settings?.First is {Enabled:true} first ? new(first.Table,rate) : null;
            _right=other is {Enabled:true} second ? new(second.Table,rate) : null;
            _settings=settings; _rate=rate;
        }
        _left?.Process(left); _right?.Process(right);
    }
}

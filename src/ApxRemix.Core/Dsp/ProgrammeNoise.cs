// ============================================================================
// 《模块导读：ProgrammeNoise.cs —— IEC 60268-1 / EN 节目信号模拟谱形噪声合成器》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：由 SignalGeneratorDsp 在选择 IecProgrammeNoise 或 EnProgrammeNoise 时按当前 Fs 实例化并逐样本驱动 Next()。
//    - 下游：用于扬声器功率耐久测试、耳机声压限值测试（EN 50332）及广播音频设备动态测试，
//      替代不可复现的真实音乐曲目，同时保留与真实音乐一致的长期频谱能量分布。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：白噪声高音刺耳，极易烧毁高音喇叭；纯粉红噪声在 20 Hz 极低频和 20 kHz 极高频
//      仍带满能量。真实音乐/广播的能量主要集中在中频 250 Hz ~ 1 kHz，两端自然滚降。
//      “节目噪声”就是把粉红噪声再塑形为 IEC 60268-1 标准钟形包络的稳态随机噪声。
//    - 数学模型（频域直接谱成型 + 50% 等功率正弦窗重叠相加 OLA）：
//      (a) 幅度谱权重：在 31 个 1/3 倍频程标称点（20 Hz ~ 20 kHz）间按对数频率插值出相对增益 G_dB(f_k)，
//          叠加粉红噪声基底 1/√f_k，得单频格幅度权重 W[k] ∝ 10^(G_dB/20) / √f_k，使功率谱密度
//          P(f) ∝ 10^(G_dB/10) / f，随后按总功率 Σ 2·W[k]² 归一化为 1；
//      (b) 块合成：为正频率 k = 1..N/2-1 赋予独立均匀随机相位 φ_k ~ U(0, 2π)，负频率取共轭对称
//          X[N - k] = conj(X[k]) 保证时域为实序列，经 FFT 变换回时域并乘正弦窗 w[n] = sin(πn / N)；
//      (c) 无缝拼接：相邻两个独立噪声块错开半块（N/2）叠加：
//              y[n] = prev[n + N/2] + next[n]
//          因两块统计独立且 sin²(π(n + N/2)/N) + sin²(πn/N) = cos²(θ) + sin²(θ) ≡ 1，
//          合成流在任意时刻的期望功率完全恒定，没有任何分块接缝或周期性响度调制！
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看常量表 Hz / Db，直观看清“中频 250~1000 Hz 为 0 dB、高低端大幅滚降”的节目谱形；
//    (2) 再看构造函数如何把 1/3 倍频程表插值到 FFT 频格并归一化功率；
//    (3) 最后看 Generate 与 Next，体会 50% 正弦窗 OLA 以及 EN 模式（tanh 压缩峰值因数）的区别。
// ============================================================================
using System.Numerics;

namespace ApxRemix.Core.Dsp;

// IEC 60268-1 programme-noise profile, interpolated between nominal third-octave
// centres. The underlying pink-noise power density is proportional to 1/f.
internal sealed class ProgrammeNoise
{
    // IEC 60268-1 标称 1/3 倍频程中心频率表（Hz，20 Hz ~ 20 kHz 共 31 点）及其相对粉红噪声的谱形增益表（dB）。
    private static readonly double[] Hz = [20,25,31.5,40,50,63,80,100,125,160,200,250,315,400,500,630,800,1000,1250,1600,2000,2500,3150,4000,5000,6300,8000,10000,12500,16000,20000];
    private static readonly double[] Db = [-13.5,-10.2,-7.4,-5.2,-3.5,-2.3,-1.4,-.9,-.5,-.2,-.1,0,0,0,0,0,0,-.1,-.3,-.6,-1,-1.6,-2.5,-3.7,-5.1,-7,-9.4,-11.9,-14.8,-18.2,-21.6];

    // ---- 跨样本/跨块持久状态（生命周期与当前 Fs 绑定；SignalGeneratorDsp 在 Fs 变化时会重建实例）----
    private readonly Random _random;           // 外部传入的随机数发生器，用于每帧抽取随机频域相位
    private readonly double[] _weights, _window; // 归一化单边谱幅度权重（长 N/2）与半周期正弦窗（长 N）
    private readonly Complex[] _work;          // 复用 FFT 工作缓冲（长 N），避免流式生成时反复堆分配
    private double[] _previous, _next;         // 50% 重叠相加的双缓冲（每输出 N/2 个样本交换一次并重填 _next）
    private int _position;                     // 当前在半块重叠区内的读游标（0 .. N/2）
    public int Rate { get; }                   // 构建本实例所对应的采样率 Fs（Hz）

    public ProgrammeNoise(int rate, Random random)
    {
        Rate=rate;
        _random=random;
        // 选取约为 Fs/3 秒（约 0.33 s）的 2 的幂次 FFT 长度 N（限制在 4096..65536），保证低频 20 Hz 附近有足够频率分辨率。
        int n=(int)BitOperations.RoundUpToPowerOf2((uint)Math.Clamp(rate/3,4096,65536));
        _weights=new double[n/2];
        _window=new double[n];
        _work=new Complex[n];
        _previous=new double[n];
        _next=new double[n];
        double power=0;
        // 逐格将 FFT 频率映射到目标噪声曲线，以对数频率在相邻标称点之间插值，每个频带因此获得相应的权重。
        for (int k=1;k<_weights.Length;k++)
        {
            double frequency=k*rate/(double)n;
            int j=Array.BinarySearch(Hz,frequency);
            if (j<0) j=~j;
            j=Math.Clamp(j,1,Hz.Length-1);
            double fraction=Math.Log(frequency/Hz[j-1])/Math.Log(Hz[j]/Hz[j-1]);
            double gain=Db[j-1]+fraction*(Db[j]-Db[j-1]);
            // 在幅度域乘 1/√f 后，功率密度随 1/f 变化，相同倍频程的基底功率近似相等。表给定的 dB 再塑造节目噪声频带。
            _weights[k]=Math.Pow(10,gain/20)/Math.Sqrt(frequency);
            // 乘 2 是因为正频率 k 与负频率 N - k 对称携带相等功率（Parseval 定理）。
            power+=2*_weights[k]*_weights[k];
        }
        // 整体归一化保持频谱各处的相对权重，正弦窗用于随后相邻噪声块的重叠输出。
        double normalization=Math.Sqrt(power);
        for(int k=1;k<_weights.Length;k++) _weights[k]/=normalization;
        for(int i=0;i<n;i++) _window[i]=Math.Sin(Math.PI*i/n);
        Generate(_previous);
        Generate(_next);
    }

    // 生成一段长度为 N、已加正弦窗的独立节目噪声块。
    // 易踩坑点：为何这里调用 ForwardInPlace 而不是 InverseInPlace？
    //   正向 DFT 与逆向 DFT 的区别仅在于指数符号（等价于时间反转）和 1/N 缩放系数；
    //   由于每个频格的相位完全随机独立，时间反转后的随机过程与原过程统计分布完全相同，
    //   且幅值已由 _weights 归一化，直接用 ForwardInPlace 省去了额外除法与共轭。
    private void Generate(double[] data)
    {
        _work[0]=_work[_weights.Length]=Complex.Zero;
        // 随机相位配成共轭正负频率，使变换的实部形成实噪声记录。这里用未归一化正向 FFT 合成，相当于改变时间方向和尺度；初相随机时谱形不变。
        for(int k=1;k<_weights.Length;k++)
        {
            var (sin,cos)=Math.SinCos(_random.NextDouble()*2*Math.PI);
            var bin=new Complex(cos*_weights[k],sin*_weights[k]);
            _work[k]=bin;
            _work[^k]=Complex.Conjugate(bin);
        }
        FftEngine.ForwardInPlace(_work);
        for(int i=0;i<data.Length;i++) data[i]=_work[i].Real*_window[i];
    }

    // 逐样本输出节目噪声（单位：线性满幅 FS，范围 [-1, 1]）。
    //   - reducedCrest == false（IEC 60268-1）：线性缩放 value / 6 后硬限幅到 [-1, 1]，保留较高自然峰值因数；
    //   - reducedCrest == true（EN 50332 低峰值因数模式）：通过 tanh(value / 1.5) 软饱和压缩波峰，
    //     使相同峰值下可输出更高平均声压（RMS），同时平滑过渡避免硬削波产生强烈高频毛刺。
    public double Next(bool reducedCrest)
    {
        // 每输出半个块就更替缓冲。前一块尾部和后一块头部叠加，避免分块边界突跳；峰值处理发生在合成之后。
        if (_position==_weights.Length)
        {
            (_previous,_next)=(_next,_previous);
            Generate(_next);
            _position=0;
        }
        double value=_previous[_position+_weights.Length]+_next[_position++];
        // Equal-power overlap retains the RMS of each independent record.
        // 半块错开的两正弦窗平方和为 1，因此独立记录叠加时的期望功率连续。EN 路径用 tanh 压缩峰值，其余模式缩放后限幅。
        return reducedCrest ? Math.Tanh(value/1.5) : Math.Clamp(value/6,-1,1);
    }
}

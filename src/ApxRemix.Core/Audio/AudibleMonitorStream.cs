// ============================================================================
// 《模块导读》AudibleMonitorStream.cs — 跨线程有界监听队列、残余陷波与自动安全限幅流
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类实现 NAudio 的 IWaveProvider，位于“测量采集线程”与“监听耳机播放线程”之间。
//    上游由主测量路径在收到 StereoAudioBlock 时调用 Write() 塞入双声道满幅样本；
//    下游由 AudibleMonitorPlayback 内部的 WasapiOut 渲染线程定时调用 Read() 取出 32-bit
//    IEEE float 立体声交错字节流送往耳机。
// 2. 直观类比与数据契约：
//    可以把它想象成“一个小容量的水桶（默认 160 ms 环形队列）+ 一台带基波陷波器与防爆音
//    自动音量控制的耳机放大器”：
//      - 水桶容量有界：即便采集端与耳机端晶振速率略有差异，延迟永远被锁在 160 ms 以内，
//        水满就丢弃最旧样本（不阻塞主测量线程），水空就吐静音；
//      - 陷波听诊模式（ThdNResidual）：在线滤除基波与直流，放大微弱的失真谐波和工频嗡声供人耳辨别；
//      - 自动增益（AGC）采用“快攻慢放”包络 + [-1, 1] 硬限幅，防止监听 -90 dBFS 噪声时突然切回
//        0 dBFS 正弦波震伤耳朵。
// 3. 推荐阅读顺序：
//    先看监听配置类型（AudibleSource / AudibleGain / AudibleMix）→ 再看 Write（采集侧快速入队）
//    → 最后看 Read（锁外执行陷波、路由混音、快攻慢放 AGC 与交错编码）。
// ============================================================================
using System.Runtime.InteropServices;
using ApxRemix.Core.Dsp;
using ApxRemix.Core.Models;
using NAudio.Wave;

namespace ApxRemix.Core.Audio;

// 监听来源：直听输入波形（InputSignal）或陷掉指定基波后的失真+噪声残余（ThdNResidual）。
// 监听增益：Automatic 自动归一化到约 -12 dBFS，或固定 1x ~ 100,000x（0 dB ~ +100 dB）线性倍率。
// 混合方向与增益只作用于这条监听支路，绝不影响主测量链读数。
public enum AudibleSource { InputSignal, ThdNResidual }
public enum AudibleGain { Automatic = 0, X1 = 1, X3 = 3, X10 = 10, X30 = 30, X100 = 100, X300 = 300, X1K = 1000, X3K = 3000, X10K = 10000, X30K = 30000, X100K = 100000 }

public sealed record AudibleMix(AudibleSource Source = AudibleSource.InputSignal, AudibleGain Gain = AudibleGain.Automatic,
    bool Ch1ToLeft = true, bool Ch2ToLeft = false, bool Ch1ToRight = false, bool Ch2ToRight = true, double NotchHz = 1000);

/// <summary>Bounded audio monitor tap. Capture writes raw frames while the playback clock drains and mixes them.</summary>
public sealed class AudibleMonitorStream : IWaveProvider
{
    // 【状态字段的线程归属与生命周期】
    // 1) 受 _gate 锁保护的跨线程环形队列状态：_left/_right（双声道满幅缓冲）、_oldest（最旧未读下标）、
    //    _available（当前排队帧数）、_resetNotch（时间不连续标志：溢出或欠载时置 true）。
    // 2) 仅由播放线程 Read() 独占访问的 DSP 状态（锁外运行，绝不拖慢采集线程）：
    //    _workLeft/_workRight（临时解包区）、_notchL/_notchR（跨帧保留 IIR 陷波历史，遇断流或切换源时重建）、
    //    _automaticGain（AGC 平滑包络记忆，跨帧保持）、_previousSource（检测监听源切换）。
    // 3) 原子/易失共享状态：_dropped（累计丢帧计数，诊断时钟漂移或卡顿）、_mix（UI 热更新配置，Volatile 读写）。
    private readonly double[] _left, _right;
    private double[] _workLeft = [], _workRight = [];
    private DigitalResidualMeter _notchL, _notchR;
    private readonly object _gate = new();
    private int _oldest, _available;
    private long _dropped;
    private bool _resetNotch = true;
    private double _automaticGain = 1;
    private AudibleMix _mix = new();
    public WaveFormat WaveFormat { get; }
    public long DroppedFrames => Interlocked.Read(ref _dropped);
    public AudibleMix Mix { get => Volatile.Read(ref _mix); set => Volatile.Write(ref _mix, value); }

    public AudibleMonitorStream(int sampleRate, int bufferMilliseconds = 160)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(sampleRate, 8000);
        ArgumentOutOfRangeException.ThrowIfLessThan(bufferMilliseconds,1);
        WaveFormat = WaveFormat.CreateIeeeFloatWaveFormat(sampleRate, 2);
        // 缓冲容量按时间预算换算为帧数：capacity = ceil(Fs · T_buf)。
        // 例如 Fs = 48000 Hz、T_buf = 160 ms 时得 7680 帧；两个独立声卡时钟即便存在频偏，监听延迟也被封顶在此。
        int capacity = checked((int)Math.Ceiling(sampleRate * (bufferMilliseconds / 1000.0)));
        _left = new double[capacity];
        _right = new double[capacity];
        _notchL = new(sampleRate);
        _notchR = new(sampleRate);
    }

    // 【生产者入口：采集线程调用】只做极短的内存拷贝，绝不在此线程做滤波或等待播放。
    public void Write(StereoAudioBlock block)
    {
        // 此处无重采样器，只接收与当前监听流同采样率 Fs 的数据块。
        // 单声道输入时把右路显式清零，避免旧数据残留，让用户按需把 Ch1 路由到左/右耳。
        if (block.SampleRate != WaveFormat.SampleRate) return;
        int frames = block.HasIndependentDualChannels ? Math.Min(block.Left.Length,block.Right.Length) : block.Left.Length;
        int accepted = Math.Min(frames, _left.Length);
        lock (_gate)
        {
            // 【溢出保护：丢旧保新】
            // 若耳机播放端取样偏慢导致队列将满，向前推进 _oldest 丢弃最旧积压帧，确保人耳始终听到最新声音；
            // 一旦发生丢帧，相邻样本不再连续，必须置 _resetNotch = true 通知播放端重建陷波器历史。
            int drop = Math.Max(0, _available + accepted - _left.Length);
            if (drop > 0 || frames > accepted)
            {
                _oldest = (_oldest + drop) % _left.Length;
                _available -= drop;
                Interlocked.Add(ref _dropped,drop + frames - accepted);
                _resetNotch = true;
            }
            // 从队尾下标 write 处写入；若跨越环形数组末尾则分成两段拷贝，保持时间顺序。
            int write = (_oldest + _available) % _left.Length;
            int first = Math.Min(accepted, _left.Length - write);
            int start = frames - accepted;
            void Copy(double[] source, double[] target)
            {
                Array.Copy(source,start,target,write,first);
                Array.Copy(source,start+first,target,0,accepted-first);
            }
            Copy(block.Left,_left);
            if (block.HasIndependentDualChannels) Copy(block.Right,_right);
            else { Array.Clear(_right,write,first); Array.Clear(_right,0,accepted-first); }
            _available += accepted;
        }
    }

    // 【消费者入口：WasapiOut 渲染线程调用】拉取 count 字节（32-bit float 立体声交错，每帧 BlockAlign = 8 字节）。
    public int Read(byte[] buffer, int offset, int count)
    {
        var bytes = buffer.AsSpan(offset,count);
        // 先整体清零为数字静音。若当前队列里帧数不足（欠载/underrun），未覆盖的尾段自动输出静音而非杂音。
        bytes.Clear();
        int requested = count / WaveFormat.BlockAlign;
        if (requested == 0) return count;
        if (_workLeft.Length < requested) { _workLeft = new double[requested]; _workRight = new double[requested]; }
        int available;
        bool reset;
        lock (_gate)
        {
            // 【缩小临界区技巧】在 _gate 锁内只把样本拷进播放线程私有的 _workLeft/_workRight 并更新读指针，
            // 立即释放锁后再执行陷波滤波与混音，最大限度避免采集回调被播放线程阻塞。
            available = Math.Min(requested,_available);
            int first = Math.Min(available,_left.Length-_oldest);
            Array.Copy(_left,_oldest,_workLeft,0,first); Array.Copy(_left,0,_workLeft,first,available-first);
            Array.Copy(_right,_oldest,_workRight,0,first); Array.Copy(_right,0,_workRight,first,available-first);
            _available -= available;
            _oldest = (_oldest + available) % _left.Length;
            reset = _resetNotch;
            // 若本次欠载（available < requested），末尾补了静音导致时间断层，下一次读取也要重置陷波器。
            _resetNotch = available < requested;
        }
        if (available == 0) return count;
        var mix = Mix;
        // 切到失真残余模式（ThdNResidual）时，先检验陷波中心频率处于安全区间 [5 Hz, Fs/2) 内，
        // 并在发生断流或模式切换时清掉 IIR 历史，避免状态突变引发刺耳冲击声。
        if (mix.Source == AudibleSource.ThdNResidual)
        {
            if (!double.IsFinite(mix.NotchHz) || mix.NotchHz < 5 || mix.NotchHz >= WaveFormat.SampleRate/2) return count;
            if (reset || _previousSource != mix.Source)
            {
                _notchL = new(WaveFormat.SampleRate); _notchR = new(WaveFormat.SampleRate);
            }
            // 陷波器就地修改 _workLeft/_workRight。末参数 true 启用交流耦合，同时抑制直流偏置与基波，
            // 只把谐波失真和噪声底留给后面的路由混音与增益级放大。
            _notchL.Measure(_workLeft.AsSpan(0,available),mix.NotchHz,AnalyzerWeighting.Flat,true);
            _notchR.Measure(_workRight.AsSpan(0,available),mix.NotchHz,AnalyzerWeighting.Flat,true);
        }
        _previousSource = mix.Source;
        // 输出为 32 位 IEEE 浮点交错格式（L0, R0, L1, R1...）。
        // 先清洗非有限值（NaN/Inf -> 0），按路由矩阵把 Ch1/Ch2 混到左右耳，并同步统计本块峰值 peak。
        var output = MemoryMarshal.Cast<byte,float>(bytes[..(requested*WaveFormat.BlockAlign)]);
        double peak = 0;
        for (int i=0; i<available; i++)
        {
            double l = double.IsFinite(_workLeft[i]) ? _workLeft[i] : 0;
            double r = double.IsFinite(_workRight[i]) ? _workRight[i] : 0;
            _workLeft[i] = (mix.Ch1ToLeft ? l : 0) + (mix.Ch2ToLeft ? r : 0);
            _workRight[i] = (mix.Ch1ToRight ? l : 0) + (mix.Ch2ToRight ? r : 0);
            peak = Math.Max(peak,Math.Max(Math.Abs(_workLeft[i]),Math.Abs(_workRight[i])));
        }
        double gain = (int)mix.Gain;
        if (mix.Gain == AudibleGain.Automatic)
        {
            // 【快攻慢放自动增益控制（Fast Attack / Slow Release AGC）】
            // 目标峰值瞄准 0.25 FS（约 -12 dBFS），既能把极微弱的失真残余（最高放大 100,000x = +100 dB）
            // 提升到清晰可闻的音量，又为听觉安全保留 12 dB 净空；峰值低于 1e-7（-140 dBFS）视为纯静音，归回 1x。
            // - 快攻（target < _automaticGain）：突发大信号时立刻把增益一步压到位，防止耳朵和耳机过载；
            // - 慢放（target >= _automaticGain）：信号减弱后按一阶指数系数 α = 1 - exp(-N / (0.4·Fs))
            //   （时间常数 τ = 0.4 s）平缓抬升增益，避免噪声底“呼吸效应”剧烈起伏。
            double target = peak > 1e-7 ? Math.Min(100000,0.25/peak) : 1;
            double release = 1-Math.Exp(-available/(0.4*WaveFormat.SampleRate));
            _automaticGain = target < _automaticGain ? target : _automaticGain + release*(target-_automaticGain);
            gain = _automaticGain;
        }
        for (int i=0; i<available; i++)
        {
            // 顺序写 L0、R0、L1、R1，并在送给 Windows 声卡前把样本硬限幅到数字满幅 [-1, +1]。
            // 此限幅仅保护监听耳机输出，绝不会反向修改主测量数据。
            output[2*i] = (float)Math.Clamp(_workLeft[i]*gain,-1,1);
            output[2*i+1] = (float)Math.Clamp(_workRight[i]*gain,-1,1);
        }
        return count;
    }
    private AudibleSource _previousSource;
}

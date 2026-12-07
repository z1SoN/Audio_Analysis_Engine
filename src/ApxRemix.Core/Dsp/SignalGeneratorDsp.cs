// ============================================================================
// 《模块导读：SignalGeneratorDsp.cs —— 相位连续的多波形音频信号发生器》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：UI/测量引擎下发的 GeneratorConfig（波形类型、频率、电平、通道路由）以及
//      扫频引擎排入的一次性激励（EnqueueOneShot，如对数 Chirp）。
//    - 下游：实时音频回调（ASIO/WASAPI 输出缓冲）、信号路径均衡器（SignalPathEqualizer）
//      或离线虚拟环回链路中的 VirtualDutProcessor。
//    - 核心职责：按音频驱动逐块索要的采样帧数，源源不断地合成高质量测试激励波形。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：想象一台表盘每秒转 f 圈的模拟函数发生器，声卡每次只来“抄写”接下来几百个
//      时刻的表针位置。如果每次抄写都把表针拨回 12 点，两块拼接处就会出现阶跃“咔哒”声。
//    - 数学模型（相位累加器 / NCO）：记采样率 Fs（Hz），采样间隔 Δt = 1/Fs（s），
//      数字角频率增量 ω = 2πf / Fs（rad/sample）。状态变量 φ[n] 跨块持久保存并按
//          φ[n + 1] = (φ[n] + ω) mod 2π
//      递推，输出样本 x[n] = A · sin(φ[n])，其中满幅峰值 A = 10^(L_dBFS / 20)（0 dBFS -> 1.0）。
//      换频时只改增量 ω 而不清零 φ，天然保证波形相位连续（C⁰ 连续）、无拼接爆音。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看状态字段（第 45~90 行），搞清哪些记忆必须跨块保留；
//    (2) 再看核心入口 FillBlock（优先判断一次性激励接管 -> 数字位图直通 -> 模拟波形 switch -> DC/抖动后处理）；
//    (3) 接着看 FillFromWavPlayback 与 SampleCubicHermite（理解异速 WAV 的分数游标与 4 点插值）；
//    (4) 最后结合 SignalGeneratorDsp.Routing.cs 看双音 Sum/Split 路由与数字测试码字。
// ============================================================================
// 设备不断索要下一块输出采样。FillBlock 用持续保存的相位生成相邻波形块，也能播放一次性激励；这样驱动在哪个样本处分成两块都不必重新起振。
using ApxRemix.Core.Models;
using ApxRemix.Core.Audio;
using ApxRemix.Core.Storage;

namespace ApxRemix.Core.Dsp;

/// <summary>
/// 相位连续的多波形音频信号发生器（Signal Generator DSP）。
/// <para>
/// 支持波形：Sine、DualTone（Sum/Split + 可调幅度比）、Square、10 音 Schroeder Multitone、
/// 标准 SMPTE IMD（60 Hz + 7 kHz, 4:1）、标准 CCIF IMD（19 kHz + 20 kHz, 1:1）、WhiteNoise、PinkNoise 与本地 WAV 播放。
/// 支持 Ch1/Ch2 独立输出电平、连续可调 Ch2 相位偏移（−180° ~ +180°）及 180° 反相。
/// </para>
/// </summary>
public sealed partial class SignalGeneratorDsp
{
    // 可选的底层 ASIO 专用发生器委托（存在时接管正弦/方波/数字码字以与原生硬件路径对齐）。
    internal ApxAsioSine? AsioSine { get; init; }
    internal ApxAsioPatterns? AsioPatterns { get; init; }

    // 标记本块是否输出了“逐位精确”的数字测试码字（如 BitTest / Walking Bits / ConstantValue）。
    // 为 true 时，下游 FillAsioOutput 会跳过路径均衡器 EQ，防止滤波器改写待测比特位。
    internal bool RenderedDirectPcm { get; private set; }

    // ASIO 回调的统一入口：先生成本块波形，再按需施加输出端信号路径均衡（EQ）。
    // 参数：rate = Fs（Hz），left / right 为归一化数字满幅缓冲（峰值 ±1.0 对应 0 dBFS）。
    internal void FillAsioOutput(GeneratorConfig config, int rate, Span<double> left, Span<double> right,
        SignalPathEqualizer equalizer, PathEqSettings? settings)
    {
        FillBlock(config, rate, left, right);
        // MixDirect writes the generator's original bit pattern to the port.
        if (!RenderedDirectPcm) equalizer.Process(settings, rate, left, right);
    }

    // 一次性激励播完后各声道维持的静态直流电平（线性满幅值），防止某些直流偏置激励在尾段突然掉零。
    private double _idleLeft, _idleRight;

    // 10 音多音激励的默认频率表（Hz）。
    // 刻意挑选互质/非整倍频点（如 63, 127, 251, 503, 997...），使二/三次谐波与常见互调产物
    // 不与主音重合，便于在一张 FFT 频谱上同时分离测出多频点响应与失真。
    private static readonly double[] MultitoneFrequencies =
        [31.25, 63.0, 127.0, 251.0, 503.0, 997.0, 2003.0, 4001.0, 8009.0, 16001.0];

    // 预先算好的 Schroeder 初始相位表（rad），用于把多音叠加时的峰值因数（Crest Factor）压低。
    private static readonly double[] MultitoneInitialPhases = BuildSchroederPhases(MultitoneFrequencies.Length);

    // ---- 跨音频块持久保留的运行态（生命周期：跨越连续 FillBlock 调用，仅在 Reset() 或切波形/停用时复位）----
    // 音频设备每次只请求一小块。相位、噪声滤波器记忆和文件游标必须跨块保留，否则每个块边界都会重复起振。
    private ProgrammeNoise? _programmeNoise;  // IEC/EN 节目噪声重叠合成器（随 Fs 变化而重建）
    private double _burstPosition;            // SineBurst 包络在当前周期内的样本游标（单位：samples）
    private int _wavPass;                     // WAV 有限次播放模式下的当前已播遍数（从 1 开始计数）
    private long _requestedStart = -1;        // 记录上次请求的 WAV 起始样本索引，用于检测用户是否改了起点
    private bool _burstActive, _wavActive;    // 标记短音/WAV 是否已在播；切走波形或停用时清 false，下次切回从头起播
    private double _phasePrimary;             // 主相位累加器 φ₁（rad，范围 [0, 2π)），驱动 Sine/Square/双音 A 音等
    private double _phaseSecondary;           // 副相位累加器 φ₂（rad，范围 [0, 2π)），驱动双音 B 音/IMD 第二音/DIM 正弦
    private DimStimulus? _dimStimulus;        // DIM 动态互调激励缓存（随波形或 Fs 变化重建）
    private readonly double[] _multitonePhases = (double[])MultitoneInitialPhases.Clone(); // 10 路多音各自独立的相位累加器（rad）

    // 固定种子的伪随机数生成器（确定性可复现）与粉红噪声（1/f 谱）7 阶 Paul Kellet 并行一阶滤波器记忆。
    // 注意：Reset() 会清零 _b0.._b6，但不会重设 _rng 的种子。
    private readonly Random _rng = new(20261121);
    private double _b0, _b1, _b2, _b3, _b4, _b5, _b6;

    // WAV 缓存保留原始采样率；播放到不同采样率时以三次 Hermite 插值估计源波形的分数采样位置。
    // _wavPosition 单位为“源 WAV 文件的样本坐标”（允许小数，跨块累加 step = Fs_file / Fs_device）。
    private string? _loadedWavPath;
    private double[] _wavLeft = Array.Empty<double>();
    private double[] _wavRight = Array.Empty<double>();
    private int _wavSampleRate = 48000;
    private int _wavFileChannels, _cachedFirst, _cachedSecond;
    private double _wavPosition;

    /// <summary>最近一次 WAV 波形加载错误（成功时为 null，便于上层向用户暴露损坏/缺失文件错误）。</summary>
    public string? LastWavPlaybackError { get; private set; }

    // ---- 一次性激励队列（如对数 Chirp 扫频、单次脉冲）----
    // 跨线程共享：测量控制线程通过 EnqueueOneShot / ClearOneShot 写入，实时音频回调线程在 FillBlock 中读取，
    // 因此全部通过 _oneShotLock 保护。
    // 易踩坑点：音频回调有严格的实时预算，_oneShotLock 临界区内绝不能做内存分配或耗时 I/O，
    //           所以 EnqueueOneShot 是在加锁之前把完整缓冲构造完毕，加锁时仅做指针交换。
    private readonly object _oneShotLock = new();
    private double[]? _oneShotBuffer;      // 含前导静音 + 激励主体 + 尾静音 + 第二路延时预留的完整 Ch1 缓冲
    private double[]? _oneShotRight;       // 若 Ch2 与 Ch1 波形不同，存放独立 Ch2 缓冲；同源时为 null（复用 _oneShotBuffer）
    private int _oneShotCursor;            // 当前已输出的样本游标（samples）
    private int _oneShotTriggerFrame;      // 触发对齐帧在 _oneShotBuffer 中的绝对索引，用于向采集端汇报 OneShotTriggerOffset
    private int _oneShotSecondDelay;       // Ch2 相对 Ch1 的整数延迟样本数（samples），用于交错扫频或时间差测试
    private bool _oneShotEnableCh1 = true;
    private bool _oneShotEnableCh2 = true;

    /// <summary>当前一次性激励是否仍有未播完的样本（用于确保输出端真正播完尾段后再结束采集）。</summary>
    public bool HasActiveOneShot { get { lock (_oneShotLock) return _oneShotBuffer is not null && _oneShotCursor < _oneShotBuffer.Length; } }

    /// <summary>当前是否处于一次性激励接管期间（含播完后保持静音等待 ClearOneShot 的阶段）。</summary>
    public bool IsOneShotOwned { get { lock (_oneShotLock) return _oneShotBuffer is not null; } }

    public bool OneShotCh1Enabled { get { lock (_oneShotLock) return _oneShotEnableCh1; } }
    public bool OneShotCh2Enabled { get { lock (_oneShotLock) return _oneShotEnableCh2; } }
    public double OneShotPeak { get { lock (_oneShotLock) return _oneShotPeak; } }
    private double _oneShotPeak = 1.0;

    /// <summary>排入一段一次性激励波形（含前后静音保护带与独立通道使能），播放结束后保持静音直到调用 <see cref="ClearOneShot"/>。</summary>
    public void EnqueueOneShot(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null) =>
        EnqueueOneShot(monoSamples, preSilenceSamples, postSilenceSamples, enableCh1, enableCh2,
            secondChannelDelaySamples, secondChannelSamples, null);

    // 内部完整重载：额外支持指定参考峰值（供虚拟 DUT 谐波标定）、空闲直流值与触发帧号。
    // 缓冲布局：[pre 静音][monoSamples 主体][post 静音 + delay 预留]，总长保证右声道延迟读出也不会越界。
    internal void EnqueueOneShot(
        double[] monoSamples, int preSilenceSamples, int postSilenceSamples, bool enableCh1, bool enableCh2,
        int secondChannelDelaySamples, double[]? secondChannelSamples, double? referencePeak,
        double idleLeft = 0, double idleRight = 0, int triggerFrame = 0)
    {
        // 一次性激励在首尾加静音，并为第二路延时预留长度。准备好整段再交给回调，样本时序就由同一个游标决定。
        int pre = Math.Max(0, preSilenceSamples);
        int post = Math.Max(0, postSilenceSamples);
        int delay = Math.Max(0, secondChannelDelaySamples);
        var buf = new double[checked(pre + monoSamples.Length + post + delay)];
        if (idleLeft != 0) Array.Fill(buf, idleLeft);
        Array.Copy(monoSamples, 0, buf, pre, monoSamples.Length);
        double peak = 0.0;
        for (int i = 0; i < monoSamples.Length; i++)
        {
            double a = Math.Abs(monoSamples[i]);
            if (a > peak) peak = a;
        }
        double[]? right = null;
        // 若两路共享同一源数组，右路可按延时读取公共缓冲。独立右路必须与左路等长，才能沿同一游标输出。
        if (secondChannelSamples != null && !ReferenceEquals(secondChannelSamples, monoSamples))
        {
            if (secondChannelSamples.Length != monoSamples.Length) throw new ArgumentException("Sweep output lengths differ.");
            right = new double[buf.Length];
            if (idleRight != 0) Array.Fill(right, idleRight);
            Array.Copy(secondChannelSamples, 0, right, pre, secondChannelSamples.Length);
            for (int i = 0; i < secondChannelSamples.Length; i++)
            {
                double a = Math.Abs(secondChannelSamples[i]);
                if (a > peak) peak = a;
            }
        }
        lock (_oneShotLock)
        {
            _oneShotBuffer = buf;
            _idleLeft = enableCh1 ? idleLeft : 0;
            _idleRight = enableCh2 ? idleRight : 0;
            _oneShotRight = right;
            _oneShotSecondDelay = delay;
            _oneShotCursor = 0;
            _oneShotTriggerFrame = triggerFrame;
            _oneShotEnableCh1 = enableCh1;
            _oneShotEnableCh2 = enableCh2;
            peak = referencePeak ?? peak;
            _oneShotPeak = peak > 1e-6 ? peak : 1.0;
        }
    }

    // 播放完成仅表示游标到达末端，本次接管仍保持静音。清除接管后，常规发生器才恢复输出。
    /// <summary>清除一次性激励并恢复常规连续波形输出。</summary>
    public void ClearOneShot()
    {
        lock (_oneShotLock)
        {
            _oneShotBuffer = null;
            _oneShotRight = null;
            _oneShotCursor = 0;
            _oneShotEnableCh1 = true;
            _oneShotEnableCh2 = true;
            _oneShotPeak = 1.0;
        }
    }

    // ---- 本次 FillBlock 调用产生的逐块事件标记（每次 FillBlock 开头清零，仅反映“当前这一块”）----
    /// <summary>生成下一个连续采样的立体声激励块。</summary>
    public int[]? FileStartOffsets { get; private set; }         // 本块内 WAV 波形从起点重新开播的样本偏移列表（供触发/同步采集使用）
    public bool StartedOneShotBlock { get; private set; }        // 本块是否恰好包含一次性激励的第 0 号样本
    internal int? OneShotTriggerOffset { get; private set; }     // 若预设的触发帧落在本块内，记录其在本块中的偏移索引（samples）

    // 核心合成入口：按 sampleRate = Fs（Hz）填充 leftOut / rightOut（单位：线性数字满幅值，±1.0 = 0 dBFS）。
    // 执行优先级：
    //   1. 一次性激励（OneShot，如 Chirp 扫频）最高优先，完全接管输出；
    //   2. 数字位图（BitTest / Walking / ConstantValue）直接写精确 PCM 字并返回，跳过幅度/偏置/抖动；
    //   3. ASIO 原生正弦委托（若启用）；
    //   4. 发生器关闭时清零返回；
    //   5. 常规模拟波形 switch 合成 -> 叠加直流偏置与 24-bit TPDF 抖动。
    public void FillBlock(GeneratorConfig config, int sampleRate, Span<double> leftOut, Span<double> rightOut)
    {
        FileStartOffsets = null;
        RenderedDirectPcm = false;
        StartedOneShotBlock = false;
        OneShotTriggerOffset = null;
        int count = Math.Min(leftOut.Length, rightOut.Length);

        // 若存在已排入的一次性 Chirp 激励，按显式通道使能精确输出（播放完毕后保持静音直到 ClearOneShot）
        lock (_oneShotLock)
        {
            // 若扫频接管了输出，就按共同游标先写两路。缓冲播完后的空余回调样本保持静音，以免连续发生器提前混入测量尾巴。
            if (_oneShotBuffer is not null)
            {
                StartedOneShotBlock = _oneShotCursor == 0 && _oneShotBuffer.Length > 0 && count > 0;
                int triggerOffset = _oneShotTriggerFrame - _oneShotCursor;
                if ((uint)triggerOffset < (uint)count && _oneShotTriggerFrame < _oneShotBuffer.Length)
                    OneShotTriggerOffset = triggerOffset;
                for (int i = 0; i < count; i++)
                {
                    if (_oneShotCursor >= _oneShotBuffer.Length)
                    {
                        leftOut[i..count].Fill(_idleLeft);
                        rightOut[i..count].Fill(_idleRight);
                        break;
                    }
                    double v = _oneShotBuffer[_oneShotCursor];
                    int secondIndex = _oneShotCursor++ - _oneShotSecondDelay;
                    leftOut[i] = _oneShotEnableCh1 ? v : 0.0;
                    rightOut[i] = _oneShotEnableCh2 && secondIndex >= 0 ? (_oneShotRight ?? _oneShotBuffer)[secondIndex] : _idleRight;
                }
                return;
            }
        }

        // 关闭或切换波形时清掉相应的起始状态；未切换时维持周期位置，下一音频块便能从前一块的末端继续。
        if (!config.IsEnabled || config.Waveform != GeneratorWaveform.SineBurst) _burstActive = false;
        if (!config.IsEnabled || config.Waveform != GeneratorWaveform.WavPlayback) _wavActive = false;
        if (AsioPatterns != null && (config.Waveform == GeneratorWaveform.Square || GeneratorWaveSettings.IsDigital(config.Waveform)))
        {
            RenderedDirectPcm = GeneratorWaveSettings.IsDigital(config.Waveform);
            AsioPatterns.Fill(config, sampleRate, leftOut[..count], rightOut[..count]);
            return;
        }
        if (!config.IsEnabled || config.Waveform != _patternKind) ResetPattern(config.Waveform);
        // 数字字型直接写 PCM 并返回，使后面的电平缩放、直流偏置和模拟波形抖动都不会改变被检查的位。
        if (config.IsEnabled && GeneratorWaveSettings.IsDigital(config.Waveform))
        {
            FillDigitalPattern(config,leftOut[..count],rightOut[..count]);
            RenderedDirectPcm = true;
            return;
        }
        if (AsioSine != null && config.Waveform is GeneratorWaveform.Sine or GeneratorWaveform.SineVarPhase)
        {
            AsioSine.Fill(config, sampleRate, leftOut[..count], rightOut[..count]);
            return;
        }
        if (!config.IsEnabled)
        {
            leftOut[..count].Clear();
            rightOut[..count].Clear();
            return;
        }

        // ---- 幅度、相位与极性准备 ----
        // dBFS 描述相对数字满量程的幅值，转线性峰值用 A = 10^(L_dBFS / 20)。
        // 注意：0 dBFS 正弦峰值 amp = 1.0，其有效值 RMS = 1/√2 ≈ 0.7071。
        // dBFS 描述相对数字满量程的幅值，转线性幅值要用 10^(dB/20)。叠加偏置、反相及通道路由之前，各路先有自己的幅度。
        double amp1 = DbfsToLinearPeak(config.LevelDbfs);
        double amp2 = DbfsToLinearPeak(config.EffectiveChannel2LevelDbfs);
        // Ch2 相对 Ch1 的相位偏移（度 -> 弧度）；若勾选“Ch2 反相”，对正弦类等价于相位 +π（rad），
        // 对噪声/多音/WAV 等非单频波形则通过 ch2Sign = -1.0 整体翻转极性。
        double ch2PhaseRad = config.Channel2PhaseOffsetDeg * (Math.PI / 180.0);
        if (config.InvertChannel2)
            ch2PhaseRad += Math.PI;
        double ch2Sign = config.InvertChannel2 ? -1.0 : 1.0;

        // ---- 数字角频率步进 ω = 2πf / Fs（rad/sample）----
        // 频率钳位在 [1 Hz, 0.49·Fs]，留出 1% 的奈奎斯特（Fs/2）安全余量，避免混叠到负频域。
        // 每个样本推进 2πf/Fs 弧度。例如 48 kHz 下输出 1 kHz，48 点恰好绕一圈。
        double phaseInc1 = 2.0 * Math.PI * Math.Clamp(config.FrequencyHz, 1.0, sampleRate * 0.49) / sampleRate;
        double phaseInc2 = 2.0 * Math.PI * Math.Clamp(config.SecondaryFrequencyHz, 1.0, sampleRate * 0.49) / sampleRate;

        switch (config.Waveform)
        {
            case GeneratorWaveform.SineVarPhase:
                // 可变相位正弦：Ch1 和 Ch2 可各自选择跟随“A 相位（0）”或“B 相位（offset）”，
                // 两者共享同一个 _phasePrimary 时钟，保证无论怎么调节相对相位，两声道频率严格锁定无漂移。
                // 把两路的相位设置施加在共同振荡时钟上，才能改变相对相位而不让两路频率随块边界漂移。
                var phase = config.WaveSettings;
                double offset = config.Channel2PhaseOffsetDeg*Math.PI/180;
                for (int i=0;i<count;i++)
                {
                    leftOut[i]=config.Channel1Enabled ? amp1*Math.Sin(_phasePrimary+(phase.PhaseCh1==GeneratedSignal.B ? offset : 0)) : 0;
                    rightOut[i]=config.Channel2Enabled ? amp2*ch2Sign*Math.Sin(_phasePrimary+(phase.PhaseCh2==GeneratedSignal.B ? offset : 0)) : 0;
                    _phasePrimary=WrapPhase(_phasePrimary+phaseInc1);
                }
                break;
            case GeneratorWaveform.Sine:
                // 普通双路正弦共用同一振荡器，右路另加相位偏移；每采样只推进一次相位，保持频率同步。
                for (int i = 0; i < count; i++)
                {
                    double s1 = amp1 * Math.Sin(_phasePrimary);
                    double s2 = amp2 * Math.Sin(_phasePrimary + ch2PhaseRad);
                    leftOut[i] = config.Channel1Enabled ? s1 : 0.0;
                    rightOut[i] = config.Channel2Enabled ? s2 : 0.0;
                    _phasePrimary = WrapPhase(_phasePrimary + phaseInc1);
                }
                break;

            case GeneratorWaveform.SineBurst:
                // 突发正弦（Tone Burst）：用于测试功放瞬态电源下陷、动态余量与压缩器启动/释放时间。
                // 一个周期长度 = interval（samples），前 high 样本输出满设定电平（gain = 1），
                // 剩余样本衰减到 lowRatio（或静音 0），但载波相位 _phasePrimary 持续连续推进。
                // 短音在高低电平间交替。包络位置决定当前档，载波相位继续前进，二者分别控制响度和瞬时波形。
                if (!_burstActive) { _burstPosition = 0; _phasePrimary = 0; _burstActive = true; }
                var burst = config.Burst ?? new SineBurstSettings();
                var (high, interval) = burst.SampleLengths(sampleRate,phaseInc1);
                double lowRatio = burst.LowMuted ? 0 : Math.Pow(10,Math.Clamp(burst.LowDb,-80,0)/20);
                for (int i=0; i<count; i++)
                {
                    double gain = _burstPosition < high ? 1 : lowRatio;
                    leftOut[i] = config.Channel1Enabled ? amp1 * gain * Math.Sin(_phasePrimary) : 0;
                    rightOut[i] = config.Channel2Enabled ? amp2 * gain * Math.Sin(_phasePrimary + ch2PhaseRad) : 0;
                    _phasePrimary = WrapPhase(_phasePrimary + phaseInc1);
                    _burstPosition++;
                    if (_burstPosition >= interval) _burstPosition %= interval;
                }
                break;

            case GeneratorWaveform.DualTone:
                // 双音测试：f1 与 f2 两个独立相位累加器，B 音相对 A 音的电平差（dB）换算为线性比 ratio = 10^(ΔdB/20)，
                // 具体是两音相加（Sum）还是左右分路（Split）交由 Routing.cs 的 FillTwoTones 完成。
                // B 音相对 A 音的差值用 10^(差值/20) 换成线性比，实际分路或求和由双音通路决定。
                FillTwoTones(config,phaseInc1,phaseInc2,Math.Pow(10.0,config.DualToneSecondaryRatioDb/20.0),
                    config.DualToneMode,config.WaveSettings.FreqCh1,config.WaveSettings.FreqCh2,amp1,amp2,ch2PhaseRad,
                    leftOut[..count],rightOut[..count]);
                break;

            case GeneratorWaveform.Dim30:
            case GeneratorWaveform.Dim100:
            case GeneratorWaveform.DimB:
            case GeneratorWaveform.DimB8:
                // 动态互调失真（DIM / TIM）激励：由带限低频方波（如 3.15 kHz，带 30 kHz 或 100 kHz 一阶低通滚降）
                // 与高频小幅正弦（15 kHz，峰值比 4:1 即 0.25 倍）组成，专门激发功放的瞬态压摆率（Slew Rate）失真。
                // DIM 有方波与高频正弦两部分，路由可以把它们相加或分配到不同输出。采样率或波形类型改变时重建对应刺激。
                var dim=_dimStimulus;
                if (dim==null || dim.Waveform!=config.Waveform || dim.Rate!=sampleRate)
                    _dimStimulus=dim=new DimStimulus(config.Waveform,sampleRate);
                double DimSample(GeneratedSignal assignment,double phaseOffset)
                {
                    if (config.WaveSettings.ImdMode==DualToneRoutingMode.Sum)
                        return dim.Sample(_phasePrimary+phaseOffset,_phaseSecondary+phaseOffset);
                    return assignment==GeneratedSignal.A ? dim.SquareSample(_phasePrimary+phaseOffset) :
                        .25*Math.Sin(_phaseSecondary+phaseOffset);
                }
                for (int i = 0; i < count; i++)
                {
                    leftOut[i] = config.Channel1Enabled ? amp1 * DimSample(config.WaveSettings.ImdCh1,0) : 0;
                    rightOut[i] = config.Channel2Enabled ? amp2 * DimSample(config.WaveSettings.ImdCh2,ch2PhaseRad) : 0;
                    _phasePrimary = WrapPhase(_phasePrimary + Math.Tau * dim.SquareHz / sampleRate);
                    _phaseSecondary = WrapPhase(_phaseSecondary + Math.Tau * dim.SineHz / sampleRate);
                }
                break;

            case GeneratorWaveform.ImdSmpte:
            case GeneratorWaveform.ImdCcif:
                // 经典双音互调测试：
                //   - SMPTE/DIN IMD：60 Hz（大信号）+ 7 kHz（小信号），幅度比 4:1，考察高频被低频调幅产生的边带；
                //   - CCIF/DFD IMD：19 kHz + 20 kHz，幅度比 1:1，考察两高频在低频处产生的 1 kHz 差频分量。
                var imd=config.WaveSettings;
                // 互调测试需要两个实际可表示的频率，先核对当前采样率能否产生设定组合，再按幅度比合成。
                if (!imd.CanGenerateTones(config.Waveform,sampleRate))
                {
                    leftOut[..count].Clear();
                    rightOut[..count].Clear();
                    return;
                }
                var (f1,f2,ratio)=imd.Tones(config.Waveform);
                FillTwoTones(config,Math.Tau*f1/sampleRate,Math.Tau*f2/sampleRate,ratio,imd.ImdMode,
                    imd.ImdCh1,imd.ImdCh2,amp1,amp2,ch2PhaseRad,leftOut[..count],rightOut[..count]);
                break;

            case GeneratorWaveform.Square:
                // 朴素符号方波：sign(sin(φ))。
                // 初学者提示：理想方波含无穷奇次谐波，直接在离散时间取符号会使高于 Fs/2 的谐波发生混叠折叠，
                // 但作为直流边沿/压摆响应或非频谱纯度测试仍很直观；需要低混叠方波时应采用带限波形。
                // 用正弦的符号决定方波的正负电平，经过零点便翻转；这个离散生成方式会包含基波以外的谐波。
                for (int i = 0; i < count; i++)
                {
                    double s1 = Math.Sin(_phasePrimary) >= 0.0 ? amp1 : -amp1;
                    double s2 = Math.Sin(_phasePrimary + ch2PhaseRad) >= 0.0 ? amp2 : -amp2;
                    leftOut[i] = config.Channel1Enabled ? s1 : 0.0;
                    rightOut[i] = config.Channel2Enabled ? s2 : 0.0;
                    _phasePrimary = WrapPhase(_phasePrimary + phaseInc1);
                }
                break;

            case GeneratorWaveform.Multitone:
                // 10 音 Schroeder 多音：借助 Schroeder 初相分散峰值，再用 toneNorm = 1/(10×0.55) 归一，
                // 兼顾较高有效值（高信噪比）与不削波。
                // 每个音单独维护相位并相加。多音相长时峰值会超过单音，因此组合后按系数缩放并限幅。
                double toneNorm = 1.0 / (MultitoneFrequencies.Length * 0.55);
                Span<double> toneIncs = stackalloc double[MultitoneFrequencies.Length];
                for (int t = 0; t < MultitoneFrequencies.Length; t++)
                    toneIncs[t] = 2.0 * Math.PI * Math.Min(MultitoneFrequencies[t], sampleRate * 0.46) / sampleRate;

                for (int i = 0; i < count; i++)
                {
                    double sum = 0.0;
                    for (int t = 0; t < MultitoneFrequencies.Length; t++)
                    {
                        sum += Math.Sin(_multitonePhases[t]);
                        _multitonePhases[t] = WrapPhase(_multitonePhases[t] + toneIncs[t]);
                    }
                    double nVal = Math.Clamp(sum * toneNorm, -1.0, 1.0);
                    leftOut[i] = config.Channel1Enabled ? Math.Clamp(amp1 * nVal, -1.0, 1.0) : 0.0;
                    rightOut[i] = config.Channel2Enabled ? Math.Clamp(amp2 * nVal * ch2Sign, -1.0, 1.0) : 0.0;
                }
                break;

            case GeneratorWaveform.WhiteNoise:
                // 均匀白噪声：w ~ U(-1, 1)，均值 0，功率谱密度在 [0, Fs/2] 平坦，理论 RMS = 1/√3 ≈ 0.5774。
                // 每个样本用一个均匀白噪声值同时送往左右路，因此两路在独立增益及极性之外高度相关；白噪声的长期功率谱密度近似平坦。
                for (int i = 0; i < count; i++)
                {
                    double w = 2.0 * _rng.NextDouble() - 1.0;
                    leftOut[i] = config.Channel1Enabled ? amp1 * w : 0.0;
                    rightOut[i] = config.Channel2Enabled ? amp2 * w * ch2Sign : 0.0;
                }
                break;

            case GeneratorWaveform.IecProgrammeNoise:
            case GeneratorWaveform.EnProgrammeNoise:
                // 模拟真实音乐/广播能量分布的节目噪声（详见 ProgrammeNoise.cs）。
                // 节目噪声先构造有规定幅度和随机相位的频谱，再把连续噪声块重叠输出。Fs 改变时频格对应的 Hz 改变，需要重建生成器。
                if (_programmeNoise?.Rate != sampleRate) _programmeNoise = new(sampleRate,_rng);
                for (int i=0;i<count;i++)
                {
                    double v = _programmeNoise.Next(config.Waveform==GeneratorWaveform.EnProgrammeNoise);
                    leftOut[i] = config.Channel1Enabled ? amp1*v : 0;
                    rightOut[i] = config.Channel2Enabled ? amp2*v*ch2Sign : 0;
                }
                break;
            case GeneratorWaveform.PinkNoise:
                // 粉红噪声（1/f 功率谱，每倍频程下降 -3 dB，因此每个 1/3 倍频程或倍频程带宽内的能量相等）。
                // 算法：经典的 Paul Kellet 7 支路并联一阶 IIR 近似网络（_b0.._b6 各自拥有不同极点时间常数），
                // 在 20 Hz ~ 20 kHz 内逼近 -3 dB/oct 滚降，误差约 ±0.05 dB，最后乘 0.11 归一化到满幅内。
                for (int i = 0; i < count; i++)
                {
                    // 白噪声通过多个不同衰减时间的递推分量后相加，使低频能量相对提高；跨块保留状态才能维持粉红噪声的谱形。
                    double white = 2.0 * _rng.NextDouble() - 1.0;
                    _b0 = 0.99886 * _b0 + white * 0.0555179;
                    _b1 = 0.99332 * _b1 + white * 0.0750759;
                    _b2 = 0.96900 * _b2 + white * 0.1538520;
                    _b3 = 0.86650 * _b3 + white * 0.3104856;
                    _b4 = 0.55000 * _b4 + white * 0.5329522;
                    _b5 = -0.7616 * _b5 - white * 0.0168980;
                    double pink = Math.Clamp((_b0 + _b1 + _b2 + _b3 + _b4 + _b5 + _b6 + white * 0.5362) * 0.11, -1.0, 1.0);
                    _b6 = white * 0.115926;

                    leftOut[i] = config.Channel1Enabled ? amp1 * pink : 0.0;
                    rightOut[i] = config.Channel2Enabled ? amp2 * pink * ch2Sign : 0.0;
                }
                break;

            case GeneratorWaveform.WavPlayback:
                count = FillFromWavPlayback(config, sampleRate, amp1, amp2, ch2Sign, leftOut, rightOut, count);
                break;
        }

        // 可选直流偏置与 24-bit TPDF 抖动（对齐 APx500 Generator DC Offset & Output Enable Dither）
        // 为什么要加 TPDF（三角概率密度函数）抖动？
        //   当双精度浮点波形送给 24-bit 定点 DAC 量化时，直接截断会产生与信号相关的量化谐波失真；
        //   叠加幅值 ±1 LSB 的 TPDF 噪声（两个独立 U(0,1) 之差）可以把相关谐波失真完全线性化为
        //   与信号无关的极低平坦白噪声底，显著提升小信号线性度。
        // 最后叠加每路直流偏移和可选微小抖动。两个独立均匀随机数之差得到三角形分布；启用通道才会收到这些附加量。
        double dc = Math.Clamp(config.DcOffsetFs, -0.9, 0.9);
        double dc2 = config.LinkChannelLevels ? dc : Math.Clamp(config.Channel2DcOffsetFs ?? dc,-0.9,0.9);
        bool addDc = Math.Abs(dc) > 1e-12 || Math.Abs(dc2) > 1e-12;
        bool addDither = AsioSine == null && config.EnableDither;
        if (addDc || addDither)
        {
            // 归一化的 24 位有符号 PCM 一个量化步长为 2⁻²³。两个独立均匀随机数作差，得到以零为中心的三角分布抖动。
            const double lsb24 = 1.0 / 8388608.0;
            for (int i = 0; i < count; i++)
            {
                if (config.Channel1Enabled)
                {
                    double d1 = addDither ? (_rng.NextDouble() - _rng.NextDouble()) * lsb24 : 0.0;
                    leftOut[i] = Math.Clamp(leftOut[i] + dc + d1, -1.0, 1.0);
                }
                if (config.Channel2Enabled)
                {
                    double d2 = addDither ? (_rng.NextDouble() - _rng.NextDouble()) * lsb24 : 0.0;
                    rightOut[i] = Math.Clamp(rightOut[i] + dc2 + d2, -1.0, 1.0);
                }
            }
        }
    }

    // WAV 播放与在线重采样：支持任意通道映射、循环/有限次播放与异速实时插值。
    // 返回实际有效播放的样本数（有限次播完提前结束时 < count，尾部已清零）。
    private int FillFromWavPlayback(
        GeneratorConfig config,
        int targetSampleRate,
        double amp1,
        double amp2,
        double ch2Sign,
        Span<double> leftOut,
        Span<double> rightOut,
        int count)
    {
        // 切换文件或多通道映射时刷新缓存；同一文件同一映射重复回调时可直接从内存取样。
        bool newFile=!string.Equals(_loadedWavPath, config.PlaybackWavFilePath,StringComparison.OrdinalIgnoreCase);
        int first=config.WaveSettings.FileCh1-1, second=config.WaveSettings.FileCh2-1;
        if (newFile || (_wavFileChannels>2 && (_cachedFirst!=first || _cachedSecond!=second)))
        {
            _loadedWavPath=config.PlaybackWavFilePath;
            if (newFile) { _wavActive=false; _wavFileChannels=0; }
            LastWavPlaybackError = null;

            if (string.IsNullOrWhiteSpace(_loadedWavPath) || !File.Exists(_loadedWavPath))
            {
                _wavLeft = Array.Empty<double>();
                _wavRight = Array.Empty<double>();
                LastWavPlaybackError = $"找不到发生器 WAV 文件：{_loadedWavPath ?? "(未设置)"}";
            }
            else
            {
                try
                {
                    if (newFile)
                    {
                        _wavFileChannels=ProjectFileService.AudioFileInfo(_loadedWavPath).Channels;
                    }
                    _cachedFirst=first; _cachedSecond=second;
                    (_wavLeft,_wavRight,_wavSampleRate,_)=_wavFileChannels<=2
                        ? ProjectFileService.ReadStereoWavWithMeta(_loadedWavPath)
                        : ProjectFileService.ReadStereoWavWithMeta(_loadedWavPath,Math.Clamp(first,0,_wavFileChannels-1),Math.Clamp(second,0,_wavFileChannels-1));
                    if (_wavLeft.Length == 0 || _wavSampleRate <= 0)
                    {
                        _wavLeft = Array.Empty<double>();
                        _wavRight = Array.Empty<double>();
                        LastWavPlaybackError = $"发生器 WAV 文件无有效音频样本：{_loadedWavPath}";
                    }
                }
                catch (Exception ex)
                {
                    _wavLeft = Array.Empty<double>();
                    _wavRight = Array.Empty<double>();
                    LastWavPlaybackError = $"读取发生器 WAV 文件失败：{ex.Message}";
                }
            }
        }

        // 读取失败或文件为空时输出静音，防止上一文件的最后一块数据被当作本次播放。
        int srcLen = _wavLeft.Length;
        if (srcLen == 0)
        {
            leftOut[..count].Clear();
            rightOut[..count].Clear();
            return 0;
        }
        // Mono goes to both outputs. For stereo, remapping uses the cached tracks and
        // leaves the playback cursor intact. Larger files cache just the two chosen tracks.
        var wavLeft=_wavFileChannels==2 && first>=1 ? _wavRight : _wavLeft;
        var wavRight=_wavFileChannels==2 && second==0 ? _wavLeft : _wavRight;
        bool firstFrame = !_wavActive || _requestedStart != config.WaveformStartSample;
        // 第一个回调或用户指定起点改变时才重设文件位置与播放遍数，正常流式回调沿用上一个块末端的小数游标。
        if (firstFrame)
        {
            _wavActive = true;
            _requestedStart = config.WaveformStartSample;
            _wavPosition = Math.Clamp(_requestedStart,0,srcLen-1);
            _wavPass = 1;
        }

        // 每个输出样本让文件位置前移 Fs文件/Fs设备。相同采样率直接按整数索引读取，不同时在小数位置插值。
        double step = (double)_wavSampleRate / Math.Max(targetSampleRate, 1);
        bool sameRate = _wavSampleRate == targetSampleRate;
        List<int>? starts = null;

        for (int i = 0; i < count; i++)
        {
            bool atFileStart = firstFrame && i == 0;
            // 越过文件末尾时计算跨过几遍，按循环模式与指定次数决定回绕还是补静音，时间轴上另行标记实际开头。
            if (_wavPosition >= srcLen)
            {
                int wraps = (int)(_wavPosition / srcLen);
                if (!config.LoopPlaybackWav && (long)_wavPass + wraps > Math.Max(1,config.WaveformPlayCount))
                {
                    leftOut[i..count].Clear();
                    rightOut[i..count].Clear();
                    FileStartOffsets = starts?.ToArray();
                    return i;
                }
                if (!config.LoopPlaybackWav) _wavPass += wraps;
                _wavPosition %= srcLen;
                atFileStart = true;
            }

            if (atFileStart) (starts ??= []).Add(i);
            double sampleL, sampleR;
            if (sameRate)
            {
                int idx = Math.Clamp((int)_wavPosition, 0, srcLen - 1);
                sampleL = wavLeft[idx];
                sampleR = wavRight[idx];
            }
            else
            {
                sampleL = SampleCubicHermite(wavLeft, _wavPosition, config.LoopPlaybackWav || _wavPass < config.WaveformPlayCount);
                sampleR = SampleCubicHermite(wavRight, _wavPosition, config.LoopPlaybackWav || _wavPass < config.WaveformPlayCount);
            }

            leftOut[i] = config.Channel1Enabled ? Math.Clamp(sampleL * amp1, -1.0, 1.0) : 0.0;
            rightOut[i] = config.Channel2Enabled ? Math.Clamp(sampleR * amp2 * ch2Sign, -1.0, 1.0) : 0.0;
            _wavPosition += step;
        }
        FileStartOffsets = starts?.ToArray();
        return count;
    }

    /// <summary>4 点 Catmull-Rom 三次 Hermite 插值重采样（保持频率、相位与时长精确，用于异速 WAV 播放与异速 Chirp 输出）。</summary>
    public static double[] ResampleCubicHermite(ReadOnlySpan<double> input, int sourceRate, int targetRate)
    {
        if (input.Length == 0 || sourceRate <= 0 || targetRate <= 0) return Array.Empty<double>();
        if (sourceRate == targetRate) return input.ToArray();

        // 目标长度按两种采样率的比例改变，使音频时长保持近似相同；对每个目标时刻反查源采样坐标。
        int outLen = Math.Max(1, (int)Math.Round(input.Length * (double)targetRate / sourceRate));
        var output = new double[outLen];
        double step = (double)sourceRate / targetRate;
        double pos = 0.0;

        for (int i = 0; i < outLen; i++)
        {
            output[i] = SampleCubicHermite(input, pos, loop: false);
            pos += step;
        }
        return output;
    }

    // 4 点 Catmull-Rom 样条插值：在区间 [i1, i1 + 1] 上构造三次多项式 p(t) = c3·t³ + c2·t² + c1·t + c0，
    // 令 p(0)=y1, p(1)=y2，端点斜率 p'(0)=(y2-y0)/2, p'(1)=(y3-y1)/2，从而实现 C¹ 连续平滑插值。
    // 相比线性插值，高频幅频跌落和镜像失真大幅减小；若需要 >120 dB 抗混叠重采样，则应使用 ApxSampleRateConverter。
    private static double SampleCubicHermite(ReadOnlySpan<double> data, double pos, bool loop)
    {
        int len = data.Length;
        int i1 = (int)Math.Floor(pos);
        double frac = pos - i1;

        // 文件循环时两侧取样可越过首尾接缝，不循环时重复端点，避免在 Hermite 插值所需的邻点上越界。
        int WrapIdx(int idx)
        {
            if (loop) return ((idx % len) + len) % len;
            return Math.Clamp(idx, 0, len - 1);
        }

        // 用中心两点确定区间端值，左右邻点估计端点斜率。四个样本即可在小数位置平滑插值；文件边界由前面的回绕或夹取规则处理。
        double y0 = data[WrapIdx(i1 - 1)];
        double y1 = data[WrapIdx(i1)];
        double y2 = data[WrapIdx(i1 + 1)];
        double y3 = data[WrapIdx(i1 + 2)];

        double c0 = y1;
        double c1 = 0.5 * (y2 - y0);
        double c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
        double c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
        return ((c3 * frac + c2) * frac + c1) * frac + c0;
    }

    /// <summary>重置所有振荡器相位、噪声滤波器与 WAV 播放游标。</summary>
    public void Reset()
    {
        AsioSine?.Reset();
        AsioPatterns?.Reset();
        // 重置振荡相位、粉红噪声递推和 WAV/短音起播标识。随机数生成器及节目噪声块仍属于当前对象，并未重新播种。
        ResetPattern(GeneratorWaveform.Sine);
        _phasePrimary = 0.0;
        _phaseSecondary = 0.0;
        Array.Copy(MultitoneInitialPhases, _multitonePhases, MultitoneInitialPhases.Length);
        _b0 = _b1 = _b2 = _b3 = _b4 = _b5 = _b6 = 0.0;
        _wavPosition = 0.0;
        _wavActive = _burstActive = false;
    }

    // 相位卷绕到 [0, 2π)：避免长时间连续播放后 _phasePrimary 数值变得很大导致浮点尾数精度退化（频偏/抖动）。
    // 已有相位小于 2π 且每采样增量也小于 2π 时，一次减圈即可维持相位范围。
    private static double WrapPhase(double phase) => phase >= 2.0 * Math.PI ? phase - 2.0 * Math.PI : phase;

    // Schroeder 最小峰值因数相位公式：φ_k = -π · k(k - 1) / M（k = 0..M-1）。
    // 若 M 个等幅正弦全部从 0 相位起振，t=0 处峰值高达 M 倍，被迫把每个音压低 20·log10(M) dB；
    // 采用二次递增的 Schroeder 相位后，各频点波峰错开，整体峰值因数接近单正弦，可显著提升多音信噪比。
    private static double[] BuildSchroederPhases(int count)
    {
        // 给多音分配不同的初始相位，以减少所有频率同时相长的机会。改变这些相位会改变瞬时峰值，即使各音幅值相同。
        var phases = new double[count];
        for (int k = 0; k < count; k++)
            phases[k] = -Math.PI * k * (k - 1) / count;
        return phases;
    }

    // 标度换算工具（全书统一满幅 FS 约定）：
    //   - DbfsToLinearPeak：L_dBFS -> 线性峰值 A = 10^(L/20)，0 dBFS 对应 1.0，-6.02 dBFS 对应 0.5。
    //   - LinearToDbfs：线性峰值 A -> 20·log10(A)，下限截断在 -180 dBFS（避免 log10(0) = -∞）。
    //   - 易混淆点：若手里是正弦的有效值 RMS（0 dBFS 正弦 RMS = 1/√2），转 dBFS 必须先乘 √2，即 20·log10(√2 · RMS)。
    // 输入是幅度相对数字满幅的 dBFS，例如 −6.02 dBFS 约为半幅，输出为线性峰值比例。
    public static double DbfsToLinearPeak(double dbfs) => Math.Pow(10.0, dbfs / 20.0);
    // 线性幅度用 20log10 转成 dBFS，低于可显示范围时取 −180 dBFS。
    public static double LinearToDbfs(double linear) => linear > 1e-9 ? 20.0 * Math.Log10(linear) : -180.0;
}

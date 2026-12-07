// ============================================================================
// 《模块导读》FastSweepGenerator.cs —— 阶梯微步快速扫频（Fast Sweep）排程与波形发生器
// ============================================================================
// 【在内核中的定位】
// - 上游：BenchFastSweep.Plan / StereoSweepDrive.Generate 将用户频点表与停留参数组装成
//   FastSweepSettings 后交由本模块生成激励，并在采集端调用 AcquisitionSlices 切出各点窗口。
// - 下游：DAC 播放激励波形，以及 BenchFastSweep.Analyze 对录音切片做锁相增益/相位与
//   SequenceToneMeasurement 失真（THD / THD+N / 各次谐波）分析。
// - 解决的核心问题：为什么有了连续指数扫频（Log Chirp）还需要 Fast Sweep？
//   * 连续 Log Chirp 虽能通过 Farina 反卷积秒出频响与各次谐波（THD），但它把宽带噪声
//     分散到了整条脉冲响应里，无法按标准单音陷波定义直接测出 **THD+N**，也无法在每个
//     指定离散频点上停留让窄带电路进入稳态；
//   * 传统步进扫频（Stepped Sweep）虽能逐点稳态测 THD+N，但每点都要等软件指令往返与
//     硬件判稳，扫 100 个点动辄几十秒；
//   * **Fast Sweep（阶梯微步快速扫频）**折中了两者：把所有频点预先拼成一段连续无缝的
//     一次性播放波形，每个频点依次包含「平滑过渡段 transition -> 丢弃稳态建立段 discard
//     -> 恒频测量段 measure」。一次播放几秒钟完成，事后按同一份时间表把录音切成一段段
//     纯单音切片，既快又能用单音稳态算法直接测出 THD+N！
//
// 【直观类比 -> 数学模型】
// 把 Fast Sweep 想象成一位手指极其精准的小提琴手：琴弓不断开（相位连续，杜绝爆音），
// 在每个音符间用极短的指数滑音（transition）平滑滑到下一个音高，停住等琴身共鸣稳定
// （discard），再保持绝对恒定的音高拉出测量段（measure）。
// 1. 时长排程（Schedule）：
//    每个频点 f_i 的三段最低时长由“绝对秒数”与“周期数 / f_i”取较大值决定：
//        T_seg(f_i) = max(T_min_sec, N_cycles / f_i)
//    因此低频自动获得更长停留时间（装下足够周期），高频受最短毫秒数保护。若用户指定了
//    更大的总时长 DurationSeconds，则把多余时间严格按各点周期权重 1/f_i 分配给所有频点。
// 2. 无缝相位积分（Emit）：
//    相邻频点 f_{i-1} -> f_i 间按指数规律滑频 f(t) = f_{i-1}·(f_i/f_{i-1})^{t/T}，其精确
//    累积相位为积分 φ(t) = 2π∫_0^t f(τ)dτ = [2π·f_{i-1}·T / ln(f_i/f_{i-1})]·((f_i/f_{i-1})^{t/T} - 1)。
//    每段结束把终相位叠加到全局 phase 交给下一段，彻底消除接缝处的相位跳变与宽带喀哒声。
// 3. 采集切片同步（AcquisitionSlices）：
//    发生端与采集端共享同一套 Schedule 算法，并用小数样本累加器（TakeSamples）避免逐段
//    取整带来的累积漂移；测失真时还额外满足 Hann 窗与陷波器距 DC 和奈奎斯特各 >= 10 bin
//    的分辨率约束。
//
// 【推荐阅读顺序】
// 先看数据契约（FastSweepSettings / FastSweepSlice），再看核心排程 Schedule -> 波形合成
// Generate（含 Emit 与余弦平滑包络 Amplitude）-> 采集切窗 AcquisitionSlices（含 TakeSamples）。
// ============================================================================
// 学习工具的发生端和采集端要同意每个频点何时开始。Generate 返回激励和生成段，AcquisitionSlices 依同一份时间计划确定录音中的测量窗口，两种边界各有用途。
namespace ApxRemix.Core.Dsp;

/// <summary>
/// Fast Sweep 排程参数契约。
/// <paramref name="SampleRate"/> 单位 Hz；<paramref name="FrequenciesHz"/> 单位 Hz（须小于 Fs/2）；
/// <paramref name="Amplitudes"/> 为各频点线性峰值幅度（0 dBFS = 1.0）；
/// 三段约束同时接受周期数（Cycles）与秒数（Seconds），排程时逐点取两者较大值。
/// </summary>
public sealed record FastSweepSettings(int SampleRate, double[] FrequenciesHz, double[] Amplitudes,
    double DurationSeconds, double TransitionCycles, double DiscardCycles, double MeasurementCycles,
    double TransitionSeconds, double DiscardSeconds, double MeasurementSeconds);

/// <summary>
/// 单个频点的样本切片范围（<paramref name="Start"/> 与 <paramref name="Count"/> 均以采样点计）。
/// 在 <c>Generate</c> 中表示含丢弃段在内的整段恒频区间（starts at the discard section and ends after measurement）；
/// 在 <c>AcquisitionSlices</c> 中表示最终用于读数的稳态测量窗口。
/// </summary>
public sealed record FastSweepSlice(double FrequencyHz, int Start, int Count);

/// <summary>Fast Sweep 生成结果：完整时域激励波形（线性 FS）及各频点的生成切片索引。</summary>
public sealed record FastSweepExcitation(double[] Samples, FastSweepSlice[] Slices);

/// <summary>Independent implementation of the APx500 managed FastSweep.Generate section scheduler.</summary>
public static class FastSweepGenerator
{
    // 核心时间排程器：计算每个频点的 transition / discard / measure 秒数，以及总时长与反向扫频尾周期。
    // 发生端（Generate）与采集端（AcquisitionSlices）必须调用同一个 Schedule，以保证时间网格分毫不差。
    private static (double[] transition, double[] discard, double[] measure, double duration, double endingCycle)
        Schedule(FastSweepSettings settings)
    {
        var frequencies = settings.FrequenciesHz;
        var amplitudes = settings.Amplitudes;
        int fs = settings.SampleRate;
        // 每个频点既要有有效频率（0 < f < Fs/2）又要有非负线性幅度，三段时间与周期约束必须非负有限。
        if (fs <= 0 || frequencies is not { Length: >= 2 } || amplitudes?.Length != frequencies.Length ||
            frequencies.Any(f => !double.IsFinite(f) || f <= 0 || f >= fs * 0.5) ||
            amplitudes.Any(a => !double.IsFinite(a) || a < 0))
            throw new ArgumentException("Each frequency requires a nonnegative amplitude and must be below Nyquist.");
        double[] times = [settings.DurationSeconds, settings.TransitionCycles, settings.DiscardCycles,
            settings.MeasurementCycles, settings.TransitionSeconds, settings.DiscardSeconds, settings.MeasurementSeconds];
        if (times.Any(t => !double.IsFinite(t) || t < 0))
            throw new ArgumentException("Durations and cycle counts must be finite and nonnegative.");

        var transition = new double[frequencies.Length];
        var discard = new double[frequencies.Length];
        var measure = new double[frequencies.Length];
        // 每个音依次经历：切换滑频（transition）-> 丢弃暂态（discard）-> 正式稳态测量（measure）。
        // 周期数除以该点频率 f 得到秒数（N_cycles / f），因此同样的周期要求会让低频自动获得更长的绝对时间。
        double minimum = 0, periodSum = 0;
        for (int i = 0; i < frequencies.Length; i++)
        {
            double f = frequencies[i];
            transition[i] = Math.Max(settings.TransitionSeconds, settings.TransitionCycles / f);
            discard[i] = Math.Max(settings.DiscardSeconds, settings.DiscardCycles / f);
            // 举例：若要求至少 10 个周期且至少 10 ms，250 Hz 需要 40 ms（周期主导），
            // 而 2 kHz 虽然 5 ms 就满 10 周期，仍须留够 10 ms（毫秒下限主导）。
            measure[i] = Math.Max(settings.MeasurementSeconds, settings.MeasurementCycles / f);
            minimum += measure[i] + transition[i] + discard[i];
            periodSum += 1 / f;
        }
        // 高频向低频倒扫时，末端频率最低、单周期最长；在末尾补 1 个末频周期供淡出收尾，避免骤停爆音。
        double endingCycle = frequencies[0] > frequencies[^1] && transition[0] > 0 ? 1 / frequencies[^1] : 0;
        minimum += endingCycle;
        double duration = minimum;

        // 【余量时间按周期权重分配】
        // 当用户指定的目标总时长 DurationSeconds 大于各点最低需求之和 minimum 时，
        // 不能只在波形末尾填静音（那样会浪费信噪比或破坏切片对齐），而是把富余时间按 1/f_i 分配：
        // 每个频点均匀多得 cycles = (Duration - minimum) / Σ(1/f_i) 个额外周期，
        // 再按配置中的 transition/discard/measure 周期比例拆入三段。
        if (settings.DurationSeconds > minimum)
        {
            if (settings.MeasurementCycles == 0)
                throw new ArgumentException("Distributing extra time requires positive measurement cycles.");
            double cycles = (settings.DurationSeconds - minimum) / periodSum;
            double d = settings.DiscardCycles / settings.MeasurementCycles;
            double t = settings.TransitionCycles / settings.MeasurementCycles;
            duration = 0;
            for (int i = 0; i < frequencies.Length; i++)
            {
                double extra = cycles / frequencies[i];
                measure[i] += extra * (1 - d - t);
                transition[i] += extra * t;
                discard[i] += extra * d;
                duration += measure[i] + transition[i] + discard[i];
            }
            duration += endingCycle;
        }
        if (measure.Any(t => t * fs < 1) || duration * fs >= Array.MaxLength)
            throw new ArgumentException("The sweep must have a measurable interval at each frequency and fit in memory.");

        return (transition, discard, measure, duration, endingCycle);
    }

    // 仅返回共享时间表的总秒数。用于规划阶段校验是否超出 15 秒上限，保证校验时长与实际生成逐点一致。
    public static double Duration(FastSweepSettings settings) => Schedule(settings).duration;

    /// <summary>
    /// 生成整段连续无缝的 Fast Sweep 激励波形（线性峰值标度）及各频点的恒频切片位置。
    /// </summary>
    public static FastSweepExcitation Generate(FastSweepSettings settings)
    {
        var (transition, discard, measure, duration, endingCycle) = Schedule(settings);
        var frequencies = settings.FrequenciesHz;
        var amplitudes = settings.Amplitudes;
        int fs = settings.SampleRate;
        var signal = new double[(int)(duration * fs + 0.5)];
        var slices = new FastSweepSlice[frequencies.Length];
        // startSeconds：当前段理论起点（s）；phase：累积至当前段起点的连续相位（rad）；cursor：已写入样本索引
        double startSeconds = 0, phase = 0, samplePeriod = 1.0 / fs;
        int cursor = 0;
        void Emit(double seconds, double fromHz, double toHz, double fromAmp, double toAmp)
        {
            if (seconds == 0) return;
            // 用 (cursor * Δt - startSeconds) 补偿上一段离散取整残留的亚采样相位差，防止整段扫频越走越偏
            int count = Math.Clamp((int)((seconds - (cursor * samplePeriod - startSeconds)) * fs), 0, signal.Length - cursor);
            // 切换段的瞬时频率按指数规律平滑过渡 f(t) = fromHz · (toHz/fromHz)^(t/T)。
            // 相位必须由瞬时角频率积分 φ(t) = 2π∫f(t)dt 求得；当两端频率相同（恒频段）时
            // ratio == 1，直接退化为 2π·fromHz·t 以绕开 ln(1) = 0 除零奇点。
            double ratio = toHz / fromHz;
            double coefficient = ratio == 1 ? 0 : 2 * Math.PI * fromHz * seconds / Math.Log(ratio);
            // 【初学者易错点】绝对不能写成 sin(2π · f(t) · t)！因为对 t 求导会产生额外的 2π·t·f'(t) 项，
            // 使实际频率偏离目标曲线。唯有积分 φ(t) 才满足 dφ/dt = 2π·f(t)；段尾把 SectionPhase(seconds)
            // 累加到外层 phase，接缝处相位与频率的一阶导数才完全连续。
            double SectionPhase(double t) => ratio == 1 ? 2 * Math.PI * t * fromHz :
                coefficient * (Math.Pow(ratio, t / seconds) - 1);
            for (int j = 0; j < count; j++)
            {
                double t = (cursor + j) * samplePeriod - startSeconds;
                signal[cursor + j] = Math.Sin(phase + SectionPhase(t)) * Amplitude(fromAmp, toAmp, j, count);
            }
            cursor += count;
            startSeconds += seconds;
            phase += SectionPhase(seconds);
        }

        // 首频点前用 transition[0]/2 从 0 平滑淡入，相邻频点间用 transition[i] 指数滑频，
        // 随后进入恒频 discard + measure 段。Generate 返回的 slices 覆盖整段恒频区（discard + measure）；
        // 采集分析端会另行调用 AcquisitionSlices 跳过 discard 段、精准切出稳态读数窗口。
        for (int i = 0; i < frequencies.Length; i++)
        {
            double f = frequencies[i], amp = amplitudes[i];
            if (i == 0) Emit(transition[0] / 2, f, f, 0, amp);
            else Emit(transition[i], frequencies[i - 1], f, amplitudes[i - 1], amp);
            int start = cursor;
            Emit(discard[i], f, f, amp, amp);
            Emit(measure[i], f, f, amp, amp);
            slices[i] = new(f, start, cursor - start);
        }
        // 末频点结束后用 transition[0]/2 (+ 倒扫时的 1 周期) 平滑淡出至 0
        Emit(transition[0] / 2 + endingCycle, frequencies[^1], frequencies[^1], amplitudes[^1], 0);
        return new(signal, slices);
    }

    /// <summary>Acquisition-clock windows. Point origins, when supplied, are absolute discard-start
    /// sample indices including the measured channel delay. A fixed-delay plan assumes synchronous clocks.</summary>
    // 【为什么 AcquisitionSlices 独立接受 acquisitionRate 与 distortion 开关？】
    // 1. 发生与采集时钟采样率可能不同（如 48 kHz 发、96 kHz 采），因此窗口位置必须按采集采样率换算；
    // 2. 测线性幅频/相位（distortion = false）时，直接取整个 measure 段即可；
    // 3. 测失真 THD/THD+N（distortion = true）时，基波频谱泄漏与陷波滤波器过渡带对窗长要求更苛刻，
    //    必须按“距 DC 与奈奎斯特均 >= 10 个 FFT bin”的约束精选窗口，并锚定在恒频段靠近末尾（95%）处，
    //    最大化留给被测件的暂态衰减时间。
    public static FastSweepSlice[] AcquisitionSlices(FastSweepSettings settings, int acquisitionRate,
        int recordingLength, int channelDelay, bool distortion, int[]? pointOrigins = null)
    {
        var (transition, discard, measure, duration, _) = Schedule(settings);
        var frequencies = settings.FrequenciesHz;
        // 用采集率换算样本计数。注意：本方法仅将返回起点钳制在录音边界内，调用方仍须核对 start + count <= recordingLength。
        if (acquisitionRate <= 0 || recordingLength < 7 || duration * acquisitionRate >= Array.MaxLength ||
            frequencies.Any(f => f >= acquisitionRate * 0.5) ||
            (pointOrigins != null && pointOrigins.Length != frequencies.Length))
            throw new ArgumentException("Invalid acquisition rate, recording length or point alignment.");
        var result = new FastSweepSlice[frequencies.Length];
        // elapsedFraction / lengthFraction：误差扩散式小数样本累加器，消除逐段取整的累积时间漂移
        double elapsedFraction = 0, lengthFraction = 0;
        int cursor = 0;
        for (int i = 0; i < result.Length; i++)
        {
            double ramp = i == 0 ? transition[i] / 2 : transition[i];
            double hz = frequencies[i];
            // 稳态窗起点 = 当前游标 + 通道延迟(samples) + ceil((滑频过渡 + 丢弃段) * Fs_acq)。
            // 例：录音相对参考晚到 channelDelay = +137 点，窗口同步向右平移 137 点对准该频点稳态段。
            long start = (long)cursor + channelDelay + (int)Math.Ceiling((ramp + discard[i]) * acquisitionRate);
            cursor += TakeSamples(ramp * acquisitionRate, ref elapsedFraction);
            int count;
            // 失真测量对非整周期截断与基波旁瓣泄漏高度敏感，此处按 APx500 口径另算专用失真窗长与位置
            if (distortion)
            {
                double cycles = acquisitionRate / hz;
                // Hann width and the allowable notch Q require ten bins on either side.
                // 【10-bin 频谱分辨率约束推导】
                // 窗长为 N 点时频率分辨率 Δf = Fs/N。要求基频 f 距直流（0 Hz）和奈奎斯特（Fs/2）
                // 各自至少相隔 10 个频格（给 Hann 窗主瓣和基波陷波器留足安全距离）：
                //   f / Δf >= 10          =>  N >= 10 · Fs / f = 10 · cycles
                //   (Fs/2 - f) / Δf >= 10 =>  N >= 10 / (0.5 - f / Fs)
                // 靠近极低频或极高频时都需要更长的窗口；实际长度受限于本点可用的稳态样本数 available。
                double resolution = Math.Max(10 * cycles, 10 / (0.5 - hz / acquisitionRate));
                int available = (int)(measure[i] * acquisitionRate + 0.5);
                double baseCount = Math.Min(available, Math.Floor(resolution + 0.5));
                // 若前面总时长余量拉长了 measure[i]，则失真窗也按相同倍率等比扩大以进一步压低本底噪声
                double initialSeconds = Math.Max(settings.MeasurementSeconds, settings.MeasurementCycles / hz);
                count = checked((int)(baseCount * Math.Max(1, measure[i] / initialSeconds)));
                // 若外部提供了逐点实测起点 pointOrigins（可兼容非同步时钟漂移），则以其作为丢弃段起点；
                // 否则使用同步时钟计划游标 + 整通道常数延时 channelDelay。
                long origin = pointOrigins == null ? (long)cursor + channelDelay : pointOrigins[i];
                // 确定长度 count 后，将窗口右端锚定在恒频段 (discard + measure) 的 95% 处，向左回推 count 点得起点。
                // 右对齐 95% 的用意：尽可能把前半段留作暂态衰减缓冲，同时远离 100% 末尾即将开始的下一段滑频。
                start = origin + (int)(acquisitionRate * (discard[i] + measure[i]) * 0.95) - count;
            }
            else
            {
                count = TakeSamples(measure[i] * acquisitionRate, ref lengthFraction);
            }
            cursor += TakeSamples((discard[i] + measure[i]) * acquisitionRate, ref elapsedFraction);
            result[i] = new(hz, (int)Math.Clamp(start, 0, recordingLength - 7), count);
        }
        return result;
    }

    // 【小数样本进位累加器（防止累积取整漂移）】
    // 每一段的理论时长乘以 Fs 通常不是整数。若每段都简单截断（如连续 3 段各 2.4 点全取 2 点），
    // 扫完几百个频点会累积上百样本的时间滞后！把小数余量 fraction 累加到下一段、满 1 进位，
    // 就能保证数百个频点之后总游标与理论时间轴的误差始终 < 1 个采样点。
    private static int TakeSamples(double exact, ref double fraction)
    {
        int whole = (int)exact;
        // 例如连续三段各占 2.4 点：第 1 段给 2（余 0.4），第 2 段给 2（余 0.8），第 3 段给 3（余 0.2）。
        fraction += exact - whole;
        int carry = (int)fraction;
        fraction -= carry;
        return whole + carry;
    }

    // 余弦平方形幅度平滑过渡函数：起点斜率与终点斜率均为 0，大幅抑制幅度切换瞬间的频谱溅射。
    private static double Amplitude(double from, double to, int index, int count)
    {
        if (from == to) return from;
        // window 在 index = 0 时为 1.0，在 index = count 时平滑降为 0.0
        double window = (1 + Math.Cos(Math.PI / count * index)) / 2;
        // 升幅时按 1 - window² 缓升；降幅时在平方根域按余弦过渡后再平方，两条曲线严格满足端值 from -> to。
        if (from < to) return to - (to - from) * window * window;
        double floor = Math.Sqrt(to / from);
        double envelope = floor + (1 - floor) * window;
        return from * envelope * envelope;
    }
}

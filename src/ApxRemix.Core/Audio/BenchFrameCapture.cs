// ============================================================================
// 《模块导读》BenchFrameCapture.cs — 按触发条件截取定长连续样本帧的采集器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类是“从连续音频流中精准切出一帧固定长度 N 样本”的专用抓拍器。
//    上游由 Bench FFT、Sequence 单音/失真分析、步进扫频（Stepped Sweep）与示波器触发
//    采集调用；下游临时订阅 AudioEngineManager.AudioBlockCaptured，凑齐目标样本数 count
//    后立刻退订并交付 AudioCaptureSnapshot。
// 2. 直观类比与数据契约：
//    可以把它想象成数字存储示波器的“单次边沿触发抓拍（Single Trigger）”功能：
//    虽然 AudioEngineManager 内部有个一直在滚屏的环形缓冲，但要做高精度 FFT（频率分辨率
//    Δf = Fs / N）或相干同步采集时，需要捕获一段“从指定触发边沿/延迟点开始、严格连续且
//    不会被后续数据覆盖”的完整双声道记录 left[0..count-1]、right[0..count-1]。
//    此外，本类还支持：
//      - 预触发上下文（preTriggerSamples）：保留正向过零边沿之前的若干采样点；
//      - 早期匹配探针（matchProbe）：刚采满前 min(8192, count) 点就提前交付试算，加快序列筛选。
// 3. 推荐阅读顺序：
//    先看构造函数（长度与预触发合法性）→ 再看 ReadAsync 底部（先订阅、再 onArmed、再分两阶段
//    等待触发与采满）→ 再看 CopyBlock（触发后跳过延迟、双声道拷贝、参考一致性校验）
//    → 最后看 FindEdge 与 FindEdgeWithHistory（跨块边沿检测与预触发环形历史展开）。
// ============================================================================
using ApxRemix.Core.Models;
using ApxRemix.Core.Dsp;

namespace ApxRemix.Core.Audio;

// 按触发条件取得一段固定长度的连续记录，用于 Bench FFT。显示环形缓冲独立滚动，记录一旦完成就能交给分析器反复读取。
public sealed class BenchFrameCapture
{
    // 目标采集缓冲：分别保存最终交付的左、右声道线性满幅样本（长度均为 count）。
    private readonly double[] left, right;
    // 预触发样本数：仅正向过零触发可用，表示最终数组开头要保留边沿之前的多少个历史样本。
    private readonly int preTriggerSamples;
    // 可选的逐样本同步参考缓冲（惰性分配，只有输入块确实携带同步参考时才创建）。
    private double[]? referenceBuffer;

    public BenchFrameCapture(int count) : this(count, 0) { }

    public BenchFrameCapture(int count, int preTriggerSamples)
    {
        // count 是每通道所需总样本数 N。预触发上下文只能占其中一部分（0 <= preTriggerSamples < count），
        // 至少留出 1 个位置给触发边沿样本本身及其后的数据。
        // 上限 8 * 1,248,000（≈ 9.98M 点/通道）防止极端 FFT 平均配置一次性耗尽内存。
        if (count <= 0) throw new ArgumentOutOfRangeException(nameof(count));
        if (preTriggerSamples < 0 || preTriggerSamples >= count) throw new ArgumentOutOfRangeException(nameof(preTriggerSamples));
        if (count > 8 * 1248000) throw new InvalidOperationException(
            $"This measurement needs {count:N0} samples per channel. The in-memory acquisition limit is {8 * 1248000:N0}; reduce the averages or FFT length.");
        left = new double[count];
        right = new double[count];
        this.preTriggerSamples = preTriggerSamples;
    }

    // 【数组所有权与生命周期说明】
    // 返回的 AudioCaptureSnapshot 直接持有本实例内部的 left/right 数组（零额外拷贝），
    // 因此同一个 BenchFrameCapture 实例仅在上一候选帧被上层判定丢弃时才可复用。
    // 本次采集只在等待期间短暂订阅音频块事件，使主显示环形缓冲始终保持轻巧。
    public async Task<AudioCaptureSnapshot> ReadAsync(AudioEngineManager engine,
        FftTriggerMode mode, double threshold, InputChannelSelection channel, int delaySamples,
        TimeSpan triggerTimeout, CancellationToken token, TaskCompletionSource<AudioCaptureSnapshot>? matchProbe = null,
        GeneratorWaveform generator = GeneratorWaveform.Sine, Action? onArmed = null, bool captureMappedChannels = false)
    {
        int count = left.Length;
        token.ThrowIfCancellationRequested();
        // 【两种触发延迟语义辨析】
        // 1) 正向过零模式（PositiveZeroCrossing）支持预触发上下文，且把正的 delaySamples 解释为
        //    beforeEdge（推迟多少个样本之后才开始搜索过零边沿，常用于先跳过发生器起振瞬态）；
        // 2) 其他触发模式（上升/下降电平、发生器同步等）则先捕获边沿，命中后再跳过 delay 个样本才开始录数。
        if (preTriggerSamples != 0 && mode != FftTriggerMode.PositiveZeroCrossing)
            throw new ArgumentException("Pre-trigger context is supported for positive zero crossing.", nameof(mode));
        int rate = engine.ActualSampleRate;
        int delay = Math.Max(0, delaySamples);
        int beforeEdge = mode == FftTriggerMode.PositiveZeroCrossing ? delay : 0;
        if (beforeEdge > 0)
        {
            // 等待推迟窗口与预热预触发历史都需要消耗真实时间，因此把对应时长（样本数 / Fs）补进触发超时预算。
            triggerTimeout += TimeSpan.FromSeconds((double)beforeEdge / rate);
            delay = 0;
        }
        triggerTimeout += TimeSpan.FromSeconds((double)preTriggerSamples / rate);
        // 预触发环形历史缓冲：仅保留最近 preTriggerSamples 个双声道样本（例如 48 kHz 下 480 点对应 10 ms）。
        var historyLeft = preTriggerSamples > 0 ? new double[preTriggerSamples] : null;
        var historyRight = preTriggerSamples > 0 ? new double[preTriggerSamples] : null;
        double[][]? extraHistory = null;
        int historyCount = 0, historyCursor = 0;
        // gate 锁同步保护音频回调线程与超时/取消退订路径；closed 一旦置 true，后续在途回调绝不再写入缓冲。
        var gate = new object();
        bool closed = false;
        double[]? reference = null;
        double[][]? channels = null;
        int channelCount = 0;
        // The active map normally supplies the buffer size before the real-time callback starts copying.
        if (captureMappedChannels)
            AllocateMappedChannels(engine.ActiveInputChannelCount);
        int written = 0;
        // 【跨块边沿检测状态】
        // previous 跨音频块持久化上一时刻的真实样本值（初值 NaN 表示尚未见过第一个样本）。
        // 即使过零边沿恰好落在“上一块最后一个点 < 0、下一块第一个点 >= 0”的边界上，也能被准确捕获。
        double previous = double.NaN;
        bool started = false, stereo = true;
        // RunContinuationsAsynchronously 至关重要：防止 Task 的 await 后续代码同步跑在音频回调线程上阻塞采集。
        var triggered = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var complete = new TaskCompletionSource<AudioCaptureSnapshot>(TaskCreationOptions.RunContinuationsAsynchronously);

        void AllocateMappedChannels(int channelTotal)
        {
            if (channelTotal <= 2) { channels = null; extraHistory = null; return; }
            channels = new double[channelTotal][];
            channels[0] = left;
            channels[1] = right;
            for (int ch = 2; ch < channelTotal; ch++) channels[ch] = new double[count];
            if (preTriggerSamples > 0)
                extraHistory = Enumerable.Range(2, channelTotal - 2).Select(_ => new double[preTriggerSamples]).ToArray();
        }

        bool MappedLayoutMatches(StereoAudioBlock block, int blockLength)
        {
            if (block.ChannelCount != channelCount) return false;
            for (int ch = 2; ch < channelCount; ch++)
                if (block.Channels![ch].Length < blockLength) return false;
            return true;
        }

        void Receive(StereoAudioBlock block)
        {
            // 关闭和写入使用同一把锁。取消订阅时已开始派发的回调仍可能到达，通过关闭标志和锁保证其不会写已结束的记录。
            lock (gate)
                if (!closed) CopyBlock(block);
        }

        // 带预触发历史的正向过零搜索：
        // 阶段 1：先填满 preTriggerSamples 个历史样本（预热）；
        // 阶段 2：若设置了 beforeEdge，继续推进历史但暂不判边沿；
        // 阶段 3：逐点检测 previous < 0 && current >= 0；一旦命中，将环形历史从最旧点 historyCursor 展开写入
        //         left/right 的前 preTriggerSamples 位，并返回当前块内触发点下标 i 交给 CopyBlock 紧接续写。
        int FindEdgeWithHistory(StereoAudioBlock block, int size)
        {
            var signal = channel == InputChannelSelection.Channel2 ? block.Right : block.Left;
            stereo &= block.HasIndependentDualChannels;
            // Warm up the pre-trigger buffer before the delay starts. The delay
            // postpones edge search while the history continues to follow the input.
            for (int i = 0; i < size; i++)
            {
                if (historyCount == preTriggerSamples)
                {
                    if (beforeEdge > 0) beforeEdge--;
                    else
                    {
                        double current = signal[i];
                        if (previous < 0 && current >= 0)
                        {
                            // 检测到 previous < 0 且 current >= 0 后，环形缓冲中 historyCursor 恰好指向最旧样本，
                            // 分两段（[historyCursor..末尾] + [0..historyCursor-1]）按时间先后顺序展平到输出开头。
                            // 触发点样本 signal[i] 由后续 CopyBlock 紧跟在 written = preTriggerSamples 之后写入。
                            int wrap = preTriggerSamples - historyCursor;
                            historyLeft!.AsSpan(historyCursor).CopyTo(left);
                            historyRight!.AsSpan(historyCursor).CopyTo(right);
                            historyLeft.AsSpan(0, historyCursor).CopyTo(left.AsSpan(wrap));
                            historyRight.AsSpan(0, historyCursor).CopyTo(right.AsSpan(wrap));
                            if (extraHistory is not null)
                                for (int ch = 2; ch < channelCount; ch++)
                                {
                                    var history = extraHistory[ch - 2];
                                    history.AsSpan(historyCursor).CopyTo(channels![ch]);
                                    history.AsSpan(0, historyCursor).CopyTo(channels[ch].AsSpan(wrap));
                                }
                            written = preTriggerSamples;
                            return i;
                        }
                        previous = current;
                    }
                }
                else historyCount++;
                // 寻找过程中，两路始终以同一指针同步写入历史：哪怕用 Ch1 找过零，Ch2 也能拿到严格同刻的预触发波形。
                historyLeft![historyCursor] = block.Left[i];
                historyRight![historyCursor] = block.Right[i];
                if (extraHistory is not null)
                    for (int ch = 2; ch < channelCount; ch++) extraHistory[ch - 2][historyCursor] = block.Channels![ch][i];
                if (++historyCursor == preTriggerSamples) historyCursor = 0;
            }
            return -1;
        }

        // 无预触发历史的通用边沿搜索：返回当前块内触发起点偏移 offset；未命中返回 -1。
        int FindEdge(StereoAudioBlock block, int size)
        {
            if (preTriggerSamples != 0) return FindEdgeWithHistory(block, size);
            // 触发前等待样本 beforeEdge 可跨多块扣减；耗尽后才从当前块的 offset 位置开始检测边沿。
            int offset = 0;
            if (beforeEdge > 0)
            {
                offset = Math.Min(size, beforeEdge);
                beforeEdge -= offset;
                if (offset == size) return -1;
            }
            // 优先使用引擎已打好的同采样时钟发生器触发标记（支持 Sine / Square / WavPlayback）。
            if (mode == FftTriggerMode.Generator && block.GeneratorTriggerOffsets is {} marks)
            {
                if (generator is not (GeneratorWaveform.Sine or GeneratorWaveform.Square or GeneratorWaveform.WavPlayback) || marks.Length == 0) return -1;
                return marks[0];
            }
            // 缺显式触发标记时，发生器触发模式必须依赖与输入逐样本等长的同步参考 ReferenceLeft；
            // 独立时钟或无参考通道无法精确定位发生器边沿，直接报错终止等待。
            if (mode == FftTriggerMode.Generator && block.ReferenceLeft?.Length != size)
            {
                complete.TrySetException(new InvalidOperationException("This input has no sample-synchronous generator trigger."));
                triggered.TrySetResult();
                return -1;
            }
            // 文件播放发生器从文件首样本标记触发；FreeRun 自由运行无需边沿，直接从当前允许的首点起录。
            if (mode == FftTriggerMode.Generator && generator == GeneratorWaveform.WavPlayback)
                return block.FileStartOffsets is { Length: > 0 } starts ? starts[0] : -1;
            if (mode == FftTriggerMode.FreeRun) return offset;
            if (mode == FftTriggerMode.Generator && generator is not (GeneratorWaveform.Sine or GeneratorWaveform.Square)) return -1;
            var signal = mode == FftTriggerMode.Generator ? block.ReferenceLeft! :
                channel == InputChannelSelection.Channel2 ? block.Right : block.Left;
            for (; offset < size; offset++)
            {
                double current = signal[offset];
                // 边沿由前一采样点、当前采样点和该模式的阈值共同决定。无命中也保留当前值给下一次比较。
                bool hit = AudioMetricsAnalyzer.IsFftTriggerEdge(mode, previous, current, threshold);
                previous = current;
                if (hit) break;
            }
            return offset == size ? -1 : offset;
        }

        void CopyBlock(StereoAudioBlock block)
        {
            if (complete.Task.IsCompleted || token.IsCancellationRequested) return;
            int size = Math.Min(block.Left.Length, block.Right.Length);
            if (size == 0) return;
            // 安全守卫：采样率 Fs 在采集中途改变会破坏时间轴与频率分辨率 Δf = Fs / N；
            // 选择 Ch2 作为输入边沿触发源时，也要求物理上确实存在独立的第二通道。
            if (rate != block.SampleRate || (mode is not (FftTriggerMode.FreeRun or FftTriggerMode.Generator) && channel == InputChannelSelection.Channel2 && !block.HasIndependentDualChannels))
            {
                complete.TrySetException(new InvalidOperationException("The sample rate changed or the selected trigger channel is unavailable."));
                triggered.TrySetResult();
                return;
            }
            if (captureMappedChannels)
            {
                if (channelCount == 0)
                {
                    channelCount = block.ChannelCount;
                    if ((channels?.Length ?? 0) != channelCount) AllocateMappedChannels(channelCount);
                }
                if (!MappedLayoutMatches(block, size))
                {
                    complete.TrySetException(new InvalidOperationException("The input channel layout changed during acquisition."));
                    triggered.TrySetResult();
                    return;
                }
            }
            int offset = 0;
            if (!started)
            {
                offset = FindEdge(block, size);
                if (offset < 0) return;
                started = true;
                triggered.TrySetResult();
            }
            // 触发后的延迟跳过量 delay 逐块扣减，扣完后才按剩余需求 count - written 截取，双声道严格同偏移同长度。
            int skip = Math.Min(delay, size - offset);
            offset += skip;
            delay -= skip;
            int take = Math.Min(count - written, size - offset);
            if (take == 0) return;
            if (channels is not null)
                for (int ch = 2; ch < channelCount; ch++)
                    block.Channels![ch].AsSpan(offset, take).CopyTo(channels[ch].AsSpan(written));
            // 【同步参考全段一致性原则】
            // 仅当首段就存在有效 ReferenceLeft 时才启用参考累积；后续任意一块缺少参考，立即整段废弃（置 null），
            // 防止拼出“前半段真参考 + 后半段默认零”的失真对照波形误导 FRF 或相位计算。
            if (written == 0 && block.ReferenceLeft?.Length >= size) reference = referenceBuffer ??= new double[count];
            if (block.ReferenceLeft?.Length < size || block.ReferenceLeft == null) reference = null;
            else if (reference != null) block.ReferenceLeft.AsSpan(offset, take).CopyTo(reference.AsSpan(written, take));
            block.Left.AsSpan(offset, take).CopyTo(left.AsSpan(written));
            block.Right.AsSpan(offset, take).CopyTo(right.AsSpan(written));
            stereo &= block.HasIndependentDualChannels;
            written += take;
            // 【早期匹配探针 matchProbe 与绝对样本坐标换算】
            // AudioEngineManager 在触发 AudioBlockCaptured 前已把当前块长度 size 累加进 TotalSamplesCaptured，
            // 因此当前块起点的会话绝对样本号是 TotalSamplesCaptured - size，
            // 本次消费到的最末样本绝对坐标即为 end = TotalSamplesCaptured - size + offset + take。
            // 探针在前 min(8192, count) 点凑齐时即刻回传，坐标相应回推至 end - written + probeLength。
            int probeLength = Math.Min(8192, count);
            if (matchProbe != null && !matchProbe.Task.IsCompleted && written >= probeLength)
            {
                long end = engine.TotalSamplesCaptured - size + offset + take;
                var earlyLeft = left[..probeLength];
                var earlyRight = right[..probeLength];
                matchProbe.TrySetResult(new(earlyLeft, earlyRight, reference?[..probeLength],
                    end - written + probeLength, rate, true, stereo)
                {
                    Channels = channels is null ? null : [earlyLeft, earlyRight, .. channels.Skip(2).Select(samples => samples[..probeLength])]
                });
            }
            if (written == count)
                complete.TrySetResult(new(left, right, reference, engine.TotalSamplesCaptured - size + offset + take, rate, true, stereo)
                    { Channels = channels });
        }

        // 分阶段限时等待器：每 150 ms 轮询一次取消令牌与引擎运行态，若声卡拔出或 WAV 提前 EOF，
        // 立刻抛出异常退出，不必傻等到几秒甚至几十秒的超时上限。
        async Task WaitFor(Task phase, TimeSpan limit, string timeoutMessage)
        {
            var timer = System.Diagnostics.Stopwatch.StartNew();
            while (!phase.IsCompleted)
            {
                token.ThrowIfCancellationRequested();
                if (!engine.IsRunning) throw new InvalidOperationException("Audio input stopped before the record was complete.");
                TimeSpan remaining = limit - timer.Elapsed;
                if (remaining <= TimeSpan.Zero) throw new TimeoutException(timeoutMessage);
                var check = TimeSpan.FromMilliseconds(150);
                await Task.WhenAny(phase, Task.Delay(remaining < check ? remaining : check, token)).ConfigureAwait(false);
            }
            await phase.ConfigureAwait(false);
        }

        // 【初学者易踩坑点：先挂订阅，再通知武装】
        // 必须先订阅 engine.AudioBlockCaptured，再调用 onArmed()（例如此时上层才开始下发激励或切频），
        // 否则极短的触发边沿可能在订阅生效前就已经从回调线程溜走，导致必然超时。
        engine.AudioBlockCaptured += Receive;
        try
        {
            // 采集订阅先就绪，再通知可以启动激励。第一阶段等待触发命中，第二阶段按理论时长 2*T + 5s 等待采满整帧。
            onArmed?.Invoke();
            await WaitFor(triggered.Task, triggerTimeout, "Trigger timed out waiting for an input edge.").ConfigureAwait(false);
            double duration = (count + (double)delaySamples) / rate;
            await WaitFor(complete.Task, TimeSpan.FromSeconds(2 * duration + 5), "Input stopped delivering samples.").ConfigureAwait(false);
            return await complete.Task.ConfigureAwait(false);
        }
        finally
        {
            // 先退订事件，再在锁内标记 closed = true，彻底隔绝任何已在派发途中的回调写入。
            engine.AudioBlockCaptured -= Receive;
            lock (gate) closed = true;
        }
    }
}

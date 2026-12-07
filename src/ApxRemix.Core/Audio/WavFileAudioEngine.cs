// ============================================================================
// 《模块导读》WavFileAudioEngine.cs — 离线 WAV 文件流式输入引擎
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    本类实现 IAudioEngine，是“把磁盘上的静态 WAV 录音变成实时音频流”的适配器。
//    上游由 AudioEngineManager 创建（既可单独离线分析，也可由 IndependentAudioRoute 与外部
//    硬件输出配对）；下游通过 InputFilePlan 与 ProjectFileService 解码 WAV 样本并按块切分推送。
// 2. 直观类比与数据契约：
//    好比把一盘录好的母带放进定速放音机，按采样率 Fs（Hz）的节拍切成一块块 StereoAudioBlock
//    送进分析仪。与实时声卡不同，文件流有三大硬性契约：
//      (a) 忠实传递物理声道独立性（单声道文件设 HasIndependentDualChannels = false）；
//      (b) 完整交付最后一个不足整块的真实尾段（不截断、不补零，避免尾段静音拉低 RMS 或制造阶跃频谱）；
//      (c) 非循环播放播完最后一帧后立刻置位 HasReachedEof 并触发 EngineStateChanged，让面板与
//          记录仪立即结算未满一个报告周期的尾段读数。
// 3. 推荐阅读顺序：
//    先看 Start（解析文件计划、预载首文件并确定 Fs）→ 再看 Load（读取双通道与整数 PCM 标记）
//    → 再看 StreamLoop（切片循环、尾段无补零交付、即时 EOF 与墙钟限速）→ 最后看 Stop。
// ============================================================================
// 已有录音通过这个引擎分块送入，仪表仍按连续采样前进。文件提供了确定的采样率、通道数和末尾位置，这使同一段输入可以多次回放和比较。
using System.Diagnostics;
using ApxRemix.Core.Models;
using ApxRemix.Core.Storage;

namespace ApxRemix.Core.Audio;

/// <summary>
/// WAV 文件离线流输入分析引擎。
/// <para>
/// 严格保证：
/// 1. 保留真实物理声道数（单声道 WAV 显式标注 <c>HasIndependentDualChannels = false</c>，阻止误作双通道 FRF）；
/// 2. 关闭循环（单次分析）到达 EOF 前，完整交付最后一个不足整块的真实尾段样本（不丢样、不补零计入），随后同步 EOF 状态；
/// 3. EOF 后可随时调用 <see cref="Start"/> 重新打开文件分析。
/// </para>
/// </summary>
public sealed class WavFileAudioEngine : IAudioEngine
{
    // 单个已解码文件的内存载体：Left/Right 为数字满幅 double[-1,1]，ExactPcm 标记源格式是否为无损整数 PCM。
    private sealed record FileData(double[] Left,double[] Right,int Channels,int? Bits,bool ExactPcm);
    // 当前正在播放文件的原始物理声道数（1 = 单声道，>= 2 = 独立多声道）。
    private int _sourceChannels = 2;
    private CancellationTokenSource? _cts;
    private Task? _workerTask;

    public AudioBackendMode BackendMode => AudioBackendMode.WavFile;
    public bool IsRunning { get; private set; }
    // 仅在非循环播放完整交付最后一个样本后变为 true；再次 Start 时重置为 false。
    public bool HasReachedEof { get; private set; }
    // 有效分析采样率 Fs（Hz），由 InputFilePlan 按文件头或用户指定的固定速率决定。
    public int ActualSampleRate { get; private set; } = 48000;
    public int? InputBitDepth { get; private set; }
    public int OutputSampleRate => ActualSampleRate;
    public bool HasActiveOneShotExcitation => false;
    public int SourceChannelCount => _sourceChannels;
    public string StatusDescription { get; private set; } = "WAV File Input (Idle)";

    public event Action<StereoAudioBlock>? AudioBlockCaptured;
    public event Action<string>? EngineStateChanged;

    /// <inheritdoc />
    public void Start(SignalPathConfig pathConfig, GeneratorConfig initialGenerator)
    {
        Stop();

        // 先验证文件列表并确定分析采样率 Fs（可能是文件自带采样率，也可能是用户覆盖的 FixedFileRate）。
        // 块大小 blockSize（64~4096）只影响单次回调的切片长度，相邻样本时间间隔始终是 Δt = 1 / Fs。
        var plan = InputFilePlan.Open(pathConfig.InputFileList ?? [],pathConfig.InputWavFilePath,pathConfig.FileRateMode,pathConfig.FixedFileRate);
        int firstChan=pathConfig.AudioInputCh1, secondChan=pathConfig.AudioInputCh2;
        var firstFile=Load(plan.Paths[0],firstChan,secondChan);
        InputBitDepth=firstFile.Bits;
        _sourceChannels=firstFile.Channels;
        ActualSampleRate=plan.Rate;
        HasReachedEof = false;
        int blockSize = Math.Clamp(pathConfig.BlockSize, 64, 4096);
        bool loop = pathConfig.LoopInputWav;

        // 每次开启分配新的取消源。后台按块发送数据，调用方可以在任意两块之间取消。
        _cts = new CancellationTokenSource();
        IsRunning = true;
        string fileName = Path.GetFileName(plan.Paths[0]);
        string chTag = _sourceChannels == 1 ? "Mono" : $"{_sourceChannels}ch";
        StatusDescription = $"WAV File | {fileName} ({chTag} @ {ActualSampleRate / 1000.0:0.#} kHz, {firstFile.Left.Length} smp)";

        var token = _cts.Token;
        _workerTask = Task.Run(() => StreamLoop(plan,firstFile,firstChan,secondChan,blockSize,loop,token), token);
    }

    private static FileData Load(string path,int first,int second)
    {
        // 按通道映射（first / second）从 WAV 中抽出两条数字满幅序列，同时保留原文件声道数、
        // 有效位宽（Depth）与 ExactPcm 标记，供数字字计量表判断是否保留了原始整数码精度。
        var file=ProjectFileService.ReadStereoWavWithMeta(path,first,second);
        if (file.Left.Length==0) throw new InvalidDataException($"Input file contains no samples: {path}");
        var format=ProjectFileService.WavWordFormat(path);
        return new(file.Left,file.Right,file.SourceChannels,format.Depth,format.ExactPcm);
    }

    private async Task StreamLoop(InputFilePlan plan,FileData file,int first,int second,int blockSize,bool loop,CancellationToken token)
    {
        var paths=plan.Paths;
        var clock=Stopwatch.StartNew();
        long samples=0;
        try
        {
            do
            {
                for(int index=0;index<paths.Length;index++)
                {
                    token.ThrowIfCancellationRequested();
                    // 首文件在 Start 中已预读并校验过，首轮直接复用；
                    // 列表切换到后续文件，或多文件循环回到第 0 个文件时，再按路径重新加载。
                    if(index!=0 || samples!=0 && paths.Length>1) file=Load(paths[index],first,second);
                    token.ThrowIfCancellationRequested();
                    _sourceChannels=file.Channels;
                    InputBitDepth=file.Bits;
                    var name=Path.GetFileName(paths[index]);
                    StatusDescription=$"WAV File | {index+1}/{paths.Length} · {name} @ {ActualSampleRate} Hz";
                    for(int cursor=0;cursor<file.Left.Length;)
                    {
                        token.ThrowIfCancellationRequested();
                        // 【无丢样、无补零尾段切片】
                        // 设 blockSize = 256，若文件末尾只剩 12 个样本，则 count = 12，只切出这 12 点交付，
                        // 绝不额外补 244 个 0 凑整块（补零会拉低尾段有效值 RMS 并在频谱引入阶跃截断伪影）。
                        int count=Math.Min(blockSize,file.Left.Length-cursor);
                        int end=cursor+count;
                        AudioBlockCaptured?.Invoke(new(file.Left[cursor..end],file.Right[cursor..end],plan.Rate,DateTime.UtcNow,
                            ReferenceLeft:null,HasIndependentDualChannels:file.Channels>=2,ExactPcm:file.ExactPcm));
                        cursor=end;
                        samples+=count;
                        // 【即时 EOF 契约】非循环模式下，最后一个文件的最后一块刚送出就立即跳出循环并触发 EOF，
                        // 绝不再额外休眠一个缓冲周期，确保最后一帧样本与 EOF 通知紧随其后立即可见。
                        if(!loop && index==paths.Length-1 && end==file.Left.Length) break;
                        // 实时限速：用已发送累计样本对应的理论时长（samples / Fs 秒）减去墙钟耗时，
                        // 自动抵消上一块处理开销；即使发生微小抖动，下游仍严格以名义采样率 Fs 计算频率与时间。
                        double wait=samples*1000d/plan.Rate-clock.Elapsed.TotalMilliseconds;
                        if(wait>1) await Task.Delay((int)wait,token).ConfigureAwait(false);
                    }
                }
            } while(loop);
            token.ThrowIfCancellationRequested();
            // 仅当非循环列表自然读完全部样本才置位 HasReachedEof；主动 Stop 取消直接静默返回，读取异常则写入错误描述。
            HasReachedEof=true;
            StatusDescription=$"WAV File | {Path.GetFileName(paths[^1])} [EOF · {samples} samples]";
        }
        catch(OperationCanceledException) when(token.IsCancellationRequested) { return; }
        catch(Exception e) { if (token.IsCancellationRequested) return; StatusDescription=$"WAV File | {e.Message}"; }
        IsRunning=false;
        EngineStateChanged?.Invoke(StatusDescription);
    }

    public void Stop()
    {
        if (_cts is not null)
        {
            // 通知后台尽快停止，并限时等待退出。若引擎已自然到达 EOF，刻意保留 EOF 状态描述，
            // 方便上层识别“已完整读完文件”而非“中途被用户强制中止”。
            _cts.Cancel();
            try { _workerTask?.Wait(500); } catch { }
            _cts.Dispose();
            _cts = null;
            _workerTask = null;
        }
        IsRunning = false;
        if (!HasReachedEof)
            StatusDescription = "WAV File Input (Stopped)";
    }

    // 【只读输入引擎】WAV 文件引擎不驱动任何物理输出，因此所有发生器与虚拟 DUT 控制方法均为空实现。
    // 若用户配置了“WAV 输入 + 声卡输出”，AudioEngineManager 会用 IndependentAudioRoute 把输出转交给另一引擎。
    public void UpdateGenerator(GeneratorConfig config) { }
    public void UpdateVirtualDut(VirtualDutConfig dutConfig) { }
    public void EnqueueOneShotExcitation(
        double[] monoSamples,
        int preSilenceSamples = 0,
        int postSilenceSamples = 0,
        bool enableCh1 = true,
        bool enableCh2 = true,
        int secondChannelDelaySamples = 0,
        double[]? secondChannelSamples = null) { }
    public void ClearOneShotExcitation() { }
    public void Dispose() => Stop();
}

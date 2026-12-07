// ============================================================================
// 《模块导读》InputFilePlan.cs —— 多文件离线音频输入计划与采样率时间轴冻结
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：SignalPathConfig（InputFileList / InputWavFilePath / FileRateMode / FixedFileRate）。
//    - 下游：WAV 文件音频后端（WavFileAudioEngine），按本计划顺序逐块吐出 StereoAudioBlock。
//    - 解决的问题：在正式开始分析离线音频文件列表之前，先完成“文件存在性校验、空文件拦截、
//      新旧工程单/多文件兼容合并，以及全列表统一采样率 Fs 的合法性决策”。
//
// 2. 直观类比 → 时间轴物理模型（具象消退）：
//    这就像把几盒录音带排成播放清单，并锁定录音机马达的转速（Fs）：
//    离散 WAV 文件本质上只是一串数字样本 x[0], x[1], ..., x[M-1]，它本身没有“秒”，
//    只有除以选定的采样率 Fs（采样间隔 Δt = 1 / Fs）才产生真实物理时间 t[n] = n / Fs 与频率刻度 Δf = Fs / N。
//    注意：FirstFile 与 FixedRate 模式改变的是“样本的时间解释标尺”（相当于调快/调慢磁带转速），
//    而非执行重采样插值——同一批样本在不同 Fs 下会对应不同的持续秒数与频谱位置！
//
// 3. 推荐阅读顺序：
//    先看 FileInputRateMode 的三种采样率策略，再按顺序通读 Open() 的四步校验与冻结流程。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Storage;

// 多文件输入时的采样率统一策略：
// - MatchAllFiles：严格模式，要求播放列表中所有 WAV 文件头的采样率完全一致，否则启动前即报错拒绝；
// - FirstFile：以第 1 个文件的采样率 Fs 作为全列表统一标尺（其余文件直接按该 Fs 解释时间间隔，不做重采样）；
// - FixedRate：忽略文件头采样率，统一按用户显式指定的 fixedRate（8 kHz ~ 768 kHz）解释所有样本的时间轴。
public enum FileInputRateMode { MatchAllFiles, FirstFile, FixedRate }

// 冻结后的离线文件输入计划（不可变 record）：
// - Paths：按分析先后顺序排列的 1~16 个有效音频文件完整路径；
// - Rate：整个输入会话统一使用的解释采样率 Fs（单位 Hz），下游所有 FFT、滤波与时间戳换算均以此为准。
public sealed record InputFilePlan(string[] Paths,int Rate)
{
    // 构造并校验输入文件计划：
    // 参数：
    //   - files：新工程保存的多文件列表（SignalPathConfig.InputFileList）；
    //   - single：旧工程遗留的单文件路径兼容字段（SignalPathConfig.InputWavFilePath）；
    //   - mode：采样率统一策略；
    //   - fixedRate：仅当 mode == FixedRate 时采用的显式采样率 Fs（单位 Hz，有效范围 8000 ~ 768000 Hz）。
    public static InputFilePlan Open(IEnumerable<string> files,string? single,FileInputRateMode mode,int fixedRate)
    {
        string[] paths=files.ToArray();
        // 步骤 1（向后兼容合并）：优先采用多文件列表；仅当列表为空时才回退到旧单文件字段，
        // 避免把旧字段重复拼进新列表造成同一文件被分析两次。
        if (paths.Length==0 && !string.IsNullOrWhiteSpace(single)) paths=[single];
        if (paths.Length is 0 or >16) throw new InvalidDataException("Select between one and sixteen input files.");
        int firstRate=0;
        foreach(string path in paths)
        {
            // 步骤 2（逐文件预检）：在启动引擎前就检查文件存在性与帧数 > 0，同时读取首个文件的原始采样率；
            // 若在 MatchAllFiles 模式下遇到采样率不一致，立即在开测前抛出明确异常，避免中途跑偏。
            if (!File.Exists(path)) throw new FileNotFoundException($"Input file not found: {path}",path);
            var info=ProjectFileService.AudioFileInfo(path);
            if(info.Frames==0) throw new InvalidDataException($"Input file contains no samples: {path}");
            int rate=info.SampleRate;
            if(firstRate==0) firstRate=rate;
            if(mode==FileInputRateMode.MatchAllFiles && rate!=firstRate)
                throw new InvalidDataException("The input files have different sample rates. Choose First file or Fixed rate to interpret them at one rate.");
        }
        // 步骤 3（固定速率边界保护）：8 kHz ~ 768 kHz 覆盖常规窄带语音到超高清 PCM768 音频测量范围。
        if(mode==FileInputRateMode.FixedRate && fixedRate is <8000 or >768000)
            throw new InvalidDataException("Fixed playback rate must be between 8000 and 768000 Hz.");
        // 步骤 4（冻结计划）：返回不可变记录，确保分析期间文件顺序与 Fs 不被界面编辑意外改动。
        return new(paths,mode==FileInputRateMode.FixedRate ? fixedRate : firstRate);
    }
}

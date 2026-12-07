// ============================================================================
// 《模块导读》ProjectFileService.cs —— 工程 JSON 持久化、WAV 高精度读写与扫频点表解析
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：UI 层的“保存/打开工程”、开环 Chirp 导出/导入、离线 WAV 测量以及自定义扫频点表输入。
//    - 下游：磁盘文件系统、ProjectStateFile 数据契约、NAudio WAV 编解码器与 SignalPathEqualizer。
//    - 解决的问题：
//      (1) 工程 JSON 的原子写入与跨版本（SchemaVersion）向后兼容迁移；
//      (2) WAV 音频文件的无损元数据探测（真实声道数、容器位宽 vs 有效位深、PCM vs IEEE Float）
//          以及 32-bit 整数 PCM 绕过 float32 精度损失的直读通道；
//      (3) 区域无关（InvariantCulture）的自定义扫频点表文本/文件解析。
//
// 2. 直观类比 → 工程契约（具象消退）：
//    工程文件（JSON）相当于一份“完整实验配方”，而 WAV 文件是“封存的原始波形标本”。
//    - 保存配方时用“先写临时文件、再原子替换”的方式，防止断电或崩溃把旧工程文件写残；
//    - 读取旧配方时不能只靠反序列化默认值，必须先用 JsonDocument 检查“原文件到底写没写过这个键”，
//      再按 SchemaVersion 精准迁移历史含义（例如 2.3 之前 BlackmanHarris 指四项窗）；
//    - 读取 WAV 标本时，必须把“32 位整数 PCM 直接除 2^31 转 double”和“把单声道复制到左右槽”的真相
//      如实上报，避免后续位深测试丢失低 8 位或把假双声道误拿去做双通道 FRF。
//
// 3. 推荐阅读顺序：
//    (1) SaveProject / LoadProject（JSON 原子存盘与版本兼容迁移）；
//    (2) WavWordFormat / InputPrecision / SampleLayout（深入 WAV Extensible 头解析有效位深与子类型）；
//    (3) ReadStereoWavWithMeta / ReadMeasurementInput（32-bit PCM 直读、声道独立性与输入 EQ）；
//    (4) WriteStereoFloatWav / WriteMonoFloatWav（4 GB WAV 上限保护与分块流式写盘）；
//    (5) ParseCustomSweepPoints（自定义扫频点表容错解析）。
// ============================================================================
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using ApxRemix.Core.Models;
using NAudio.Wave;
using NAudio.Dmo;

namespace ApxRemix.Core.Storage;

/// <summary>工程配置持久化、WAV 音频读写（保留真实声道数元数据）与自定义扫频点表解析服务。</summary>
public static class ProjectFileService
{
    // JSON 序列化选项：
    // - WriteIndented = true：输出带缩进的可读 JSON，方便人工审阅与版本比对；
    // - JsonStringEnumConverter：所有枚举序列化为名称字符串（如 "BlackmanHarris4"、"Asio"）而非裸数字，
    //   大幅提升可读性，也避免将来调整枚举整数顺序导致旧工程解析错位。
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    // 原子保存工程文件：
    // 为什么不直接 File.WriteAllText(filePath, ...)？
    // 若序列化中途抛异常或进程崩溃，直接覆盖原文件会留下半截损坏的 JSON，导致用户原工程彻底丢失。
    // 这里采用“同目录随机临时文件写入 → 完整落盘 → File.Move(overwrite: true) 原子替换 → finally 兜底清理”策略。
    public static void SaveProject(string filePath, ProjectStateFile state)
    {
        string? dir = Path.GetDirectoryName(filePath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        state.SavedAtUtc = DateTime.UtcNow;
        string target = Path.GetFullPath(filePath);
        string pending = Path.Combine(Path.GetDirectoryName(target)!, "." + Guid.NewGuid().ToString("N") + ".tmp");
        try
        {
            using (var stream = new FileStream(pending, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                JsonSerializer.Serialize(stream, state, JsonOptions);
            File.Move(pending, target, overwrite: true);
        }
        finally { if (File.Exists(pending)) File.Delete(pending); }
    }

    // 加载工程文件并执行向后兼容（Backward Compatibility）版本迁移：
    // 核心技巧：同时用 JsonDocument（原始 DOM 树）和 JsonSerializer.Deserialize（强类型对象）读取同一份文本。
    // 原因：反序列化后，缺失字段会被 C# 类的属性初始化器填上“当前版本的默认值”，单看 state 对象无法区分
    // “旧文件根本没写这个字段”还是“用户显式保存了这个值”；借助 JsonDocument.TryGetProperty 即可准确分辨。
    public static ProjectStateFile LoadProject(string filePath)
    {
        if (!File.Exists(filePath))
            throw new FileNotFoundException("找不到指定的工程文件。", filePath);
        string json = File.ReadAllText(filePath);
        using var document = JsonDocument.Parse(json);
        var state = JsonSerializer.Deserialize<ProjectStateFile>(json, JsonOptions)
            ?? throw new InvalidDataException("工程文件格式无效。");

        // 迁移规则 1（SchemaVersion < 2.3）：
        // - 在 2.3 版本之前，枚举名 BlackmanHarris 实际对应 4 项 Blackman-Harris 窗，后来拆分出了 3 项/4 项；
        //   若不迁移，旧工程打开后频谱旁瓣抑制会悄悄变差，因此自动升级为 BlackmanHarris4；
        // - 2.3 之前失真残余路径共用主路径计权，没有独立的 ResidualWeighting，故将其同步为原 Weighting。
        if (!document.RootElement.TryGetProperty(nameof(ProjectStateFile.SchemaVersion), out _) ||
            !Version.TryParse(state.SchemaVersion, out var version) || version < new Version(2, 3))
        {
            if (state.FftWindow == FftWindowType.BlackmanHarris) state.FftWindow = FftWindowType.BlackmanHarris4;
            if (state.TransferFunction?.WindowType == FftWindowType.BlackmanHarris)
                state.TransferFunction.WindowType = FftWindowType.BlackmanHarris4;
            if (state.Analyzer is { } analyzer) analyzer.ResidualWeighting = analyzer.Weighting;
            if (state.Sweep?.AnalyzerFilter is { } sweepAnalyzer) sweepAnalyzer.ResidualWeighting = sweepAnalyzer.Weighting;
            state.SchemaVersion = "2.3";
        }

        // 迁移规则 2（早期工程未拆分 ContinuousSweep 字段）：
        // 早期版本中连续扫频的起止频率与激励电平共用 Sweep（步进扫频）的配置。
        // 这里逐字段核对原 JSON 是否显式包含对应键，仅在缺失时才从 Sweep 继承，绝不覆盖新工程里用户已改好的值。
        var root = document.RootElement;
        bool hasContinuous = root.TryGetProperty(nameof(state.ContinuousSweep), out var chirp) && chirp.ValueKind == JsonValueKind.Object;
        state.ContinuousSweep ??= new();
        if (state.Sweep is { } sweep)
        {
            if (!hasContinuous || !chirp.TryGetProperty(nameof(sweep.StartFrequencyHz), out _))
                state.ContinuousSweep.StartFrequencyHz = sweep.StartFrequencyHz;
            if (!hasContinuous || !chirp.TryGetProperty(nameof(sweep.StopFrequencyHz), out _))
                state.ContinuousSweep.StopFrequencyHz = sweep.StopFrequencyHz;
            if (!hasContinuous || !chirp.TryGetProperty(nameof(ContinuousSweepConfig.LevelDbfs), out _))
                state.ContinuousSweep.LevelDbfs = sweep.SweepLevelDbfs;
        }

        // 迁移规则 3（声学响应页缺失独立 Chirp 对象时，克隆已迁移好的 ContinuousSweep 作为默认激励）。
        if (!root.TryGetProperty(nameof(state.AcousticResponse), out var acoustic) || acoustic.ValueKind != JsonValueKind.Object ||
            !acoustic.TryGetProperty(nameof(AcousticResponseConfig.Chirp), out var stimulus) || stimulus.ValueKind != JsonValueKind.Object)
        {
            state.AcousticResponse ??= new();
            state.AcousticResponse.Chirp = state.ContinuousSweep.Clone();
        }

        return state;
    }

    // 查询 WAV 文件的有效输入位深（bit）；非 .wav 文件返回 null。
    public static int? WavBitDepth(string path) => WavWordFormat(path).Depth;

    // 探测 WAV 文件的精确字格式：
    // 返回值：(Depth = 有效采样位深 bits, ExactPcm = 是否为无损整数 PCM 编码)。
    // 初学者易混淆点：32-bit IEEE Float WAV 与 32-bit Integer PCM WAV 的容器位宽都是 32 bit，
    // 但只有整数 PCM 具备精确的二进制码字语义（ExactPcm = true），可用于数字位深与误码率（BER）验证。
    public static (int? Depth, bool ExactPcm) WavWordFormat(string path)
    {
        if (!Path.GetExtension(path).Equals(".wav",StringComparison.OrdinalIgnoreCase)) return (null,false);
        using var stream = new WaveFileReader(path);
        return (InputPrecision(stream.WaveFormat), SampleLayout(stream.WaveFormat).Encoding == WaveFormatEncoding.Pcm);
    }

    // 解析 WAV 格式头的真实有效位深（Valid Bits Per Sample）：
    // 在 WAVE_FORMAT_EXTENSIBLE 扩展格式中，容器宽度（BitsPerSample，如 24 或 32 bit）可能大于
    // 实际有效精度（wValidBitsPerSample，如 20-in-24 或 24-in-32）；
    // 通过将 WaveFormat 序列化到字节流，偏移 22 处的 UInt16 即为 wValidBitsPerSample。
    // 若该字段为 0 或超过容器宽度，则安全回退到容器位宽 BitsPerSample。
    public static int InputPrecision(WaveFormat format)
    {
        if (format.Encoding != WaveFormatEncoding.Extensible) return format.BitsPerSample;
        using var header=new MemoryStream();
        using var writer=new BinaryWriter(header);
        format.Serialize(writer);
        var bytes=header.ToArray();
        // WaveFormat.Serialize 前 4 字节写 chunk 长度，随后 18 字节为标准 WAVEFORMATEX，
        // 故扩展头首个字段 wValidBitsPerSample 位于字节偏移 22（占 2 字节小端无符号整数）。
        int valid=bytes.Length>=24 ? BitConverter.ToUInt16(bytes,22) : 0;
        return valid>0 && valid<=format.BitsPerSample ? valid : format.BitsPerSample;
    }

    // 将 WAVE_FORMAT_EXTENSIBLE 还原为标准 PCM 或 32-bit IEEE Float 布局描述，
    // 通过检查扩展头中偏移 6 起的 16 字节 SubFormat GUID（MEDIASUBTYPE_PCM / MEDIASUBTYPE_IEEE_FLOAT）识别真实样本编码。
    private static WaveFormat SampleLayout(WaveFormat format)
    {
        if (format is WaveFormatExtensible ext) return ext.ToStandardWaveFormat();
        if (format.Encoding == WaveFormatEncoding.Extensible && format is WaveFormatExtraData extra && format.ExtraSize >= 22)
        {
            var subtype = new Guid(extra.ExtraData.AsSpan(6, 16));
            if (subtype == AudioMediaSubtypes.MEDIASUBTYPE_PCM)
                return new WaveFormat(format.SampleRate, format.BitsPerSample, format.Channels);
            if (subtype == AudioMediaSubtypes.MEDIASUBTYPE_IEEE_FLOAT && format.BitsPerSample == 32)
                return WaveFormat.CreateIeeeFloatWaveFormat(format.SampleRate, format.Channels);
        }
        return format;
    }

    // 打开音频文件：对标准 PCM 或 IEEE Float 的 .wav 文件直接使用 WaveFileReader 绕过系统解码器，
    // 保证整数位不经 Windows ACM 重混或浮点截断；其余编码格式（如 MP3 / 压缩 WAV）交由 AudioFileReader 解码。
    private static WaveStream OpenAudioFile(string path)
    {
        if (Path.GetExtension(path).Equals(".wav", StringComparison.OrdinalIgnoreCase))
        {
            var wave = new WaveFileReader(path);
            var format = SampleLayout(wave.WaveFormat);
            if (format.Encoding is WaveFormatEncoding.Pcm or WaveFormatEncoding.IeeeFloat)
                return wave;
            wave.Dispose();
        }
        return new AudioFileReader(path);
    }

    // 快速读取音频文件头信息：(采样率 Fs [Hz], 声道数 Channels, 总样本帧数 Frames)。
    // 物理含义：1 帧（Frame）包含同一采样时刻全部声道的 1 个样本，占 BlockAlign = Channels × (BitsPerSample / 8) 字节，
    // 因此总帧数 Frames = 音频数据总字节数 / BlockAlign，文件总物理时长 = Frames / SampleRate（秒）。
    public static (int SampleRate, int Channels, long Frames) AudioFileInfo(string path)
    {
        using var audio = OpenAudioFile(path);
        var format = audio.WaveFormat;
        return (format.SampleRate, format.Channels, audio.Length / format.BlockAlign);
    }

    /// <summary>读取 WAV 文件并返回双通道数据、采样率及原始物理声道数（区分单声道复制与真双声道）。</summary>
    // 参数 first / second 为 0 起算的源声道索引（默认提取第 0、1 声道到 Left / Right）。
    // 返回值中 SourceChannels 的关键语义：
    //   当原文件为单声道，或用户把同一个声道同时映射到两路（first == second）时，
    //   虽然 Left 与 Right 都有等长数组，但 SourceChannels 明确返回 1，
    //   下游据以设置 HasIndependentDualChannels = false，防止误把“同一路复制品”当成双通道 FRF/相位差参考！
    public static (double[] Left, double[] Right, int SampleRate, int SourceChannels) ReadStereoWavWithMeta(string filePath,int first=0,int second=1)
    {
        if (!File.Exists(filePath))
            throw new FileNotFoundException("找不到指定的 WAV 音频文件。", filePath);

        using var stream = OpenAudioFile(filePath);
        // 对 Extensible PCM 包装一层 RawSourceWaveStream，直接按通道交错布局读取，
        // 避免 NAudio/Windows ACM 尝试按扬声器掩码重排多声道顺序。
        using var pcm = stream.WaveFormat.Encoding == WaveFormatEncoding.Extensible
            ? new RawSourceWaveStream(stream, SampleLayout(stream.WaveFormat)) : null;
        var reader = stream as ISampleProvider ?? ((WaveStream?)pcm ?? stream).ToSampleProvider();
        int sampleRate = reader.WaveFormat.SampleRate;
        int channels = Math.Max(1, reader.WaveFormat.Channels);

        // 单声道文件默认映射到 (0, 1) 时，自动把第二槽折叠到声道 0，保持接口立体声对称。
        if (channels==1 && second==1) second=0;
        if (first<0 || first>=channels || second<0 || second>=channels)
            throw new InvalidDataException($"The WAV has {channels} channels. Check the input channel map.");

        // --- 高精度快速路径：32-bit 整数 PCM 直读 ---
        // 初学者易忽略的精度陷阱：IEEE 754 单精度 float 只有 24 位有效尾数（约 144 dB 动态范围），
        // 若让 ISampleProvider 先把 32-bit 整数 PCM 转成 float，会直接丢掉最低的 8 个比特！
        // 因此这里绕过 float 中转，直接按小端 Int32 读出原始整数并除以 2^31（2147483648.0）转成 IEEE 754 double
        // （53 位有效尾数，完全无损容纳 32-bit 整数）。例如 0xC0000000 (-2^30) → -0.5000000000000000 FS。
        if (SampleLayout(stream.WaveFormat) is { Encoding: WaveFormatEncoding.Pcm, BitsPerSample:32 })
        {
            var samples = new List<double>();
            var others = new List<double>();
            byte[] bytes = new byte[4096 * stream.WaveFormat.BlockAlign];
            int n;
            while ((n=stream.Read(bytes,0,bytes.Length))>0)
                for (int offset=0; offset+stream.WaveFormat.BlockAlign<=n; offset+=stream.WaveFormat.BlockAlign)
                {
                    samples.Add(System.Buffers.Binary.BinaryPrimitives.ReadInt32LittleEndian(bytes.AsSpan(offset+4*first))/2147483648.0);
                    others.Add(System.Buffers.Binary.BinaryPrimitives.ReadInt32LittleEndian(bytes.AsSpan(offset+4*second))/2147483648.0);
                }
            return (samples.ToArray(),others.ToArray(),sampleRate,first==second ? 1 : channels);
        }

        // --- 通用路径（16-bit / 24-bit PCM 及 32-bit IEEE Float 等，24 位尾数足够无损表示）---
        // 解交错（De-interleave）：WAV 在磁盘中按 [L0, R0, L1, R1, ...] 交错存储，
        // 这里按帧拆分为两个连续时间数组 Left[i] 和 Right[i]（归一化线性幅值，满幅为 ±1.0）。
        var leftList = new List<double>();
        var rightList = new List<double>();
        var chunk = new float[4096 * channels];

        int read;
        while ((read = reader.Read(chunk, 0, chunk.Length)) > 0)
        {
            int frames = read / channels;
            for (int i = 0; i < frames; i++)
            {
                int idx = i * channels;
                double l = chunk[idx+first];
                double r = chunk[idx+second];
                leftList.Add(l);
                rightList.Add(r);
            }
        }

        return (leftList.ToArray(), rightList.ToArray(), sampleRate, first==second ? 1 : channels);
    }

    // 面向测量分析的高层 WAV 读取入口：
    // 1. 按 SignalPathConfig 指定的逻辑输入通道映射读取双路波形；
    // 2. 若调用方传入 playbackRate（如 FixedRate 模式），则覆盖时间标尺 Fs（不重采样）；
    // 3. 在最终确定的 Fs 下，应用信号路径输入均衡（InputEq）预处理两路波形。
    public static (double[] Left,double[] Right,int SampleRate,int SourceChannels) ReadMeasurementInput(string path,SignalPathConfig? config,int? playbackRate=null)
    {
        var data=ReadStereoWavWithMeta(path,config?.AudioInputCh1 ?? 0,config?.AudioInputCh2 ?? 1);
        if (playbackRate.HasValue) data.SampleRate=playbackRate.Value;
        new ApxRemix.Core.Dsp.SignalPathEqualizer().Process(config?.InputEq,data.SampleRate,data.Left,data.Right);
        return data;
    }

    /// <summary>读取 WAV 文件为双精度浮点双通道数组（向后兼容签名）。</summary>
    public static (double[] Left, double[] Right, int SampleRate) ReadStereoWav(string filePath)
    {
        var (l, r, fs, _) = ReadStereoWavWithMeta(filePath);
        return (l, r, fs);
    }

    /// <summary>写入标准 32-bit IEEE Float 立体声 WAV 文件。</summary>
    // 设计细节：
    //   1. 标准 RIFF WAV 的文件大小字段是 32 位无符号整数（上限 4 GiB = uint.MaxValue 字节），
    //      写入前先校验 2 声道 × 4 字节/样本 × count × iterations 不超限（预留 128 字节头空间）；
    //   2. 采用 4096 帧固定缓冲分块交错（Interleave）写盘，支持多轮 iterations 重复写出（如导出循环 Chirp）
    //      而无需在内存中把整段波形复制多份。
    public static void WriteStereoFloatWav(string filePath, ReadOnlySpan<double> left, ReadOnlySpan<double> right, int sampleRate, int iterations = 1)
    {
        int count = Math.Min(left.Length, right.Length);
        if (iterations < 1 || (long)count * iterations > (uint.MaxValue - 128) / (2 * sizeof(float)))
            throw new ArgumentException("The requested waveform exceeds the WAV file size limit.");
        string? dir = Path.GetDirectoryName(filePath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        var fmt = WaveFormat.CreateIeeeFloatWaveFormat(sampleRate, 2);
        using var writer = new WaveFileWriter(filePath, fmt);

        var interleaved = new float[Math.Min(count, 4096) * 2];
        for (int iteration = 0; iteration < iterations; iteration++)
        {
            for (int offset = 0; offset < count; offset += 4096)
            {
                int block = Math.Min(4096, count - offset);
                for (int i = 0; i < block; i++)
                {
                    interleaved[i * 2] = (float)left[offset + i];
                    interleaved[i * 2 + 1] = (float)right[offset + i];
                }
                writer.WriteSamples(interleaved, 0, block * 2);
            }
        }
    }

    /// <summary>写入标准 32-bit IEEE Float 单声道 WAV 文件（用于单声道测试与开环 Chirp 导出）。</summary>
    // 与立体声版本同样做 4 GiB RIFF 上限保护，并以 4096 样本固定缓冲逐块转换写入，保持常数内存开销。
    public static void WriteMonoFloatWav(string filePath, ReadOnlySpan<double> mono, int sampleRate, int iterations=1)
    {
        if (iterations<1 || (long)mono.Length*iterations*sizeof(float)>uint.MaxValue-128)
            throw new ArgumentException("The requested waveform exceeds the WAV file size limit.");
        string? dir = Path.GetDirectoryName(filePath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        var fmt = WaveFormat.CreateIeeeFloatWaveFormat(sampleRate, 1);
        using var writer = new WaveFileWriter(filePath, fmt);

        var buf = new float[Math.Min(mono.Length, 4096)];
        for (int iteration=0; iteration<iterations; iteration++)
        {
            for (int offset=0; offset<mono.Length; offset+=buf.Length)
            {
                int block = Math.Min(buf.Length, mono.Length-offset);
                for (int i=0; i<block; i++) buf[i]=(float)mono[offset+i];
                writer.WriteSamples(buf,0,block);
            }
        }
    }

    // 解析自定义扫频点表（Custom Sweep Table）：
    // - 既支持直接传入文本（如 "20, 50, 100, 1000, 20000"），也支持传入磁盘 CSV/TXT 文件路径；
    // - 支持逗号、分号、制表符、空格与换行作为分隔符；
    // - 强制使用 CultureInfo.InvariantCulture 解析小数点（避免德语/法语等以逗号作小数点的系统区域把点表拆坏）；
    // - 自动跳过表头文字（如 "Frequency(Hz)"）等非数字项，并严格保留用户原始点序（支持倒序扫频或非单调测试表），
    //   具体的物理单位（Hz / dBFS / deg / FS）与越界过滤交由调用该点表的扫频流程负责。
    public static double[] ParseCustomSweepPoints(string textOrFilePath)
    {
        string raw = File.Exists(textOrFilePath) ? File.ReadAllText(textOrFilePath) : textOrFilePath;
        var list = new List<double>();
        foreach (string token in raw.Split(['\r', '\n', ',', ';', '\t', ' '], StringSplitOptions.RemoveEmptyEntries))
        {
            if (double.TryParse(token.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double val))
                list.Add(val);
        }
        return list.ToArray();
    }
}

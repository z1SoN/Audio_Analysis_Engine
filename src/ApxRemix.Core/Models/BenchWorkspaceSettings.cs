// ============================================================================
// 《模块导读》BenchWorkspaceSettings.cs —— Bench 工作区结果集、派生曲线与图表外观模型
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：Bench 各测量面板（FFT、步进扫频、连续扫频、声学、传递函数、记录仪）的采集输出与界面配置。
//    - 下游：Bench 工作区历史数据集管理器、数学派生引擎（加减/平滑/EQ 目标）、图表渲染与数据导出、工程 JSON 存取。
//    - 解决的问题：把“测量得到的原始曲线数据”与“怎么显示、怎么加限值、怎么派生新曲线、怎么导出 CSV”彻底解耦，
//      确保重开工程或切换坐标轴/单位时，原始数据完好无损且所有数学关系可复现。
//
// 2. 直观类比 → 数据契约（具象消退）：
//    可以把 Bench 工作区想象成一本实验记录本：
//    - BenchCapture / BenchSavedDataSet 是“封存好的某次实验原始底稿”（带时间戳与校准快照）；
//    - BenchSavedRow 是“目录页上勾选的展示视图”（用什么单位看、画哪条限值线、坐标轴缩放到哪里）；
//    - BenchDerivation 则是“基于底稿做的二次计算公式”（如 Set 1 减去 Set 2 得到频响差值）。
//
// 3. 推荐阅读顺序：
//    (1) BenchTrace（最基本的 X/Y 曲线对）→ (2) BenchCapture / BenchSavedDataSet（一次采集的数据包）
//    → (3) BenchSavedRow / BenchChirpResultSettings（结果行配置）→ (4) BenchDerivation（派生曲线配方）
//    → (5) BenchWorkspaceSettings（整页工作区总快照）→ (6) BenchExportSpec / BenchGraphOptions（导出与显示）。
// ============================================================================
using System.Text.Json.Serialization;

namespace ApxRemix.Core.Models;

// 最基础的二维曲线数据契约：X[i] 与 Y[i] 逐点一一配对（X/Y 的物理单位由所属结果行定义，如 Hz 与 dBFS）。
// 关键工程细节：Y 数组标记了 AllowNamedFloatingPointLiterals，允许序列化 NaN / Infinity。
// 为什么绝不能把缺测点存成 0.0？因为在音频测量中，0.0 dB（满幅或单位增益）是极有意义的有效读数，
// 而 NaN 表示“此处无有效信号或超出测量范围”，画图时应在此处断线留空，统计时应跳过。
public sealed record BenchTrace(double[] X, [property: JsonNumberHandling(JsonNumberHandling.AllowNamedFloatingPointLiterals)] double[] Y);

// 声学响应（Acoustic Response）采集时的物理标定快照：
// - Config：本次采集所用的声学与 Chirp 参数；
// - InputFullScale：输入通道满量程有效值电压（单位 Vrms，0 dBFS 对应的电压）；
// - OtherMicSensitivity：另一通道的麦克风灵敏度（单位 mV/Pa）；
// - SampleRate：本次采集实际使用的采样率 Fs（单位 Hz）；
// - WindowStartMs / WindowEndMs：冲激响应（IR）时域截断窗的起止时间（单位 ms），
//   用于截取直达声、剔除房间反射声；保存它们使事后拖动时间窗时能保持一致的声压级物理尺度。
public sealed record AcousticCaptureSettings(AcousticResponseConfig Config, double InputFullScale, double OtherMicSensitivity, int SampleRate,
    double WindowStartMs, double WindowEndMs);

// 连续扫频（Continuous Sweep）的相位曲线捕获：保存 Ch1 / Ch2 的相位曲线（纵轴单位 deg）及相位参考模式。
public sealed record ContinuousPhaseCapture(BenchTrace? Channel1, BenchTrace? Channel2, ContinuousPhaseMode Mode = ContinuousPhaseMode.RelativeToCh1);

// 硬件/Bx71 连续扫频的多模式相位与 Chirp 派生参数集合：
// - Modes：按 ContinuousPhaseMode 缓存不同相位视图（如 Wrapped、Unwrapped、RelativeToCh1、Excess）；
// - ExcessMinHz / ExcessMaxHz：计算“超额相位（Excess Phase，扣除最小相位后的剩余相位）”的频率区间（单位 Hz）；
// - Deviation / ProductLevel / ProductRatio：频响平坦度偏差、谐波产物绝对电平与谐波产物比值的显示参数。
public sealed record Bx71SweepPhaseSet(Dictionary<ContinuousPhaseMode, ContinuousPhaseCapture> Modes, double? ExcessMinHz, double? ExcessMaxHz,
    BenchChirpResultSettings? Deviation = null, BenchChirpResultSettings? ProductLevel = null, BenchChirpResultSettings? ProductRatio = null,
    bool ExcessSettingsChanged = false);

// 单次采集（Capture）的完整原始结果数据包：
// - Source：采集来源描述（例如驱动/后端名称或导入文件名）；
// - Time：采集发生的精确时间戳（含时区偏移）；
// - Traces：Ch1 的各结果曲线字典，键为结果名称（如 "Level"、"THD+N Ratio"、"Phase"），值为对应 BenchTrace；
// - Channel2：Ch2 的同名曲线字典（单通道采集时可为 null）；
// - Acoustic / FileTraces / InputBitDepth / ContinuousPhase / Bx71Phases：按测量类型附带的专项元数据与校准上下文。
// 之所以打包保存，是为了让用户在采集完成后自由切换结果视图、重算相位或查看多通道对比，而无需重新发波采集。
public sealed record BenchCapture(string Source, DateTimeOffset Time, Dictionary<string, BenchTrace> Traces, Dictionary<string, BenchTrace>? Channel2 = null, AcousticCaptureSettings? Acoustic = null, Dictionary<string,BenchExternalTrace[]>? FileTraces = null, int? InputBitDepth = null, ContinuousPhaseCapture? ContinuousPhase = null, Bx71SweepPhaseSet? Bx71Phases = null)
{
    /// <summary>Measured channel traces in logical input order, starting at Ch3.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public Dictionary<string, BenchTrace>[]? AdditionalChannels { get; init; }
}

// 工作区中“数据集（Data Set）”列表的单个条目：
// - Number：工程内稳定编号（1, 2, 3...；注意约定：0 代表“始终跟踪最新一次采集”，见下方注释）；
// - Capture：本次数据集封装的原始曲线与采集条件；
// - Notes：用户填写的实验备注（如“加装 600 Ω 负载”）；
// - Visible：是否在当前图表中叠加显示；
// - ImportedAt：若为外部导入的数据集，记录导入时刻（与 Capture.Time 的原始测量时刻区分开）；
// - DisplayNumber：界面展示序号（用于追加/重排后的直观编号）。
public sealed record BenchSavedDataSet(int Number, BenchCapture Capture, string Notes, bool Visible,
    DateTimeOffset? ImportedAt = null, int DisplayNumber = 0);

// 工作区“结果选择器”中的一行结果定义（一条结果 = 一张图）：
// - Name：左主轴绑定的结果名（如 "RMS Level"）；
// - Right：右副轴绑定的结果名（空字符串表示单纵轴图，非空则构成双纵轴叠加图，例如左轴幅频 + 右轴相位）；
// - XUnit / LeftUnit / RightUnit：横轴、左纵轴、右纵轴当前的显示物理单位（如 "Hz"、"dBFS"、"deg"）；
// - Limits / Export / Graph / Chirp：该张图专属的合格限值、导出规格、坐标外观以及 Chirp 派生参数。
public sealed record BenchSavedRow(string Name, string Right, string XUnit, string LeftUnit, BenchGraphLimitSettings? Limits = null, BenchExportSpec? Export = null, BenchGraphOptions? Graph = null, string? RightUnit = null, BenchChirpResultSettings? Chirp = null);

// Chirp（连续扫频）派生结果计算参数：
// - Order：单次谐波阶次（如 2 表示 H2 二次谐波）；
// - Sum / Orders：是否对多个谐波阶次做能量求和（如 Orders = "2,3" 表示 H2 与 H3 合成失真）；
// - Iec：是否按 IEC 标准（以总 RMS 为分母，而非仅基波为分母）计算失真比；
// - Normalized：是否以参考频点归一化为相对 dB；
// - MinHz / MaxHz：频响平坦度偏差（Deviation）等指标的统计频段上下限（单位 Hz）；
// - OctaveWidth：分数倍频程平滑宽度（单位倍频程 octave，0 表示不做平滑，如 0.333 表示 1/3 倍频程平滑）。
public sealed record BenchChirpResultSettings(int Order = 2, bool Sum = false, string Orders = "2,3", bool Iec = false,
    bool Normalized = false, double MinHz = 20, double MaxHz = 20000, double OctaveWidth = 0);

// 数据集编号约定：Set 0 表示“动态跟随最近一次采集（Current/Latest）”，
// 而大于 0 的编号（1, 2, ...）固定指向工程中已保存或导入的具体历史数据集。
// 派生曲线只保存“数学配方”（依赖的源曲线、函数名、参数、参考数据集），不硬编码计算后的散点，
// 这样下次重新加载工程或重新采集 Set 0 时，派生结果会自动按配方重新计算。

// 均衡（EQ）生成所用的目标曲线定义：指定目标名称、源数据集编号、通道及目标响应折线。
public sealed record BenchEqTarget(string Name, int Set, bool Ch2, string CurveName, BenchTrace Curve);

// 单条派生结果（Derived Result）配方：
// - Name：派生结果的新名称；
// - Source：输入的源结果名称；
// - Function：数学运算名称（如平滑、A-B 差值、倒数、EQ 曲线生成等）；
// - Parameter / Points：运算所需的标量参数（如平滑宽、偏移量）或重采样横轴点表；
// - ReferenceSet / ReferenceCh2：双曲线运算（如相对参考差值）的参考数据集编号（0=最新）与通道标志；
// - EqTargets：当派生用于生成补偿 EQ 时，附带的目标曲线集合。
public sealed record BenchDerivation(string Name,string Source,string Function,double Parameter, double[]? Points = null, int ReferenceSet = 0, bool ReferenceCh2 = false, BenchEqTarget[]? EqTargets = null);

// 单个 Bench 测量标签页的完整工作区持久化快照：
// - Rows：所有结果图行；Sets：已保存的历史数据集列表；Selected：当前选中的结果名；
// - Append / Repeat：采集行为开关（Append=每次测量追加为新数据集而非覆盖；Repeat=循环重复扫描）；
// - ShowCh1 / ShowCh2 / TableView / DataSetsVisible：通道显示、表格视图与数据集列表面板的显隐状态；
// - NestGeneratorLevel / NestStart / NestStop / NestPoints / NestSource / NestSpacing / NestTable：
//   工作区级的“嵌套扫频”外层参数（例如外层从 -30 到 -10 dBFS 分 3 档电平，每档内层跑一次完整扫频）；
// - Derivations / Files：本页挂载的派生结果配方与外部导入曲线定义。
public sealed record BenchWorkspaceSettings(BenchSavedRow[] Rows, BenchSavedDataSet[] Sets, string? Selected,
    bool Append, bool Repeat, bool ShowCh1, bool ShowCh2, bool TableView,
    bool NestGeneratorLevel = false, double NestStart = -30, double NestStop = -10, int NestPoints = 3,
    BenchDerivation[]? Derivations = null, BenchExternalResult[]? Files = null,
    BenchSweepSource NestSource = BenchSweepSource.GeneratorLevel, SweepSpacingMode NestSpacing = SweepSpacingMode.Linear, string NestTable = "",
    bool DataSetsVisible = true);

// 外部导入曲线条目及其结果元信息：
// - BenchExternalTrace：曲线标签 + (X, Y) 数据；
// - BenchExternalResult：结果名、来源文件路径、横纵轴单位、是否以柱状图（Bar）而非折线绘制。
public sealed record BenchExternalTrace(string Label, BenchTrace Trace);
public sealed record BenchExternalResult(string Name, string Path, string XUnit, string Unit, bool Bar);

// 数据导出规格（与图表显示缩放彻底解耦）：
// 这样图表可以放大到 1 kHz~2 kHz 细看，但导出 CSV 时依然能按 [From, To] 区间和指定点数/坐标点表完整输出。
// - Mode：导出取点模式（如 "Number of points" 等距重采样、"All points" 原样导出等）；
// - Points：重采样点数；From / To：导出横轴起止范围（按当前 XUnit 解释，默认 20~20000 Hz）；
// - Coordinates：自定义导出坐标点文本；SetNumber（0=最新）/ Channel（通道索引）：指定导出的目标数据集与通道。
public sealed record BenchExportSpec(bool Included = true, string Mode = "Number of points", int Points = 1200,
    double From = 20, double To = 20000, string Coordinates = "", int SetNumber = 0, int Channel = 0);

// 图表纯视觉外观与坐标轴缩放配置（修改本记录中的任何字段都不会改动底层 DSP 测量数值）：
// - XScale / YScale / RightYScale：坐标轴标度类型（"Auto" / "Linear" / "Log"，频响横轴通常用对数 Log）；
// - AutoX / AutoY / AutoRightY：是否自动根据数据极值缩放；关闭时采用 XMin/XMax、YMin/YMax、RightYMin/RightYMax；
// - Legend / Grid：图例与网格线开关；
// - Traces：每条曲线的独立显隐与颜色配置；
// - ScopeInterpolation：示波器时域波形是否在相邻离散采样点之间做插值平滑绘制。
public sealed record BenchGraphOptions(string Title = "", string XScale = "Auto", string YScale = "Auto",
    bool AutoX = true, double XMin = 20, double XMax = 20000, bool AutoY = true, double YMin = -100,
    double YMax = 10, bool Legend = true, bool Grid = true, BenchTraceAppearance[]? Traces=null,
    bool ScopeInterpolation = true, bool AutoRightY = true, double RightYMin = 0,
    double RightYMax = 1, string RightYScale = "Auto");

// 单条曲线的视觉外观：绑定左/右轴（Right）、通道号（Channel）、是否可见（Visible）与十六进制颜色值（Color）。
public sealed record BenchTraceAppearance(bool Right,int Channel,bool Visible,string Color);

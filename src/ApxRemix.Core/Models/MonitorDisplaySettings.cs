// ============================================================================
// 《模块导读》MonitorDisplaySettings.cs —— 实时信号监视器（示波器 / FFT / 监听）显示配置
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：界面侧边/底部实时监视器面板及 ProjectStateFile.MonitorDisplay 持久化字段。
//    - 下游：时域示波器、实时监控 FFT 频谱仪与可听监听混音输出（Audible Monitor）。
//    - 解决的问题：用一份独立配置控制“监视器怎么看/怎么听”，与主测量面板的参数（如主 FFT 长度、
//      主步进扫频设置）隔离开来，防止改一下小示波器的显示周期数把正式测量的分析窗口给改乱了。
//
// 2. 直观类比 → 数据契约（具象消退）：
//    监视器就像录音棚控制室里的“监听音箱 + 小示波器”：它从同一条实时音频总线上分接信号，
//    只决定自己截取几个周期来画波形、用多长的 FFT 窗来看底噪、把哪一路混音送到耳机听，
//    绝不干扰主测量链路对原始 PCM 的分析。
//
// 3. 推荐阅读顺序：
//    按参数分组阅读：总开关（ShowMeters/ShowPlots）→ 时域示波器设置（AutomaticTime..ScopeResidual）
//    → 实时监视 FFT 设置（FftLength..FftResidual）→ 可听监听输出（Audible/AudibleOutputId）。
// ============================================================================
namespace ApxRemix.Core.Models;

// 实时监视器显示与监听配置（不可变 record）：
// - ShowMeters / ShowPlots：是否展开实时数字仪表条与波形/频谱监视区；
// - AutomaticTime：示波器时间轴是否自动按当前基频锁定整数个周期（Cycles 个周期）；
//                  为 false 时改为固定截取 ManualSamples 个连续样本点（对应时长 = ManualSamples / Fs 秒）；
// - Interpolate：是否在示波器离散采样点之间进行插值连线显示；
// - ScopeCh2：示波器是否叠加显示第二通道（Ch2）；
// - ScopeResidual：示波器残余波形放大倍率（ResidualDisplayGain：Off / x1 ~ x100K），
//                  开启后显示经过陷波滤除基波并放大后的失真+噪声残余波形，便于肉眼观察削波或交越失真；
// - FftLength / Window / Averages：监视器小频谱的 FFT 点数 N（决定 Δf = Fs/N）、加窗类型与平均次数；
// - FftCh2 / FftResidual：监视器频谱是否显示 Ch2，以及是否改为观察陷波后的残余频谱；
// - Audible / AudibleOutputId：实时耳机/音箱监听混音模式（如听原始输入或放大后的残余失真）与监听输出设备 ID。
public sealed record MonitorDisplaySettings(
    bool ShowMeters, bool ShowPlots, bool AutomaticTime, int Cycles, int ManualSamples,
    bool Interpolate, bool ScopeCh2, ResidualDisplayGain ScopeResidual,
    int FftLength, FftWindowType Window, int Averages, bool FftCh2, bool FftResidual, ApxRemix.Core.Audio.AudibleMix? Audible = null, string? AudibleOutputId = null);

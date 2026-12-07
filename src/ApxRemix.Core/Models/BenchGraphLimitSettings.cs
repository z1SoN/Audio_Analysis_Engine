// ============================================================================
// 《模块导读》BenchGraphLimitSettings.cs —— 曲线合格限值（Pass/Fail Limit）配置模型
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：Bench 工作区图表限值编辑面板与 Sequence 结果判据设置。
//    - 下游：图表限值线渲染器、Sequence Pass/Fail 合格判定器、ProjectFileService JSON 持久化。
//    - 解决的问题：把“上下限值是多少、作用在左轴还是右轴、Ch2 是否自动跟随 Ch1”以纯数据契约保存下来。
//
// 2. 直观类比 → 数据契约（具象消退）：
//    在频响图上画一条“上红线（+0.5 dB）”和一条“下红线（-0.5 dB）”，只要实测曲线不冲出
//    这两条线构成的走廊就判 PASS。本文件不执行比较运算，只忠实记录红线的定义表达式与作用域开关。
//
// 3. 推荐阅读顺序：
//    先看 BenchLimitPair（单条轴×通道的上下限定义），再看 BenchGraphLimitSettings（整张图的限值总控）。
// ============================================================================
namespace ApxRemix.Core.Models;

// 单条限值对（按“坐标轴 + 通道”索引）：
// - Axis：绑定的纵轴标识（例如 "Left" 左主轴 或 "Right" 右副轴，允许同一张双轴图分别对幅度和相位设限）；
// - Channel：通道序号（通常 1 表示 Ch1，2 表示 Ch2）；
// - UpperEnabled / LowerEnabled：上、下限独立启停开关（例如 THD+N 通常只需设上限，SNR 只需设下限）；
// - Upper / Lower：以原始字符串保存限值表达（可以是单值常数如 "-80"，也可以是分段折线/文件路径表达）。
// 初学者注意：保存为 string 是为了保留用户输入的格式与多点限值表，真正做数值比较时必须先按该图当前的
// 纵轴物理单位（dBFS / dB / % / Hz / deg 等）解析并对齐单位，不能直接拿裸数字盲比。
public sealed record BenchLimitPair(string Axis, int Channel, bool UpperEnabled, string Upper, bool LowerEnabled, string Lower);

// 整张结果图的限值集合：
// - TrackCh1：为 true 时，Ch2 自动沿用 Ch1 的上下限设置（立体声对称测试最常用）；
// - BothAxes：为 true 时，同时对左轴和右轴启用独立限值判定；
// - Limits：具体的轴/通道限值条目数组。
public sealed record BenchGraphLimitSettings(bool TrackCh1, bool BothAxes, BenchLimitPair[] Limits);

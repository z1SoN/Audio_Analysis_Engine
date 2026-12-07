// ============================================================================
// 《模块导读：FrequencyGainTable.cs —— 对数频率轴增益查表与对数线性插值》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：用户导入或校准生成的频率-增益曲线表（BenchTrace，X 为频率 Hz，Y 为增益 dB），
//      常用于信号路径均衡（Path EQ）、麦克风/人工耳校准补偿曲线与频响限制线评估。
//    - 下游：SignalPathEqualizer、频谱校正器与扫频补偿环节，查询任意频率 hz 处的 dB 增益。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：在波特图（Bode Plot）上，横轴是对数频率（100 Hz 到 200 Hz 与 200 Hz 到 400 Hz
//      占据同样宽度），纵轴是 dB。要在表上两点之间连一条直斜坡（如 -6 dB/oct），
//      插值权重不能按“线性 Hz 差”，必须按“对数频率比”。
//    - 数学公式：在相邻表项 (f_low, g_low) 与 (f_high, g_high) 之间：
//          fraction = ln(f / f_low) / ln(f_high / f_low) ∈ (0, 1)
//          Gain(f)  = g_low + fraction · (g_high - g_low)
//      超出表最小/最大频率时直接钳位到最近端点（不做外推，避免高频/低频发散）。
//
// 3. 初学者推荐阅读顺序：
//    本文件仅 2 个纯静态方法（无状态、线程安全）：先看 ValidTable 了解数据契约，再看 GainAtHz。
// ============================================================================
using ApxRemix.Core.Models;

namespace ApxRemix.Core.Dsp;

public static class FrequencyGainTable
{
    // 校验频率-增益表是否合法：非空、X/Y 等长、频率全部有限且 > 0 且严格单调递增、增益全部有限。
    // 只有通过 ValidTable 的曲线，后续 BinarySearch 与 Math.Log 才不会越界或产生 NaN。
    public static bool ValidTable(BenchTrace? curve)
    {
        // 对数频轴要求频率正且严格递增，每个频率还要对应一个有限的增益；否则二分定位或对数插值失去定义。
        if (curve?.X is not {Length: > 0} x || curve.Y == null || curve.Y.Length != x.Length) return false;
        for (int i=0; i<x.Length; i++)
            if (!double.IsFinite(x[i]) || x[i]<=0 || i>0 && x[i]<=x[i-1] || !double.IsFinite(curve.Y[i])) return false;
        return true;
    }

    // 在合法频率表 curve 中查询任意正频率 hz（Hz）对应的增益（dB），时间复杂度 O(log M)。
    // 易踩坑点：Array.BinarySearch 未命中时返回的是“第一个大于 hz 的插入点下标的按位取反（~high）”，
    //           因此用 int high = ~index 即可直接拿到右邻点下标，high == 0 或 high == Length 分别对应左右越界。
    public static double GainAtHz(BenchTrace curve,double hz)
    {
        int index = Array.BinarySearch(curve.X,hz);
        // 命中原表就返回原值，边界以外使用最近端点。两点之间按频率比的对数求权重，所以一个倍频程的中点是几何平均频率。
        if (index >= 0) return curve.Y[index];
        int high = ~index;
        if (high == 0) return curve.Y[0];
        if (high == curve.X.Length) return curve.Y[^1];
        int low = high-1;
        // 例如 100→400 Hz 的中点是 200 Hz，分数为 ln(2)/ln(4)=1/2，此处 dB 增益就取两端算术平均。
        double fraction = Math.Log(hz/curve.X[low])/Math.Log(curve.X[high]/curve.X[low]);
        return curve.Y[low]+fraction*(curve.Y[high]-curve.Y[low]);
    }
}

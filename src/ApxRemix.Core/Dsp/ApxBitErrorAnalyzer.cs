// ============================================================================
// 《模块导读：ApxBitErrorAnalyzer.cs —— 数字音频接口误码率（Bit Test）自同步分析器》
//
// 1. 模块定位（上游 / 下游）：
//    - 上游：数字音频接收口（AES3 / S/PDIF / I²S / TDM / HDMI 压缩流）采集到的 32-bit 高位对齐整数 PCM 流，
//      发送端对应 SignalGeneratorDsp.Routing.cs 中的 BitTest / WalkingOnes / WalkingZeros 或本类 GenerateLfsrStream。
//    - 下游：GetReading 向上层汇报每通道的“本周期/累计收字数、本周期/累计错字数、活动位掩码与最新字”。
//    - 与 DigitalWordMeter 的区别：DigitalWordMeter 需要外部同步提供参考数组；而本类实现**盲自同步检测**——
//      接收端不需要提前知道发端种子或延迟了多少个样本，仅凭前后相邻两个样本之间的递推规律即可即时抓出任何误码！
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直观类比：想象发端按“斐波那契规律”不断报数，收端不需要知道发端从第几个数开始报，
//      只要收到前一个数，就能用同一条递推公式算出“下一个数应该是什么”，对不上就立刻亮误码红灯。
//    - 数学模型（32 位 Galois LFSR 与多图样联合判定）：
//      (a) LFSR 递推（多项式 P = 0x8C76EF00，对应 24-bit 0x8C76EF 左移 8 位）：
//          将上一有效样本与被 bitMask 截断的低位余数拼接恢复 32 位全状态 fullPrev，
//          若最高位 bit 31 为 1，则 next = (fullPrev << 1) XOR P，否则 next = fullPrev << 1；
//          将 next 的低位存回 _maskedRemainder，高位与当前输入 curr 比对。
//      (b) 联合兼容规则：除 LFSR 外，还自动放行 5 种标准等差斜坡（NextRamp）、
//          Walking Ones（单 1 相邻位移动）与 Walking Zeros（单 0 相邻位移动），
//          并把“连续 10 个全 0”或“连续全 1 卡死”强制判为误码。
//
// 3. 初学者推荐阅读顺序：
//    (1) 先看 Reset 中 _periodSamples[i] = -20 的 20 样本锁定预热期；
//    (2) 再精读核心方法 ProcessSampleUnlocked（90~137 行），重点看 _maskedRemainder 如何跨截断位宽保真 LFSR；
//    (3) 最后看 GenerateLfsrStream 与底部的位运算工具（SWAR 并行 Popcount CountBits 与 Walking 判定）。
// ============================================================================
namespace ApxRemix.Core.Dsp;

/// <summary>
/// APx500 10.0.0.17 数字接口误码率（Bit Test）分析器独立复刻（对齐 <c>AudioPrecision.Processing.Measurements.BitTest.BitErrorMeasurement</c>）。
/// 支持 32 位 LFSR（多项式 0x8C76EF00 = -1938362624）、Walking Ones/Zeros、5 种等差计数斜坡、全 0/全 1 卡死检出及多码流帧边界偏移。
/// </summary>
public sealed class ApxBitErrorAnalyzer
{
    // 最大支持 16 通道并行检测（覆盖立体声 AES3、8 通道 HDMI/TDM 与 16 通道多轨接口）。
    public const int MaxChannels = 16;
    // 32 位 LFSR 反馈多项式（与 SignalGeneratorDsp.Routing.cs 中的 24 位掩码 0x8C76EF 左移 8 位完全一致）。
    private const int LfsrPolynomial = unchecked((int)0x8C76EF00); // -1938362624

    // ---- 逐通道跨块持久状态（全部由 _sync 锁保护，仅在 Reset() 时整体清空；周期数组在 GetReading() 后清零）----
    private readonly int[] _maskedRemainder = new int[MaxChannels]; // 上一次 LFSR 预测被 bitMask 遮掉的低位余数，用于下步无损恢复 32 位状态
    private readonly int[] _zeroStreak = new int[MaxChannels];      // 连续收到全 0 样本的计数（>= 10 判定为线路静音/断链故障）
    private readonly int[] _prevSample = new int[MaxChannels];      // 上一个掩码后样本（兼作 GetReading 的最新 dataBits 输出）
    private readonly int[] _totalSamples = new int[MaxChannels];    // 自上次 Reset() 以来的累计有效样本总数
    private readonly int[] _totalErrors = new int[MaxChannels];     // 自上次 Reset() 以来的累计错误样本总数
    private readonly int[] _periodSamples = new int[MaxChannels];   // 当前报告周期内的样本计数（复位初值 -20 表示 20 样本自同步预热期）
    private readonly int[] _periodErrors = new int[MaxChannels];    // 当前报告周期内的错误样本计数
    private readonly int[] _activeBits = new int[MaxChannels];      // 当前报告周期内发生过 0/1 翻转的位掩码
    private readonly object _sync = new();                          // 并发锁：保护采集线程写入与 UI 线程读取 GetReading

    public ApxBitErrorAnalyzer()
    {
        Reset();
    }

    // 复位所有通道统计并将 _periodSamples 设为 -20：
    // 为什么是 -20？因为刚启动或切换位宽时，前若干样本可能处于硬件缓冲切换过渡期且 _maskedRemainder 尚未对齐，
    // 跳过前 20 个样本不计入误码，待 LFSR 移位寄存器自然刷新稳定后再开始正式统计。
    public void Reset()
    {
        lock (_sync)
        {
            Array.Clear(_maskedRemainder);
            Array.Clear(_zeroStreak);
            Array.Clear(_prevSample);
            Array.Clear(_totalSamples);
            Array.Clear(_totalErrors);
            Array.Clear(_periodErrors);
            Array.Clear(_activeBits);
            for (int i = 0; i < MaxChannels; i++) _periodSamples[i] = -20;
        }
    }

    // 批量处理交织（Interleaved）多通道整数样本流。
    // streamType 对应不同数字接口封装帧的有效载荷起止范围（如 0 = 普通 PCM 全帧；1 / 11..13 / 17 = 特定压缩码流包头/包尾避让区间，
    // 其中 pd >> 4 是从 IEC 61937 载荷长度字段 Pd 换算出的 16-bit 字边界）。
    public void ProcessSamples(ReadOnlySpan<int> samples, ReadOnlySpan<int> bitMask, ReadOnlySpan<int> bitDepth,
        int numChannels, int streamType = 0, int pc = 0, int pd = 0)
    {
        if (samples.IsEmpty || numChannels <= 0) return;
        int start, end;
        switch (streamType)
        {
            case 1:
                start = 147;
                end = 258;
                break;
            case 11:
            case 12:
            case 13:
                start = 46;
                end = (pd >> 4) - 1;
                break;
            case 17:
                start = 1028;
                end = 2819;
                break;
            default:
                start = 0;
                end = samples.Length - 1;
                break;
        }
        end = Math.Min(end, samples.Length - 1);
        if (start > end) start = 0;

        lock (_sync)
        {
            for (int i = start; i <= end; i++)
            {
                int ch = i % numChannels;
                ProcessSampleUnlocked(samples[i], ch, bitMask[ch], bitDepth[ch]);
            }
        }
    }

    public void ProcessSample(int sample, int channel, int bitMask, int bitDepth)
    {
        lock (_sync)
        {
            ProcessSampleUnlocked(sample, channel, bitMask, bitDepth);
        }
    }

    // 单样本核心校验逻辑（调用前必须已持有 _sync 锁）：
    //   参数：curr 为 32 位高位对齐整数样本，bitMask 为有效高位掩码（如 24-bit 对应 0xFFFFFF00，16-bit 对应 0xFFFF0000），
    //         bitDepth 为有效位宽（如 16 或 24）。
    //   判定优先级：
    //     1) 更新位活动掩码并基于 fullPrev 推算下一步 LFSR 期望值 predicted；
    //     2) 连续 10 个全 0 -> 判错（断链/静音）；
    //     3) 相邻两字完全相等 -> 若卡死在全 1（bitMask）则判错，否则允许（例如 Walking 多样本停留 repeat > 1 或合法常量）；
    //     4) 匹配 LFSR 预测值，或匹配 5 种标准测试斜坡之一 -> 判对返回；
    //     5) 前后均为单 1 且位位置相邻（含 MSB<->LSB 回绕）或均为单 0 且相邻 -> 判对返回；
    //     6) 以上皆不满足 -> 记录一次误码。
    private void ProcessSampleUnlocked(int curr, int ch, int bitMask, int bitDepth)
    {
        curr &= bitMask;
        _periodSamples[ch]++;
        int prev = _prevSample[ch];
        _prevSample[ch] = curr;
        _activeBits[ch] |= curr ^ prev;

        // 将上一次被 bitMask 裁掉的低位拼回 prev，重建 32 位完整移位状态，再执行一步 Galois 左移异或。
        int fullPrev = prev | _maskedRemainder[ch];
        bool msb = (unchecked((uint)fullPrev) & 0x80000000u) == 0x80000000u;
        int predicted = fullPrev << 1;
        if (msb) predicted ^= LfsrPolynomial;
        _maskedRemainder[ch] = predicted & ~bitMask;
        predicted &= bitMask;

        _zeroStreak[ch] = curr == 0 ? _zeroStreak[ch] + 1 : 0;
        if (_zeroStreak[ch] >= 10)
        {
            RecordError(ch);
            return;
        }
        if (curr == prev)
        {
            if (curr == bitMask) RecordError(ch);
            return;
        }

        if ((predicted ^ curr) == 0
            || NextRamp(prev, 1020067840, 33488896, 24576000) == curr
            || NextRamp(prev, 1019805696, 0, 65536) == curr
            || NextRamp(prev, -1020067840, 16711680, 16646144) == curr
            || NextRamp(prev, -1019936768, 4128768, 1572864) == curr
            || NextRamp(prev, 1019936768, 0, 65536) == curr)
        {
            return;
        }

        if (IsSingleBit(prev) && IsSingleBit(curr))
        {
            if (IsAdjacentWalkingBit(prev, curr, bitDepth)) return;
        }
        else if (IsSingleZero(prev, bitMask) && IsSingleZero(curr, bitMask)
            && IsAdjacentWalkingZero(prev, curr, bitDepth, bitMask))
        {
            return;
        }

        RecordError(ch);
    }

    // 仅在跳过前 20 个预热样本（_periodSamples[ch] > 0）后才累加本周期误码数。
    private void RecordError(int ch)
    {
        if (_periodSamples[ch] > 0) _periodErrors[ch]++;
    }

    // 原子快照读取：将本周期计数并入自 Reset() 以来的总计数，复制输出数组后立即清空周期计数器（_period* 与 _activeBits）。
    // 易踩坑点：每次调用 GetReading 都会“消费并清零”本周期的 bitErrors / bitsReceived / activeBits，
    //           但不会影响 totalBitErrors / totalBitsReceived 与 LFSR 同步状态。
    public void GetReading(int numValidChannels, out int[] activeBits, out int[] dataBits,
        out int[] bitErrors, out int[] bitsReceived, out int[] totalBitErrors, out int[] totalBitsReceived)
    {
        lock (_sync)
        {
            for (int i = 0; i < numValidChannels; i++)
            {
                if (_periodSamples[i] > 0)
                {
                    _totalSamples[i] += _periodSamples[i];
                    _totalErrors[i] += _periodErrors[i];
                }
            }
            activeBits = new int[numValidChannels];
            dataBits = new int[numValidChannels];
            bitErrors = new int[numValidChannels];
            bitsReceived = new int[numValidChannels];
            totalBitErrors = new int[numValidChannels];
            totalBitsReceived = new int[numValidChannels];

            Array.Copy(_periodErrors, bitErrors, numValidChannels);
            if (numValidChannels > 0 && _periodSamples[0] > 0)
                Array.Copy(_periodSamples, bitsReceived, numValidChannels);
            Array.Copy(_totalSamples, totalBitsReceived, numValidChannels);
            Array.Copy(_totalErrors, totalBitErrors, numValidChannels);
            Array.Copy(_activeBits, activeBits, numValidChannels);
            Array.Copy(_prevSample, dataBits, numValidChannels);

            Array.Clear(_periodErrors);
            Array.Clear(_periodSamples);
            Array.Clear(_activeBits);
        }
    }

    /// <summary>生成与 APx BitTest 校验器完全匹配的 32 位 LFSR 伪随机码流（高位对齐 bitMask）。</summary>
    public static int[] GenerateLfsrStream(int sampleCount, int seed = 0x12345600, int bitMask = unchecked((int)0xFFFFFF00))
    {
        var output = new int[sampleCount];
        int state = seed == 0 ? 0x12345600 : seed;
        for (int i = 0; i < sampleCount; i++)
        {
            output[i] = state & bitMask;
            bool msb = (unchecked((uint)state) & 0x80000000u) == 0x80000000u;
            state <<= 1;
            if (msb) state ^= LfsrPolynomial;
        }
        return output;
    }

    // 经典的 SWAR（SIMD Within A Register）无分支汉明重量（Popcount）：统计 32 位整数中“1”的个数。
    // 通过 5 级树形分治求和（每 2/4/8/16/32 位相邻累加），在常数时间内算出置位数。
    public static int CountBits(int sample)
    {
        uint v = unchecked((uint)((sample & 0x55555555) + ((sample & -1431655766) >>> 1)));
        v = (v & 0x33333333u) + ((v & 0xCCCCCCCCu) >> 2);
        v = (v & 0x0F0F0F0Fu) + ((v & 0xF0F0F0F0u) >> 4);
        v = (v & 0x00FF00FFu) + ((v & 0xFF00FF00u) >> 8);
        return (int)((v & 0xFFFFu) + ((v & 0xFFFF0000u) >> 16));
    }

    // 若 singleBit = 2^k，则 singleBit - 1 低 k 位全为 1，CountBits(singleBit - 1) 恰好给出位索引 k（0..31）。
    private static int BitPosition(int singleBit) => CountBits(singleBit - 1);
    // 判断是否为 2 的幂（最多只有 1 个置位比特；注：0 也满足，但在上游已由 zeroStreak/curr==prev 过滤）。
    private static bool IsSingleBit(int value) => (value & (value - 1)) == 0;
    // 取反并按有效位掩码截断后只剩单 1，即原字在有效位宽内恰好只有 1 个 0（Walking Zeros 特征）。
    private static bool IsSingleZero(int value, int bitMask) => IsSingleBit(~value & bitMask);

    // 判定 Walking Ones 的相邻步进：允许左移 1 位、右移 1 位，或在最高位（bit 31）与最低有效位（32 - bitDepth）间首尾回绕。
    private static bool IsAdjacentWalkingBit(int prev, int curr, int bitDepth)
    {
        int p = BitPosition(prev);
        int c = BitPosition(curr);
        int lsbPos = 32 - bitDepth;
        return c == p - 1 || c == p + 1 || (c == 31 && p == lsbPos) || (c == lsbPos && p == 31);
    }

    private static bool IsAdjacentWalkingZero(int prev, int curr, int bitDepth, int bitMask) =>
        IsAdjacentWalkingBit(~prev & bitMask, ~curr & bitMask, bitDepth);

    // 等差计数斜坡递推：每次加固定步长 step（允许 32 位补码回绕），若命中协议保留字（(val & mask) == skipVal）则自动跳过。
    private static int NextRamp(int prev, int step, int mask, int skipVal)
    {
        int val = prev;
        do
        {
            val = unchecked(val + step);
        }
        while ((val & mask) == skipVal);
        return val;
    }
}

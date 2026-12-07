// ============================================================================
// 《模块导读》ApxLoopbackOutputMixer.cs — ASIO 输出量化、TPDF 抖动与多格式字节打包器
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：AsioAudioEngine 与 ApxLoopbackAudioEngine（在每次音频回调送出激励前调用 EncodeOutput）。
//    - 下游：写出小端字节流到原生 ASIO 驱动缓冲或 IPC 管道，直达声卡 DAC / 数字回环接口。
//    - 解决的问题：把浮点归一化激励样本（线性 FS，[-1.0, +1.0]）按目标端口的位宽（16/18/20/24/32/64 bit）
//      执行量化、可选的三角概率密度抖动（TPDF Dither）或无损直通位型打包，精确复现 APx500 10.0 输出混音级。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 直接把高精度正弦波截断成 16 位整数时，微小误差会随信号周期重复，在频谱上长出一排刺眼的谐波失真尖峰；
//      抖动（Dither）就像在截断前撒入一层极微弱、宽度恰好 2 LSB 的三角形随机“白沙”，它把与信号相关的失真尖峰
//      彻底打散成平滑、与信号无关的低底噪，从而在高分辨率 FFT 中把小信号保真地还原出来。
//    - TPDF 抖动公式：取两个独立均匀分布伪随机数 U1、U2，作差 d = (U2 - U1) + 0.5 LSB，
//      相加后再截断低 (32 - depth) 位，使得量化误差的均值与方差均与输入信号解耦。
//
// 3. 推荐阅读顺序：
//    Supports / OutputDepth（格式能力与 24 位上限） -> Encode（量化/抖动/打包主循环） -> NextDither（双 LCG 生成 TPDF）。
// ============================================================================
using System.Buffers.Binary;

namespace ApxRemix.Core.Audio;

// APx500 10.0.0.17 shares its ASIO dither state between formats, channels and callbacks.
// 关键行为说明：原版 APx500 的 ASIO 输出抖动伪随机数发生器是一个全局共享状态，
// 跨声道、跨回调甚至跨端口格式持续推进，因此本类通过静态单例 Shared + 互斥锁维护一致的随机序列位置。
internal sealed class ApxLoopbackOutputMixer
{
    private const double Q31 = 2147483648d;
    // 进程级共享混音实例，用于在锁保护下维护全局 TPDF 抖动状态（_a, _b）。
    private static readonly ApxLoopbackOutputMixer Shared = new();
    private static readonly AsioPcmFormat LoopbackFormat = new(4, 32, false, false);

    // 双线性同余发生器（LCG）内部状态：跨所有音频回调与通道持续演进，不随单帧复位。
    // 初始种子 _a = 1、_b = 2 均为奇数，配合下方的奇数乘子可保证模 2^32 下的长周期无退化。
    private uint _a = 1, _b = 2;

    // 为 Chirp 扫频应用与实时 ASIO 发生器一致的 Q31 定点增益量化（零直流偏置）。
    internal static double[] ApplyChirpGain(double[] samples, double amplitude) =>
        ApxAsioGain.FromLinear(amplitude, 0).PrepareChirp(samples, amplitude, 0);

    // 判断指定原生 ASIO 格式是否走 APx 专用混音/抖动快路径（仅涵盖小端浮点与小端 16~32 位整型）。
    // 大端（BigEndian）或非常规格式会回退到 AsioPcmFormat.Encode。
    public static bool Supports(AsioPcmFormat format) => !format.BigEndian && format switch
    {
        { Floating: true, Bytes: 4, BitDepth: 32 } or { Floating: true, Bytes: 8, BitDepth: 64 } => true,
        { Floating: false, Bytes: 2, BitDepth: 16 } or { Floating: false, Bytes: 3, BitDepth: 24 } => true,
        { Floating: false, Bytes: 4, BitDepth: 16 or 18 or 20 or 24 or 32 } => true,
        _ => false
    };

    // 返回输出量化所采用的有效位宽（单位：bit）。
    // 即使硬件端口是 32 位整型或 32/64 位浮点，APx 的 ASIO 混音输出也以 24 位作为量化与抖动目标位深。
    public static int OutputDepth(AsioPcmFormat format) =>
        Supports(format) ? Math.Min(24, format.BitDepth) : format.BitDepth;

    // 线程安全入口：供各 ASIO 引擎回调调用，在 Shared 锁内顺序执行编码并推进共享抖动状态。
    // 参数：
    //   format      — 目标物理通道的原生 ASIO 采样格式；
    //   samples     — 待输出样本（线性 FS，[-1.0, +1.0]）；
    //   destination — 目标原生字节缓冲（长度须 >= samples.Length * format.Bytes）；
    //   dither      — 是否叠加 TPDF 抖动；
    //   direct      — true 表示“逐比特直通模式”（如 BitTest/Walking/ConstantValue），跳过抖动与舍入。
    public static void EncodeOutput(AsioPcmFormat format, ReadOnlySpan<double> samples,
        Span<byte> destination, bool dither, bool direct = false)
    {
        lock (Shared) Shared.Encode(format, samples, destination, dither, direct);
    }

    // 便捷重载：按默认 32 位小端整型回环格式编码。
    public void Encode(ReadOnlySpan<double> samples, Span<byte> destination, bool dither) =>
        Encode(LoopbackFormat, samples, destination, dither);

    // 单声道核心编码循环：线性 FS double -> Q31 定点 -> 可选 TPDF 抖动/四舍五入 -> 原生字节序写入。
    public void Encode(AsioPcmFormat format, ReadOnlySpan<double> samples, Span<byte> destination,
        bool dither, bool direct = false)
    {
        if (destination.Length < checked(samples.Length * format.Bytes))
            throw new ArgumentException("Output buffer is too short.", nameof(destination));
        if (!Supports(format))
        {
            format.Encode(samples, destination);
            // The original MSB dispatch leaves its destination untouched after its common
            // dither stage. Preserve the next supported port's PRNG position in mixed streams.
            // 混合格式流中，即使当前端口走了回退分支，也要按样本数推进共享 PRNG，
            // 防止后续支持端口的抖动序列发生相位错位。
            if (dither && !direct)
                for (int i = 0; i < samples.Length; i++) NextDither(24);
            return;
        }

        int depth = OutputDepth(format);
        // shift 为 32 位 Q31 字中需要被截断的低位比特数（例如 24 位时 shift = 8，16 位时 shift = 16）。
        int shift = 32 - depth;
        for (int i = 0; i < samples.Length; i++)
        {
            // 非有限数（NaN/Infinity）按静音 0 处理，其余钳位在数字满幅 [-1.0, +1.0]。
            double sample = double.IsFinite(samples[i]) ? Math.Clamp(samples[i], -1, 1) : 0;
            // 放大到 Q31 有符号 32 位整数空间 [-2^31, 2^31 - 1]。
            long word = Math.Clamp((long)Math.Round(sample * Q31), int.MinValue, int.MaxValue);
            if (!direct)
            {
                // 非直通音频：开启抖动时加 TPDF 随机偏移，关闭抖动时加半个最低有效位（1 << (shift - 1)）实现就近舍入。
                int rounding = dither ? NextDither(depth) : 1 << (shift - 1);
                // The original mixer adds in a 32-bit register, then masks. On a narrow port
                // a positive near-full-scale value can wrap to the most negative output word.
                // 先在 32 位整数寄存器中相加，再算术右移、左移清除低 shift 位，精确对齐原版定点量化行为。
                word = unchecked((int)(word + rounding)) >> shift << shift;
            }

            var output = destination.Slice(i * format.Bytes, format.Bytes);
            if (format.Floating)
            {
                // 浮点端口：将量化/抖动后的 Q31 字重新除以 2^31 还原为 IEEE 754 小端单精度或双精度浮点。
                if (format.Bytes == 8) BinaryPrimitives.WriteDoubleLittleEndian(output, word / Q31);
                else BinaryPrimitives.WriteSingleLittleEndian(output, (float)(word / Q31));
            }
            else
            {
                // Direct bit patterns clear unused high container bits. Scaled samples sign-extend.
                // 整型端口需把高位左对齐的 32 位字右移到目标端口的右对齐有效位域（例如 24-in-32 需右移 8 位）：
                //   - direct = true（数字位图案）：使用无符号逻辑右移（(uint)word >> ...），高位补 0 不污染未使用位；
                //   - direct = false（音频信号） ：使用有符号算术右移（word >> ...），保持二进制补码符号扩展。
                int value = direct ? (int)((uint)word >> (32 - format.BitDepth)) : (int)(word >> (32 - format.BitDepth));
                switch (format.Bytes)
                {
                    case 2: BinaryPrimitives.WriteInt16LittleEndian(output, (short)value); break;
                    case 3:
                        // 紧凑 24 位小端（3 字节）：低 16 位用 WriteUInt16LittleEndian，高 8 位写入第 3 字节。
                        BinaryPrimitives.WriteUInt16LittleEndian(output, (ushort)value);
                        output[2] = (byte)(value >> 16);
                        break;
                    case 4: BinaryPrimitives.WriteInt32LittleEndian(output, value); break;
                }
            }
        }
    }

    // 在无需实际编码的场合手动推进指定帧数的抖动 PRNG 状态（用于测试或通道对齐）。
    internal void AdvanceDither(int depth, int frames)
    {
        for (int i = 0; i < frames; i++) NextDither(depth);
    }

    // 生成单个 TPDF（三角概率密度）抖动加数（处于 Q31 字的待截断低位区间）。
    // 数学原理：
    //   1) _a、_b 分别按两个互不相关的经典奇数乘子更新，各自近似 [0, 2^32) 均匀分布；
    //   2) (_b >> 2) - (_a >> 2) 为两独立均匀变量之差，服从对称三角分布（TPDF），范围 (-2^30, +2^30)；
    //   3) 加 536870912（= 2^29，对应 +0.5 LSB 偏置）后再算术右移 (depth - 2) 位，
    //      得到峰峰值恰为 2 个量化步长（2 LSB）的 TPDF 抖动值，加到 word 上截断即可完全消除低电平谐波失真。
    private int NextDither(int depth)
    {
        _a = unchecked(_a * 1812433253u);
        _b = unchecked(_b * 1566083941u);
        return ((int)(_b >> 2) - (int)(_a >> 2) + 536870912) >> (depth - 2);
    }
}

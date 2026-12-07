// ============================================================================
// 《模块导读》AsioBufferSize.cs — ASIO 缓冲帧长（Buffer Size）合法化与步长对齐算法
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：AsioAudioEngine（直连注册驱动）、ApxLoopbackHost（32 位独立宿主）与 AsioBufferLimits（UI 配置）。
//    - 下游：输出最终传给原生 IASIO::createBuffers() 的每块帧数 N（单位：samples / frames per channel）。
//    - 解决的问题：不同声卡的 ASIO 驱动对缓冲大小有不同的硬件 DMA 约束（有的只允许 2 的幂次，
//      有的按固定步长递增，有的完全固定不可调）；本模块按 Steinberg ASIO 规范把用户请求对齐为合法帧数。
//
// 2. 直观类比与数学模型（具象消退）：
//    - 可以把 ASIO 缓冲块想象成“一趟班车的座位数”：座位越少（如 64 帧），发车越频繁、往返延迟越低
//      （64 / 48000 ≈ 1.33 ms），但 CPU 响应中断的时间预算越紧张；座位越多（如 1024 帧），越稳但延迟高。
//    - ASIO 驱动通过 getBufferSize 返回四元组 (min, max, preferred, granularity)：
//        * granularity == -1 ：允许的缓冲大小呈 2 的幂次递增，即 N_k = min * 2^k（如 64, 128, 256, 512）；
//        * granularity >  0  ：允许的缓冲大小呈等差数列递增，即 N_k = min + k * granularity；
//        * granularity == 0  ：驱动缓冲大小固定（通常 min == max），只能使用 preferred。
//
// 3. 推荐阅读顺序：
//    Activate（开流前边界核验与默认回退） -> Select（按 granularity 向上吸附到合法帧长）。
//    注意：本文件同时被 .NET 8 主内核与 32 位 .NET Framework 4.x 宿主编译，保持 C# 兼容语法。
// ============================================================================
using System;

namespace ApxRemix.Core.Audio
{
    // Shared by the registered-driver engine and its 32-bit software-loopback host.
    internal static class AsioBufferSize
    {
        // 在真正调用 createBuffers 开流前，校验驱动上报的四元组是否自洽，并确定最终生效帧数 N（单位：samples）。
        // 规则：
        //   - 若驱动回报非法区间（min <= 0 或 max < min 或 preferred 不在 [min, max]），立刻报错防崩溃；
        //   - requested == 0 表示用户选择“跟随驱动默认（Preferred）”，直接采用 preferred；
        //   - 否则将 requested 钳位在 [min, max] 之间。
        public static int Activate(int requested, int min, int max, int preferred)
        {
            if (min <= 0 || max < min || preferred < min || preferred > max)
                throw new InvalidOperationException("The ASIO driver reported inconsistent buffer sizes.");
            if (requested == 0) return preferred;
            return Math.Max(min, Math.Min(requested, max));
        }

        // 将用户请求的帧长 requested（单位：samples）向上吸附到满足驱动 granularity 约束的最近合法值。
        // 初学者易踩坑细节：
        //   等差步长分支使用了无浮点误差的整数向上取整公式：ceil((requested - min) / g) = (requested - min + g - 1) / g，
        //   并刻意提升为 long 运算，防止大帧长或大步长相加时发生 32 位有符号整数溢出。
        public static int Select(int requested, int min, int max, int preferred, int granularity)
        {
            if (requested <= min) return min;
            if (requested >= max) return max;
            long size = min;
            if (granularity == -1)
            {
                // 2 的幂次步进：从 min 开始不断乘 2，直到 >= requested。
                while (size < requested) size *= 2;
            }
            else if (granularity > 0)
            {
                // 线性步进：从 min 起按 granularity 整数倍向上取整。
                size += ((requested - min + (long)granularity - 1) / granularity) * granularity;
            }
            else
            {
                // Fixed-size drivers normally give min == max. Use their preferred size
                // if both the step and the advertised nontrivial range cannot be honored.
                return preferred;
            }
            return (int)Math.Min(size, max);
        }
    }
}

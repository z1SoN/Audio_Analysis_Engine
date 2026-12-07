// ============================================================================
// 《模块导读》AsioClockNative.cs — 原生 COM IASIO 虚函数表直调时钟源查询
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：AsioClockControls（借用 NAudio 内部 COM 指针）。
//    - 下游：直接调用声卡 ASIO COM 对象的原生虚函数 IASIO::getClockSources()，返回硬件时钟源清单。
//    - 解决的问题：NAudio 2.2.1 封装的 GetClockSources 签名缺失输出数组参数，无法直接读取时钟列表；
//      本文件通过 COM 虚函数表（VTable）第 15 号槽位直接完成原生互操作，且同时兼容 x86 与 x64 Windows ABI。
//
// 2. 直观类比与底层契约（具象消退）：
//    - 专业声卡往往有多个“节拍器”可选（例如内部晶振 Internal、外部 Word Clock、SPDIF/ADAT 数字输入时钟），
//      测量前必须明确以谁的采样时钟为准，否则收发端会因时钟漂移发生丢样或频偏。
//    - COM 对象内存布局：driver 指针指向对象实例，对象首地址存着指向 VTable 的指针（vptr），
//      vptr + 15 * IntPtr.Size 处即 IASIO::getClockSources 的原生函数入口地址。
//    - Windows 平台上 C/C++ 的 long 无论在 32 位还是 64 位下均固定占 4 字节（对应 C# 的 int），
//      因此 Source 结构体采用 Pack = 4 顺序布局即可在两个架构上完全对齐原版 ASIOClockSource。
//
// 3. 推荐阅读顺序：
//    Source（原生结构体布局） -> Read（VTable 查表 + 非托管缓冲读取）。
// ============================================================================
using System;
using System.Runtime.InteropServices;

namespace ApxRemix.Core.Audio
{
    // ASIO uses 32-bit longs on both Windows ABIs.
    internal static class AsioClockNative
    {
        // 精确对应 Steinberg ASIO SDK 中的 C 结构体 ASIOClockSource（总长 4*4 + 32 = 48 字节）：
        // - Index   ：驱动分配的时钟源索引号（传给 setClockSource 时使用）；
        // - Channel ：关联的输入通道索引（若为内部时钟则通常为 -1）；
        // - Group   ：关联的通道组号；
        // - Current ：ASIOBool（非 0 表示当前正在使用的主时钟）；
        // - Name    ：定长 32 字节 ANSI 字符串（时钟源显示名称，如 "Internal"）。
        [StructLayout(LayoutKind.Sequential, Pack = 4, CharSet = CharSet.Ansi)]
        internal struct Source
        {
            internal int Index, Channel, Group, Current;
            [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)] internal string Name;
        }

        // IASIO 接口在 Windows x86 上使用 ThisCall 调用约定（this 指针放 ECX 寄存器而非栈上）；
        // 在 x64 上 Windows 统一使用 x64 ABI，声明 ThisCall 可同时正确适配 32 位宿主与 64 位主进程。
        [UnmanagedFunctionPointer(CallingConvention.ThisCall)]
        private delegate int GetSources(IntPtr driver, IntPtr sources, ref int capacity);

        // 读取已初始化 COM 驱动对象（driver = IASIO*）的全部可用时钟源。
        // 调用步骤：
        //   1) 两级解引用获取 VTable 槽 15（前 3 槽 0..2 为 IUnknown，槽 15 为 IASIO::getClockSources）；
        //   2) 在非托管堆上分配可容纳 256 个 Source 的连续内存 buffer（防止驱动写入时受 GC 移动影响）；
        //   3) 调用原生函数，返回 0（ASE_OK）后将有效 count 条记录逐一封送回托管 Source[]，并在 finally 释放非托管内存。
        internal static Source[] Read(IntPtr driver)
        {
            const int capacity = 256;
            var entry = Marshal.ReadIntPtr(Marshal.ReadIntPtr(driver), 15 * IntPtr.Size);
            var getSources = (GetSources)Marshal.GetDelegateForFunctionPointer(entry, typeof(GetSources));
            int size = Marshal.SizeOf(typeof(Source));
            var buffer = Marshal.AllocHGlobal(size * capacity);
            try
            {
                int count = capacity;
                if (getSources(driver, buffer, ref count) != 0 || count < 0 || count > capacity)
                    return new Source[0];
                var clocks = new Source[count];
                for (int i = 0; i < count; i++)
                    clocks[i] = Marshal.PtrToStructure<Source>(IntPtr.Add(buffer, i * size));
                return clocks;
            }
            finally { Marshal.FreeHGlobal(buffer); }
        }
    }
}

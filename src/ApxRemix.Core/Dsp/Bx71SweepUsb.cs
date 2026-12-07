// ============================================================================
// 《模块导读》Dsp/Bx71SweepUsb.cs —— BX71 扫频分析板的 WinUSB 底层驱动封装与板内复数乘法通道
// ============================================================================
// 【在内核中的定位】
// - 上游：Bx71Sweep（发送命令 2~6 的 JSON-RPC 分块流）以及需要硬件板执行复数乘法（命令 1）的调用方。
// - 下游：Windows 原生配置管理器（cfgmgr32.dll）与 WinUSB 驱动接口（winusb.dll / kernel32.dll）。
// - 解决的核心问题：按固定设备接口 GUID 发现唯一连接的 BX71 USB 设备，提供线程互斥的“写 Bulk OUT -> 读 Bulk IN”
//   同步收发原语，并实现专门的命令码 1（批量复数乘法）二进制帧封装。
//
// 【直观类比 -> 传输契约】
// - 如果说 Bx71Sweep 是“物流装箱调度员”，Bx71SweepUsb 就是“单车道专线货车司机”：
//   同一时间只允许一辆车（DeviceLock 信号量 = 1）占用 USB 管道，一次请求必有一次完整回执，绝不并发交错。
// - 命令码 1（Product = 1 / ProductReply = 0x8001）：
//   输入 rows 每 4 个 double 组成一行（两个复数 (ar, ai, br, bi)，共 32 字节），
//   板端逐行算完复数乘积后返回每行 2 个 double（(cr, ci)，共 16 字节），每次最多批量 32768 行（1 MiB）。
//
// 【初学者推荐阅读顺序】
// 1. 先看 WithDevice()：了解为何必须用 SemaphoreSlim(1) 串行化硬件访问并在每次会话结束立即释放句柄；
// 2. 再看 Exchange()：对照 BXS1 24 字节帧头，看清 32 字节输入行如何对应 16 字节输出行；
// 3. 最后看 UsbDevice 内部类：掌握 Windows 设备接口枚举（GUID）→ CreateFileW → WinUsb_Initialize → Bulk 收发。
// ============================================================================
using System.Buffers.Binary;
using System.ComponentModel;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace ApxRemix.Core.Dsp;

/// <summary>BX71 的独占 WinUSB 通道及板内复数乘法协议。</summary>
internal static class Bx71SweepUsb
{
    // 单帧最多打包 32768 行复数对（32768 * 32 B = 1 MiB 上行，512 KiB 下行）
    private const int MaxRows = 32768;
    // BXS1 固定帧头长度（字节）
    private const int HeaderSize = 24;
    // 命令码 1：板内批量复数乘法请求；0x8001 为对应的板端成功应答命令码
    private const ushort Product = 1;
    private const ushort ProductReply = 0x8001;
    // 进程级独占设备信号量（容量 1，跨所有调用保持）：防止多线程同时打开同一 WinUSB 管道导致帧交错或共享冲突
    private static readonly SemaphoreSlim DeviceLock = new(1);
    // 复数乘法请求的递增事务号（线程安全），用于校验回包是否属于当前请求
    private static int nextRequest;

    // 独占打开 BX71 WinUSB 设备，执行传入的回调 operation，并在退出（含异常）时确保关闭设备与释放锁。
    internal static T WithDevice<T>(Func<Func<byte[], int, byte[]>, T> operation, CancellationToken token)
    {
        DeviceLock.Wait(token);
        try
        {
            using var device = new UsbDevice();
            return operation(device.Transact);
        }
        finally
        {
            DeviceLock.Release();
        }
    }

    // 批量复数乘法硬件卸载通道（命令码 1）：
    // - rows：长度必为 4 的倍数，每行 [ar, ai, br, bi] 占 32 字节（IEEE-754 小端双精度）；
    // - 返回值：长度 rows.Length / 2，每行 [cr, ci] 占 16 字节。
    // 【初学者易踩坑】注意下方在 transact(...) 发出后才再次检查 token.ThrowIfCancellationRequested()：
    // 一旦请求已写入 USB 总线，必须等板端把对应的应答帧读干净再取消，否则残留字节会留在 Bulk IN 缓冲区，
    // 污染下一次测量事务的帧边界！
    // The test transport runs this exact framing code against the board daemon over stdio.
    internal static double[] Exchange(double[] rows, CancellationToken token, Func<byte[], int, byte[]> transact)
    {
        ArgumentNullException.ThrowIfNull(rows);
        if (rows.Length == 0 || rows.Length % 4 != 0)
            throw new ArgumentException("Expected rows of four binary64 values.", nameof(rows));
        if (!BitConverter.IsLittleEndian)
            throw new PlatformNotSupportedException("BX71 uses little-endian binary64.");
        var result = new double[rows.Length / 2];
        int totalRows = rows.Length / 4;
        for (int offset = 0; offset < totalRows; )
        {
            token.ThrowIfCancellationRequested();
            int count = Math.Min(MaxRows, totalRows - offset);
            uint id = unchecked((uint)Interlocked.Increment(ref nextRequest));
            byte[] request = new byte[HeaderSize + count * 32];
            "BXS1"u8.CopyTo(request);
            BinaryPrimitives.WriteUInt16LittleEndian(request.AsSpan(4), 1);
            BinaryPrimitives.WriteUInt16LittleEndian(request.AsSpan(6), Product);
            BinaryPrimitives.WriteUInt32LittleEndian(request.AsSpan(8), id);
            BinaryPrimitives.WriteInt32LittleEndian(request.AsSpan(12), count);
            BinaryPrimitives.WriteInt32LittleEndian(request.AsSpan(16), count * 32);
            Buffer.BlockCopy(rows, offset * 32, request, HeaderSize, count * 32);
            // Finish an in-flight request before observing cancellation so the next run starts at a frame boundary.
            int expectedBytes = HeaderSize + count * 16;
            byte[] reply = transact(request, expectedBytes);
            token.ThrowIfCancellationRequested();
            if (reply.Length < HeaderSize || !reply.AsSpan(0, 4).SequenceEqual("BXS1"u8)
                || BinaryPrimitives.ReadUInt16LittleEndian(reply.AsSpan(4)) != 1
                || BinaryPrimitives.ReadUInt16LittleEndian(reply.AsSpan(6)) != ProductReply
                || BinaryPrimitives.ReadUInt32LittleEndian(reply.AsSpan(8)) != id
                || BinaryPrimitives.ReadInt32LittleEndian(reply.AsSpan(12)) != count)
                throw new IOException("BX71 returned an invalid or stale response header.");
            uint status = BinaryPrimitives.ReadUInt32LittleEndian(reply.AsSpan(20));
            int payloadBytes = BinaryPrimitives.ReadInt32LittleEndian(reply.AsSpan(16));
            if (status != 0 && reply.Length == HeaderSize && payloadBytes == 0)
                throw new IOException($"BX71 rejected request {id} (device status {status}).");
            if (status != 0 || reply.Length != expectedBytes || payloadBytes != count * 16)
                throw new IOException("BX71 returned an invalid product response length or status.");
            Buffer.BlockCopy(reply, HeaderSize, result, offset * 16, count * 16);
            offset += count;
        }
        return result;
    }

    // 封装单个 WinUSB 设备会话的原生句柄（生命周期严格绑定在 WithDevice 的 using 块内）。
    private sealed class UsbDevice : IDisposable
    {
        // USB 端点地址约定：0x01 = 端点 1 OUT（主机->板卡），0x81 = 端点 1 IN（板卡->主机，最高位 1 表示 IN）
        private const byte BulkOut = 0x01, BulkIn = 0x81;
        // 操作系统设备文件句柄与 WinUSB 接口句柄（Dispose 时按先 WinUsb_Free 后 CloseHandle 顺序释放）
        private readonly SafeFileHandle file;
        private IntPtr usb;

        public UsbDevice()
        {
            string path = FindPath();
            // CreateFileW 标志位：0xc0000000 = GENERIC_READ|GENERIC_WRITE，share=0（独占打开），
            // creation=3 (OPEN_EXISTING)，flags=0x40000000 (FILE_FLAG_OVERLAPPED，WinUSB 初始化强制要求)
            file = CreateFileW(path, 0xc0000000, 0, IntPtr.Zero, 3, 0x40000000, IntPtr.Zero);
            try
            {
                if (file.IsInvalid || !WinUsb_Initialize(file, out usb))
                    throw UsbError("open");
                // 设置双方向 Bulk 管道传输超时为 5000 ms（policy=3 即 PIPE_TRANSFER_TIMEOUT），防止硬件挂死导致无限阻塞
                // PIPE_TRANSFER_TIMEOUT is measured in milliseconds.
                uint timeout = 5000;
                foreach (byte pipe in new[] { BulkOut, BulkIn })
                    if (!WinUsb_SetPipePolicy(usb, pipe, 3, sizeof(uint), ref timeout))
                        throw UsbError("configure timeout");
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        // 执行一次完整的同步“发请求 -> 收应答”Bulk 事务；实际收到字节数少于 expectedBytes 时按实收长度裁剪返回。
        public byte[] Transact(byte[] request, int expectedBytes)
        {
            if (!WinUsb_WritePipe(usb, BulkOut, request, (uint)request.Length, out uint written, IntPtr.Zero))
                throw UsbError("bulk OUT");
            if (written != request.Length)
                throw new IOException("BX71 incomplete USB write.");
            byte[] reply = new byte[expectedBytes];
            if (!WinUsb_ReadPipe(usb, BulkIn, reply, (uint)reply.Length, out uint received, IntPtr.Zero))
                throw UsbError("bulk IN");
            if (received != expectedBytes)
                Array.Resize(ref reply, checked((int)received));
            return reply;
        }

        public void Dispose()
        {
            if (usb != IntPtr.Zero) { WinUsb_Free(usb); usb = IntPtr.Zero; }
            file.Dispose();
        }

        // 通过 BX71 专属 WinUSB 设备接口 GUID 枚举已连接设备路径；要求恰好连接 1 块目标板。
        private static string FindPath()
        {
            Guid guid = new("5c37ba91-7e23-455a-9b61-37832e6925d4");
            // 若在两次调用之间发生热插拔，设备列表变长会返回 CR_BUFFER_SMALL (0x1a)，最多重试 3 次。
            // Re-enumeration between the two Config Manager calls can grow the MULTI_SZ.
            for (int attempt = 0; attempt < 3; attempt++)
            {
                uint rc = CM_Get_Device_Interface_List_SizeW(out uint size, ref guid, null, 0);
                if (rc != 0) throw new IOException($"BX71 device enumeration failed (CONFIGRET {rc}).");
                char[] buffer = new char[size];
                rc = CM_Get_Device_Interface_ListW(ref guid, null, buffer, size, 0);
                if (rc == 0x1a) continue; // CR_BUFFER_SMALL
                if (rc != 0) throw new IOException($"BX71 device listing failed (CONFIGRET {rc}).");
                string[] paths = new string(buffer).Split('\0', StringSplitOptions.RemoveEmptyEntries);
                if (paths.Length != 1)
                    throw new IOException(paths.Length == 0 ? "未找到 BX71 扫频 WinUSB 设备。" : "检测到多块 BX71 扫频设备，请只连接目标板。");
                return paths[0];
            }
            throw new IOException("BX71 USB devices changed during enumeration.");
        }

        private static IOException UsbError(string operation)
        {
            int error = Marshal.GetLastWin32Error();
            return new IOException($"BX71 {operation}: {new Win32Exception(error).Message} ({error}).");
        }

        [DllImport("cfgmgr32.dll", ExactSpelling = true, CharSet = CharSet.Unicode)]
        private static extern uint CM_Get_Device_Interface_List_SizeW(out uint size, ref Guid guid, string? id, uint flags);
        [DllImport("cfgmgr32.dll", ExactSpelling = true, CharSet = CharSet.Unicode)]
        private static extern uint CM_Get_Device_Interface_ListW(ref Guid guid, string? id, [Out] char[] buffer, uint size, uint flags);
        [DllImport("kernel32.dll", ExactSpelling = true, CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern SafeFileHandle CreateFileW(string path, uint access, uint share, IntPtr security, uint creation, uint flags, IntPtr template);
        [DllImport("winusb.dll", SetLastError = true)]
        private static extern bool WinUsb_Initialize(SafeFileHandle file, out IntPtr handle);
        [DllImport("winusb.dll", SetLastError = true)]
        private static extern bool WinUsb_SetPipePolicy(IntPtr handle, byte pipe, uint policy, uint length, ref uint value);
        [DllImport("winusb.dll", SetLastError = true)]
        private static extern bool WinUsb_WritePipe(IntPtr handle, byte pipe, byte[] data, uint length, out uint transferred, IntPtr overlapped);
        [DllImport("winusb.dll", SetLastError = true)]
        private static extern bool WinUsb_ReadPipe(IntPtr handle, byte pipe, [Out] byte[] data, uint length, out uint transferred, IntPtr overlapped);
        [DllImport("winusb.dll")]
        private static extern bool WinUsb_Free(IntPtr handle);
    }
}

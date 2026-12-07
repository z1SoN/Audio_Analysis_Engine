// ============================================================================
// 《模块导读》SequenceWorkerChannel.cs — 主进程与独立数值子进程的匿名管道通信通道
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 本类是主进程（现代 64 位 .NET 8）与各类独立 .NET Framework 4.x 数值子进程
//      （SequenceBinWorker.exe、SequenceDesktopWorker.exe、SequenceX87Worker.exe）之间
//      唯一的底层进程管理与字节流收发通道。
//    - 上游：SequenceBinEstimator（挂接 MKL 子进程）与 SequenceX87Client（挂接 32 位 x87 子进程）。
//    - 下游：操作系统匿名管道（子进程的 StandardInput / StandardOutput 底层二进制流）。
//
// 2. 直观类比与核心设计（为什么要派生独立长驻子进程？）：
//    - 把子进程想象成一间独立供电的“专用精密计算室”，主进程通过一根单向投递口（stdin）和
//      一根单向取件口（stdout）递送二进制请求、取回计算结果。
//    - 之所以不能直接把这些代码放到当前 64 位 .NET 8 进程里跑，出于两大工程铁壁：
//      (1) 架构与运行库隔离：Windows 64 位进程无法直接加载 32 位原生 DLL（如 32 位 mkl_rt.dll），
//          且不同工作表位数对应的原生库目录需要通过子进程专属的 PATH 环境变量隔离加载；
//      (2) 浮点指令集与 JIT 隔离：老版 32 位 .NET Framework JIT 使用 80 位扩展精度 x87 浮点栈，
//          与现代 64 位 .NET 8 的 SSE2 标量运算存在 1 ULP 舍入差异，必须由对应位数的独立进程执行。
//    - 性能与健壮性设计：
//      子进程启动后保持常驻（避免每帧反复创建进程的毫秒级开销），通过二进制原始字节流同步交互；
//      一旦发生超时（30 秒）或管道异常，立即 Kill 并丢弃整个子进程实例，杜绝“半条残帧错位”。
//
// 3. 初学者易错点：
//    - 本通道本身不加锁！调用方必须用独立锁（如 SequenceX87Client.Gate）严格串行化对同一 worker
//      的访问，否则两个线程交错写入 stdin 会把二进制协议流彻底打乱。
//
// 4. 推荐阅读顺序：
//    先看 Run（子进程按需懒启动 -> PATH 注入 -> 30 秒超时收发 -> 异常销毁复位），
//    再看 Exchange（异步整包写入 + Flush + ReadExactlyAsync 严格读满应答）。
// ============================================================================
using System.Diagnostics;

namespace ApxRemix.Core.Dsp;

internal static class SequenceWorkerChannel
{
    // The caller serializes all requests for this process. A failed exchange discards
    // both pipe ends, so a partial reply cannot be mistaken for the following frame.
    //
    // 功能：向指定常驻数值子进程发送一条完整二进制请求，并阻塞等待预期长度的二进制应答。
    // 参数与契约：
    //   - worker：由调用方持有的子进程引用（生命周期跨多帧持久化；首次调用、子进程意外退出或
    //             本次交互失败时会被重新启动或置为 null）；
    //   - executable：目标子进程可执行文件完整路径（如 SequenceBinWorker.exe / SequenceX87Worker.exe）；
    //   - libraryDirectory：可选的原生运行库目录（如 32/64 位 mkl_rt.dll 所在路径）；
    //                       非空时置为子进程工作目录并插到 PATH 最前端；纯 x87 子进程传 null；
    //   - message：已按协议写好请求帧的 MemoryStream（仅发送 [0, message.Length) 有效区）；
    //   - responseBytes：本条命令约定返回的精确字节数（通常为 期望元素数 × sizeof(double)）。
    // 返回值：长度恰好等于 responseBytes 的原始应答字节数组。
    internal static byte[] Run(ref Process? worker, string executable, string? libraryDirectory,
        MemoryStream message, int responseBytes)
    {
        var reply = new byte[responseBytes];
        try
        {
            // 懒启动 / 崩溃自恢复：首次使用或上次常驻进程已退出时创建新进程。
            // 禁用 Shell 并隐藏窗口，把标准输入/输出重定向为原始二进制匿名管道。
            if (worker == null || worker.HasExited)
            {
                worker?.Dispose();
                worker = null;
                var start = new ProcessStartInfo(executable) {
                    WorkingDirectory = libraryDirectory ?? AppContext.BaseDirectory,
                    UseShellExecute = false, CreateNoWindow = true,
                    RedirectStandardInput = true, RedirectStandardOutput = true
                };
                // 指定原生库目录时将其置于子进程 PATH 首位，确保按目标架构（x86/x64）优先加载对应 mkl_rt.dll，
                // 不受系统全局 PATH 中其他版本 MKL 的干扰。
                if (libraryDirectory != null)
                    start.Environment["PATH"] = libraryDirectory + Path.PathSeparator + start.Environment["PATH"];
                worker = Process.Start(start) ?? throw new IOException("无法启动 Sequence 数值进程。");
            }
            // 注意使用 GetBuffer().AsMemory(0, message.Length) 避免额外拷贝，且只发送已写入的有效长度。
            // 施加 30 秒硬超时，防止子进程死锁导致测量线程永久挂起。
            Exchange(worker, message.GetBuffer().AsMemory(0, checked((int)message.Length)), reply)
                .WaitAsync(TimeSpan.FromSeconds(30)).GetAwaiter().GetResult();
        }
        catch
        {
            // 协议帧边界保护（Fail-Fast）：
            // 匿名管道是无边界字节流，任何异常/超时都意味着管道里可能残留未读完的半条请求或半条应答。
            // 因此必须立刻清零 worker 引用并强杀残留子进程，确保下一次请求在一个干净的新进程中重建同步。
            var failed = worker;
            worker = null;
            try { if (failed is { HasExited: false }) failed.Kill(); }
            catch (InvalidOperationException) { /* The worker exited before Kill. */ }
            finally { failed?.Dispose(); }
            throw;
        }
        return reply;
    }

    // 功能：执行单次“整包发送 -> 立即冲刷 -> 读满定长回复”的底层异步字节交换。
    // 关键细节：
    //   1. 必须调用 FlushAsync()，否则请求字节可能滞留在写缓冲中，导致子进程永远等不到数据而双方死锁；
    //   2. 必须使用 ReadExactlyAsync(reply) 而非单次 ReadAsync，因为操作系统管道单次读取可能只返回
    //      部分字节（Short Read），ReadExactlyAsync 会循环读取直到集齐全部字节或在 EOF 时抛异常。
    private static async Task Exchange(Process worker, ReadOnlyMemory<byte> request, Memory<byte> reply)
    {
        var input = worker.StandardInput.BaseStream;
        await input.WriteAsync(request).ConfigureAwait(false);
        await input.FlushAsync().ConfigureAwait(false);
        await worker.StandardOutput.BaseStream.ReadExactlyAsync(reply).ConfigureAwait(false);
    }
}

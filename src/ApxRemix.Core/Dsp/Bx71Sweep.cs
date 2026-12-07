// ============================================================================
// 《模块导读》Dsp/Bx71Sweep.cs —— BX71 硬件扫频分析板的远程过程调用（RPC）分块传输协议
// ============================================================================
// 【在内核中的定位】
// - 上游：桌面端扫频界面/测试流程（需要把扫频计算卸载到 BX71 硬件板卡上执行时调用 Measure / Invoke）。
// - 下游：通过 Bx71SweepUsb 提供的独占 WinUSB 批量传输通道与硬件板卡守护进程对话，
//   传输的请求/应答数据结构定义在 Bx71SweepWorkflow.cs。
// - 解决的核心问题：在带宽受限、单包大小有限的 USB Bulk 管道上，可靠、无损地传输几十 MB 级别的
//   浮点波形与 JSON 配置，并支持长耗时测量的轮询等待与中途取消。
//
// 【直观类比 -> 协议模型】
// - 就像寄送一份大型精密实验档案：先把完整文档打包成“操作名 + JSON（大数组用 Base64 装二进制原稿）”，
//   再用固定 24 字节信封（BXS1 帧头）按 60 KB 一箱依次编号发往板端（命令 2 开单 → 命令 3 分箱上传 →
//   命令 4 轮询验算完成 → 命令 5 分箱取回结果；若中途出故障或取消则发命令 6 撤单）。
// - 24 字节 BXS1 帧头布局（小端序 Little-Endian）：
//   [0..3]  Magic "BXS1"（4 B）
//   [4..5]  ProtocolVersion = 1（uint16）
//   [6..7]  Command（请求为 cmd，板端回复将最高位置 1 即 cmd | 0x8000，uint16）
//   [8..11] JobId（单调递增事务号，防止读到旧事务残留包，uint32）
//   [12..15] Argument（随命令不同含义为总字节数或分块偏移量，int32）
//   [16..19] BodyLength（载荷字节数，int32）
//   [20..23] Status（请求填 0，回复为板端状态码：0=成功，3=Busy 处理中，uint32）
//
// 【初学者推荐阅读顺序】
// 1. 先看 Invoke() 中的局部函数 packet()：把 24 字节帧头拼装与应答校验看懂；
// 2. 再顺着命令码 2 → 3 → 4 → 5 → (catch) 6 走完一次完整的远端事务状态机；
// 3. 最后看 ForBoard() 与 DoubleArrayConverter：理解为何要把自定义频表内联、为何用 Base64 传 IEEE-754 double[]。
// ============================================================================
using System.Buffers.Binary;
using System.Globalization;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Text.Json.Serialization.Metadata;
using ApxRemix.Core.Models;
using ApxRemix.Core.Storage;

namespace ApxRemix.Core.Dsp;

public static class Bx71Sweep
{
    // 单次 USB 分块传输上限 60000 字节（避开 USB 批量端点单次大包缓冲压力）
    private const int ChunkSize = 60000;
    // 单个请求/应答文档最大 128 MiB，防止畸形长度字段引发内存耗尽
    private const int MaxDocument = 128 * 1024 * 1024;
    // 进程级全局事务编号计数器（线程安全递增，跨所有 Invoke 调用持久保存，用于区分不同事务防串包）
    private static int nextJob;

    // 定制 JSON 序列化配置：
    // 1. AllowNamedFloatingPointLiterals：允许标量 double 使用 "NaN"/"Infinity"（DSP 无效点常用 NaN）；
    // 2. Modifiers 将 double[] 属性的 NumberHandling 置 null，避免与自定义 DoubleArrayConverter 冲突；
    // 3. DoubleArrayConverter 将所有波形/频轴 double[] 直接按原始 8 字节内存布局做 Base64 编码，无损且体积更小。
    internal static readonly JsonSerializerOptions Json = new()
    {
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        TypeInfoResolver = new DefaultJsonTypeInfoResolver
        {
            Modifiers = { info =>
            {
                foreach (var p in info.Properties)
                    if (p.PropertyType == typeof(double[])) p.NumberHandling = null;
            } }
        },
        IncludeFields = true,
        Converters = { new DoubleArrayConverter() }
    };

    // 向 BX71 板端发起一次完整扫频测量（operation = "measure"）。
    public static Bx71SweepReply Measure(Bx71SweepRequest request, CancellationToken token) =>
        Invoke<Bx71SweepRequest, Bx71SweepReply>("measure", request, token);

    // 通用远端操作入口：自动通过 Bx71SweepUsb.WithDevice 抢占独占 USB 设备锁并执行事务。
    public static TReply Invoke<TRequest, TReply>(string operation, TRequest request, CancellationToken token) =>
        Bx71SweepUsb.WithDevice(io => Invoke<TRequest, TReply>(operation, request, token, io), token);

    // 协议核心状态机（接收可注入的底层收发委托 io，便于单元测试通过标准输入输出 stdio 模拟 USB 硬件板）。
    // 完整 5 步命令码约定：
    // - cmd = 2 (Begin)：告知板端本次请求文档总字节数 size，在板端分配缓冲并开始一个事务；
    // - cmd = 3 (WriteChunk)：按 ChunkSize 分片上载请求体，argument = 当前字节偏移 offset；
    // - cmd = 4 (Execute / Poll)：触发执行并轮询状态；若板端返回 status=3 (Busy)，休眠 100 ms 重试（上限 10 分钟），
    //   就绪时载荷返回 4 字节 int32 表示结果文档总长度 length；
    // - cmd = 5 (ReadChunk)：按 ChunkSize 分片拉取结果体，argument = offset，载荷携带本次欲读字节数 count；
    // - cmd = 6 (Cancel/Abort)：仅在异常或用户取消时发送，通知板端释放未完成事务的内存。
    internal static TReply Invoke<TRequest, TReply>(string operation, TRequest request, CancellationToken token,
        Func<byte[], int, byte[]> io)
    {
        token.ThrowIfCancellationRequested();
        using var data = new MemoryStream();
        // 载荷格式：首行 ASCII 操作名 + '\n'，紧接 UTF-8 JSON 正文
        data.Write(Encoding.ASCII.GetBytes(operation + "\n"));
        JsonSerializer.Serialize(data, ForBoard(request), Json);
        int size = checked((int)data.Length);
        if (size > MaxDocument) throw new IOException("BX71 request exceeds 128 MiB.");
        uint id = unchecked((uint)Interlocked.Increment(ref nextJob));

        // 局部封装：打包一个 BXS1 请求帧 -> 调用底层 io -> 严格校验回复帧头与事务号 -> 返回载荷切片
        byte[] packet(ushort command, int argument, ReadOnlySpan<byte> body, int expected, bool allowBusy = false)
        {
            byte[] bytes = new byte[24 + body.Length];
            "BXS1"u8.CopyTo(bytes);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.AsSpan(4), 1);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.AsSpan(6), command);
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.AsSpan(8), id);
            BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(12), argument);
            BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(16), body.Length);
            body.CopyTo(bytes.AsSpan(24));
            var reply = io(bytes, 24 + expected);
            // 逐字段核对 Magic、版本号、应答命令位(command|0x8000)、事务号 id、参数回显与载荷长度，防止 USB 粘包或旧包误认
            if (reply.Length < 24 || !reply.AsSpan(0, 4).SequenceEqual("BXS1"u8)
                || BinaryPrimitives.ReadUInt16LittleEndian(reply.AsSpan(4)) != 1
                || BinaryPrimitives.ReadUInt16LittleEndian(reply.AsSpan(6)) != (command | 0x8000)
                || BinaryPrimitives.ReadUInt32LittleEndian(reply.AsSpan(8)) != id
                || BinaryPrimitives.ReadInt32LittleEndian(reply.AsSpan(12)) != argument
                || BinaryPrimitives.ReadInt32LittleEndian(reply.AsSpan(16)) != reply.Length - 24)
                throw new IOException("BX71 returned an invalid or stale transaction.");
            uint status = BinaryPrimitives.ReadUInt32LittleEndian(reply.AsSpan(20));
            // status == 3 表示板端仍在计算（Busy），仅在 cmd=4 轮询时允许并视为空载荷继续等待
            if (allowBusy && status == 3 && reply.Length == 24) return Array.Empty<byte>();
            if (status != 0) throw new IOException($"BX71 {operation} command {command} failed (board status {status}).");
            if (reply.Length != expected + 24) throw new IOException("Incomplete BX71 response.");
            return reply[24..];
        }

        // 步骤 1：命令 2 开启事务并声明上行总字节数
        packet(2, size, [], 0);
        try
        {
            // 步骤 2：命令 3 分块上载请求文档
            for (int offset = 0; offset < size; offset += ChunkSize)
            {
                token.ThrowIfCancellationRequested();
                packet(3, offset, data.GetBuffer().AsSpan(offset, Math.Min(size - offset, ChunkSize)), 0);
            }
            // 步骤 3：命令 4 轮询等待板端计算完毕，返回 4 字节的结果文档长度
            byte[] ready;
            var timer = Stopwatch.StartNew();
            do
            {
                token.ThrowIfCancellationRequested();
                ready = packet(4, 0, [], 4, true);
                if (ready.Length != 0) break;
                if (timer.Elapsed.TotalMinutes >= 10) throw new IOException("BX71 measurement timed out.");
                // 使用 token.WaitHandle.WaitOne(100) 而非 Thread.Sleep，确保用户取消时可立即唤醒退出
                token.WaitHandle.WaitOne(100);
            } while (true);

            int length = BinaryPrimitives.ReadInt32LittleEndian(ready);
            if (length <= 0 || length > MaxDocument) throw new IOException("Invalid BX71 result size.");
            // 步骤 4：命令 5 分块拉取结果文档
            byte[] result = new byte[length];
            byte[] readLength = new byte[4];
            for (int offset = 0; offset < length; offset += ChunkSize)
            {
                token.ThrowIfCancellationRequested();
                int count = Math.Min(length - offset, ChunkSize);
                BinaryPrimitives.WriteInt32LittleEndian(readLength, count);
                packet(5, offset, readLength, count).CopyTo(result, offset);
            }
            token.ThrowIfCancellationRequested();
            // 若板端执行业务时抛出托管/运算错误，会以约定前缀 "!BX71ERROR\n" 传回可读错误信息
            if (result.AsSpan().StartsWith("!BX71ERROR\n"u8))
                throw new IOException("BX71: " + Encoding.UTF8.GetString(result.AsSpan(11)));
            return JsonSerializer.Deserialize<TReply>(result, Json) ?? throw new IOException("Empty BX71 result.");
        }
        catch
        {
            // 步骤 5（异常兜底）：发送命令 6 通知板端取消并清理当前作业；若设备已拔出导致 IOException 则静默忽略
            try { packet(6, 0, [], 0); } catch (IOException) { /* A disconnected device cannot acknowledge cancellation. */ }
            throw;
        }
    }

    // 发往板端前的请求预处理：
    // 若用户配置了“自定义频点表（CustomTable）”且 TableHz 中写的是 PC 本地文件路径，板端无法访问主机磁盘，
    // 因此必须在主机侧先解析出全部浮点频率，并用往返精确格式 "R" 内联为逗号分隔文本随请求一起发过去。
    private static TRequest ForBoard<TRequest>(TRequest request)
    {
        static bool IsCustom(ContinuousSweepConfig config) =>
            config.ChirpType == ContinuousChirpType.FastSweep && config.FastSweep.Spacing == SweepSpacingMode.CustomTable;
        static ContinuousSweepConfig InlineTable(ContinuousSweepConfig config)
        {
            // The file path and the project's original table text belong to the PC.
            var frequencies = ProjectFileService.ParseCustomSweepPoints(config.FastSweep.TableHz);
            var wireConfig = config.Clone();
            wireConfig.FastSweep = config.FastSweep with
            {
                TableHz = string.Join(", ", Array.ConvertAll(frequencies, hz => hz.ToString("R", CultureInfo.InvariantCulture)))
            };
            return wireConfig;
        }

        return request switch
        {
            Bx71SweepPrepareRequest prepare when IsCustom(prepare.Config) =>
                (TRequest)(object)(prepare with { Config = InlineTable(prepare.Config) }),
            Bx71SweepRequest measure when IsCustom(measure.Config) =>
                (TRequest)(object)(measure with { Config = InlineTable(measure.Config) }),
            Bx71SweepOpenLoopRequest openLoop when IsCustom(openLoop.Config) =>
                (TRequest)(object)(openLoop with { Config = InlineTable(openLoop.Config) }),
            _ => request
        };
    }


    // 无损 IEEE-754 binary64（double[]）JSON 转换器：
    // 为什么不把 double[] 序列化成普通 JSON 数字数组 [0.12345678901234568, ...]？
    // 1. 精度完全无损：通过 MemoryMarshal 直接读写 64 位二进制原码并转 Base64，连 -0.0、NaN、次正规数都逐 bit 一致，
    //    彻底消除十进制文本转换带来的舍入误差；
    // 2. 速度与体积：十进制文本表达每个 double 需 ~20 字节且解析慢，Base64 仅 ~10.7 字节且零浮点解析开销。
    // Waveforms and frequency axes retain every IEEE-754 bit, including signed zero and NaN.
    private sealed class DoubleArrayConverter : JsonConverter<double[]>
    {
        public override double[] Read(ref Utf8JsonReader reader, Type type, JsonSerializerOptions options)
        {
            byte[] raw = reader.GetBytesFromBase64();
            if (!BitConverter.IsLittleEndian || raw.Length % sizeof(double) != 0)
                throw new JsonException("Invalid binary64 array.");
            return MemoryMarshal.Cast<byte, double>(raw).ToArray();
        }

        public override void Write(Utf8JsonWriter writer, double[] value, JsonSerializerOptions options)
        {
            if (!BitConverter.IsLittleEndian) throw new PlatformNotSupportedException();
            writer.WriteBase64StringValue(MemoryMarshal.AsBytes(value.AsSpan()));
        }
    }
}

// ============================================================================
// 《模块导读》AsioClockControls.cs — ASIO 主时钟源读取、切换校验与控制面板入口
// ----------------------------------------------------------------------------
// 1. 模块定位：
//    - 上游：UI/信号路径配置层（查询可选时钟、点击“打开驱动控制面板”、开流前应用用户选定的时钟源）。
//    - 下游：AsioClockNative（通过原生 COM 指针查时钟表）与 NAudio AsioDriver（设置时钟/弹控制面板）。
//    - 解决的问题：在不重复创建冲突 COM 驱动实例的前提下，读取并切换 ASIO 时钟源，并在切换后回读验证，
//      确保硬件真正锁定到目标时钟。
//
// 2. 直观类比与数据契约（具象消退）：
//    - 音频设备大多只允许同一时刻存在一个已初始化的驱动连接（类似独占串口）；若为了读时钟再新建一个
//      COM 实例，轻则失败、重则把正在跑的音频流打崩。因此本模块用 .NET 8 的 [UnsafeAccessor] 零反射地
//      直接借出 NAudio 已初始化对象的底层指针 pAsioComObject，复用同一个会话。
//    - 数据契约：每个时钟源用不可变记录 AsioClockChoice(Index, Name, IsCurrent) 表示，名称忽略大小写匹配。
//
// 3. 推荐阅读顺序：
//    AsioClockChoice -> AsioClockControls（Read / ResolveIndex / Apply） -> AsioAudioEngine.ConfigureDriver。
// ============================================================================
using System.Runtime.CompilerServices;
using ApxRemix.Core.Models;
using NAudio.Wave.Asio;

namespace ApxRemix.Core.Audio;

// 面向应用层与 UI 展示的 ASIO 时钟源选项（Index 为驱动原生索引，IsCurrent 表示是否为当前活动时钟）。
public sealed record AsioClockChoice(int Index, string Name, bool IsCurrent)
{
    public override string ToString() => Name;
}

internal static class AsioClockControls
{
    // NAudio 2.2.1's GetClockSources signature has no ASIOClockSource[] argument.
    // Use the existing initialized IASIO object, keeping one driver instance per stream.
    // 借助 .NET 8 UnsafeAccessor 直接读取 NAudio AsioDriver 内部私有字段 pAsioComObject（即原生 IASIO*），
    // 从而复用到当前已打开的驱动实例，避免违背 ASIO 单实例约束。
    [UnsafeAccessor(UnsafeAccessorKind.Field, Name = "pAsioComObject")]
    private static extern ref IntPtr NativePointer(AsioDriver driver);

    // 从已初始化的 NAudio AsioDriver 读取时钟源列表。
    internal static AsioClockChoice[] Read(AsioDriver driver) => AsioClockNative.Read(NativePointer(driver))
        .Select(c => new AsioClockChoice(c.Index, c.Name, c.Current != 0)).ToArray();

    // 按时钟名称（忽略大小写）解析原生索引；name == null 表示“保持驱动默认不干预”（返回 -1）。
    internal static int ResolveIndex(IEnumerable<AsioClockChoice> clocks, string? name) => name == null ? -1 :
        (clocks.FirstOrDefault(c => string.Equals(c.Name, name, StringComparison.OrdinalIgnoreCase))?.Index
            ?? throw new InvalidOperationException($"ASIO clock source '{name}' is unavailable."));

    // 切换驱动时钟源并执行“读-设-回读”三步校验：
    //   1) 若目标时钟已是当前活动时钟，直接跳过，避免触发不必要的硬件重锁与重置回调；
    //   2) 调用 driver.SetClockSource(index) 下发切换指令；
    //   3) 再次 Read(driver) 回读确认 IsCurrent 已生效（部分外部时钟线未接入时驱动会静默拒绝切换）。
    internal static void Apply(AsioDriver driver, string name)
    {
        var clocks = Read(driver);
        int index = ResolveIndex(clocks, name);
        if (clocks.Any(c => c.Index == index && c.IsCurrent)) return;
        driver.SetClockSource(index);
        if (!Read(driver).Any(c => c.Index == index && c.IsCurrent))
            throw new InvalidOperationException($"ASIO did not select clock source '{name}'.");
    }
}

public sealed partial class AsioAudioEngine
{
    // 离线配置指定 ASIO 驱动：
    //   - clock == null：弹出声卡厂商自带的原生 ASIO Control Panel（用于调整硬件缓冲、路由或时钟）；
    //   - clock != null：直接将驱动切换到指定时钟源。
    // 注意：注册制原生 ASIO 驱动必须在音频流关闭后才能离线配置（检查 OpenDrivers 互斥表）。
    public static void ConfigureDriver(string name, AsioClockChoice? clock = null)
    {
        lock (OpenDrivers)
        {
            if (OpenDrivers.ContainsKey(name)) throw new InvalidOperationException($"Close the stream before configuring {name}.");
            var driver = AsioDriver.GetAsioDriverByName(name);
            try
            {
                if (!driver.Init(IntPtr.Zero)) throw new InvalidOperationException(driver.GetErrorMessage());
                if (clock == null) driver.ControlPanel();
                else AsioClockControls.Apply(driver, clock.Name);
            }
            finally { driver.ReleaseComAsioDriver(); }
        }
    }
}

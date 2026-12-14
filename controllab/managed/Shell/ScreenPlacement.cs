using System;
using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Interop;
using System.Windows.Media;

// 启动时按"当前显示器"放置窗口（11-26 反馈：启动后自动适应当前系统的全屏）。当前显示器取鼠标所在的显示器；
// 尺寸一律按该显示器的工作区（物理像素）与窗口实际 DPI 现算，不写死。进程按 PerMonitorV2 声明 DPI（app.manifest），
// 不同缩放的显示器各按自己的 DPI 清晰绘制。
namespace OceanSim.DesktopShell
{
    internal static class ScreenPlacement
    {
        internal struct Area { public int Left, Top, Right, Bottom; public int Width => Right - Left; public int Height => Bottom - Top; }

        /// <summary>鼠标所在的显示器（取不到时为主显示器）。</summary>
        public static IntPtr CurrentMonitor()
        {
            if (GetCursorPos(out var point)) return MonitorFromPoint(point, DefaultToNearest);
            return MonitorFromPoint(new NativePoint(), DefaultToPrimary);
        }

        public static bool Areas(IntPtr monitor, out Area monitorArea, out Area workArea)
        {
            var info = new MonitorInfo { size = Marshal.SizeOf(typeof(MonitorInfo)) };
            bool ok = monitor != IntPtr.Zero && GetMonitorInfo(monitor, ref info);
            monitorArea = ok ? From(info.monitor) : default; workArea = ok ? From(info.work) : default;
            return ok;
        }

        /// <summary>窗口当前的缩放比例（DPI / 96）。</summary>
        public static double Scale(Window window, IntPtr handle)
        {
            try { uint dpi = GetDpiForWindow(handle); if (dpi > 0) return dpi / 96.0; }
            catch (EntryPointNotFoundException) { }
            return VisualTreeHelper.GetDpi(window).DpiScaleX;
        }

        /// <summary>
        /// 把尚未显示的窗口放到指定显示器工作区内居中。sizeOf 按该显示器工作区（DIP）给出窗口尺寸（DIP）。
        /// 先挪到目标显示器上，让窗口取得该显示器的 DPI，再按这个 DPI 换算像素尺寸。
        /// </summary>
        public static void Center(Window window, IntPtr monitor, Func<Size, Size> sizeOf)
        {
            var handle = new WindowInteropHelper(window).Handle;
            if (handle == IntPtr.Zero || !Areas(monitor, out _, out var work)) return;
            SetWindowPos(handle, IntPtr.Zero, work.Left + 8, work.Top + 8, 0, 0, NoSize | NoZOrder | NoActivate);
            double scale = Scale(window, handle);
            var dip = sizeOf(new Size(work.Width / scale, work.Height / scale));
            int w = Math.Min(work.Width, (int)Math.Round(dip.Width * scale)), h = Math.Min(work.Height, (int)Math.Round(dip.Height * scale));
            SetWindowPos(handle, IntPtr.Zero, work.Left + (work.Width - w) / 2, work.Top + (work.Height - h) / 2, w, h, NoZOrder | NoActivate);
        }

        /// <summary>真全屏：铺满整个显示器（含任务栏区域）。</summary>
        public static void Cover(IntPtr handle, IntPtr monitor)
        {
            if (!Areas(monitor, out var full, out _)) return;
            SetWindowPos(handle, HwndTop, full.Left, full.Top, full.Width, full.Height, FrameChanged | NoActivate);
        }

        public static IntPtr MonitorOf(IntPtr handle) => MonitorFromWindow(handle, DefaultToNearest);

        // 启动画面盖着时，主窗口已显示（WebView2 需要已显示的窗口才能初始化、界面才会绘制），但完全透明、不接收点击。
        public static void SetInvisible(IntPtr handle, bool invisible)
        {
            if (handle == IntPtr.Zero) return;
            long style = GetWindowLongPtr(handle, ExStyle).ToInt64();
            if (invisible)
            {
                SetWindowLongPtr(handle, ExStyle, new IntPtr(style | Layered | Transparent));
                SetLayeredWindowAttributes(handle, 0, 0, LayeredAlpha);
            }
            else
            {
                SetWindowLongPtr(handle, ExStyle, new IntPtr(style & ~(Layered | Transparent)));
                RedrawWindow(handle, IntPtr.Zero, IntPtr.Zero, RedrawInvalidate | RedrawAllChildren | RedrawFrame | RedrawUpdateNow);
            }
        }

        /// <summary>
        /// WPF 显示窗口时会按自己记下的样式重设扩展样式，冲掉透明。窗口消息钩子在 WM_STYLECHANGING 里调用本方法，
        /// 透明期间保留分层与点击穿透两位。返回 true 表示这条消息是扩展样式变更。
        /// </summary>
        public static bool KeepInvisible(int message, IntPtr wParam, IntPtr lParam)
        {
            if (message != StyleChanging || wParam.ToInt64() != ExStyle || lParam == IntPtr.Zero) return false;
            int next = Marshal.ReadInt32(lParam, 4);
            Marshal.WriteInt32(lParam, 4, next | (int)(Layered | Transparent));
            return true;
        }

        // 全屏切换前后的窗口位置（含最大化状态与还原尺寸）
        public static WindowPlacementData? SavePlacement(IntPtr handle)
        {
            var p = new WindowPlacementData { length = Marshal.SizeOf(typeof(WindowPlacementData)) };
            return GetWindowPlacement(handle, ref p) ? p : (WindowPlacementData?)null;
        }

        public static void RestorePlacement(IntPtr handle, WindowPlacementData? saved)
        {
            if (saved == null) return;
            var p = saved.Value;
            SetWindowPlacement(handle, ref p);
        }

        private static Area From(NativeRect r) => new Area { Left = r.left, Top = r.top, Right = r.right, Bottom = r.bottom };

        private const uint DefaultToPrimary = 1, DefaultToNearest = 2;
        private const uint NoSize = 0x0001, NoZOrder = 0x0004, NoActivate = 0x0010, FrameChanged = 0x0020;
        private static readonly IntPtr HwndTop = IntPtr.Zero;
        private const int ExStyle = -20, StyleChanging = 0x007C;
        private const long Layered = 0x00080000, Transparent = 0x00000020;
        private const uint LayeredAlpha = 0x2;
        private const uint RedrawInvalidate = 0x0001, RedrawAllChildren = 0x0080, RedrawUpdateNow = 0x0100, RedrawFrame = 0x0400;

        [StructLayout(LayoutKind.Sequential)] internal struct NativePoint { public int x, y; }
        [StructLayout(LayoutKind.Sequential)] internal struct NativeRect { public int left, top, right, bottom; }
        [StructLayout(LayoutKind.Sequential)] private struct MonitorInfo { public int size; public NativeRect monitor, work; public uint flags; }
        [StructLayout(LayoutKind.Sequential)] internal struct WindowPlacementData { public int length, flags, showCmd; public NativePoint minPosition, maxPosition; public NativeRect normalPosition; }

        [DllImport("user32.dll")] private static extern bool GetCursorPos(out NativePoint point);
        [DllImport("user32.dll")] private static extern IntPtr MonitorFromPoint(NativePoint point, uint flags);
        [DllImport("user32.dll")] private static extern IntPtr MonitorFromWindow(IntPtr window, uint flags);
        [DllImport("user32.dll")] private static extern bool GetMonitorInfo(IntPtr monitor, ref MonitorInfo info);
        [DllImport("user32.dll")] private static extern uint GetDpiForWindow(IntPtr window);
        [DllImport("user32.dll")] private static extern bool SetWindowPos(IntPtr window, IntPtr after, int x, int y, int w, int h, uint flags);
        [DllImport("user32.dll", EntryPoint = "GetWindowLongPtrW")] private static extern IntPtr GetWindowLongPtr(IntPtr window, int index);
        [DllImport("user32.dll", EntryPoint = "SetWindowLongPtrW")] private static extern IntPtr SetWindowLongPtr(IntPtr window, int index, IntPtr value);
        [DllImport("user32.dll")] private static extern bool SetLayeredWindowAttributes(IntPtr window, uint key, byte alpha, uint flags);
        [DllImport("user32.dll")] private static extern bool RedrawWindow(IntPtr window, IntPtr rect, IntPtr region, uint flags);
        [DllImport("user32.dll")] private static extern bool GetWindowPlacement(IntPtr window, ref WindowPlacementData placement);
        [DllImport("user32.dll")] private static extern bool SetWindowPlacement(IntPtr window, ref WindowPlacementData placement);
    }
}

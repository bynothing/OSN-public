using System;
using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Interop;
namespace OceanSim.DesktopShell
{
    // Caption geometry only. The independent controller does not reference WebView2.
    internal static class WindowPlacement
    {
        public static Thickness MaximizedInset(Window window)
        {
            var handle=new WindowInteropHelper(window).Handle;var source=PresentationSource.FromVisual(window);
            if(handle==IntPtr.Zero||source?.CompositionTarget==null||!GetWindowRect(handle,out var rect))return new Thickness(0);
            var info=new MonitorInfo{size=Marshal.SizeOf(typeof(MonitorInfo))};if(!GetMonitorInfo(MonitorFromWindow(handle,2),ref info))return new Thickness(0);
            var scale=source.CompositionTarget.TransformFromDevice;
            return new Thickness(Math.Max(0,info.work.left-rect.left)*scale.M11,Math.Max(0,info.work.top-rect.top)*scale.M22,Math.Max(0,rect.right-info.work.right)*scale.M11,Math.Max(0,rect.bottom-info.work.bottom)*scale.M22);
        }
        [StructLayout(LayoutKind.Sequential)]private struct NativeRect {public int left,top,right,bottom;}
        [StructLayout(LayoutKind.Sequential)]private struct MonitorInfo {public int size;public NativeRect monitor,work;public uint flags;}
        [DllImport("user32.dll")]private static extern bool GetWindowRect(IntPtr h,out NativeRect rect);
        [DllImport("user32.dll")]private static extern IntPtr MonitorFromWindow(IntPtr h,uint flags);
        [DllImport("user32.dll",CharSet=CharSet.Auto)]private static extern bool GetMonitorInfo(IntPtr h,ref MonitorInfo info);
    }
}

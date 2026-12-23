using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;

namespace OceanSim.ControlLab.Ui
{
    // 传感器显示（ADR-0114 提议）：主窗口的“传感器”标签页与独立窗口共用这一块。成像相机按原图放大，成像声呐画成扇面，导航传感器读数列表。
    // 数据来自桥接的只读订阅（与控制连接分开）；只显示，不交给控制算法。
    internal sealed class SensorWindow : ToolWindow
    {
        private readonly SensorPanel panel;
        public SensorWindow(MainWindow owner):base(owner,"传感器显示",1180,860){panel=new SensorPanel(owner);Body.Children.Add(panel);Closed+=(s,e)=>panel.Stop();}
        public void Refresh()=>panel.Refresh();
    }
    internal sealed class SensorPanel : DockPanel
    {
        private sealed class Row {public string Sensor {get;set;}public string Kind {get;set;}public string Step {get;set;}public string Valid {get;set;}public string Values {get;set;}}
        private sealed class Panel {public Border Frame;public Image Image;public TextBlock Title,Caption;public long Frame_=-1;}
        private readonly MainWindow main;private readonly TextBlock status=Theme.Text("",true);private readonly System.Windows.Controls.Primitives.UniformGrid devices=new System.Windows.Controls.Primitives.UniformGrid {Columns=2};
        private readonly TextBlock empty=Theme.Text("还没有相机或声呐画面。\n1. 在仿真程序的“潜航器配置 · 宿主传感器”里，给这艘潜航器加成像相机或成像声呐，并保存。\n2. 新建仿真，选这艘潜航器。\n3. 连接并开始运行，画面就会出现在这里。",true);
        private readonly DataGrid readings=new DataGrid {AutoGenerateColumns=false,IsReadOnly=true,CanUserAddRows=false,Height=120,Margin=new Thickness(0,6,0,0)};
        private readonly Dictionary<string,Panel> panels=new Dictionary<string,Panel>(StringComparer.Ordinal);
        private readonly DispatcherTimer timer=new DispatcherTimer {Interval=TimeSpan.FromMilliseconds(200)};private long seen=-1;private Monitor monitor;
        public SensorPanel(MainWindow owner)
        {
            main=owner;
            var head=new StackPanel {Margin=new Thickness(0,0,0,8)};DockPanel.SetDock(head,Dock.Top);Children.Add(head);status.TextWrapping=TextWrapping.Wrap;head.Children.Add(status);
            head.Children.Add(Theme.Text("画面与读数是平台随每一步控制输入交来的传感器样本，也就是控制算法实际收到的数据（写进控制记录）。",true));
            var foot=new StackPanel();DockPanel.SetDock(foot,Dock.Bottom);Children.Add(foot);foot.Children.Add(Theme.Text("设备观测"));foot.Children.Add(readings);
            readings.Columns.Add(Column("设备","Sensor",140));readings.Columns.Add(Column("类型","Kind",100));readings.Columns.Add(Column("采样步","Step",90));readings.Columns.Add(Column("观测状态","Valid",220));readings.Columns.Add(Column("读数","Values",new DataGridLength(1,DataGridLengthUnitType.Star)));
            var area=new Grid();area.Children.Add(empty);area.Children.Add(devices);Children.Add(area);           // 设备按 2 列平铺，画面随窗口缩放
            timer.Tick+=(s,e)=>{if(IsVisible)Refresh();};IsVisibleChanged+=(s,e)=>{if(IsVisible)Refresh();};timer.Start();Refresh();
        }
        public void Stop()=>timer.Stop();
        private static DataGridTextColumn Column(string name,string binding,DataGridLength width)=>new DataGridTextColumn {Header=name,Binding=new Binding(binding),Width=width};
        public void Refresh()
        {
            var current=main.Bridge.Monitor;if(!ReferenceEquals(current,monitor)){monitor=current;seen=-1;foreach(var p in panels.Values)devices.Children.Remove(p.Frame);panels.Clear();}
            List<SensorFrame> frames;List<SensorReading> rows;string summary;
            lock(monitor.Gate){var d=monitor.Sensors;if(d.Version==seen&&seen>=0)return;seen=d.Version;frames=d.Frames.Values.OrderBy(f=>f.IsSonar).ThenBy(f=>f.Id,StringComparer.Ordinal).ToList();rows=d.Readings.Values.OrderBy(r=>r.Sensor,StringComparer.Ordinal).ToList();summary=d.Summary();}
            status.Text=summary;empty.Visibility=frames.Count==0?Visibility.Visible:Visibility.Collapsed;
            foreach(var f in frames)Show(f);
            readings.ItemsSource=rows.Select(r=>new Row {Sensor=r.Sensor,Kind=Kind(r.Kind),Step=StepText(r),Valid=ObservationStatus(r),Values=r.Valid?string.Join("   ",r.Values.Select(v=>v.Key+" = "+v.Value.ToString("G6",CultureInfo.InvariantCulture))):"—"}).ToList();
        }
        // 采样步；/2 时另写序号，延迟到达的写交付步
        private static string StepText(SensorReading r)=>r.Step.ToString(CultureInfo.InvariantCulture)+(r.Sequence.HasValue?" · 第 "+r.Sequence.Value.ToString(CultureInfo.InvariantCulture)+" 号":"")+
            (r.Delivery=="delayed"?" · 第 "+r.DeliveredStep.ToString(CultureInfo.InvariantCulture)+" 步才到":"");
        private static string ObservationStatus(SensorReading r)
        {
            if (r.Status != null)                       // /2：平台给的状态
            {
                string text = r.Status == "ok" ? "有效" : r.Status == "empty" ? "合法的空结果" : r.Status == "no-hit" ? "未命中" : r.Status == "out-of-range" ? "超出工作范围" :
                    r.Status == "invalid" ? "质量不合格" : r.Status == "dropped" ? (r.Reason == "drop-sequence" ? "丢失（按设定丢掉）" : "丢失") : r.Status;
                return text + (r.Valid || r.Status == "empty" ? "" : r.LastValidStep.HasValue ? " · 最近有效步 " + r.LastValidStep : " · 暂无有效样本");
            }
            if (r.Valid) return "有效";
            string reason = r.Reason == "no-surface" ? "视野内未检测到表面" : r.Reason == "out-of-range" ? "目标超出量程" : r.Reason == "dropout" ? "本次采样丢失" :
                r.Reason == "underwater" ? "天线在水下，没有卫星定位" : r.Reason == "acquiring" ? "出水后正在捕获卫星" : r.Reason ?? "无有效观测";
            return reason + (r.LastValidStep.HasValue ? " · 最近有效步 " + r.LastValidStep : " · 暂无有效样本");
        }
        private static string Kind(string kind)=>kind=="depth"?"深度计":kind=="attitude"?"姿态":kind=="dvl"?"DVL":kind=="altimeter"?"高度计":kind=="usbl"?"USBL":
            kind=="gyro"?"陀螺":kind=="magnetometer"?"磁罗盘":kind=="imu"?"惯性测量单元":kind=="gnss"?"卫星定位":kind;        // D22：新三类只读显示读数
        private void Show(SensorFrame f)
        {
            if(!panels.TryGetValue(f.Id,out var p))
            {
                p=new Panel {Image=new Image {Stretch=Stretch.Uniform,MinHeight=80},Title=Theme.Text(""),Caption=Theme.Text("",true)};
                p.Title.FontWeight=FontWeights.SemiBold;p.Caption.TextWrapping=TextWrapping.Wrap;RenderOptions.SetBitmapScalingMode(p.Image,f.IsSonar?BitmapScalingMode.HighQuality:BitmapScalingMode.NearestNeighbor);
                var inner=new DockPanel();DockPanel.SetDock(p.Title,Dock.Top);DockPanel.SetDock(p.Caption,Dock.Bottom);inner.Children.Add(p.Title);inner.Children.Add(p.Caption);inner.Children.Add(p.Image);
                p.Frame=new Border {Child=inner,Padding=new Thickness(8),Margin=new Thickness(0,0,8,8),BorderThickness=new Thickness(1),CornerRadius=new CornerRadius(4)};Theme.Resource(p.Frame,Border.BorderBrushProperty,"Line");
                panels[f.Id]=p;devices.Children.Add(p.Frame);devices.Columns=panels.Count<=1?1:2;
            }
            if(p.Frame_==f.Frame)return;p.Frame_=f.Frame;
            p.Title.Text=(f.IsSectorMap?"避碰声呐扇区图 ":f.IsSonar?"成像声呐 ":f.Kind=="sidescan-sonar"?"侧扫 ":f.Kind=="multibeam-sonar"?"多波束 ":f.Kind=="avoidance-sonar"?"避碰声呐 ":f.Kind=="deck-camera"?"水上相机 ":"成像相机 ")+f.Id;
            p.Image.Source=f.IsSonar?SonarFan(f,480,300):Camera(f);
            string geometry=f.IsSonar
                ?string.Format(CultureInfo.InvariantCulture,"{0} 波束 × {1} 单元 · 水平 {2:0.#}° · {3:0.#}–{4:0.#} m",f.Height,f.Width,f.Geo("horizontalDeg",90),f.Geo("minRangeM",0),f.Geo("maxRangeM",0))
                :string.Format(CultureInfo.InvariantCulture,"{0}×{1} {2} · 水平视场 {3:0.#}° · 安装偏航 {4:0.#}°",f.Width,f.Height,f.Channels==3?"RGB":"灰度",f.Geo("hfovDeg",0),f.Geo("mountYawDeg",0));
            // G10：16 位画面说明怎么显示的（相机 rgb16 自动拉伸 + sRGB，声呐 16 位满量程）
            string depth=f.Is16?" · "+f.DisplayNote:"";
            p.Caption.Text=string.Format(CultureInfo.InvariantCulture,"第 {0} 帧 · 采样步 {1} · ",f.Frame,f.Step)+(f.Delivery=="delayed"?string.Format(CultureInfo.InvariantCulture,"第 {0} 步才到 · ",f.DeliveredStep):"")+geometry+depth;
        }
        // 相机：rgb8 / gray8 原图（宿主计算的画面），窗口里按比例放大
        private static BitmapSource Camera(SensorFrame f)
        {
            var format=f.Channels==3?PixelFormats.Rgb24:PixelFormats.Gray8;
            var bitmap=BitmapSource.Create(f.Width,f.Height,96,96,format,null,f.View(),f.Width*f.Channels);bitmap.Freeze();return bitmap;   // G10：rgb16 先换成显示用的 8 位
        }
        // 声呐：u8-beam-major（数据按波束为主序，每个波束内由近到远），画成以载体为顶点的扇面；与平台工作台同一画法
        private static BitmapSource SonarFan(SensorFrame f,int width,int height)
        {
            int beams=f.Height,bins=f.Width;double half=f.Geo("horizontalDeg",90)/2*Math.PI/180;
            double radius=Math.Min(height-16,width/2.0/Math.Max(.2,Math.Sin(Math.Min(half,Math.PI/2))));double ox=width/2.0,oy=height-8;
            var pixels=new byte[width*height*4];byte[] low={30,20,4},high={240,230,120};             // BGR：深青到亮青
            byte[] data=f.View();                                                                    // G10：16 位按满量程换成 8 位
            for(int y=0;y<height;y++)for(int x=0;x<width;x++)
            {
                int i=(y*width+x)*4;pixels[i+3]=255;
                double dx=x-ox,dy=oy-y,r=Math.Sqrt(dx*dx+dy*dy)/radius,angle=Math.Atan2(dx,dy);
                if(r>1||Math.Abs(angle)>half){pixels[i]=18;pixels[i+1]=14;pixels[i+2]=12;continue;}
                int beam=Math.Min(beams-1,(int)Math.Floor((angle+half)/(2*half)*beams)),bin=Math.Min(bins-1,(int)Math.Floor(r*bins));
                double v=data[beam*bins+bin]/255.0;for(int c=0;c<3;c++)pixels[i+c]=(byte)Math.Round(low[c]+(high[c]-low[c])*v);
            }
            var bitmap=BitmapSource.Create(width,height,96,96,PixelFormats.Bgra32,null,pixels,width*4);bitmap.Freeze();return bitmap;
        }
    }
}

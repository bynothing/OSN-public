using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Threading;
using OceanSim.DesktopShell;

namespace OceanSim.ControlLab.Ui
{
    internal sealed class MainWindow : Window
    {
        public readonly BridgeProcess Bridge=new BridgeProcess();
        public readonly string Installation,DataDirectory;
        public Project Project=new Project();
        public readonly Plot Plot=new Plot();
        public readonly TextBox Host=Theme.Input("平台地址"),Port=Theme.Input("平台端口"),ProjectName=Theme.Input("工程名称"),Search=Theme.Input("搜索字段或值");
        public ChannelRow[] Rows=new ChannelRow[0];
        public readonly ComboBox Transport=new ComboBox(),Templates=new ComboBox(),Quantity=new ComboBox();
        public readonly TabControl Tabs=new TabControl();
        public readonly DataGrid IoTable=new DataGrid();
        public readonly TextBlock Message=Theme.Text("请选择算法配置，连接已启动外控接入的仿真平台。",true),Connection=Theme.Text("未连接"),Identity=Theme.Text("运行 —   /   潜器 —",true),Counters=Theme.Text("提交步 —   ·   时间 —",true),Exact=Theme.Text(NoSample,true);
        private const string NoSample="光标移入曲线或使用左右键，查看完整精度。";
        public readonly TextBox EventLog=Theme.Input("事件与操作回执");
        public readonly StackPanel Toolbar=new StackPanel {Orientation=Orientation.Horizontal,Margin=new Thickness(10,3,0,3)};
        public readonly WindowCaption Caption;
        public ParameterWindow Parameters;
        public SensorWindow SensorView;
        public SensorPanel Sensors;
        private readonly DispatcherTimer timer=new DispatcherTimer {Interval=TimeSpan.FromMilliseconds(100)};
        private readonly Grid root=new Grid();
        private readonly StackPanel setup=new StackPanel(),manualControls=new StackPanel(),channelRows=new StackPanel(),lampRows=new StackPanel();
        private readonly TextBlock lampNote=Theme.Text("运行配置开了调灯（externalControl.requests 列了 light.set）时，这里列出潜航器上的灯。",true);
        private readonly Dictionary<string,Slider> lampSliders=new Dictionary<string,Slider>();
        private readonly Dictionary<string,TextBlock> lampReadouts=new Dictionary<string,TextBlock>();
        private long lampsShown=-1;
        private readonly TextBlock tableName=Theme.Text("",true);
        private readonly List<Chart> charts=new List<Chart>();
        private string chartTable="?";
        private readonly TextBlock algorithmSource=Theme.Text("",true);
        private readonly List<string> templates=new List<string>();
        private readonly System.Collections.ObjectModel.ObservableCollection<Field> fields=new System.Collections.ObjectModel.ObservableCollection<Field>();
        private readonly Button connect,disconnect,reference,fill;
        private string saved="",path;
        private bool binding,exiting,confirming,displayPaused;
        private long rendered=-1;
        public bool Dirty=>Capture(false).Encode()!=saved;
        public bool DisplayPaused=>displayPaused;
        public MainWindow(string installation,string data)
        {
            Installation=installation;DataDirectory=data;Directory.CreateDirectory(data);Width=1366;Height=768;MinWidth=1000;MinHeight=640;Title="外部控制程序";WindowStartupLocation=WindowStartupLocation.CenterScreen;
            for(int i=0;i<5;i++)root.RowDefinitions.Add(new RowDefinition {Height=i==3?new GridLength(1,GridUnitType.Star):new GridLength(i==0?22:i==1?36:i==2?40:24)});
            root.Children.Add(BuildMenu());Grid.SetRow(Toolbar,1);root.Children.Add(Toolbar);
            Toolbar.Children.Add(Theme.Icon("folder","打开工程 (Ctrl+O)",Open));Toolbar.Children.Add(Theme.Icon("save","保存工程 (Ctrl+S)",Save));
            Toolbar.Children.Add(Theme.Icon("play","连接独立算法到平台",Connect,"Green"));Toolbar.Children.Add(Theme.Icon("stop","断开本控制应用（不停止平台）",()=>Disconnect(),"Amber"));Toolbar.Children.Add(Theme.Icon("settings","算法参数",OpenParameters));Toolbar.Children.Add(Theme.Icon("pause","暂停/恢复曲线显示（算法继续运行）",PauseDisplay));Toolbar.Children.Add(Theme.Icon("table","完整输入输出",()=>Tabs.SelectedIndex=1));Toolbar.Children.Add(Theme.Icon("sensor","传感器显示（相机、声呐与导航读数）",OpenSensors));Toolbar.Children.Add(Theme.Icon("moon","切换明暗主题",ToggleTheme));
            root.RowDefinitions[2].Height = new GridLength(0);
            var work=new Grid();work.ColumnDefinitions.Add(new ColumnDefinition {Width=new GridLength(310)});work.ColumnDefinitions.Add(new ColumnDefinition {Width=new GridLength(5)});work.ColumnDefinitions.Add(new ColumnDefinition());Grid.SetRow(work,3);root.Children.Add(work);
            var leftContent=new DockPanel();var left=new Border {Padding=new Thickness(14,10,14,14),Child=leftContent};Theme.Resource(left,Border.BackgroundProperty,"Panel");work.Children.Add(left);
            var splitter=new GridSplitter {Width=5,HorizontalAlignment=HorizontalAlignment.Stretch,ResizeBehavior=GridResizeBehavior.PreviousAndNext,ResizeDirection=GridResizeDirection.Columns};Theme.Resource(splitter,Control.BackgroundProperty,"Line");Grid.SetColumn(splitter,1);work.Children.Add(splitter);
            connect = Theme.Button("手工连接", Connect);
            disconnect = Theme.Button("断开", () => Disconnect());
            reference = Theme.Button("提交目标与通道", async () => await ApplyReference(), "Accent");
            fill = Theme.Button("填入当前值", FillMeasured);
            BuildSetup();
            leftContent.Children.Add(new ScrollViewer { Content=setup, VerticalScrollBarVisibility=ScrollBarVisibility.Auto, HorizontalScrollBarVisibility=ScrollBarVisibility.Disabled });
            Grid.SetColumn(Tabs,2);work.Children.Add(Tabs);BuildTabs();
            var status=new DockPanel {Margin=new Thickness(12,0,12,0)};Grid.SetRow(status,4);root.Children.Add(status);DockPanel.SetDock(Counters,Dock.Right);status.Children.Add(Counters);status.Children.Add(Message);
            Caption=new WindowCaption(this,root);Caption.SetTitle("海洋智能装备仿真平台 · 外部控制程序");ApplyTheme();
            SourceInitialized+=(s,e)=>ScreenPlacement.Center(this,ScreenPlacement.CurrentMonitor(),size=>{MinWidth=Math.Min(1000,size.Width);MinHeight=Math.Min(640,size.Height);return new Size(Math.Min(1366,size.Width),Math.Min(768,size.Height));});
            KeyDown+=(s,e)=>{if(Keyboard.Modifiers!=ModifierKeys.Control)return;if(e.Key==Key.S){Save();e.Handled=true;}if(e.Key==Key.O){Open();e.Handled=true;}};
            Closing+=OnClosing;Closed+=(s,e)=>timer.Stop();timer.Tick+=(s,e)=>Refresh();timer.Start();
            var dir=Path.Combine(installation,"templates");if(Directory.Exists(dir))foreach(string file in Directory.GetFiles(dir,"*.json").OrderBy(v=>v)){templates.Add(file);Templates.Items.Add(Path.GetFileNameWithoutExtension(file));}
            StartProject(Path.Combine(installation,"channels",ChannelTable.DefaultFile));Bind();saved=Project.Encode();
        }
        private Menu BuildMenu()
        {
            var m=new Menu();var file=new MenuItem {Header="文件(_F)"};m.Items.Add(file);Item(file,"新建控制工程…",NewProject);Item(file,"打开工程…",Open);Item(file,"保存…",Save);Item(file,"导入算法配置…",ImportAlgorithm);Item(file,"退出",Close);
            var algorithm=new MenuItem {Header="算法(_A)"};m.Items.Add(algorithm);Item(algorithm,"参数与生效状态…",OpenParameters);Item(algorithm,"原始算法配置…",EditAlgorithm);Item(algorithm,"选择通道表…",PickTable);
            var view=new MenuItem {Header="视图(_V)"};m.Items.Add(view);var tools=new MenuItem {Header="图标工具栏",IsCheckable=true,IsChecked=true};tools.Click+=(s,e)=>SetToolbar(tools.IsChecked);view.Items.Add(tools);Item(view,"传感器显示…",OpenSensors);Item(view,"明暗主题",ToggleTheme);Item(view,"暂停/恢复曲线显示",PauseDisplay);
            var help=new MenuItem {Header="帮助(_H)"};m.Items.Add(help);Item(help,"接入与数据说明",()=>ToolWindow.Editor(this,"接入说明","先在仿真平台建立外部控制模式的运行，查看对应潜器的 UDP/TCP 地址与端口，再由本应用连接。\n\n平台保留三维场景、传感器、姿态、轨迹和曲线。控制应用独立计算；参数、通道与目标在这里设置。\n\n本窗口只展示真实接入数据。候选输出须由平台完成物理步后确认；网络握手不代表算法已运行。\n\n曲线为最多6000个物理确认采样；完整输入、候选输出、实际执行量、命令和回执保存在每次连接的 io.ndjson。\n\n断开只结束本应用接入，平台按绑定策略处理。重新连接不是恢复算法积分，须建立新的受支持运行。\n\n本程序只用六通道工程：按通道表设置各通道的开环或闭环目标，用通道 PID 算法计算，可另加“深度俯仰”或“LOS 航路”导引。",null,true));return m;
        }
        private static void Item(MenuItem parent,string label,Action action){var item=new MenuItem {Header=label};item.Click+=(s,e)=>action();parent.Items.Add(item);}
        private void Label(string value){var label=Theme.Text(value);label.Margin=new Thickness(0,14,0,7);label.FontWeight=FontWeights.SemiBold;setup.Children.Add(label);}
        private void Field(string name,UIElement input){var label=Theme.Text(name,true);label.Margin=new Thickness(0,6,0,4);setup.Children.Add(label);setup.Children.Add(input);}
        private void BuildSetup()
        {
            Label("连接");Field("工程",ProjectName);var endpoint=new Grid();foreach(var width in new[]{new GridLength(1,GridUnitType.Star),new GridLength(80),new GridLength(74)})endpoint.ColumnDefinitions.Add(new ColumnDefinition {Width=width});Host.Margin=new Thickness(0,0,6,0);Port.Margin=new Thickness(0,0,6,0);Grid.SetColumn(Port,1);Grid.SetColumn(Transport,2);endpoint.Children.Add(Host);endpoint.Children.Add(Port);endpoint.Children.Add(Transport);Transport.Items.Add("UDP");Transport.Items.Add("TCP");Field("平台地址 / 端口 / 传输",endpoint);
            setup.Children.Add(Connection);
            var connectionActions = new WrapPanel { Margin=new Thickness(0,6,0,0) };
            connectionActions.Children.Add(Theme.Button("连接本机仿真", () => ConnectFromFile(Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),"OceanSim","desktop-shell","active-connection.json")), "Green"));
            connectionActions.Children.Add(connect);
            connectionActions.Children.Add(disconnect);
            connectionActions.Children.Add(Theme.Button("结束仿真", async () => {
                try { var reply=await Bridge.Command("run.stop"); Message.Text=Json.Flag(reply,"ok")?"已请求平台结束，等待封存。":Json.Text(reply,"error"); }
                catch(Exception e){Message.Text=e.Message;}
            }, "Amber"));
            setup.Children.Add(connectionActions);
            Label("算法");Field("运动控制算法",Templates);setup.Children.Add(algorithmSource);Templates.SelectionChanged+=(s,e)=>{if(binding||Templates.SelectedIndex<0)return;if(Bridge.IsRunning){Message.Text="连接期间不能替换算法；请先断开并重建运行。";return;}string text=File.ReadAllText(templates[Templates.SelectedIndex],System.Text.Encoding.UTF8);if(Json.Text(Json.Parse(text),"id")!=ChannelPlan.Algorithm){Message.Text="外部控制程序只运行通道 PID 算法，这份预置不能用。";return;}Project.AlgorithmJson=text;Project.Source="预置 / "+Path.GetFileName(templates[Templates.SelectedIndex]);algorithmSource.Text=Json.Text(Json.Parse(Project.AlgorithmJson),"id");Message.Text="已选择算法配置，尚未连接。";};
            var more=new StackPanel {Orientation=Orientation.Horizontal,Margin=new Thickness(0,8,0,0)};more.Children.Add(Theme.Button("导入…",ImportAlgorithm));more.Children.Add(Theme.Button("配置…",EditAlgorithm));more.Children.Add(Theme.Button("参数…",OpenParameters));setup.Children.Add(more);
            Field("导引",channelGuidanceText);var channelGuidanceActions=new WrapPanel {Margin=new Thickness(0,7,0,0)};
            channelGuidanceActions.Children.Add(Theme.Button("深度俯仰…",()=>EditChannelGuidance("depth-pitch")));channelGuidanceActions.Children.Add(Theme.Button("LOS 航路…",()=>EditChannelGuidance("los-path")));
            channelGuidanceActions.Children.Add(Theme.Button("移除",RemoveChannelGuidance));channelGuidanceActions.Children.Add(Theme.Button("运行中改参考…",EditChannelGuidanceReference));setup.Children.Add(channelGuidanceActions);
            Label("通道与目标");
            manualControls.Children.Add(tableName);
            manualControls.Children.Add(channelRows);
            setup.Children.Add(manualControls);
            var changes = new WrapPanel { Margin=new Thickness(0,8,0,0) };
            changes.Children.Add(reference);
            changes.Children.Add(fill);
            demoTarget.Click+=(s,e)=>FillDemoTarget(); changes.Children.Add(demoTarget);
            setup.Children.Add(changes);
            Label("灯");lampNote.TextWrapping=TextWrapping.Wrap;setup.Children.Add(lampNote);setup.Children.Add(lampRows);   // R43：运行中调灯的亮度（light.set）
        }
        // R43：每盏灯一行：名称、亮度滑块（0～100 %，松手时提交）、平台回报的当前功率
        private void RefreshLamps(OceanSim.ControlLab.Monitor m)
        {
            if(m.LampsVersion==lampsShown)return;lampsShown=m.LampsVersion;
            if(!m.LampControl||m.Lamps.Length==0){lampRows.Children.Clear();lampSliders.Clear();lampReadouts.Clear();lampNote.Visibility=Visibility.Visible;return;}
            lampNote.Visibility=Visibility.Collapsed;
            if(lampSliders.Count!=m.Lamps.Length||m.Lamps.Any(l=>!lampSliders.ContainsKey(l.Id)))
            {
                lampRows.Children.Clear();lampSliders.Clear();lampReadouts.Clear();
                foreach(var lamp in m.Lamps)
                {
                    var row=new Grid {Margin=new Thickness(0,4,0,0)};row.ColumnDefinitions.Add(new ColumnDefinition {Width=new GridLength(70)});row.ColumnDefinitions.Add(new ColumnDefinition());row.ColumnDefinitions.Add(new ColumnDefinition {Width=new GridLength(96)});
                    var name=Theme.Text(lamp.Id,true);name.VerticalAlignment=VerticalAlignment.Center;row.Children.Add(name);
                    var slider=new Slider {Minimum=0,Maximum=100,TickFrequency=5,IsSnapToTickEnabled=true,VerticalAlignment=VerticalAlignment.Center,ToolTip="亮度（松手时交给平台，下一步生效）"};Grid.SetColumn(slider,1);row.Children.Add(slider);
                    var readout=Theme.Text("",true);readout.VerticalAlignment=VerticalAlignment.Center;readout.Margin=new Thickness(8,0,0,0);Grid.SetColumn(readout,2);row.Children.Add(readout);
                    string id=lamp.Id;
                    // 松手（拖动或点击轨道）、方向键以后取最终值交一次
                    slider.PreviewMouseLeftButtonUp+=(s,e)=>Dispatcher.BeginInvoke(new Action(()=>SetLamp(id,slider.Value/100.0)),DispatcherPriority.Background);
                    slider.KeyUp+=(s,e)=>SetLamp(id,slider.Value/100.0);
                    lampSliders[id]=slider;lampReadouts[id]=readout;lampRows.Children.Add(row);
                }
            }
            foreach(var lamp in m.Lamps)
            {
                var slider=lampSliders[lamp.Id];if(!slider.IsMouseCaptureWithin&&!slider.IsKeyboardFocusWithin)slider.Value=Math.Round(lamp.Level*100);
                lampReadouts[lamp.Id].Text=(lamp.Level*100).ToString("0",CultureInfo.InvariantCulture)+" % · "+lamp.PowerW.ToString("0.#",CultureInfo.InvariantCulture)+" W";
            }
        }
        private async void SetLamp(string device,double level)
        {
            try
            {
                var reply=await Bridge.Command("lamps.set",new Dictionary<string,object>{{"device",device},{"level",level}});
                Message.Text=Json.Flag(reply,"ok")?"已交调灯请求："+device+" → "+(level*100).ToString("0",CultureInfo.InvariantCulture)+" %（下一步生效）":Json.Text(reply,"error");
            }
            catch(Exception e){Message.Text=e.Message;}
        }
        private void BuildTabs()
        {
            var charts=new DockPanel {Margin=new Thickness(12,6,12,10)};var top=new StackPanel {Orientation=Orientation.Horizontal,Margin=new Thickness(0,0,0,5)};DockPanel.SetDock(top,Dock.Top);charts.Children.Add(top);Quantity.Width=184;top.Children.Add(Quantity);Quantity.SelectionChanged+=(s,e)=>SetQuantity();top.Children.Add(Theme.Text("   仅已确认物理步"));
            var footer=new StackPanel {Margin=new Thickness(0,4,0,0)};DockPanel.SetDock(footer,Dock.Bottom);footer.Children.Add(Exact);charts.Children.Add(footer);charts.Children.Add(Plot);Plot.SelectionChanged=ShowExact;Tabs.Items.Add(new TabItem {Header="响应曲线",Content=charts});
            var io=new DockPanel {Margin=new Thickness(12,8,12,10)};var bar=new DockPanel {Margin=new Thickness(0,0,0,8)};DockPanel.SetDock(bar,Dock.Top);io.Children.Add(bar);var copy=Theme.Button("复制精确值",CopyValue);DockPanel.SetDock(copy,Dock.Right);bar.Children.Add(copy);var searchLabel=Theme.Text("搜索字段或值  ",true);DockPanel.SetDock(searchLabel,Dock.Left);bar.Children.Add(searchLabel);bar.Children.Add(Search);Search.TextChanged+=(s,e)=>RefreshFields();IoTable.ItemsSource=fields;
            IoTable.Columns.Add(Column("来源 / 时间步","Source",230));IoTable.Columns.Add(Column("字段","Name",300));IoTable.Columns.Add(Column("完整精度值","Value",new DataGridLength(1,DataGridLengthUnitType.Star)));IoTable.Columns.Add(Column("单位","Unit",75));IoTable.MouseDoubleClick+=(s,e)=>{if(IoTable.SelectedItem is Field f)ToolWindow.Editor(this,"精确数据 · "+f.Name,f.Source+"\n"+f.Name+"\n"+f.Value+" "+f.Unit,null,true);};DockPanel.SetDock(Identity,Dock.Bottom);io.Children.Add(Identity);io.Children.Add(IoTable);var details=new TabControl(); details.Items.Add(new TabItem {Header="完整输入输出",Content=io}); Tabs.Items.Add(new TabItem {Header="详情",Content=details});
            EventLog.IsReadOnly=true;EventLog.AcceptsReturn=true;EventLog.TextWrapping=TextWrapping.Wrap;EventLog.VerticalScrollBarVisibility=ScrollBarVisibility.Auto;EventLog.Margin=new Thickness(12,10,12,10);details.Items.Add(new TabItem {Header="事件与回执",Content=EventLog});
            Sensors=new SensorPanel(this){Margin=new Thickness(14,10,14,12)};Tabs.Items.Add(new TabItem {Header="传感器",Content=Sensors});
        }
        private static DataGridTextColumn Column(string name,string binding,DataGridLength width)=>new DataGridTextColumn {Header=name,Binding=new Binding(binding),Width=width};
        public void SetToolbar(bool visible){Toolbar.Visibility=visible?Visibility.Visible:Visibility.Collapsed;root.RowDefinitions[1].Height=new GridLength(visible?36:0);}
        public void PauseDisplay(){displayPaused=!displayPaused;Message.Text=displayPaused?"曲线显示已暂停；算法和完整记录继续。":"曲线显示已恢复。";if(!displayPaused)rendered=-1;}
        public void ToggleTheme(){Theme.Light=!Theme.Light;Theme.Apply();ApplyTheme();SetQuantity();foreach(var window in ToolWindow.AllOwned(this).OfType<ToolWindow>())window.ApplyTheme();}
        private void ApplyTheme()=>Caption?.ApplyTheme(Theme.Light?"#F3F4F6":"#2B2D30",Theme.Light?"#252830":"#DFE1E5",Theme.Light?"#E7E9ED":"#393B40");
        public void Bind()
        {
            binding=true;ProjectName.Text=Project.Name;Host.Text=Project.Host;Port.Text=Project.Port.ToString(CultureInfo.InvariantCulture);Transport.SelectedIndex=Project.Transport=="tcp"?1:0;Templates.SelectedIndex=templates.FindIndex(f=>Json.Encode(Json.Parse(File.ReadAllText(f,System.Text.Encoding.UTF8)))==Json.Encode(Json.Parse(Project.AlgorithmJson)));Templates.ToolTip=Project.Source;algorithmSource.Text=Json.Text(Json.Parse(Project.AlgorithmJson),"id")+(Templates.SelectedIndex<0?" · 自有配置":"");BuildRows();binding=false;
        }
        public Project Capture(bool validate=true)
        {
            var p=Project.Copy();p.Name=ProjectName.Text;p.Host=Host.Text;p.Transport=Transport.SelectedIndex==1?"tcp":"udp";p.Port=int.TryParse(Port.Text,out var port)?port:0;if(validate)foreach(var row in Rows)if(!row.Valid)throw new ArgumentException(row.Channel.Name+"的目标必须是数字。");
            if(Rows.Length>0&&p.Channels!=null)p.Channels=new ChannelPlan(p.Channels.Table,Rows.Select(r=>r.Setting()).ToArray());
            if(validate)p.Validate();return p;
        }
        private string connectionFile, demoRun;
        private double? demoDepth;
        private readonly Button demoTarget = new Button { Content="填入定深演示目标", Margin=new Thickness(4,0,0,0) };
        private void FillDemoTarget()
        {
            var row = Rows.FirstOrDefault(r => r.Channel.Closed?.Id == "depth");
            if (row == null || !demoDepth.HasValue || !row.Target.IsEnabled) return;
            row.Set(true,demoDepth.Value);
            Message.Text="已填入 "+demoDepth.Value.ToString("0.##",CultureInfo.InvariantCulture)+" m。核对所有通道，点“提交目标与通道”开始观察。";
        }
        private string ReadConnection(string file)
        {
            var info = new FileInfo(file);
            if (!info.Exists) throw new IOException("没有找到本机运行，请先在平台开始仿真。");
            if (info.Length > 4096) throw new InvalidDataException("连接信息文件过大。");
            var value = Json.Parse(File.ReadAllText(info.FullName));
            string id = Json.Text(value, "runId");
            string host = Json.Text(value, "host"), transport = Json.Text(value, "transport");
            long port = Json.Integer(value, "port");
            if (Json.Integer(value, "schemaVersion") != 1 || !Guid.TryParseExact(id, "N", out _) ||
                host != "127.0.0.1" || (transport != "udp" && transport != "tcp") || port < 1 || port > 65535)
                throw new InvalidDataException("本机连接信息无效，请重新开始平台仿真。");
            demoDepth = null;
            demoRun = id;
            if (Json.Get(value,"startDepthM") != null && Json.Get(value,"seabedDepthM") != null)
            {
                double start = Json.Number(value,"startDepthM"), bottom = Json.Number(value,"seabedDepthM");
                if (start >= 0 && start < bottom)
                {
                    if (start + 1 <= bottom - 0.5) demoDepth = start + 1;
                    else if (start - 1 >= 0.5) demoDepth = start - 1;
                }
            }
            Host.Text = host;
            Port.Text = port.ToString(CultureInfo.InvariantCulture);
            Transport.SelectedIndex = transport == "udp" ? 0 : 1;
            return id;
        }

        public void ConnectFromFile(string file, bool useDemoDefaults=false)
        {
            if (Bridge.IsRunning) { Message.Text = "请先断开当前会话。"; return; }
            connectionFile = Path.GetFullPath(file);
            if(useDemoDefaults)
            {
                try
                {
                    ReadConnection(connectionFile);
                    var depth=Rows.FirstOrDefault(r=>r.Channel.Closed?.Id=="depth");
                    if(demoDepth.HasValue && depth!=null) depth.Set(true,demoDepth.Value);
                }
                catch(Exception e){Message.Text=e.Message;return;}
            }
            Connect(false);
        }

        public void Connect() { connectionFile = null; demoRun=null; demoDepth=null; Connect(false); }
        public void Connect(bool confirmed)
        {
            try
            {
                string expectedRun = connectionFile == null ? null : ReadConnection(connectionFile);
                Project=Capture();var risk=Project.Channels?.SurfaceRisk();
                if(!confirmed&&risk!=null&&risk.Length>0){ToolWindow.Confirm(this,"目标深度是 0 米",string.Join("、",risk)+"通道是闭环，目标是 0 米。深度从水面算起，0 米就是水面：连接后潜航器会往水面上浮。\n\n想让它停在当前深度：先取消，把目标改成当前深度再连接；或者取消勾选，连接后用“填入当前值”。",()=>Connect(true),acceptText:"仍然连接",acceptTone:"Amber");return;}
                Bridge.Start(Project,Installation,Path.Combine(DataDirectory,"records"),expectedRun,true);rendered=-1;Message.Text="连接中；算法配置和输出以实际回执为准。";
            }
            catch(Exception e){Message.Text=e.Message;}
        }
        public async void Disconnect(){try{await Bridge.Disconnect();Message.Text="本应用已断开；平台是否暂停由其绑定策略决定。";}catch(Exception e){Message.Text=e.Message;}}
        public async Task<object> ApplyReference()
        {
            try{var p=Capture();Able(p.Channels);var reply=await Bridge.Command("channels.set",channels:p.Channels.Wire());
                Project=p;Message.Text=Json.Flag(reply,"ok")?"目标已接受；曲线以算法实际采用/物理确认为准。":Json.Text(reply,"error");return reply;}catch(Exception e){Message.Text=e.Message;return new {ok=false,error=e.Message};}
        }
        private void Able(ChannelPlan plan)
        {
            lock(Bridge.Monitor.Gate)
            {
                if(Bridge.Monitor.Abilities==null)throw new InvalidOperationException("还没有收到平台的通道能力，请稍后再提交。");
                for(int i=0;i<plan.Settings.Length;i++)
                {
                    var s=plan.Settings[i];var c=plan.Table.Channels[i];var a=Bridge.Monitor.Abilities[c.Id];
                    if(s.Mode=="closed"&&!a.Closed)throw new InvalidOperationException(c.Name+"不能闭环："+a.ClosedText());
                    if(s.Mode=="open"&&!a.Open)throw new InvalidOperationException(c.Name+"不能开环："+ChannelAbility.Explain(a.OpenReason));
                    if(s.Mode=="open"&&Math.Abs(s.OpenTarget)>a.Limit)throw new InvalidOperationException(c.Name+"的目标超过平台上限 "+a.Limit.ToString("0.###",CultureInfo.InvariantCulture)+" "+c.OpenUnit+"。");
                }
            }
        }
        public void FillMeasured()
        {
            Sample sample;lock(Bridge.Monitor.Gate)sample=Bridge.Monitor.Samples.LastOrDefault();
            int count=Rows.Count(r=>r.FillMeasured(sample));
            Message.Text=count==0?"没有可以填入的实测值：请先连接并运行一步，并勾选通道。":"已填入 "+count+" 个通道的当前值，点“提交目标与通道”后生效。";
        }
        private void BuildRows()
        {
            channelRows.Children.Clear();Rows=new ChannelRow[0];
            if(Project.Channels==null)tableName.Text="没有通道表，请用“算法 → 选择通道表”。";
            else try
            {
                var plan=Project.Channels;
                Rows=plan.Table.Channels.Select((c,i)=>new ChannelRow(c,plan.Settings[i],plan.Table.Shared(c))).ToArray();
                foreach(var row in Rows)channelRows.Children.Add(row.View);
                if(Project.ChannelGuidanceJson!=null){var guided=ChannelGuidance.GuidedChannels(Json.Parse(Project.ChannelGuidanceJson),plan.Table);foreach(var row in Rows.Where(r=>guided.Contains(r.Channel.Id)))row.Guide();}
                tableName.Text=plan.Table.Name+(plan.Table.Channels.Any(c=>c.Open)?" · 勾选=闭环，不勾选=开环":" · 勾选=闭环");
            }
            catch(Exception e){tableName.Text="不能显示通道："+e.Message;}
            channelGuidanceText.Text=Project.Channels==null?"请先选择通道表。":Project.ChannelGuidanceJson==null?"无：各通道按上面填的目标。":ChannelGuidanceSummary(Json.Parse(Project.ChannelGuidanceJson));
            BuildCharts();
        }
        private void StartProject(string table)
        {
            Project=new Project();
            if(File.Exists(table))Project.Channels=ChannelTable.Load(table).Defaults();
            string first=templates.FirstOrDefault(f=>Json.Text(Json.Parse(File.ReadAllText(f,System.Text.Encoding.UTF8)),"id")==ChannelPlan.Algorithm);
            if(first!=null){Project.AlgorithmJson=File.ReadAllText(first,System.Text.Encoding.UTF8);Project.Source="预置 / "+Path.GetFileName(first);}
        }
        public void NewProject()
        {
            if(Bridge.IsRunning){Message.Text="请先断开再新建工程。";return;}
            Action create=()=>{StartProject(Path.Combine(Installation,"channels",ChannelTable.DefaultFile));path=null;Bind();saved=Project.Encode();Message.Text="已新建控制工程："+(Project.Channels?.Table.Name??"没有通道表")+"。";};
            if(Dirty)ToolWindow.Confirm(this,"新建控制工程？","当前工程有修改，新建会放弃没有保存的内容。",create);else create();
        }
        public void PickTable()
        {
            if(Bridge.IsRunning){Message.Text="请先断开再更换通道表。";return;}
            ToolWindow.PathPicker(this,"选择通道表",Path.Combine(Installation,"channels"),false,SetTable);
        }
        public void SetTable(string file)
        {
            if(Bridge.IsRunning)throw new InvalidOperationException("请先断开再更换通道表。");
            var table=ChannelTable.Load(file);var next=Capture(false);next.Channels=table.Defaults();
            next.Validate();Project=next;Bind();Message.Text="已换成通道表“"+table.Name+"”，目标恢复为表里的默认值。";
        }
        private readonly TextBlock channelGuidanceText=Theme.Text("",true);
        private static string Num(object d,string key)=>Json.Number(d,key).ToString("0.###",CultureInfo.InvariantCulture);
        private static string ChannelGuidanceSummary(object d)
        {
            string text=ChannelGuidance.Title(Json.Text(d,"kind"))+" · 前进 "+Num(d,"surgeSpeedMps")+" m/s";
            if(Json.Text(d,"kind")=="los-path")text+=" · "+Json.Array(Json.Get(d,"waypointsNeM")).Length+" 个航点";
            if(ChannelGuidance.DepthKeeping(d))text+=" · 目标深度 "+Num(d,"targetDepthM")+" m";
            return text;
        }
        private static string ChannelGuidanceTemplate(string kind)=>kind=="depth-pitch"
            ?"{\n  \"kind\": \"depth-pitch\",\n  \"everySteps\": 10,\n  \"surgeSpeedMps\": 0.8,\n  \"targetDepthM\": 24,\n  \"depthGain\": 0.3,\n  \"maximumPitchRad\": 0.35\n}"
            :"{\n  \"kind\": \"los-path\",\n  \"everySteps\": 10,\n  \"surgeSpeedMps\": 0.8,\n  \"waypointsNeM\": [[0, 0], [20, 0], [20, 15]],\n  \"lookaheadM\": 4,\n  \"acceptanceM\": 1.5,\n  \"endBehavior\": \"stop-surge\"\n}";
        private void EditChannelGuidance(string kind)
        {
            if(Bridge.IsRunning){Message.Text="请先断开再更换导引；运行中只能改参考。";return;}
            if(Project.Channels==null){Message.Text="六通道导引只用于通道表工程，请先用“算法 → 选择通道表”。";return;}
            string current=Project.ChannelGuidanceJson!=null&&Json.Text(Json.Parse(Project.ChannelGuidanceJson),"kind")==kind?Project.ChannelGuidanceJson:ChannelGuidanceTemplate(kind);
            new GuidanceWindow(this,kind,current,false,text=>{SetChannelGuidance(text);return Task.CompletedTask;}).Show();
        }
        // Setting a guidance closes the loops it drives and switches off a closed depth channel when the pitch keeps the depth.
        public void SetChannelGuidance(string text)
        {
            if(Bridge.IsRunning)throw new InvalidOperationException("请先断开再更换导引。");
            var guidance=ChannelGuidance.Parse(text);var next=Capture(false);if(next.Channels==null)throw new ArgumentException("六通道导引只用于通道表工程。");
            var guided=ChannelGuidance.GuidedChannels(guidance,next.Channels.Table);var changed=new List<string>();
            for(int i=0;i<next.Channels.Settings.Length;i++)
            {
                var c=next.Channels.Table.Channels[i];var s=next.Channels.Settings[i];
                if(guided.Contains(c.Id)&&s.Mode!="closed"){s.Mode="closed";changed.Add(c.Name+"改为闭环");}
                else if(c.Closed?.Id=="depth"&&ChannelGuidance.DepthKeeping(guidance)&&s.Mode=="closed"){s.Mode="off";changed.Add(c.Name+"关闭（俯仰保持深度）");}
            }
            next.ChannelGuidanceJson=Json.Encode(guidance);next.Validate();Project=next;Bind();
            Message.Text="已设导引："+ChannelGuidanceSummary(guidance)+(changed.Count>0?"；"+string.Join("，",changed):"")+"。仍须保存项目文件。";
        }
        private void RemoveChannelGuidance()
        {
            if(Bridge.IsRunning){Message.Text="请先断开再移除导引。";return;}
            if(Project.ChannelGuidanceJson==null){Message.Text="当前没有六通道导引。";return;}
            var next=Capture(false);next.ChannelGuidanceJson=null;Project=next;Bind();Message.Text="已移除六通道导引；各通道回到自己的目标。";
        }
        private void EditChannelGuidanceReference()
        {
            if(Project.ChannelGuidanceJson==null){Message.Text="当前没有六通道导引。";return;}
            if(!Bridge.IsRunning){Message.Text="连接后才能在运行中改参考；断开时请直接改导引。";return;}
            var d=Json.Parse(Project.ChannelGuidanceJson);var seed=new Dictionary<string,object>{{"surgeSpeedMps",Json.Get(d,"surgeSpeedMps")}};
            if(ChannelGuidance.DepthKeeping(d))seed["targetDepthM"]=Json.Get(d,"targetDepthM");if(Json.Text(d,"kind")=="los-path")seed["waypointsNeM"]=Json.Get(d,"waypointsNeM");
            new GuidanceWindow(this,Json.Text(d,"kind"),Json.Encode(seed),true,async text=>{ var reply=await SubmitChannelGuidanceReference(text); if(!Json.Flag(reply,"ok"))throw new InvalidOperationException(Json.Text(reply,"error")); }).Show();
        }
        public async System.Threading.Tasks.Task<object> SubmitChannelGuidanceReference(string text)
        {
            var reply=await Bridge.Command("guidance.reference.set",reference:Json.Parse(text));
            Message.Text=Json.Flag(reply,"ok")?"导引参考已提交（第 "+Json.Integer(Json.Get(reply,"guidanceReference"),"revision")+" 版），下一个导引周期生效。":"导引参考没有被接受："+Json.Text(reply,"error");
            return reply;
        }
        public void OpenSensors(){try{if(SensorView!=null&&SensorView.IsVisible){SensorView.Activate();return;}SensorView=new SensorWindow(this);SensorView.Show();}catch(Exception e){Message.Text=e.Message;}}
        private void ImportAlgorithm()
        {
            if(Bridge.IsRunning){Message.Text="请先断开再导入算法。";return;}ToolWindow.PathPicker(this,"导入算法配置",Path.Combine(Installation,"templates"),false,p=>{if(new FileInfo(p).Length>65536)throw new ArgumentException("算法配置超过64KiB。");var text=File.ReadAllText(p,System.Text.Encoding.UTF8);var next=Capture(false);next.AlgorithmJson=text;next.Validate();Project=next;Project.Source=p;Bind();});
        }
        private void EditAlgorithm()
        {
            ToolWindow.Editor(this,"原始算法配置",Project.AlgorithmJson,value=>{if(Bridge.IsRunning)throw new InvalidOperationException("连接期间请使用在线参数窗口；替换算法须先断开。");var p=Capture(false);p.AlgorithmJson=value;p.Validate();Project=p;Project.Source="手动配置";Bind();},Bridge.IsRunning);
        }
        public void OpenParameters()
        {
            if(Parameters!=null&&Parameters.IsVisible){Parameters.Activate();return;}try{lock(Bridge.Monitor.Gate)if(Bridge.IsRunning&&Bridge.Monitor.Configuration==null)throw new InvalidOperationException("正在等待算法配置，请收到配置回执后再编辑参数。");Parameters=new ParameterWindow(this);Parameters.Show();}catch(Exception e){Message.Text=e.Message;}
        }
        public void Save()
        {
            try{Capture();ToolWindow.PathPicker(this,"保存工程",path??Path.Combine(DataDirectory,"控制研究.json"),true,p=>{Project=Capture();Project.Save(p);path=p;saved=Project.Encode();Message.Text="已保存研究配置。运行实际参数另见记录与回执。";});}catch(Exception e){Message.Text=e.Message;}
        }
        public void Open()
        {
            if(Bridge.IsRunning){Message.Text="请先断开再切换工程。";return;}Action choose=()=>ToolWindow.PathPicker(this,"打开工程",DataDirectory,false,LoadProject);if(Dirty)ToolWindow.Confirm(this,"放弃未保存的配置？","当前工程有修改。继续打开将放弃未保存的内容。",choose);else choose();
        }
        public void LoadProject(string file)
        {
            var next=Project.Load(file);bool frozen=Project.IsFrozenExport(file);Project=next;path=frozen?null:file;Bind();saved=Project.Encode();
            Message.Text=frozen?"已打开平台初始工程；修改请另存为工程。":"已打开项目；尚未连接。";
        }
        private void CopyValue(){try{if(IoTable.SelectedItem is Field f){Clipboard.SetText(f.Name+" = "+f.Value+" "+f.Unit);Message.Text="已复制完整精度值。";}}catch(System.Runtime.InteropServices.ExternalException){Message.Text="剪贴板正忙，请稍后重试。";}}
        public void Refresh()
        {
            var m=Bridge.Monitor;lock(m.Gate)
            {
                Connection.Text=(m.PlatformState==null?"":"平台 "+m.PlatformState+"   /   ")+m.State;Theme.Resource(Connection,TextBlock.ForegroundProperty,m.Error!=null?"Red":m.LostFeedback!=null?"Amber":m.Configured?"Green":"Muted");Identity.Text="运行 "+(m.RunId??"—")+"   /   潜器 "+(m.EntityId??"—")+"   /   会话 "+(m.SessionId??"—")+(m.TruthWithheld?"   /   正式运行：只给已装设备的测量，真值：正式运行不提供":m.ObservationSource=="ideal-debug"?"   /   理想测量（调试）":"");Counters.Text=m.Configured||m.CommitCount>0?"提交步 "+m.Step+" · "+(m.Step*m.StepSeconds).ToString("0.000",CultureInfo.InvariantCulture)+" s":"提交步 — · 时间 —";
                
                connect.IsEnabled=!Bridge.IsRunning;disconnect.IsEnabled=Bridge.IsRunning;Host.IsEnabled=Port.IsEnabled=Transport.IsEnabled=Templates.IsEnabled=!Bridge.IsRunning;reference.IsEnabled=m.Configured&&Bridge.IsRunning;RefreshRows(m);RefreshLamps(m);
                var depthRow=Rows.FirstOrDefault(r=>r.Channel.Closed?.Id=="depth");
                demoTarget.IsEnabled = demoDepth.HasValue && demoRun==m.RunId && m.Configured && m.CommitCount==0 &&
                    depthRow?.Target.IsEnabled==true && m.Abilities!=null && m.Abilities.TryGetValue(depthRow.Channel.Id,out var ability) && ability.Closed;
                demoTarget.ToolTip=demoTarget.IsEnabled ? "从出发深度变化 1 m，提交前请核对当地水深和余量。" : "需要从平台打开、有水深余量的定深通道，并在首步前使用。";
                if(m.Error!=null)Message.Text=m.Error+" "+Bridge.Diagnostic;else if(m.LostFeedback!=null&&Bridge.IsRunning)Message.Text="测速信号中断，已停止计算："+m.LostFeedback+"。请取消勾选这个通道并提交，再到仿真程序点“继续”。";
                if(!displayPaused&&rendered!=m.CommitCount){Plot.Set(m.Samples.ToArray());rendered=m.CommitCount;if(m.Samples.Count==0)Exact.Text=NoSample;else if(Plot.Selected<0)ShowExact(m.Samples[m.Samples.Count-1]);}
                if(Tabs.SelectedIndex==1)RefreshFields();if(Tabs.SelectedIndex==1){string text=string.Join(Environment.NewLine,m.Events);if(EventLog.Text!=text)EventLog.Text=text;}Parameters?.RefreshStatus();
            }
        }
        private void RefreshRows(OceanSim.ControlLab.Monitor m)
        {
            bool list=Project.Channels!=null&&m.Table!=null;var sample=list&&m.Samples.Count>0?m.Samples[m.Samples.Count-1]:null;
            foreach(var row in Rows){ChannelAbility ability=null;if(list)m.Abilities?.TryGetValue(row.Channel.Id,out ability);double? held=list&&m.Held.TryGetValue(row.Channel.Id,out var seconds)?seconds:(double?)null;row.Refresh(ability,Bridge.IsRunning?sample:null,m.VelocitySource,held);}
            fill.Visibility=Project.Channels!=null?Visibility.Visible:Visibility.Collapsed;fill.IsEnabled=Bridge.IsRunning&&sample!=null;
        }
        public void RefreshFields()
        {
            string query=Search.Text??"";var next=Bridge.Monitor.Fields().Where(f=>query.Length==0||(f.Name+f.Source+f.Value).IndexOf(query,StringComparison.OrdinalIgnoreCase)>=0).ToArray();
            if(next.Length==fields.Count&&next.Select((f,i)=>f.Name==fields[i].Name&&f.Source.Split('·')[0]==fields[i].Source.Split('·')[0]).All(v=>v)){for(int i=0;i<next.Length;i++){fields[i].Value=next[i].Value;fields[i].Source=next[i].Source;fields[i].Unit=next[i].Unit;}}
            else{fields.Clear();foreach(var field in next)fields.Add(field);}
        }
        // Charts follow the project: a channel project gets one per closable channel of its table.
        private sealed class Chart {public string Title,Unit;public Func<string[],Plot.Series[]> Lines;}
        private static string TruthColor=>Theme.Light?"#287846":"#83C99B";
        private void Add(string title,string unit,Func<string[],Plot.Series[]> lines)=>charts.Add(new Chart {Title=title,Unit=unit,Lines=lines});
        private void AddThree(string title,string unit,string prefix,int start,string[] names)=>Add(title,unit,c=>Enumerable.Range(0,3).Select(i=>new Plot.Series(prefix+"."+(i+start),names[i],c[i])).ToArray());
        private void BuildCharts()
        {
            string key=Project.Channels==null?"":ChannelTable.Digest(Project.Channels.Table.TableJson);if(chartTable==key)return;chartTable=key;
            charts.Clear();
            if(Project.Channels!=null)foreach(var channel in Project.Channels.Table.Channels.Where(c=>c.Closed!=null))
            {
                var q=channel.Closed;string k="channel."+channel.Id+".";
                Add(channel.Name+"响应 / "+q.DisplayUnit,q.DisplayUnit,c=>new[]{new Plot.Series(k+"target","采用的目标",c[1],true,q.Scale),new Plot.Series(k+"measured","算法反馈",c[0],false,q.Scale),new Plot.Series(k+"truth","真值",TruthColor,false,q.Scale)});
            }
            AddThree("线速度 / m/s","m/s","velocity",0,new[]{"前向","横向","垂向"});
            AddThree("角速度 / rad/s","rad/s","velocity",3,new[]{"横滚","俯仰","航向"});
            AddThree("控制力 / N","N","actual",0,new[]{"实际 X","实际 Y","实际 Z"});
            AddThree("控制力矩 / N·m","N·m","actual",3,new[]{"实际 X","实际 Y","实际 Z"});
            Quantity.Items.Clear();foreach(var chart in charts)Quantity.Items.Add(chart.Title);
            int first=Project.Channels==null?0:Array.FindIndex(Project.Channels.Table.Channels.Where(c=>c.Closed!=null).ToArray(),c=>c.DefaultMode=="closed");
            Quantity.SelectedIndex=Math.Max(0,first);
        }
        private void SetQuantity()
        {
            if(Quantity.SelectedIndex<0||Quantity.SelectedIndex>=charts.Count)return;
            string[] colors=Theme.Light?new[]{"#225CB5","#8D5B10","#7351B5"}:new[]{"#77A8FA","#EDB56C","#B49AE8"};
            var chart=charts[Quantity.SelectedIndex];Plot.Unit=chart.Unit;Plot.Lines=chart.Lines(colors);
            Plot.InvalidateVisual();if(Plot.Samples.Length>0)ShowExact(Plot.Samples[Plot.Selected>=0?Plot.Selected:Plot.Samples.Length-1]);
        }
        private void ShowExact(Sample sample){Exact.Text="反馈来源 "+(sample.FeedbackQuality=="ideal"?"理想状态反馈":sample.FeedbackQuality??"未记录")+" · 提交步 "+sample.Step+" / t="+sample.Time.ToString("R",CultureInfo.InvariantCulture)+" s   "+string.Join("   ·   ",Plot.Lines.Where(l=>sample.Values.ContainsKey(l.Key)).Select(l=>l.Name+" "+(sample.Values[l.Key]*l.Scale).ToString("R",CultureInfo.InvariantCulture)+" "+Plot.Unit+" @"+sample.TimeFor(l.Key).ToString("R",CultureInfo.InvariantCulture)+"s"));}
        private void OnClosing(object sender,CancelEventArgs e)
        {
            if(exiting)return;bool dirty=Dirty||OwnedWindows.OfType<ToolWindow>().Any(w=>w.Dirty!=null&&w.Dirty());if(!dirty&&!Bridge.IsRunning){exiting=true;return;}e.Cancel=true;if(confirming)return;confirming=true;
            ToolWindow.Confirm(this,"退出控制研究工具？",(dirty?"存在未保存的配置或参数草稿。可取消并先保存。\n\n":"")+(Bridge.IsRunning?"退出将断开本控制应用；不关闭仿真平台。实际候选与参数结果请以完整日志为准。":"关闭仅影响本应用。"),async ()=>{try{await Bridge.Disconnect();exiting=true;foreach(var w in OwnedWindows.OfType<ToolWindow>().ToArray())w.PermitClose=true;Close();}catch(Exception error){confirming=false;Message.Text=error.Message;}},()=>confirming=false,acceptText:"退出",acceptTone:"Accent");
        }
        public void ForceExitForQa(){exiting=true;foreach(var w in OwnedWindows.OfType<ToolWindow>().ToArray())w.PermitClose=true;Close();}
    }
}

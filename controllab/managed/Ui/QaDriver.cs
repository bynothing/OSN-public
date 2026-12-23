using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Input;
using System.Windows.Threading;

namespace OceanSim.ControlLab.Ui
{
    // Explicit, local file-based UI acceptance driver. Disabled unless launched with --qa.
    // Calls the same controls/handlers; no network listener, cloud access or platform simulation.
    internal sealed class QaDriver
    {
        private readonly MainWindow window;private readonly string dir;private int last;private bool busy;private string pending;
        private readonly DispatcherTimer timer=new DispatcherTimer {Interval=TimeSpan.FromMilliseconds(50)};
        public QaDriver(MainWindow window,string directory){this.window=window;dir=directory;Directory.CreateDirectory(dir);}
        public void Start(){timer.Tick+=async(s,e)=>await Poll();timer.Start();}
        private async Task Poll()
        {
            string path=Path.Combine(dir,"request.json");if(busy||!File.Exists(path))return;busy=true;
            try
            {
                if(pending!=null){Publish();return;}
                var request=Json.Parse(File.ReadAllText(path,Encoding.UTF8));int id=(int)Json.Integer(request,"id");if(id<=last)return;last=id;
                object result;
                try{result=await Execute(Json.Text(request,"op"),request);}
                catch(Exception e){result=new {ok=false,error=e.ToString()};}
                pending=Json.Encode(new {id,result});Publish();
            }
            catch(IOException){}finally{busy=false;}
        }
        private void Publish()
        {
            string output=Path.Combine(dir,"response.json"),temp=output+".tmp";File.WriteAllText(temp,pending,new UTF8Encoding(false));if(File.Exists(output))File.Replace(temp,output,null);else File.Move(temp,output);pending=null;
        }
        private static System.Collections.Generic.IEnumerable<DependencyObject> Descendants(DependencyObject root)
        {
            for(int i=0;i<VisualTreeHelper.GetChildrenCount(root);i++){var child=VisualTreeHelper.GetChild(root,i);yield return child;foreach(var nested in Descendants(child))yield return nested;}
        }
        private async Task<object> Execute(string op,object request)
        {
            switch(op)
            {
                case "file.cancel":ToolWindow.AllOwned(window).First(w=>w.Title==Json.Text(request,"title")).Close();break;
                case "load":window.LoadProject(Json.Text(request,"path"));break;
                case "project.save":window.Save();break;
                case "project.open":window.Open();break;
                case "file.commit":
                    var picker=ToolWindow.AllOwned(window).OfType<ToolWindow>().First(w=>w.Title==Json.Text(request,"title"));
                    var input=Descendants(picker).OfType<TextBox>().First(b=>System.Windows.Automation.AutomationProperties.GetName(b)=="完整文件路径");input.Text=Json.Text(request,"path");
                    Descendants(picker).OfType<Button>().First(b=>Equals(b.Content,"保存")||Equals(b.Content,"打开")).RaiseEvent(new RoutedEventArgs(Button.ClickEvent));break;
                case "guidance.open":
                    Descendants(window).OfType<Button>().First(b => Equals(b.Content, Json.Text(request, "button"))).RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    break;
                case "guidance.edit-field":
                    var guide = ToolWindow.AllOwned(window).OfType<GuidanceWindow>().Single();
                    Descendants(guide).OfType<TextBox>().Single(b => System.Windows.Automation.AutomationProperties.GetName(b) == Json.Text(request, "field")).Text = Json.Text(request, "value");
                    break;
                case "guidance.apply":
                    var editing = ToolWindow.AllOwned(window).OfType<GuidanceWindow>().Single();
                    Descendants(editing).OfType<Button>().First(b => Equals(b.Content, "应用设置") || Equals(b.Content, "提交参考")).RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                    break;
                case "channel-guidance.set":window.SetChannelGuidance(Json.Text(request,"text"));break;
                case "channel-guidance.reference":return await window.SubmitChannelGuidanceReference(Json.Text(request,"text"));
                case "sensors.open":window.OpenSensors();break;
                case "sensors.close":window.SensorView?.Close();break;
                case "connect":window.Connect();break;
                case "connect.file":window.ConnectFromFile(Json.Text(request,"path"));break;
                case "disconnect":await window.Bridge.Disconnect();break;
                case "command":return await window.Bridge.Command(Json.Text(request,"command"),Json.Get(request,"request"),Json.Get(request,"reference"));
                case "channels.edit":foreach(var item in Json.Array(Json.Get(request,"rows")))window.Rows.Single(r=>r.Channel.Id==Json.Text(item,"id")).Set(Json.Flag(item,"closed"),Json.Number(item,"target"));break;
                case "channels.toggle":window.Rows.Single(r=>r.Channel.Id==Json.Text(request,"channel")).Closed.IsChecked=Json.Flag(request,"closed");break;
                case "channels.enable":window.Rows.Single(r=>r.Channel.Id==Json.Text(request,"channel")).Enabled.IsChecked=Json.Flag(request,"on");break;
                case "channels.submit":return await window.ApplyReference();
                case "channels.fill":window.FillMeasured();break;
                case "channels.table":window.SetTable(Json.Text(request,"path"));break;
                case "project.new":window.NewProject();break;
                case "project.write":window.Project=window.Capture();window.Project.Save(Json.Text(request,"path"));break;
                case "dialog.press":
                    var dialog=ToolWindow.AllOwned(window).First(w=>w.Title==Json.Text(request,"title"));
                    Descendants(dialog).OfType<Button>().First(b=>Equals(b.Content,Json.Text(request,"button"))).RaiseEvent(new RoutedEventArgs(Button.ClickEvent));break;
                case "parameters.open":window.OpenParameters();break;
                case "parameters.edit":window.Parameters.Edit(Json.Text(request,"key"),(int)Json.Integer(request,"axis"),Json.Text(request,"value"));break;
                case "parameters.submit":return await window.Parameters.Submit();
                case "parameters.cancel":return await window.Parameters.CancelPending();
                case "parameters.close":window.Parameters.Close();break;
                case "discard-tool":foreach(var tool in window.OwnedWindows.OfType<ToolWindow>().ToArray()){tool.PermitClose=true;tool.Close();}break;
                case "close-attempt":window.Close();break;
                case "pause-display":window.PauseDisplay();break;
                case "theme":if(Theme.Light!=Json.Flag(request,"light"))window.ToggleTheme();break;
                case "toolbar":window.SetToolbar(Json.Flag(request,"visible"));break;
                case "tab":window.Tabs.SelectedIndex=(int)Json.Integer(request,"index");break;
                case "quantity":window.Quantity.SelectedIndex=(int)Json.Integer(request,"index");break;
                case "size":window.Width=Json.Number(request,"width");window.Height=Json.Number(request,"height");break;
                case "exit":await window.Bridge.Disconnect();_ = window.Dispatcher.BeginInvoke(new Action(window.ForceExitForQa),DispatcherPriority.ApplicationIdle);break;
                case "snapshot":break;
                default:throw new ArgumentException("Unknown UI QA operation.");
            }
            window.Refresh();window.UpdateLayout();await window.Dispatcher.InvokeAsync(()=>{},DispatcherPriority.Render);
            string image=null;
            if(Json.Flag(request,"screenshot"))
            {
                image=Path.Combine(dir,last+"-"+(Theme.Light?"light":"dark")+".png");var dpi=VisualTreeHelper.GetDpi(window);var bitmap=new RenderTargetBitmap((int)Math.Ceiling(window.ActualWidth*dpi.DpiScaleX),(int)Math.Ceiling(window.ActualHeight*dpi.DpiScaleY),dpi.PixelsPerInchX,dpi.PixelsPerInchY,PixelFormats.Pbgra32);bitmap.Render(window);var encoder=new PngBitmapEncoder();encoder.Frames.Add(BitmapFrame.Create(bitmap));using(var f=File.Create(image))encoder.Save(f);
            }
            if(Json.Flag(request,"screenshot"))
            {
                int index=0;foreach(var tool in ToolWindow.AllOwned(window)){tool.UpdateLayout();var dpi=VisualTreeHelper.GetDpi(tool);var bitmap=new RenderTargetBitmap((int)Math.Ceiling(tool.ActualWidth*dpi.DpiScaleX),(int)Math.Ceiling(tool.ActualHeight*dpi.DpiScaleY),dpi.PixelsPerInchX,dpi.PixelsPerInchY,PixelFormats.Pbgra32);bitmap.Render(tool);var encoder=new PngBitmapEncoder();encoder.Frames.Add(BitmapFrame.Create(bitmap));using(var f=File.Create(Path.Combine(dir,last+"-tool-"+(++index)+".png")))encoder.Save(f);}
            }
            window.SensorView?.Refresh();window.Sensors.Refresh();
            var m=window.Bridge.Monitor;lock(m.Gate)return new {ok=true,sensors=new {summary=m.Sensors.Summary(),connected=m.Sensors.Connected,imagingChannel=m.Sensors.ImagingChannel,error=m.Sensors.Error,lastStep=m.Sensors.LastStep,frames=m.Sensors.Frames.Values.Select(f=>new {id=f.Id,kind=f.Kind,step=f.Step,frame=f.Frame,width=f.Width,height=f.Height,channels=f.Channels,bytes=f.Data.Length,encoding=f.Encoding,display=f.DisplayNote,sha256=BitConverter.ToString(System.Security.Cryptography.SHA256.Create().ComputeHash(f.Data)).Replace("-","").ToLowerInvariant()}).ToArray(),readings=m.Sensors.Readings.Values.Select(r=>new {sensor=r.Sensor,kind=r.Kind,step=r.Step,valid=r.Valid,values=r.Values.Count,status=r.Status,sequence=r.Sequence,deliveredStep=r.DeliveredStep,delivery=r.Delivery}).ToArray(),samplesVersion=m.Sensors.SamplesVersion,deviceStatus=m.Sensors.DeviceStatus.ToDictionary(x=>x.Key,x=>x.Value),window=window.SensorView!=null&&window.SensorView.IsVisible},visible=window.IsVisible,light=Theme.Light,projectSchema=Json.Integer(Json.Parse(window.Project.Encode()),"schemaVersion"),lostFeedback=m.LostFeedback,velocitySource=m.VelocitySource,observationSource=m.ObservationSource,identityText=window.Identity.Text,channelTable=window.Project.Channels?.Table.Id,algorithm=Json.Text(Json.Parse(window.Project.AlgorithmJson),"id"),rows=window.Rows.Select(r=>new {id=r.Channel.Id,name=r.Channel.Name,closed=r.Closed.IsChecked==true,mode=r.Mode,target=r.Target.Text,unit=r.Unit,closable=r.Closed.IsEnabled,text=r.LiveText}).ToArray(),charts=window.Quantity.Items.Cast<string>().ToArray(),lastValues=m.Samples.Count>0?m.Samples[m.Samples.Count-1].Values.Where(v=>v.Key.StartsWith("channel.",StringComparison.Ordinal)).ToDictionary(v=>v.Key,v=>v.Value):null,channelGuidanceJson=window.Project.ChannelGuidanceJson,state=m.State,error=m.Error,diagnostic=window.Bridge.Diagnostic,runId=m.RunId,entityId=m.EntityId,step=m.Step,computed=m.ComputedCount,commits=m.CommitCount,platformState=m.PlatformState,configured=m.Configured,sequence=m.Sequence,sourceStep=m.SourceStep,samples=m.Samples.Count,plotted=window.Plot.Samples.Length,displayPaused=window.DisplayPaused,parameterHash=Json.Text(m.Configuration,"parameterHash"),confirmedHash=Json.Text(m.ConfirmedConfiguration,"parameterHash"),pendingEventId=Json.Text(m.Configuration,"pendingEventId"),log=m.LogPath,message=window.Message.Text,exact=window.Exact.Text,fields=m.Fields(),events=m.Events.ToArray(),tools=ToolWindow.AllOwned(window).Select(w=>new {title=w.Title,visible=w.IsVisible}).ToArray(),plot=new {width=window.Plot.ActualWidth,height=window.Plot.ActualHeight,clip=window.Plot.ClipToBounds,bounds=window.Plot.PlotBounds.ToString()},image,toolbar=window.Toolbar.IsVisible,width=window.ActualWidth,height=window.ActualHeight};
        }
    }
}

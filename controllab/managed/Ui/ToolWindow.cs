using System;
using System.ComponentModel;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using OceanSim.DesktopShell;

namespace OceanSim.ControlLab.Ui
{
    internal class ToolWindow : Window
    {
        public readonly DockPanel Body=new DockPanel {Margin=new Thickness(16)};
        public readonly WindowCaption Caption;
        public bool PermitClose;
        public static System.Collections.Generic.IEnumerable<Window> AllOwned(Window root)
        {
            foreach(Window child in root.OwnedWindows){yield return child;foreach(var nested in AllOwned(child))yield return nested;}
        }
        public Func<bool> Dirty;
        private bool confirming;
        public ToolWindow(Window owner,string title,double width=760,double height=570)
        {
            Owner=owner;Title=title;Width=width;Height=height;MinWidth=400;MinHeight=260;WindowStartupLocation=WindowStartupLocation.CenterOwner;
            Caption=new WindowCaption(this,Body);Caption.SetTitle(title);ApplyTheme();Closing+=Protect;
            SourceInitialized+=(s,e)=>ScreenPlacement.Center(this,ScreenPlacement.MonitorOf(new System.Windows.Interop.WindowInteropHelper(owner).Handle),size=>{MinWidth=Math.Min(400,size.Width);MinHeight=Math.Min(260,size.Height);return new Size(Math.Min(width,size.Width),Math.Min(height,size.Height));});
            Closed+=(s,e)=>{if(owner.IsVisible)owner.Activate();};
        }
        public void ApplyTheme()=>Caption.ApplyTheme(Theme.Light?"#F3F4F6":"#2B2D30",Theme.Light?"#252830":"#DFE1E5",Theme.Light?"#E7E9ED":"#393B40");
        private void Protect(object sender,CancelEventArgs e)
        {
            if(PermitClose||Dirty==null||!Dirty())return;e.Cancel=true;if(confirming)return;confirming=true;
            Confirm(this,"放弃未保存的编辑？","关闭仅影响当前编辑窗口。已提交的算法参数以实际回执为准。",()=>{PermitClose=true;Close();},()=>confirming=false);
        }
        public static ToolWindow Confirm(Window owner,string title,string message,Action accept,Action cancel=null,string acceptText=null,string acceptTone="Accent")
        {
            var w=new ToolWindow(owner,title,480,270);var actions=new StackPanel {Orientation=Orientation.Horizontal,HorizontalAlignment=HorizontalAlignment.Right};DockPanel.SetDock(actions,Dock.Bottom);w.Body.Children.Add(actions);
            actions.Children.Add(Theme.Button("取消",()=>w.Close()));actions.Children.Add(Theme.Button(acceptText??"确认",()=>{w.PermitClose=true;w.Close();accept();},acceptTone));
            w.Body.Children.Add(Theme.Text(message));w.Closed+=(s,e)=>{if(!w.PermitClose)cancel?.Invoke();};w.Show();return w;
        }
        public static ToolWindow Editor(Window owner,string title,string text,Action<string> accept,bool readOnly=false)
        {
            var w=new ToolWindow(owner,title);var status=Theme.Text("",true);var foot=new StackPanel {Margin=new Thickness(0,10,0,0)};DockPanel.SetDock(foot,Dock.Bottom);w.Body.Children.Add(foot);foot.Children.Add(status);
            var buttons=new StackPanel {Orientation=Orientation.Horizontal,HorizontalAlignment=HorizontalAlignment.Right};foot.Children.Add(buttons);
            var editor=Theme.Input(title,text);editor.AcceptsReturn=true;editor.AcceptsTab=true;editor.TextWrapping=TextWrapping.NoWrap;editor.VerticalScrollBarVisibility=ScrollBarVisibility.Auto;editor.HorizontalScrollBarVisibility=ScrollBarVisibility.Auto;editor.FontFamily=new FontFamily("Consolas");editor.IsReadOnly=readOnly;w.Body.Children.Add(editor);
            buttons.Children.Add(Theme.Button("关闭",()=>w.Close()));if(!readOnly)buttons.Children.Add(Theme.Button("保存到配置",()=>{try{accept(editor.Text);w.PermitClose=true;w.Close();}catch(Exception error){status.Text=error.Message;}},"Accent"));
            w.Dirty=()=>!readOnly&&editor.Text!=text;w.Show();return w;
        }
        public static void PathPicker(Window owner,string title,string initial,bool save,Action<string> accept)
        {
            var w=new ToolWindow(owner,title,680,490);var path=Theme.Input("完整文件路径",initial);var status=Theme.Text("选择文件或填写完整路径",true);var footer=new StackPanel {Margin=new Thickness(0,10,0,0)};DockPanel.SetDock(footer,Dock.Bottom);w.Body.Children.Add(footer);footer.Children.Add(path);footer.Children.Add(status);
            var actions=new StackPanel {Orientation=Orientation.Horizontal,Margin=new Thickness(0,8,0,0)};footer.Children.Add(actions);
            var list=new ListBox();Theme.Resource(list,Control.BackgroundProperty,"Surface");Theme.Resource(list,Control.ForegroundProperty,"Ink");w.Body.Children.Add(list);
            Action<string> navigate=dir=>{try{var info=new DirectoryInfo(dir);list.Items.Clear();if(info.Parent!=null)list.Items.Add("[..] "+info.Parent.FullName);foreach(var d in info.GetDirectories())list.Items.Add("[目录] "+d.FullName);foreach(var f in info.GetFiles("*.json"))list.Items.Add(f.FullName);}catch(Exception e){status.Text=e.Message;}};
            navigate(Directory.Exists(initial)?initial:Path.GetDirectoryName(initial));list.MouseDoubleClick+=(s,e)=>{string selected=list.SelectedItem as string;if(selected==null)return;if(selected.StartsWith("[")){navigate(selected.Substring(selected.IndexOf(']')+2));}else path.Text=selected;};
            Action done=()=>{try{string value=Path.GetFullPath(path.Text);if(!save&&!File.Exists(value))throw new FileNotFoundException("文件不存在。");accept(value);w.PermitClose=true;w.Close();}catch(Exception e){status.Text=e.Message;}};
            actions.Children.Add(Theme.Button(save?"保存":"打开",()=>{if(save&&File.Exists(path.Text))Confirm(w,"覆盖文件？",path.Text,done);else done();},"Accent"));actions.Children.Add(Theme.Button("取消",()=>w.Close()));w.Show();
        }
    }
}

using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;

namespace OceanSim.ControlLab.Ui
{
    // One line per channel of the table: box = closed loop, target in the unit that matches the box, live values below.
    internal sealed class ChannelRow
    {
        public readonly ControlChannel Channel;
        public readonly CheckBox Closed=new CheckBox(),Enabled=new CheckBox {Content="启用",ToolTip="几个通道共用一个方向，同时只能启用一个。"};
        public readonly TextBox Target;
        public readonly StackPanel View=new StackPanel {Margin=new Thickness(0,1,0,1)};
        private readonly TextBlock unit=Theme.Text("",true),live=Theme.Text("",true);
        private readonly ChannelSetting setting;
        private readonly bool shared;
        private string shown;
        private bool binding;
        public ChannelRow(ControlChannel channel,ChannelSetting start,bool sharedAxis)
        {
            Channel=channel;setting=start.Copy();shared=sharedAxis;Target=Theme.Input(channel.Name+"目标");Target.MinHeight=24;Target.Height=26;Target.Padding=new Thickness(6,1,6,1);Target.VerticalContentAlignment=VerticalAlignment.Center;
            var row=new Grid();foreach(var width in new[]{new GridLength(1,GridUnitType.Star),new GridLength(90),new GridLength(40)})row.ColumnDefinitions.Add(new ColumnDefinition {Width=width});
            var head=new StackPanel {Orientation=Orientation.Horizontal};Closed.Content=channel.Name;head.Children.Add(Closed);Enabled.Margin=new Thickness(10,4,0,4);if(shared&&channel.Open)head.Children.Add(Enabled);
            unit.Margin=new Thickness(6,0,0,0);live.FontSize=11;live.Margin=new Thickness(20,0,0,1);
            Grid.SetColumn(Target,1);Grid.SetColumn(unit,2);row.Children.Add(head);row.Children.Add(Target);row.Children.Add(unit);View.Children.Add(row);View.Children.Add(live);
            Closed.Checked+=(s,e)=>Switch();Closed.Unchecked+=(s,e)=>Switch();Enabled.Checked+=(s,e)=>Switch();Enabled.Unchecked+=(s,e)=>Switch(true);
            Show();
        }
        public string Mode=>setting.Mode;
        // W15: the guidance writes this channel's target each period; the box keeps the stored value but cannot be edited.
        private bool guided;
        public void Guide()
        {
            guided=true;Target.IsEnabled=Closed.IsEnabled=false;Target.ToolTip=Closed.ToolTip="由导引给出目标；移除导引后才能改。";live.Text="由导引给出目标";
        }
        // A channel without open loop only ever edits its closed-loop target, even while it is off.
        private bool ClosedTarget=>setting.Mode=="closed"||!Channel.Open;
        private double Scale=>ClosedTarget?Channel.Closed.Scale:1;
        public string Unit=>ClosedTarget?Channel.Closed.DisplayUnit:Channel.OpenUnit;
        private double Value{get=>ClosedTarget?setting.ClosedTarget:setting.OpenTarget;set{if(ClosedTarget)setting.ClosedTarget=value;else setting.OpenTarget=value;}}
        private void Show()
        {
            binding=true;Closed.IsChecked=setting.Mode=="closed";Enabled.IsChecked=setting.Mode!="off";
            shown=(Value*Scale).ToString("0.######",CultureInfo.InvariantCulture);Target.Text=shown;unit.Text=Unit;
            Closed.ToolTip=setting.Mode=="closed"?"闭环：程序比较目标和实测，自动调整出力。":Channel.Open?"开环：直接按目标值出力。勾选后变成闭环。":"未勾选时这个通道不工作。";binding=false;
        }
        // Unedited text keeps the stored SI value exactly; only typed numbers are converted.
        private bool Read()
        {
            if(Target.Text==shown)return true;
            if(!double.TryParse(Target.Text,NumberStyles.Float,CultureInfo.InvariantCulture,out var n)||double.IsNaN(n)||double.IsInfinity(n))return false;
            Value=n/Scale;shown=Target.Text;return true;
        }
        // Clearing "启用" always stops the channel, also when its closed-loop box is still checked.
        private void Switch(bool stop=false)
        {
            if(binding)return;Read();
            setting.Mode=stop?"off":Closed.IsChecked==true?"closed":Channel.Open&&(!shared||Enabled.IsChecked==true)?"open":"off";Show();
        }
        public bool Valid=>Read();
        public ChannelSetting Setting()
        {
            bool ok=Read();var copy=setting.Copy();
            if(!ok){if(ClosedTarget)copy.ClosedTarget=double.MaxValue;else copy.OpenTarget=double.MaxValue;}
            return copy;
        }
        public void Set(bool closed,double display){Closed.IsChecked=closed;if(shared)Enabled.IsChecked=true;Target.Text=display.ToString("R",CultureInfo.InvariantCulture);}
        public void SetSi(string mode,double si){setting.Mode=mode;Value=si;Show();}
        public void Refresh(ChannelAbility ability,Sample sample,string velocitySource=null,double? held=null)
        {
            // A box that is already checked stays clickable, so an impossible closed loop can be cleared.
            Closed.IsEnabled=!guided&&Channel.Closed!=null&&(ability==null||ability.Closed||setting.Mode=="closed");
            string reason=ability==null?null:setting.Mode=="closed"&&!ability.Closed?ability.ClosedText():setting.Mode=="open"&&!ability.Open?ChannelAbility.Explain(ability.OpenReason):null;
            string text="";bool warn=false;
            if(reason!=null)text="不能"+(setting.Mode=="closed"?"闭环":"开环")+"："+reason;
            else
            {
                if(ability!=null&&!ability.Closed&&Channel.Closed!=null)text="只能开环："+ability.ClosedText()+"　";
                if(sample!=null)
                {
                    string key="channel."+Channel.Id+".";
                    if(Channel.Closed!=null&&sample.Values.TryGetValue(key+"measured",out var measured))text+="算法反馈 "+(measured*Channel.Closed.Scale).ToString("0.00",CultureInfo.InvariantCulture)+" "+Channel.Closed.DisplayUnit+(Channel.Closed.Speed?"（"+OceanSim.ControlLab.Monitor.SpeedSource(velocitySource)+"）":"")+"　";
                    else if(Channel.Closed!=null&&Channel.Closed.Speed){text+=held.HasValue?"信号中断 "+held.Value.ToString("0.0",CultureInfo.InvariantCulture)+" 秒，暂用上一次的值　":"测速信号中断　";warn=setting.Mode=="closed";}
                    if(sample.Values.TryGetValue(key+"output",out var force))
                    {
                        text+="出力 "+force.ToString("0.0",CultureInfo.InvariantCulture)+" "+Channel.OpenUnit;
                        // ADR-0133: the platform clamped this axis to the vehicle's actuator capability
                        if(sample.Values.TryGetValue(key+"limited",out var cut)){text+="，已限幅到 "+cut.ToString("0.0",CultureInfo.InvariantCulture);warn|=setting.Mode!="off";}
                        // A direction the actuators cannot push in shows up here, not in the commanded number.
                        if(sample.Values.TryGetValue(key+"actual",out var actual)&&Math.Abs(force-actual)>Math.Max(.5,.2*Math.Abs(force))){text+="，实际 "+actual.ToString("0.0",CultureInfo.InvariantCulture);warn|=setting.Mode!="off"&&Math.Abs(actual)<.2*Math.Abs(force);}
                    }
                }
            }
            live.Text=text;live.Visibility=text.Length>0?Visibility.Visible:Visibility.Collapsed;Theme.Resource(live,TextBlock.ForegroundProperty,reason!=null?"Red":warn?"Amber":"Muted");
        }
        public string LiveText=>live.Text;
        public bool FillMeasured(Sample sample)
        {
            if(setting.Mode!="closed"||sample==null||!sample.Values.TryGetValue("channel."+Channel.Id+".measured",out var value)||!Channel.Allows(value))return false;
            setting.ClosedTarget=value;Show();return true;
        }
    }
}

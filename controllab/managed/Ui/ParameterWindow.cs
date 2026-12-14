using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace OceanSim.ControlLab.Ui
{
    internal sealed class ParameterWindow : ToolWindow
    {
        private readonly MainWindow main;
        private readonly StackPanel form=new StackPanel();
        private readonly TextBlock state=Theme.Text("",true),error=Theme.Text("");
        private readonly TextBox step=Theme.Input("最早生效步，留空自动"),hash=Theme.Input("编辑基线参数摘要");
        private readonly CheckBox reset=new CheckBox {Content="重置算法内部状态（按原算法支持能力）"};
        private readonly Dictionary<string,TextBox[]> matrix=new Dictionary<string,TextBox[]>();
        private string[] columns=new string[0];       // channel ids of a channel PID, in order
        private object configuration;private string field,baseline="";
        private readonly Button submit;
        private readonly ScrollViewer scroll;
        public string LastEventId {get;private set;}
        public ParameterWindow(MainWindow owner):base(owner,"算法参数 · 草稿与生效状态",820,650)
        {
            main=owner;var footer=new StackPanel {Margin=new Thickness(0,10,0,0)};DockPanel.SetDock(footer,Dock.Bottom);Body.Children.Add(footer);footer.Children.Add(state);footer.Children.Add(new ScrollViewer {Content=error,MaxHeight=110,VerticalScrollBarVisibility=ScrollBarVisibility.Auto});var actions=new StackPanel {Orientation=Orientation.Horizontal,Margin=new Thickness(0,8,0,0)};footer.Children.Add(actions);
            submit=Theme.Button("提交参数",async ()=>await Submit(),"Accent");actions.Children.Add(submit);actions.Children.Add(Theme.Button("读取实际配置",()=>Reload()));actions.Children.Add(Theme.Button("取消待生效事件",async ()=>await CancelPending(),"Amber"));actions.Children.Add(Theme.Button("关闭",Close));
            scroll=new ScrollViewer {Content=form,VerticalScrollBarVisibility=ScrollBarVisibility.Auto,HorizontalScrollBarVisibility=ScrollBarVisibility.Disabled};Body.Children.Add(scroll);Dirty=()=>Value()!=baseline;Load();
        }
        private void Load()
        {
            object value;lock(main.Bridge.Monitor.Gate)value=Json.Clone(main.Bridge.Monitor.Configuration);
            bool online=main.Bridge.IsRunning&&value!=null;
            configuration=online?value:Json.Parse(main.Project.AlgorithmJson);
            // Only the channel PID runs (W16, D28): offline its "channels" list, online the "userParameters" it reports.
            field=new[]{"userParameters","channels"}.FirstOrDefault(k=>Json.Get(configuration,k)!=null);
            if(field==null||(Json.Text(configuration,"algorithmId")??Json.Text(configuration,"id"))!=ChannelPlan.Algorithm)throw new InvalidOperationException("这份算法配置不是通道 PID，没有可编辑的通道参数。");
            object parameters=Json.Get(configuration,field);matrix.Clear();form.Children.Clear();
            form.Children.Add(Theme.Text((online?"运行算法 / ":"本地草稿 / ")+(Json.Text(configuration,"algorithmId")??Json.Text(configuration,"id"))));
            form.Children.Add(Theme.Text("编辑值不会自动覆盖生效参数。在线提交使用下列摘要，并等待原算法事务回执。",true));
            hash.Text=online?Json.Text(configuration,"parameterHash")??"":"未连接 · 保存到本地算法配置";hash.IsReadOnly=true;form.Children.Add(hash);
            columns=new string[0];LoadChannels(parameters);
            form.Children.Add(Theme.Text("最早生效物理步（可留空）",true));form.Children.Add(step);form.Children.Add(reset);
            // Many channels: the table scrolls sideways, everything else keeps the window width.
            scroll.Resources[SystemColors.ControlBrushKey]=Brushes.Transparent;bool wide=columns.Length>7;scroll.HorizontalScrollBarVisibility=wide?ScrollBarVisibility.Auto:ScrollBarVisibility.Disabled;
            foreach(FrameworkElement item in form.Children)if(!(item is Grid)){item.MaxWidth=wide?760:double.PositiveInfinity;item.HorizontalAlignment=wide?HorizontalAlignment.Left:HorizontalAlignment.Stretch;}
            baseline=Value();submit.Content=online?"提交参数":"保存到本地配置";submit.IsEnabled=!online||Json.Flag(configuration,"editable");RefreshStatus();
        }
        private static readonly string[] Fields={"kp","ki","kd","outputLimit","integralLimit","derivativeFilterSeconds","feedforward"};
        private static readonly string[] FieldNames={"比例增益 Kp","积分增益 Ki","微分增益 Kd","输出限幅 · N / N·m","积分贡献限幅 · N / N·m","微分滤波时间 · s","前馈 · N / N·m"};
        // Offline: channels [{id, kp…}]; running: userParameters [{name "depth.kp", value}]. Same table for both.
        private void LoadChannels(object parameters)
        {
            var values=new Dictionary<string,double>();var order=new List<string>();
            foreach(var item in Json.Array(parameters))
            {
                if(field=="channels"){string id=Json.Text(item,"id");order.Add(id);foreach(string f in Fields)values[id+"."+f]=Json.Number(item,f);}
                else{string name=Json.Text(item,"name");values[name]=Json.Number(item,"value");string id=name.Substring(0,name.LastIndexOf('.'));if(!order.Contains(id))order.Add(id);}
            }
            columns=order.ToArray();
            var grid=new Grid {Margin=new Thickness(0,12,0,12)};grid.ColumnDefinitions.Add(new ColumnDefinition {Width=new GridLength(150)});grid.RowDefinitions.Add(new RowDefinition {Height=GridLength.Auto});
            for(int i=0;i<columns.Length;i++)
            {
                grid.ColumnDefinitions.Add(new ColumnDefinition {MinWidth=80});string id=columns[i];
                var label=Theme.Text(main.Project.Channels?.Table.Channels.FirstOrDefault(c=>c.Id==id)?.Name??id,true);Grid.SetColumn(label,i+1);grid.Children.Add(label);
            }
            for(int row=0;row<Fields.Length;row++)
            {
                grid.RowDefinitions.Add(new RowDefinition {Height=GridLength.Auto});var label=Theme.Text(FieldNames[row]);Grid.SetRow(label,row+1);grid.Children.Add(label);var inputs=new TextBox[columns.Length];
                for(int i=0;i<columns.Length;i++){inputs[i]=Theme.Input(columns[i]+"."+Fields[row],values[columns[i]+"."+Fields[row]].ToString("R",CultureInfo.InvariantCulture));inputs[i].Margin=new Thickness(3);Grid.SetColumn(inputs[i],i+1);Grid.SetRow(inputs[i],row+1);grid.Children.Add(inputs[i]);}
                matrix[Fields[row]]=inputs;
            }
            form.Children.Add(grid);form.Children.Add(Theme.Text("角度的增益按弧度计算。没有参数的通道只能开环。每次运行最多改 8 次。",true));
        }
        private double Cell(string key,int i){if(!double.TryParse(matrix[key][i].Text,NumberStyles.Float,CultureInfo.InvariantCulture,out var v)||double.IsNaN(v)||double.IsInfinity(v))throw new ArgumentException("请输入有限的参数数值："+columns[i]+"."+key);return v;}
        private object ChannelParameters()
        {
            if(field=="userParameters")return columns.SelectMany((id,i)=>Fields.Select(f=>(object)new Dictionary<string,object>{{"name",id+"."+f},{"value",Cell(f,i)}})).ToArray();
            return columns.Select((id,i)=>{var c=new Dictionary<string,object>{{"id",id}};foreach(string f in Fields)c[f]=Cell(f,i);return (object)c;}).ToArray();
        }
        private string Value()
        {
            try{return Json.Encode(Parameters())+" / "+step.Text+" / "+reset.IsChecked;}catch(ArgumentException){return "无效草稿 / "+string.Join("|",matrix.SelectMany(p=>p.Value).Select(b=>b.Text))+step.Text+reset.IsChecked;}
        }
        private object Parameters()=>ChannelParameters();
        public void Edit(string key,int axis,string value){if(!matrix.ContainsKey(key)||axis<0||axis>=matrix[key].Length)throw new ArgumentException("参数字段不存在。");matrix[key][axis].Text=value;}
        public async Task<object> Submit()
        {
            try
            {
                object parameters=Parameters();if(!main.Bridge.IsRunning){var next=Json.Parse(main.Project.AlgorithmJson);next[field]=parameters;main.Project.AlgorithmJson=Json.Encode(next);main.Project.Source="本地参数草稿";baseline=Value();error.Text="已保存到本地算法配置；尚未执行。";return new {ok=true,local=true};}
                var request=new Dictionary<string,object>{{"expectedHash",hash.Text},{"resetState",reset.IsChecked==true},{field,parameters}};
                if(!string.IsNullOrWhiteSpace(step.Text)){if(!long.TryParse(step.Text,out var n)||n<0||n>int.MaxValue)throw new ArgumentException("最早生效步应为非负整数。");request["notBeforeStep"]=n;}
                submit.IsEnabled=false;error.Text="等待算法事务回执；不代表已生效。";var reply=await main.Bridge.Command("parameters.submit",request);
                if(Json.Flag(reply,"ok")){var receipt=Json.Get(Json.Get(reply,"result"),"receipt");LastEventId=Json.Text(receipt,"eventId");baseline=Value();error.Text="算法已接收参数提交。事件 "+LastEventId+"，详细回执见详情。";}else error.Text=Json.Text(reply,"error");return reply;
            }
            catch(Exception e){error.Text=e.Message;return new {ok=false,error=e.Message};}
            finally{submit.IsEnabled=true;}
        }
        public async Task<object> CancelPending()
        {
            try{object c;lock(main.Bridge.Monitor.Gate)c=Json.Clone(main.Bridge.Monitor.Configuration);string id=Json.Text(c,"pendingEventId");if(string.IsNullOrEmpty(id))id=LastEventId;if(string.IsNullOrEmpty(id))throw new InvalidOperationException("没有可识别的待生效事件；请先读取实际配置。");var reply=await main.Bridge.Command("parameters.cancel",new {cancelEventId=id,expectedHash=Json.Text(c,"parameterHash")});error.Text=Json.Encode(reply);return reply;}catch(Exception e){error.Text=e.Message;return new {ok=false,error=e.Message};}
        }
        private void Reload(){Action read=async ()=>{try{if(main.Bridge.IsRunning){var reply=await main.Bridge.Command("parameters.get");if(!Json.Flag(reply,"ok"))throw new InvalidOperationException(Json.Text(reply,"error"));}Load();}catch(Exception e){error.Text=e.Message;}};if(Dirty())Confirm(this,"重新读取将放弃当前参数草稿", "实际参数不会覆盖未保存草稿，除非确认重新读取。",read);else read();}
        public void RefreshStatus()
        {
            var m=main.Bridge.Monitor;lock(m.Gate){state.Text="实际状态："+m.State+"  /  最近回执："+(m.LastCommand??"—")+"\n已确认参数摘要："+(Json.Text(m.ConfirmedConfiguration,"parameterHash")??"—")+"\n算法报告摘要："+(Json.Text(m.Configuration,"parameterHash")??"—")+"  /  待生效事件："+(Json.Text(m.Configuration,"pendingEventId")??"—");}
        }
    }
}

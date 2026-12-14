using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;

namespace OceanSim.ControlLab
{
    // ADR-0118. Channel names, directions, units and counts come from the dictionary and the table, never from this code.
    // The bridge repeats every check strictly before the first step; these checks give the user an answer before connecting.
    public sealed class ControlQuantity
    {
        public string Id,Name,Unit,DisplayUnit,Tolerance,Source,Field,TruthField;
        public double Scale=1;
        public int? Index,TruthIndex;
        public bool TruthOffset,Angular;
        private double? min,max,exclusiveMin,exclusiveMax;
        internal static ControlQuantity Read(object d)
        {
            var display=Json.Get(d,"display");var feedback=Json.Get(d,"feedback");var truth=Json.Get(d,"truth");var range=Json.Get(d,"range");
            var q=new ControlQuantity {Id=Json.Text(d,"id"),Name=Json.Text(d,"name"),Unit=Json.Text(d,"unit"),DisplayUnit=Json.Text(display,"unit"),Scale=Json.Number(display,"scale"),Tolerance=Json.Text(d,"tolerance"),Angular=Json.Flag(d,"angular"),
                Source=Json.Text(feedback,"source"),Field=Json.Text(feedback,"field"),Index=Whole(feedback,"index"),TruthField=Json.Text(truth,"field"),TruthIndex=Whole(truth,"index"),TruthOffset=Json.Text(truth,"offset")!=null,
                min=Optional(range,"min"),max=Optional(range,"max"),exclusiveMin=Optional(range,"exclusiveMin"),exclusiveMax=Optional(range,"exclusiveMax")};
            if(!ChannelTable.Identifier(q.Id)||string.IsNullOrWhiteSpace(q.Name)||string.IsNullOrWhiteSpace(q.DisplayUnit)||q.Scale<=0||(q.Source!="measured"&&q.Source!="navigationInput")||q.Field==null)throw new ArgumentException("控制量字典无效："+(q.Id??"缺少编号"));
            return q;
        }
        internal static double? Optional(object d,string key)=>Json.Get(d,key)==null?(double?)null:Json.Number(d,key);
        internal static int? Whole(object d,string key)=>Json.Get(d,key)==null?(int?)null:(int)Json.Integer(d,key);
        public bool Allows(double v)=>!(v<min)&&!(v>max)&&!(v<=exclusiveMin)&&!(v>=exclusiveMax);
        public bool Speed=>Source=="navigationInput"&&Field=="velocityBody";
        // The platform keeps sending the last speed after a lost sensor lock; only velocityValid says it is still measured.
        public bool Measured(object input)
        {
            if(!Speed)return true;
            var valid=Json.Get(Json.Text(input,"navigationInputJson") is string text?Json.Decode(text):null,"velocityValid") as object[];
            return valid!=null&&Index.HasValue&&valid.Length>Index.Value&&valid[Index.Value] is bool ok&&ok;
        }
        // The feedback a controller would use; null when the platform did not send it. Never replaced by zero or by truth.
        public double? Signal(object input)
        {
            object value=Source=="measured"?Json.Get(input,"measured"):Json.Text(input,"navigationInputJson") is string text?Json.Get(Json.Decode(text),Field):null;
            if(Index.HasValue){var list=value as object[];value=list!=null&&list.Length>Index.Value?list[Index.Value]:null;}
            if(Speed&&!Measured(input))return null;
            return value==null||value is string||value is bool?(double?)null:Json.Number(value);
        }
        // 真值：深度类（offset = originDepthM）= 参考深度 + 位置的“下”，从水面算起；新建仿真参考深度为 0（ADR-0134），旧运行照样加回
        public double? Truth(object physicalState,double originDepthM)
        {
            var list=Json.Get(physicalState,TruthField) as object[];
            return list==null||!TruthIndex.HasValue||TruthIndex>=list.Length?(double?)null:Json.Number(list[TruthIndex.Value])+(TruthOffset?originDepthM:0);
        }
    }
    public sealed class ControlChannel
    {
        public static readonly string[] Axes={"Fx","Fy","Fz","Mx","My","Mz"};
        public string Id,Name,Axis,DefaultMode;
        public bool Open;
        public ControlQuantity Closed;
        public double DefaultTarget;
        private double? min,max;
        public int AxisIndex=>Array.IndexOf(Axes,Axis);
        public string OpenUnit=>Axis[0]=='F'?"N":"N·m";
        public bool Allows(double v)=>Closed!=null&&Closed.Allows(v)&&!(v<min)&&!(v>max);
        internal static ControlChannel Read(object d,Dictionary<string,ControlQuantity> quantities)
        {
            var c=new ControlChannel {Id=Json.Text(d,"id"),Name=Json.Text(d,"name"),Axis=Json.Text(Json.Get(d,"output"),"axis"),Open=Json.Flag(d,"open")};
            if(!ChannelTable.Identifier(c.Id)||string.IsNullOrWhiteSpace(c.Name)||Json.Text(Json.Get(d,"output"),"kind")!="wrench"||c.AxisIndex<0)throw new ArgumentException("通道表里的通道无效："+(c.Id??"缺少编号"));
            var closed=Json.Get(d,"closed");
            if(closed!=null)
            {
                string id=Json.Text(closed,"quantity");if(id==null||!quantities.TryGetValue(id,out c.Closed))throw new ArgumentException("通道 "+c.Name+" 的控制量不在字典里："+id);
                c.min=ControlQuantity.Optional(closed,"min");c.max=ControlQuantity.Optional(closed,"max");var hold=ControlQuantity.Optional(closed,"maxHoldS");
                if(hold<0||hold>10)throw new ArgumentException("通道 "+c.Name+" 的 maxHoldS 须在0～10秒。");
            }
            var start=Json.Get(d,"default");c.DefaultMode=Json.Text(start,"mode");c.DefaultTarget=Json.Number(start,"target");
            if((!c.Open&&c.Closed==null)||!c.Supports(c.DefaultMode)||(c.DefaultMode=="closed"&&!c.Allows(c.DefaultTarget)))throw new ArgumentException("通道 "+c.Name+" 的方式或默认值无效。");
            return c;
        }
        public bool Supports(string mode)=>mode=="off"||(mode=="open"&&Open)||(mode=="closed"&&Closed!=null);
    }
    public sealed class ChannelTable
    {
        public string Id,Name,TableJson,DictionaryJson;
        public ControlChannel[] Channels;
        public ControlQuantity[] Quantities;
        public static bool Identifier(string value)=>value!=null&&Regex.IsMatch(value,@"\A[A-Za-z][A-Za-z0-9-]{0,63}\z");
        // Two channels on one direction need a way to switch one of them off; otherwise unchecked simply means open loop.
        public bool Shared(ControlChannel c)=>Channels.Count(x=>x.Axis==c.Axis)>1;
        public static ChannelTable Read(string table,string dictionary)
        {
            if(table==null||dictionary==null||Encoding.UTF8.GetByteCount(table)>65536||Encoding.UTF8.GetByteCount(dictionary)>65536)throw new ArgumentException("通道表或控制量字典缺失，或超过64KiB。");
            var d=Json.Parse(dictionary);var t=Json.Parse(table);
            if(Json.Text(d,"schema")!="oceansim.control-quantities/1"||Json.Text(t,"schema")!="oceansim.control-channels/1")throw new ArgumentException("不支持这个版本的通道表或控制量字典。");
            if(Json.Text(t,"quantities")!=Json.Text(d,"id"))throw new ArgumentException("通道表和控制量字典不配套。");
            var quantities=Json.Array(Json.Get(d,"quantities")).Select(ControlQuantity.Read).ToArray();
            if(quantities.Select(q=>q.Id).Distinct().Count()!=quantities.Length)throw new ArgumentException("控制量编号重复。");
            var map=quantities.ToDictionary(q=>q.Id);var channels=Json.Array(Json.Get(t,"channels")).Select(c=>ControlChannel.Read(c,map)).ToArray();
            if(channels.Length<1||channels.Length>32||channels.Select(c=>c.Id).Distinct().Count()!=channels.Length||channels.Select(c=>c.Name).Distinct().Count()!=channels.Length)throw new ArgumentException("通道表须有1～32个通道，编号和名称不能重复。");
            if(channels.Where(c=>c.DefaultMode!="off").GroupBy(c=>c.Axis).Any(g=>g.Count()>1))throw new ArgumentException("同一个方向默认只能有一个通道工作。");
            if(!Identifier(Json.Text(t,"id"))||string.IsNullOrWhiteSpace(Json.Text(t,"name")))throw new ArgumentException("通道表缺少编号或名称。");
            return new ChannelTable {Id=Json.Text(t,"id"),Name=Json.Text(t,"name"),TableJson=table,DictionaryJson=dictionary,Quantities=quantities,Channels=channels};
        }
        // installation/channels: the tables, and the one dictionary they are written against.
        public const string DictionaryFile="oceansim-control-quantities-v1.json",DefaultFile="marine-6dof.json";
        public static ChannelTable Load(string path)
        {
            string dictionary=Path.Combine(Path.GetDirectoryName(Path.GetFullPath(path)),DictionaryFile);
            foreach(string file in new[]{path,dictionary})if(!File.Exists(file)||new FileInfo(file).Length>65536)throw new FileNotFoundException("通道表或同一目录的控制量字典缺失，或超过64KiB："+file);
            return Read(File.ReadAllText(path,Encoding.UTF8),File.ReadAllText(dictionary,Encoding.UTF8));
        }
        public static string Digest(string text){using(var h=SHA256.Create())return BitConverter.ToString(h.ComputeHash(new UTF8Encoding(false).GetBytes(text.Replace("\r\n","\n")))).Replace("-","").ToLowerInvariant();}
        public ChannelPlan Defaults()=>new ChannelPlan(this,Channels.Select(c=>new ChannelSetting {Id=c.Id,Mode=c.DefaultMode,OpenTarget=c.DefaultMode=="open"?c.DefaultTarget:0,ClosedTarget=c.DefaultMode=="closed"?c.DefaultTarget:0}).ToArray());
    }
    // Open-loop and closed-loop targets are stored apart, so switching the box can never send 10 m as 10 N.
    public sealed class ChannelSetting
    {
        public string Id,Mode;
        public double OpenTarget,ClosedTarget;
        public double Target=>Mode=="closed"?ClosedTarget:OpenTarget;
        public ChannelSetting Copy()=>(ChannelSetting)MemberwiseClone();
    }
    public sealed class ChannelPlan
    {
        public const string Algorithm="oceansim-channel-pid-v1";
        public readonly ChannelTable Table;
        public readonly ChannelSetting[] Settings;       // table order, SI
        public ChannelPlan(ChannelTable table,ChannelSetting[] settings)
        {
            Table=table;
            if(settings.Length!=table.Channels.Length)throw new ArgumentException("通道设置和通道表不一致。");
            Settings=table.Channels.Select(c=>settings.SingleOrDefault(s=>s.Id==c.Id)??throw new ArgumentException("通道设置和通道表不一致："+c.Id)).ToArray();
        }
        public ChannelPlan Copy()=>new ChannelPlan(Table,Settings.Select(s=>s.Copy()).ToArray());
        public static string Show(double si,double scale,string unit)=>(si*scale).ToString("0.######",CultureInfo.InvariantCulture)+" "+unit;
        public void Validate()
        {
            var problems=new List<string>();
            for(int i=0;i<Settings.Length;i++)
            {
                var s=Settings[i];var c=Table.Channels[i];
                if(s.Mode==null||!c.Supports(s.Mode))problems.Add(c.Name+"：不支持这种方式。");
                foreach(double n in new[]{s.OpenTarget,s.ClosedTarget})if(double.IsNaN(n)||double.IsInfinity(n)){problems.Add(c.Name+"：目标必须是数字。");break;}
                if(s.Mode=="closed"&&c.Closed!=null&&!c.Allows(s.ClosedTarget))problems.Add(c.Name+"：目标 "+Show(s.ClosedTarget,c.Closed.Scale,c.Closed.DisplayUnit)+" 超出允许范围。");
            }
            foreach(var g in Active().GroupBy(i=>Table.Channels[i].Axis).Where(g=>g.Count()>1))problems.Add(string.Join("、",g.Select(i=>Table.Channels[i].Name))+"：使用同一个方向，只能有一个工作。");
            if(problems.Count>0)throw new ArgumentException(string.Join(" ",problems));
        }
        private IEnumerable<int> Active()=>Enumerable.Range(0,Settings.Length).Where(i=>Settings[i].Mode!="off");
        // Exactly the list the bridge and the platform record: a channel that is not listed is off.
        public object[] Wire()=>Active().Select(i=>
        {
            var c=Table.Channels[i];var s=Settings[i];var row=new Dictionary<string,object>{{"id",c.Id},{"mode",s.Mode},{"axis",c.Axis},{"target",s.Target}};
            if(s.Mode=="closed")row["quantity"]=c.Closed.Id;return (object)row;
        }).ToArray();
        // A closed loop on absolute depth with target 0 drives the vehicle up to the surface as soon as it connects.
        public string[] SurfaceRisk()=>Active().Where(i=>Settings[i].Mode=="closed"&&Table.Channels[i].Closed.TruthOffset&&Settings[i].ClosedTarget==0).Select(i=>Table.Channels[i].Name).ToArray();
        public object Encode()=>new {tableJson=Table.TableJson,dictionaryJson=Table.DictionaryJson,settings=Settings.Select(s=>new {id=s.Id,mode=s.Mode,openTarget=s.OpenTarget,closedTarget=s.ClosedTarget}).ToArray()};
        public static ChannelPlan Decode(object value)
        {
            foreach(var key in Json.Object(value).Keys)if(key!="tableJson"&&key!="dictionaryJson"&&key!="settings")throw new ArgumentException("通道工程有不认识的字段："+key);
            var table=ChannelTable.Read(Json.Text(value,"tableJson"),Json.Text(value,"dictionaryJson"));
            return new ChannelPlan(table,Json.Array(Json.Get(value,"settings")).Select(s=>new ChannelSetting {Id=Json.Text(s,"id"),Mode=Json.Text(s,"mode"),OpenTarget=Json.Number(s,"openTarget"),ClosedTarget=Json.Number(s,"closedTarget")}).ToArray());
        }
    }
    // What this connection allows, as reported by the bridge after checking platform, algorithm and table.
    public sealed class ChannelAbility
    {
        public string Id,OpenReason,ClosedReason,ClosedNote;
        public bool Open,Closed;
        public double Limit;
        public static Dictionary<string,ChannelAbility> Read(object capability)=>Json.Array(Json.Get(capability,"channels")).Select(c=>new ChannelAbility {Id=Json.Text(c,"id"),Open=Json.Flag(c,"open"),Closed=Json.Flag(c,"closed"),Limit=Json.Number(c,"limit"),OpenReason=Json.Text(c,"openReason"),ClosedReason=Json.Text(c,"closedReason"),ClosedNote=Json.Text(c,"closedNote")}).ToDictionary(c=>c.Id);
        /// <summary>Why it cannot close a loop: the platform's own words when it sent them (#1806/#1807), else the reason code explained.</summary>
        public string ClosedText()=>string.IsNullOrWhiteSpace(ClosedNote)?Explain(ClosedReason):ClosedNote;
        public static string Explain(string reason)
        {
            switch(reason){case "axis-inactive":return "这艘潜航器的这个方向不能动";case "not-in-table":return "通道表没有写这种方式";case "no-feedback":return "平台没有发这个反馈（正式运行里速度和位置只来自潜航器的状态估计，在平台的潜航器页 → 传感器 → 状态估计里配置）";case "over-limit":return "目标超过平台上限";case "algorithm-unsupported":return "当前算法不支持，或没有这个通道的参数";default:return reason;}
        }
    }
}

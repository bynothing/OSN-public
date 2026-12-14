using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using System.Security.Cryptography;

namespace OceanSim.ControlLab
{
    public sealed class Project
    {
        public string Id=Guid.NewGuid().ToString("N"),Name="控制研究 1",Host="127.0.0.1",Transport="udp",AlgorithmJson="{}",Source="本地配置";
        public int Port=6101;
        public ChannelPlan Channels;     // schema 4 (ADR-0118, W16 D28): the only project form; six channels from the table
        public string ChannelGuidanceJson;     // schema 4, optional (W15): depth-pitch or los-path guidance on the channel list
        public static Project Load(string path)
        {
            if(new FileInfo(path).Length>262144)throw new ArgumentException("项目文件超过256KiB。");
            IsFrozenExport(path); // Validate a paired export before opening it.
            return FromJson(File.ReadAllText(path,Encoding.UTF8));
        }
        // PF-19: no legacy compatibility. Schemas 1-3 (four channels, original guidance, missions) are refused, never converted.
        public static Project FromJson(string json)
        {
            if(json==null||Encoding.UTF8.GetByteCount(json)>262144)throw new ArgumentException("项目文件超过256KiB。");
            var d=Json.Parse(json);
            long schema=Json.Integer(d,"schemaVersion");
            if(schema>=1&&schema<=3)throw new ArgumentException("不再支持四通道工程，请新建六通道工程。");
            if(schema!=4)throw new ArgumentException("不支持此工具项目版本。");
            foreach(var key in Json.Object(d).Keys)if(Array.IndexOf(new[]{"schemaVersion","projectId","name","host","port","transport","algorithmJson","source","channels","guidance"},key)<0)throw new ArgumentException("通道工程有不认识的字段："+key);
            var p=new Project {Id=Json.Text(d,"projectId"),Name=Json.Text(d,"name"),Host=Json.Text(d,"host"),Transport=Json.Text(d,"transport"),Port=(int)Json.Integer(d,"port"),AlgorithmJson=Json.Text(d,"algorithmJson"),Source=Json.Text(d,"source")??"项目文件",Channels=ChannelPlan.Decode(Json.Get(d,"channels"))};
            if(Json.Get(d,"guidance")!=null)p.ChannelGuidanceJson=Json.Encode(Json.Get(d,"guidance"));
            p.Validate();return p;
        }
        public void Validate()
        {
            if(!Guid.TryParseExact(Id,"N",out _) || string.IsNullOrWhiteSpace(Name)||Name.Length>120)throw new ArgumentException("项目ID或名称无效。");
            if(string.IsNullOrWhiteSpace(Host)||Host.Length>253||!Regex.IsMatch(Host,@"\A[a-zA-Z0-9.:-]+\z")||Port<1||Port>65535||(Transport!="udp"&&Transport!="tcp"))throw new ArgumentException("请输入有效目标地址、端口和UDP/TCP方式。");
            if(AlgorithmJson==null||Encoding.UTF8.GetByteCount(AlgorithmJson)>65536 || string.IsNullOrWhiteSpace(Json.Text(Json.Parse(AlgorithmJson),"id")))throw new ArgumentException("请选择或导入算法配置。");
            if(Json.Text(Json.Parse(AlgorithmJson),"id")!=ChannelPlan.Algorithm)throw new ArgumentException("外部控制程序只运行通道 PID 算法，请选择通道 PID 算法配置。");
            if(Channels==null)throw new ArgumentException("通道 PID 需要通道表，请先用“算法 → 选择通道表”。");
            Channels.Validate();if(ChannelGuidanceJson!=null)ChannelGuidance.Validate(ChannelGuidanceJson,Channels);
        }
        public string Encode()=>ChannelGuidanceJson!=null?Json.Encode(new {schemaVersion=4,projectId=Id,name=Name,host=Host,port=Port,transport=Transport,algorithmJson=AlgorithmJson,source=Source,channels=Channels.Encode(),guidance=Json.Parse(ChannelGuidanceJson)}):Json.Encode(new {schemaVersion=4,projectId=Id,name=Name,host=Host,port=Port,transport=Transport,algorithmJson=AlgorithmJson,source=Source,channels=Channels.Encode()});
        public Project Copy()=>new Project {Id=Id,Name=Name,Host=Host,Port=Port,Transport=Transport,AlgorithmJson=AlgorithmJson,Source=Source,ChannelGuidanceJson=ChannelGuidanceJson,Channels=Channels?.Copy()};
        public void Save(string path)
        {
            if(IsFrozenExport(path))throw new ArgumentException("这是平台冻结的初始工程，请另存为研究项目，保留原始配对数据。");
            Validate();path=Path.GetFullPath(path);Directory.CreateDirectory(Path.GetDirectoryName(path));
            string temp=path+"."+Guid.NewGuid().ToString("N")+".tmp";
            File.WriteAllText(temp,Encode(),new UTF8Encoding(false));
            if(File.Exists(path))File.Replace(temp,path,null);else File.Move(temp,path);
        }
        public static bool IsFrozenExport(string path)
        {
            if(!File.Exists(path)||!string.Equals(Path.GetFileName(path),"control-project.json",StringComparison.OrdinalIgnoreCase))return false;
            string manifest=Path.Combine(Path.GetDirectoryName(Path.GetFullPath(path)),"transfer.json");if(!File.Exists(manifest))return false;
            if(new FileInfo(manifest).Length>65536||new FileInfo(path).Length>262144)throw new ArgumentException("平台导出清单或工程超限。");
            var d=Json.Parse(File.ReadAllText(manifest,Encoding.UTF8));string expected=Json.Text(d,"projectSha256");
            using(var hash=SHA256.Create())
            {
                string actual=BitConverter.ToString(hash.ComputeHash(File.ReadAllBytes(path))).Replace("-","").ToLowerInvariant();
                if(Json.Integer(d,"schemaVersion")!=1||!Regex.IsMatch(expected??"",@"\A[0-9a-f]{64}\z")||expected!=actual)throw new ArgumentException("平台初始工程与导出摘要不一致，请重新准备，不能覆盖来源。");
            }
            return true;
        }
    }
    public sealed class Sample
    {
        public long Step;public double Time,SourceTime,NavigationTime;
        public string FeedbackQuality;
        public readonly Dictionary<string,double> Values=new Dictionary<string,double>();
        // Guidance values carry the guidance step's time, commanded values the source step's, physical values the committed step's.
        public double TimeFor(string key)=>key.StartsWith("navigation.",StringComparison.Ordinal)?NavigationTime:(key.StartsWith("channel.",StringComparison.Ordinal)&&!key.EndsWith(".truth",StringComparison.Ordinal)&&!key.EndsWith(".actual",StringComparison.Ordinal))||key.StartsWith("demand.",StringComparison.Ordinal)?SourceTime:Time;
    }
    public sealed class Field : System.ComponentModel.INotifyPropertyChanged
    {
        private string source,name,value,unit;
        public event System.ComponentModel.PropertyChangedEventHandler PropertyChanged;
        private void Set(ref string target,string text,string property){if(target==text)return;target=text;PropertyChanged?.Invoke(this,new System.ComponentModel.PropertyChangedEventArgs(property));}
        public string Source {get=>source;set=>Set(ref source,value,nameof(Source));} public string Name {get=>name;set=>Set(ref name,value,nameof(Name));} public string Value {get=>value;set=>Set(ref this.value,value,nameof(Value));} public string Unit {get=>unit;set=>Set(ref unit,value,nameof(Unit));}
    }
}

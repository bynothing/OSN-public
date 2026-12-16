using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace OceanSim.ControlLab
{
    public sealed class Monitor
    {
        public readonly object Gate=new object();
        public string RunId,EntityId,SessionId,PlatformState,State="未连接",Error,LastCommand,LogPath;
        public long Sequence,Step,SourceStep=-1,ComputedCount,CommitCount;
        public double StepSeconds,OriginDepth;
        public bool Connected,Configured,Pending;
        public DateTime LastReceivedUtc;
        public object Configuration,ConfirmedConfiguration,LastPrepared,LastAlgorithmInput,LastOutput,LastConfirmation;
        public readonly List<Sample> Samples=new List<Sample>();
        public readonly List<string> Events=new List<string>();
        public readonly Dictionary<string,object> Results=new Dictionary<string,object>();
        public readonly SensorDisplay Sensors=new SensorDisplay();       // 只读传感器显示（ADR-0114 提议），不参与事件序号
        public ChannelTable Table;                                          // ADR-0118, the project's channel table
        public Dictionary<string,ChannelAbility> Abilities;
        public string VelocitySource,LostFeedback;                           // truth/estimation/external; why nothing is computed now
        // ADR-0131: devices (formal: the confirmation carries no physical state, the truth column says "正式运行不提供") or ideal-debug; null: older platform
        public string ObservationSource;
        public bool TruthWithheld=>ObservationSource=="devices";
        public readonly Dictionary<string,double> Held=new Dictionary<string,double>();   // channels running on their last real reading, seconds
        // R43（ADR-0145 2.7）：平台公告 world-requests.v1 时能调灯；Lamps 是 world.result 里各盏灯现在的样子，LampsVersion 每次变化加一
        public bool LampControl;
        public Lamp[] Lamps=new Lamp[0];
        public long LampsVersion;
        public sealed class Lamp { public string Id; public double Level,PowerW,RatedPowerW; }
        private string inputId;
        public void Note(string value){Events.Add(value);if(Events.Count>256)Events.RemoveAt(0);}
        public void Receive(string line)
        {
            var e=Json.Parse(line);string kind=Json.Text(e,"kind");var b=Json.Get(e,"body");
            if(kind!=null&&kind.StartsWith("display.",StringComparison.Ordinal)){lock(Gate){if(Json.Integer(e,"schemaVersion")!=1)throw new InvalidOperationException("显示事件版本不对。");Sensors.Apply(kind,b);}return;}
            long seq=Json.Integer(e,"eventSequence");
            lock(Gate)
            {
                if(Json.Integer(e,"schemaVersion")!=1||seq!=Sequence+1)throw new InvalidOperationException("监控事件版本或序号不连续。");
                Sequence=seq;LastReceivedUtc=DateTime.UtcNow;
                if(kind=="starting"){State="连接中";LogPath=Json.Text(b,"log");}
                else if(kind=="connected"){SessionId=Json.Text(Json.Get(b,"welcome"),"session");Connected=true;State="已握手 · 等待运行配置";Note("传输已连接；尚未确认算法输出");}
                else if(kind=="configured")
                {
                    var setup=Json.Get(b,"setup");RunId=Json.Text(setup,"runId");EntityId=Json.Text(setup,"entityId");
                    if(string.IsNullOrEmpty(RunId)||string.IsNullOrEmpty(EntityId))throw new InvalidOperationException("运行身份缺失。");
                    StepSeconds=Json.Number(setup,"stepSeconds");
                    {var context=Json.Text(setup,"physicalContextJson");ObservationSource=context==null?null:Json.Text(Json.Parse(context),"observationSource");}OriginDepth=Json.Get(setup,"originDepthM")==null?0:Json.Number(setup,"originDepthM");     // 参考深度：深度从水面算起 = 参考深度 + 下；新建仿真为 0（ADR-0134）
                    Configuration=Json.Get(Json.Get(b,"result"),"configuration");
                    if(Table==null||Json.Get(b,"channels")==null)throw new InvalidOperationException("连接程序没有按通道表配置。");
                    Abilities=ChannelAbility.Read(Json.Get(Json.Get(b,"channels"),"capability"));
                    LampControl=Json.Get(setup,"capabilities")!=null&&Json.Array(Json.Get(setup,"capabilities")).Any(c=>c as string=="world-requests.v1");
                    Configured=true;State="已配置 · 等待物理步";Note("算法已配置 / "+RunId);
                }
                else if(kind=="platform-state" && Json.Text(b,"runId")==RunId)
                {
                    var names=new Dictionary<string,string>{{"waiting","等待连接"},{"connected","已连接"},{"running","运行中"},{"paused","已暂停"},{"disconnected","连接中断"},{"ended","已结束"}};
                    if(names.TryGetValue(Json.Text(b,"state"),out string label)){ PlatformState=label; Note("平台 · "+label); }
                }
                else if(kind=="rejoined")
                {
                    if(Json.Text(b,"runId")!=RunId||ComputedCount!=0||Pending)throw new InvalidOperationException("重连物理步无效。");
                    Step=Json.Integer(b,"sourceStep");Note("从物理步 "+Step+" 重新初始化本控制器。");
                }
                else if(kind=="computed")
                {
                    var input=Json.Get(b,"input");Identity(input);
                    var output=Json.Get(b,"output");Identity(output);Json.Vector(Json.Get(output,"force"),6);
                    long source=Json.Integer(input,"sourceStep");
                    if(Pending||source!=Step||Json.Integer(output,"sourceStep")!=source||Json.Text(output,"inputId")!=Json.Text(input,"inputId"))throw new InvalidOperationException("候选输入与已提交物理步不连续。");
                    LastPrepared=Json.Clone(input);LastAlgorithmInput=Json.Clone(Json.Get(b,"algorithmInput"));LastOutput=Json.Clone(Json.Get(b,"output"));
                    var sensors=Json.Get(Json.Get(b,"algorithmInput"),"sensors");if(sensors!=null)Sensors.ApplySamples(sensors);      // ADR-0114 修订 1：算法实际收到的传感器样本
                    inputId=Json.Text(input,"inputId");if(string.IsNullOrEmpty(inputId))throw new InvalidOperationException("候选输入摘要缺失。");
                    LostFeedback=null;Held.Clear();ReadVelocity(b,input);
                    SourceStep=source;Pending=true;ComputedCount++;State="候选已输出 · 待物理确认";
                }
                else if(kind=="committed")
                {
                    var confirmation=Json.Get(b,"confirmation");Identity(confirmation);
                    long step=Json.Integer(confirmation,"committedStep");
                    if(!Pending||step!=Step+1||Json.Integer(confirmation,"sourceStep")!=SourceStep||Json.Text(confirmation,"inputId")!=inputId)throw new InvalidOperationException("物理确认与候选输入身份不一致。");
                    var sample=CreateSample(b,step);
                    object reported=Json.Get(b,"configuration"),committedConfiguration=Json.Clone(reported);
                    string outputConfiguration=Json.Text(LastOutput,"configurationJson");
                    if(outputConfiguration!=null){var exact=Json.Parse(outputConfiguration);string a=Json.Text(exact,"parameterHash"),c=Json.Text(reported,"parameterHash");if(a!=null&&c!=null&&a!=c)throw new InvalidOperationException("确认配置与实际输出的参数摘要不一致。");committedConfiguration=exact;}
                    // Promote only after the entire matching physical confirmation has been checked.
                    LastConfirmation=Json.Clone(confirmation);Step=step;Pending=false;CommitCount++;
                    Configuration=committedConfiguration;ConfirmedConfiguration=Json.Clone(Configuration);
                    Samples.Add(sample);if(Samples.Count>6000)Samples.RemoveAt(0);
                    State="已提交 · 等待下一物理步";
                }
                else if(kind=="command-result")
                {
                    string id=Json.Text(b,"commandId");if(id!=null){Results[id]=Json.Clone(b);if(Results.Count>256)Results.Remove(Results.Keys.First());}
                    var result=Json.Get(b,"result");if(Json.Get(result,"configuration")!=null)Configuration=Json.Clone(Json.Get(result,"configuration"));
                    string status=Json.Text(b,"state")??(Json.Flag(b,"ok")?"已确认":"拒绝");
                    var receipt=Json.Get(result,"receipt");if(receipt!=null)status+=" / "+Json.Text(receipt,"status");
                    LastCommand=status;Note("命令 "+(id??"—")+" / "+status+(Json.Text(b,"error")==null?"":" / "+Json.Text(b,"error")));
                }
                else if(kind=="feedback-lost")
                {
                    LostFeedback=string.Join("、",Json.Array(Json.Get(b,"channels")).Select(c=>(Table?.Channels.FirstOrDefault(x=>x.Id==Json.Text(c,"id"))?.Name??Json.Text(c,"id"))+(Json.Get(c,"seconds")==null?"（还没有测到过）":"（中断 "+Json.Number(c,"seconds").ToString("0.0",CultureInfo.InvariantCulture)+" 秒）")));
                    Held.Clear();State="已停止计算 · 测速信号中断";Note("测速信号中断，没有计算这一步 / "+LostFeedback);
                }
                else if(kind=="channels-refused")
                {
                    Abilities=ChannelAbility.Read(Json.Get(b,"capability"));Error="不能连接："+Refusal(b);Note(Error);
                }
                else if(kind=="world-result")
                {
                    var lamps=Json.Array(Json.Get(b,"lamps")).Select(l=>new Lamp {Id=Json.Text(l,"id"),Level=Json.Number(l,"level"),PowerW=Json.Number(l,"powerW"),RatedPowerW=Json.Number(l,"ratedPowerW")}).ToArray();
                    Lamps=lamps;LampsVersion++;
                    foreach(var r in Json.Array(Json.Get(b,"results")))if(Json.Text(r,"result")=="rejected")Note("平台拒绝 "+Json.Text(r,"type")+"："+Json.Text(Json.Get(r,"reason"),"text"));
                }
                else if(kind=="lamp-requested"){Note("调灯 "+Json.Text(b,"device")+" → "+Json.Number(b,"level").ToString("0.##",CultureInfo.InvariantCulture)+"（随下一条输出交给平台）");}
                else if(kind=="command-waiting"){LastCommand="等待物理确认边界";Note(LastCommand+" / "+Json.Text(b,"commandId"));}
                else if(kind=="fault"||kind=="command-input-fault"){Error=Error??Known(Json.Text(b,"message"))??Json.Text(b,"message")??Json.Text(b,"error");State="故障";Note(Error??"未知故障");}
                else if(kind=="command-rejected"){LastCommand="拒绝："+Json.Text(b,"error");Note(LastCommand);}
                else if(kind=="disconnected"){Connected=false;State=Pending?"已断开 · 存在未确认候选":"已断开";Note("断开 / "+Json.Text(b,"reason"));}
                else if(kind=="algorithm-closed"){Connected=false;Configured=false;State=Json.Get(b,"unconfirmedOutput")==null?"已结束":"已结束 · 存在未确认候选";Note("算法已终结；对端平台生命周期独立");}
            }
        }
        // The bridge speaks English identifiers; say it in the words used on screen.
        private string Refusal(object b)
        {
            var lines=new List<string>();
            foreach(var item in Json.Array(Json.Get(b,"blocked")))
            {
                string id=Json.Text(item,"id");var channel=Table?.Channels.FirstOrDefault(c=>c.Id==id);
                lines.Add((channel?.Name??id)+"不能"+(Json.Text(item,"mode")=="closed"?"闭环":"开环")+"（"+(Json.Text(item,"note")??ChannelAbility.Explain(Json.Text(item,"reason")))+"）。请修改后再连接。");
            }
            return lines.Count>0?string.Join(" ",lines):Json.Text(b,"message");
        }
        private static string Known(string message)
        {
            if(message==null)return null;
            if(message.Contains("does not use a channel list")||message.Contains("does not use channel lists")||message.Contains("does not support channel lists"))return "这次仿真没有使用“六通道”方式，外部控制程序连接不上。请在仿真里选“六通道”方式。";
            if(message.Contains("exceeds the frozen dynamics limit"))return "算法参数里的“输出限幅”超过了这艘潜航器的上限。请在“参数…”里改小，或换一份参数。";
            if(message.Contains("different control quantity dictionary"))return "工程里的控制量字典和这次仿真的不同。请用“算法 → 选择通道表”重新选择。";
            return null;
        }
        private void Identity(object value)
        {
            if(!Configured||Json.Integer(value,"schemaVersion")!=1||Json.Text(value,"runId")!=RunId||Json.Text(value,"entityId")!=EntityId)throw new InvalidOperationException("运行/实体身份不一致。");
        }
        private Sample CreateSample(object body,long step)
        {
            var confirmation=Json.Get(body,"confirmation");var state=Json.Get(confirmation,"physicalState");
            // ADR-0131: a formal (devices) run sends no physical state; the time comes from the step, the truth values stay empty
            if(state==null&&!TruthWithheld)throw new InvalidOperationException("物理确认缺少物理状态。");
            var s=new Sample {Step=step,Time=state==null?step*StepSeconds:Json.Number(state,"timeS"),SourceTime=SourceStep*StepSeconds,FeedbackQuality=Json.Text(Json.Get(LastAlgorithmInput,"measurement"),"quality")};
            if(state!=null)
            {
                if(Json.Integer(state,"step")!=step||Math.Abs(s.Time-step*StepSeconds)>1e-7*Math.Max(1,s.Time))throw new InvalidOperationException("物理帧时钟不一致。");
                var position=Json.Vector(Json.Get(state,"positionNedM"),3);s.Values["physical.depth"]=OriginDepth+position[2];
                Put(s,"position",position);Put(s,"velocity",Json.Vector(Json.Get(state,"velocityBody"),6));Put(s,"acceleration",Json.Vector(Json.Get(state,"accelerationBody"),6));Put(s,"attitude",Json.Vector(Json.Get(state,"eulerRpyRad"),3));
            }
            Put(s,"actual",Json.Vector(Json.Get(confirmation,"actuatorActual"),6));Put(s,"demand",Json.Vector(Json.Get(LastOutput,"force"),6));
            // ADR-0133: the limit stage of the same step (platforms that send it): limited wrench and the "已限幅" flag
            var limited=Json.Get(Json.Get(confirmation,"limitedWrench"),"values");
            if(limited!=null){Put(s,"limited",Json.Vector(limited,6));s.Values["limited.flag"]=Json.Get(confirmation,"limited") is bool flag&&flag?1:0;}
            ChannelValues(s,confirmation);
            // W15: channel guidance. Only the fields both guidance kinds share; the guided targets are in the channel values.
            var navigation=Json.Get(Json.Get(Json.Get(body,"result"),"diagnostics"),"navigation");
            if(navigation!=null)
            {
                s.NavigationTime=Json.Number(navigation,"guidanceSourceStep")*StepSeconds;
                foreach(string key in new[]{"headingReferenceRad","pitchReferenceRad","surgeSpeedReferenceMps"})s.Values["navigation."+key]=Json.Number(navigation,key);
                if(Json.Text(navigation,"kind")=="los-path")foreach(string key in new[]{"crossTrackM","distanceToEndM"})s.Values["navigation."+key]=Json.Number(navigation,key);
            }
            return s;
        }
        private void ReadVelocity(object body,object input)
        {
            string text=Json.Text(input,"navigationInputJson");VelocitySource=text==null?null:Json.Text(Json.Decode(text),"velocitySource");
            if(Json.Get(body,"heldChannels")!=null)foreach(var c in Json.Array(Json.Get(body,"heldChannels")))Held[Json.Text(c,"id")]=Json.Number(c,"seconds");
        }
        public static string SpeedSource(string source)=>source=="estimation"?"传感器":source=="external"?"外部估计":source=="truth"?"理想值":source=="unavailable"?"没有测速":"来源不明";
        // Adopted targets come from the output record of this step, so the curve shows what was really used.
        private void ChannelValues(Sample s,object confirmation)
        {
            var adopted=Json.Get(Json.Parse(Json.Text(LastOutput,"configurationJson")),"applicationReference");
            var rows=Json.Array(Json.Get(adopted,"channels")).ToDictionary(r=>Json.Text(r,"id"));
            var force=Json.Vector(Json.Get(LastOutput,"force"),6);var actual=Json.Vector(Json.Get(confirmation,"actuatorActual"),6);
            foreach(var c in Table.Channels)
            {
                string key="channel."+c.Id+".";s.Values[key+"output"]=force[c.AxisIndex];s.Values[key+"actual"]=actual[c.AxisIndex];
                if(s.Values.TryGetValue("limited."+c.AxisIndex,out var cut)&&((long)Json.Number(confirmation,"limitedAxes")&(1L<<c.AxisIndex))!=0)s.Values[key+"limited"]=cut;
                if(c.Closed!=null)
                {
                    var signal=c.Closed.Signal(LastPrepared);if(signal.HasValue)s.Values[key+"measured"]=signal.Value;
                    var physical=Json.Get(confirmation,"physicalState");
                    if(physical!=null){var truth=c.Closed.Truth(physical,OriginDepth);if(truth.HasValue)s.Values[key+"truth"]=truth.Value;}
                }
                if(rows.TryGetValue(c.Id,out var row))s.Values[key+(Json.Text(row,"mode")=="closed"?"target":"open")]=Json.Number(row,"target");
            }
        }
        private static void Put(Sample s,string prefix,double[] values){for(int i=0;i<values.Length;i++)s.Values[prefix+"."+i]=values[i];}
        public Field[] Fields()
        {
            lock(Gate)
            {
                var result=new List<Field>();Flatten(result,"平台准备输入 · 源步"+SourceStep,"",LastPrepared);Flatten(result,"实际算法输入 · 源步"+SourceStep,"",LastAlgorithmInput);Flatten(result,"候选输出 · 源步"+SourceStep,"",LastOutput);Flatten(result,"物理确认 · 提交步"+Step,"",LastConfirmation);return result.ToArray();
            }
        }
        private static void Flatten(List<Field> result,string source,string path,object value)
        {
            if(value==null&&path.Length==0)return;
            if(value is Dictionary<string,object> map){foreach(var p in map)Flatten(result,source,path.Length==0?p.Key:path+"."+p.Key,p.Value);return;}
            if(value is object[] a){for(int i=0;i<a.Length;i++)Flatten(result,source,path+"["+i+"]",a[i]);return;}
            result.Add(new Field {Source=source,Name=path,Value=Json.Value(value),Unit=Unit(path)});
            if(path.EndsWith("Json",StringComparison.Ordinal)&&value is string text&&text.Length<65536&&(text.StartsWith("{")||text.StartsWith("["))){try{Flatten(result,source,path+" →",Json.Decode(text));}catch(ArgumentException){}}
        }
        private static string Unit(string p)
        {
            if(p.EndsWith("headingRad",StringComparison.Ordinal))return "rad";
            if(p.EndsWith("speedMps",StringComparison.Ordinal))return "m/s";
            if(p.Contains("depthReferenceM")||p.Contains("positionReferenceNeM")||p.Contains("standoffM")||p.Contains("chainageM")||p.EndsWith("integralM",StringComparison.Ordinal))return "m";
            if(p.Contains("timeS")||p.Contains("positionFixAgeS"))return "s";
            if(p.Contains("velocityReferenceBodyMps")||p.Contains("velocityMeasuredBodyMps")||p.Contains("sensorVelocityMps")||p.Contains("surgeSpeedReferenceMps"))return "m/s";
            if(p.Contains("velocityDemandN")||p.Contains("velocityAppliedN")||p.Contains("velocityIntegralN"))return "N";
            if(p.Contains("headingReferenceRad")||p.Contains("pitchReferenceRad"))return "rad";
            if(p.Contains("crossTrackM")||p.Contains("crossTrackIntegralM")||p.Contains("alongTrackM")||p.Contains("distanceToEndM")||p.Contains("targetDepthM")||p.Contains("altitudeM")||p.Contains("altitudeReferenceM")||p.Contains("altitudeMeasuredM")||p.Contains("rangeM")||p.Contains("positionTargetNedM")||p.Contains("positionMeasuredNedM"))return "m";
            if(p.Contains("positionNedM"))return "m";
            if(p.Contains("eulerRpyRad"))return "rad";
            if(p.EndsWith("]",StringComparison.Ordinal)&&(p.Contains("force[")||p.Contains("Force[")||p.Contains("actuatorPrevious[")||p.Contains("actuatorActual[")||p.Contains("actualPrevious[")))return p.EndsWith("[0]")||p.EndsWith("[1]")||p.EndsWith("[2]")?"N":"N·m";
            if(p.Contains("measured[")||p.Contains("measurement.values["))return p.EndsWith("[0]")?"m":"rad";
            if(p.Contains("velocityNedMS"))return "m/s";
            if(p.Contains("velocityBody"))return p.EndsWith("[0]")||p.EndsWith("[1]")||p.EndsWith("[2]")?"m/s":"rad/s";
            if(p.Contains("accelerationBody"))return p.EndsWith("[0]")||p.EndsWith("[1]")||p.EndsWith("[2]")?"m/s²":"rad/s²";
            if(p.Contains("targets["))return p.EndsWith("[0]")?"m":"rad";
            return "—";
        }
    }
}

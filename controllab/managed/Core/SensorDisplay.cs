using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace OceanSim.ControlLab
{
    // 传感器显示（ADR-0114 提议）：桥接另开的只读订阅送来的显示事件（display.status / display.sensors）。
    // 只用于窗口显示：不进控制算法、不写控制记录、不参与监控事件序号；断开或缺失只影响显示。
    public sealed class SensorFrame
    {
        public string Id,Kind,Encoding;public long Step,Frame;public int Width,Height,Channels;
        // ADR-0130（/2）：交付步、交付状态与内容状态（/1 时 Status 为空，交付步取所在输入的步）
        public string Status,Delivery;public long DeliveredStep;
        public readonly Dictionary<string,double> Geometry=new Dictionary<string,double>();public byte[] Data;
        // G10（契约 4A.10）：避碰声呐 L2 的扇区强度图（sectorMap，u8/u16le-beam-major，波束 × 单元）和成像声呐一样画成扇面
        public bool IsSectorMap=>Kind=="avoidance-sonar"&&Encoding!=null&&Encoding.EndsWith("beam-major",StringComparison.Ordinal);
        public bool IsSonar=>Kind=="imaging-sonar"||IsSectorMap;
        // N23（ADR-0141 2.6）：侧扫强度线、多波束、避碰声呐一幅只有一行（或一张波束表），显示时由 SensorDisplay 拼成按时间排的灰度图（新的在上），
        // 编码记为 gray8-history；窗口按灰度画面画出来（侧扫就是瀑布图：左半左舷、右半右舷；多波束、避碰是每个波束的距离，近亮远暗）
        public bool IsHistory=>(Kind=="sidescan-sonar"||Kind=="multibeam-sonar"||Kind=="avoidance-sonar")&&!IsSectorMap;
        // G10：16 位编码（L2：相机 rgb16 线性 65535·v，声呐 u16le-beam-major、u16le-sidescan-line 输出链满量程 65535），每个样本两字节小端
        public static int SampleBytes(string encoding)=>encoding=="rgb16"||encoding=="u16le-beam-major"||encoding=="u16le-sidescan-line"?2:1;
        public bool Is16=>SampleBytes(Encoding)==2;
        // 显示用的 8 位样本（原始字节仍在 Data）。声呐 16 位按满量程（DN × 255 / 65535，和 8 位输出同一刻度）；相机 rgb16 是线性值，
        // 按第 99.5 百分位拉到满量程（自动拉伸，Stretch 记下用的系数）再做 sRGB 伽马，和 rgb8 的观感接近
        public double Stretch=1;
        public string DisplayNote{get{if(!Is16)return "";View();return Encoding=="rgb16"?string.Format(CultureInfo.InvariantCulture,"rgb16 线性，自动拉伸 ×{0:0.##} + sRGB 显示",Stretch):"16 位，按满量程显示";}}
        private byte[] view;
        public byte[] View()
        {
            if(!Is16)return Data;
            if(view!=null)return view;
            int n=Data.Length/2;var v=new byte[n];
            if(Encoding!="rgb16"){for(int i=0;i<n;i++)v[i]=(byte)((Data[2*i]|Data[2*i+1]<<8)*255/65535);return view=v;}
            var sorted=new ushort[n];for(int i=0;i<n;i++)sorted[i]=(ushort)(Data[2*i]|Data[2*i+1]<<8);
            Array.Sort(sorted);double top=Math.Max(1,(double)sorted[Math.Min(n-1,(int)(n*0.995))]);Stretch=65535/top;
            var table=new byte[65536];for(int x=0;x<65536;x++){double l=Math.Min(1,x/top);double g=l<=0.0031308?12.92*l:1.055*Math.Pow(l,1/2.4)-0.055;table[x]=(byte)Math.Round(255*g);}
            for(int i=0;i<n;i++)v[i]=table[Data[2*i]|Data[2*i+1]<<8];
            return view=v;
        }
        public double Geo(string key,double fallback)=>Geometry.TryGetValue(key,out var v)?v:fallback;
    }

    public sealed class SensorReading
    {
        public string Sensor,Kind,Reason;public long? LastValidStep;public long Step;public bool Valid;
        // ADR-0130（/2）：序号、交付步、交付状态（on-time / delayed）、内容状态（ok / empty / no-hit / out-of-range / invalid / dropped）；/1 时为空
        public string Status,Delivery;public long? Sequence;public long DeliveredStep;
        public readonly SortedDictionary<string,double> Values=new SortedDictionary<string,double>(StringComparer.Ordinal);
    }

    public sealed class SensorDisplay
    {
        public const int MaxFrameBytes=4<<20;                           // S01（ADR-0151 2.3）：一幅最多 4 MiB（L2 相机到 1280×960 rgb8）
        public bool Connected,ImagingChannel,FromControlInput;public string Error,Reason;public long Version,LastStep=-1;public DateTime LastUtc;
        public readonly Dictionary<string,SensorFrame> Frames=new Dictionary<string,SensorFrame>(StringComparer.Ordinal);
        public readonly Dictionary<string,SensorReading> Readings=new Dictionary<string,SensorReading>(StringComparer.Ordinal);
        // ADR-0130（/2）：每台配置过的设备的状态（sampled / not-due / disabled / unavailable），/1 时为空；SamplesVersion 为最近一条的版本
        public readonly Dictionary<string,string> DeviceStatus=new Dictionary<string,string>(StringComparer.Ordinal);
        public long SamplesVersion;public int Delayed,Dropped;
        public void Apply(string kind,object body)
        {
            if(kind=="display.status")
            {
                Connected=Json.Flag(body,"connected");ImagingChannel=Json.Flag(body,"imaging");Error=Json.Text(body,"error");Reason=Json.Text(body,"reason");Version++;return;
            }
            if(kind!="display.sensors")return;                         // 新版本可能加别的显示事件：不认识的忽略
            foreach(var item in Json.Array(Json.Get(body,"frames")))
            {
                var f=Frame(item);if(f!=null){Put(f);LastStep=Math.Max(LastStep,f.Step);}
            }
            var readings=Json.Get(body,"readings") as Dictionary<string,object>;
            if(readings!=null)foreach(var pair in readings)
            {
                var r=new SensorReading {Sensor=Json.Text(pair.Value,"sensor")??pair.Key,Kind=Json.Text(pair.Value,"kind")??pair.Key,Reason=Json.Text(pair.Value,"reason"),Valid=Json.Flag(pair.Value,"valid"),Step=Json.Get(pair.Value,"step")==null?0:Json.Integer(pair.Value,"step")};
                if(Json.Get(pair.Value,"values") is Dictionary<string,object> values)foreach(var v in values)r.Values[v.Key]=Json.Number(v.Value);
                Remember(r);
            }
            LastUtc=DateTime.UtcNow;Version++;
        }
        // ADR-0114 修订 1 / ADR-0130：控制输入里的传感器样本（oceansim-sensor-samples/1 或 /2）——即控制算法实际收到的。
        // /2 另有样本索引（采样步、序号、交付步、状态）和设备状态；一条输入里同一台设备有几个样本时都看一遍，显示最近一个。
        public void ApplySamples(object samples)
        {
            long version=Json.Integer(samples,"schemaVersion");
            if(version!=1&&version!=2)throw new InvalidOperationException("传感器样本版本不对。");
            FromControlInput=true;Connected=true;SamplesVersion=version;
            long input=long.Parse(Json.Text(Json.Get(samples,"clock"),"step")??"0",CultureInfo.InvariantCulture);
            var index=new Dictionary<string,object>(StringComparer.Ordinal);
            foreach(var entry in Json.Array(Json.Get(samples,"samples")))index[Json.Text(entry,"id")+"@"+Json.Text(entry,"step")]=entry;
            foreach(var item in Json.Array(Json.Get(samples,"frames")))
            {
                var f=Frame(item);if(f==null)continue;
                f.DeliveredStep=input;
                if(index.TryGetValue(f.Id+"@"+f.Step.ToString(CultureInfo.InvariantCulture),out var e)){f.Status=Json.Text(e,"status");f.Delivery=Json.Text(e,"delivery");f.DeliveredStep=long.Parse(Json.Text(e,"deliveredStep"),CultureInfo.InvariantCulture);}
                if(f.IsHistory)Put(f);
                else if(!Frames.TryGetValue(f.Id,out var old)||old.Step<=f.Step)Frames[f.Id]=f;
                ImagingChannel=true;LastStep=Math.Max(LastStep,f.Step);
            }
            foreach(var item in Json.Array(Json.Get(samples,"observations")))
            {
                var r=new SensorReading {Sensor=Json.Text(item,"id"),Kind=Json.Text(item,"kind"),Reason=Json.Text(item,"reason"),Valid=Json.Flag(item,"valid"),Step=long.Parse(Json.Text(item,"step")??"0",CultureInfo.InvariantCulture),DeliveredStep=input};
                if(string.IsNullOrEmpty(r.Sensor))continue;
                if(Json.Get(item,"values") is Dictionary<string,object> values)foreach(var v in values)r.Values[v.Key]=Json.Number(v.Value);
                if(index.TryGetValue(r.Sensor+"@"+Json.Text(item,"step"),out var e))Indexed(r,e);
                Remember(r);
            }
            // 丢失的样本（设备丢帧或按扰动配置丢掉）只有索引：显示为“丢失”，序号缺口看得见
            foreach(var e in index.Values)
            {
                if(Json.Text(e,"delivery")=="delayed")Delayed++;
                if(Json.Text(e,"status")!="dropped")continue;
                Dropped++;
                var id=Json.Text(e,"id");
                var r=new SensorReading {Sensor=id,Kind=Readings.TryGetValue(id,out var known)?known.Kind:Frames.TryGetValue(id,out var frame)?frame.Kind:null,Reason=Json.Text(e,"detail"),Valid=false,Step=long.Parse(Json.Text(e,"step"),CultureInfo.InvariantCulture)};
                Indexed(r,e);Remember(r);
            }
            foreach(var d in Json.Array(Json.Get(samples,"devices"))){var id=Json.Text(d,"id");if(!string.IsNullOrEmpty(id))DeviceStatus[id]=Json.Text(d,"deviceStatus");}
            LastUtc=DateTime.UtcNow;Version++;
        }
        // N23：一行一幅的设备留最近 HistoryRows 行，拼成一幅灰度图放进 Frames（新的一行在最上面）；同一台设备不晚于已有一行的不重复收
        public const int HistoryRows=200;
        private readonly Dictionary<string,List<SensorFrame>> history=new Dictionary<string,List<SensorFrame>>(StringComparer.Ordinal);
        private void Put(SensorFrame f)
        {
            if(!f.IsHistory){Frames[f.Id]=f;return;}
            if(!history.TryGetValue(f.Id,out var rows))history[f.Id]=rows=new List<SensorFrame>();
            if(rows.Count>0&&(rows[rows.Count-1].Step>=f.Step||Row(rows[rows.Count-1]).Length!=Row(f).Length))
            {
                if(rows[rows.Count-1].Step>=f.Step)return;
                rows.Clear();                                                            // 换了配置（宽度变了）：重新开始
            }
            rows.Add(f);if(rows.Count>HistoryRows)rows.RemoveAt(0);
            byte[] last=Row(f);int width=last.Length;
            var picture=new SensorFrame {Id=f.Id,Kind=f.Kind,Encoding="gray8-history",Step=f.Step,Frame=f.Frame,Width=width,Height=rows.Count,Channels=1,Status=f.Status,Delivery=f.Delivery,DeliveredStep=f.DeliveredStep,Data=new byte[width*rows.Count]};
            foreach(var g in f.Geometry)picture.Geometry[g.Key]=g.Value;
            for(int i=0;i<rows.Count;i++)Buffer.BlockCopy(Row(rows[rows.Count-1-i]),0,picture.Data,i*width,width);
            Frames[f.Id]=picture;
        }
        // 一幅的一行灰度：强度线原样；波束表（f32le-beam-table，每个波束 columns 个小端浮点）取每个波束的距离（多波束是垂直距离），
        // 按最大量程换成 255（近）～ 1（远），无效波束为 0
        private static byte[] Row(SensorFrame f)
        {
            if(f.Encoding!="f32le-beam-table")return f.View();          // G10：16 位强度线按满量程换成 8 位
            int columns=f.Width/4,beams=f.Height;double range=Math.Max(1e-6,f.Geo("maxRangeM",1));
            var row=new byte[beams];
            for(int b=0;b<beams;b++)
            {
                float At(int c)=>BitConverter.ToSingle(f.Data,(b*columns+c)*4);         // Windows 是小端，和编码相同
                bool valid=columns>=6?At(5)!=0:columns>=3&&At(2)!=0;
                double distance=columns>=6?At(4):columns>=3?At(1):0;
                row[b]=valid?(byte)Math.Max(1,Math.Min(255,Math.Round(255*(1-distance/range)))):(byte)0;
            }
            return row;
        }
        private static void Indexed(SensorReading r,object e)
        {
            r.Status=Json.Text(e,"status");r.Delivery=Json.Text(e,"delivery");
            r.Sequence=long.Parse(Json.Text(e,"sequence"),CultureInfo.InvariantCulture);r.DeliveredStep=long.Parse(Json.Text(e,"deliveredStep"),CultureInfo.InvariantCulture);
        }
        private void Remember(SensorReading reading)
        {
            Readings.TryGetValue(reading.Sensor, out var previous);
            if (previous != null && previous.Step > reading.Step) return;              // 一条输入里同一台设备的几个样本：留最近的
            reading.LastValidStep = reading.Valid ? reading.Step : previous?.LastValidStep;
            Readings[reading.Sensor] = reading;
            LastStep = Math.Max(LastStep,reading.Step);
        }
        private static readonly HashSet<string> Kinds=new HashSet<string>(StringComparer.Ordinal){"imaging-camera","deck-camera","imaging-sonar","sidescan-sonar","multibeam-sonar","avoidance-sonar"};
        // 帧按 oceansim-imaging-frames/1 校验：尺寸、通道、编码与字节数一致才收；不一致的丢掉（只影响显示）。
        // S01：/2 的大画面由桥接按 sensor.frames 补回 dataBase64（另有 blob 引用）；字节没到的（只有 blob）不收
        public static SensorFrame Frame(object item)
        {
            try
            {
                var f=new SensorFrame {Id=Json.Text(item,"id"),Kind=Json.Text(item,"kind"),Encoding=Json.Text(item,"encoding"),Width=(int)Json.Number(item,"width"),Height=(int)Json.Number(item,"height"),Channels=(int)Json.Number(item,"channels")};
                f.Step=long.Parse(Json.Text(item,"step")??"0",CultureInfo.InvariantCulture);f.Frame=long.Parse(Json.Text(item,"frame")??"0",CultureInfo.InvariantCulture);
                // N23：认侧扫强度线、多波束、避碰声呐的画面（ADR-0141 2.5），不再丢掉
                if(string.IsNullOrEmpty(f.Id)||!Kinds.Contains(f.Kind)||f.Width<1||f.Height<1||f.Channels<1||f.Channels>3)return null;
                if(f.Encoding=="f32le-beam-table"&&(f.Width%4!=0||f.Channels!=1))return null;
                if(f.Encoding=="rgb16"&&f.Channels!=3)return null;
                if(Json.Get(item,"geometry") is Dictionary<string,object> g)foreach(var p in g)f.Geometry[p.Key]=Json.Number(p.Value);
                string data=Json.Text(item,"dataBase64");if(data==null||data.Length>MaxFrameBytes*4/3+4)return null;
                f.Data=Convert.FromBase64String(data);
                return f.Data.Length==(long)f.Width*f.Height*f.Channels*SensorFrame.SampleBytes(f.Encoding)?f:null;   // G10：16 位编码每个样本两字节
            }
            catch(FormatException){return null;}
            catch(ArgumentException){return null;}
        }
        public string Summary()
        {
            if(FromControlInput)
            {
                int off=DeviceStatus.Values.Count(s=>s=="disabled"),missing=DeviceStatus.Values.Count(s=>s=="unavailable");
                return "传感器（控制输入）· "+Frames.Count+" 台成像设备 · "+Readings.Count+" 台导航等传感器"+(LastStep>=0?" · 最近采样步 "+LastStep.ToString(CultureInfo.InvariantCulture):"")+
                    (off>0?" · 停用 "+off+" 台":"")+(missing>0?" · 本次不可用 "+missing+" 台":"")+(Delayed>0?" · 延迟到达 "+Delayed+" 个样本":"")+(Dropped>0?" · 丢失 "+Dropped+" 个样本":"");
            }
            if(!Connected)return Error!=null?"传感器显示未连接："+Error:Reason!=null?"传感器显示已断开（"+Reason+"）":"等待平台交来传感器样本（本次运行可能没有装传感器）";
            string imaging=ImagingChannel?(Frames.Count>0?Frames.Count+" 台成像设备":"尚未收到成像画面（本次运行可能没有成像设备）"):"平台未提供成像通道";
            return "传感器显示已连接 · "+imaging+" · "+Readings.Count+" 台导航传感器"+(LastStep>=0?" · 最近采样步 "+LastStep.ToString(CultureInfo.InvariantCulture):"");
        }
    }
}

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace OceanSim.ControlLab
{
    public sealed class BridgeProcess : IDisposable
    {
        private readonly object gate=new object(),writeGate=new object();
        private readonly Dictionary<string,TaskCompletionSource<object>> pending=new Dictionary<string,TaskCompletionSource<object>>();
        private Process process;private Thread reader,errors;private Task supervision;
        public Monitor Monitor {get;private set;}=new Monitor();
        public string SessionDirectory {get;private set;}
        public string Diagnostic {get;private set;}="";
        public bool IsRunning {get{lock(gate){return process!=null&&!process.HasExited;}}}
        public void Start(Project source,string installation,string records,string expectedRun=null,bool waitForTarget=false)
        {
            if(IsRunning)throw new InvalidOperationException("请先断开当前会话。");
            if(supervision!=null&&!supervision.IsCompleted)throw new InvalidOperationException("上一会话正在结束并核对日志，请稍后重试。");
            source.Validate();var project=source.Copy();installation=Path.GetFullPath(installation);
            string runtime=Path.Combine(installation,"runtime"),python=Path.Combine(runtime,"python-runtime/python.exe"),exe=Path.Combine(runtime,"ControlRuntime.exe"),bridge=Path.Combine(installation,"bridge/control_link.py"),sdk=Path.Combine(installation,"sdk");
            // 随包的 Python 不在时（开源版自己构建）用环境变量 OCEANSIM_PYTHON 指定的 python.exe
            if(!File.Exists(python)&&!string.IsNullOrEmpty(Environment.GetEnvironmentVariable("OCEANSIM_PYTHON")))python=Path.GetFullPath(Environment.GetEnvironmentVariable("OCEANSIM_PYTHON"));
            foreach(string p in new[]{python,exe,bridge,Path.Combine(sdk,"linkfw.py")})if(!File.Exists(p))throw new FileNotFoundException("独立工具运行文件缺失，请重新构建或完整解压。",p);
            SessionDirectory=Path.Combine(Path.GetFullPath(records),DateTime.UtcNow.ToString("yyyyMMdd-HHmmss",CultureInfo.InvariantCulture)+"-"+Guid.NewGuid().ToString("N"));Directory.CreateDirectory(SessionDirectory);
            string algorithm=Path.Combine(SessionDirectory,"algorithm.json"),channels=Path.Combine(SessionDirectory,"channels.json"),log=Path.Combine(SessionDirectory,"io.ndjson");
            File.WriteAllText(algorithm,project.AlgorithmJson,new UTF8Encoding(false));File.WriteAllText(Path.Combine(SessionDirectory,"project.json"),project.Encode(),new UTF8Encoding(false));
            var args=new List<string>{"-I","-B",bridge,"--runtime",exe,"--package",runtime,"--sdk",sdk,"--config",algorithm,"--transport",project.Transport,"--host",project.Host,"--port",project.Port.ToString(CultureInfo.InvariantCulture),"--log",log,"--stdio","--channels",channels};
            if (waitForTarget) args.Add("--wait-for-target");
            if (expectedRun != null) { args.Add("--expected-run"); args.Add(expectedRun); }
            object wire=project.ChannelGuidanceJson==null?(object)new {table=project.Channels.Table.TableJson,dictionary=project.Channels.Table.DictionaryJson,channels=project.Channels.Wire()}
                :new {table=project.Channels.Table.TableJson,dictionary=project.Channels.Table.DictionaryJson,channels=project.Channels.Wire(),guidance=Json.Parse(project.ChannelGuidanceJson)};
            File.WriteAllText(channels,Json.Encode(wire),new UTF8Encoding(false));
            var text=new StringBuilder();foreach(var arg in args){if(text.Length>0)text.Append(' ');text.Append(Quote(arg));}
            Monitor=new Monitor {State="连接中",LogPath=log,Table=project.Channels.Table};Diagnostic="";
            var next=new Process {StartInfo=new ProcessStartInfo(python,text.ToString()){UseShellExecute=false,CreateNoWindow=true,RedirectStandardInput=true,RedirectStandardOutput=true,RedirectStandardError=true,StandardOutputEncoding=Encoding.UTF8,StandardErrorEncoding=Encoding.UTF8,WorkingDirectory=runtime}};
            if(!next.Start())throw new InvalidOperationException("无法启动独立接入进程。");
            lock(gate)process=next;
            var monitor=Monitor;
            reader=new Thread(()=>Read(next,monitor)){IsBackground=true,Name="ControlLab events"};
            errors=new Thread(()=>{try{char[] chars=new char[1024];int count;while((count=next.StandardError.Read(chars,0,chars.Length))>0)lock(gate){if(Diagnostic.Length<8000)Diagnostic+=new string(chars,0,Math.Min(count,8000-Diagnostic.Length));}}catch(IOException){}}){IsBackground=true,Name="ControlLab diagnostics"};
            reader.Start();errors.Start();var eventReader=reader;var errorReader=errors;
            supervision=Task.Run(()=>{next.WaitForExit();eventReader.Join(3000);errorReader.Join(3000);lock(monitor.Gate){if(next.ExitCode!=0){monitor.Error=monitor.Error??("接入进程退出 "+next.ExitCode+"；请核对平台地址/端口与日志。");monitor.State="故障";}else if(monitor.State!="已结束"&&!monitor.State.StartsWith("已结束",StringComparison.Ordinal))monitor.State=monitor.Pending?"已断开 · 存在未确认候选":"已断开";monitor.Connected=false;monitor.Configured=false;}FailPending("连接已结束；操作结果以记录中的实际回执为准。");});
        }
        private void Read(Process child,Monitor monitor)
        {
            try
            {
                string line;
                while((line=Line(child.StandardOutput))!=null)
                {
                    monitor.Receive(line);var e=Json.Parse(line);
                    if(Json.Text(e,"kind")=="command-result")
                    {
                        var b=Json.Get(e,"body");string id=Json.Text(b,"commandId");TaskCompletionSource<object> result=null;
                        lock(gate){if(id!=null&&pending.TryGetValue(id,out result))pending.Remove(id);}
                        if(result!=null)result.TrySetResult(b);
                    }
                }
            }
            catch(Exception error)
            {
                lock(monitor.Gate){monitor.Error=error.Message;monitor.State="监控数据故障";monitor.Note(error.Message);}
                try{if(!child.HasExited)child.Kill();}catch(InvalidOperationException){}
            }
        }
        // S01（ADR-0151 2.3）：L2 的大画面补回字节后一步最多 16 MiB（Base64 约 21 MiB），控制记录和传感器显示的事件随之变大；以前是 1 MiB
        private const int MaxEventChars=32<<20;
        private static string Line(TextReader stream)
        {
            var b=new StringBuilder();int c;
            while((c=stream.Read())>=0){if(c=='\n')break;if(b.Length>=MaxEventChars)throw new InvalidDataException("监控事件超过32MiB预算。");if(c!='\r')b.Append((char)c);}
            return c<0&&b.Length==0?null:b.ToString();
        }
        public Task<object> Command(string op,object request=null,object reference=null,object channels=null)
        {
            Process child;string run;lock(gate){child=process;if(child==null||child.HasExited)throw new InvalidOperationException("尚未连接。");}
            lock(Monitor.Gate)run=Monitor.RunId;
            string id=Guid.NewGuid().ToString("N");var message=new Dictionary<string,object>{{"schemaVersion",1},{"commandId",id},{"runId",run},{"op",op}};
            if(request!=null)message["request"]=request;if(reference!=null)message["reference"]=reference;if(channels!=null)message["channels"]=channels;
            var completion=new TaskCompletionSource<object>(TaskCreationOptions.RunContinuationsAsynchronously);
            lock(gate){if(pending.Count>=64)throw new InvalidOperationException("待处理命令过多，请等待实际回执。");pending.Add(id,completion);}
            try{lock(writeGate){child.StandardInput.WriteLine(Json.Encode(message));child.StandardInput.Flush();}}
            catch{lock(gate)pending.Remove(id);throw;}
            return completion.Task;
        }
        public async Task Disconnect()
        {
            Process child;lock(gate)child=process;if(child==null)return;
            if(!child.HasExited)
            {
                try{var ignored=Command("disconnect");}catch(InvalidOperationException){}catch(IOException){}
                await Task.Run(()=>{if(!child.WaitForExit(5000)){try{child.StandardInput.Close();}catch(IOException){}if(!child.WaitForExit(2000)){child.Kill();child.WaitForExit();lock(Monitor.Gate){Monitor.Error="已终止自己的接入进程，未确认的算法/物理结果须查日志。";Monitor.Note(Monitor.Error);}}}}).ConfigureAwait(false);
            }
            if(supervision!=null)await supervision.ConfigureAwait(false);
        }
        private void FailPending(string error)
        {
            lock(gate){foreach(var value in pending.Values)value.TrySetException(new IOException(error));pending.Clear();}
        }
        public void Dispose(){Disconnect().GetAwaiter().GetResult();}
        public static string Quote(string value)
        {
            var b=new StringBuilder("\"");int slashes=0;
            foreach(char c in value){if(c=='\\'){slashes++;continue;}if(c=='"'){b.Append('\\',slashes*2+1);b.Append('"');slashes=0;continue;}b.Append('\\',slashes);slashes=0;b.Append(c);}
            b.Append('\\',slashes*2);return b.Append('"').ToString();
        }
    }
}

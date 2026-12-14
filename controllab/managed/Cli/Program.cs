using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace OceanSim.ControlLab.Cli
{
    internal static class Program
    {
        private const string Application="oceansim-control-runner";
        public static int Main(string[] args)
        {
            Console.OutputEncoding=new UTF8Encoding(false);
            try{return Run(args).GetAwaiter().GetResult();}
            catch(Exception error){Console.Error.WriteLine(error.GetType().Name+": "+error.Message);return 2;}
        }
        private static async Task<int> Run(string[] args)
        {
            if(args.Length==1&&args[0]=="--describe")
            {Console.WriteLine(Json.Encode(new {schemaVersion=1,application=Application,projectSchemas=new[]{4},operations=new[]{"run"},transport=new[]{"udp","tcp"},stdinStop="stop"}));return 0;}
            if(args.Length==0||args[0]!="run")throw new ArgumentException("Use --describe or run --project <file> --records <directory> --status-file <new file>.");
            var options=new Dictionary<string,string>();
            for(int i=1;i<args.Length;i++)
            {
                string key=args[i];if((key!="--project"&&key!="--records"&&key!="--status-file")||i+1>=args.Length||options.ContainsKey(key))throw new ArgumentException("Unknown, duplicate or incomplete option: "+key);
                options.Add(key,Path.GetFullPath(args[++i]));
            }
            foreach(string key in new[]{"--project","--records","--status-file"})if(!options.ContainsKey(key))throw new ArgumentException("Missing "+key);
            string status=options["--status-file"];if(File.Exists(status))throw new IOException("Status file already exists; previous evidence is not overwritten.");
            var project=Project.Load(options["--project"]);var stop=new ManualResetEventSlim(false);string inputError=null;
            ConsoleCancelEventHandler cancel=(sender,e)=>{e.Cancel=true;stop.Set();};Console.CancelKeyPress+=cancel;
            if(Console.IsInputRedirected)new Thread(()=>
            {
                try{string line=Console.ReadLine();if(line!=null&&line!="stop")inputError="Unsupported control input; expected stop.";}
                catch(IOException error){inputError=error.Message;}
                finally{stop.Set();}
            }){IsBackground=true,Name="Control runner stop"}.Start();
            using(var bridge=new BridgeProcess())
            {
                try
                {
                    bridge.Start(project,AppDomain.CurrentDomain.BaseDirectory,options["--records"]);
                    while(bridge.IsRunning&&!stop.IsSet)
                    {
                        Write(status,Snapshot(bridge,false,null));
                        lock(bridge.Monitor.Gate)if(bridge.Monitor.Error!=null)break;
                        await Task.Delay(100).ConfigureAwait(false);
                    }
                    await bridge.Disconnect().ConfigureAwait(false);
                    var final=Snapshot(bridge,true,inputError);Write(status,final);
                    return final["error"]==null&&!(bool)final["pending"]?0:3;
                }
                catch(Exception error){Write(status,Snapshot(bridge,true,error.Message));throw;}
                finally{Console.CancelKeyPress-=cancel;}
            }
        }
        private static Dictionary<string,object> Snapshot(BridgeProcess bridge,bool finished,string error)
        {
            lock(bridge.Monitor.Gate)
            {
                var m=bridge.Monitor;
                return new Dictionary<string,object>{{"schemaVersion",1},{"application",Application},{"runId",m.RunId},{"entityId",m.EntityId},{"configured",m.Configured},{"finished",finished},
                    {"pending",m.Pending},{"step",m.Step},{"computed",m.ComputedCount},{"commits",m.CommitCount},{"state",m.State},{"error",error??m.Error},{"sequence",m.Sequence},{"log",m.LogPath}};
            }
        }
        private static void Write(string path,Dictionary<string,object> status)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path));string temp=path+".part-"+Guid.NewGuid().ToString("N"),raw=Json.Encode(status);
            try
            {
                File.WriteAllText(temp,raw,new UTF8Encoding(false));
                for(int attempt=0;;attempt++)
                {
                    try{if(File.Exists(path))File.Replace(temp,path,null);else File.Move(temp,path);break;}
                    catch(IOException error)when(attempt<5&&((error.HResult&65535)==32||(error.HResult&65535)==33)){Thread.Sleep(10<<attempt);}
                }
            }
            finally{if(File.Exists(temp))File.Delete(temp);}
            Console.WriteLine(raw);
        }
    }
}

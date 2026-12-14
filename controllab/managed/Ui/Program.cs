using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows;

namespace OceanSim.ControlLab.Ui
{
    internal static class Program
    {
        [STAThread]public static int Main(string[] args)
        {
            string installation=AppDomain.CurrentDomain.BaseDirectory;
            string data=Environment.GetEnvironmentVariable("OCEANSIM_CONTROL_LAB_DATA");
            if (string.IsNullOrWhiteSpace(data)) data=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),"OceanSim","control-lab");
            string qa=null,project=null,connection=null;
            for(int i=0;i<args.Length;i++){if(args[i]=="--data"&&i+1<args.Length)data=Path.GetFullPath(args[++i]);else if(args[i]=="--project"&&i+1<args.Length)project=Path.GetFullPath(args[++i]);else if(args[i]=="--connection-file"&&i+1<args.Length)connection=Path.GetFullPath(args[++i]);else if(args[i]=="--qa"&&i+1<args.Length)qa=Path.GetFullPath(args[++i]);else return 2;}
            Directory.CreateDirectory(data);
            try
            {
                var app=new Application {ShutdownMode=ShutdownMode.OnMainWindowClose};Theme.Install();
                var window=new MainWindow(installation,data);app.MainWindow=window;
                if(project!=null)window.LoadProject(project);
                if(connection!=null)window.Loaded+=(s,e)=>window.ConnectFromFile(connection, project==null);
                if(qa!=null)new QaDriver(window,qa).Start();
                return app.Run(window);
            }
            catch(Exception error){File.WriteAllText(Path.Combine(data,"startup-error.txt"),error.ToString(),new UTF8Encoding(false));return 1;}
        }
    }
}

using System;
using System.IO;
using System.Linq;
using OceanSim.ControlLab;

// W15 (product framework v1, D26): guidance on a six-channel project, checked by the control program before connecting.
// The control runtime repeats every check; scripts/test-control-channel-guidance.py runs the two kinds for real.
public static class ControlLabGuidanceTests
{
    private static int count;
    private static void Check(bool ok,string name){if(!ok)throw new Exception(name);count++;}
    private static void Reject(Action action,string words,string name)
    {
        try{action();}catch(ArgumentException e){if(!e.Message.Contains(words))throw new Exception(name+": "+e.Message);count++;return;}
        throw new Exception("Expected rejection: "+name);
    }
    private static ChannelPlan Plan(ChannelTable table,params (string id,string mode,double target)[] rows)
    {
        var plan=table.Defaults();
        foreach(var s in plan.Settings){s.Mode="off";foreach(var r in rows)if(r.id==s.Id){s.Mode=r.mode;if(r.mode=="closed")s.ClosedTarget=r.target;else s.OpenTarget=r.target;}}
        return plan;
    }
    public static int Main(string[] args)
    {
        try
        {
            var table=ChannelTable.Load(Path.Combine(args[0],"channels",ChannelTable.DefaultFile));
            const string los="{\"kind\":\"los-path\",\"everySteps\":10,\"surgeSpeedMps\":0.8,\"waypointsNeM\":[[0,0],[14,0],[14,10]],\"lookaheadM\":4,\"acceptanceM\":1.5,\"endBehavior\":\"stop-surge\"}";
            const string depth="{\"kind\":\"depth-pitch\",\"everySteps\":10,\"surgeSpeedMps\":0.8,\"targetDepthM\":23,\"depthGain\":0.3,\"maximumPitchRad\":0.35}";
            var losPlan=Plan(table,("surge","closed",0),("heading","closed",0),("depth","closed",20));
            ChannelGuidance.Validate(los,losPlan);
            Check(ChannelGuidance.GuidedChannels(Json.Parse(los),table).OrderBy(x=>x).SequenceEqual(new[]{"heading","surge"}),"LOS drives surge and heading");
            var depthPlan=Plan(table,("surge","closed",0),("pitch","closed",0));
            ChannelGuidance.Validate(depth,depthPlan);
            Check(ChannelGuidance.GuidedChannels(Json.Parse(depth),table).OrderBy(x=>x).SequenceEqual(new[]{"pitch","surge"}),"Depth-pitch drives surge and pitch");
            Reject(()=>ChannelGuidance.Validate(los,Plan(table,("surge","closed",0),("heading","open",0))),"须设为闭环","Guided heading must be closed");
            Reject(()=>ChannelGuidance.Validate(depth,Plan(table,("surge","closed",0),("pitch","closed",0),("depth","closed",21))),"不能同时闭环","Depth closed under depth-pitch");
            Reject(()=>ChannelGuidance.Parse("{\"kind\":\"rov-position\",\"everySteps\":10,\"surgeSpeedMps\":1}"),"两种导引","Other kinds stay in the old set");
            Reject(()=>ChannelGuidance.Parse(los.Replace("[14,0],[14,10]","[2,0]")),"太短","Segment shorter than twice the acceptance radius");
            Reject(()=>ChannelGuidance.Parse(los.Replace("\"endBehavior\"","\"targetDepthM\":20,\"endBehavior\"")),"保持深度","Depth fields need depth keeping");
            Reject(()=>ChannelGuidance.Parse(depth.Replace("0.35","2")),"俯仰限幅","Pitch limit below 90 degrees");
            Reject(()=>ChannelGuidance.Parse(depth.Replace("\"everySteps\":10","\"everySteps\":0")),"导引周期","Guidance period at least one step");
            Reject(()=>ChannelGuidance.Parse(depth.Replace("}",",\"extra\":1}")),"不认识","Unknown fields");
            // Project file round trip: schema 4 keeps the optional guidance; without it the bytes are the plain channel project.
            var project=new Project {AlgorithmJson="{\"id\":\""+ChannelPlan.Algorithm+"\"}",Channels=depthPlan,ChannelGuidanceJson=depth};
            project.Validate();string text=project.Encode();var again=Project.FromJson(text);
            Check(Json.Integer(Json.Parse(text),"schemaVersion")==4&&again.ChannelGuidanceJson!=null&&again.Encode()==text,"Guidance survives save and reopen");
            var plain=Project.FromJson(text);plain.ChannelGuidanceJson=null;Check(!plain.Encode().Contains("guidance"),"No guidance field when there is none");
            Reject(()=>{var bad=Project.FromJson(text);bad.ChannelGuidanceJson=los;bad.Validate();},"须设为闭环","Project refuses a guidance its channels cannot honour");
            // W16 (D28): the original four-channel projects are gone; their files are refused with a plain message.
            foreach(int schema in new[]{1,2,3})Reject(()=>Project.FromJson("{\"schemaVersion\":"+schema+"}"),"不再支持四通道工程","Schema "+schema+" project refused");
            Console.WriteLine("PASS control program channel guidance checks: "+count);
            return 0;
        }
        catch(Exception e){Console.Error.WriteLine(e);return 1;}
    }
}

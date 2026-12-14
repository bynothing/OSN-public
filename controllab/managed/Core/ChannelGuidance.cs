using System;
using System.Collections.Generic;
using System.Linq;

namespace OceanSim.ControlLab
{
    // W15 (product framework v1, D26): guidance on a channel list, two kinds only. The control runtime computes the
    // targets (channel_guidance.h, same formulas as the original guidance); these checks only give the user an answer
    // before connecting. Guided channels are found by their controlled quantity, never by name.
    public static class ChannelGuidance
    {
        public static readonly string[] Kinds={"depth-pitch","los-path"};
        public static string Title(string kind)=>kind=="depth-pitch"?"深度俯仰":kind=="los-path"?"LOS 航路":kind;
        private static readonly string[] Depth={"targetDepthM","depthGain","maximumPitchRad"};

        public static Dictionary<string,object> Parse(string json)
        {
            var d=Json.Parse(json);string kind=Json.Text(d,"kind");
            if(Array.IndexOf(Kinds,kind)<0)throw new ArgumentException("六通道只支持“深度俯仰”和“LOS 航路”两种导引。");
            var allowed=new List<string>{"kind","everySteps","surgeSpeedMps"};
            allowed.AddRange(kind=="depth-pitch"?Depth:new[]{"waypointsNeM","lookaheadM","acceptanceM","endBehavior","integralGain","integralLimit","depthKeeping"}.Concat(Depth));
            foreach(string key in d.Keys)if(!allowed.Contains(key))throw new ArgumentException("导引有不认识的字段："+key);
            long every=Json.Integer(d,"everySteps");if(every<1||every>10000)throw new ArgumentException("导引周期须为 1～10000 个物理步。");
            if(!(Json.Number(d,"surgeSpeedMps")>0))throw new ArgumentException("前进速度须大于 0。");
            if(DepthKeeping(d))CheckDepth(d);
            else if(Depth.Any(k=>Json.Get(d,k)!=null))throw new ArgumentException("没打开“保持深度”，不能填目标深度、深度增益和俯仰限幅。");
            if(kind=="los-path")
            {
                var points=Json.Array(Json.Get(d,"waypointsNeM")).Select(p=>Json.Vector(p,2)).ToArray();
                double ahead=Json.Number(d,"lookaheadM"),radius=Json.Number(d,"acceptanceM");
                if(points.Length<2||points.Length>256)throw new ArgumentException("航线须有 2～256 个航点。");
                if(!(ahead>0)||!(radius>0))throw new ArgumentException("前视距离和到达半径须大于 0。");
                for(int i=1;i<points.Length;i++)if(Math.Sqrt(Math.Pow(points[i][0]-points[i-1][0],2)+Math.Pow(points[i][1]-points[i-1][1],2))<=2*radius)
                    throw new ArgumentException("第 "+i+" 段航线太短：须大于到达半径的两倍。");
                string end=Json.Text(d,"endBehavior");if(end!="stop-surge"&&end!="continue-last-leg")throw new ArgumentException("结束方式须为“停下”或“沿最后一段继续”。");
                bool gain=Json.Get(d,"integralGain")!=null,limit=Json.Get(d,"integralLimit")!=null;
                if(gain!=limit||(gain&&!(Json.Number(d,"integralGain")>0&&Json.Number(d,"integralLimit")>0)))throw new ArgumentException("积分增益和积分上限要么都填正数，要么都不填。");
            }
            return d;
        }
        public static bool DepthKeeping(object d)=>Json.Text(d,"kind")=="depth-pitch"||Json.Flag(d,"depthKeeping");
        private static void CheckDepth(object d)
        {
            double target=Json.Number(d,"targetDepthM"),gain=Json.Number(d,"depthGain"),limit=Json.Number(d,"maximumPitchRad");
            if(!(target>=0)||!(gain>0)||!(limit>0&&limit<Math.PI/2))throw new ArgumentException("目标深度不能为负，深度增益须大于 0，俯仰限幅须在 0～90° 之间。");
        }
        // The quantities this guidance drives; their channels must be closed loop.
        public static string[] Claimed(object d)
        {
            var q=new List<string>{"surgeSpeed"};
            if(DepthKeeping(d))q.Add("pitch");
            if(Json.Text(d,"kind")=="los-path")q.Add("heading");
            return q.ToArray();
        }
        // Channel ids whose target comes from the guidance (the table may name them anything).
        public static string[] GuidedChannels(object d,ChannelTable table)=>table.Channels.Where(c=>c.Closed!=null&&Claimed(d).Contains(c.Closed.Id)).Select(c=>c.Id).ToArray();
        public static void Validate(string json,ChannelPlan plan)
        {
            var d=Parse(json);var problems=new List<string>();
            for(int i=0;i<plan.Table.Channels.Length;i++)
            {
                var c=plan.Table.Channels[i];var s=plan.Settings[i];
                if(c.Closed==null)continue;
                if(Claimed(d).Contains(c.Closed.Id)&&s.Mode!="closed")problems.Add(c.Name+"：由导引给目标，须设为闭环。");
                if(c.Closed.Id=="depth"&&DepthKeeping(d)&&s.Mode=="closed")problems.Add(c.Name+"：导引用俯仰保持深度，这个通道不能同时闭环。");
            }
            foreach(string q in Claimed(d))if(!plan.Table.Channels.Any(c=>c.Closed?.Id==q))problems.Add("通道表里没有控制“"+q+"”的通道。");
            if(problems.Count>0)throw new ArgumentException(string.Join(" ",problems));
        }
    }
}

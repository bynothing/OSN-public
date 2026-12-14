using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;

namespace OceanSim.ControlLab.Ui
{
    internal sealed class Plot : FrameworkElement
    {
        public sealed class Series
        {
            public string Key,Name,Color;public bool Dashed;public double Scale;
            public Series(string key,string name,string color,bool dashed=false,double scale=1){Key=key;Name=name;Color=color;Dashed=dashed;Scale=scale;}
        }
        public Sample[] Samples=new Sample[0];
        public Series[] Lines=new Series[0];
        public string Unit="m";
        public int Selected=-1;
        public Action<Sample> SelectionChanged;
        public Plot()
        {
            Focusable=true;MinHeight=160;ClipToBounds=true;MouseLeftButtonDown+=(s,e)=>Focus();MouseMove+=(s,e)=>{if(Samples.Length==0)return;double f=Math.Max(0,Math.Min(1,(e.GetPosition(this).X-64)/Math.Max(1,ActualWidth-88)));double t=Samples[0].Time+f*(Samples[Samples.Length-1].Time-Samples[0].Time);int best=0;for(int i=1;i<Samples.Length;i++)if(Math.Abs(Samples[i].Time-t)<Math.Abs(Samples[best].Time-t))best=i;Select(best);};
            KeyDown+=(s,e)=>{if(e.Key!=Key.Left&&e.Key!=Key.Right)return;Select(Math.Max(0,Math.Min(Samples.Length-1,(Selected<0?Samples.Length-1:Selected)+(e.Key==Key.Left?-1:1))));e.Handled=true;};
            System.Windows.Automation.AutomationProperties.SetName(this,"物理确认曲线，左右键查看精确采样数据");
        }
        private void Select(int index){if(index<0)return;Selected=index;InvalidateVisual();SelectionChanged?.Invoke(Samples[index]);}
        private int LegendColumns=>Math.Max(1,(int)((ActualWidth-88)/180));
        private double PlotTop=>Math.Max(48,28+20*Math.Ceiling(Lines.Length/(double)LegendColumns));
        public Rect PlotBounds=>new Rect(64,PlotTop,Math.Max(1,ActualWidth-88),Math.Max(1,ActualHeight-PlotTop-40));
        public void Set(Sample[] samples){Samples=samples;if(Selected>=samples.Length)Selected=-1;InvalidateVisual();}
        protected override void OnRender(DrawingContext dc)
        {
            base.OnRender(dc);var r=PlotBounds;var app=Application.Current.Resources;
            dc.DrawRectangle((Brush)app["Surface"],null,new Rect(0,0,ActualWidth,ActualHeight));
            var pen=new Pen((Brush)app["Line"],1);double min=double.PositiveInfinity,max=double.NegativeInfinity;
            foreach(var sample in Samples)foreach(var line in Lines)if(sample.Values.TryGetValue(line.Key,out var v)){double y=v*line.Scale;min=Math.Min(min,y);max=Math.Max(max,y);}
            bool data=!double.IsPositiveInfinity(min);
            if(!data){min=0;max=1;}else{double span=max-min;double padding=Math.Max(span*.12,Math.Max(1e-6,Math.Abs(max)*.01));min-=padding;max+=padding;}
            double t0=Samples.Length>0&&Lines.Length>0?Lines.Min(l=>Samples[0].TimeFor(l.Key)):0,t1=Samples.Length>0&&Lines.Length>0?Lines.Max(l=>Samples[Samples.Length-1].TimeFor(l.Key)):1;if(t1<=t0)t1=t0+1;
            for(int i=0;i<5;i++)
            {
                double y=r.Top+r.Height*i/4;dc.DrawLine(pen,new Point(r.Left,y),new Point(r.Right,y));Text(dc,(max-(max-min)*i/4).ToString("G5",CultureInfo.InvariantCulture),new Point(4,y-7),"Muted",11);
                double x=r.Left+r.Width*i/4;dc.DrawLine(pen,new Point(x,r.Top),new Point(x,r.Bottom));Text(dc,(t0+(t1-t0)*i/4).ToString("0.###",CultureInfo.InvariantCulture),new Point(x-8,r.Bottom+8),"Muted",11);
            }
            Text(dc,Unit,new Point(8,25),"Muted",11);Text(dc,"时间 / s",new Point(Math.Max(r.Left,r.Right-55),ActualHeight-18),"Muted",11);
            for(int i=0;i<Lines.Length;i++){var line=Lines[i];double lx=64+(i%LegendColumns)*180,ly=22+(i/LegendColumns)*20;var color=Theme.Brush(line.Color);dc.DrawLine(new Pen(color,2){DashStyle=line.Dashed?DashStyles.Dash:DashStyles.Solid},new Point(lx,ly),new Point(lx+16,ly));Text(dc,line.Name,new Point(lx+22,ly-8),"Ink",12);}
            if(!data){Text(dc,"等待物理确认数据",new Point(r.Left+20,r.Top+30),"Muted",13);return;}
            // All polylines and cursor markers are clipped, including extrema and resize transitions.
            dc.PushClip(new RectangleGeometry(r));
            foreach(var line in Lines)
            {
                var geometry=new StreamGeometry();bool started=false;using(var g=geometry.Open())for(int i=0;i<Samples.Length;i++)
                {
                    if(!Samples[i].Values.TryGetValue(line.Key,out var v)){started=false;continue;}
                    var point=new Point(r.Left+(Samples[i].TimeFor(line.Key)-t0)/(t1-t0)*r.Width,r.Bottom-(v*line.Scale-min)/(max-min)*r.Height);
                    if(!started){g.BeginFigure(point,false,false);started=true;}else g.LineTo(point,true,false);
                }
                dc.DrawGeometry(null,new Pen(Theme.Brush(line.Color),1.5){DashStyle=line.Dashed?DashStyles.Dash:DashStyles.Solid},geometry);
            }
            int selected=Selected>=0&&Selected<Samples.Length?Selected:Samples.Length-1;double cursor=r.Left+(Samples[selected].Time-t0)/(t1-t0)*r.Width;
            dc.DrawLine(new Pen((Brush)app["Accent"],1),new Point(cursor,r.Top),new Point(cursor,r.Bottom));
            foreach(var line in Lines)if(Samples[selected].Values.TryGetValue(line.Key,out var value))dc.DrawEllipse(Theme.Brush(line.Color),null,new Point(r.Left+(Samples[selected].TimeFor(line.Key)-t0)/(t1-t0)*r.Width,r.Bottom-(value*line.Scale-min)/(max-min)*r.Height),3,3);
            dc.Pop();
        }
        private void Text(DrawingContext dc,string value,Point at,string resource,double size)
        {
            dc.DrawText(new FormattedText(value,CultureInfo.GetCultureInfo("zh-CN"),FlowDirection.LeftToRight,new Typeface("Microsoft YaHei UI"),size,(Brush)Application.Current.Resources[resource],VisualTreeHelper.GetDpi(this).PixelsPerDip),at);
        }
    }
}

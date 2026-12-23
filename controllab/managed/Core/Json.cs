using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Web.Script.Serialization;

namespace OceanSim.ControlLab
{
    public static class Json
    {
        public static string Encode(object value)=>new JavaScriptSerializer {MaxJsonLength=MaxDecodeChars,RecursionLimit=64}.Serialize(value);
        // S01（ADR-0151 2.3）：读进来的事件可以带补回字节的大画面（一步最多 16 MiB，Base64 约 21 MiB），读和写（复制事件时要再编码）的上限都从 1 MiB 放到 32 MiB
        public const int MaxDecodeChars=32<<20;
        public static object Decode(string value)
        {
            if(value==null || value.Length>MaxDecodeChars)throw new ArgumentException("JSON超出32MiB预算。");
            return new JavaScriptSerializer {MaxJsonLength=MaxDecodeChars,RecursionLimit=64}.DeserializeObject(value);
        }
        public static Dictionary<string,object> Object(object value)=>value as Dictionary<string,object> ?? throw new ArgumentException("需要JSON对象。");
        public static Dictionary<string,object> Parse(string value)=>Object(Decode(value));
        public static object Get(object value,string key)=>value is Dictionary<string,object> map && map.TryGetValue(key,out var found)?found:null;
        public static string Text(object value,string key)=>Get(value,key) as string;
        public static bool Flag(object value,string key)=>Get(value,key) is bool b && b;
        public static double Number(object value)
        {
            if(value==null || value is bool || value is string)throw new ArgumentException("需要有穷数值。");
            double n=Convert.ToDouble(value,CultureInfo.InvariantCulture);
            if(double.IsNaN(n)||double.IsInfinity(n))throw new ArgumentException("数值不能是NaN或无穷大。");
            return n;
        }
        public static double Number(object value,string key)=>Number(Get(value,key));
        public static long Integer(object value,string key)
        {
            double n=Number(value,key);if(n<0 || n>int.MaxValue || n!=Math.Floor(n))throw new ArgumentException("步序/序号无效。");return (long)n;
        }
        public static object[] Array(object value)=>value is object[] array?array:value is ArrayList list?list.ToArray():value is Array typed?typed.Cast<object>().ToArray():throw new ArgumentException("需要JSON数组。");
        public static double[] Vector(object value,int count)
        {
            var a=Array(value);if(a.Length!=count)throw new ArgumentException("数值维数不一致。");return a.Select(Number).ToArray();
        }
        public static object Clone(object value)=>Decode(Encode(value));
        public static string Value(object value)=>value is string text?text:value is double d?d.ToString("R",CultureInfo.InvariantCulture):Encode(value);
    }
}

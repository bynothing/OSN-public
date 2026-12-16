// 外部控制示例（C#）：定深 + 定向，接新建仿真的接入点 control-runtime-v1。算法与 python/depth_heading.py 相同（四个 PID：深度、横滚、俯仰、航向）。
//
//   dotnet run --project DepthHeading -- --port <本次 TCP 端口> --depth-m 5 --heading-deg 90
//
// 每个物理步平台发一条 control.input，这里交回一条 control.output（体坐标 FRD 六轴力，N、N·m），平台限幅、推进后发 control.commit。
// measured = [深度 m, 航向, 俯仰, 横滚 rad]（正式运行来自深度计和姿态设备，measuredValid 标每项是否有效）。
// 缺省增益按 100 kg 的演示 AUV 调；平台在 vehicle.config 里给了质量时，增益按 质量 / 100 kg 缩放、各轴上限按每公斤可用的力封顶
// （同 python/depth_heading.py；轻的艇如 18 kg 的 LAUV 用原增益会横滚翻倒）。--reference-mass-kg 0 关掉缩放。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using OceanSim.Link;

namespace OceanSim.Examples
{
    sealed class Pid
    {
        readonly double _kp, _ki, _kd, _limit, _tau;
        double _integral, _rate, _elapsed;
        double? _last;
        public Pid(double kp, double ki, double kd, double limit, double tau = 0.3) { _kp = kp; _ki = ki; _kd = kd; _limit = limit; _tau = tau; }

        // 微分取测量的变化率，只在读数变了的那一步更新并过一阶低通（传感器采样率低于控制步、带噪声），积分抗饱和。
        public double Update(double error, double measurement, double dt, bool angular)
        {
            _elapsed += dt;
            if (_last == null) { _last = measurement; _elapsed = 0; }
            else if (measurement != _last.Value)
            {
                var change = angular ? Program.Wrap(measurement - _last.Value) : measurement - _last.Value;
                var alpha = _elapsed / (_tau + _elapsed);
                _rate += alpha * (change / _elapsed - _rate);
                _last = measurement; _elapsed = 0;
            }
            var candidate = _integral + error * dt;
            var raw = _kp * error + _ki * candidate - _kd * _rate;
            var output = Math.Max(-_limit, Math.Min(_limit, raw));
            if (output == raw || (raw > 0) != (error > 0)) _integral = candidate;
            return output;
        }
    }

    static class Program
    {
        static readonly double[] AuthorityPerKg = { 2.8, 1.4, 1.4, 0.06, 0.45, 0.45 };   // 每公斤质量给各轴多少力，同 python/depth_heading.py

        public static double Wrap(double a) => Math.Atan2(Math.Sin(a), Math.Cos(a));

        static string Sha256(string text)
        {
            using (var sha = SHA256.Create())
                return string.Concat(sha.ComputeHash(Encoding.UTF8.GetBytes(text)).Select(b => b.ToString("x2")));
        }

        static Dictionary<string, object> Channel(string id, string name, string axis, string quantity) => new Dictionary<string, object> {
            ["id"] = id, ["name"] = name, ["output"] = new Dictionary<string, object> { ["kind"] = "wrench", ["axis"] = axis }, ["open"] = true,
            ["closed"] = new Dictionary<string, object> { ["quantity"] = quantity },
            ["default"] = new Dictionary<string, object> { ["mode"] = "closed", ["target"] = 0 } };

        static int Main(string[] argv)
        {
            Console.OutputEncoding = Encoding.UTF8;
            var args = new Dictionary<string, string>();
            for (int i = 0; i + 1 < argv.Length; i += 2) args[argv[i].TrimStart('-')] = argv[i + 1];
            string Arg(string key, string fallback) => args.TryGetValue(key, out var v) ? v : fallback;
            double Num(string key, double fallback) => double.Parse(Arg(key, fallback.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
            if (!args.ContainsKey("port") || !args.ContainsKey("depth-m"))
            {
                Console.Error.WriteLine("用法：DepthHeading --port <端口> --depth-m <目标深度> [--heading-deg 0] [--host 127.0.0.1] [--name depth-heading-csharp] [--expect-run <运行号>] [--reference-mass-kg 100]");
                return 2;
            }
            double depthTarget = Num("depth-m", 0), headingTarget = Num("heading-deg", 0) * Math.PI / 180;
            var expectRun = Arg("expect-run", null);
            var referenceMass = Num("reference-mass-kg", 100);                         // 缺省增益对应的艇的质量
            var table = new Dictionary<string, object> {
                ["schema"] = "oceansim.control-channels/1", ["id"] = "example-depth-heading-csharp", ["name"] = "定深定向示例（C#）",
                ["quantities"] = "oceansim-control-quantities-v1",
                ["channels"] = new List<object> { Channel("depth", "深度", "Fz", "depth"), Channel("roll", "横滚", "Mx", "roll"),
                                                   Channel("pitch", "俯仰", "My", "pitch"), Channel("heading", "航向", "Mz", "heading") } };
            var tableSha = Sha256(Json.Write(table));
            var options = new LinkOptions { Name = Arg("name", "depth-heading-csharp"), Host = Arg("host", "127.0.0.1"), Port = int.Parse(Arg("port", "6100")),
                                            Points = { LinkClient.ControlPoint }, Capabilities = { "actuation-receipt.v1" } };
            try
            {
                using (var link = new LinkClient(options))
                {
                    Dictionary<string, object> setup = null, quantities = null, pendingInput = null, pendingOutput = null, vehicle = null;
                    Pid depth = null, roll = null, pitch = null, heading = null;
                    double dt = 0.01;
                    var lastForce = new double[6];
                    long commits = 0;
                    var lastPing = DateTime.UtcNow;
                    while (link.Receive(out var m))
                    {
                        if ((DateTime.UtcNow - lastPing).TotalSeconds >= 2) { link.Ping(); lastPing = DateTime.UtcNow; }
                        var body = m.Body;
                        if (m.Channel == "vehicle.config") vehicle = body;                   // 质量、指令上限（握手后发一次）
                        else if (m.Channel == "control.setup" && setup == null)
                        {
                            if (Json.Num(body, "schemaVersion") != 1 || (expectRun != null && Json.Str(body, "runId") != expectRun))
                                throw new InvalidOperationException("运行号或配置版本不匹配，请读取本次运行的连接信息。");
                            var context = (Dictionary<string, object>)Json.Parse(Json.Str(body, "physicalContextJson"));
                            var axes = ((List<object>)context["activeAxes"]).Cast<bool>().ToArray();
                            if (!(axes[2] && axes[3] && axes[4] && axes[5])) throw new InvalidOperationException("这艘艇的 Fz、Mx、My、Mz 不能都出力，本示例用不了。");
                            setup = body; quantities = Json.Obj(context, "controlQuantities");
                            dt = Json.Num(body, "stepSeconds");
                            if (link.Channels.Contains("control.lifecycle"))
                                link.Publish("control.lifecycle", new Dictionary<string, object> { ["runId"] = Json.Str(body, "runId"),
                                    ["session"] = Json.Str(link.Welcome, "session"), ["commandId"] = Guid.NewGuid().ToString("N"), ["action"] = "ready" });
                            Console.WriteLine("就绪：运行 " + Json.Str(body, "runId") + "，测量来源 " + Json.Str(context, "observationSource"));
                        }
                        else if (m.Channel == "control.commit" && pendingOutput != null && Json.Str(body, "inputId") == Json.Str(pendingOutput, "inputId"))
                        {
                            pendingInput = pendingOutput = null; commits++;
                        }
                        else if (m.Channel == "control.input" && setup != null)
                        {
                            if (depth == null)                                                   // 第一条输入时建：vehicle.config 和 control.setup 都已到
                            {
                                var limits = Json.Numbers(setup, "commandLimits");
                                var mass = vehicle == null ? 0 : Json.Num(vehicle, "massKg", 0);
                                var k = mass > 0 && referenceMass > 0 ? mass / referenceMass : 1.0;
                                if (mass > 0 && referenceMass > 0)
                                    for (int i = 0; i < 6; i++) limits[i] = Math.Min(limits[i], mass * AuthorityPerKg[i]);
                                depth = new Pid(80 * k, 4 * k, 120 * k, limits[2]); roll = new Pid(20 * k, 0, 8 * k, limits[3]);
                                pitch = new Pid(150 * k, 5 * k, 80 * k, limits[4]); heading = new Pid(40 * k, 0.5 * k, 30 * k, limits[5]);
                                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "增益倍数 {0:G3}（质量 {1} kg），各轴上限 {2}", k, mass,
                                                                string.Join(", ", limits.Select(v => v.ToString("G4", CultureInfo.InvariantCulture)))));
                            }
                            if (pendingInput != null && Json.Str(pendingInput, "inputId") == Json.Str(body, "inputId"))
                            {
                                link.Publish("control.output", pendingOutput, m.Period);     // 平台重发同一条输入：原样再交，不重复积分
                                continue;
                            }
                            var measured = Json.Numbers(body, "measured");
                            var validObject = Json.Obj(body, "measuredValid");
                            var valid = validObject == null ? new[] { true, true, true, true } : ((List<object>)validObject["values"]).Cast<bool>().ToArray();
                            double[] force;
                            if (valid.Take(4).All(v => v))
                            {
                                double d = measured[0], psi = measured[1], theta = measured[2], phi = measured[3];   // 深度、航向、俯仰、横滚
                                force = new[] { 0.0, 0.0, depth.Update(depthTarget - d, d, dt, false), roll.Update(-phi, phi, dt, true),
                                                pitch.Update(-theta, theta, dt, true), heading.Update(Wrap(headingTarget - psi), psi, dt, true) };
                            }
                            else force = (double[])lastForce.Clone();                                       // 没有有效读数：保持上一步出力
                            lastForce = force;
                            var reference = new Dictionary<string, object> {
                                ["schemaVersion"] = 2, ["policy"] = "channel-manual", ["runId"] = body["runId"], ["entityId"] = body["entityId"],
                                ["sourceStep"] = body["sourceStep"], ["inputId"] = body["inputId"], ["tableId"] = table["id"], ["tableSha256"] = tableSha,
                                ["dictionaryId"] = quantities["id"], ["dictionarySha256"] = quantities["sha256"], ["revision"] = 0, ["commandId"] = null,
                                ["channels"] = new List<object> {
                                    new Dictionary<string, object> { ["id"] = "depth", ["mode"] = "closed", ["axis"] = "Fz", ["quantity"] = "depth", ["target"] = depthTarget },
                                    new Dictionary<string, object> { ["id"] = "roll", ["mode"] = "closed", ["axis"] = "Mx", ["quantity"] = "roll", ["target"] = 0.0 },
                                    new Dictionary<string, object> { ["id"] = "pitch", ["mode"] = "closed", ["axis"] = "My", ["quantity"] = "pitch", ["target"] = 0.0 },
                                    new Dictionary<string, object> { ["id"] = "heading", ["mode"] = "closed", ["axis"] = "Mz", ["quantity"] = "heading", ["target"] = headingTarget } } };
                            var output = new Dictionary<string, object> {
                                ["schemaVersion"] = 1, ["runId"] = body["runId"], ["entityId"] = body["entityId"], ["sourceStep"] = body["sourceStep"],
                                ["inputId"] = body["inputId"], ["force"] = force.Cast<object>().ToList(), ["feedbackJson"] = "[]", ["diagnosticCandidateJson"] = "null",
                                ["configurationJson"] = Json.Write(new Dictionary<string, object> { ["editable"] = false, ["applicationReference"] = reference }) };
                            pendingInput = body; pendingOutput = output;
                            link.Publish("control.output", output, m.Period);
                            if (((long)Json.Num(body, "sourceStep")) % 500 == 0)
                                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "步 {0}：深度 {1:F3} m，航向 {2:F2}°", body["sourceStep"], measured[0], measured[1] * 180 / Math.PI));
                        }
                    }
                    Console.WriteLine("连接结束（" + link.Bye + "），确认步数 " + commits);
                    return 0;
                }
            }
            catch (Exception error) when (error is LinkException || error is RejectedException || error is InvalidOperationException || error is System.IO.IOException || error is System.Net.Sockets.SocketException)
            {
                Console.Error.WriteLine(error.Message);
                return 1;
            }
        }
    }
}

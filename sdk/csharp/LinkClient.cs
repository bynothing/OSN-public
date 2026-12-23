// 接入框架的 C# 客户端（SDK 1.4）：TCP、JSON 编码，只用 .NET 自带的库，单个文件，可以直接拷进自己的工程。
// .NET 8 与 .NET Framework 4.8 都能编译（不用 System.Text.Json，自带一个小的 JSON 读写器 Json）。
//
//   using var link = new OceanSim.Link.LinkClient(new LinkOptions { Name = "my-controller", Points = { "control-runtime-v1" }, Port = port });
//   while (link.Receive(out var m)) {                              // 运行结束时返回 false，原因在 link.Bye
//       if (m.Channel == "control.input") { ...; link.Publish("control.output", output, m.Period); }
//   }
//
// 帧：24 字节帧头（小端）+ 载荷，见 docs/协议/外部算法接入契约-v1.md 第 1 节。与 Python 的 linkfw.py 行为相同：
// - 接 control-runtime-v1 时自动声明 observation-source.v1，握手里报 "linkfw-csharp 1.4"；
// - 大画面（ADR-0151 2.3，1.4 起）：收到 sensor.frames 时自动收进 link.Frames（按 SHA-256 存、拼好分段、核对摘要），报文照旧交出；
//   元数据里带 "blob" 的一项用 link.Frames.FrameBytes(frame) 取整幅（带 dataBase64 的小画面也能用）；
// - 多参与者运行（ADR-0143）：Identity（control | observer | director）、Participants；都不写时取环境变量 OCEANSIM_LINK_PARTICIPANTS；
// - 旧平台回 expected-hello 时去掉新字段 / 可选格式再握手一次；
// - 令牌：Token，或环境变量 OCEANSIM_LINK_TOKEN；用了新字段时自动心跳。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text;

namespace OceanSim.Link
{
    public sealed class LinkOptions
    {
        public string Name = "csharp-client";
        public List<string> Points = new List<string>();
        public List<string> Subscribes = new List<string>();
        public string Host = "127.0.0.1";
        public int Port = 6100;
        public string Version = "";
        public double TimeoutSeconds = 10;
        public string Token;
        public List<string> Capabilities = new List<string>();
        public string Identity;
        public List<string> Participants;
        public double HeartbeatSeconds = -1;            // <0：用了新字段时 2 s，否则不发
    }

    public sealed class LinkException : Exception
    {
        public LinkException(string message) : base(message) { }
    }

    public sealed class RejectedException : Exception
    {
        public readonly string Reason, Detail;
        public RejectedException(string reason, string detail) : base(reason + (string.IsNullOrEmpty(detail) ? "" : "：" + detail))
        {
            Reason = reason; Detail = detail;
        }
    }

    public sealed class Message
    {
        public string Channel;
        public uint Period;
        public Dictionary<string, object> Body;
        public ushort Instance;
        public string Participant;
    }

    /// <summary>sensor.frames 收到的画面字节（ADR-0151 2.3）：按 SHA-256 存整幅；分段来的收齐再拼；核对摘要，对不上的丢掉（Mismatched 加一）。
    /// 只留最近的：字节合计超过 LimitBytes 时先放掉最早的。</summary>
    public sealed class FrameStore
    {
        public long LimitBytes = 512L << 20, Bytes;
        public long Received, Mismatched;
        readonly Dictionary<string, byte[]> _done = new Dictionary<string, byte[]>(StringComparer.Ordinal);
        readonly Queue<string> _order = new Queue<string>();
        readonly Dictionary<string, SortedDictionary<long, byte[]>> _parts = new Dictionary<string, SortedDictionary<long, byte[]>>(StringComparer.Ordinal);

        /// <summary>收一条 sensor.frames 的内容（FrameBlobs 的 JSON：step、blobs[]{device, frame, sha256, data, offset, bytes, index}）。</summary>
        public void Feed(Dictionary<string, object> body)
        {
            if (!body.TryGetValue("blobs", out var list) || !(list is List<object> blobs)) return;
            foreach (var item in blobs)
            {
                var blob = item as Dictionary<string, object>; if (blob == null) continue;
                string sha = Json.Str(blob, "sha256").ToLowerInvariant();
                if (sha.Length != 64 || _done.ContainsKey(sha)) continue;
                byte[] data = Convert.FromBase64String(Json.Str(blob, "data"));
                long offset = long.Parse(string.IsNullOrEmpty(Json.Str(blob, "offset")) ? "0" : Json.Str(blob, "offset"), CultureInfo.InvariantCulture);
                long total = string.IsNullOrEmpty(Json.Str(blob, "bytes")) ? data.Length : long.Parse(Json.Str(blob, "bytes"), CultureInfo.InvariantCulture);
                byte[] whole;
                if (offset == 0 && data.Length == total) whole = data;
                else
                {
                    if (!_parts.TryGetValue(sha, out var pieces)) _parts[sha] = pieces = new SortedDictionary<long, byte[]>();
                    pieces[offset] = data;
                    if (pieces.Values.Sum(p => (long)p.Length) < total) continue;
                    var all = new MemoryStream();
                    foreach (var piece in pieces) { if (piece.Key != all.Length) break; all.Write(piece.Value, 0, piece.Value.Length); }
                    whole = all.ToArray(); _parts.Remove(sha);
                }
                string digest;
                using (var hash = SHA256.Create()) digest = string.Concat(hash.ComputeHash(whole).Select(b => b.ToString("x2", CultureInfo.InvariantCulture)));
                if (whole.Length != total || digest != sha) { Mismatched++; continue; }
                _done[sha] = whole; _order.Enqueue(sha); Bytes += whole.Length; Received++;
                while (_order.Count > 1 && Bytes > LimitBytes) { string old = _order.Dequeue(); Bytes -= _done[old].Length; _done.Remove(old); }
            }
        }
        /// <summary>整幅字节；没收到（或已放掉）时为 null。</summary>
        public byte[] Get(string sha256) => _done.TryGetValue(sha256.ToLowerInvariant(), out var data) ? data : null;
        /// <summary>元数据一项的整幅字节：带 dataBase64 的直接解开，带 blob 的按 sha256 取；没收到时为 null。</summary>
        public byte[] FrameBytes(Dictionary<string, object> frame)
        {
            if (frame.ContainsKey("dataBase64")) return Convert.FromBase64String(Json.Str(frame, "dataBase64"));
            var blob = Json.Obj(frame, "blob");
            return blob == null ? null : Get(Json.Str(blob, "sha256"));
        }
    }

    public sealed class LinkClient : IDisposable
    {
        public const string SdkVersion = "1.4";
        public const string FramesChannel = "sensor.frames";
        /// <summary>sensor.frames 收到的画面字节（ADR-0151 2.3）。</summary>
        public FrameStore Frames { get; } = new FrameStore();
        public const string ObservationSource = "observation-source.v1";
        public const string ControlPoint = "control-runtime-v1";
        public const string ParticipantsEnv = "OCEANSIM_LINK_PARTICIPANTS";
        const ushort Control = 1;
        static readonly byte[] Magic = Encoding.ASCII.GetBytes("LKFW");

        readonly TcpClient _tcp;
        readonly NetworkStream _stream;
        readonly object _sendLock = new object();
        readonly double _timeout, _heartbeat;
        DateTime _heard = DateTime.UtcNow, _sent = DateTime.UtcNow;
        bool _closed;
        readonly Dictionary<ushort, string> _names = new Dictionary<ushort, string>();
        readonly Dictionary<string, ushort> _ids = new Dictionary<string, ushort>();
        readonly Dictionary<ushort, string> _byInstance = new Dictionary<ushort, string>();
        readonly Dictionary<string, ushort> _byId = new Dictionary<string, ushort>();
        ushort? _instance;

        public Dictionary<string, object> Welcome { get; private set; }
        public string Bye { get; private set; }
        public bool Legacy { get; private set; }
        public List<string> Capabilities { get; private set; }
        public IReadOnlyCollection<string> Channels => _ids.Keys;
        public List<Dictionary<string, object>> Participants { get; } = new List<Dictionary<string, object>>();

        public LinkClient(LinkOptions o)
        {
            _timeout = o.TimeoutSeconds;
            _tcp = new TcpClient { NoDelay = true };
            _tcp.Connect(o.Host, o.Port);
            _stream = _tcp.GetStream();
            _stream.ReadTimeout = (int)(o.TimeoutSeconds * 1000);
            var points = o.Points ?? new List<string>();
            Capabilities = new List<string>(o.Capabilities ?? new List<string>());
            if (points.Contains(ControlPoint) && !Capabilities.Contains(ObservationSource)) Capabilities.Add(ObservationSource);
            var hello = new Dictionary<string, object> {
                ["protocol"] = 1, ["name"] = o.Name, ["version"] = string.IsNullOrEmpty(o.Version) ? "linkfw-csharp " + SdkVersion : o.Version,
                ["language"] = "csharp", ["points"] = points.Cast<object>().ToList(), ["subscribes"] = (o.Subscribes ?? new List<string>()).Cast<object>().ToList(),
                ["instance"] = 0 };
            var identity = o.Identity;
            var participants = o.Participants;
            if (identity == null && participants == null)
            {
                var listed = (Environment.GetEnvironmentVariable(ParticipantsEnv) ?? "").Split(',').Select(s => s.Trim()).Where(s => s.Length > 0).ToList();
                if (listed.Count > 0) participants = listed;
            }
            bool declared = identity != null || participants != null;
            if (identity != null) hello["identity"] = identity;
            if (participants != null) hello["participants"] = participants.Cast<object>().ToList();
            var token = o.Token ?? Environment.GetEnvironmentVariable("OCEANSIM_LINK_TOKEN") ?? "";
            if (token.Length > 0) hello["token"] = token;
            if (Capabilities.Count > 0) hello["capabilities"] = Capabilities.Cast<object>().ToList();
            Send(Control, 0, new Dictionary<string, object> { ["hello"] = hello }, 0);
            while (true)
            {
                var frame = ReadFrame();
                if (frame == null) throw new LinkException("握手时连接被关闭");
                if (frame.Item1 != Control) continue;
                var body = frame.Item4;
                if (body.TryGetValue("reject", out var rejectObject))
                {
                    var reject = (Dictionary<string, object>)rejectObject;
                    var reason = Json.Str(reject, "reason");
                    if (reason == "expected-hello" && Retry(hello, identity, participants)) { Send(Control, 0, new Dictionary<string, object> { ["hello"] = hello }, 0); continue; }
                    Close(false);
                    throw new RejectedException(reason, Json.Str(reject, "detail"));
                }
                if (body.TryGetValue("welcome", out var welcome)) { Welcome = (Dictionary<string, object>)welcome; break; }
            }
            foreach (Dictionary<string, object> c in (List<object>)Welcome["channels"])
            {
                var id = (ushort)Json.Num(c, "id");
                _names[id] = Json.Str(c, "name"); _ids[Json.Str(c, "name")] = id;
            }
            if (Welcome.TryGetValue("participants", out var grants) && grants is List<object> list)
                foreach (Dictionary<string, object> g in list)
                {
                    Participants.Add(g);
                    var inst = (ushort)Json.Num(g, "instance");
                    _byInstance[inst] = Json.Str(g, "id"); _byId[Json.Str(g, "id")] = inst;
                }
            else if (declared && participants != null && participants.Count > 0) Legacy = true;
            if (Legacy && participants != null && participants.Count > 0) _byId[participants[0]] = (ushort)Json.Num(Welcome, "instance", 0);
            _instance = declared && !Legacy ? (Participants.Count <= 1 ? (ushort?)(ushort)Json.Num(Welcome, "instance", 0) : null) : 0;
            _heartbeat = o.HeartbeatSeconds >= 0 ? o.HeartbeatSeconds : (declared ? 2.0 : 0.0);
            _heard = DateTime.UtcNow;
        }

        bool Retry(Dictionary<string, object> hello, string identity, List<string> participants)
        {
            if (hello.ContainsKey("identity") || hello.ContainsKey("participants"))
            {
                bool expressible = identity != "director" && (participants == null || participants.Count <= 1) && !(identity == "observer" && (participants == null || participants.Count == 0));
                if (!expressible) throw new RejectedException("expected-hello", "这个平台不认多参与者运行的握手；只接一个潜航器时去掉 Identity、Participants。");
                hello.Remove("identity"); hello.Remove("participants"); Legacy = true;
                return true;
            }
            if (hello.ContainsKey("capabilities")) { hello.Remove("capabilities"); Capabilities.Clear(); return true; }
            return false;
        }

        /// <summary>收一条数据报文；运行结束（平台发 bye 或断开）时返回 false，原因在 Bye。</summary>
        public bool Receive(out Message message)
        {
            message = null;
            while (!_closed)
            {
                Tuple<ushort, uint, ushort, Dictionary<string, object>> frame;
                try { frame = ReadFrame(); }
                catch (IOException) { _closed = true; return false; }
                catch (ObjectDisposedException) { _closed = true; return false; }
                if (frame == null) { _closed = true; return false; }
                if (frame.Item1 == Control)
                {
                    if (frame.Item4.TryGetValue("bye", out var bye)) { Bye = Json.Str((Dictionary<string, object>)bye, "reason"); _closed = true; return false; }
                    continue;
                }
                if (!_names.TryGetValue(frame.Item1, out var name)) continue;
                if (name == FramesChannel) Frames.Feed(frame.Item4);          // 1.4：先收进 Frames，报文照旧交出
                _byInstance.TryGetValue(frame.Item3, out var participant);
                message = new Message { Channel = name, Period = frame.Item2, Body = frame.Item4, Instance = frame.Item3, Participant = participant };
                return true;
            }
            return false;
        }

        /// <summary>发一条输出。进闭环的输出要带上它所依据的周期号。绑了几个参与者时写 participant。</summary>
        public void Publish(string channel, Dictionary<string, object> body, uint period = 0, string participant = null)
        {
            if (!_ids.TryGetValue(channel, out var id)) throw new LinkException("没有被授予这个通道：" + channel);
            ushort instance;
            if (participant != null)
            {
                if (!_byId.TryGetValue(participant, out instance)) throw new LinkException("这条连接没有绑参与者：" + participant);
            }
            else if (_instance.HasValue) instance = _instance.Value;
            else throw new LinkException("这条连接绑了几个参与者：Publish 要写 participant");
            Send(id, period, body, instance);
        }

        public void Ping() => Send(Control, 0, new Dictionary<string, object> { ["ping"] = new Dictionary<string, object> { ["nonce"] = 1 } }, 0);

        public void Close(bool sendBye = true)
        {
            if (sendBye && !_closed)
            {
                try { Send(Control, 0, new Dictionary<string, object> { ["bye"] = new Dictionary<string, object> { ["reason"] = "done" } }, 0); }
                catch (IOException) { } catch (ObjectDisposedException) { }
            }
            _closed = true;
            _tcp.Close();
        }

        public void Dispose() => Close();

        void Send(ushort channel, uint period, Dictionary<string, object> body, ushort instance)
        {
            var payload = Encoding.UTF8.GetBytes(Json.Write(body));
            var head = new byte[24];
            Array.Copy(Magic, head, 4);
            head[4] = 1; head[5] = 1;                                  // 协议 1，JSON 编码
            BitConverter.GetBytes(channel).CopyTo(head, 6);
            BitConverter.GetBytes(instance).CopyTo(head, 8);
            BitConverter.GetBytes(period).CopyTo(head, 12);
            BitConverter.GetBytes((uint)payload.Length).CopyTo(head, 16);
            BitConverter.GetBytes((ushort)1).CopyTo(head, 22);         // 分片号 0、分片数 1（x86/x64 都是小端）
            lock (_sendLock)
            {
                _stream.Write(head, 0, head.Length);
                _stream.Write(payload, 0, payload.Length);
                _sent = DateTime.UtcNow;
            }
        }

        void Await()
        {
            if (_heartbeat <= 0) return;
            while (!_tcp.Client.Poll((int)(_heartbeat * 1e6), SelectMode.SelectRead))
            {
                if ((DateTime.UtcNow - _heard).TotalSeconds >= _timeout) throw new IOException("超时：平台没有回应");
                if ((DateTime.UtcNow - _sent).TotalSeconds >= _heartbeat) Ping();
            }
        }

        byte[] ReadExactly(int size)
        {
            var data = new byte[size];
            int read = 0;
            while (read < size)
            {
                Await();
                int n = _stream.Read(data, read, size - read);
                if (n <= 0) return null;
                read += n;
                _heard = DateTime.UtcNow;
            }
            return data;
        }

        Tuple<ushort, uint, ushort, Dictionary<string, object>> ReadFrame()
        {
            var head = ReadExactly(24);
            if (head == null) return null;
            if (head[0] != Magic[0] || head[1] != Magic[1] || head[2] != Magic[2] || head[3] != Magic[3] || head[4] != 1) throw new LinkException("帧不合法");
            if (head[5] != 1) throw new LinkException("收到了非 JSON 编码的帧：本客户端只用 JSON");
            var channel = BitConverter.ToUInt16(head, 6);
            var instance = BitConverter.ToUInt16(head, 8);
            var period = BitConverter.ToUInt32(head, 12);
            var length = BitConverter.ToUInt32(head, 16);
            var payload = length == 0 ? new byte[0] : ReadExactly((int)length);
            if (payload == null) return null;
            var body = length == 0 ? new Dictionary<string, object>() : (Dictionary<string, object>)Json.Parse(Encoding.UTF8.GetString(payload));
            return Tuple.Create(channel, period, instance, body);
        }
    }

    /// <summary>小而完整的 JSON 读写：对象 → Dictionary&lt;string, object&gt;，数组 → List&lt;object&gt;，数 → double，true/false → bool，null → null。</summary>
    public static class Json
    {
        public static object Parse(string text)
        {
            int i = 0;
            var value = Value(text, ref i);
            Skip(text, ref i);
            if (i != text.Length) throw new FormatException("JSON 末尾有多余内容");
            return value;
        }

        public static string Str(Dictionary<string, object> o, string key) => o.TryGetValue(key, out var v) && v != null ? Convert.ToString(v, CultureInfo.InvariantCulture) : "";
        public static double Num(Dictionary<string, object> o, string key, double fallback = double.NaN)
        {
            if (o.TryGetValue(key, out var v) && v is double d) return d;
            if (double.IsNaN(fallback)) throw new KeyNotFoundException("缺少数值字段：" + key);
            return fallback;
        }
        public static double[] Numbers(Dictionary<string, object> o, string key) => ((List<object>)o[key]).Select(v => (double)v).ToArray();
        public static Dictionary<string, object> Obj(Dictionary<string, object> o, string key) => o.TryGetValue(key, out var v) ? v as Dictionary<string, object> : null;

        static void Skip(string s, ref int i) { while (i < s.Length && char.IsWhiteSpace(s[i])) i++; }

        static object Value(string s, ref int i)
        {
            Skip(s, ref i);
            if (i >= s.Length) throw new FormatException("JSON 不完整");
            char c = s[i];
            if (c == '{')
            {
                var o = new Dictionary<string, object>(); i++; Skip(s, ref i);
                if (s[i] == '}') { i++; return o; }
                while (true)
                {
                    Skip(s, ref i); var key = (string)Value(s, ref i); Skip(s, ref i);
                    if (s[i++] != ':') throw new FormatException("JSON 缺冒号");
                    o[key] = Value(s, ref i); Skip(s, ref i);
                    if (s[i] == ',') { i++; continue; }
                    if (s[i++] == '}') return o;
                    throw new FormatException("JSON 对象格式不对");
                }
            }
            if (c == '[')
            {
                var a = new List<object>(); i++; Skip(s, ref i);
                if (s[i] == ']') { i++; return a; }
                while (true)
                {
                    a.Add(Value(s, ref i)); Skip(s, ref i);
                    if (s[i] == ',') { i++; continue; }
                    if (s[i++] == ']') return a;
                    throw new FormatException("JSON 数组格式不对");
                }
            }
            if (c == '"')
            {
                var b = new StringBuilder(); i++;
                while (s[i] != '"')
                {
                    if (s[i] == '\\')
                    {
                        i++;
                        switch (s[i])
                        {
                            case 'n': b.Append('\n'); break; case 't': b.Append('\t'); break; case 'r': b.Append('\r'); break;
                            case 'b': b.Append('\b'); break; case 'f': b.Append('\f'); break;
                            case 'u': b.Append((char)Convert.ToInt32(s.Substring(i + 1, 4), 16)); i += 4; break;
                            default: b.Append(s[i]); break;
                        }
                        i++;
                    }
                    else b.Append(s[i++]);
                }
                i++;
                return b.ToString();
            }
            if (s.Substring(i).StartsWith("true")) { i += 4; return true; }
            if (s.Substring(i).StartsWith("false")) { i += 5; return false; }
            if (s.Substring(i).StartsWith("null")) { i += 4; return null; }
            int start = i;
            while (i < s.Length && "+-0123456789.eE".IndexOf(s[i]) >= 0) i++;
            return double.Parse(s.Substring(start, i - start), NumberStyles.Float, CultureInfo.InvariantCulture);
        }

        public static string Write(object value)
        {
            var b = new StringBuilder();
            WriteTo(b, value);
            return b.ToString();
        }

        static void WriteTo(StringBuilder b, object v)
        {
            switch (v)
            {
                case null: b.Append("null"); break;
                case bool x: b.Append(x ? "true" : "false"); break;
                case string x: WriteString(b, x); break;
                case double x:
                    if (double.IsNaN(x) || double.IsInfinity(x)) throw new ArgumentException("JSON 不能写非有限数");
                    b.Append(x.ToString("R", CultureInfo.InvariantCulture)); break;
                case float x: WriteTo(b, (double)x); break;
                case int x: b.Append(x.ToString(CultureInfo.InvariantCulture)); break;
                case long x: b.Append(x.ToString(CultureInfo.InvariantCulture)); break;
                case uint x: b.Append(x.ToString(CultureInfo.InvariantCulture)); break;
                case IDictionary<string, object> o:
                    b.Append('{'); bool first = true;
                    foreach (var kv in o) { if (!first) b.Append(','); first = false; WriteString(b, kv.Key); b.Append(':'); WriteTo(b, kv.Value); }
                    b.Append('}'); break;
                case System.Collections.IEnumerable e:
                    b.Append('['); bool head = true;
                    foreach (var item in e) { if (!head) b.Append(','); head = false; WriteTo(b, item); }
                    b.Append(']'); break;
                default: throw new ArgumentException("不认识的 JSON 值类型：" + v.GetType());
            }
        }

        static void WriteString(StringBuilder b, string s)
        {
            b.Append('"');
            foreach (var c in s)
            {
                if (c == '"' || c == '\\') { b.Append('\\').Append(c); }
                else if (c < 0x20) b.Append("\\u").Append(((int)c).ToString("x4"));
                else b.Append(c);
            }
            b.Append('"');
        }
    }
}

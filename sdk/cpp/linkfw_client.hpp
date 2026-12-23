// 接入框架的 C++ 客户端（开发计划 L4-2）：只依赖 Protocol Buffers 与系统套接字，单个头文件。TCP、二进制编码。
// 消息类型用 protoc 从应用的消息定义生成（海洋：oceansim_link.proto），框架自己的报文用 linkfw.proto 生成。
//
//   linkfw::client::Options o; o.name = "my-controller"; o.points = {"control"};
//   （这里的 "control" 是旧接入点 control：只在接入设置的绑定表或基准运行里开放；新建仿真的运行只开 control-runtime-v1，那里用 first_controller.py（连接旧接入点会被拒绝，拒绝信息列出本次开放的接入点）。）
//   linkfw::client::Client link(o);                          // 握手；被拒时抛 linkfw::client::Rejected
//   std::uint32_t period; linkfw::client::Batch data;
//   while (link.next_period(&period, &data)) {               // 每个周期一次：data 是这个周期收到的报文（通道名 → 报文）
//       oceansim::link::v1::VehicleState state; data.at("vehicle.state").as(&state);
//       oceansim::link::v1::Wrench out; ...; link.publish("cmd.wrench", period, out);
//   }
//   // 运行结束：next_period 返回 false，原因在 link.bye()
//
// 多参与者运行（ADR-0143，1.3 起）：Options 另有 identity（control | observer | director）、participants（要绑的参与者标识）。
//   options.points = {"control-runtime-v1"}; options.participants = {"auv-1", "auv-2"};
//   linkfw::client::Client link(options);                    // link.participants()：绑到的参与者（标识、帧头的实例号、控制周期）
//   linkfw::client::Message m;
//   while (link.receive(&m)) { ...; link.publish("control.output", m.period, out, m.instance); }   // m.instance、m.participant 说明是哪个参与者的
// - identity、participants 都不写时取环境变量 OCEANSIM_LINK_PARTICIPANTS（逗号分隔）：老程序不改代码也能选参与者。都没有时握手和以前逐字节相同。
// - 新字段按 linkfw_participants.proto 的号（11、12）写在握手里，只要 linkfw.pb.h，不用另生成文件。旧平台（ADR-0143 以前）不认这两个号，
//   当没写：只绑一个参与者时就是退回老握手（legacy() 为 true）；绑几个参与者、导调在旧平台上表达不了，断开并抛 Rejected。
// - 导调：identity = "director"，token 填导调令牌；指令发在世界一层（kWorldInstance）的 director.command 上（消息类型 oceansim_world.proto）。
// - 用了新字段时自动发心跳（heartbeat_seconds，缺省 2 s 没收到报文发一次 ping），导调暂停很久、等别的程序时连接不会因 10 s 没报文被断开。
//
// 世界改变请求与艇间消息（ADR-0145，1.4 起）：Options::world_requests = true 加绑接入点 world-requests、声明 world-requests.v1
// （运行配置里这个参与者的 externalControl.requests 要列出用到的作用类型，如 ["message.send"]）。
//   link.send_message("modem-1", "hello", {"auv-2"}, m.period, m.instance);   // 先交请求（随这一周期的 control.output 一起收下）
//   link.publish("control.output", m.period, out, m.instance);               // 再交输出
//   if (m.channel == "message.receive") for (const auto& r : linkfw::client::received_messages(m)) { r.from; r.payload; }
//   if (m.channel == "world.result") linkfw::client::payload_json(m);         // {"schemaVersion":1,"participant",…,"results":[{"seq","type","result","reason"?}]}
// world.request、world.result、message.receive 的消息（oceansim_actions.proto）只有 schema_version（1）和 payload_json（2）两项，本头文件直接按号编解，
// 不用另生成文件。
//
// 大画面（ADR-0151 2.3，S01，1.5 起）：快照里有 fidelity: L2 的出画面设备时，平台加载带 sensor.frames 的配置；大于 16 KiB 的画面在元数据里只有
// "blob":{"bytes","sha256","index"}，字节在 sensor.frames 上（消息 oceansim_frames.proto 的 FrameBlobs），先于引用它的报文到达。
// 本客户端收到 sensor.frames 时自动收进 link.frames()（按 SHA-256 存、拼好分段、核对摘要），报文照旧交给你；FrameBlobs 按号直接解，不用另生成文件。
//   std::string bytes; if (link.frames().frame_bytes(frame_json, &bytes)) ...   // frame_json 是元数据的一项（带 dataBase64 的小画面也能用）
//
// 帧：24 字节帧头（小端）+ 载荷，见契约第 1 节。
#pragma once
#include "linkfw.pb.h"

#include <google/protobuf/unknown_field_set.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace linkfw::client {

inline constexpr const char* kSdkVersion = "1.5";                       // 本客户端的版本（1.2：#1803b 起自动声明 observation-source.v1、报版本；1.3：多参与者运行，ADR-0143；
                                                                         // 1.4：世界改变请求与艇间消息，ADR-0145；1.5：大画面 sensor.frames 自动收进 frames()，ADR-0151 S01）
inline constexpr const char* kFramesChannel = "sensor.frames";          // 大画面的字节（ADR-0151 2.3）
inline constexpr const char* kRequestsPoint = "world-requests";         // 世界改变请求的接入点（ADR-0145 2.6）
inline constexpr const char* kWorldRequests = "world-requests.v1";      // 认得请求、结果和消息的格式；绑 world-requests 时自动声明
inline constexpr const char* kObservationSource = "observation-source.v1"; // 认得正式运行的测量格式（ADR-0131）
inline constexpr const char* kControlPoint = "control-runtime-v1";
inline constexpr const char* kParticipantsEnv = "OCEANSIM_LINK_PARTICIPANTS"; // 程序自己不写 identity、participants 时从这里取要绑的参与者
inline constexpr std::uint16_t kWorldInstance = 65535;                  // 世界一层（全局观察、导调）的实例号

class Error : public std::runtime_error { public: using std::runtime_error::runtime_error; };

namespace detail {
// SHA-256（小写十六进制）：核对 sensor.frames 收到的画面
inline std::string sha256_hex(const std::string& bytes) {
    static constexpr std::uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    auto rotr = [](std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); };
    std::string m = bytes;
    const std::uint64_t bits = static_cast<std::uint64_t>(bytes.size()) * 8;
    m += static_cast<char>(0x80);
    while (m.size() % 64 != 56) m += '\0';
    for (int i = 7; i >= 0; --i) m += static_cast<char>((bits >> (8 * i)) & 0xff);
    for (std::size_t at = 0; at < m.size(); at += 64) {
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            const auto* p = reinterpret_cast<const unsigned char*>(m.data() + at + 4 * i);
            w[i] = (std::uint32_t(p[0]) << 24) | (std::uint32_t(p[1]) << 16) | (std::uint32_t(p[2]) << 8) | p[3];
        }
        for (int i = 16; i < 64; ++i) w[i] = w[i - 16] + (rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3)) + w[i - 7] + (rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10));
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t t1 = hh + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const std::uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    static constexpr char hex[] = "0123456789abcdef";
    std::string out;
    for (std::uint32_t v : h) for (int s = 28; s >= 0; s -= 4) out += hex[(v >> s) & 15];
    return out;
}
inline bool varint(const std::string& p, std::size_t& at, std::uint64_t* value) {
    *value = 0;
    for (int shift = 0; at < p.size() && shift < 64; shift += 7) {
        const unsigned char b = static_cast<unsigned char>(p[at++]);
        *value |= static_cast<std::uint64_t>(b & 0x7f) << shift;
        if (!(b & 0x80)) return true;
    }
    return false;
}
inline std::string unbase64(const std::string& text);
}  // namespace detail

// sensor.frames 收到的画面字节（ADR-0151 2.3）：按 SHA-256 存整幅；分段来的收齐再拼；拼好的核对摘要，对不上的丢掉（mismatched 加一）。
// 只留最近的：字节合计超过 limit_bytes 时先放掉最早的。
class FrameStore {
public:
    std::size_t limit_bytes = 512u << 20, bytes = 0;
    std::uint64_t received = 0, mismatched = 0;
    // 一条 sensor.frames 的载荷（FrameBlobs 的二进制：1 step，2 blobs{1 device, 2 frame, 3 sha256, 4 data, 5 offset, 6 bytes, 7 index}）
    void feed(const std::string& payload) {
        std::size_t at = 0;
        while (at < payload.size()) {
            const unsigned char tag = static_cast<unsigned char>(payload[at++]);
            std::uint64_t value = 0;
            if ((tag & 7) == 0) { if (!detail::varint(payload, at, &value)) return; continue; }
            if ((tag & 7) != 2 || !detail::varint(payload, at, &value) || at + value > payload.size()) return;
            if (tag == 0x12) blob(payload.substr(at, static_cast<std::size_t>(value)));
            at += static_cast<std::size_t>(value);
        }
    }
    // 整幅字节；没收到（或已放掉）时返回 nullptr
    const std::string* get(const std::string& sha256) const { const auto found = done_.find(sha256); return found == done_.end() ? nullptr : &found->second; }
    // 元数据一项（JSON 文本）的整幅字节：带 dataBase64 的直接解开，带 blob 的按 sha256 取；没收到返回 false
    bool frame_bytes(const std::string& frame_json, std::string* out) const {
        const auto data = frame_json.find("\"dataBase64\":\"");
        if (data != std::string::npos) { const auto end = frame_json.find('"', data + 14); *out = detail::unbase64(frame_json.substr(data + 14, end - data - 14)); return true; }
        const auto blob = frame_json.find("\"blob\":{");
        const auto sha = blob == std::string::npos ? blob : frame_json.find("\"sha256\":\"", blob);
        if (sha == std::string::npos) return false;
        const auto* found = get(frame_json.substr(sha + 10, 64));
        if (!found) return false;
        *out = *found;
        return true;
    }
    // 同上，字节放进 std::vector<std::uint8_t>（ADR-0151 2.3 的写法）
    bool frame_bytes(const std::string& frame_json, std::vector<std::uint8_t>* out) const {
        std::string raw;
        if (!frame_bytes(frame_json, &raw)) return false;
        out->assign(raw.begin(), raw.end());
        return true;
    }

private:
    void blob(const std::string& p) {
        std::string sha, data; std::uint64_t offset = 0, total = 0;
        std::size_t at = 0;
        while (at < p.size()) {
            const unsigned char tag = static_cast<unsigned char>(p[at++]);
            std::uint64_t value = 0;
            if ((tag & 7) == 0) {
                if (!detail::varint(p, at, &value)) return;
                if (tag == 0x28) offset = value; else if (tag == 0x30) total = value;
                continue;
            }
            if ((tag & 7) != 2 || !detail::varint(p, at, &value) || at + value > p.size()) return;
            if (tag == 0x1a) sha = p.substr(at, static_cast<std::size_t>(value));
            else if (tag == 0x22) data = p.substr(at, static_cast<std::size_t>(value));
            at += static_cast<std::size_t>(value);
        }
        if (sha.size() != 64 || done_.count(sha)) return;
        if (!total) total = data.size();
        std::string whole;
        if (offset == 0 && data.size() == total) whole = std::move(data);
        else {
            auto& pieces = parts_[sha];
            pieces[offset] = std::move(data);
            std::uint64_t have = 0; for (const auto& [o, piece] : pieces) have += piece.size();
            if (have < total) return;
            for (const auto& [o, piece] : pieces) { if (o != whole.size()) break; whole += piece; }
            parts_.erase(sha);
        }
        if (whole.size() != total || detail::sha256_hex(whole) != sha) { ++mismatched; return; }
        bytes += whole.size(); ++received;
        order_.push_back(sha);
        done_.emplace(sha, std::move(whole));
        while (order_.size() > 1 && bytes > limit_bytes) { bytes -= done_[order_.front()].size(); done_.erase(order_.front()); order_.pop_front(); }
    }
    std::map<std::string, std::string> done_;
    std::map<std::string, std::map<std::uint64_t, std::string>> parts_;
    std::deque<std::string> order_;
};
class Rejected : public Error {
public:
    Rejected(std::string reason, std::string detail, const std::string& hint = {})
        : Error(reason + (detail.empty() ? "" : "：" + detail) + hint), reason(std::move(reason)), detail(std::move(detail)) {}
    std::string reason, detail;
};

// 欢迎报文里绑到的一个参与者（linkfw_participants.proto 的 ParticipantGrant）
struct Participant {
    std::string id;
    std::uint16_t instance = 0;                 // 帧头的实例号（参与者在列表里的位置）
    std::uint32_t control_period_steps = 1;     // 每几步交一次指令：只在这些步收到 control.input
};

struct Options {
    std::string name, version, language = "c++", host = "127.0.0.1";
    unsigned short port = 6100;
    std::vector<std::string> points;            // 空 = 只读订阅
    std::vector<std::string> subscribes;        // 空 = 接入点提供的全部
    std::uint32_t instance = 0;
    std::string token;                          // 跨机接入（L4-3）：平台设了令牌时，从别的机器接入要带上
    std::vector<std::string> capabilities;      // 愿意接收的可选格式（ADR-0130），如 "sensor-samples.v2"：外控输入的传感器样本带索引，读法见 sensor_samples.hpp；
                                                // "sensor-samples.v3"（ADR-0136）：样本另带秒时间和失效种类
    // 多参与者运行（ADR-0143）
    std::string identity;                       // control | observer | director；空 = 老规则（有接入点是控制，没有是观察）
    std::vector<std::string> participants;      // 要绑的参与者标识；identity、participants 都空时取环境变量 OCEANSIM_LINK_PARTICIPANTS
    double heartbeat_seconds = -1;              // 等报文时这么久没收到就发一次 ping：< 0 = 用了新字段时 2 s，否则不发（和以前一样）；0 = 不发
    bool world_requests = false;                // ADR-0145：加绑 world-requests（交 world.request，收 world.result、message.receive），声明 world-requests.v1
};

// 一条世界改变请求：作用类型、参数（JSON 对象的原文）、序号（< 0 = 自动编，同一条连接递增）
struct Request {
    std::string type, request_json;
    long long seq = -1;
};

// message.receive 里的一条消息
struct ReceivedMessage {
    std::string from, device;
    std::uint64_t seq = 0, sent_step = 0, step = 0;
    std::string payload;                        // 解开的字节
};

struct Message {
    std::string channel;
    std::uint32_t period = 0;
    std::string payload;                        // 二进制编码
    std::uint16_t instance = 0;                 // 帧头的实例号
    std::string participant;                    // 它属于哪个参与者（世界一层、老握手为空）
    template <class T> bool as(T* out) const { return out->ParseFromString(payload); }
};
using Batch = std::map<std::string, Message>;

class Client {
public:
    explicit Client(const Options& options) : options_instance_(options.instance), instance_(static_cast<std::uint16_t>(options.instance)) {
#if defined(_WIN32)
        WSADATA wsa; if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) throw Error("WSAStartup 失败");
#endif
        socket_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (socket_ == invalid()) throw Error("建不了套接字");
        sockaddr_in address{}; address.sin_family = AF_INET; address.sin_port = htons(options.port);
        if (inet_pton(AF_INET, options.host.c_str(), &address.sin_addr) != 1) { close_socket(); throw Error("地址无效：" + options.host); }
        if (::connect(socket_, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0) { close_socket(); throw Error("连不上平台 " + options.host + ":" + std::to_string(options.port) + "（先启动仿真）"); }
        int on = 1; setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&on), sizeof on);
        std::string identity = options.identity;
        std::vector<std::string> wanted = options.participants;
        bool from_env = false;
        if (identity.empty() && wanted.empty()) { wanted = environment_participants(); from_env = !wanted.empty(); }
        declared_ = !identity.empty() || !wanted.empty();
        v1::Control hello;
        auto* h = hello.mutable_hello();
        // 没给版本时报本客户端的版本；接外部控制接入点时加上 observation-source.v1（#1803b：平台据此判断外部程序是不是旧版本）
        h->set_protocol(1); h->set_name(options.name); h->set_version(options.version.empty() ? std::string("linkfw-cpp ") + kSdkVersion : options.version);
        h->set_language(options.language); h->set_instance(options.instance); h->set_token(options.token);
        std::vector<std::string> points = options.points;
        bool requests_point = false;
        for (const auto& p : points) requests_point = requests_point || p == kRequestsPoint;
        if (options.world_requests && !requests_point) { points.push_back(kRequestsPoint); requests_point = true; }
        for (const auto& p : points) h->add_points(p);
        for (const auto& s : options.subscribes) h->add_subscribes(s);
        for (const auto& c : options.capabilities) h->add_capabilities(c);
        bool control_point = false, declared = false, requests_declared = false;
        for (const auto& p : points) control_point = control_point || p == kControlPoint;
        for (const auto& c : options.capabilities) { declared = declared || c == kObservationSource; requests_declared = requests_declared || c == kWorldRequests; }
        if (control_point && !declared) h->add_capabilities(kObservationSource);
        if (requests_point && !requests_declared) h->add_capabilities(kWorldRequests);   // ADR-0145
        // ADR-0143：identity（11）、participants（12）按 linkfw_participants.proto 的号写在已知字段之后；不写时握手和以前逐字节相同
        auto* extra = h->GetReflection()->MutableUnknownFields(h);
        if (!identity.empty()) extra->AddLengthDelimited(11, identity);
        for (const auto& p : wanted) extra->AddLengthDelimited(12, p);
        send_frame(1, 0, hello.SerializeAsString(), instance_);
        for (;;) {
            std::uint16_t channel, instance; std::uint32_t period; std::string payload;
            if (!read_frame(&channel, &instance, &period, &payload)) { close_socket(); throw Error("握手时连接断开"); }
            if (channel != 1) continue;
            v1::Control answer;
            if (!answer.ParseFromString(payload)) continue;
            if (answer.has_reject()) {
                close_socket();
                const bool hint = from_env && answer.reject().reason().rfind("participant-", 0) == 0;
                const bool requests_hint = answer.reject().reason() == "point-unavailable" && answer.reject().detail().rfind(kRequestsPoint, 0) == 0;
                throw Rejected(answer.reject().reason(), answer.reject().detail(), hint ? std::string("（要绑的参与者取自环境变量 ") + kParticipantsEnv + "）"
                    : requests_hint ? std::string("（world-requests 只给运行配置里 externalControl.requests 列了作用类型的参与者开放，例如 \"externalControl\":{\"requests\":[\"message.send\"]}）")
                    : std::string());
            }
            if (answer.has_welcome()) { welcome_ = answer.welcome(); break; }
        }
        for (const auto& c : welcome_.channels()) { ids_[c.name()] = static_cast<std::uint16_t>(c.id()); names_[static_cast<std::uint16_t>(c.id())] = c.name(); }
        granted_participants(identity, wanted);
        heartbeat_ = options.heartbeat_seconds < 0 ? (declared_ ? 2.0 : 0.0) : options.heartbeat_seconds;
    }
    ~Client() { close(); }
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    const v1::Welcome& welcome() const { return welcome_; }
    const std::string& bye() const { return bye_; }
    bool granted(const std::string& channel) const { return ids_.count(channel) != 0; }
    // 多参与者运行（ADR-0143）：绑到的参与者；写了新字段而平台是旧版本、退回了老握手时 legacy() 为 true（participants() 为空）
    const std::vector<Participant>& participants() const { return participants_; }
    bool legacy() const { return legacy_; }
    // 绑到的参与者的实例号（publish 用）；没绑这个参与者时抛 Error
    std::uint16_t instance_of(const std::string& participant) const {
        for (const auto& p : participants_) if (p.id == participant) return p.instance;
        if (legacy_ && participant == legacy_id_) return instance_;
        throw Error("这条连接没有绑参与者“" + participant + "”");
    }

    // 收一条数据报文；运行结束或断开时返回 false（原因在 bye()）
    bool receive(Message* out) {
        while (socket_ != invalid()) {
            std::uint16_t channel, instance; std::uint32_t period; std::string payload;
            if ((heartbeat_ > 0 && !await_frame()) || !read_frame(&channel, &instance, &period, &payload)) { close_socket(); if (bye_.empty()) bye_ = "connection-lost"; return false; }
            if (channel == 1) {
                v1::Control message;
                if (message.ParseFromString(payload) && message.has_bye()) { bye_ = message.bye().reason(); close_socket(); return false; }
                continue;                                     // status、pong 不打扰使用者
            }
            auto name = names_.find(channel);
            if (name == names_.end()) continue;
            if (name->second == kFramesChannel) frames_.feed(payload);      // 1.5：先收进 frames()，报文照旧交出
            out->channel = name->second; out->period = period; out->payload = std::move(payload); out->instance = instance; out->participant.clear();
            for (const auto& p : participants_) if (p.instance == instance) out->participant = p.id;
            return true;
        }
        return false;
    }
    // 收到一个周期为止（平台每个周期最后发 host.clock）
    bool next_period(std::uint32_t* period, Batch* data) {
        data->clear();
        Message m;
        while (receive(&m)) {
            if (m.channel == "host.clock") { *period = m.period; return true; }
            (*data)[m.channel] = std::move(m);
        }
        return false;
    }
    // 交回一条输出；进闭环的输出带上它所依据的周期号。绑了几个参与者时用带实例号的那个（instance_of(标识) 或收到的 Message::instance）
    void publish(const std::string& channel, std::uint32_t period, const google::protobuf::Message& body) {
        if (several_) throw Error("这条连接绑了几个参与者：publish 要写实例号（instance_of(参与者标识)，或收到的报文的 instance）");
        publish(channel, period, body, instance_);
    }
    void publish(const std::string& channel, std::uint32_t period, const google::protobuf::Message& body, std::uint16_t instance) {
        auto id = ids_.find(channel);
        if (id == ids_.end()) throw Error("没有被授予这个通道：" + channel);
        send_frame(id->second, period, body.SerializeAsString(), instance);
    }
    // ADR-0145：交一批世界改变请求（world.request）。返回各条的序号；结果在 world.result 里按序号对得上。要在这一周期的 control.output 之前发。
    std::vector<std::uint64_t> world_request(const std::vector<Request>& items, std::uint32_t period, std::uint16_t instance) {
        auto id = ids_.find("world.request");
        if (id == ids_.end()) throw Error("没有被授予 world.request：连接时写 Options::world_requests = true，运行配置里写 externalControl.requests");
        std::string text = "{\"schemaVersion\":1,\"requests\":[";
        std::vector<std::uint64_t> seqs;
        for (std::size_t k = 0; k < items.size(); ++k) {
            const std::uint64_t seq = items[k].seq >= 0 ? static_cast<std::uint64_t>(items[k].seq) : ++request_seq_;
            text += std::string(k ? "," : "") + "{\"seq\":" + std::to_string(seq) + ",\"type\":" + quote(items[k].type) + ",\"request\":" + items[k].request_json + "}";
            seqs.push_back(seq);
        }
        send_frame(id->second, period, wrapped(text + "]}"), instance);
        return seqs;
    }
    std::vector<std::uint64_t> world_request(const std::vector<Request>& items, std::uint32_t period) {
        if (several_) throw Error("这条连接绑了几个参与者：world_request 要写实例号");
        return world_request(items, period, instance_);
    }
    // 经声通信机 device 发一条消息（作用类型 message.send）：to 空 = 广播。返回序号
    std::uint64_t send_message(const std::string& device, const std::string& data, const std::vector<std::string>& to, std::uint32_t period, std::uint16_t instance) {
        std::string request = "{\"device\":" + quote(device);
        if (!to.empty()) {
            request += ",\"to\":[";
            for (std::size_t k = 0; k < to.size(); ++k) request += std::string(k ? "," : "") + quote(to[k]);
            request += ']';
        }
        request += ",\"payloadBase64\":\"" + base64(data) + "\"}";
        return world_request({Request{"message.send", request}}, period, instance).front();
    }
    std::uint64_t send_message(const std::string& device, const std::string& data, const std::vector<std::string>& to, std::uint32_t period) {
        if (several_) throw Error("这条连接绑了几个参与者：send_message 要写实例号");
        return send_message(device, data, to, period, instance_);
    }
    void ping(std::uint32_t nonce = 1) {
        v1::Control ping; ping.mutable_ping()->set_nonce(nonce);
        send_frame(1, 0, ping.SerializeAsString(), instance_);
    }
    void close() {
        if (socket_ == invalid()) return;
        v1::Control bye; bye.mutable_bye()->set_reason("done");
        try { send_frame(1, 0, bye.SerializeAsString(), instance_); } catch (const Error&) {}
        close_socket();
    }

private:
#if defined(_WIN32)
    using Socket = SOCKET;
    static Socket invalid() { return INVALID_SOCKET; }
#else
    using Socket = int;
    static Socket invalid() { return -1; }
#endif
    void close_socket() {
        if (socket_ == invalid()) return;
#if defined(_WIN32)
        closesocket(socket_); WSACleanup();
#else
        ::close(socket_);
#endif
        socket_ = invalid();
    }
    static std::vector<std::string> environment_participants() {
        std::string text;
#if defined(_WIN32)
        char* value = nullptr; std::size_t size = 0;
        if (_dupenv_s(&value, &size, kParticipantsEnv) == 0 && value) { text = value; std::free(value); }
#else
        if (const char* value = std::getenv(kParticipantsEnv)) text = value;
#endif
        std::vector<std::string> list;                       // 逗号分隔，去掉两端空白，空项不算
        std::string item;
        for (std::size_t i = 0; i <= text.size(); ++i) {
            if (i < text.size() && text[i] != ',') { item += text[i]; continue; }
            const auto first = item.find_first_not_of(" \t"), last = item.find_last_not_of(" \t");
            if (first != std::string::npos) list.push_back(item.substr(first, last - first + 1));
            item.clear();
        }
        return list;
    }
    // 欢迎报文的 participants（12）：v1::Welcome 不认它，留在未知字段里，按 ParticipantGrant 的号读出来
    void granted_participants(const std::string& identity, const std::vector<std::string>& wanted) {
        const auto& extra = welcome_.GetReflection()->GetUnknownFields(welcome_);
        for (int i = 0; i < extra.field_count(); ++i) {
            const auto& field = extra.field(i);
            google::protobuf::UnknownFieldSet entry;
            if (field.number() != 12 || field.type() != google::protobuf::UnknownField::TYPE_LENGTH_DELIMITED || !entry.ParseFromString(field.length_delimited())) continue;
            Participant p;
            for (int j = 0; j < entry.field_count(); ++j) {
                const auto& item = entry.field(j);
                if (item.number() == 1 && item.type() == google::protobuf::UnknownField::TYPE_LENGTH_DELIMITED) p.id = item.length_delimited();
                else if (item.number() == 2 && item.type() == google::protobuf::UnknownField::TYPE_VARINT) p.instance = static_cast<std::uint16_t>(item.varint());
                else if (item.number() == 3 && item.type() == google::protobuf::UnknownField::TYPE_VARINT) p.control_period_steps = static_cast<std::uint32_t>(item.varint());
            }
            participants_.push_back(p);
        }
        instance_ = static_cast<std::uint16_t>(welcome_.instance());
        if (!declared_) { instance_ = static_cast<std::uint16_t>(options_instance_); return; }
        // 旧平台（ADR-0143 以前）不认 11、12 号，当没写：只绑一个参与者就是老握手；几个参与者、导调表达不了
        const bool old = (!wanted.empty() && participants_.empty()) || (identity == "director" && !granted("director.command"));
        if (old) {
            if (identity == "director" || wanted.size() > 1) {
                close();
                throw Rejected("expected-hello", "这个平台不认多参与者运行的握手（identity、participants，ADR-0143 以前的版本）。"
                                                 "导调、一条连接绑几个参与者要新版平台；只接一个潜航器时去掉这几项。");
            }
            legacy_ = true; legacy_id_ = wanted.empty() ? std::string() : wanted.front();
            return;
        }
        several_ = participants_.size() > 1;
    }
    bool await_frame() {                                      // 心跳：每 heartbeat_ 秒没收到报文且没发过东西就发一次 ping（平台回 pong）
        for (;;) {
            fd_set read; FD_ZERO(&read); FD_SET(socket_, &read);
            timeval wait{}; wait.tv_sec = static_cast<long>(heartbeat_); wait.tv_usec = static_cast<long>((heartbeat_ - static_cast<double>(wait.tv_sec)) * 1e6);
#if defined(_WIN32)
            const int ready = ::select(0, &read, nullptr, nullptr, &wait);
#else
            const int ready = ::select(socket_ + 1, &read, nullptr, nullptr, &wait);
#endif
            if (ready > 0) return true;
            if (ready < 0) return false;
            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - sent_).count() >= heartbeat_) {
                try { ping(); } catch (const Error&) { return false; }
            }
        }
    }
    // {schema_version = 1, payload_json = text}（oceansim_actions.proto 的号 1、2）
    static std::string wrapped(const std::string& text) {
        std::string out = "\x08\x01\x12";
        for (std::size_t n = text.size();; n >>= 7) { if (n < 0x80) { out += static_cast<char>(n); break; } out += static_cast<char>((n & 0x7f) | 0x80); }
        return out + text;
    }
    static std::string base64(const std::string& data) {
        static const char* symbols = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        std::string out;
        for (std::size_t i = 0; i < data.size(); i += 3) {
            std::uint32_t v = static_cast<unsigned char>(data[i]) << 16;
            if (i + 1 < data.size()) v |= static_cast<unsigned char>(data[i + 1]) << 8;
            if (i + 2 < data.size()) v |= static_cast<unsigned char>(data[i + 2]);
            out += symbols[(v >> 18) & 63]; out += symbols[(v >> 12) & 63];
            out += i + 1 < data.size() ? symbols[(v >> 6) & 63] : '=';
            out += i + 2 < data.size() ? symbols[v & 63] : '=';
        }
        return out;
    }
    static std::string quote(const std::string& text) {
        std::string out = "\"";
        for (const char c : text) {
            if (c == '"' || c == '\\') { out += '\\'; out += c; }
            else if (static_cast<unsigned char>(c) < 0x20) { char buffer[8]; std::snprintf(buffer, sizeof buffer, "\\u%04x", c); out += buffer; }
            else out += c;
        }
        return out + "\"";
    }
    static void put16(char* p, std::uint16_t v) { p[0] = static_cast<char>(v & 0xff); p[1] = static_cast<char>(v >> 8); }
    static void put32(char* p, std::uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = static_cast<char>((v >> (8 * i)) & 0xff); }
    static std::uint32_t get(const char* p, int bytes) { std::uint32_t v = 0; for (int i = 0; i < bytes; ++i) v |= static_cast<std::uint32_t>(static_cast<unsigned char>(p[i])) << (8 * i); return v; }
    void send_frame(std::uint16_t channel, std::uint32_t period, const std::string& payload, std::uint16_t instance) {
        std::string frame(24, '\0');
        std::memcpy(&frame[0], "LKFW", 4); frame[4] = 1; frame[5] = 0;          // 版本 1，二进制编码
        put16(&frame[6], channel); put16(&frame[8], instance); put16(&frame[10], 0);
        put32(&frame[12], period); put32(&frame[16], static_cast<std::uint32_t>(payload.size())); put16(&frame[20], 0); put16(&frame[22], 1);
        frame += payload;
        std::size_t at = 0;
        while (at < frame.size()) {
            const int n = ::send(socket_, frame.data() + at, static_cast<int>(frame.size() - at), 0);
            if (n <= 0) throw Error("发送失败");
            at += static_cast<std::size_t>(n);
        }
        sent_ = std::chrono::steady_clock::now();
    }
    bool read_exact(char* out, std::size_t size) {
        std::size_t at = 0;
        while (at < size) {
            const int n = ::recv(socket_, out + at, static_cast<int>(size - at), 0);
            if (n <= 0) return false;
            at += static_cast<std::size_t>(n);
        }
        return true;
    }
    bool read_frame(std::uint16_t* channel, std::uint16_t* instance, std::uint32_t* period, std::string* payload) {
        char head[24];
        if (!read_exact(head, sizeof head) || std::memcmp(head, "LKFW", 4) != 0) return false;
        *channel = static_cast<std::uint16_t>(get(head + 6, 2)); *instance = static_cast<std::uint16_t>(get(head + 8, 2)); *period = get(head + 12, 4);
        const std::uint32_t length = get(head + 16, 4);
        if (length > (4u << 20)) return false;
        payload->assign(length, '\0');
        return length == 0 || read_exact(&(*payload)[0], length);
    }

    Socket socket_ = invalid();
    std::uint32_t options_instance_ = 0;        // 握手里写的实例号（老握手的帧头照旧用它）
    std::uint16_t instance_ = 0;                // 缺省发在这个实例号上
    bool declared_ = false, legacy_ = false, several_ = false;
    std::string legacy_id_;
    std::vector<Participant> participants_;
    double heartbeat_ = 0;
    std::chrono::steady_clock::time_point sent_ = std::chrono::steady_clock::now();
    v1::Welcome welcome_;
    std::string bye_;
    std::map<std::string, std::uint16_t> ids_;
    std::map<std::uint16_t, std::string> names_;
    std::uint64_t request_seq_ = 0;
    FrameStore frames_;

public:
    FrameStore& frames() { return frames_; }                              // 1.5：sensor.frames 收到的画面字节（ADR-0151 2.3）
};

// world.result、message.receive 的内容（payload_json 的原文）：按号 1、2 解开；解不开时为空
inline std::string payload_json(const Message& m) {
    const std::string& p = m.payload;
    std::size_t at = 0;
    while (at < p.size()) {
        const unsigned char tag = static_cast<unsigned char>(p[at++]);
        if (tag == 0x08) { while (at < p.size() && (static_cast<unsigned char>(p[at++]) & 0x80)) {} continue; }
        if ((tag & 7) != 2) return {};
        std::size_t length = 0;
        for (int shift = 0; at < p.size(); shift += 7) {
            const unsigned char b = static_cast<unsigned char>(p[at++]);
            length |= static_cast<std::size_t>(b & 0x7f) << shift;
            if (!(b & 0x80)) break;
        }
        if (at + length > p.size()) return {};
        if (tag == 0x12) return p.substr(at, length);
        at += length;
    }
    return {};
}

namespace detail {
// 平台写的 message.receive 里一条消息（一个不含嵌套的对象）中 key 的值：字符串去掉引号，数照原样
inline std::string member(const std::string& object, const std::string& key) {
    const auto at = object.find("\"" + key + "\":");
    if (at == std::string::npos) return {};
    std::size_t from = at + key.size() + 3;
    if (from < object.size() && object[from] == '"') { const auto to = object.find('"', from + 1); return object.substr(from + 1, to - from - 1); }
    std::size_t to = from;
    while (to < object.size() && object[to] != ',' && object[to] != '}') ++to;
    return object.substr(from, to - from);
}
inline std::string unbase64(const std::string& text) {
    std::string out;
    std::uint32_t v = 0; int bits = 0;
    for (const char c : text) {
        int d = c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52 : c == '+' ? 62 : c == '/' ? 63 : -1;
        if (d < 0) continue;
        v = (v << 6) | static_cast<std::uint32_t>(d); bits += 6;
        if (bits >= 8) { bits -= 8; out += static_cast<char>((v >> bits) & 0xff); }
    }
    return out;
}
}  // namespace detail

// message.receive 里送到的消息（按平台给的先后）
inline std::vector<ReceivedMessage> received_messages(const Message& m) {
    const std::string text = payload_json(m);
    std::vector<ReceivedMessage> out;
    const std::string step = detail::member(text.substr(0, text.find("\"messages\"")), "step");
    std::size_t at = text.find("\"messages\":[");
    while (at != std::string::npos) {
        const auto open = text.find('{', at + 1), close = open == std::string::npos ? open : text.find('}', open);
        if (open == std::string::npos || close == std::string::npos) break;
        const std::string object = text.substr(open, close - open + 1);
        ReceivedMessage r;
        r.from = detail::member(object, "from"); r.device = detail::member(object, "device");
        r.seq = std::strtoull(detail::member(object, "seq").c_str(), nullptr, 10);
        r.sent_step = std::strtoull(detail::member(object, "sentStep").c_str(), nullptr, 10);
        r.step = std::strtoull(step.c_str(), nullptr, 10);
        r.payload = detail::unbase64(detail::member(object, "payloadBase64"));
        out.push_back(std::move(r));
        at = close;
    }
    return out;
}

}  // namespace linkfw::client

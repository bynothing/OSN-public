// C++ 客户端 linkfw_client.hpp 的离线自测：同一进程里起一个假平台（本机回环 TCP），按协议收发二进制帧，核对客户端的行为。
// 不需要真实平台。用法：linkfw_client_loopback_test <handshake|control_cycle|participants|rejected|legacy>
#include "linkfw_client.hpp"
#include "linkfw_participants.pb.h"
#include "oceansim_link.pb.h"

#include <atomic>
#include <cstdio>
#include <functional>
#include <iostream>
#include <string>
#include <thread>

namespace {

namespace lv1 = linkfw::v1;
namespace pv1 = linkfw::participants::v1;
namespace ov1 = oceansim::link::v1;

constexpr std::uint16_t kInput = 40, kOutput = 41;

#if defined(_WIN32)
using Socket = SOCKET;
const Socket kInvalid = INVALID_SOCKET;
void close_socket(Socket s) { closesocket(s); }
#else
using Socket = int;
const Socket kInvalid = -1;
void close_socket(Socket s) { ::close(s); }
#endif

int failures = 0;
void expect(bool ok, const std::string& what) {
    if (!ok) { ++failures; std::cerr << "FAIL: " << what << std::endl; }
}

struct Frame { std::uint16_t channel = 0, instance = 0; std::uint32_t period = 0; std::string payload; };

// 假平台：只接一条连接，帧格式与契约第 1 节相同（24 字节小端帧头 + 载荷，二进制编码）
class FakeHost {
public:
    FakeHost() {
#if defined(_WIN32)
        WSADATA wsa; WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
        listener_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        sockaddr_in address{}; address.sin_family = AF_INET; address.sin_port = 0;
        inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
        ::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof address);
        ::listen(listener_, 1);
        socklen_t size = sizeof address;
        getsockname(listener_, reinterpret_cast<sockaddr*>(&address), &size);
        port = ntohs(address.sin_port);
    }
    ~FakeHost() {
        if (worker_.joinable()) worker_.join();
        if (peer_ != kInvalid) close_socket(peer_);
        close_socket(listener_);
#if defined(_WIN32)
        WSACleanup();
#endif
    }
    // 在后台线程里接受连接并按 script 应答
    void run(std::function<void(FakeHost&)> script) {
        worker_ = std::thread([this, script] {
            peer_ = ::accept(listener_, nullptr, nullptr);
            if (peer_ == kInvalid) { expect(false, "accept"); return; }
            script(*this);
        });
    }
    void join() { if (worker_.joinable()) worker_.join(); }

    bool read(Frame* frame) {
        char head[24];
        if (!exact(head, sizeof head) || std::string(head, 4) != "LKFW") return false;
        expect(head[4] == 1, "帧头版本为 1");
        expect(head[5] == 0, "C++ 客户端用二进制编码");
        frame->channel = static_cast<std::uint16_t>(get(head + 6, 2));
        frame->instance = static_cast<std::uint16_t>(get(head + 8, 2));
        frame->period = get(head + 12, 4);
        frame->payload.assign(get(head + 16, 4), '\0');
        return frame->payload.empty() || exact(&frame->payload[0], frame->payload.size());
    }
    void send(std::uint16_t channel, std::uint32_t period, const std::string& payload, std::uint16_t instance = 0) {
        std::string frame(24, '\0');
        frame.replace(0, 4, "LKFW"); frame[4] = 1; frame[5] = 0;
        put(&frame[6], channel, 2); put(&frame[8], instance, 2); put(&frame[12], period, 4);
        put(&frame[16], static_cast<std::uint32_t>(payload.size()), 4); put(&frame[22], 1, 2);
        frame += payload;
        ::send(peer_, frame.data(), static_cast<int>(frame.size()), 0);
    }
    void send(std::uint16_t channel, std::uint32_t period, const google::protobuf::Message& body, std::uint16_t instance = 0) {
        send(channel, period, body.SerializeAsString(), instance);
    }
    // 读握手：参与者字段（11、12）用 linkfw_participants.proto 的 Hello 读
    pv1::Hello hello() {
        Frame frame;
        expect(read(&frame) && frame.channel == 1, "第一帧是控制通道上的握手");
        lv1::Control control; control.ParseFromString(frame.payload);
        expect(control.has_hello(), "握手报文是 hello");
        pv1::Hello full; full.ParseFromString(control.hello().SerializeAsString());
        return full;
    }
    static lv1::Welcome welcome() {
        lv1::Welcome w;
        w.set_session("s-1"); w.set_protocol(1); w.set_step_seconds(0.01); w.set_pacing("synchronous"); w.set_run("run-1");
        w.set_application("oceansim"); w.add_points(linkfw::client::kControlPoint);
        auto* in = w.add_channels(); in->set_name("control.input"); in->set_id(kInput);
        auto* out = w.add_channels(); out->set_name("control.output"); out->set_id(kOutput);
        return w;
    }
    void send_welcome(const lv1::Welcome& w) { lv1::Control c; *c.mutable_welcome() = w; send(1, 0, c); }
    void send_bye(const std::string& reason) { lv1::Control c; c.mutable_bye()->set_reason(reason); send(1, 0, c); }

    unsigned short port = 0;

private:
    bool exact(char* out, std::size_t size) {
        std::size_t at = 0;
        while (at < size) {
            const int n = ::recv(peer_, out + at, static_cast<int>(size - at), 0);
            if (n <= 0) return false;
            at += static_cast<std::size_t>(n);
        }
        return true;
    }
    static void put(char* p, std::uint32_t v, int bytes) { for (int i = 0; i < bytes; ++i) p[i] = static_cast<char>((v >> (8 * i)) & 0xff); }
    static std::uint32_t get(const char* p, int bytes) {
        std::uint32_t v = 0;
        for (int i = 0; i < bytes; ++i) v |= static_cast<std::uint32_t>(static_cast<unsigned char>(p[i])) << (8 * i);
        return v;
    }
    Socket listener_ = kInvalid, peer_ = kInvalid;
    std::thread worker_;
};

linkfw::client::Options options(unsigned short port) {
    linkfw::client::Options o;
    o.name = "loopback-test"; o.port = port; o.points = {linkfw::client::kControlPoint};
    return o;
}

// 握手：版本、自动声明的 observation-source.v1、没写新字段时不带身份；结束时客户端发 bye
void handshake() {
    FakeHost host;
    host.run([](FakeHost& h) {
        const auto hello = h.hello();
        expect(hello.protocol() == 1 && hello.name() == "loopback-test", "握手的协议号与名字");
        expect(hello.version() == std::string("linkfw-cpp ") + linkfw::client::kSdkVersion, "握手报告客户端版本");
        bool observation = false;
        for (const auto& c : hello.capabilities()) observation = observation || c == linkfw::client::kObservationSource;
        expect(observation, "接 control-runtime-v1 时自动声明 observation-source.v1");
        expect(hello.identity().empty() && hello.participants_size() == 0, "没写多参与者字段时握手不带它们");
        h.send_welcome(FakeHost::welcome());
        Frame frame;
        expect(h.read(&frame) && frame.channel == 1, "客户端关闭时发控制报文");
        lv1::Control bye; bye.ParseFromString(frame.payload);
        expect(bye.has_bye() && bye.bye().reason() == "done", "客户端关闭时发 bye(done)");
    });
    {
        linkfw::client::Client link(options(host.port));
        expect(link.welcome().session() == "s-1" && link.welcome().run() == "run-1", "读到欢迎报文");
        expect(link.granted("control.output") && !link.granted("vehicle.state"), "按欢迎报文记下授予的通道");
        expect(!link.legacy() && link.participants().empty(), "老握手：没有参与者列表");
    }
    host.join();
}

// 一个控制周期：收 control.input，交回同一周期号的 control.output；平台发 bye 后 receive 返回 false
void control_cycle() {
    FakeHost host;
    host.run([](FakeHost& h) {
        h.hello();
        h.send_welcome(FakeHost::welcome());
        ov1::ControlInput input;
        input.set_schema_version(1); input.set_run_id("run-1"); input.set_entity_id("e-1"); input.set_source_step(7);
        input.set_input_id("in-7");
        for (double v : {5.0, 0.1, 0.0, 0.0}) input.add_measured(v);
        h.send(kInput, 8, input);
        Frame frame;
        expect(h.read(&frame) && frame.channel == kOutput && frame.period == 8, "输出发在 control.output 上，带输入的周期号");
        ov1::ControlOutput output;
        expect(output.ParseFromString(frame.payload), "输出能解析");
        expect(output.run_id() == "run-1" && output.input_id() == "in-7" && output.source_step() == 7, "输出对应这条输入");
        expect(output.force_size() == 6 && output.force(2) == 12.5, "输出的六轴力");
        h.send_bye("finished");
        lv1::Control bye;                                    // 客户端收到 bye 后自己关连接，不再回 bye
        expect(!h.read(&frame) || (bye.ParseFromString(frame.payload) && bye.has_bye()), "连接结束");
    });
    {
        linkfw::client::Client link(options(host.port));
        linkfw::client::Message m;
        expect(link.receive(&m) && m.channel == "control.input" && m.period == 8, "收到 control.input");
        ov1::ControlInput input;
        expect(m.as(&input) && input.measured_size() == 4 && input.measured(0) == 5.0, "输入能解析");
        ov1::ControlOutput output;
        output.set_schema_version(1); output.set_run_id(input.run_id()); output.set_entity_id(input.entity_id());
        output.set_source_step(input.source_step()); output.set_input_id(input.input_id());
        for (double v : {0.0, 0.0, 12.5, 0.0, 0.0, 0.0}) output.add_force(v);
        link.publish("control.output", m.period, output);
        expect(!link.receive(&m) && link.bye() == "finished", "平台结束后 receive 返回 false，原因是 finished");
    }
    host.join();
}

// 多参与者：握手带 participants（12），欢迎报文给每个参与者的实例号和控制周期；收发都按帧头的实例号
void participants() {
    FakeHost host;
    host.run([](FakeHost& h) {
        const auto hello = h.hello();
        expect(hello.participants_size() == 2 && hello.participants(0) == "auv-1" && hello.participants(1) == "auv-2", "握手列出要绑的参与者");
        pv1::Welcome w;
        w.ParseFromString(FakeHost::welcome().SerializeAsString());
        auto* a = w.add_participants(); a->set_id("auv-1"); a->set_instance(0); a->set_control_period_steps(1);
        auto* b = w.add_participants(); b->set_id("auv-2"); b->set_instance(1); b->set_control_period_steps(5);
        lv1::Welcome plain; plain.ParseFromString(w.SerializeAsString());   // 新字段作为未知字段原样带过去
        h.send_welcome(plain);
        ov1::ControlInput input; input.set_run_id("run-1"); input.set_input_id("in-auv-2");
        h.send(kInput, 3, input, 1);
        Frame frame;
        expect(h.read(&frame) && frame.channel == kOutput && frame.instance == 1, "auv-2 的输出发在实例号 1 上");
        h.send_bye("finished");
    });
    {
        auto o = options(host.port);
        o.participants = {"auv-1", "auv-2"};
        o.heartbeat_seconds = 0;
        linkfw::client::Client link(o);
        expect(link.participants().size() == 2 && link.instance_of("auv-2") == 1, "记下每个参与者的实例号");
        expect(link.participants()[1].control_period_steps == 5, "记下每个参与者的控制周期");
        linkfw::client::Message m;
        expect(link.receive(&m) && m.participant == "auv-2" && m.instance == 1, "按帧头实例号认出参与者");
        bool refused = false;
        try { link.publish("control.output", m.period, ov1::ControlOutput()); } catch (const linkfw::client::Error&) { refused = true; }
        expect(refused, "绑了几个参与者时，不写实例号的 publish 被拒");
        link.publish("control.output", m.period, ov1::ControlOutput(), m.instance);
        expect(!link.receive(&m), "运行结束");
    }
    host.join();
}

// 平台拒绝：抛 Rejected，带原因
void rejected() {
    FakeHost host;
    host.run([](FakeHost& h) {
        h.hello();
        lv1::Control c; c.mutable_reject()->set_reason("point-closed"); c.mutable_reject()->set_detail("open: control-runtime-v1");
        h.send(1, 0, c);
    });
    bool thrown = false;
    try { linkfw::client::Client link(options(host.port)); }
    catch (const linkfw::client::Rejected& e) { thrown = e.reason == "point-closed" && e.detail == "open: control-runtime-v1"; }
    expect(thrown, "被拒时抛 Rejected，原因和说明原样带出");
    host.join();
}

// 旧平台不认 participants：欢迎报文里没有参与者 → 只绑一个时退回老握手
void legacy() {
    FakeHost host;
    host.run([](FakeHost& h) {
        h.hello();
        h.send_welcome(FakeHost::welcome());
        Frame frame;
        h.read(&frame);
    });
    {
        auto o = options(host.port);
        o.participants = {"auv-1"};
        o.heartbeat_seconds = 0;
        linkfw::client::Client link(o);
        expect(link.legacy() && link.participants().empty(), "旧平台：退回老握手");
        expect(link.instance_of("auv-1") == 0, "老握手下唯一的参与者仍可按标识查实例号");
    }
    host.join();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string which = argc > 1 ? argv[1] : "";
    if (which == "handshake") handshake();
    else if (which == "control_cycle") control_cycle();
    else if (which == "participants") participants();
    else if (which == "rejected") rejected();
    else if (which == "legacy") legacy();
    else { std::cerr << "用法：linkfw_client_loopback_test <handshake|control_cycle|participants|rejected|legacy>\n"; return 2; }
    if (failures == 0) std::cout << which << ": ok\n";
    return failures == 0 ? 0 : 1;
}

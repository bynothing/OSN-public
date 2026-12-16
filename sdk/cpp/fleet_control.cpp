// 多参与者运行的外部控制程序（C++ 版，ADR-0143）：用 linkfw_client.hpp 接 control-runtime-v1，一条连接控一个或几个参与者。
// 每个参与者交回一个固定的纵向力（开环），演示握手里的 participants、按帧头实例号收发、欢迎报文里的控制周期。
//   fleet_control_cpp --port 6100 [--participant auv-1 --surge 3] [--participant auv-2 --surge -2] [--name 名字]
// 不写 --participant 时 SDK 取环境变量 OCEANSIM_LINK_PARTICIPANTS；再没有就是老握手（接唯一外部控制的参与者）。写在所有 --participant 前面的 --surge 给没单独写的参与者。
// 参与者只在自己的控制周期上收到 control.input（欢迎报文的 controlPeriodSteps）；实时节拍下回执的 committedStep 可以大于 sourceStep + 1。
// 输出的参考是一张空的通道表（只有表的标识和摘要），控制量字典按 control.setup 里本次运行冻结的那份写。
// --modem 声通信机（ADR-0145，SDK 1.4）：加绑 world-requests；第 2 个周期经这台通信机广播一条 "cpp@2"（在交输出之前），
// 收到的消息、请求的结果都打印出来（运行配置里这个参与者要写 externalControl.requests: ["message.send"]）。
#include "linkfw_client.hpp"
#include "oceansim_link.pb.h"

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace {
// 本程序登记的通道表：{"schema":"oceansim.control-channels/1","id":"fleet-open-loop","name":"fleet open loop",
// "quantities":"oceansim-control-quantities-v1","channels":[]}（紧凑写法）的 SHA-256
constexpr const char* kTableId = "fleet-open-loop";
constexpr const char* kTableSha256 = "019b60845c3862dea2a9990f4f930583f69ed53ed7904c56061fc33204dcda7a";

std::string quoted(const std::string& text) {
    std::string out = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + "\"";
}

// 从 physical_context_json 里取 "controlQuantities":{"id":…,"sha256":…} 的一项（它只有这两个字符串）
std::string dictionary_field(const std::string& context, const std::string& key) {
    const auto at = context.find("\"controlQuantities\"");
    if (at == std::string::npos) return {};
    const auto end = context.find('}', at);
    const auto name = context.find("\"" + key + "\"", at);
    if (name == std::string::npos || name > end) return {};
    const auto first = context.find('"', context.find(':', name) + 1);
    const auto last = context.find('"', first + 1);
    return first == std::string::npos || last == std::string::npos ? std::string() : context.substr(first + 1, last - first - 1);
}
}  // namespace

int main(int argc, char** argv) {
#if defined(_WIN32)
    SetConsoleOutputCP(CP_UTF8);
#endif
    namespace pb = oceansim::link::v1;
    linkfw::client::Options options;
    options.name = "fleet-control-cpp"; options.points = {"control-runtime-v1"};
    std::map<std::string, double> surge;                       // 参与者 → 纵向力（N）；老握手时键为空
    std::string last, modem;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string key = argv[i], value = argv[i + 1];
        if (key == "--port") options.port = static_cast<unsigned short>(std::atoi(value.c_str()));
        else if (key == "--name") options.name = value;
        else if (key == "--participant") { options.participants.push_back(value); last = value; surge[value] = 0; }
        else if (key == "--surge") surge[last] = std::atof(value.c_str());
        else if (key == "--modem") { modem = value; options.world_requests = true; }
        else { std::cerr << "不认识的参数 " << key << "\n"; return 1; }
    }
    try {
        linkfw::client::Client link(options);
        std::cout << "已接入：" << link.welcome().pacing() << (link.legacy() ? "，平台是旧版本，退回老握手" : "") << "，参与者";
        for (const auto& p : link.participants()) std::cout << " " << p.id << "（实例 " << p.instance << "，控制周期 " << p.control_period_steps << "）";
        std::cout << std::endl;
        std::map<std::uint16_t, std::pair<std::string, std::string>> dictionaries;   // 实例号 → 控制量字典（id、sha256）
        std::map<std::string, int> inputs;
        linkfw::client::Message m;
        while (link.receive(&m)) {
            if (m.channel == "control.setup") {
                pb::ControlSetup setup;
                if (!m.as(&setup)) continue;
                dictionaries[m.instance] = {dictionary_field(setup.physical_context_json(), "id"), dictionary_field(setup.physical_context_json(), "sha256")};
                std::cout << "配置：" << (m.participant.empty() ? setup.entity_id() : m.participant) << "（实例 " << m.instance << "）" << std::endl;
                continue;
            }
            if (m.channel == "message.receive") {
                for (const auto& r : linkfw::client::received_messages(m))
                    std::cout << "消息：" << m.participant << " 第 " << r.step << " 步收到 " << r.from << "#" << r.seq << "（第 " << r.sent_step << " 步发）：" << r.payload << std::endl;
                continue;
            }
            if (m.channel == "world.result") { std::cout << "结果：" << linkfw::client::payload_json(m) << std::endl; continue; }
            if (m.channel != "control.input") continue;
            pb::ControlInput input;
            if (!m.as(&input)) continue;
            const auto& dictionary = dictionaries[m.instance];
            const double fx = surge.count(m.participant) ? surge[m.participant] : surge.count("") ? surge[""] : 0.0;   // 没给这个参与者写时用不带 --participant 的那个
            pb::ControlOutput out;
            out.set_schema_version(1); out.set_run_id(input.run_id()); out.set_entity_id(input.entity_id());
            out.set_source_step(input.source_step()); out.set_input_id(input.input_id());
            out.add_force(fx); for (int k = 0; k < 5; ++k) out.add_force(0);
            out.set_feedback_json("[]"); out.set_diagnostic_candidate_json("null");
            out.set_configuration_json("{\"editable\":false,\"applicationReference\":{\"schemaVersion\":2,\"policy\":\"channel-manual\",\"runId\":" + quoted(input.run_id()) +
                ",\"entityId\":" + quoted(input.entity_id()) + ",\"sourceStep\":" + std::to_string(input.source_step()) + ",\"inputId\":" + quoted(input.input_id()) +
                ",\"tableId\":" + quoted(kTableId) + ",\"tableSha256\":" + quoted(kTableSha256) + ",\"dictionaryId\":" + quoted(dictionary.first) +
                ",\"dictionarySha256\":" + quoted(dictionary.second) + ",\"channels\":[],\"revision\":0,\"commandId\":null}}");
            if (!modem.empty() && m.period == 2) link.send_message(modem, "cpp@2", {}, m.period, m.instance);   // 请求在输出之前交
            link.publish("control.output", m.period, out, m.instance);        // 发在这条输入的实例号上：绑几个参与者时也不会发错
            ++inputs[m.participant.empty() ? input.entity_id() : m.participant];
        }
        std::cout << "结束：" << link.bye() << "；输入";
        for (const auto& [id, count] : inputs) std::cout << " " << id << "=" << count;
        std::cout << std::endl;
        return 0;
    } catch (const linkfw::client::Rejected& error) {
        std::cerr << "平台拒绝了：" << error.what() << "\n"; return 2;
    } catch (const std::exception& error) {
        std::cerr << "出错：" << error.what() << "\n"; return 1;
    }
}

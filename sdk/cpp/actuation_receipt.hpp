// 读物理回执里的限幅环节（control.commit；ADR-0133，能力 actuation-receipt.v1）。单个头文件，只用标准库和同目录的 sensor_samples.hpp（借它的 JSON 读法）。
//
//   linkfw::client::Options o; o.points = {"control-runtime-v1"}; o.capabilities = {oceansim::actuation::capability};
//   ...
//   oceansim::link::v1::ControlCommit commit; data.at("control.commit").as(&commit);
//   auto r = oceansim::actuation::parse(commit.has_limited(), commit.limited(), commit.limited_axes(),
//                                       commit.limited_wrench().values(), commit.actuation_json());
//   if (r.limited) std::printf("已限幅，轴位 %u\n", r.limited_axes);
//   for (const auto& t : r.thrusters) std::printf("%s 指令 %.3f 出力 %.2f N\n", t.id.c_str(), t.command_fraction, t.force_n);
//
// 四栏：请求（自己发出的 ControlOutput.force）→ 限幅后（limited_wrench：按艇的执行器能力截过）→ 实际（actuator_actual）→ 艇体响应（physical_state）。
// 超出能力的请求截到上限并标“已限幅”，不报错。六轴模型 granularity = "six-axis"、没有逐台数据；有推进器的模型 granularity = "per-thruster"。
// 没在握手里声明能力（或旧平台）时这些字段都不在：recorded = false。
#pragma once
#include "sensor_samples.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace oceansim::actuation {

inline constexpr const char* capability = "actuation-receipt.v1";

struct Thruster {
    std::string id;
    double command_fraction = 0, force_n = 0, max_thrust_n = 0, efficiency = 1;
    bool has_max = false, saturated = false, stuck = false;
};
struct Receipt {
    bool recorded = false, limited = false, has_limited_wrench = false;
    std::uint32_t limited_axes = 0;
    std::array<double, 6> limited_wrench{};
    std::string granularity, model_kind, package_id;           // granularity：per-thruster / six-axis
    std::vector<Thruster> thrusters;
    double normalized_residual = 0;
    bool has_residual = false;
};

namespace detail {
inline double number(samples::detail::Reader& r) {
    const std::string text = r.skip();
    if (text == "null") return 0;
    return std::stod(text);
}
}  // namespace detail

template <class Values>
inline Receipt parse(bool has_limited, bool limited, std::uint32_t limited_axes, const Values& limited_wrench, const std::string& actuation_json) {
    Receipt out;
    out.recorded = has_limited && !actuation_json.empty();
    out.limited = limited; out.limited_axes = limited_axes;
    if (limited_wrench.size() == 6) { out.has_limited_wrench = true; for (int i = 0; i < 6; ++i) out.limited_wrench[i] = limited_wrench[i]; }
    if (actuation_json.empty()) return out;
    samples::detail::Reader r(actuation_json);
    int version = 0;
    r.object([&](const std::string& key) {
        if (key == "schemaVersion") version = static_cast<int>(detail::number(r));
        else if (key == "granularity") out.granularity = r.string();
        else if (key == "model") r.object([&](const std::string& k) { if (k == "kind") out.model_kind = r.string(); else if (k == "packageId") out.package_id = r.string(); else r.skip(); });
        else if (key == "normalizedResidual") { const std::string text = r.skip(); out.has_residual = text != "null"; if (out.has_residual) out.normalized_residual = std::stod(text); }
        else if (key == "thrusters") r.array([&] {
            Thruster t;
            r.object([&](const std::string& k) {
                if (k == "id") t.id = r.string();
                else if (k == "commandFraction") t.command_fraction = detail::number(r);
                else if (k == "forceN") t.force_n = detail::number(r);
                else if (k == "maxThrustN") { const std::string text = r.skip(); t.has_max = text != "null"; if (t.has_max) t.max_thrust_n = std::stod(text); }
                else if (k == "efficiency") t.efficiency = detail::number(r);
                else if (k == "saturated") t.saturated = r.skip() == "true";
                else if (k == "stuck") t.stuck = r.skip() == "true";
                else r.skip();
            });
            out.thrusters.push_back(std::move(t));
        });
        else r.skip();
    });
    if (version != 1) throw std::runtime_error("actuation_json 不是 oceansim-actuation-detail/1");
    return out;
}

}  // namespace oceansim::actuation

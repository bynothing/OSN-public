#include "control_plugin_v2.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <unordered_map>

namespace {
struct Channel {
    OceanControlParameters parameters{};
    OceanControlOutput output{};
    double previous_measurement = 0;
    bool initialized = false;
    uint64_t revision = 1;
};
std::mutex gate;
std::unordered_map<OceanControlHandle, Channel> channels;
OceanControlHandle next_handle = 1;
void reset(Channel& c) { c.output = {}; c.previous_measurement = 0; c.initialized = false; }
bool valid(const OceanControlParameters& p) {
    if (p.abi_version != OCEAN_CONTROL_ABI || p.kind != OCEAN_PID || p.angular > 1 || p.reserved) return false;
    for (double v : {p.dt,p.kp,p.ki,p.kd,p.output_limit,p.integral_limit,p.derivative_filter_seconds,p.feedforward})
        if (!std::isfinite(v)) return false;
    return p.dt > 0 && p.dt <= 10 && p.kp >= 0 && p.ki >= 0 && p.kd >= 0 &&
        p.output_limit > 0 && p.integral_limit >= 0 && p.derivative_filter_seconds >= 0;
}
}

int OCEAN_CALL ocean_control_validate_v2(const OceanControlParameters* p, uint32_t size) {
    if (!p || size != sizeof(*p)) return OCEAN_CONTROL_ARGUMENT;
    return valid(*p) ? OCEAN_CONTROL_OK : OCEAN_CONTROL_CONFIG;
}
int OCEAN_CALL ocean_control_create_v2(const OceanControlParameters* p, uint32_t size, OceanControlHandle* handle) {
    if (!handle) return OCEAN_CONTROL_ARGUMENT;
    const auto status = ocean_control_validate_v2(p, size);
    if (status) return status;
    std::lock_guard<std::mutex> lock(gate);
    try {
        Channel c; c.parameters = *p;
        const auto id = next_handle++;
        channels.emplace(id, c);
        *handle = id;
        return OCEAN_CONTROL_OK;
    } catch (...) { return OCEAN_CONTROL_NUMERIC; }
}
int OCEAN_CALL ocean_control_parameters_v2(OceanControlHandle handle, const OceanControlParameters* p, uint32_t size, uint32_t reset_state) {
    if (reset_state > 1) return OCEAN_CONTROL_ARGUMENT;
    const auto status = ocean_control_validate_v2(p, size);
    if (status) return status;
    std::lock_guard<std::mutex> lock(gate);
    const auto it = channels.find(handle);
    if (it == channels.end()) return OCEAN_CONTROL_HANDLE;
    auto& c = it->second;
    if (p->dt != c.parameters.dt || p->kind != c.parameters.kind || p->angular != c.parameters.angular) return OCEAN_CONTROL_CONFIG;
    c.parameters = *p;
    ++c.revision;
    if (reset_state) reset(c);
    else c.output.integral = std::clamp(c.output.integral, -p->integral_limit, p->integral_limit);
    return OCEAN_CONTROL_OK;
}
int OCEAN_CALL ocean_control_step_v2(OceanControlHandle handle, const OceanControlInput* input, uint32_t input_size,
                                   OceanControlOutput* output, uint32_t output_size) {
    if (!input || !output || input_size != sizeof(*input) || output_size != sizeof(*output) ||
        input->abi_version != OCEAN_CONTROL_ABI || input->reserved ||
        !std::isfinite(input->reference) || !std::isfinite(input->measurement)) return OCEAN_CONTROL_ARGUMENT;
    std::lock_guard<std::mutex> lock(gate);
    const auto it = channels.find(handle);
    if (it == channels.end()) return OCEAN_CONTROL_HANDLE;
    const auto& c = it->second;
    if (c.initialized && input->source_step <= c.output.source_step) return OCEAN_CONTROL_SEQUENCE;
    const auto& p = c.parameters;
    const auto difference = [&](double a, double b) {
        return p.angular ? std::remainder(a-b, 6.2831853071795864769) : a-b;
    };
    OceanControlOutput next{};
    next.abi_version = OCEAN_CONTROL_ABI;
    next.source_step = input->source_step;
    next.parameter_revision = c.revision;
    next.error = difference(input->reference, input->measurement);
    const double raw_rate = c.initialized ? difference(input->measurement, c.previous_measurement) / p.dt : 0;
    const double alpha = p.derivative_filter_seconds == 0 ? 1 : -std::expm1(-p.dt / p.derivative_filter_seconds);
    next.measured_rate = c.output.measured_rate + alpha * (raw_rate - c.output.measured_rate);
    next.proportional = p.kp * next.error;
    next.integral = std::clamp(c.output.integral + p.ki * next.error * p.dt, -p.integral_limit, p.integral_limit);
    next.derivative = -p.kd * next.measured_rate;
    next.feedforward = p.feedforward;
    next.demand = next.proportional + next.integral + next.derivative + next.feedforward;
    // Conditional integration: suppress only increments that drive saturation.
    if ((next.demand > p.output_limit && next.error > 0) || (next.demand < -p.output_limit && next.error < 0)) {
        next.integral = c.output.integral;
        next.demand = next.proportional + next.integral + next.derivative + next.feedforward;
    }
    next.applied = std::clamp(next.demand, -p.output_limit, p.output_limit);
    next.saturated = next.applied != next.demand;
    for (double v : {next.error,next.proportional,next.integral,next.derivative,next.feedforward,next.measured_rate,next.demand,next.applied})
        if (!std::isfinite(v)) return OCEAN_CONTROL_NUMERIC;
    it->second.output = next;
    it->second.previous_measurement = input->measurement;
    it->second.initialized = true;
    *output = next;
    return OCEAN_CONTROL_OK;
}
int OCEAN_CALL ocean_control_reset_v2(OceanControlHandle handle) {
    std::lock_guard<std::mutex> lock(gate);
    const auto it = channels.find(handle);
    if (it == channels.end()) return OCEAN_CONTROL_HANDLE;
    reset(it->second);
    return OCEAN_CONTROL_OK;
}
int OCEAN_CALL ocean_control_destroy_v2(OceanControlHandle handle) {
    std::lock_guard<std::mutex> lock(gate);
    return channels.erase(handle) ? OCEAN_CONTROL_OK : OCEAN_CONTROL_HANDLE;
}
int OCEAN_CALL ocean_control_describe_v2(char* utf8, uint32_t capacity, uint32_t* required) {
    constexpr char manifest[] = "{\"abiVersion\":2,\"id\":\"oceansim-control\",\"version\":\"0.3.0\",\"role\":\"control\",\"kinds\":[\"pid\"],\"input\":\"scalar-reference-measurement\",\"output\":\"generalized-force\",\"frame\":\"body-FRD\",\"units\":\"SI\"}";
    if (!required) return OCEAN_CONTROL_ARGUMENT;
    *required = sizeof(manifest);
    if (!utf8 || capacity < sizeof(manifest)) return OCEAN_CONTROL_ARGUMENT;
    std::memcpy(utf8, manifest, sizeof(manifest));
    return OCEAN_CONTROL_OK;
}

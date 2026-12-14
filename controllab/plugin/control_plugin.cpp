#include "control_plugin.h"
#include <algorithm>
#include <cmath>

extern "C" __declspec(dllexport) int __cdecl ocean_control_update_v1(OceanLoop* loop, uint32_t bytes) {
    if (!loop || bytes != sizeof(OceanLoop) || loop->version != 1 || loop->angular > 1) return 1;
    const auto finite = [](double x) { return std::isfinite(x); };
    if (!finite(loop->kp) || !finite(loop->ki) || !finite(loop->kd) ||
        !finite(loop->target) || !finite(loop->measured) || !finite(loop->integral) ||
        !finite(loop->previous_measurement) || !finite(loop->dt) || !finite(loop->limit) ||
        loop->kp < 0 || loop->ki < 0 || loop->kd < 0 || loop->dt <= 0 || loop->limit <= 0) return 2;
    auto difference = [&](double a, double b) {
        return loop->angular ? std::remainder(a-b, 6.2831853071795864769) : a-b;
    };
    const double error = difference(loop->target, loop->measured);
    const double rate = loop->initialized ? difference(loop->measured, loop->previous_measurement) / loop->dt : 0;
    double integral = loop->integral + loop->ki * error * loop->dt;
    double demand = loop->kp * error + integral - loop->kd * rate;
    if ((demand > loop->limit && error > 0) || (demand < -loop->limit && error < 0)) {
        integral = loop->integral;
        demand = loop->kp * error + integral - loop->kd * rate;
    }
    if (!finite(demand) || !finite(integral)) return 3;
    loop->integral = integral;
    loop->error = error;
    loop->demand = demand;
    loop->applied = std::clamp(demand, -loop->limit, loop->limit);
    loop->previous_measurement = loop->measured;
    loop->initialized = 1;
    return 0;
}

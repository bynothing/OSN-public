#pragma once
#include <stdint.h>

// Version 1 controls one declared channel per instance. Angles are radians,
// depth is metres positive down, outputs are body forces (N) or moments (N m).
struct OceanLoop {
    uint32_t version, angular, initialized, reserved;
    double kp, ki, kd, limit, dt, target, measured;
    double integral, previous_measurement, error, demand, applied;
};
using OceanControlUpdate = int (__cdecl *)(OceanLoop*, uint32_t);

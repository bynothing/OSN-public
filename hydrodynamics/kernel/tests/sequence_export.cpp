#include "oceansim_kernel.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
void check(int32_t result) {
    if (result != OSN_OK) throw std::runtime_error("Native sequence call failed");
}

OsnConfig configuration() {
    OsnConfig config{};
    config.abi_version = OSN_ABI_VERSION;
    config.schema_version = OSN_SCHEMA_VERSION;
    config.step_seconds = 0.05;
    config.mass_kg = config.volume_m3 = config.density_kg_m3 = 1;
    config.gravity_m_s2 = 9.81;
    config.initial_orientation_wxyz[0] = 1;
    config.linear_speed_limit_m_s = config.angular_speed_limit_rad_s = 1000;
    for (size_t axis = 0; axis < 3; ++axis) {
        config.inertia_cg_kg_m2[axis] = 1;
        config.region_extents_m[axis] = 10000;
    }
    for (double& limit : config.command_limits) limit = 100;
    return config;
}

template <size_t Count>
void append(std::ofstream& output, const double (&values)[Count]) {
    for (double value : values) output << ',' << value;
}
}

int main(int argument_count, char** arguments) {
    try {
        if (argument_count != 2 || std::filesystem::exists(arguments[1])) throw std::runtime_error("Provide a new output CSV path");
        std::ofstream output(arguments[1]);
        if (!output) throw std::runtime_error("Cannot create sequence evidence");
        output << std::setprecision(17);
        output << "axis,step,time_s,failure_code,north,east,down,qw,qx,qy,qz,u,v,w,p,q,r,du,dv,dw,dp,dq,dr,vn,ve,vd,roll,pitch,yaw,fx,fy,fz,mx,my,mz\n";
        for (uint32_t axis = 0; axis < 6; ++axis) {
            OsnHandle handle = 0;
            check(osn_create(OSN_ABI_VERSION, &handle));
            try {
                const OsnConfig config = configuration();
                check(osn_initialize(handle, &config, sizeof(config)));
                for (uint64_t step = 0; step <= 40; ++step) {
                    if (step > 0) {
                        OsnInput input{};
                        input.schema_version = OSN_SCHEMA_VERSION;
                        input.target_step = step;
                        input.force_moment[axis] = axis < 3 ? 1 : 0.1;
                        check(osn_step(handle, &input, sizeof(input)));
                    }
                    OsnState state{};
                    check(osn_get_state(handle, &state, sizeof(state)));
                    output << axis << ',' << state.step_index << ',' << state.simulation_time_s << ',' << state.failure_code;
                    append(output, state.position_ned_m);
                    append(output, state.orientation_wxyz);
                    append(output, state.velocity_body);
                    append(output, state.acceleration_body);
                    append(output, state.velocity_ned_m_s);
                    append(output, state.euler_rpy_rad);
                    append(output, state.applied_force_moment);
                    output << '\n';
                }
            } catch (...) { osn_destroy(handle); throw; }
            check(osn_destroy(handle));
        }
        output.flush();
        if (!output) throw std::runtime_error("Sequence evidence write failed");
        std::cout << "WROTE native six-axis sequence: 246 states, all exported fields\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

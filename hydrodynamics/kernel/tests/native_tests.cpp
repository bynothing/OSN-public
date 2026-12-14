#include "oceansim_kernel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void close_to(double actual, double expected, double tolerance = 1e-6) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        throw std::runtime_error("actual=" + std::to_string(actual) + ", expected=" + std::to_string(expected));
    }
}

void check(int32_t result) {
    if (result == OSN_OK) return;
    char message[256]{};
    uint32_t needed = 0;
    osn_last_error(message, sizeof(message), &needed);
    throw std::runtime_error(std::to_string(result) + ": " + message);
}

OsnConfig simple_config() {
    OsnConfig config{};
    config.abi_version = OSN_ABI_VERSION;
    config.schema_version = OSN_SCHEMA_VERSION;
    config.step_seconds = 0.05;
    config.mass_kg = 1;
    config.volume_m3 = 1;
    config.density_kg_m3 = 1;
    config.gravity_m_s2 = 9.81;
    config.initial_orientation_wxyz[0] = 1;
    config.linear_speed_limit_m_s = 1000;
    config.angular_speed_limit_rad_s = 1000;
    for (size_t axis = 0; axis < 3; ++axis) {
        config.inertia_cg_kg_m2[axis] = 1;
        config.region_extents_m[axis] = 100000;
    }
    for (double& limit : config.command_limits) limit = 1000;
    return config;
}

struct Session {
    OsnHandle handle = 0;
    uint64_t step = 0;
    explicit Session(const OsnConfig& config) {
        check(osn_create(OSN_ABI_VERSION, &handle));
        const int32_t result = osn_initialize(handle, &config, sizeof(config));
        if (result != OSN_OK) {
            osn_destroy(handle);
            handle = 0;
            check(result);
        }
    }
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    ~Session() { if (handle != 0) osn_destroy(handle); }
    OsnState state() const {
        OsnState result{};
        check(osn_get_state(handle, &result, sizeof(result)));
        return result;
    }
    void advance(const std::array<double, 6>& force, uint32_t count) {
        for (uint32_t index = 0; index < count; ++index) {
            OsnInput input{};
            input.schema_version = OSN_SCHEMA_VERSION;
            input.target_step = step + 1;
            std::copy(force.begin(), force.end(), input.force_moment);
            check(osn_step(handle, &input, sizeof(input)));
            ++step;
        }
    }
};

void test_abi() {
    OsnAbiInfo info{};
    check(osn_get_abi(&info, sizeof(info)));
    require(info.abi_version == 1 && info.schema_version == 1 && info.pointer_bytes == 8, "Unexpected ABI");
    OsnHandle handle = 77;
    require(osn_create(999, &handle) == OSN_ABI_MISMATCH && handle == 0, "Unsupported ABI accepted");
    require(osn_get_abi(nullptr, sizeof(info)) == OSN_INVALID_ARGUMENT, "Null ABI accepted");
}

void test_layout() {
    OsnAbiInfo info{};
    check(osn_get_abi(&info, sizeof(info)));
    require(info.config_bytes == sizeof(OsnConfig) && info.state_bytes == 272 && info.input_bytes == 64 && info.hydro_term_bytes == 24, "Layout mismatch");
    std::array<unsigned char, sizeof(OsnState)> guard{};
    guard.fill(0xCC);
    const auto before = guard;
    require(osn_get_state(0, reinterpret_cast<OsnState*>(guard.data()), 1) == OSN_INVALID_ARGUMENT, "Short state buffer accepted");
    require(guard == before, "Short state buffer overwritten");
    uint32_t needed = 0;
    char error_guard = 'X';
    require(osn_last_error(&error_guard, 1, &needed) == OSN_BUFFER_TOO_SMALL && error_guard == 'X', "Error buffer overwrite");
}

void test_invalid_lifecycle() {
    OsnHandle handle = 0;
    check(osn_create(OSN_ABI_VERSION, &handle));
    OsnState state{};
    require(osn_get_state(handle, &state, sizeof(state)) == OSN_INVALID_STATE, "Uninitialized state exposed");
    const auto config = simple_config();
    check(osn_initialize(handle, &config, sizeof(config)));
    require(osn_initialize(handle, &config, sizeof(config)) == OSN_INVALID_STATE, "Instance reinitialized");
    check(osn_destroy(handle));
    require(osn_destroy(handle) == OSN_INVALID_HANDLE, "Duplicate destruction accepted");
    require(osn_get_state(handle, &state, sizeof(state)) == OSN_INVALID_HANDLE, "Destroyed state exposed");
    require(osn_destroy(999999) == OSN_INVALID_HANDLE, "Unknown handle accepted");
}

template <typename Value>
struct GuardedOutput {
    std::array<unsigned char, 32> prefix;
    Value value;
    std::array<unsigned char, 32> suffix;
    GuardedOutput() {
        prefix.fill(0xA5);
        std::memset(&value, 0xCC, sizeof(value));
        suffix.fill(0x5A);
    }
    void verify() const {
        require(std::all_of(prefix.begin(), prefix.end(), [](unsigned char value) { return value == 0xA5; }), "Output prefix overwritten");
        require(std::all_of(suffix.begin(), suffix.end(), [](unsigned char value) { return value == 0x5A; }), "Output suffix overwritten");
    }
};

void test_api_boundaries() {
    GuardedOutput<OsnAbiInfo> abi;
    const auto abi_before = abi.value;
    for (uint32_t bytes : {0u, static_cast<uint32_t>(sizeof(OsnAbiInfo) - 1), static_cast<uint32_t>(sizeof(OsnAbiInfo) + 1)}) {
        require(osn_get_abi(&abi.value, bytes) == OSN_INVALID_ARGUMENT, "ABI capacity accepted");
        require(std::memcmp(&abi_before, &abi.value, sizeof(abi_before)) == 0, "Rejected ABI output changed");
        abi.verify();
    }
    check(osn_get_abi(&abi.value, sizeof(abi.value)));
    abi.verify();
    require(osn_create(1, nullptr) == OSN_INVALID_ARGUMENT, "Null handle output accepted");
    GuardedOutput<OsnHandle> created;
    check(osn_create(1, &created.value));
    created.verify();
    const OsnHandle handle = created.value;
    const auto config = simple_config();
    OsnInput input{};
    input.schema_version = 1;
    input.target_step = 1;
    GuardedOutput<OsnState> output;
    const auto state_before = output.value;
    require(osn_initialize(handle, nullptr, sizeof(config)) == OSN_INVALID_ARGUMENT, "Null config accepted");
    require(osn_step(handle, nullptr, sizeof(input)) == OSN_INVALID_ARGUMENT, "Null input accepted");
    require(osn_get_state(handle, nullptr, sizeof(OsnState)) == OSN_INVALID_ARGUMENT, "Null state accepted");
    for (uint32_t bytes : {0u, static_cast<uint32_t>(sizeof(config) - 1), static_cast<uint32_t>(sizeof(config) + 1)})
        require(osn_initialize(handle, &config, bytes) == OSN_INVALID_ARGUMENT, "Config capacity accepted");
    require(osn_step(handle, &input, sizeof(input)) == OSN_INVALID_STATE, "Uninitialized step accepted");
    require(osn_get_state(handle, &output.value, sizeof(output.value)) == OSN_INVALID_STATE, "Uninitialized state accepted");
    require(std::memcmp(&state_before, &output.value, sizeof(state_before)) == 0, "Uninitialized read wrote output");
    check(osn_initialize(handle, &config, sizeof(config)));
    for (uint32_t bytes : {0u, static_cast<uint32_t>(sizeof(input) - 1), static_cast<uint32_t>(sizeof(input) + 1)})
        require(osn_step(handle, &input, bytes) == OSN_INVALID_ARGUMENT, "Input capacity accepted");
    for (uint32_t bytes : {0u, static_cast<uint32_t>(sizeof(OsnState) - 1), static_cast<uint32_t>(sizeof(OsnState) + 1)}) {
        require(osn_get_state(handle, &output.value, bytes) == OSN_INVALID_ARGUMENT, "State capacity accepted");
        require(std::memcmp(&state_before, &output.value, sizeof(state_before)) == 0, "Rejected state output changed");
        output.verify();
    }
    auto mismatched = config;
    mismatched.schema_version = 99;
    OsnHandle unused = 0;
    check(osn_create(1, &unused));
    require(osn_initialize(unused, &mismatched, sizeof(mismatched)) == OSN_ABI_MISMATCH, "Schema mismatch accepted");
    check(osn_destroy(unused));
    input.schema_version = 99;
    require(osn_step(handle, &input, sizeof(input)) == OSN_ABI_MISMATCH, "Input schema mismatch accepted");
    input.schema_version = 1;
    check(osn_step(handle, &input, sizeof(input)));
    check(osn_get_state(handle, &output.value, sizeof(output.value)));
    output.verify();
    require(output.value.step_index == 1, "Rejected inputs advanced time");
    check(osn_destroy(handle));
    const auto destroyed_before = output.value;
    require(osn_initialize(handle, &config, sizeof(config)) == OSN_INVALID_HANDLE, "Destroyed initialization accepted");
    require(osn_step(handle, &input, sizeof(input)) == OSN_INVALID_HANDLE, "Destroyed step accepted");
    require(osn_get_state(handle, &output.value, sizeof(output.value)) == OSN_INVALID_HANDLE, "Destroyed read accepted");
    require(std::memcmp(&destroyed_before, &output.value, sizeof(destroyed_before)) == 0, "Destroyed read changed output");
    output.verify();
    require(osn_destroy(handle) == OSN_INVALID_HANDLE && osn_destroy(0) == OSN_INVALID_HANDLE, "Invalid destruction accepted");
    GuardedOutput<std::array<char, 256>> message;
    uint32_t required = 0;
    require(osn_last_error(message.value.data(), 256, nullptr) == OSN_INVALID_ARGUMENT, "Null error length accepted");
    const auto message_before = message.value;
    require(osn_last_error(nullptr, 0, &required) == OSN_BUFFER_TOO_SMALL && required > 1 && required <= 256, "Error size query failed");
    for (uint32_t capacity : {0u, required - 1}) {
        require(osn_last_error(message.value.data(), capacity, &required) == OSN_BUFFER_TOO_SMALL, "Short error buffer accepted");
        require(message.value == message_before, "Short error output changed");
        message.verify();
    }
    check(osn_last_error(message.value.data(), required, &required));
    require(message.value[required - 1] == '\0', "Error missing terminator");
    for (size_t index = required; index < message.value.size(); ++index)
        require(message.value[index] == message_before[index], "Error write exceeded required length");
    message.verify();
    std::cout << "MATRIX all seven C exports: null required pointers, exact/short/oversized buffers, lifecycle, schema and canaries\n";
}

void test_repeat_instances() {
    for (uint32_t repetition = 0; repetition < 100; ++repetition) {
        Session driven(simple_config()), untouched(simple_config());
        driven.advance({1, 0, 0, 0, 0, 0}, 40);
        close_to(driven.state().position_ned_m[0], 2);
        close_to(untouched.state().position_ned_m[0], 0);
        require(driven.handle != untouched.handle, "Instances share handles");
    }
}

void test_equilibrium() {
    Session session(simple_config());
    session.advance({}, 1000);
    const auto state = session.state();
    require(state.step_index == 1000 && state.failure_code == 0, "Equilibrium failed");
    close_to(state.simulation_time_s, 50, 1e-12);
    for (double value : state.velocity_body) close_to(value, 0, 1e-12);
    for (double value : state.position_ned_m) close_to(value, 0, 1e-12);
    close_to(state.orientation_wxyz[0], 1, 1e-12);
    for (size_t axis = 1; axis < 4; ++axis) close_to(state.orientation_wxyz[axis], 0, 1e-12);
}

void test_force_axes() {
    for (size_t driven_axis = 0; driven_axis < 3; ++driven_axis) {
        Session session(simple_config());
        std::array<double, 6> force{};
        force[driven_axis] = 1;
        session.advance(force, 40);
        const auto state = session.state();
        for (size_t axis = 0; axis < 3; ++axis) {
            close_to(state.velocity_body[axis], axis == driven_axis ? 2 : 0);
            close_to(state.position_ned_m[axis], axis == driven_axis ? 2 : 0);
            close_to(state.velocity_body[axis + 3], 0);
            close_to(state.acceleration_body[axis + 3], 0);
            close_to(state.acceleration_body[axis], axis == driven_axis ? 1 : 0);
            close_to(state.orientation_wxyz[axis + 1], 0);
        }
        close_to(state.orientation_wxyz[0], 1);
        close_to(state.acceleration_body[driven_axis], 1);
    }
}

void test_torque_axes() {
    for (size_t driven_axis = 0; driven_axis < 3; ++driven_axis) {
        Session session(simple_config());
        std::array<double, 6> force{};
        force[driven_axis + 3] = 0.1;
        session.advance(force, 40);
        const auto state = session.state();
        close_to(state.velocity_body[driven_axis + 3], 0.2);
        close_to(state.euler_rpy_rad[driven_axis], 0.2);
        close_to(state.orientation_wxyz[0], std::cos(0.1));
        close_to(state.orientation_wxyz[driven_axis + 1], std::sin(0.1));
        for (size_t axis = 0; axis < 3; ++axis) {
            close_to(state.velocity_body[axis], 0);
            close_to(state.position_ned_m[axis], 0);
            close_to(state.velocity_body[axis + 3], axis == driven_axis ? 0.2 : 0);
            close_to(state.acceleration_body[axis + 3], axis == driven_axis ? 0.1 : 0);
            if (axis != driven_axis) close_to(state.orientation_wxyz[axis + 1], 0);
        }
    }
}

double damped_error(double step) {
    auto config = simple_config();
    config.step_seconds = step;
    config.initial_velocity_body[0] = 1;
    config.linear_damping[0] = 1;
    Session session(config);
    session.advance({}, static_cast<uint32_t>(std::round(2 / step)));
    const auto state = session.state();
    close_to(state.velocity_body[0], std::exp(-2.0), 1e-6);
    close_to(state.position_ned_m[0], 1 - std::exp(-2.0), 1e-6);
    return std::abs(state.velocity_body[0] - std::exp(-2.0));
}

void test_damping() {
    damped_error(0.05);
    auto config = simple_config();
    config.initial_velocity_body[0] = -1;
    config.quadratic_damping[0] = 1;
    Session session(config);
    session.advance({}, 40);
    close_to(session.state().velocity_body[0], -1.0 / 3.0);
    close_to(session.state().position_ned_m[0], -std::log(3.0));
}

void test_buoyancy() {
    for (double volume : {0.9, 1.1}) {
        auto config = simple_config();
        config.volume_m3 = volume;
        Session session(config);
        const double acceleration = 9.81 * (1 - volume);
        session.advance({}, 40);
        const auto state = session.state();
        close_to(state.velocity_body[2], acceleration * 2);
        close_to(state.position_ned_m[2], acceleration * 2);
    }
}

void test_restoring() {
    auto config = simple_config();
    config.center_buoyancy_m[2] = -0.1;
    config.initial_orientation_wxyz[0] = std::cos(0.1);
    config.initial_orientation_wxyz[1] = std::sin(0.1);
    Session session(config);
    const auto state = session.state();
    close_to(state.acceleration_body[3], -0.981 * std::sin(0.2), 1e-10);
    session.advance({}, 1);
    require(session.state().velocity_body[3] < 0, "Restoring torque has wrong sign");
}

void test_rotated_frame() {
    auto config = simple_config();
    config.initial_orientation_wxyz[0] = std::sqrt(0.5);
    config.initial_orientation_wxyz[3] = std::sqrt(0.5);
    Session session(config);
    session.advance({1, 0, 0, 0, 0, 0}, 40);
    const auto state = session.state();
    close_to(state.position_ned_m[0], 0);
    close_to(state.position_ned_m[1], 2);
    close_to(state.velocity_ned_m_s[1], 2);
    close_to(state.velocity_body[0], 2);
}

void test_repeatability() {
    auto config = simple_config();
    config.center_buoyancy_m[2] = -0.01;
    Session first(config), second(config);
    for (uint32_t index = 0; index < 1000; ++index) {
        const double value = index < 500 ? 0.3 : -0.2;
        const std::array<double, 6> force{value, 0.1, 0, 0, 0.01, 0.03};
        first.advance(force, 1);
        second.advance(force, 1);
        const auto first_state = first.state(), second_state = second.state();
        require(std::memcmp(&first_state, &second_state, sizeof(OsnState)) == 0, "Identical execution diverged");
    }
}

void test_convergence() {
    const double coarse = damped_error(0.1);
    const double fine = damped_error(0.05);
    require(fine > 0 && coarse / fine > 12 && coarse / fine < 20, "RK4 convergence is not fourth order");
}

void test_invalid_config() {
    const auto good = simple_config();
    const std::vector<std::function<void(OsnConfig&)>> mutations{
        [](auto& config) { config.mass_kg = -1; },
        [](auto& config) { config.inertia_cg_kg_m2[0] = 0; },
        [](auto& config) { config.density_kg_m3 = std::numeric_limits<double>::quiet_NaN(); },
        [](auto& config) { config.step_seconds = 0; },
        [](auto& config) { config.added_mass[0] = -2; },
        [](auto& config) { config.added_mass[1] = 0.5; },
        [](auto& config) { config.initial_orientation_wxyz[0] = 0; },
        [](auto& config) { config.command_limits[0] = 0; },
        [](auto& config) { config.region_extents_m[0] = -1; },
        [](auto& config) { config.hydro_term_count = 129; },
        [](auto& config) { config.hydro_term_count = 1; config.hydro_terms[0].basis = 99; },
        [](auto& config) { config.hydro_term_count = 1; config.hydro_terms[0] = {0, OSN_HYDRO_PRODUCT, 0, 0, 1e308}; config.initial_velocity_body[0] = 1000; },
        [](auto& config) { config.initial_velocity_body[0] = 2000; }
    };
    for (const auto& mutate : mutations) {
        auto config = good;
        mutate(config);
        OsnHandle handle = 0;
        check(osn_create(1, &handle));
        require(osn_initialize(handle, &config, sizeof(config)) == OSN_INVALID_CONFIG, "Invalid config accepted");
        check(osn_initialize(handle, &good, sizeof(good)));
        check(osn_destroy(handle));
    }
}

void test_invalid_input() {
    Session session(simple_config());
    OsnInput input{};
    input.schema_version = 1;
    input.target_step = 1;
    input.force_moment[0] = std::numeric_limits<double>::infinity();
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_INVALID_COMMAND, "Infinite force accepted");
    input.force_moment[0] = 1001;
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_INVALID_COMMAND, "Overlimit force accepted");
    input.force_moment[0] = 1;
    input.target_step = 2;
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_SEQUENCE_ERROR, "Skipped command accepted");
    input.target_step = 1;
    check(osn_step(session.handle, &input, sizeof(input)));
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_SEQUENCE_ERROR, "Duplicate command accepted");
    require(session.state().step_index == 1, "Invalid commands advanced time");
}

void test_boundaries() {
    auto config = simple_config();
    config.region_extents_m[0] = 0.1;
    Session session(config);
    OsnInput input{};
    input.schema_version = 1;
    input.force_moment[0] = 100;
    input.target_step = 1;
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_OUT_OF_BOUNDS, "Boundary not enforced");
    const auto state = session.state();
    require(state.step_index == 0 && state.failure_code == OSN_OUT_OF_BOUNDS, "Failed step committed");
    close_to(state.position_ned_m[0], 0);
    require(osn_step(session.handle, &input, sizeof(input)) == OSN_INVALID_STATE, "Failed instance continued");
}

void test_hydro_terms() {
    auto config = simple_config();
    config.initial_velocity_body[0] = 1;
    config.hydro_term_count = 1;
    config.hydro_terms[0] = {0, OSN_HYDRO_LINEAR, 0, 0, -1};
    Session session(config);
    session.advance({}, 40);
    close_to(session.state().velocity_body[0], std::exp(-2.0));
    config.hydro_terms[0] = {0, OSN_HYDRO_ABS_PRODUCT, 0, 0, -1};
    Session quadratic(config);
    quadratic.advance({}, 40);
    close_to(quadratic.state().velocity_body[0], 1.0 / 3.0);
}

void test_coupled_mass() {
    auto config = simple_config();
    config.step_seconds = 1e-5;
    config.added_mass[0] = 1;
    config.added_mass[7] = 2;
    config.added_mass[1] = config.added_mass[6] = 0.5;
    Session session(config);
    session.advance({1, 2, 0, 0, 0, 0}, 1);
    const auto state = session.state();
    close_to(state.acceleration_body[0], 8.0 / 23.0, 1e-8);
    close_to(state.acceleration_body[1], 14.0 / 23.0, 1e-8);
    close_to(state.velocity_body[0] / config.step_seconds, 8.0 / 23.0, 1e-8);
    close_to(state.velocity_body[1] / config.step_seconds, 14.0 / 23.0, 1e-8);
}

void test_center_offset_mass() {
    auto config = simple_config();
    config.step_seconds = 1e-5;
    config.center_gravity_m[0] = config.center_buoyancy_m[0] = 0.2;
    Session session(config);
    session.advance({0, 1, 0, 0, 0, 0}, 1);
    const auto state = session.state();
    close_to(state.acceleration_body[1], 1.04, 1e-8);
    close_to(state.acceleration_body[5], -0.2, 1e-8);
    close_to(state.velocity_body[1] / config.step_seconds, 1.04, 1e-8);
    close_to(state.velocity_body[5] / config.step_seconds, -0.2, 1e-8);
}

void test_free_rotation_translation() {
    auto config = simple_config();
    config.step_seconds = 0.01;
    const std::array<double, 6> initial{1, 2, 0.5, 0.3, -0.2, 0.4};
    std::copy(initial.begin(), initial.end(), config.initial_velocity_body);
    Session session(config);
    session.advance({}, 200);
    const auto state = session.state();
    for (size_t axis = 0; axis < 3; ++axis) {
        close_to(state.position_ned_m[axis], 2 * initial[axis], 1e-8);
        close_to(state.velocity_ned_m_s[axis], initial[axis], 1e-8);
        close_to(state.velocity_body[axis + 3], initial[axis + 3], 1e-10);
    }
    const double angular_norm = std::sqrt(0.29);
    close_to(state.orientation_wxyz[0], std::cos(angular_norm), 1e-9);
    for (size_t axis = 0; axis < 3; ++axis)
        close_to(state.orientation_wxyz[axis + 1], initial[axis + 3] * std::sin(angular_norm) / angular_norm, 1e-9);
}

void test_free_coupled_energy() {
    auto config = simple_config();
    config.step_seconds = 0.002;
    const std::array<double, 6> diagonal{2, 3, 4, 1, 2, 3};
    const std::array<double, 6> initial{1, -0.5, 0.3, 0.2, 0.3, -0.4};
    for (size_t axis = 0; axis < 3; ++axis) {
        config.added_mass[axis * 6 + axis] = diagonal[axis] - 1;
        config.inertia_cg_kg_m2[axis] = diagonal[axis + 3];
    }
    std::copy(initial.begin(), initial.end(), config.initial_velocity_body);
    double expected = 0;
    for (size_t axis = 0; axis < 6; ++axis) expected += 0.5 * diagonal[axis] * initial[axis] * initial[axis];
    Session session(config);
    for (uint32_t step = 0; step < 1000; ++step) {
        session.advance({}, 1);
        const auto state = session.state();
        double actual = 0;
        for (size_t axis = 0; axis < 6; ++axis) actual += 0.5 * diagonal[axis] * state.velocity_body[axis] * state.velocity_body[axis];
        close_to(actual, expected, 1e-9);
    }
}

void test_all_hydro_bases() {
    const std::array<double, 6> expected{-3, -12, -12, -15, -20, 15};
    for (uint32_t basis = 0; basis < expected.size(); ++basis) {
        auto config = simple_config();
        config.initial_velocity_body[0] = 2;
        config.initial_velocity_body[1] = -3;
        config.initial_velocity_body[2] = 4;
        config.hydro_term_count = 1;
        config.hydro_terms[0] = {0, basis, 1, 2, 0.25};
        Session session(config);
        const auto state = session.state();
        close_to(state.acceleration_body[0], expected[basis] * 0.25, 1e-12);
        for (size_t axis = 1; axis < 6; ++axis) close_to(state.acceleration_body[axis], 0, 1e-12);
    }
}
}

int main(int argc, char** argv) {
    const std::vector<std::pair<std::string, std::function<void()>>> tests{
        {"abi", test_abi}, {"layout", test_layout}, {"invalid_lifecycle", test_invalid_lifecycle},
        {"api_boundaries", test_api_boundaries},
        {"repeat_instances", test_repeat_instances}, {"equilibrium", test_equilibrium},
        {"force_axes", test_force_axes}, {"torque_axes", test_torque_axes}, {"damping", test_damping},
        {"buoyancy", test_buoyancy}, {"restoring", test_restoring}, {"rotated_frame", test_rotated_frame},
        {"repeatability", test_repeatability}, {"convergence", test_convergence},
        {"invalid_config", test_invalid_config}, {"invalid_input", test_invalid_input},
        {"boundaries", test_boundaries}, {"hydro_terms", test_hydro_terms},
        {"coupled_mass", test_coupled_mass}, {"center_offset_mass", test_center_offset_mass},
        {"free_rotation_translation", test_free_rotation_translation}, {"free_coupled_energy", test_free_coupled_energy},
        {"all_hydro_bases", test_all_hydro_bases}
    };
    try {
        bool selected = false;
        for (const auto& entry : tests) {
            if (argc > 1 && entry.first != argv[1]) continue;
            selected = true;
            entry.second();
            std::cout << "PASS " << entry.first << '\n';
        }
        require(selected, "Unknown test selection");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}

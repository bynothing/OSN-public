#include "oceansim_kernel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>

namespace {
using Vector3 = std::array<double, 3>;
using Vector6 = std::array<double, 6>;
using DynamicState = std::array<double, 13>;
using Matrix6 = std::array<double, 36>;
thread_local std::array<char, 256> error_message{};

int32_t result_error(int32_t code, const char* message) {
    std::snprintf(error_message.data(), error_message.size(), "%s", message);
    return code;
}

int32_t result_ok() {
    error_message[0] = '\0';
    return OSN_OK;
}

template <typename Container>
bool all_finite(const Container& values) {
    for (double value : values) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

Vector3 cross_product(const Vector3& first, const Vector3& second) {
    return {first[1] * second[2] - first[2] * second[1],
            first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0]};
}

std::array<double, 9> rotation(const DynamicState& state) {
    double norm_squared = 0;
    for (size_t component = 9; component < 13; ++component) norm_squared += state[component] * state[component];
    if (!std::isfinite(norm_squared) || norm_squared < 1e-20) throw std::runtime_error("Invalid orientation norm");
    const double inverse_norm = 1.0 / std::sqrt(norm_squared);
    const double scalar = state[9] * inverse_norm;
    const double first = state[10] * inverse_norm;
    const double second = state[11] * inverse_norm;
    const double third = state[12] * inverse_norm;
    return {1 - 2 * (second * second + third * third), 2 * (first * second - scalar * third), 2 * (first * third + scalar * second),
            2 * (first * second + scalar * third), 1 - 2 * (first * first + third * third), 2 * (second * third - scalar * first),
            2 * (first * third - scalar * second), 2 * (second * third + scalar * first), 1 - 2 * (first * first + second * second)};
}

bool cholesky(const Matrix6& matrix, Matrix6& lower) {
    lower.fill(0);
    double scale = 0;
    for (size_t axis = 0; axis < 6; ++axis) scale = std::max(scale, std::abs(matrix[axis * 6 + axis]));
    if (!(scale > 0) || !all_finite(matrix)) return false;
    for (size_t row = 0; row < 6; ++row) {
        for (size_t column = 0; column <= row; ++column) {
            if (std::abs(matrix[row * 6 + column] - matrix[column * 6 + row]) > scale * 1e-10) return false;
            double residual = matrix[row * 6 + column];
            for (size_t inner = 0; inner < column; ++inner) residual -= lower[row * 6 + inner] * lower[column * 6 + inner];
            if (row == column) {
                if (!std::isfinite(residual) || residual <= scale * 1e-12) return false;
                lower[row * 6 + column] = std::sqrt(residual);
            } else {
                lower[row * 6 + column] = residual / lower[column * 6 + column];
            }
        }
    }
    return true;
}

Vector6 solve(const Matrix6& lower, const Vector6& right) {
    Vector6 temporary{}, solution{};
    for (size_t row = 0; row < 6; ++row) {
        double value = right[row];
        for (size_t column = 0; column < row; ++column) value -= lower[row * 6 + column] * temporary[column];
        temporary[row] = value / lower[row * 6 + row];
    }
    for (int row = 5; row >= 0; --row) {
        double value = temporary[static_cast<size_t>(row)];
        for (size_t column = static_cast<size_t>(row) + 1; column < 6; ++column) value -= lower[column * 6 + static_cast<size_t>(row)] * solution[column];
        solution[static_cast<size_t>(row)] = value / lower[static_cast<size_t>(row) * 6 + static_cast<size_t>(row)];
    }
    return solution;
}

struct Instance {
    OsnConfig config{};
    Matrix6 mass{}, lower{};
    DynamicState values{};
    Vector6 applied{};
    uint64_t step_index = 0;
    int32_t failure_code = OSN_OK;
    bool initialized = false;
    bool model_extension = false;
    uint32_t active_mask = 63;
    OsnEnvironmentInput environment{1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
    // Local linear field of the last step (osn_step_field). It stays in force until the next step, so the
    // acceleration reported for the committed state includes it; a step given without a field clears it.
    // While inactive, every path computes exactly what it did before the field existed.
    OsnFieldInput field{};
    bool field_active = false;
    // Cross-flow strips (osn_set_strips). With count == 0, or in a step without a current gradient, nothing changes.
    OsnStripModel strips{};

    int32_t initialize(const OsnConfig& candidate, const OsnModelOptions* model = nullptr) {
        if (initialized) return result_error(OSN_INVALID_STATE, "Instance is already initialized");
        if (candidate.abi_version != OSN_ABI_VERSION || candidate.schema_version != OSN_SCHEMA_VERSION) return result_error(OSN_ABI_MISMATCH, "Config ABI or schema mismatch");
        if (!std::isfinite(candidate.step_seconds) || candidate.step_seconds <= 0 || candidate.step_seconds > 1 ||
            !std::isfinite(candidate.mass_kg) || candidate.mass_kg <= 0 ||
            !std::isfinite(candidate.volume_m3) || candidate.volume_m3 < 0 ||
            !std::isfinite(candidate.density_kg_m3) || candidate.density_kg_m3 <= 0 ||
            !std::isfinite(candidate.gravity_m_s2) || candidate.gravity_m_s2 <= 0 ||
            !std::isfinite(candidate.linear_speed_limit_m_s) || candidate.linear_speed_limit_m_s <= 0 ||
            !std::isfinite(candidate.angular_speed_limit_rad_s) || candidate.angular_speed_limit_rad_s <= 0 ||
            candidate.reserved != 0 || candidate.hydro_term_count > OSN_MAX_HYDRO_TERMS) return result_error(OSN_INVALID_CONFIG, "Invalid scalar or term count");
        if (!all_finite(candidate.inertia_cg_kg_m2) || !all_finite(candidate.center_gravity_m) || !all_finite(candidate.center_buoyancy_m) ||
            !all_finite(candidate.added_mass) || !all_finite(candidate.linear_damping) || !all_finite(candidate.quadratic_damping) ||
            !all_finite(candidate.initial_position_ned_m) || !all_finite(candidate.initial_orientation_wxyz) ||
            !all_finite(candidate.initial_velocity_body) || !all_finite(candidate.command_limits) || !all_finite(candidate.region_extents_m)) return result_error(OSN_INVALID_CONFIG, "Config contains a nonfinite value");
        for (size_t axis = 0; axis < 3; ++axis) {
            if (candidate.inertia_cg_kg_m2[axis] <= 0 || candidate.region_extents_m[axis] <= 0) return result_error(OSN_INVALID_CONFIG, "Inertia and region extents must be positive");
        }
        for (size_t axis = 0; axis < 6; ++axis) {
            if (candidate.command_limits[axis] <= 0 || candidate.linear_damping[axis * 6 + axis] < 0 || candidate.quadratic_damping[axis * 6 + axis] < 0) return result_error(OSN_INVALID_CONFIG, "Invalid command limits or damping diagonal");
        }
        for (uint32_t index = 0; index < candidate.hydro_term_count; ++index) {
            const auto& term = candidate.hydro_terms[index];
            if (term.output_axis >= 6 || term.first_axis >= 6 || term.second_axis >= 6 || term.basis > OSN_HYDRO_ABSOLUTE_TRANSVERSE_PRODUCT || !std::isfinite(term.coefficient)) return result_error(OSN_INVALID_CONFIG, "Invalid hydrodynamic term");
        }
        double quaternion_norm = 0;
        for (double component : candidate.initial_orientation_wxyz) quaternion_norm += component * component;
        if (!std::isfinite(quaternion_norm) || std::abs(quaternion_norm - 1.0) > 1e-6) return result_error(OSN_INVALID_CONFIG, "Initial quaternion must be unit length");
        Matrix6 candidate_mass{};
        const Vector3 center{candidate.center_gravity_m[0], candidate.center_gravity_m[1], candidate.center_gravity_m[2]};
        const double center_squared = center[0] * center[0] + center[1] * center[1] + center[2] * center[2];
        const std::array<double, 9> skew{0, -center[2], center[1], center[2], 0, -center[0], -center[1], center[0], 0};
        for (size_t row = 0; row < 6; ++row) {
            for (size_t column = 0; column < 6; ++column) candidate_mass[row * 6 + column] = candidate.added_mass[row * 6 + column];
        }
        for (size_t row = 0; row < 3; ++row) {
            candidate_mass[row * 6 + row] += candidate.mass_kg;
            for (size_t column = 0; column < 3; ++column) {
                candidate_mass[row * 6 + column + 3] -= candidate.mass_kg * skew[row * 3 + column];
                candidate_mass[(row + 3) * 6 + column] += candidate.mass_kg * skew[row * 3 + column];
                candidate_mass[(row + 3) * 6 + column + 3] += candidate.mass_kg * ((row == column ? center_squared : 0) - center[row] * center[column]);
            }
            candidate_mass[(row + 3) * 6 + row + 3] += candidate.inertia_cg_kg_m2[row];
        }
        Matrix6 candidate_lower{};
        if (!cholesky(candidate_mass, candidate_lower)) return result_error(OSN_INVALID_CONFIG, "Total mass matrix must be symmetric positive definite");
        uint32_t mask=63;
        if(model) {
            if(model->version!=1 || model->mode>OSN_MODEL_VERTICAL || !all_finite(model->initial_current_ned_m_s))
                return result_error(OSN_INVALID_CONFIG,"Unsupported model extension");
            constexpr uint32_t masks[]={63,4,32,35,21};
            mask=masks[model->mode];
            for(size_t i=0;i<6;++i) if(!(mask&(1u<<i)) && candidate.initial_velocity_body[i]!=0)
                return result_error(OSN_INVALID_CONFIG,"Inactive reduced-model velocity must be zero");
            const auto& q=candidate.initial_orientation_wxyz;
            const bool depth=model->mode==OSN_MODEL_DEPTH;
            const bool horizontal=model->mode==OSN_MODEL_HEADING || model->mode==OSN_MODEL_HORIZONTAL;
            const bool vertical=model->mode==OSN_MODEL_VERTICAL;
            if((depth && (q[1]!=0 || q[2]!=0 || q[3]!=0)) || (horizontal && (q[1]!=0 || q[2]!=0)) || (vertical && (q[1]!=0 || q[3]!=0)))
                return result_error(OSN_INVALID_CONFIG,"Initial attitude violates reduced-model plane constraints");
            Matrix6 projected=candidate_mass;
            double scale=1;
            for(size_t i=0;i<6;++i) scale=std::max(scale,candidate_mass[i*6+i]);
            for(size_t r=0;r<6;++r) for(size_t c=0;c<6;++c)
                if(!(mask&(1u<<r)) || !(mask&(1u<<c))) projected[r*6+c]=r==c?scale:0;
            if(!cholesky(projected,candidate_lower)) return result_error(OSN_INVALID_CONFIG,"Reduced mass matrix must be positive definite");
        }
        DynamicState candidate_values{};
        for (size_t axis = 0; axis < 6; ++axis) candidate_values[axis] = candidate.initial_velocity_body[axis];
        for (size_t axis = 0; axis < 3; ++axis) candidate_values[axis + 6] = candidate.initial_position_ned_m[axis];
        for (size_t axis = 0; axis < 4; ++axis) candidate_values[axis + 9] = candidate.initial_orientation_wxyz[axis] / std::sqrt(quaternion_norm);
        config = candidate;
        const int32_t bounds = check_bounds(candidate_values);
        if (bounds != OSN_OK) return result_error(OSN_INVALID_CONFIG, "Initial state exceeds model limits");
        mass = candidate_mass;
        lower = candidate_lower;
        values = candidate_values;
        model_extension=model!=nullptr;
        active_mask=mask;
        environment={1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
        if(model) std::copy(std::begin(model->initial_current_ned_m_s),std::end(model->initial_current_ned_m_s),environment.current_ned_m_s);
        try {
            const DynamicState initial_derivative = derivative(values, applied);
            if (!all_finite(initial_derivative)) return result_error(OSN_INVALID_CONFIG, "Initial derivative is nonfinite");
        } catch (const std::exception&) {
            return result_error(OSN_INVALID_CONFIG, "Initial model evaluation failed");
        }
        initialized = true;
        return result_ok();
    }

    int32_t check_bounds(const DynamicState& candidate) const {
        if (!all_finite(candidate)) return OSN_NUMERIC_FAILURE;
        double linear_squared = 0, angular_squared = 0;
        for (size_t axis = 0; axis < 3; ++axis) {
            linear_squared += candidate[axis] * candidate[axis];
            angular_squared += candidate[axis + 3] * candidate[axis + 3];
            if (std::abs(candidate[axis + 6] - config.initial_position_ned_m[axis]) > config.region_extents_m[axis] * 0.5) return OSN_OUT_OF_BOUNDS;
        }
        if (linear_squared > config.linear_speed_limit_m_s * config.linear_speed_limit_m_s || angular_squared > config.angular_speed_limit_rad_s * config.angular_speed_limit_rad_s) return OSN_OUT_OF_BOUNDS;
        return OSN_OK;
    }

    DynamicState derivative(const DynamicState& current, const Vector6& force, double stage_time=0) const {
        const auto orientation = rotation(current);
        Vector6 momentum{}, right{}, relative{}, rigid_momentum{}, added_momentum{};
        Vector3 water_body{}, water_rate{}, water_acceleration{};
        const Vector3 angular{current[3], current[4], current[5]};
        for(size_t i=0;i<6;++i) relative[i]=current[i];
        if(model_extension) {
            if(field_active && (field.flags&OSN_FIELD_GRADIENT)) {
                // current(p) = current + G (p - origin); water acceleration = d/dt + G v (v: vehicle velocity in NED).
                Vector3 velocity_ned{}, water_ned{}, rate_ned{};
                for(size_t row=0;row<3;++row) for(size_t column=0;column<3;++column) velocity_ned[row]+=orientation[row*3+column]*current[column];
                for(size_t ned=0;ned<3;++ned) {
                    double offset=0, convective=0;
                    for(size_t axis=0;axis<3;++axis) {
                        offset+=field.current_gradient_per_s[ned*3+axis]*(current[6+axis]-field.origin_ned_m[axis]);
                        convective+=field.current_gradient_per_s[ned*3+axis]*velocity_ned[axis];
                    }
                    water_ned[ned]=environment.current_ned_m_s[ned]+stage_time*environment.current_rate_ned_m_s2[ned]+offset;
                    rate_ned[ned]=environment.current_rate_ned_m_s2[ned]+convective;
                }
                for(size_t body=0;body<3;++body) for(size_t ned=0;ned<3;++ned) {
                    water_body[body]+=orientation[ned*3+body]*water_ned[ned];
                    water_rate[body]+=orientation[ned*3+body]*rate_ned[ned];
                }
            } else {
                for(size_t body=0;body<3;++body) for(size_t ned=0;ned<3;++ned) {
                    water_body[body]+=orientation[ned*3+body]*(environment.current_ned_m_s[ned]+stage_time*environment.current_rate_ned_m_s2[ned]);
                    water_rate[body]+=orientation[ned*3+body]*environment.current_rate_ned_m_s2[ned];
                }
            }
            water_acceleration=water_rate;                    // in the body frame, before the rotating-frame term is removed
            const auto rotating=cross_product(angular,water_body);
            for(size_t i=0;i<3;++i) {relative[i]-=water_body[i];water_rate[i]-=rotating[i];}
        }
        for (size_t row = 0; row < 6; ++row) {
            for (size_t column = 0; column < 6; ++column) {
                momentum[row] += mass[row * 6 + column] * current[column];
                right[row] -= config.linear_damping[row * 6 + column] * relative[column];
                right[row] -= config.quadratic_damping[row * 6 + column] * relative[column] * std::abs(relative[column]);
                if(model_extension) {
                    rigid_momentum[row]+=(mass[row*6+column]-config.added_mass[row*6+column])*current[column];
                    added_momentum[row]+=config.added_mass[row*6+column]*relative[column];
                    if(column<3) right[row]+=config.added_mass[row*6+column]*water_rate[column];
                }
            }
            right[row] += force[row];
            if(model_extension) right[row]+=environment.external_force_moment[row];
        }
        const Vector3 linear{current[0], current[1], current[2]};
        const Vector3 linear_momentum{momentum[0], momentum[1], momentum[2]}, angular_momentum{momentum[3], momentum[4], momentum[5]};
        Vector3 coriolis_force = cross_product(angular, linear_momentum);
        Vector3 coupling_torque = cross_product(linear, linear_momentum);
        Vector3 coriolis_torque = cross_product(angular, angular_momentum);
        if(model_extension) {
            coriolis_force={};coupling_torque={};coriolis_torque={};
            const auto accumulate=[&](const Vector6& p,const Vector3& velocity) {
                const Vector3 first{p[0],p[1],p[2]},second{p[3],p[4],p[5]};
                const auto cf=cross_product(angular,first),ct=cross_product(velocity,first),cr=cross_product(angular,second);
                for(size_t i=0;i<3;++i){coriolis_force[i]+=cf[i];coupling_torque[i]+=ct[i];coriolis_torque[i]+=cr[i];}
            };
            accumulate(rigid_momentum,linear);
            accumulate(added_momentum,Vector3{relative[0],relative[1],relative[2]});
        }
        const double weight = config.mass_kg * config.gravity_m_s2;
        double density = config.density_kg_m3;
        if(field_active && (field.flags&OSN_FIELD_DENSITY)) density = field.density_kg_m3 + field.density_gradient_kg_m4 * (current[8] - field.origin_ned_m[2]);
        const double buoyancy = config.volume_m3 * density * config.gravity_m_s2;
        Vector3 body_weight{}, body_buoyancy{};
        for (size_t axis = 0; axis < 3; ++axis) {
            body_weight[axis] = orientation[6 + axis] * weight;
            body_buoyancy[axis] = -orientation[6 + axis] * buoyancy;
        }
        const Vector3 gravity_center{config.center_gravity_m[0], config.center_gravity_m[1], config.center_gravity_m[2]};
        const Vector3 buoyancy_center{config.center_buoyancy_m[0], config.center_buoyancy_m[1], config.center_buoyancy_m[2]};
        const Vector3 gravity_torque = cross_product(gravity_center, body_weight);
        const Vector3 buoyancy_torque = cross_product(buoyancy_center, body_buoyancy);
        for (size_t axis = 0; axis < 3; ++axis) {
            right[axis] += body_weight[axis] + body_buoyancy[axis] - coriolis_force[axis];
            right[axis + 3] += gravity_torque[axis] + buoyancy_torque[axis] - coupling_torque[axis] - coriolis_torque[axis];
        }
        if(field_active && (field.flags&OSN_FIELD_FLUID_ACCELERATION)) {
            const double displaced = density * config.volume_m3;      // force of the accelerating displaced water
            for (size_t axis = 0; axis < 3; ++axis) right[axis] += displaced * water_acceleration[axis];
        }
        if(strips.count && field_active && (field.flags&OSN_FIELD_GRADIENT)) {
            // Current difference per metre along the hull axis: G (R e_x) in NED, its body y and z components.
            Vector3 along{};
            for(size_t ned=0;ned<3;++ned) for(size_t axis=0;axis<3;++axis) along[ned]+=field.current_gradient_per_s[ned*3+axis]*orientation[axis*3];
            double slope_y=0, slope_z=0;
            for(size_t ned=0;ned<3;++ned) {slope_y+=orientation[ned*3+1]*along[ned];slope_z+=orientation[ned*3+2]*along[ned];}
            for(uint32_t index=0;index<strips.count;++index) {
                const double station=strips.station_x_m[index];
                const double area=0.5*strips.drag_coefficient*strips.width_m[index]*strips.length_m[index];
                const double cy=relative[1]+current[5]*station, cz=relative[2]-current[4]*station;
                const double ay=cy-slope_y*station, az=cz-slope_z*station;
                const double sheared=std::hypot(ay,az), uniform=std::hypot(cy,cz);
                const double fy=-density*area*(sheared*ay-uniform*cy), fz=-density*area*(sheared*az-uniform*cz);
                right[1]+=fy;right[2]+=fz;right[4]-=station*fz;right[5]+=station*fy;
            }
        }
        const double transverse = std::hypot(relative[1], relative[2]);
        for (uint32_t index = 0; index < config.hydro_term_count; ++index) {
            const auto& term = config.hydro_terms[index];
            const double first = relative[term.first_axis], second = relative[term.second_axis];
            double basis = 0;
            switch (term.basis) {
                case OSN_HYDRO_LINEAR: basis = first; break;
                case OSN_HYDRO_PRODUCT: basis = first * second; break;
                case OSN_HYDRO_ABS_PRODUCT: basis = first * std::abs(second); break;
                case OSN_HYDRO_TRANSVERSE_PRODUCT: basis = first * transverse; break;
                case OSN_HYDRO_SIGNED_TRANSVERSE_PRODUCT: basis = (first > 0 ? 1.0 : first < 0 ? -1.0 : 0.0) * std::abs(second) * transverse; break;
                case OSN_HYDRO_ABSOLUTE_TRANSVERSE_PRODUCT: basis = std::abs(first) * transverse; break;
                default: throw std::runtime_error("Unsupported hydrodynamic basis");
            }
            right[term.output_axis] += term.coefficient * basis;
        }
        for(size_t i=0;i<6;++i) if(!(active_mask&(1u<<i))) right[i]=0;
        const Vector6 acceleration = solve(lower, right);
        DynamicState change{};
        for (size_t axis = 0; axis < 6; ++axis) change[axis] = acceleration[axis];
        for (size_t row = 0; row < 3; ++row) {
            for (size_t column = 0; column < 3; ++column) change[row + 6] += orientation[row * 3 + column] * current[column];
        }
        const double scalar = current[9], first = current[10], second = current[11], third = current[12];
        change[9] = -0.5 * (first * angular[0] + second * angular[1] + third * angular[2]);
        change[10] = 0.5 * (scalar * angular[0] + second * angular[2] - third * angular[1]);
        change[11] = 0.5 * (scalar * angular[1] + third * angular[0] - first * angular[2]);
        change[12] = 0.5 * (scalar * angular[2] + first * angular[1] - second * angular[0]);
        if (!all_finite(change)) throw std::runtime_error("Nonfinite derivative");
        return change;
    }

    int32_t advance(const OsnInput& input, const OsnEnvironmentInput* water=nullptr, const OsnFieldInput* local=nullptr) {
        if (!initialized || failure_code != OSN_OK) return result_error(OSN_INVALID_STATE, "Instance is not ready for stepping");
        if (input.schema_version != OSN_SCHEMA_VERSION || input.reserved != 0) return result_error(OSN_ABI_MISMATCH, "Input schema mismatch");
        if (step_index == std::numeric_limits<uint64_t>::max() || input.target_step != step_index + 1) return result_error(OSN_SEQUENCE_ERROR, "Command must target exactly the next step");
        Vector6 force{};
        for (size_t axis = 0; axis < 6; ++axis) {
            if (!std::isfinite(input.force_moment[axis]) || std::abs(input.force_moment[axis]) > config.command_limits[axis]) return result_error(OSN_INVALID_COMMAND, "Command is nonfinite or exceeds configured limit");
            force[axis] = input.force_moment[axis];
            // Physical actuator outputs may include constraint reactions. Direct
            // unconstrained user commands still reject inactive-axis input.
            if(!water && !(active_mask&(1u<<axis)) && force[axis]!=0) return result_error(OSN_INVALID_COMMAND,"Command targets an inactive reduced-model axis");
        }
        const auto previous_environment=environment;
        const auto previous_field=field;
        const bool previous_field_active=field_active;
        const auto restore=[&] { environment=previous_environment; field=previous_field; field_active=previous_field_active; };
        if(water) {
            if(!model_extension || water->version!=1 || water->reserved || !all_finite(water->current_ned_m_s) ||
                !all_finite(water->current_rate_ned_m_s2) || !all_finite(water->external_force_moment))
                return result_error(OSN_INVALID_COMMAND,"Invalid environment input or model extension not initialized");
            environment=*water;
        }
        if(local) {
            if(!water || local->version!=1 || (local->flags&~7u) || !all_finite(local->origin_ned_m) || !all_finite(local->current_gradient_per_s) ||
                !std::isfinite(local->density_kg_m3) || !std::isfinite(local->density_gradient_kg_m4) ||
                ((local->flags&OSN_FIELD_DENSITY) && local->density_kg_m3<=0)) {
                environment=previous_environment;
                return result_error(OSN_INVALID_COMMAND,"Invalid local field input");
            }
            field=*local;
            field_active=true;
        } else {
            field_active=false;                               // a step without a field ends the previous one
        }
        try {
            const double step = config.step_seconds;
            const DynamicState first = derivative(values, force);
            DynamicState temporary{};
            for (size_t index = 0; index < values.size(); ++index) temporary[index] = values[index] + 0.5 * step * first[index];
            const DynamicState second = derivative(temporary, force,0.5*step);
            for (size_t index = 0; index < values.size(); ++index) temporary[index] = values[index] + 0.5 * step * second[index];
            const DynamicState third = derivative(temporary, force,0.5*step);
            for (size_t index = 0; index < values.size(); ++index) temporary[index] = values[index] + step * third[index];
            const DynamicState fourth = derivative(temporary, force,step);
            DynamicState candidate{};
            for (size_t index = 0; index < values.size(); ++index) candidate[index] = values[index] + step * (first[index] + 2 * second[index] + 2 * third[index] + fourth[index]) / 6.0;
            double quaternion_norm = 0;
            for (size_t index = 9; index < 13; ++index) quaternion_norm += candidate[index] * candidate[index];
            if (!std::isfinite(quaternion_norm) || quaternion_norm < 1e-20) throw std::runtime_error("Invalid integrated orientation");
            for (size_t index = 9; index < 13; ++index) candidate[index] /= std::sqrt(quaternion_norm);
            const int32_t bounds = check_bounds(candidate);
            if (bounds != OSN_OK) {
                failure_code = bounds;
                restore();
                return result_error(bounds, "Proposed state exceeds model bounds or is nonfinite; last valid state retained");
            }
            const DynamicState candidate_derivative = derivative(candidate, force,step);
            if (!all_finite(candidate_derivative)) throw std::runtime_error("Invalid final derivative");
            values = candidate;
            applied = force;
            if(model_extension) for(size_t i=0;i<3;++i) environment.current_ned_m_s[i]+=step*environment.current_rate_ned_m_s2[i];
            ++step_index;
            return result_ok();
        } catch (const std::exception&) {
            restore();
            failure_code = OSN_NUMERIC_FAILURE;
            return result_error(OSN_NUMERIC_FAILURE, "Numerical integration failed; last valid state retained");
        }
    }

    OsnState snapshot() const {
        OsnState output{};
        output.schema_version = OSN_SCHEMA_VERSION;
        output.failure_code = static_cast<uint32_t>(failure_code);
        output.step_index = step_index;
        output.simulation_time_s = static_cast<double>(step_index) * config.step_seconds;
        for (size_t axis = 0; axis < 6; ++axis) {
            output.velocity_body[axis] = values[axis];
            output.applied_force_moment[axis] = applied[axis];
        }
        for (size_t axis = 0; axis < 3; ++axis) output.position_ned_m[axis] = values[axis + 6];
        for (size_t axis = 0; axis < 4; ++axis) output.orientation_wxyz[axis] = values[axis + 9];
        const auto orientation = rotation(values);
        for (size_t row = 0; row < 3; ++row) {
            for (size_t column = 0; column < 3; ++column) output.velocity_ned_m_s[row] += orientation[row * 3 + column] * values[column];
        }
        output.euler_rpy_rad[0] = std::atan2(orientation[7], orientation[8]);
        output.euler_rpy_rad[1] = std::asin(std::clamp(-orientation[6], -1.0, 1.0));
        output.euler_rpy_rad[2] = std::atan2(orientation[3], orientation[0]);
        const DynamicState change = derivative(values, applied);
        for (size_t axis = 0; axis < 6; ++axis) output.acceleration_body[axis] = change[axis];
        return output;
    }
};

std::mutex instances_mutex;
std::unordered_map<OsnHandle, std::unique_ptr<Instance>> instances;
OsnHandle next_handle = 1;

template <typename Operation>
int32_t guarded(Operation operation) noexcept {
    try {
        std::lock_guard<std::mutex> lock(instances_mutex);
        return operation();
    } catch (const std::exception&) {
        return result_error(OSN_INTERNAL_ERROR, "Unhandled native operation failure");
    } catch (...) {
        return result_error(OSN_INTERNAL_ERROR, "Unknown native operation failure");
    }
}

static_assert(std::is_standard_layout<OsnConfig>::value, "Config must have C-compatible layout");
static_assert(sizeof(OsnHydroTerm) == 24, "Unexpected hydrodynamic term layout");
static_assert(sizeof(OsnInput) == 64, "Unexpected input layout");
static_assert(sizeof(OsnState) == 272, "Unexpected state layout");
}

extern "C" {
int32_t OSN_CALL osn_get_abi(OsnAbiInfo* info, uint32_t info_bytes) {
    if (info == nullptr || info_bytes != sizeof(OsnAbiInfo)) return result_error(OSN_INVALID_ARGUMENT, "ABI output buffer size mismatch");
    *info = {OSN_ABI_VERSION, OSN_SCHEMA_VERSION, static_cast<uint32_t>(sizeof(OsnConfig)), static_cast<uint32_t>(sizeof(OsnInput)), static_cast<uint32_t>(sizeof(OsnState)), static_cast<uint32_t>(sizeof(OsnHydroTerm)), static_cast<uint32_t>(sizeof(void*)), OSN_MAX_HYDRO_TERMS};
    return result_ok();
}

int32_t OSN_CALL osn_create(uint32_t abi_version, OsnHandle* handle) {
    if (handle == nullptr) return result_error(OSN_INVALID_ARGUMENT, "Handle output is required");
    *handle = 0;
    if (abi_version != OSN_ABI_VERSION) return result_error(OSN_ABI_MISMATCH, "Requested ABI is unsupported");
    return guarded([&]() -> int32_t {
        if (next_handle == 0) return result_error(OSN_INTERNAL_ERROR, "Handle space exhausted");
        const OsnHandle candidate = next_handle++;
        instances.emplace(candidate, std::make_unique<Instance>());
        *handle = candidate;
        return result_ok();
    });
}

int32_t OSN_CALL osn_initialize(OsnHandle handle, const OsnConfig* config, uint32_t config_bytes) {
    if (config == nullptr || config_bytes != sizeof(OsnConfig)) return result_error(OSN_INVALID_ARGUMENT, "Config buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found = instances.find(handle);
        if (found == instances.end()) return result_error(OSN_INVALID_HANDLE, "Unknown or destroyed handle");
        return found->second->initialize(*config);
    });
}

int32_t OSN_CALL osn_step(OsnHandle handle, const OsnInput* input, uint32_t input_bytes) {
    if (input == nullptr || input_bytes != sizeof(OsnInput)) return result_error(OSN_INVALID_ARGUMENT, "Input buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found = instances.find(handle);
        if (found == instances.end()) return result_error(OSN_INVALID_HANDLE, "Unknown or destroyed handle");
        return found->second->advance(*input);
    });
}

int32_t OSN_CALL osn_initialize_model(OsnHandle handle,const OsnConfig* config,uint32_t config_bytes,const OsnModelOptions* options,uint32_t options_bytes) {
    if(!config || config_bytes!=sizeof(*config) || !options || options_bytes!=sizeof(*options)) return result_error(OSN_INVALID_ARGUMENT,"Model configuration buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found=instances.find(handle);
        if(found==instances.end()) return result_error(OSN_INVALID_HANDLE,"Unknown or destroyed handle");
        return found->second->initialize(*config,options);
    });
}

int32_t OSN_CALL osn_step_environment(OsnHandle handle,const OsnInput* input,uint32_t input_bytes,const OsnEnvironmentInput* environment,uint32_t environment_bytes) {
    if(!input || input_bytes!=sizeof(*input) || !environment || environment_bytes!=sizeof(*environment)) return result_error(OSN_INVALID_ARGUMENT,"Environment input buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found=instances.find(handle);
        if(found==instances.end()) return result_error(OSN_INVALID_HANDLE,"Unknown or destroyed handle");
        return found->second->advance(*input,environment);
    });
}

int32_t OSN_CALL osn_step_field(OsnHandle handle,const OsnInput* input,uint32_t input_bytes,const OsnEnvironmentInput* environment,uint32_t environment_bytes,const OsnFieldInput* field,uint32_t field_bytes) {
    if(!input || input_bytes!=sizeof(*input) || !environment || environment_bytes!=sizeof(*environment) || !field || field_bytes!=sizeof(*field))
        return result_error(OSN_INVALID_ARGUMENT,"Field input buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found=instances.find(handle);
        if(found==instances.end()) return result_error(OSN_INVALID_HANDLE,"Unknown or destroyed handle");
        return found->second->advance(*input,environment,field);
    });
}

int32_t OSN_CALL osn_set_strips(OsnHandle handle,const OsnStripModel* strips,uint32_t strips_bytes) {
    if(!strips || strips_bytes!=sizeof(*strips)) return result_error(OSN_INVALID_ARGUMENT,"Strip model buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found=instances.find(handle);
        if(found==instances.end()) return result_error(OSN_INVALID_HANDLE,"Unknown or destroyed handle");
        if(!found->second->initialized || !found->second->model_extension) return result_error(OSN_INVALID_STATE,"Strips need an instance initialized with the model extension");
        bool valid=strips->version==1 && strips->count<=OSN_MAX_STRIPS && std::isfinite(strips->drag_coefficient) && strips->drag_coefficient>=0;
        for(uint32_t index=0;valid && index<strips->count;++index)
            valid=std::isfinite(strips->station_x_m[index]) && std::isfinite(strips->width_m[index]) && std::isfinite(strips->length_m[index]) &&
                strips->width_m[index]>0 && strips->length_m[index]>0;
        if(!valid) return result_error(OSN_INVALID_CONFIG,"Invalid strip model");
        found->second->strips=*strips;
        return result_ok();
    });
}

int32_t OSN_CALL osn_get_state(OsnHandle handle, OsnState* state, uint32_t state_bytes) {
    if (state == nullptr || state_bytes != sizeof(OsnState)) return result_error(OSN_INVALID_ARGUMENT, "State buffer size mismatch");
    return guarded([&]() -> int32_t {
        const auto found = instances.find(handle);
        if (found == instances.end()) return result_error(OSN_INVALID_HANDLE, "Unknown or destroyed handle");
        if (!found->second->initialized) return result_error(OSN_INVALID_STATE, "Instance has not been initialized");
        *state = found->second->snapshot();
        return result_ok();
    });
}

int32_t OSN_CALL osn_destroy(OsnHandle handle) {
    return guarded([&]() -> int32_t {
        if (instances.erase(handle) == 0) return result_error(OSN_INVALID_HANDLE, "Unknown or already destroyed handle");
        return result_ok();
    });
}

int32_t OSN_CALL osn_last_error(char* buffer, uint32_t capacity, uint32_t* required_bytes) {
    if (required_bytes == nullptr) return OSN_INVALID_ARGUMENT;
    const uint32_t required = static_cast<uint32_t>(std::strlen(error_message.data()) + 1);
    *required_bytes = required;
    if (buffer == nullptr || capacity < required) return OSN_BUFFER_TOO_SMALL;
    std::memcpy(buffer, error_message.data(), required);
    return OSN_OK;
}
}

#ifndef OCEANSIM_KERNEL_H
#define OCEANSIM_KERNEL_H

#include <stdint.h>

#if defined(_WIN32)
#if defined(OSN_BUILDING_LIBRARY)
#define OSN_API __declspec(dllexport)
#else
#define OSN_API __declspec(dllimport)
#endif
#define OSN_CALL __cdecl
#else
#define OSN_API __attribute__((visibility("default")))
#define OSN_CALL
#endif

#define OSN_ABI_VERSION 1u
#define OSN_SCHEMA_VERSION 1u
#define OSN_MAX_HYDRO_TERMS 128u

#ifdef __cplusplus
extern "C" {
#endif

typedef uint64_t OsnHandle;

typedef enum OsnResult {
    OSN_OK = 0,
    OSN_INVALID_ARGUMENT = 1,
    OSN_ABI_MISMATCH = 2,
    OSN_INVALID_HANDLE = 3,
    OSN_INVALID_STATE = 4,
    OSN_INVALID_CONFIG = 5,
    OSN_INVALID_COMMAND = 6,
    OSN_NUMERIC_FAILURE = 7,
    OSN_OUT_OF_BOUNDS = 8,
    OSN_SEQUENCE_ERROR = 9,
    OSN_INTERNAL_ERROR = 10,
    OSN_BUFFER_TOO_SMALL = 11
} OsnResult;

typedef enum OsnHydroBasis {
    OSN_HYDRO_LINEAR = 0,
    OSN_HYDRO_PRODUCT = 1,
    OSN_HYDRO_ABS_PRODUCT = 2,
    OSN_HYDRO_TRANSVERSE_PRODUCT = 3,
    OSN_HYDRO_SIGNED_TRANSVERSE_PRODUCT = 4,
    OSN_HYDRO_ABSOLUTE_TRANSVERSE_PRODUCT = 5
} OsnHydroBasis;

#pragma pack(push, 8)
typedef struct OsnHydroTerm {
    uint32_t output_axis;
    uint32_t basis;
    uint32_t first_axis;
    uint32_t second_axis;
    double coefficient;
} OsnHydroTerm;

typedef struct OsnConfig {
    uint32_t abi_version;
    uint32_t schema_version;
    double step_seconds;
    double mass_kg;
    double volume_m3;
    double density_kg_m3;
    double gravity_m_s2;
    double inertia_cg_kg_m2[3];
    double center_gravity_m[3];
    double center_buoyancy_m[3];
    double added_mass[36];
    double linear_damping[36];
    double quadratic_damping[36];
    double initial_position_ned_m[3];
    double initial_orientation_wxyz[4];
    double initial_velocity_body[6];
    double command_limits[6];
    double region_extents_m[3];
    double linear_speed_limit_m_s;
    double angular_speed_limit_rad_s;
    uint32_t hydro_term_count;
    uint32_t reserved;
    OsnHydroTerm hydro_terms[OSN_MAX_HYDRO_TERMS];
} OsnConfig;

typedef struct OsnInput {
    uint32_t schema_version;
    uint32_t reserved;
    uint64_t target_step;
    double force_moment[6];
} OsnInput;

typedef struct OsnState {
    uint32_t schema_version;
    uint32_t failure_code;
    uint64_t step_index;
    double simulation_time_s;
    double position_ned_m[3];
    double orientation_wxyz[4];
    double velocity_body[6];
    double acceleration_body[6];
    double velocity_ned_m_s[3];
    double euler_rpy_rad[3];
    double applied_force_moment[6];
} OsnState;

typedef struct OsnAbiInfo {
    uint32_t abi_version;
    uint32_t schema_version;
    uint32_t config_bytes;
    uint32_t input_bytes;
    uint32_t state_bytes;
    uint32_t hydro_term_bytes;
    uint32_t pointer_bytes;
    uint32_t max_hydro_terms;
} OsnAbiInfo;

/* Optional model extension. Existing v1 layouts and exports remain unchanged.
   Reduced modes impose ideal fixed-axis constraints and solve P^T M P.
   Horizontal: u,v,r with pure yaw. Vertical: u,w,q with pure pitch.
   Depth: w with identity attitude. Heading: r with pure yaw. */
enum OsnModelMode {
    OSN_MODEL_SIX_DOF = 0, OSN_MODEL_DEPTH = 1, OSN_MODEL_HEADING = 2,
    OSN_MODEL_HORIZONTAL = 3, OSN_MODEL_VERTICAL = 4
};
typedef struct OsnModelOptions {
    uint32_t version, mode;
    double initial_current_ned_m_s[3];
} OsnModelOptions;

/* Spatially uniform, irrotational current at the start of this integration
   step, with a constant derivative during the step. External disturbance is
   separate from actuator limits. The derivative is transformed at each RK stage. */
typedef struct OsnEnvironmentInput {
    uint32_t version, reserved;
    double current_ned_m_s[3];
    double current_rate_ned_m_s2[3];
    double external_force_moment[6];
} OsnEnvironmentInput;

/* Optional local linear field around the vehicle for one integration step,
   used with osn_step_field. The current of OsnEnvironmentInput is then the
   value at origin_ned_m at the start of the step, and this structure adds
     - its spatial gradient: current(p) = current + G (p - origin), and the
       convective part of the water acceleration G v, evaluated at each RK stage;
     - the local water density for buoyancy: density + gradient_z (down - origin_z);
     - the force of the accelerating displaced water, density * volume * a_water.
   Each part is switched on by its flag; with flags == 0 the step is identical
   to osn_step_environment. The field stays in force for the state it produced
   (the reported acceleration includes it) and ends with the next step, which
   must bring its own field if it wants one. */
enum OsnFieldFlags {
    OSN_FIELD_GRADIENT = 1, OSN_FIELD_DENSITY = 2, OSN_FIELD_FLUID_ACCELERATION = 4
};
typedef struct OsnFieldInput {
    uint32_t version, flags;
    double origin_ned_m[3];
    double current_gradient_per_s[9];   /* row-major d(current NED) / d(position NED) */
    double density_kg_m3;
    double density_gradient_kg_m4;      /* d(density) / d(down) */
} OsnFieldInput;

/* Optional cross-flow strips along the hull, set once with osn_set_strips
   after initialization. When the current varies along the hull the cross-flow
   drag of each strip is no longer the one implied by the relative velocity at
   the body origin. The strips add the difference only:
       dF_i = -density * k_i * ( |c_i - d_i| (c_i - d_i) - |c_i| c_i ),  k_i = 1/2 Cd width_i length_i
   c_i: cross-flow relative velocity of strip i (body y and z; the value at the
        origin plus the part of the rotation, omega x r_i);
   d_i: current at the strip minus current at the origin, in the body frame
        (y and z), from the gradient of the local field: R^T G R r_i.
   The force acts at r_i = (station_x, 0, 0); its moment is taken about the body
   origin. In uniform flow d_i = 0 and the strips add exactly nothing, so they
   act only in steps given with OSN_FIELD_GRADIENT. count = 0 turns them off. */
enum { OSN_MAX_STRIPS = 64 };
typedef struct OsnStripModel {
    uint32_t version, count;
    double drag_coefficient;
    double station_x_m[OSN_MAX_STRIPS];
    double width_m[OSN_MAX_STRIPS];
    double length_m[OSN_MAX_STRIPS];
} OsnStripModel;
#pragma pack(pop)

OSN_API int32_t OSN_CALL osn_get_abi(OsnAbiInfo* info, uint32_t info_bytes);
OSN_API int32_t OSN_CALL osn_create(uint32_t abi_version, OsnHandle* handle);
OSN_API int32_t OSN_CALL osn_initialize(OsnHandle handle, const OsnConfig* config, uint32_t config_bytes);
OSN_API int32_t OSN_CALL osn_initialize_model(OsnHandle handle, const OsnConfig* config, uint32_t config_bytes, const OsnModelOptions* options, uint32_t options_bytes);
OSN_API int32_t OSN_CALL osn_step(OsnHandle handle, const OsnInput* input, uint32_t input_bytes);
OSN_API int32_t OSN_CALL osn_step_environment(OsnHandle handle, const OsnInput* input, uint32_t input_bytes, const OsnEnvironmentInput* environment, uint32_t environment_bytes);
OSN_API int32_t OSN_CALL osn_step_field(OsnHandle handle, const OsnInput* input, uint32_t input_bytes, const OsnEnvironmentInput* environment, uint32_t environment_bytes, const OsnFieldInput* field, uint32_t field_bytes);
OSN_API int32_t OSN_CALL osn_set_strips(OsnHandle handle, const OsnStripModel* strips, uint32_t strips_bytes);
OSN_API int32_t OSN_CALL osn_get_state(OsnHandle handle, OsnState* state, uint32_t state_bytes);
OSN_API int32_t OSN_CALL osn_destroy(OsnHandle handle);
OSN_API int32_t OSN_CALL osn_last_error(char* buffer, uint32_t capacity, uint32_t* required_bytes);

#ifdef __cplusplus
}
#endif
#endif

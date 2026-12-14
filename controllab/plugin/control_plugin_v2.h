#ifndef OCEANSIM_CONTROL_PLUGIN_V2_H
#define OCEANSIM_CONTROL_PLUGIN_V2_H
#include <stdint.h>
#ifdef _WIN32
#define OCEAN_CALL __cdecl
#ifdef OCEAN_CONTROL_BUILD
#define OCEAN_API __declspec(dllexport)
#else
#define OCEAN_API __declspec(dllimport)
#endif
#else
#define OCEAN_CALL
#define OCEAN_API
#endif
#ifdef __cplusplus
extern "C" {
#endif

/* SI, NED world / FRD body. All structs are caller-owned and size checked.
   One handle owns one independent channel. The host composes channels, maps
   ports and schedules calls. No wall clock, cloud or renderer inside plugins. */
typedef uint64_t OceanControlHandle;
enum { OCEAN_CONTROL_ABI = 2, OCEAN_PID = 1 };
enum { OCEAN_CONTROL_OK = 0, OCEAN_CONTROL_ARGUMENT = 1,
       OCEAN_CONTROL_CONFIG = 2, OCEAN_CONTROL_SEQUENCE = 3,
       OCEAN_CONTROL_NUMERIC = 4, OCEAN_CONTROL_HANDLE = 5 };

typedef struct OceanControlParameters {
    uint32_t abi_version, kind, angular, reserved;
    double dt, kp, ki, kd;
    double output_limit, integral_limit, derivative_filter_seconds, feedforward;
} OceanControlParameters;

typedef struct OceanControlInput {
    uint32_t abi_version, reserved;
    uint64_t source_step;
    double reference, measurement;
} OceanControlInput;

typedef struct OceanControlOutput {
    uint32_t abi_version, saturated;
    uint64_t source_step, parameter_revision;
    double error, proportional, integral, derivative, feedforward;
    double measured_rate, demand, applied;
} OceanControlOutput;

OCEAN_API int OCEAN_CALL ocean_control_create_v2(const OceanControlParameters*, uint32_t, OceanControlHandle*);
/* Validates the complete group before mutation. reset_state is 0 (preserve) or
   1 (clear integral/filter history). Structural dt/kind/angular cannot change. */
OCEAN_API int OCEAN_CALL ocean_control_validate_v2(const OceanControlParameters*, uint32_t);
OCEAN_API int OCEAN_CALL ocean_control_parameters_v2(OceanControlHandle, const OceanControlParameters*, uint32_t, uint32_t reset_state);
OCEAN_API int OCEAN_CALL ocean_control_step_v2(OceanControlHandle, const OceanControlInput*, uint32_t, OceanControlOutput*, uint32_t);
OCEAN_API int OCEAN_CALL ocean_control_reset_v2(OceanControlHandle);
OCEAN_API int OCEAN_CALL ocean_control_destroy_v2(OceanControlHandle);
OCEAN_API int OCEAN_CALL ocean_control_describe_v2(char* utf8, uint32_t capacity, uint32_t* required);

#ifdef __cplusplus
}
#endif
#endif

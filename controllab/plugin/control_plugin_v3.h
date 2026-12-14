#ifndef OCEANSIM_CONTROL_PLUGIN_V3_H
#define OCEANSIM_CONTROL_PLUGIN_V3_H
#include "control_plugin_v2.h"
#ifdef __cplusplus
extern "C" {
#endif
enum { OCEAN_ADVANCED_ABI=3, OCEAN_LQR=2, OCEAN_LQI=3, OCEAN_SMC=4,
       OCEAN_LADRC=5, OCEAN_LINEAR_MPC=6, OCEAN_CASCADE_PID=7, OCEAN_MAX_HORIZON=64 };
/* Scalar generalized-coordinate controller. The linear model is
   mass*y'' + damping*y' = u. Angular channels use shortest-angle errors.
   All parameter slots have declared meanings; only kind-relevant fields are
   presented by the host parameter schema. No pointers cross this ABI. */
typedef struct OceanAdvancedParameters {
    uint32_t abi_version,kind,angular,horizon,max_iterations,reserved[3];
    double dt,mass,damping,output_limit,integral_limit,rate_filter,feedforward;
    double weights[3],input_weight,sliding_lambda,sliding_gain,boundary;
    double control_bandwidth,observer_bandwidth,position_gain,velocity_kp,velocity_ki,velocity_kd;
    double rate_limit,position_limit,delta_limit,tolerance;
} OceanAdvancedParameters;
typedef struct OceanAdvancedInput {
    uint32_t abi_version,reserved;
    uint64_t source_step;
    double reference,measurement,actual_previous_input;
} OceanAdvancedInput;
typedef struct OceanAdvancedOutput {
    uint32_t abi_version,kind,saturated,prediction_count,iterations,reserved;
    uint64_t source_step;
    double error,rate,demand,applied,integral,sliding_surface,equivalent,switching,rate_reference;
    double observer[3],gain[3],objective,primal_residual,dual_residual,constraint_margin,compute_microseconds;
    double predicted_position[65],predicted_rate[65],predicted_input[64];
} OceanAdvancedOutput;
OCEAN_API int OCEAN_CALL ocean_control_create_v3(const OceanAdvancedParameters*,uint32_t,OceanControlHandle*);
OCEAN_API int OCEAN_CALL ocean_control_step_v3(OceanControlHandle,const OceanAdvancedInput*,uint32_t,OceanAdvancedOutput*,uint32_t);
/* Complete transactional update: all channel candidates validate and design
   their gains before any handle changes. count 1..16; handles must be unique. */
OCEAN_API int OCEAN_CALL ocean_control_group_v3(const OceanControlHandle*,const OceanAdvancedParameters*,uint32_t count,uint32_t parameter_size,uint32_t reset_state);
/* Atomic cycle extension: optional parameter replacement, per-handle reset,
   and all active steps commit together. On failure both handles and output
   buffers are unchanged. Bits address the count (1..16) array slots. */
OCEAN_API int OCEAN_CALL ocean_control_cycle_v3(const OceanControlHandle*,const OceanAdvancedParameters*,const OceanAdvancedInput*,
    uint32_t count,uint32_t parameter_size,uint32_t input_size,uint32_t active_mask,uint32_t reset_mask,OceanAdvancedOutput*,uint32_t output_size);
OCEAN_API int OCEAN_CALL ocean_control_reset_v3(OceanControlHandle);
OCEAN_API int OCEAN_CALL ocean_control_destroy_v3(OceanControlHandle);
OCEAN_API int OCEAN_CALL ocean_control_error_v3(char*,uint32_t);
OCEAN_API int OCEAN_CALL ocean_control_describe_v3(char*,uint32_t,uint32_t*);
#ifdef __cplusplus
}
#endif
#endif

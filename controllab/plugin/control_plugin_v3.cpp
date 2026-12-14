#include "control_plugin_v3.h"
#include "advanced_control.h"
#include <mutex>
#include <unordered_map>
#include <set>
#include <cstring>
#include <chrono>

namespace {
std::mutex mutex;
std::unordered_map<OceanControlHandle,ocean::AdvancedController> instances;
OceanControlHandle next_id=1;
thread_local std::string error;
ocean::AdvancedParameters convert(const OceanAdvancedParameters& v) {
    if(v.abi_version!=OCEAN_ADVANCED_ABI||v.angular>1||v.reserved[0]||v.reserved[1]||v.reserved[2])throw std::invalid_argument("Invalid advanced ABI header");
    ocean::AdvancedParameters p;p.kind=static_cast<ocean::ControlKind>(v.kind);p.angular=v.angular!=0;p.horizon=v.horizon;p.max_iterations=v.max_iterations;
    p.dt=v.dt;p.mass=v.mass;p.damping=v.damping;p.output_limit=v.output_limit;p.integral_limit=v.integral_limit;p.rate_filter=v.rate_filter;p.feedforward=v.feedforward;
    std::copy(std::begin(v.weights),std::end(v.weights),p.weights.begin());p.input_weight=v.input_weight;p.sliding_lambda=v.sliding_lambda;p.sliding_gain=v.sliding_gain;p.boundary=v.boundary;
    p.control_bandwidth=v.control_bandwidth;p.observer_bandwidth=v.observer_bandwidth;p.position_gain=v.position_gain;p.velocity_kp=v.velocity_kp;p.velocity_ki=v.velocity_ki;p.velocity_kd=v.velocity_kd;
    p.rate_limit=v.rate_limit;p.position_limit=v.position_limit;p.delta_limit=v.delta_limit;p.tolerance=v.tolerance;p.validate();return p;
}
OceanAdvancedOutput step(ocean::AdvancedController& instance,const OceanAdvancedInput* input){
        const auto started=std::chrono::steady_clock::now();
        const auto r=instance.step(input->source_step,input->reference,input->measurement,input->actual_previous_input);
        OceanAdvancedOutput o{};o.abi_version=OCEAN_ADVANCED_ABI;o.kind=static_cast<uint32_t>(instance.parameters().kind);o.source_step=input->source_step;
        o.saturated=r.saturated;o.iterations=r.iterations;o.prediction_count=static_cast<uint32_t>(r.predicted_input.size());
        o.error=r.error;o.rate=r.rate;o.demand=r.demand;o.applied=r.applied;o.integral=r.integral;o.sliding_surface=r.sliding_surface;o.equivalent=r.equivalent;o.switching=r.switching;o.rate_reference=r.rate_reference;
        std::copy(r.observer.begin(),r.observer.end(),o.observer);std::copy(r.gain.begin(),r.gain.end(),o.gain);
        o.objective=r.objective;o.primal_residual=r.primal_residual;o.dual_residual=r.dual_residual;o.constraint_margin=r.constraint_margin;
        std::copy(r.predicted_position.begin(),r.predicted_position.end(),o.predicted_position);std::copy(r.predicted_rate.begin(),r.predicted_rate.end(),o.predicted_rate);
        std::copy(r.predicted_input.begin(),r.predicted_input.end(),o.predicted_input);
        o.compute_microseconds=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-started).count();return o;
}
template<class F>int protect(F&& action){try{action();error.clear();return 0;}catch(const std::invalid_argument& e){error=e.what();return OCEAN_CONTROL_CONFIG;}
    catch(const std::exception& e){error=e.what();return OCEAN_CONTROL_NUMERIC;}catch(...){error="Unknown controller exception";return OCEAN_CONTROL_NUMERIC;}}
}
int OCEAN_CALL ocean_control_create_v3(const OceanAdvancedParameters* p,uint32_t size,OceanControlHandle* handle){
    if(!p||!handle||size!=sizeof(*p))return OCEAN_CONTROL_ARGUMENT;
    std::lock_guard<std::mutex> lock(mutex);
    return protect([&]{ocean::AdvancedController instance(convert(*p));const auto id=next_id++;instances.emplace(id,std::move(instance));*handle=id;});
}
int OCEAN_CALL ocean_control_step_v3(OceanControlHandle handle,const OceanAdvancedInput* input,uint32_t input_size,OceanAdvancedOutput* output,uint32_t output_size){
    if(!input||!output||input_size!=sizeof(*input)||output_size!=sizeof(*output)||input->abi_version!=OCEAN_ADVANCED_ABI||input->reserved)return OCEAN_CONTROL_ARGUMENT;
    std::lock_guard<std::mutex> lock(mutex);auto it=instances.find(handle);if(it==instances.end())return OCEAN_CONTROL_HANDLE;
    return protect([&]{
        *output=step(it->second,input);
    });
}
int OCEAN_CALL ocean_control_group_v3(const OceanControlHandle* handles,const OceanAdvancedParameters* parameters,uint32_t count,uint32_t parameter_size,uint32_t reset_state){
    if(!handles||!parameters||!count||count>16||parameter_size!=sizeof(*parameters)||reset_state>1)return OCEAN_CONTROL_ARGUMENT;
    std::lock_guard<std::mutex> lock(mutex);
    return protect([&]{std::set<OceanControlHandle> ids;std::vector<ocean::AdvancedController> candidates;
        for(uint32_t i=0;i<count;++i){auto found=instances.find(handles[i]);if(found==instances.end()||!ids.insert(handles[i]).second)throw std::invalid_argument("Invalid or duplicate controller handle");
            auto candidate=found->second;candidate.update(convert(parameters[i]),reset_state!=0);candidates.push_back(std::move(candidate));}
        for(uint32_t i=0;i<count;++i)instances.at(handles[i])=std::move(candidates[i]);});
}
int OCEAN_CALL ocean_control_cycle_v3(const OceanControlHandle* handles,const OceanAdvancedParameters* parameters,const OceanAdvancedInput* inputs,
    uint32_t count,uint32_t parameter_size,uint32_t input_size,uint32_t active_mask,uint32_t reset_mask,OceanAdvancedOutput* outputs,uint32_t output_size){
    if(!handles||!inputs||!outputs||!count||count>16||parameter_size!=sizeof(OceanAdvancedParameters)||input_size!=sizeof(OceanAdvancedInput)||output_size!=sizeof(OceanAdvancedOutput)||
        ((active_mask|reset_mask)>>count))return OCEAN_CONTROL_ARGUMENT;
    std::lock_guard<std::mutex> lock(mutex);
    return protect([&]{std::set<OceanControlHandle> ids;std::vector<ocean::AdvancedController> candidates;std::vector<OceanAdvancedOutput> results(count);
        candidates.reserve(count);
        for(uint32_t i=0;i<count;++i){auto found=instances.find(handles[i]);if(found==instances.end()||!ids.insert(handles[i]).second)throw std::invalid_argument("Invalid or duplicate cycle handle");
            auto candidate=found->second;
            if(parameters)candidate.update(convert(parameters[i]),(reset_mask&(1u<<i))!=0);
            else if(reset_mask&(1u<<i))candidate.reset();
            if(active_mask&(1u<<i)){
                if(inputs[i].abi_version!=OCEAN_ADVANCED_ABI||inputs[i].reserved)throw std::invalid_argument("Invalid cycle input ABI");
                results[i]=step(candidate,&inputs[i]);
            }
            candidates.push_back(std::move(candidate));
        }
        for(uint32_t i=0;i<count;++i){instances.at(handles[i])=std::move(candidates[i]);outputs[i]=results[i];}
    });
}
int OCEAN_CALL ocean_control_reset_v3(OceanControlHandle handle){std::lock_guard<std::mutex> lock(mutex);auto found=instances.find(handle);if(found==instances.end())return OCEAN_CONTROL_HANDLE;found->second.reset();return 0;}
int OCEAN_CALL ocean_control_destroy_v3(OceanControlHandle handle){std::lock_guard<std::mutex> lock(mutex);return instances.erase(handle)?0:OCEAN_CONTROL_HANDLE;}
int OCEAN_CALL ocean_control_error_v3(char* output,uint32_t capacity){if(!output||capacity<=error.size())return OCEAN_CONTROL_ARGUMENT;std::memcpy(output,error.c_str(),error.size()+1);return 0;}
int OCEAN_CALL ocean_control_describe_v3(char* output,uint32_t capacity,uint32_t* required){
    constexpr char manifest[]="{\"abiVersion\":3,\"id\":\"oceansim-control\",\"version\":\"0.3.0\",\"role\":\"control\",\"kinds\":[\"lqr\",\"lqi\",\"smc\",\"ladrc\",\"linear-mpc\",\"cascade-pid\"],\"input\":\"scalar-reference-measurement-actuation\",\"output\":\"generalized-force\",\"solver\":\"OSQP-1.0.0\",\"frame\":\"body-FRD\",\"units\":\"SI\"}";
    if(!required)return OCEAN_CONTROL_ARGUMENT;*required=sizeof(manifest);if(!output||capacity<sizeof(manifest))return OCEAN_CONTROL_ARGUMENT;std::memcpy(output,manifest,sizeof(manifest));return 0;
}

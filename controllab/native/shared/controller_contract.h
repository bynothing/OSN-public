#pragma once
// Marine data/interface only; no controller implementation or plugin loading. ADR-0079.
#include "verified_module.h"
#include "control_measurement.h"
#include "oceansim_kernel.h"
#include <optional>

struct Command {
    Force force{};
    uint32_t mask{};
    double targets[4]{};
    std::string reference;                     // a new guidance reference (JSON text), if this command carries one
    std::string reference_epoch;               // a newly accepted task/version restarts an otherwise identical route once
    bool inhibit_guidance=false;              // no accepted lease: neutral input, not a second guidance authority
    bool traffic_hold=false;                  // internal leased guidance modifier; never a direct physical state write
    // A state estimate from an external navigation service (link_host.h, "estimate in the loop"): the groups that are
    // present replace the built-in estimate for guidance and control in this step. The driver carries it in the step
    // request, so a replay does not depend on the external program.
    struct Estimate {
        bool has_position=false,has_attitude=false,has_velocity=false;
        std::array<double,3> position{},attitude{},velocity{};
        bool operator==(const Estimate& o)const{return has_position==o.has_position&&has_attitude==o.has_attitude&&has_velocity==o.has_velocity&&position==o.position&&attitude==o.attitude&&velocity==o.velocity;}
        bool operator!=(const Estimate& o)const{return !(*this==o);}
    };
    std::optional<Estimate> estimate;
};

class Controller {
public:
    virtual ~Controller() = default;
    virtual Force resolve(const Command&, const OsnState&) = 0;
    virtual std::string feedback() const = 0;
    virtual std::string diagnostics(uint64_t) const { return "null"; }
    virtual std::string configuration() const { return "{\"editable\":false}"; }
    virtual std::string parameters_request(const std::string&, uint64_t) { throw std::runtime_error("This controller has no online parameter contract"); }
    virtual void measurement(const ocean::Measurement&) {}
    virtual bool consumes_measurement()const{return false;}
    virtual void actuation(const Force&) {}
    virtual bool consumes_actuation()const{return false;}
    virtual std::string finish_parameters(uint64_t) { return "{\"events\":[]}"; }
    virtual std::string cancel_parameters(const JsonObject&,uint64_t){throw std::runtime_error("No pending parameter contract");}
    virtual uint32_t control_capabilities()const{return 15;}
};

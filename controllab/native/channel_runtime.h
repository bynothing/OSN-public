#pragma once
// ADR-0118: a list of configured channels, one PID v2 handle per closed-loop channel. No channel name, axis or count is
// fixed here: the application resolves them from its channel table and sends plain targets and signals.
// The four original controllers are separate classes and are not touched by this file.
#include "control_adapters.h"
#include <cmath>
#include <set>

class ChannelController final : public Controller {
public:
    struct Target { std::string id; bool closed=false; double value=0; std::optional<double> signal; };
private:
    Module module;
    decltype(&ocean_control_create_v2) create;
    decltype(&ocean_control_destroy_v2) destroy;
    decltype(&ocean_control_step_v2) advance;
    decltype(&ocean_control_validate_v2) validate;
    decltype(&ocean_control_parameters_v2) update;
    decltype(&ocean_control_reset_v2) reset;
    struct Channel {
        std::string id, quantity;
        size_t axis=0;
        bool tunable=false, active=false;
        OceanControlHandle handle=0;
        OceanControlParameters values{};
        OceanControlOutput output{};
        double target=0, measured=0, limit=0;
    };
    std::vector<Channel> channels;
    const uint32_t period;
    const double dt;
    uint64_t next=0, feedback_step=0, measurement_step=0;
    std::string quality="ideal";
    bool sampled=false;
    winrt::hstring parameter_hash;
    using Values=std::vector<OceanControlParameters>;
    struct Event { std::string canonical; JsonObject receipt; Values values; uint64_t not_before=0; bool reset=false; };
    std::map<std::wstring,Event> events;
    std::wstring pending;
    std::string last_events="[]";
    uint64_t event_step=0;
    struct Field { const wchar_t* name; double OceanControlParameters::* member; };
    static const std::array<Field,7>& fields() {
        static const std::array<Field,7> value{{{L"kp",&OceanControlParameters::kp},{L"ki",&OceanControlParameters::ki},{L"kd",&OceanControlParameters::kd},
            {L"outputLimit",&OceanControlParameters::output_limit},{L"integralLimit",&OceanControlParameters::integral_limit},
            {L"derivativeFilterSeconds",&OceanControlParameters::derivative_filter_seconds},{L"feedforward",&OceanControlParameters::feedforward}}};
        return value;
    }
    static void check(int status) { if(status) throw std::runtime_error("Control plugin v2 failed: "+std::to_string(status)); }
    static void ensure(bool ok,const std::string& text) { if(!ok) throw std::runtime_error(text); }
    static std::string encode(const JsonObject& o) { return winrt::to_string(o.Stringify()); }
    static double finite_number(const JsonObject& o,const wchar_t* key) {
        const auto v=o.GetNamedValue(key);
        ensure(v.ValueType()==JsonValueType::Number&&std::isfinite(v.GetNumber()),"Expected a finite number");
        return v.GetNumber();
    }
    Values current() const { Values v; for(const auto& c:channels) v.push_back(c.values); return v; }
    std::string canonical(const Values& values) const {
        std::ostringstream out; out<<std::setprecision(17);
        for(size_t i=0;i<channels.size();++i) if(channels[i].tunable) {
            const auto& v=values[i]; out<<channels[i].id<<','<<v.angular<<','<<v.dt;
            for(const auto& f:fields()) out<<','<<v.*f.member;
            out<<';';
        }
        return out.str();
    }
    void verify(const Values& values) const {
        for(size_t i=0;i<channels.size();++i) if(channels[i].tunable) {
            check(validate(&values[i],sizeof(values[i])));
            ensure(values[i].output_limit<=channels[i].limit,"Controller limit exceeds the frozen dynamics limit: "+channels[i].id);
        }
    }
    JsonArray named(const Values& values) const {
        JsonArray out;
        for(size_t i=0;i<channels.size();++i) if(channels[i].tunable) for(const auto& f:fields()) {
            JsonObject p; p.Insert(L"name",JsonValue::CreateStringValue(winrt::to_hstring(channels[i].id)+L"."+f.name));
            p.Insert(L"value",JsonValue::CreateNumberValue(values[i].*f.member)); out.Append(p);
        }
        return out;
    }
    Values parse(const JsonArray& list) const {
        std::map<std::wstring,double> given;
        for(const auto& item:list) {
            const auto o=item.GetObject();
            ensure(o.Size()==2&&given.emplace(std::wstring(o.GetNamedString(L"name")),finite_number(o,L"value")).second,"Invalid or duplicate channel parameter");
        }
        auto result=current(); size_t used=0;
        for(size_t i=0;i<channels.size();++i) if(channels[i].tunable) for(const auto& f:fields()) {
            const auto found=given.find(std::wstring(winrt::to_hstring(channels[i].id))+L"."+f.name);
            ensure(found!=given.end(),"Supply every declared channel parameter");
            result[i].*f.member=found->second; ++used;
        }
        ensure(used==given.size(),"Unknown channel parameter");
        verify(result); return result;
    }
public:
    // plan: [{id, axis 0..5, quantity, angular}] for every channel that can close a loop, from the application's table.
    ChannelController(const fs::path& dll,const JsonObject& config,const JsonArray& plan,const OsnConfig& dynamics)
        : module(dll,config.GetNamedString(L"pluginSha256")),
          create(module.load<decltype(create)>("ocean_control_create_v2")), destroy(module.load<decltype(destroy)>("ocean_control_destroy_v2")),
          advance(module.load<decltype(advance)>("ocean_control_step_v2")), validate(module.load<decltype(validate)>("ocean_control_validate_v2")),
          update(module.load<decltype(update)>("ocean_control_parameters_v2")), reset(module.load<decltype(reset)>("ocean_control_reset_v2")),
          period(integer(config.GetNamedNumber(L"everySteps"),1000)), dt(dynamics.step_seconds*period) {
        ensure(period&&config.GetNamedString(L"id")==L"oceansim-channel-pid-v1"&&config.Size()==4,"Unsupported channel controller configuration");
        ensure(plan.Size()>=1&&plan.Size()<=32,"Channel plan must list 1 to 32 channels");
        std::set<std::string> names;
        for(const auto& item:plan) {
            const auto o=item.GetObject(); Channel c;
            c.id=winrt::to_string(o.GetNamedString(L"id")); c.quantity=winrt::to_string(o.GetNamedString(L"quantity"));
            c.axis=integer(finite_number(o,L"axis"),5); c.limit=dynamics.command_limits[c.axis];
            ensure(o.Size()==4&&!c.id.empty()&&c.id.size()<=64&&!c.quantity.empty()&&c.quantity.size()<=64&&names.insert(c.id).second,"Invalid or duplicate channel in plan");
            c.values.abi_version=OCEAN_CONTROL_ABI; c.values.kind=OCEAN_PID; c.values.angular=o.GetNamedBoolean(L"angular"); c.values.dt=dt;
            channels.push_back(std::move(c));
        }
        std::set<std::string> tuned;
        for(const auto& item:config.GetNamedArray(L"channels")) {
            const auto o=item.GetObject(); const auto id=winrt::to_string(o.GetNamedString(L"id"));
            ensure(o.Size()==fields().size()+1&&tuned.insert(id).second,"Supply exactly the seven declared PID parameters once per channel");
            for(auto& c:channels) if(c.id==id) { c.tunable=true; for(const auto& f:fields()) c.values.*f.member=finite_number(o,f.name); }
        }
        ensure(!tuned.empty(),"Channel controller needs parameters for at least one channel");
        verify(current());
        parameter_hash=sha256(canonical(current()));
        try { for(auto& c:channels) if(c.tunable) check(create(&c.values,sizeof(c.values),&c.handle)); }
        catch(...) { for(auto& c:channels) if(c.handle) destroy(c.handle); throw; }
    }
    ~ChannelController() override { for(auto& c:channels) if(c.handle) destroy(c.handle); }
    JsonArray closable() const { JsonArray out; for(const auto& c:channels) if(c.tunable) out.Append(JsonValue::CreateStringValue(winrt::to_hstring(c.id))); return out; }
    uint32_t control_capabilities() const override { return 0; }       // the original mask form is not accepted
    Force resolve(const Command&,const OsnState&) override { throw std::runtime_error("Channel controller needs a channel list"); }
    Force resolve(const Force& base,const std::vector<Target>& targets,uint64_t step,uint64_t measured_at,const std::string& measured_quality) {
        Force out=base;
        std::set<std::string> seen; std::set<size_t> axes;
        std::vector<const Target*> wanted(channels.size(),nullptr);
        // Check the whole list before any state changes.
        for(const auto& t:targets) {
            ensure(seen.insert(t.id).second&&std::isfinite(t.value),"Invalid or duplicate channel target");
            size_t i=0; while(i<channels.size()&&channels[i].id!=t.id) ++i;
            ensure(i<channels.size()&&t.closed,"Only closed-loop channels reach the controller");
            ensure(channels[i].tunable,"Channel has no controller parameters: "+t.id);
            ensure(axes.insert(channels[i].axis).second,"Two channels control the same axis");
            ensure(t.signal&&std::isfinite(*t.signal),"Missing feedback for channel: "+t.id);
            wanted[i]=&t;
        }
        bool changed=false;
        for(size_t i=0;i<channels.size();++i) if((wanted[i]!=nullptr)!=channels[i].active) {
            if(channels[i].tunable) check(reset(channels[i].handle));
            channels[i].active=wanted[i]!=nullptr; changed=true;
        }
        if(changed) next=step;
        if(step>=next) {
            last_events="[]";
            if(!pending.empty()) {
                auto& event=events.at(pending);
                if(step+1>=event.not_before) {
                    for(size_t i=0;i<channels.size();++i) if(channels[i].tunable) {
                        check(update(channels[i].handle,&event.values[i],sizeof(event.values[i]),event.reset)); channels[i].values=event.values[i];
                    }
                    parameter_hash=sha256(canonical(current()));
                    event.receipt.Insert(L"status",JsonValue::CreateStringValue(L"applied"));
                    event.receipt.Insert(L"appliedStep",JsonValue::CreateNumberValue(static_cast<double>(step+1)));
                    event_step=step+1; last_events="["+encode(event.receipt)+"]"; pending.clear();
                }
            }
            measurement_step=measured_at; quality=measured_quality;
            for(size_t i=0;i<channels.size();++i) if(wanted[i]) {
                auto& c=channels[i]; c.target=wanted[i]->value; c.measured=*wanted[i]->signal;
                OceanControlInput input{OCEAN_CONTROL_ABI,0,step,c.target,c.measured};
                check(advance(c.handle,&input,sizeof(input),&c.output,sizeof(c.output)));
            }
            feedback_step=step; next=step+period; sampled=true;
        }
        for(const auto& c:channels) if(c.active) out[c.axis]=c.output.applied;
        return out;
    }
    std::string cancel_parameters(const JsonObject& doc,uint64_t step) override {
        const auto id=std::wstring(doc.GetNamedString(L"cancelEventId")); const auto found=events.find(id);
        ensure(doc.Size()==2&&found!=events.end()&&doc.GetNamedString(L"expectedHash")==parameter_hash,"Stale parameter cancellation");
        auto& receipt=found->second.receipt;
        if(receipt.GetNamedString(L"status")==L"canceled") return encode(receipt);
        ensure(pending==id,"Only an unapplied parameter request can be canceled");
        close(receipt,step,L"user-canceled-before-effective-step"); return encode(receipt);
    }
    std::string finish_parameters(uint64_t step) override {
        if(!pending.empty()) close(events.at(pending).receipt,step,L"run-finished-before-effective-step");
        return configuration();
    }
    std::string configuration() const override {
        JsonObject r; r.Insert(L"editable",JsonValue::CreateBooleanValue(true));
        r.Insert(L"algorithmId",JsonValue::CreateStringValue(L"oceansim-channel-pid-v1"));
        r.Insert(L"parameterHash",JsonValue::CreateStringValue(parameter_hash)); r.Insert(L"userParameters",named(current()));
        r.Insert(L"pendingEventId",JsonValue::CreateStringValue(pending));
        JsonArray receipts; for(const auto& e:events) receipts.Append(e.second.receipt); r.Insert(L"events",receipts);
        return encode(r);
    }
    std::string parameters_request(const std::string& request,uint64_t step) override {
        auto doc=JsonObject::Parse(winrt::to_hstring(request));
        const auto id=std::wstring(doc.GetNamedString(L"eventId"));
        ensure(id.size()==32&&id.find_first_not_of(L"0123456789abcdef")==std::wstring::npos,"Parameter eventId must be a 32 character lowercase hex identifier");
        auto candidate=parse(doc.GetNamedArray(L"userParameters"));
        const auto before=integer(doc.GetNamedNumber(L"notBeforeStep"),INT32_MAX);
        const bool reset_state=doc.GetNamedBoolean(L"resetState");
        const auto expected=doc.GetNamedString(L"expectedHash");
        const auto body=canonical(candidate)+"|"+std::to_string(before)+"|"+std::to_string(reset_state)+"|"+winrt::to_string(expected);
        const auto duplicate=events.find(id);
        if(duplicate!=events.end()) {
            ensure(duplicate->second.canonical==body,"Parameter eventId was reused with different contents");
            return encode(duplicate->second.receipt);
        }
        ensure(pending.empty()&&events.size()<8,"Parameter queue is full");      // receipts travel in every 16 KiB output
        ensure(expected==parameter_hash,"Effective parameters changed; refresh before submitting");
        ensure(before>=step+1,"Parameter event is stale");
        JsonObject receipt; receipt.Insert(L"eventId",JsonValue::CreateStringValue(id)); receipt.Insert(L"status",JsonValue::CreateStringValue(L"queued"));
        receipt.Insert(L"submittedStep",JsonValue::CreateNumberValue(static_cast<double>(step))); receipt.Insert(L"notBeforeStep",JsonValue::CreateNumberValue(before));
        receipt.Insert(L"oldHash",JsonValue::CreateStringValue(parameter_hash)); receipt.Insert(L"newHash",JsonValue::CreateStringValue(sha256(canonical(candidate))));
        receipt.Insert(L"request",doc);
        events.emplace(id,Event{body,receipt,candidate,before,reset_state}); pending=id;
        return encode(receipt);
    }
    // Schema 2 diagnostics: axis is the wrench axis 0..5 (Fx..Mz), kind is the controlled quantity.
    std::string feedback() const override {
        std::ostringstream out; out<<std::setprecision(17)<<'['; bool first=true;
        if(sampled) for(const auto& c:channels) if(c.active) {
            if(!first) out<<','; first=false; const auto& v=c.output;
            out<<"{\"axis\":"<<c.axis<<",\"kind\":\""<<c.quantity<<"\",\"feedbackStep\":"<<feedback_step<<",\"target\":"<<c.target
               <<",\"measured\":"<<c.measured<<",\"error\":"<<v.error<<",\"demand\":"<<v.demand<<",\"applied\":"<<v.applied
               <<",\"proportional\":"<<v.proportional<<",\"integral\":"<<v.integral<<",\"derivative\":"<<v.derivative<<",\"feedforward\":"<<v.feedforward
               <<",\"measuredRate\":"<<v.measured_rate<<",\"saturated\":"<<(v.saturated?"true":"false")<<'}';
        }
        out<<']'; return out.str();
    }
    std::string diagnostics(uint64_t committed) const override {
        if(!sampled) return "null";
        std::ostringstream times; times<<std::setprecision(17)<<",\"sampleTimeS\":"<<feedback_step*(dt/period)<<",\"controlPeriodS\":"<<dt;
        return "{\"schemaVersion\":2,\"algorithmId\":\"oceansim-channel-pid-v1\",\"sourceStep\":"+std::to_string(feedback_step)+
            ",\"effectiveStep\":"+std::to_string(feedback_step+1)+",\"committedStep\":"+std::to_string(committed)+times.str()+
            ",\"measurementStep\":"+std::to_string(measurement_step)+",\"measurementQuality\":\""+quality+"\",\"parameterHash\":\""+winrt::to_string(parameter_hash)+
            "\",\"channels\":"+feedback()+",\"parameterEvents\":"+(committed==event_step?last_events:"[]")+"}";
    }
private:
    void close(JsonObject& receipt,uint64_t step,const wchar_t* reason) {
        receipt.Insert(L"status",JsonValue::CreateStringValue(L"canceled")); receipt.Insert(L"resolvedStep",JsonValue::CreateNumberValue(static_cast<double>(step)));
        receipt.Insert(L"reason",JsonValue::CreateStringValue(reason)); pending.clear();
    }
};

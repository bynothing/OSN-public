#pragma once
// W15 (product framework v1, D26): guidance on a channel list. Two kinds only, "depth-pitch" and "los-path".
// Each guidance period it computes targets for the channels it claims and writes them over the application's
// static targets before the channel PIDs run. The formulas are the shared ones in guidance.h (the original
// NavigationProfile and the reference library use the same code); only the controllers behind them differ.
// Channels are found by their controlled quantity (surgeSpeed, pitch, heading), never by name.
#include "channel_runtime.h"
#include "guidance.h"
#include <set>

class ChannelGuidance final {
    std::wstring kind;
    uint32_t period=1;
    // origin_depth: the run's reference depth; depth from the surface = origin_depth + down (0 for new runs, ADR-0134; older runs keep theirs)
    double dt=0, origin_depth=0, surge_speed=0, target_depth=0, depth_gain=0, pitch_limit=0;
    double lookahead=0, acceptance=0, integral_gain=0, integral_limit=0;
    uint64_t revision=0;       // last applied guidance reference (W15-2: speed, depth or route changed while running)
    bool depth_keeping=false, stop_at_end=true;
    std::optional<ocean::LineOfSight> path;
    ocean::LosReference los{};
    std::string surge_id, pitch_id, heading_id;
    std::set<std::string> depth_ids;
    uint64_t next=0, guidance_step=0;
    double heading=0, pitch=0, surge=0;
    bool sampled=false;

    static void ensure(bool ok,const std::string& text) { if(!ok) throw std::runtime_error("Channel guidance: "+text); }
    static double number(const JsonObject& o,const wchar_t* key) {
        ensure(o.HasKey(key)&&o.GetNamedValue(key).ValueType()==JsonValueType::Number&&std::isfinite(o.GetNamedNumber(key)),
            "expected a finite number for "+winrt::to_string(key));
        return o.GetNamedNumber(key);
    }
    void depth_law(const JsonObject& o) {
        target_depth=number(o,L"targetDepthM"); depth_gain=number(o,L"depthGain"); pitch_limit=number(o,L"maximumPitchRad");
        ensure(target_depth>=0&&depth_gain>0&&pitch_limit>0&&pitch_limit<1.5707963267948966,"depth guidance needs a target depth, a positive gain and a pitch limit below 90 degrees");
    }
public:
    // config: {kind, everySteps, surgeSpeedMps, ...}; plan: the channel list (id, axis, quantity, angular); closable: channels with PID parameters.
    ChannelGuidance(const JsonObject& config,const JsonArray& plan,const JsonArray& closable,double step_seconds,double origin)
        : kind(config.GetNamedString(L"kind")), origin_depth(origin) {
        ensure(kind==L"depth-pitch"||kind==L"los-path","only depth-pitch and los-path run on a channel list");
        std::set<std::wstring> allowed{L"kind",L"everySteps",L"surgeSpeedMps"};
        if(kind==L"depth-pitch") allowed.insert({L"targetDepthM",L"depthGain",L"maximumPitchRad"});
        else allowed.insert({L"waypointsNeM",L"lookaheadM",L"acceptanceM",L"endBehavior",L"integralGain",L"integralLimit",L"depthKeeping",L"targetDepthM",L"depthGain",L"maximumPitchRad"});
        for(const auto& item:config) ensure(allowed.count(std::wstring(item.Key()))>0,"unknown field "+winrt::to_string(item.Key()));
        period=integer(number(config,L"everySteps"),10000); ensure(period>0,"everySteps must be at least 1");
        dt=step_seconds*period;
        surge_speed=number(config,L"surgeSpeedMps"); ensure(surge_speed>0,"surgeSpeedMps must be positive");
        if(kind==L"depth-pitch") { depth_keeping=true; depth_law(config); }
        else {
            std::vector<ocean::Point2> points;
            for(const auto& p:config.GetNamedArray(L"waypointsNeM")) {
                const auto pair=p.GetArray(); ensure(pair.Size()==2,"each waypoint is [north, east]");
                points.push_back({pair.GetNumberAt(0),pair.GetNumberAt(1)});
            }
            integral_gain=config.HasKey(L"integralGain")?number(config,L"integralGain"):0; integral_limit=config.HasKey(L"integralLimit")?number(config,L"integralLimit"):0;
            lookahead=number(config,L"lookaheadM"); acceptance=number(config,L"acceptanceM");
            route(std::move(points));
            const auto end=std::wstring(config.GetNamedString(L"endBehavior"));
            ensure(end==L"stop-surge"||end==L"continue-last-leg","endBehavior is stop-surge or continue-last-leg");
            stop_at_end=end==L"stop-surge";
            depth_keeping=config.HasKey(L"depthKeeping")&&config.GetNamedBoolean(L"depthKeeping");
            if(depth_keeping) depth_law(config);
            else ensure(!config.HasKey(L"targetDepthM")&&!config.HasKey(L"depthGain")&&!config.HasKey(L"maximumPitchRad"),"depth fields need depthKeeping");
        }
        std::set<std::string> tunable;
        for(const auto& c:closable) tunable.insert(winrt::to_string(c.GetString()));
        for(const auto& item:plan) {
            const auto o=item.GetObject(); const auto id=winrt::to_string(o.GetNamedString(L"id")), quantity=winrt::to_string(o.GetNamedString(L"quantity"));
            auto claim=[&](std::string& slot){ ensure(slot.empty(),"two channels control "+quantity); slot=id; };
            if(quantity=="surgeSpeed") claim(surge_id);
            else if(quantity=="pitch") claim(pitch_id);
            else if(quantity=="heading") claim(heading_id);
            else if(quantity=="depth") depth_ids.insert(id);
        }
        auto need=[&](const std::string& id,const char* quantity){
            ensure(!id.empty(),std::string("the channel table has no channel for ")+quantity);
            ensure(tunable.count(id)>0,"channel "+id+" has no controller parameters");
        };
        need(surge_id,"surgeSpeed");
        if(depth_keeping) need(pitch_id,"pitch");
        if(kind==L"los-path") need(heading_id,"heading");
    }
    void route(std::vector<ocean::Point2> points) {
        try { path.emplace(std::move(points),lookahead,acceptance,integral_gain,integral_limit); }
        catch(const std::invalid_argument& error) { ensure(false,error.what()); }
        los={};
    }
    // A new reference from the application: {revision, surgeSpeedMps?, targetDepthM?, waypointsNeM?}. Applied once per
    // revision and recomputed at once; everything else (gains, lookahead, period) stays as configured.
    void reference(const JsonObject& r) {
        const auto rev=integer(number(r,L"revision"),1u<<30);
        if(rev<=revision) return;
        for(const auto& item:r) { const std::wstring key(item.Key());
            ensure(key==L"revision"||key==L"surgeSpeedMps"||key==L"targetDepthM"||key==L"waypointsNeM","unknown reference field "+winrt::to_string(key)); }
        if(r.HasKey(L"surgeSpeedMps")) { const double v=number(r,L"surgeSpeedMps"); ensure(v>0,"surgeSpeedMps must be positive"); surge_speed=v; }
        if(r.HasKey(L"targetDepthM")) { ensure(depth_keeping,"this guidance does not keep a depth"); const double v=number(r,L"targetDepthM"); ensure(v>=0,"targetDepthM must not be negative"); target_depth=v; }
        if(r.HasKey(L"waypointsNeM")) {
            ensure(path.has_value(),"only los-path takes a route");
            std::vector<ocean::Point2> points;
            for(const auto& p:r.GetNamedArray(L"waypointsNeM")) { const auto pair=p.GetArray(); ensure(pair.Size()==2,"each waypoint is [north, east]"); points.push_back({pair.GetNumberAt(0),pair.GetNumberAt(1)}); }
            route(std::move(points));
        }
        revision=rev; next=0;
    }
    // Before any target changes: guided channels must be closed loop; a closed depth channel would fight the pitch law.
    void apply(std::vector<ChannelController::Target>& targets,const OsnState& state,uint64_t step) {
        std::set<std::string> closed; for(const auto& t:targets) if(t.closed) closed.insert(t.id);
        auto require_closed=[&](const std::string& id){ ensure(closed.count(id)>0,"channel "+id+" is guided and must be closed loop"); };
        require_closed(surge_id);
        if(depth_keeping) { require_closed(pitch_id); for(const auto& id:depth_ids) ensure(closed.count(id)==0,"channel "+id+" must not be closed loop while the pitch keeps the depth"); }
        if(path) require_closed(heading_id);
        if(step>=next) {
            surge=surge_speed;
            if(path) {
                los=path->update({state.position_ned_m[0],state.position_ned_m[1]},dt);
                heading=los.heading;
                if(los.completed&&stop_at_end) surge=0;
            }
            if(depth_keeping) pitch=ocean::depth_pitch(target_depth,origin_depth+state.position_ned_m[2],surge_speed,depth_gain,pitch_limit);
            guidance_step=step; next=step+period; sampled=true;
        }
        for(auto& t:targets) {
            if(t.id==surge_id) t.value=surge;
            else if(depth_keeping&&t.id==pitch_id) t.value=pitch;
            else if(path&&t.id==heading_id) t.value=heading;
        }
    }
    // Same names as the original navigation diagnostics, so the platform shows them the same way.
    JsonObject diagnostics() const {
        JsonObject r; auto num=[&](const wchar_t* key,double v){ r.Insert(key,JsonValue::CreateNumberValue(v)); };
        r.Insert(L"kind",JsonValue::CreateStringValue(kind)); r.Insert(L"feedbackMode",JsonValue::CreateStringValue(L"channel-feedback"));
        num(L"guidanceSourceStep",static_cast<double>(guidance_step)); num(L"velocitySourceStep",static_cast<double>(guidance_step)); num(L"activeVelocityAxes",1);
        num(L"pathLeg",static_cast<double>(los.leg)); r.Insert(L"pathCompleted",JsonValue::CreateBooleanValue(los.completed));
        num(L"crossTrackM",los.cross_track); num(L"crossTrackIntegralM",los.integral); num(L"alongTrackM",los.along_track); num(L"distanceToEndM",los.distance_to_end);
        r.Insert(L"depthKeeping",JsonValue::CreateBooleanValue(depth_keeping)); num(L"surgeSpeedReferenceMps",surge); num(L"referenceRevision",static_cast<double>(revision));
        num(L"headingReferenceRad",heading); num(L"pitchReferenceRad",pitch); r.Insert(L"sampled",JsonValue::CreateBooleanValue(sampled));
        return r;
    }
};

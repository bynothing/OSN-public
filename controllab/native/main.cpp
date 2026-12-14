// Private, bounded NDJSON protocol v0. This process has no physical world or 3D renderer.
#include "control_adapters.h"
#include "channel_runtime.h"
#include "channel_guidance.h"
#include <deque>
#include <iostream>
#include <limits>

namespace {
constexpr size_t message_limit = 1u << 20, cache_limit = 8u << 20;
constexpr uint32_t maximum_step = INT32_MAX;
struct ProtocolError : std::runtime_error {
    std::string code;
    ProtocolError(std::string c, const char* text) : std::runtime_error(text), code(std::move(c)) {}
};
void require(bool value, const char* text) {
    if (!value) throw ProtocolError("invalid_request", text);
}
void put(JsonObject& o, const wchar_t* key, const std::string& value) {
    o.Insert(key, JsonValue::CreateStringValue(winrt::to_hstring(value)));
}
void put(JsonObject& o, const wchar_t* key, double value) { o.Insert(key, JsonValue::CreateNumberValue(value)); }
void flag(JsonObject& o, const wchar_t* key, bool value) { o.Insert(key, JsonValue::CreateBooleanValue(value)); }
double finite(const JsonObject& o, const wchar_t* key) {
    const auto v = o.GetNamedValue(key);
    require(v.ValueType() == JsonValueType::Number && std::isfinite(v.GetNumber()), "Expected a finite number");
    return v.GetNumber();
}
uint32_t step_value(const JsonObject& o, const wchar_t* key) { return integer(finite(o, key), maximum_step); }
std::string identifier(const JsonObject& o, const wchar_t* key) {
    const auto value = winrt::to_string(o.GetNamedString(key));
    require(!value.empty() && value.size() <= 96 && value.find_first_of("\r\n\t") == value.npos, "Invalid identity");
    return value;
}
template<size_t N> std::array<double,N> vector_value(const JsonObject& o, const wchar_t* key) {
    const auto values = o.GetNamedArray(key);
    require(values.Size() == N, "Wrong vector dimension");
    std::array<double,N> result{};
    for (uint32_t i = 0; i < N; ++i) {
        const auto v = values.GetAt(i);
        require(v.ValueType() == JsonValueType::Number && std::isfinite(v.GetNumber()), "Nonfinite vector component");
        result[i] = v.GetNumber();
    }
    return result;
}
template<size_t N> JsonArray vector_json(const std::array<double,N>& v) {
    JsonArray out; for (auto x : v) out.Append(JsonValue::CreateNumberValue(x)); return out;
}
// Key-order independent retry identity. Values are never rounded to display precision.
std::string canonical(const IJsonValue& v, unsigned depth = 0) {
    require(depth < 64, "Message nesting exceeds budget");
    if (v.ValueType() == JsonValueType::Object) {
        std::map<std::wstring,IJsonValue> keys;
        for (const auto& entry : v.GetObject()) keys.emplace(std::wstring(entry.Key()), entry.Value());
        std::string out = "{";
        for (const auto& entry : keys) {
            out += winrt::to_string(JsonValue::CreateStringValue(entry.first).Stringify()) + ":" + canonical(entry.second, depth + 1) + ",";
        }
        return out + "}";
    }
    if (v.ValueType() == JsonValueType::Array) {
        std::string out = "[";
        for (const auto& value : v.GetArray()) out += canonical(value, depth + 1) + ",";
        return out + "]";
    }
    return winrt::to_string(v.Stringify());
}

class Session {
    fs::path package;
    std::unique_ptr<Controller> controller;
    std::unique_ptr<ChannelGuidance> channel_guidance;      // W15: guidance on a channel list
    std::string run, entity, pose_source;
    double dt = 0;
    uint32_t expected = 0, last_committed = 0;
    bool pending = false, faulted = false, first = true;
    Force previous{}, pending_force{};
    struct Cached { std::string id, request; JsonObject data; size_t bytes; };
    std::deque<Cached> cache;
    size_t cache_bytes = 0;
    void identity(const JsonObject& request) const {
        require(controller != nullptr, "No configured algorithm run");
        require(identifier(request, L"runId") == run && identifier(request, L"entityId") == entity, "Run or entity mismatch");
    }
    void ready() const {
        if (faulted) throw ProtocolError("algorithm_faulted", "Close this run and explicitly configure a new one; no generic algorithm rollback is available");
    }
    void idle() const {
        ready();
        if (pending) throw ProtocolError("awaiting_commit", "Wait for physical confirmation before another computation or parameter change");
    }
    JsonObject facts() const {
        JsonObject out;
        put(out, L"runId", run); put(out, L"entityId", entity);
        put(out, L"algorithmState", faulted ? std::string("faulted") : pending ? std::string("awaiting_commit") : std::string("ready"));
        put(out, L"nextSourceStep", static_cast<double>(expected));
        put(out, L"lastCommittedStep", static_cast<double>(last_committed));
        flag(out, L"physicalConfirmationPending", pending);
        if(channel_guidance){out.Insert(L"navigation",channel_guidance->diagnostics());JsonArray capabilities;capabilities.Append(JsonValue::CreateStringValue(L"channel-guidance.v1"));out.Insert(L"capabilities",capabilities);}
        put(out, L"supportedControlMask", static_cast<double>(controller ? controller->control_capabilities() : 0));
        if (const auto* channels = dynamic_cast<const ChannelController*>(controller.get())) out.Insert(L"closableChannels", channels->closable());
        return out;
    }
    IJsonValue diagnostics(uint64_t step) const {
        auto value=JsonValue::Parse(winrt::to_hstring(controller->diagnostics(step)));
        if(channel_guidance&&value.ValueType()==JsonValueType::Object)value.GetObject().Insert(L"navigation",channel_guidance->diagnostics());
        return value;
    }
    static std::vector<ChannelController::Target> channel_targets(const JsonObject& frame) {
        std::vector<ChannelController::Target> out;
        for (const auto& item : frame.GetNamedArray(L"channels")) {
            const auto o = item.GetObject(); require(o.Size() == 3, "Channel target needs id, target and signal");
            ChannelController::Target t; t.id = identifier(o, L"id"); t.closed = true; t.value = finite(o, L"target"); t.signal = finite(o, L"signal");
            out.push_back(std::move(t));
        }
        return out;
    }
    JsonObject compute(const JsonObject& request) {
        idle();
        const auto frame = request.GetNamedObject(L"frame");
        const auto source = step_value(frame, L"sourceStep");
        require(source == expected && source < maximum_step, "Source step must be the next consecutive physical step");
        const auto time = finite(frame, L"timeS");
        require(std::abs(time - source * dt) <= 1e-9 * std::max(1., std::abs(source * dt)), "Time does not match the frozen clock");
        const auto position = vector_value<3>(frame, L"positionNedM"), attitude = vector_value<3>(frame, L"eulerRpyRad");
        const auto pose = identifier(frame, L"poseSource");
        // ADR-0131 (C33): a formal run without an estimator has no pose ("unavailable", zeros that are not a reading)
        require(pose == "truth" || pose == "estimation" || pose == "external" || pose == "unavailable", "Unknown pose source");
        const auto command = frame.GetNamedObject(L"command");
        Command input{}; input.force = vector_value<6>(command, L"force");
        // W16: the wire still carries the original mask and four targets as zeros; a channel list replaces them.
        input.mask = integer(finite(command, L"controlMask"), 15);
        (void)vector_value<4>(command, L"targets");
        require(input.mask == 0 && !command.HasKey(L"referenceJson"), "Channel lists replace the original mask and guidance");
        const auto measurement = frame.GetNamedObject(L"measurement");
        ocean::Measurement measured{};
        measured.source_step = step_value(measurement, L"sourceStep");
        measured.values = vector_value<4>(measurement, L"values");
        measured.quality = identifier(measurement, L"quality");
        require(measured.source_step <= source && measured.quality.size() <= 64 &&
            measured.quality.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.:+-") == measured.quality.npos,
            "Invalid or future measurement");
        const auto actual = vector_value<6>(frame, L"actualPrevious");
        require(first || actual == previous, "Actual feedback does not match the last physical confirmation");
        OsnState state{}; state.schema_version = OSN_SCHEMA_VERSION;
        state.step_index = source; state.simulation_time_s = time;
        std::copy(position.begin(), position.end(), state.position_ned_m);
        std::copy(attitude.begin(), attitude.end(), state.euler_rpy_rad);
        // Adapter input ownership is explicit. No measurements or physical feedback are synthesized here.
        try {
            if (first) controller->actuation(actual);
            if (controller->consumes_measurement()) controller->measurement(measured);
            auto* channels = static_cast<ChannelController*>(controller.get());
            auto channel_list = channel_targets(frame);
            require(channel_guidance || !frame.HasKey(L"guidanceReference"), "This run has no guidance on its channel list");
            if (channel_guidance && frame.HasKey(L"guidanceReference")) channel_guidance->reference(frame.GetNamedObject(L"guidanceReference"));
            if (channel_guidance) channel_guidance->apply(channel_list, state, source);
            pending_force = channels->resolve(input.force, channel_list, source, measured.source_step, measured.quality);
            for (auto value : pending_force) require(std::isfinite(value), "Algorithm produced a nonfinite force");
            pending = true; pose_source = pose;
            auto out = facts();
            put(out, L"sourceStep", static_cast<double>(source));
            put(out, L"poseSource", pose_source);
            out.Insert(L"force", vector_json(pending_force));
            out.Insert(L"feedback", JsonValue::Parse(winrt::to_hstring(controller->feedback())));
            // The legacy schema is a candidate only here. No physical step has been acknowledged.
            out.Insert(L"diagnosticCandidate", diagnostics(source + 1));
            out.Insert(L"configuration", JsonObject::Parse(winrt::to_hstring(controller->configuration())));
            return out;
        } catch (...) { faulted = true; throw; }
    }
    JsonObject commit(const JsonObject& request) {
        ready();
        require(pending, "No computed cycle awaits physical confirmation");
        const auto source = step_value(request, L"sourceStep"), committed = step_value(request, L"committedStep");
        const auto actual = vector_value<6>(request, L"actual");
        require(source == expected && committed == source + 1, "Physical confirmation step mismatch");
        try {
            controller->actuation(actual);
            previous = actual; last_committed = committed; expected = committed; first = false; pending = false;
            auto out = facts();
            put(out, L"sourceStep", static_cast<double>(source)); put(out, L"committedStep", static_cast<double>(committed));
            put(out, L"poseSource", pose_source);
            out.Insert(L"actual", vector_json(actual));
            out.Insert(L"diagnostics", diagnostics(committed));
            return out;
        } catch (...) { faulted = true; throw; }
    }
public:
    explicit Session(fs::path p) : package(std::move(p)) {}
    JsonObject call(const JsonObject& request) {
        require(finite(request, L"schemaVersion") == 0, "Unsupported private protocol version");
        const auto id = identifier(request, L"requestId"), op = identifier(request, L"op");
        if (op == "configure") {
            require(!controller, "Close the previous run before configuring a new one");
            const auto next_run = identifier(request, L"runId"), next_entity = identifier(request, L"entityId");
            const auto seconds = finite(request, L"stepSeconds"), origin = finite(request, L"originDepthM");
            const auto limits = vector_value<6>(request, L"commandLimits");
            require(seconds > 0 && seconds <= 1, "Invalid solver interval");
            for (auto x : limits) require(x > 0, "Command limits must be positive");
            const auto initial = request.HasKey(L"initialSourceStep") ? step_value(request, L"initialSourceStep") : 0;
            require(initial < maximum_step, "Source step exceeds legacy adapter range");
            const auto config = request.GetNamedObject(L"control");
            OsnConfig context{}; context.step_seconds = seconds;
            std::copy(limits.begin(), limits.end(), context.command_limits);
            JsonObject run_config; put(run_config, L"runId", next_run);
            const bool channel_list = config.GetNamedString(L"id") == L"oceansim-channel-pid-v1";
            // W16 (D28): only the channel PID runs here; the original four-channel algorithms, guidance and missions are gone.
            require(channel_list && request.HasKey(L"channels"), "Only the channel PID algorithm with a channel plan runs in this program");
            require(!request.HasKey(L"navigation") && !request.HasKey(L"mission"), "Original guidance and missions were removed; use guidance on the channel list");
            std::unique_ptr<Controller> instance;
            instance = std::make_unique<ChannelController>(package / "oceansim_control.dll", config, request.GetNamedArray(L"channels"), context);
            std::unique_ptr<ChannelGuidance> next_channel_guidance;
            if (request.HasKey(L"guidance") && request.GetNamedValue(L"guidance").ValueType() != JsonValueType::Null) {
                require(channel_list && initial == 0, "Channel guidance needs a channel list and source step zero");
                next_channel_guidance = std::make_unique<ChannelGuidance>(request.GetNamedObject(L"guidance"), request.GetNamedArray(L"channels"),
                    static_cast<const ChannelController*>(instance.get())->closable(), seconds, origin);
            }
            auto configuration = JsonObject::Parse(winrt::to_hstring(instance->configuration()));
            channel_guidance=std::move(next_channel_guidance);
            controller = std::move(instance); run = next_run; entity = next_entity; dt = seconds;
            expected = last_committed = initial; pending = faulted = false; first = true;
            cache.clear(); cache_bytes = 0;
            auto out = facts(); out.Insert(L"configuration", configuration); return out;
        }
        identity(request);
        if (op == "rejoin") {
            require(first && expected == 0 && !pending && !faulted, "Cannot rebase an active controller");
            const auto step = step_value(request, L"sourceStep");
            require(step > 0 && step < maximum_step, "Invalid rejoin step");
            last_committed = expected = step;
            return facts();
        }
        if (op == "compute" || op == "commit") {
            const auto fingerprint = canonical(request);
            for (const auto& saved : cache) if (saved.id == id) {
                require(saved.request == fingerprint, "Request ID reused with different payload");
                return saved.data;
            }
            auto out = op == "compute" ? compute(request) : commit(request);
            const auto bytes = fingerprint.size() + winrt::to_string(out.Stringify()).size();
            require(bytes <= message_limit * 2, "Response exceeds budget");
            while (!cache.empty() && (cache.size() >= 256 || cache_bytes + bytes > cache_limit)) {
                cache_bytes -= cache.front().bytes; cache.pop_front();
            }
            cache.push_back({id, fingerprint, out, bytes}); cache_bytes += bytes;
            return out;
        }
        if (op == "status") return facts();
        if (op == "parameters") {
            auto out = facts(); out.Insert(L"configuration", JsonObject::Parse(winrt::to_hstring(controller->configuration()))); return out;
        }
        if (op == "parameters.submit" || op == "parameters.cancel") {
            idle(); const auto document = request.GetNamedObject(L"request");
            // Parameter event IDs/hashes, rather than transport IDs, retain original retry semantics.
            const auto result = op == "parameters.submit" ? controller->parameters_request(winrt::to_string(document.Stringify()), last_committed)
                : controller->cancel_parameters(document, last_committed);
            auto out = facts(); out.Insert(L"receipt", JsonValue::Parse(winrt::to_hstring(result))); return out;
        }
        if (op == "close") {
            auto out = facts(); flag(out, L"unconfirmedOutputDiscarded", pending);
            out.Insert(L"parameterEvents", JsonValue::Parse(winrt::to_hstring(controller->finish_parameters(last_committed))));
            channel_guidance.reset(); controller.reset(); pending = false; cache.clear(); cache_bytes = 0;
            flag(out, L"physicalConfirmationPending", false); put(out, L"algorithmState", std::string("closed")); return out;
        }
        throw ProtocolError("invalid_request", "Unknown operation");
    }
};

// Keep memory bounded even for a peer that never sends a newline; discard an oversized frame.
bool read_message(std::string& line, bool& oversized) {
    line.clear(); oversized = false;
    char c; bool any = false;
    while (std::cin.get(c)) {
        any = true; if (c == '\n') break;
        if (line.size() < message_limit) line += c; else oversized = true;
    }
    return any;
}
}

int wmain(int argc, wchar_t** argv) {
    try {
        winrt::init_apartment();
        if (argc != 3 || std::wstring(argv[1]) != L"--package") {
            std::cerr << "Usage: ControlRuntime --package <control-only-package-directory>\n"; return 2;
        }
        Session session(fs::absolute(argv[2]));
        std::string line; bool oversized = false;
        while (read_message(line, oversized)) {
            JsonObject response; put(response, L"schemaVersion", 0.);
            response.Insert(L"requestId", JsonValue::CreateNullValue());
            try {
                require(!oversized, "Input exceeds 1 MiB frame budget");
                const auto request = JsonObject::Parse(winrt::to_hstring(line));
                put(response, L"requestId", identifier(request, L"requestId"));
                response.Insert(L"data", session.call(request)); flag(response, L"ok", true);
            } catch (const ProtocolError& e) {
                flag(response, L"ok", false); JsonObject error; put(error, L"code", e.code); put(error, L"message", std::string(e.what())); response.Insert(L"error", error);
            } catch (const std::exception& e) {
                flag(response, L"ok", false); JsonObject error; put(error, L"code", std::string("algorithm_or_input_error")); put(error, L"message", std::string(e.what()).substr(0, 1024)); response.Insert(L"error", error);
            } catch (const winrt::hresult_error& e) {
                flag(response, L"ok", false); JsonObject error; put(error, L"code", std::string("json_or_abi_error")); put(error, L"message", winrt::to_string(e.message()).substr(0, 1024)); response.Insert(L"error", error);
            }
            std::cout << winrt::to_string(response.Stringify()) << '\n' << std::flush;
        }
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
    catch (const winrt::hresult_error& e) { std::cerr << winrt::to_string(e.message()) << '\n'; return 1; }
}

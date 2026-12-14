// 读外控输入里的传感器样本（control.input 的 sensor_samples_json；ADR-0114 修订 1 的 /1，ADR-0130 的 /2，ADR-0136 的 /3）。单个头文件，只用标准库。
//
//   linkfw::client::Options o; o.points = {"control-runtime-v1"}; o.capabilities = {oceansim::samples::capability};
//   ...
//   oceansim::link::v1::ControlInput input; data.at("control.input").as(&input);
//   auto batch = oceansim::samples::parse(input.sensor_samples_json(), input.source_step());
//   for (const auto& s : batch.samples)       // 这条输入带来的每个样本，恰好一次；按（交付步、采样步、设备）排好
//       std::printf("%s 序号 %llu 采样步 %llu 交付步 %llu %s\n", s.id.c_str(), s.sequence, s.sample_step, s.delivered_step, s.status.c_str());
//
// /2（平台公告 sensor-samples.v2、你在握手里也声明了它时才收到）：samples 是样本索引（采样步、序号、交付步、交付状态、内容状态、原因原文），
// devices 是每台配置过的设备的状态。读数和画面原样在 JSON 的 observations / frames 里（与 /1 逐字节相同），这里只给出它们在原文里的位置。
// 内容状态：ok 有效、empty 合法的空结果、no-hit 未命中、out-of-range 超出工作范围、invalid 质量不合格、dropped 丢失（只有索引）。
// 设备状态：sampled 本步采样、not-due 不到采样时刻、disabled 停用、unavailable 本次不可用。
// /3（平台公告 sensor-samples.v3、你声明了 capability_v3 时；同时声明 v2 和 v3 按 /3）：/2 原样，每个样本另有 sample_time_s（采样步 × 积分步长，秒）、
// delivered_time_s（交付步 × 积分步长，秒）、failure（被注入的失效：stuck / drop，没有时为空）；has_times 为真。设备在关机失效窗口里时
// devices 里是 unavailable、detail 为 failure-off。
// /1：只有读数和画面。这里照样列出样本：状态为空（未记录），交付步取这条输入的 sourceStep，成像设备的序号取帧号，其余序号为 has_sequence = false。
// ADR-0141（N20 起）：有的设备一个样本既有读数又有画面（开了强度线的侧扫）：reading 是读数，picture 是画面那一项，frame 为假。
// 成像相机、成像声呐照旧只有画面（reading 是画面，frame 为真，picture 为空）。
#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace oceansim::samples {

inline constexpr const char* capability = "sensor-samples.v2";
inline constexpr const char* capability_v3 = "sensor-samples.v3";

struct Sample {
    std::string id, kind, status, delivery, detail;          // /1：status、delivery 为空
    std::uint64_t sample_step = 0, sequence = 0, delivered_step = 0, delayed_steps = 0;
    bool has_sequence = false;
    std::string reading;                                       // 读数或画面在原文里的那一项 JSON（丢失的样本为空）
    bool frame = false;                                        // reading 是成像画面
    std::string picture;                                       // 读数之外另有的画面那一项 JSON（侧扫强度线，ADR-0141）；没有时为空
    double sample_time_s = 0, delivered_time_s = 0;            // /3：采样时刻、交付时刻（秒）
    bool has_times = false;                                    // /3 才为真
    std::string failure;                                       // /3：被注入的失效（stuck / drop），没有时为空
};
struct Device {
    std::string id, kind, device_status, detail;
    std::uint64_t last_sample_step = 0, next_due_step = 0;
    bool has_last = false, has_next = false;
};
struct Batch {
    int version = 0;                                           // 0：这次运行没有传感器（原文为空）
    std::uint64_t step = 0;
    std::vector<Sample> samples;
    std::vector<Device> devices;
};

namespace detail {
class Reader {
public:
    explicit Reader(const std::string& text) : s_(text) {}
    void space() { while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\n' || s_[i_] == '\r' || s_[i_] == '\t')) ++i_; }
    bool eat(char c) { space(); if (i_ < s_.size() && s_[i_] == c) { ++i_; return true; } return false; }
    void expect(char c) { if (!eat(c)) fail(std::string("应为 '") + c + "'"); }
    char peek() { space(); return i_ < s_.size() ? s_[i_] : '\0'; }
    [[noreturn]] void fail(const std::string& what) const { throw std::runtime_error("传感器样本 JSON 第 " + std::to_string(i_) + " 个字符：" + what); }
    std::string string() {
        expect('"');
        std::string out;
        while (i_ < s_.size() && s_[i_] != '"') {
            char c = s_[i_++];
            if (c == '\\') {
                if (i_ >= s_.size()) fail("字符串没有结束");
                const char e = s_[i_++];
                switch (e) {
                    case 'n': out += '\n'; break; case 't': out += '\t'; break; case 'r': out += '\r'; break; case 'b': out += '\b'; break; case 'f': out += '\f'; break;
                    case 'u': {                                                 // 只需原样认出：设备编号、原因都是 ASCII
                        if (i_ + 4 > s_.size()) fail("\\u 不完整");
                        const unsigned value = static_cast<unsigned>(std::stoul(s_.substr(i_, 4), nullptr, 16));
                        i_ += 4;
                        if (value < 0x80) out += static_cast<char>(value);
                        else if (value < 0x800) { out += static_cast<char>(0xC0 | (value >> 6)); out += static_cast<char>(0x80 | (value & 0x3F)); }
                        else { out += static_cast<char>(0xE0 | (value >> 12)); out += static_cast<char>(0x80 | ((value >> 6) & 0x3F)); out += static_cast<char>(0x80 | (value & 0x3F)); }
                        break;
                    }
                    default: out += e;
                }
            } else out += c;
        }
        expect('"');
        return out;
    }
    // 跳过一个值，返回它在原文里的那一段
    std::string skip() {
        space();
        const std::size_t start = i_;
        const char c = peek();
        if (c == '"') { string(); return s_.substr(start, i_ - start); }
        if (c == '{' || c == '[') {
            int depth = 0; bool in_string = false, escape = false;
            for (; i_ < s_.size(); ++i_) {
                const char x = s_[i_];
                if (in_string) { if (escape) escape = false; else if (x == '\\') escape = true; else if (x == '"') in_string = false; continue; }
                if (x == '"') in_string = true;
                else if (x == '{' || x == '[') ++depth;
                else if ((x == '}' || x == ']') && --depth == 0) { ++i_; return s_.substr(start, i_ - start); }
            }
            fail("对象或数组没有结束");
        }
        while (i_ < s_.size() && s_[i_] != ',' && s_[i_] != '}' && s_[i_] != ']') ++i_;
        return s_.substr(start, i_ - start);
    }
    // 依次访问对象的每个成员：visit(键)，由它读值
    template <class Visit> void object(Visit visit) {
        expect('{');
        if (eat('}')) return;
        do { const std::string key = string(); expect(':'); visit(key); } while (eat(','));
        expect('}');
    }
    template <class Visit> void array(Visit visit) {
        expect('[');
        if (eat(']')) return;
        do visit(); while (eat(','));
        expect(']');
    }
    std::size_t at() const { return i_; }
private:
    const std::string& s_;
    std::size_t i_ = 0;
};
inline std::uint64_t counter(const std::string& text, const char* name) {
    if (text.empty() || text.size() > 20 || text.find_first_not_of("0123456789") != std::string::npos) throw std::runtime_error(std::string(name) + " 应为十进制无符号整数");
    return std::stoull(text);
}
}  // namespace detail

// source_step：这条输入的 sourceStep（/1 用它当交付步；/2 不用）
inline Batch parse(const std::string& json, std::uint64_t source_step) {
    Batch batch;
    if (json.empty()) return batch;
    detail::Reader r(json);
    struct Reading { std::string id, kind, step, frame_number, raw; bool frame; };
    std::vector<Reading> readings;
    auto read_items = [&](bool frames) {
        r.array([&] {
            const std::size_t start = r.at();
            Reading item{}; item.frame = frames;
            r.object([&](const std::string& key) {
                if (key == "id") item.id = r.string();
                else if (key == "kind") item.kind = r.string();
                else if (key == "step") item.step = r.string();
                else if (key == "frame" && frames) item.frame_number = r.string();
                else r.skip();
            });
            item.raw = json.substr(start, r.at() - start);
            const auto first = item.raw.find_first_not_of(" \n\r\t");
            item.raw = item.raw.substr(first == std::string::npos ? 0 : first);
            readings.push_back(std::move(item));
        });
    };
    r.object([&](const std::string& key) {
        if (key == "schemaVersion") batch.version = std::stoi(r.skip());
        else if (key == "clock") r.object([&](const std::string& k) { if (k == "step") batch.step = detail::counter(r.string(), "clock.step"); else r.skip(); });
        else if (key == "observations") read_items(false);
        else if (key == "frames") read_items(true);
        else if (key == "samples") r.array([&] {
            Sample s;
            r.object([&](const std::string& k) {
                if (k == "id") s.id = r.string();
                else if (k == "step") s.sample_step = detail::counter(r.string(), "step");
                else if (k == "sequence") { s.sequence = detail::counter(r.string(), "sequence"); s.has_sequence = true; }
                else if (k == "deliveredStep") s.delivered_step = detail::counter(r.string(), "deliveredStep");
                else if (k == "delivery") s.delivery = r.string();
                else if (k == "delayedSteps") s.delayed_steps = detail::counter(r.string(), "delayedSteps");
                else if (k == "status") s.status = r.string();
                else if (k == "detail") s.detail = r.string();
                else if (k == "sampleTimeS") { s.sample_time_s = std::stod(r.skip()); s.has_times = true; }
                else if (k == "deliveredTimeS") s.delivered_time_s = std::stod(r.skip());
                else if (k == "failure") s.failure = r.string();
                else r.skip();
            });
            batch.samples.push_back(std::move(s));
        });
        else if (key == "devices") r.array([&] {
            Device d;
            r.object([&](const std::string& k) {
                if (k == "id") d.id = r.string();
                else if (k == "kind") d.kind = r.string();
                else if (k == "deviceStatus") d.device_status = r.string();
                else if (k == "detail") d.detail = r.string();
                else if (k == "lastSampleStep") { d.last_sample_step = detail::counter(r.string(), "lastSampleStep"); d.has_last = true; }
                else if (k == "nextDueStep") { d.next_due_step = detail::counter(r.string(), "nextDueStep"); d.has_next = true; }
                else r.skip();
            });
            batch.devices.push_back(std::move(d));
        });
        else r.skip();
    });
    if (batch.version == 1) {
        for (const auto& item : readings) {
            if (item.frame) {                                  // 读数之外另有画面：并进同一个样本（读数在前，observations 先于 frames）
                bool merged = false;
                for (auto& s : batch.samples)
                    if (!s.frame && s.picture.empty() && s.id == item.id && std::to_string(s.sample_step) == item.step) {
                        s.picture = item.raw; s.sequence = detail::counter(item.frame_number, "frame"); s.has_sequence = true; merged = true;
                        break;
                    }
                if (merged) continue;
            }
            Sample s; s.id = item.id; s.kind = item.kind; s.sample_step = detail::counter(item.step, "step"); s.delivered_step = source_step;
            s.reading = item.raw; s.frame = item.frame;
            if (item.frame) { s.sequence = detail::counter(item.frame_number, "frame"); s.has_sequence = true; }
            batch.samples.push_back(std::move(s));
        }
        return batch;
    }
    if (batch.version != 2 && batch.version != 3) throw std::runtime_error("不认识的传感器样本版本：" + std::to_string(batch.version));
    std::vector<bool> used(readings.size(), false);
    for (auto& s : batch.samples) {
        if (s.delivered_step < s.sample_step || s.delivered_step > batch.step || (s.delivery == "delayed") != (s.delayed_steps > 0) ||
            s.delivered_step - s.sample_step != s.delayed_steps)
            throw std::runtime_error("设备 " + s.id + " 第 " + std::to_string(s.sample_step) + " 步的交付步不对");
        if (s.has_times != (batch.version == 3) || (batch.version == 3 && (!(s.sample_time_s >= 0) || s.delivered_time_s < s.sample_time_s)) ||
            (!s.failure.empty() && s.failure != "off" && s.failure != "stuck" && s.failure != "drop"))
            throw std::runtime_error("设备 " + s.id + " 第 " + std::to_string(s.sample_step) + " 步的时刻或失效种类不对");
        for (std::size_t i = 0; i < readings.size(); ++i) {            // 读数、画面各至多一项（侧扫强度线两项都有）
            if (used[i] || readings[i].id != s.id || readings[i].step != std::to_string(s.sample_step)) continue;
            if (s.status == "dropped") throw std::runtime_error("设备 " + s.id + " 丢失的样本不该有读数");
            used[i] = true; s.kind = readings[i].kind;
            if (s.reading.empty()) { s.reading = readings[i].raw; s.frame = readings[i].frame; }
            else if (readings[i].frame && !s.frame) s.picture = readings[i].raw;
            else throw std::runtime_error("设备 " + s.id + " 第 " + std::to_string(s.sample_step) + " 步有两项读数或两幅画面");
        }
    }
    for (bool u : used) if (!u) throw std::runtime_error("有读数或画面没有出现在样本索引里");
    for (auto& s : batch.samples)
        if (s.kind.empty()) for (const auto& d : batch.devices) if (d.id == s.id) s.kind = d.kind;
    return batch;
}

}  // namespace oceansim::samples

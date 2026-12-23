// 读成像画面（成像帧 oceansim-imaging-frames/1、/2）：相机、成像声呐、侧扫强度线、多波束、避碰声呐的一幅画面，连同几何参数。
// 单个头文件，只用标准库（C++17）；JSON 的读法和样本的解析用同目录的 sensor_samples.hpp（也只用标准库）。协议见 docs/协议/成像帧协议.md。
//
// 画面从三个地方来，读出来都是同样的 Frame（设备、采样步、帧号、编码、宽高、通道、几何、字节）：
//   1. 外部程序收到的样本（control.input 的 sensor_samples_json）：大画面的字节在 sensor.frames 上，linkfw_client.hpp 自动收进 link.frames()
//        auto lookup = [&](const std::string& sha) { return link.frames().get(sha); };
//        for (const auto& f : oceansim::frames::from_samples(input.sensor_samples_json(), input.source_step(), lookup)) ...
//   2. 只读订阅 sensor.imaging 的内容（payloadJson）：oceansim::frames::from_imaging(payload_json, lookup)
//   3. 运行记录：命令行记录的 <参与者>/imaging.ndjson（大画面的字节在同目录 imaging-frames-NNNN.bin），
//      或桌面记录的 imaging-frames-NNNN.ndjson（/1 一行一步、带 dataBase64；/2 一行一幅、字节在同名 .bin）：
//        for (const auto& f : oceansim::frames::read_record("records/run-1/auv-1")) ...
// 每一幅都核对字节数（宽 × 高 × 通道 × 每个值的字节数，rgb16 和声呐 16 位输出链的 u16le-beam-major、u16le-sidescan-line 为 2），/2 的大画面和记录里的另核 SHA-256；对不上抛 std::runtime_error。
#pragma once
#include "sensor_samples.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace oceansim::frames {

inline constexpr std::size_t inline_bytes = 16384;          // /2 里不超过它的画面仍内联 dataBase64

// 一幅画面。json 是元数据原文（frames[] 的一项，或命令行记录的一行）；data 是整幅字节。
struct Frame {
    std::string id, kind, encoding;
    std::string source;                                     // samples / imaging / record
    std::uint64_t step = 0, frame = 0;                      // 采样步、帧号
    std::uint32_t width = 0, height = 0, channels = 0;
    std::vector<std::pair<std::string, double>> geometry;   // 按原文的次序
    bool has_blob = false;                                  // /2 的大画面：只带引用
    std::uint64_t blob_bytes = 0;
    std::uint32_t blob_index = 0;
    std::string blob_sha256;
    std::string bytes_at_file;                              // 命令行记录：字节在哪个 .bin、从哪里起
    std::uint64_t bytes_at_offset = 0;
    std::string data_base64;                                // 内联的画面（解开后放进 data）
    std::string json;
    std::vector<std::uint8_t> data;

    bool has(const std::string& key) const { for (const auto& g : geometry) if (g.first == key) return true; return false; }
    double geo(const std::string& key) const {
        for (const auto& g : geometry) if (g.first == key) return g.second;
        throw std::runtime_error("画面 " + id + " 的几何里没有 " + key);
    }
    double geo(const std::string& key, double fallback) const { return has(key) ? geo(key) : fallback; }
    std::size_t bytes_per_value() const { return encoding == "rgb16" || encoding == "u16le-beam-major" || encoding == "u16le-sidescan-line" ? 2 : 1; }
    std::size_t expected_bytes() const { return std::size_t(width) * height * channels * bytes_per_value(); }

    // 相机内参（像素，OpenCV 写法）：L2 的几何里就有；L1 按 hfovDeg 和针孔模型算，主点在画面中心（cx = 宽/2 − 0.5）
    void camera_matrix(double* fx, double* fy, double* cx, double* cy) const {
        if (has("fxPx")) { *fx = geo("fxPx"); *fy = geo("fyPx"); *cx = geo("cxPx"); *cy = geo("cyPx"); return; }
        const double f = 0.5 * width / std::tan(geo("hfovDeg") * 3.14159265358979323846 / 360.0);
        *fx = *fy = f; *cx = 0.5 * width - 0.5; *cy = 0.5 * height - 0.5;
    }
    // 成像声呐（u8-beam-major：一行一个波束、由左到右；行内由近到远）
    double beam_azimuth_deg(std::size_t beam) const { const double h = geo("horizontalDeg"); return -h / 2 + (beam + 0.5) * h / height; }
    double bin_range_m(std::size_t bin) const {
        const double lo = geo("minRangeM"), hi = geo("maxRangeM");
        return lo + (bin + 0.5) * (hi - lo) / width;
    }
    std::uint8_t sonar_cell(std::size_t beam, std::size_t bin) const { return data.at(beam * width + bin); }
};

namespace detail {
using samples::detail::Reader;

// SHA-256（小写十六进制）
inline std::string sha256_hex(const std::uint8_t* bytes, std::size_t size) {
    static constexpr std::uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    auto rotr = [](std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); };
    auto block = [&](const std::uint8_t* p) {
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i) w[i] = (std::uint32_t(p[4 * i]) << 24) | (std::uint32_t(p[4 * i + 1]) << 16) | (std::uint32_t(p[4 * i + 2]) << 8) | p[4 * i + 3];
        for (int i = 16; i < 64; ++i) w[i] = w[i - 16] + (rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3)) + w[i - 7] + (rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10));
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t t1 = hh + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const std::uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    };
    std::size_t at = 0;
    for (; at + 64 <= size; at += 64) block(bytes + at);              // 整块直接算，不复制（一幅可到 4 MiB）
    std::uint8_t tail[128] = {};
    const std::size_t rest = size - at;
    for (std::size_t i = 0; i < rest; ++i) tail[i] = bytes[at + i];
    tail[rest] = 0x80;
    const std::size_t total = rest < 56 ? 64 : 128;
    const std::uint64_t bits = static_cast<std::uint64_t>(size) * 8;
    for (int i = 0; i < 8; ++i) tail[total - 1 - i] = static_cast<std::uint8_t>(bits >> (8 * i));
    block(tail);
    if (total == 128) block(tail + 64);
    static constexpr char hex[] = "0123456789abcdef";
    std::string out;
    for (std::uint32_t v : h) for (int s = 28; s >= 0; s -= 4) out += hex[(v >> s) & 15];
    return out;
}
inline std::string sha256_hex(const std::vector<std::uint8_t>& bytes) { return sha256_hex(bytes.data(), bytes.size()); }
inline std::string sha256_hex(const std::string& bytes) { return sha256_hex(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()); }

inline std::vector<std::uint8_t> base64_decode(const std::string& text) {
    std::vector<std::uint8_t> out;
    out.reserve(text.size() / 4 * 3);
    std::uint32_t buffer = 0;
    int bits = 0;
    for (const char c : text) {
        int v;
        if (c >= 'A' && c <= 'Z') v = c - 'A';
        else if (c >= 'a' && c <= 'z') v = c - 'a' + 26;
        else if (c >= '0' && c <= '9') v = c - '0' + 52;
        else if (c == '+') v = 62;
        else if (c == '/') v = 63;
        else if (c == '=') break;
        else throw std::runtime_error("base64 里有不认识的字符");
        buffer = (buffer << 6) | static_cast<std::uint32_t>(v);
        bits += 6;
        if (bits >= 8) { bits -= 8; out.push_back(static_cast<std::uint8_t>((buffer >> bits) & 0xff)); }
    }
    return out;
}
// 数字或十进制字符串（宿主把步号、帧号写成字符串，64 位不丢位）
inline std::uint64_t counter(std::string raw) {
    if (!raw.empty() && raw.front() == '"') raw = raw.substr(1, raw.size() - 2);
    return samples::detail::counter(raw, "计数");
}
inline std::string trimmed(std::string raw) {
    const auto first = raw.find_first_not_of(" \n\r\t");
    return first == std::string::npos ? std::string() : raw.substr(first);
}
inline std::string read_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("打不开 " + path.u8string());
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}
inline std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (at < text.size()) {
        std::size_t end = text.find('\n', at);
        if (end == std::string::npos) end = text.size();
        std::string line = text.substr(at, end - at);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.find_first_not_of(" \t") != std::string::npos) out.push_back(std::move(line));
        at = end + 1;
    }
    return out;
}
// 元数据的一个成员（读到 frame 上）；返回 false 表示不认识，由调用方跳过
inline bool meta_member(Reader& r, const std::string& key, Frame& f) {
    if (key == "id") f.id = r.string();
    else if (key == "kind") f.kind = r.string();
    else if (key == "step") f.step = counter(r.skip());
    else if (key == "frame") f.frame = counter(r.skip());
    else if (key == "encoding") f.encoding = r.string();
    else if (key == "width") f.width = static_cast<std::uint32_t>(counter(r.skip()));
    else if (key == "height") f.height = static_cast<std::uint32_t>(counter(r.skip()));
    else if (key == "channels") f.channels = static_cast<std::uint32_t>(counter(r.skip()));
    else if (key == "geometry") r.object([&](const std::string& k) { f.geometry.emplace_back(k, std::stod(r.skip())); });
    else if (key == "dataBase64") f.data_base64 = r.string();
    else if (key == "blob") {
        f.has_blob = true;
        r.object([&](const std::string& k) {
            if (k == "bytes") f.blob_bytes = counter(r.skip());
            else if (k == "sha256") f.blob_sha256 = r.string();
            else if (k == "index") f.blob_index = static_cast<std::uint32_t>(counter(r.skip()));
            else r.skip();
        });
    } else if (key == "bytesAt") {
        r.object([&](const std::string& k) {
            if (k == "file") f.bytes_at_file = r.string();
            else if (k == "offset") f.bytes_at_offset = counter(r.skip());
            else r.skip();
        });
    } else return false;
    return true;
}
inline void check_size(const Frame& f, const std::string& where) {
    if (f.data.size() != f.expected_bytes())
        throw std::runtime_error(where + "：设备 " + f.id + " 第 " + std::to_string(f.step) + " 步的画面字节数 " + std::to_string(f.data.size()) +
                                 " 与尺寸不符（应为 " + std::to_string(f.expected_bytes()) + "）");
}
inline void check_digest(const Frame& f, std::uint64_t bytes, const std::string& sha, const std::string& where) {
    if (f.data.size() != bytes || sha256_hex(f.data) != sha)
        throw std::runtime_error(where + "：设备 " + f.id + " 第 " + std::to_string(f.step) + " 步的画面字节与字节数或 SHA-256 不符");
}
}  // namespace detail

// 大画面的字节按 SHA-256 去哪里取：返回整幅字节（std::string）或 nullptr（还没收到）。
// 接 linkfw_client.hpp：[&](const std::string& sha) { return link.frames().get(sha); }
using Lookup = std::function<const std::string*(const std::string& sha256)>;

// 元数据一项（JSON 文本）→ Frame（还没有字节）
inline Frame parse_meta(const std::string& json) {
    Frame f;
    detail::Reader r(json);
    r.object([&](const std::string& key) { if (!detail::meta_member(r, key, f)) r.skip(); });
    f.json = detail::trimmed(json);
    return f;
}

// 补上字节：内联的解 base64；/2 的大画面按 SHA-256 从 lookup 取并核对
inline void fill(Frame& f, const Lookup& lookup, const std::string& where = "画面") {
    if (!f.data_base64.empty() || !f.has_blob) {
        f.data = detail::base64_decode(f.data_base64);
        f.data_base64.clear();
        if (f.has_blob) detail::check_digest(f, f.blob_bytes, f.blob_sha256, where);
    } else {
        const std::string* found = lookup ? lookup(f.blob_sha256) : nullptr;
        if (!found) throw std::runtime_error(where + "：设备 " + f.id + " 第 " + std::to_string(f.step) + " 步的画面字节（sha256 " + f.blob_sha256.substr(0, 12) +
                                             "…）还没从 sensor.frames 收到");
        f.data.assign(found->begin(), found->end());
        detail::check_digest(f, f.blob_bytes, f.blob_sha256, where);
    }
    detail::check_size(f, where);
}

// 外控输入里的传感器样本（sensor_samples_json，/1、/2、/3）→ 画面，按样本的次序（侧扫强度线这种读数之外另有画面的也算）
inline std::vector<Frame> from_samples(const std::string& samples_json, std::uint64_t source_step, const Lookup& lookup = nullptr) {
    std::vector<Frame> out;
    for (const auto& s : samples::parse(samples_json, source_step).samples) {
        const std::string& raw = s.frame ? s.reading : s.picture;
        if (raw.empty()) continue;
        Frame f = parse_meta(raw);
        f.source = "samples";
        fill(f, lookup, "传感器样本");
        out.push_back(std::move(f));
    }
    return out;
}

// sensor.imaging 的内容：payloadJson 的文本（{"schemaVersion","clock","frames":[...]}），或整条报文（带 payloadJson）
inline std::vector<Frame> from_imaging(const std::string& json, const Lookup& lookup = nullptr) {
    std::vector<Frame> out;
    std::string payload;
    {
        detail::Reader r(json);
        r.object([&](const std::string& key) { if (key == "payloadJson") payload = r.string(); else r.skip(); });
    }
    const std::string& doc = payload.empty() ? json : payload;
    detail::Reader r(doc);
    r.object([&](const std::string& key) {
        if (key != "frames") { r.skip(); return; }
        r.array([&] {
            Frame f = parse_meta(r.skip());
            f.source = "imaging";
            fill(f, lookup, "sensor.imaging");
            out.push_back(std::move(f));
        });
    });
    return out;
}

namespace detail {
class Bins {                                                 // 记录目录里的 .bin：按文件名、起点、字节数读
public:
    explicit Bins(std::filesystem::path folder) : folder_(std::move(folder)) {}
    std::vector<std::uint8_t> read(const std::string& name, std::uint64_t offset, std::uint64_t size) {
        if (name.find('/') != std::string::npos || name.find('\\') != std::string::npos || name.size() < 5 || name.substr(name.size() - 4) != ".bin")
            throw std::runtime_error("记录里的字节文件名不对：" + name);
        auto& in = files_[name];
        if (!in.is_open()) { in.open(folder_ / std::filesystem::u8path(name), std::ios::binary); if (!in) throw std::runtime_error("打不开 " + name); }
        std::vector<std::uint8_t> out(static_cast<std::size_t>(size));
        in.clear();
        in.seekg(static_cast<std::streamoff>(offset));
        in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(size));
        if (static_cast<std::uint64_t>(in.gcount()) != size) throw std::runtime_error(name + " 在 " + std::to_string(offset) + " 起不够 " + std::to_string(size) + " 字节");
        return out;
    }
private:
    std::filesystem::path folder_;
    std::map<std::string, std::ifstream> files_;
};
inline std::vector<std::filesystem::path> record_files(const std::filesystem::path& path) {
    namespace fs = std::filesystem;
    if (fs::is_regular_file(path)) return {path};
    if (fs::is_regular_file(path / "imaging.ndjson")) return {path / "imaging.ndjson"};
    std::vector<fs::path> out;
    static const std::regex desktop("imaging-frames-[0-9]{4}\\.ndjson");
    for (const auto& entry : fs::directory_iterator(path))
        if (entry.is_regular_file() && std::regex_match(entry.path().filename().u8string(), desktop)) out.push_back(entry.path());
    std::sort(out.begin(), out.end());
    if (out.empty()) throw std::runtime_error(path.u8string() + " 里既没有 imaging.ndjson（命令行记录），也没有 imaging-frames-NNNN.ndjson（桌面记录）");
    return out;
}
}  // namespace detail

// 运行记录里的画面，按记录的次序。path：命令行记录的参与者目录（或其中的 imaging.ndjson），或桌面记录的运行目录（或其中一个 imaging-frames-NNNN.ndjson）
inline std::vector<Frame> read_record(const std::filesystem::path& path) {
    std::vector<Frame> out;
    for (const auto& name : detail::record_files(path)) {
        detail::Bins bins(name.parent_path());
        const std::string text = detail::read_file(name);
        int number = 0;
        for (const std::string& line : detail::lines_of(text)) {
            ++number;
            const std::string where = name.filename().u8string() + " 第 " + std::to_string(number) + " 行";
            detail::Reader r(line);
            Frame f;
            std::string frames_raw, frame_raw, sha;
            std::uint64_t bytes = 0, offset = 0;
            bool desktop2 = false;
            r.object([&](const std::string& key) {
                if (key == "frames") frames_raw = r.skip();                                     // 桌面 /1：一行一步
                else if (key == "frame" && r.peek() == '{') { frame_raw = r.skip(); desktop2 = true; }   // 桌面 /2：一行一幅
                else if (key == "bytes") bytes = detail::counter(r.skip());
                else if (key == "sha256") sha = r.string();
                else if (key == "offset") offset = detail::counter(r.skip());
                else if (!detail::meta_member(r, key, f)) r.skip();                             // 命令行：这一行就是元数据
            });
            if (!frames_raw.empty()) {
                for (auto& item : from_imaging("{\"frames\":" + frames_raw + "}")) { item.source = "record"; out.push_back(std::move(item)); }
                continue;
            }
            if (desktop2) {
                f = parse_meta(frame_raw);
                const std::string stem = name.filename().u8string();
                f.data = bins.read(stem.substr(0, stem.size() - 7) + ".bin", offset, bytes);
                detail::check_digest(f, bytes, sha, where);
            } else {
                f.json = detail::trimmed(line);
                if (f.has_blob) {
                    if (f.bytes_at_file.empty()) throw std::runtime_error(where + "：只有 blob 引用，没有 bytesAt");
                    f.data = bins.read(f.bytes_at_file, f.bytes_at_offset, f.blob_bytes);
                    detail::check_digest(f, f.blob_bytes, f.blob_sha256, where);
                } else {
                    f.data = detail::base64_decode(f.data_base64);
                    f.data_base64.clear();
                }
            }
            detail::check_size(f, where);
            f.source = "record";
            out.push_back(std::move(f));
        }
    }
    return out;
}

// sensor.frames 的 JSON 内容（FrameBlobs：step、blobs[]{device, frame, sha256, data(Base64), offset, bytes, index}）收成 SHA-256 → 整幅字节。
// 用 linkfw_client.hpp 时不需要它（客户端自己收进 link.frames()）；读示例自带的接收记录、或自己用 JSON 编码收报文时用。
class BlobMap {
public:
    void feed_json(const std::string& body) {
        detail::Reader r(body);
        r.object([&](const std::string& key) {
            if (key != "blobs") { r.skip(); return; }
            r.array([&] {
                std::string sha, data;
                std::uint64_t offset = 0, total = 0;
                r.object([&](const std::string& k) {
                    if (k == "sha256") sha = r.string();
                    else if (k == "data") { const auto bytes = detail::base64_decode(r.string()); data.assign(bytes.begin(), bytes.end()); }
                    else if (k == "offset") offset = detail::counter(r.skip());
                    else if (k == "bytes") total = detail::counter(r.skip());
                    else r.skip();
                });
                if (sha.size() != 64 || done_.count(sha)) return;
                if (!total) total = data.size();
                auto& pieces = parts_[sha];
                pieces[offset] = std::move(data);
                std::size_t have = 0;
                for (const auto& p : pieces) have += p.second.size();
                if (have < total) return;
                std::string whole;
                for (const auto& p : pieces) { if (p.first != whole.size()) break; whole += p.second; }
                parts_.erase(sha);
                if (whole.size() != total || detail::sha256_hex(whole) != sha) { ++mismatched; return; }
                done_.emplace(sha, std::move(whole));
            });
        });
    }
    const std::string* get(const std::string& sha256) const { const auto found = done_.find(sha256); return found == done_.end() ? nullptr : &found->second; }
    Lookup lookup() const { return [this](const std::string& sha) { return get(sha); }; }
    std::uint64_t mismatched = 0;
private:
    std::map<std::string, std::string> done_;
    std::map<std::string, std::map<std::uint64_t, std::string>> parts_;
};

// 本仓库示例自带的接收记录（SDK 收到的报文一行一条：{"channel","period","participant","body"}）里的画面，按收到的次序：
// sensor.frames 收进 BlobMap，control.input 的样本、sensor.imaging 的内容各按上面的读法取画面（source 为 samples / imaging）
inline std::vector<Frame> read_capture(const std::filesystem::path& path) {
    std::vector<Frame> out;
    BlobMap blobs;
    for (const std::string& line : detail::lines_of(detail::read_file(path))) {
        detail::Reader r(line);
        std::string channel, body;
        r.object([&](const std::string& key) { if (key == "channel") channel = r.string(); else if (key == "body") body = r.skip(); else r.skip(); });
        if (channel == "sensor.frames") blobs.feed_json(body);
        else if (channel == "sensor.imaging") for (auto& f : from_imaging(body, blobs.lookup())) out.push_back(std::move(f));
        else if (channel == "control.input") {
            std::string samples_json;
            std::uint64_t source_step = 0;
            detail::Reader b(body);
            b.object([&](const std::string& key) {
                if (key == "sensorSamplesJson") samples_json = b.string();
                else if (key == "sourceStep") source_step = detail::counter(b.skip());
                else b.skip();
            });
            for (auto& f : from_samples(samples_json, source_step, blobs.lookup())) out.push_back(std::move(f));
        }
    }
    return out;
}

}  // namespace oceansim::frames

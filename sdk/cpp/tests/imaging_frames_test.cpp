// imaging_frames.hpp 的离线测试：读本仓库自带的小样本（sdk/samples/imaging-frames，由平台的一次真实运行生成）。
//   imaging_frames_test <样本目录> <用例>
// 用例：
//   record    命令行记录：每一幅的字节数、SHA-256 和记录行的 blob 引用一致；相机、声呐的几何和公式
//   capture   接收记录：样本（control.input + sensor.frames）和 sensor.imaging 读出的每一幅和记录逐字节相同、一幅不缺
//   desktop   同一份画面写成桌面记录的写法（/2 一行一幅 + .bin；/1 一行一步、内联）再读回来，逐字节相同
//   tampered  .bin 里改一个字节、少一段，读的时候报错而不是交出错的画面；没收到字节的引用报“还没从 sensor.frames 收到”
//   sha256    SHA-256 的标准测试向量；base64
#include "imaging_frames.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace fs = std::filesystem;
namespace of = oceansim::frames;

namespace {
int failures = 0;
void expect(bool ok, const std::string& what) {
    std::printf("%s  %s\n", ok ? "通过" : "失败", what.c_str());
    if (!ok) ++failures;
}
std::string key(const of::Frame& f) { return f.id + "@" + std::to_string(f.step); }
std::string base64(const std::vector<std::uint8_t>& data) {
    static const char* t = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    std::size_t i = 0;
    for (; i + 2 < data.size(); i += 3) {
        const unsigned v = (data[i] << 16) | (data[i + 1] << 8) | data[i + 2];
        out += t[v >> 18]; out += t[(v >> 12) & 63]; out += t[(v >> 6) & 63]; out += t[v & 63];
    }
    if (i + 1 == data.size()) { const unsigned v = data[i] << 16; out += t[v >> 18]; out += t[(v >> 12) & 63]; out += "=="; }
    else if (i + 2 == data.size()) { const unsigned v = (data[i] << 16) | (data[i + 1] << 8); out += t[v >> 18]; out += t[(v >> 12) & 63]; out += t[(v >> 6) & 63]; out += '='; }
    return out;
}
// 元数据原文去掉 bytesAt（命令行记录才有），得到样本 / sensor.imaging 里的那一项
std::string without_place(const std::string& json) {
    const auto at = json.find(",\"bytesAt\":");
    return at == std::string::npos ? json : json.substr(0, at) + "}";
}
bool throws(const std::function<void()>& body, const std::string& words) {
    try { body(); } catch (const std::exception& e) { return std::string(e.what()).find(words) != std::string::npos; }
    return false;
}

void record_case(const fs::path& sample) {
    const auto frames = of::read_record(sample / "record");
    expect(frames.size() == 6, "记录里 6 幅（相机、声呐、小相机各 2 幅）");
    int blobs = 0;
    for (const auto& f : frames) {
        if (f.has_blob) {
            ++blobs;
            expect(f.data.size() == f.blob_bytes && of::detail::sha256_hex(f.data) == f.blob_sha256 && f.bytes_at_file == "imaging-frames-0000.bin",
                   f.id + " 第 " + std::to_string(f.step) + " 步：大画面从 .bin 读出，字节数和 SHA-256 与 blob 引用相同");
        }
        expect(f.data.size() == f.expected_bytes() && f.source == "record", f.id + " 第 " + std::to_string(f.step) + " 步：字节数 = 宽 × 高 × 通道");
    }
    expect(blobs == 4, "大于 16 KiB 的 4 幅只带 blob 引用，小相机 2 幅内联");
    for (const auto& f : frames) {
        if (f.id == "cam") {
            double fx, fy, cx, cy;
            f.camera_matrix(&fx, &fy, &cx, &cy);
            const double want = 0.5 * f.width / std::tan(f.geo("hfovDeg") * 3.14159265358979323846 / 360);
            expect(f.encoding == "rgb8" && f.width == 128 && f.height == 96 && f.channels == 3 && std::abs(fx - want) < 1e-9 && fx == fy &&
                   cx == 63.5 && cy == 47.5 && f.geo("k1") == -0.08 && f.geo("k2") == 0.01 && f.geo("p1") == 0,
                   "相机 L2 几何：fx = fy = (宽/2)/tan(hfov/2)，cx = 宽/2 − 0.5，畸变 k1 −0.08、k2 0.01");
        } else if (f.id == "fls") {
            expect(f.encoding == "u8-beam-major" && f.height == 48 && f.width == 384 && f.channels == 1 && f.kind == "imaging-sonar",
                   "成像声呐：u8-beam-major，高 = 48 个波束，宽 = 384 个距离单元");
            expect(std::abs(f.beam_azimuth_deg(0) - (-45 + 90.0 / 48 / 2)) < 1e-12 && std::abs(f.beam_azimuth_deg(47) - (45 - 90.0 / 48 / 2)) < 1e-12 &&
                   std::abs(f.bin_range_m(0) - (0.5 + 39.5 / 384 / 2)) < 1e-12 && f.has("directivityIndexDb") && f.has("rangeResolutionM") &&
                   f.has("noiseLevelDb") && f.geo("dynamicRangeDb") == 70,
                   "声呐几何：波束方位、单元斜距按公式；L2 另有 directivityIndexDb、rangeResolutionM");
        } else {
            double fx, fy, cx, cy;
            f.camera_matrix(&fx, &fy, &cx, &cy);
            expect(f.encoding == "gray8" && f.channels == 1 && !f.has_blob && f.data.size() == 64 * 48 && cx == 31.5, "小相机 gray8 64×48：内联，几何同样有内参");
        }
    }
}

void capture_case(const fs::path& sample) {
    const auto record = of::read_record(sample / "record");
    std::map<std::string, const of::Frame*> by_key;
    for (const auto& f : record) by_key[key(f)] = &f;
    const auto received = of::read_capture(sample / "capture.ndjson");
    for (const char* source : {"samples", "imaging"}) {
        std::map<std::string, int> seen;
        bool same = true;
        for (const auto& f : received) {
            if (f.source != source) continue;
            ++seen[key(f)];
            const auto found = by_key.find(key(f));
            same = same && found != by_key.end() && found->second->data == f.data && without_place(found->second->json) == f.json;
        }
        bool once = seen.size() == by_key.size();
        for (const auto& s : seen) once = once && s.second == 1;
        expect(once, std::string("从") + (source == std::string("samples") ? "样本" : "sensor.imaging") + "读出记录里的每一幅，各一次");
        expect(same, std::string("从") + (source == std::string("samples") ? "样本" : "sensor.imaging") + "读出的每一幅和记录逐字节相同（元数据原文也相同）");
    }
}

void desktop_case(const fs::path& sample, const fs::path& work) {
    const auto record = of::read_record(sample / "record");
    fs::remove_all(work);
    fs::create_directories(work);
    {   // /2：一行一幅，字节顺序追加进同名 .bin
        std::ofstream index(work / "imaging-frames-0000.ndjson", std::ios::binary), bin(work / "imaging-frames-0000.bin", std::ios::binary);
        std::uint64_t offset = 0;
        for (const auto& f : record) {
            index << "{\"schemaVersion\":2,\"clock\":{\"step\":\"" << f.step + 1 << "\",\"seconds\":0.5},\"frame\":" << without_place(f.json)
                  << ",\"bytes\":" << f.data.size() << ",\"sha256\":\"" << of::detail::sha256_hex(f.data) << "\",\"offset\":" << offset << "}\n";
            bin.write(reinterpret_cast<const char*>(f.data.data()), static_cast<std::streamsize>(f.data.size()));
            offset += f.data.size();
        }
    }
    auto back = of::read_record(work);
    bool same = back.size() == record.size();
    for (std::size_t i = 0; same && i < back.size(); ++i) same = back[i].data == record[i].data && back[i].id == record[i].id && back[i].step == record[i].step;
    expect(same, "桌面记录 /2（imaging-frames-0000.ndjson 一行一幅 + .bin）读回来逐字节相同");
    fs::remove_all(work);
    fs::create_directories(work);
    {   // /1：一行一步，frames[] 每幅内联 dataBase64
        std::ofstream index(work / "imaging-frames-0000.ndjson", std::ios::binary);
        for (const auto& f : record) {
            std::string meta = without_place(f.json);                   // 去掉 blob 或内联的字节，下面重新内联
            const auto cut = std::min(meta.find(",\"blob\":"), meta.find(",\"dataBase64\":"));
            if (cut != std::string::npos) meta = meta.substr(0, cut) + "}";
            meta.pop_back();
            index << "{\"schemaVersion\":1,\"clock\":{\"step\":\"" << f.step + 1 << "\",\"seconds\":0.5},\"frames\":[" << meta << ",\"dataBase64\":\""
                  << base64(f.data) << "\"}]}\r\n";                    // CRLF 也认
        }
    }
    back = of::read_record(work);
    same = back.size() == record.size();
    for (std::size_t i = 0; same && i < back.size(); ++i) same = back[i].data == record[i].data && back[i].geometry == record[i].geometry;
    expect(same, "桌面记录 /1（一行一步、内联 dataBase64，CRLF 换行）读回来逐字节相同");
    fs::remove_all(work);
}

void tampered_case(const fs::path& sample, const fs::path& work) {
    fs::remove_all(work);
    fs::create_directories(work);
    fs::copy_file(sample / "record" / "imaging.ndjson", work / "imaging.ndjson");
    std::string bin = of::detail::read_file(sample / "record" / "imaging-frames-0000.bin");
    bin[1000] = static_cast<char>(bin[1000] ^ 1);
    std::ofstream(work / "imaging-frames-0000.bin", std::ios::binary).write(bin.data(), static_cast<std::streamsize>(bin.size()));
    expect(throws([&] { of::read_record(work); }, "SHA-256"), ".bin 改了一个字节：读的时候报字节与 SHA-256 不符");
    bin[1000] = static_cast<char>(bin[1000] ^ 1);                      // 改回来，再截短
    std::ofstream(work / "imaging-frames-0000.bin", std::ios::binary).write(bin.data(), 50000);
    expect(throws([&] { of::read_record(work); }, "不够"), ".bin 少了一段：报不够字节");
    fs::remove_all(work);
    const auto record = of::read_record(sample / "record");
    for (const auto& f : record)
        if (f.has_blob) {
            const std::string doc = "{\"schemaVersion\":2,\"clock\":{\"step\":\"0\"},\"frames\":[" + without_place(f.json) + "]}";
            expect(throws([&] { of::from_imaging(doc); }, "还没从 sensor.frames 收到"), "只有引用、没收到字节：报“还没从 sensor.frames 收到”");
            std::string wrong(f.data.begin(), f.data.end());
            wrong[0] = static_cast<char>(wrong[0] ^ 1);
            expect(throws([&] { of::from_imaging(doc, [&](const std::string&) { return &wrong; }); }, "SHA-256"), "取到的字节和引用的摘要不符：报错");
            break;
        }
}

void sha_case() {
    expect(of::detail::sha256_hex(std::string()) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "SHA-256 空串");
    expect(of::detail::sha256_hex(std::string("abc")) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA-256 abc");
    expect(of::detail::sha256_hex(std::string("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")) ==
           "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1", "SHA-256 56 字节（补位跨两块）");
    std::string million(1000000, 'a');
    expect(of::detail::sha256_hex(million) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0", "SHA-256 一百万个 a");
    const auto bytes = of::detail::base64_decode("AAEC/w==");
    expect(bytes == std::vector<std::uint8_t>{0, 1, 2, 255}, "base64");
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) { std::fprintf(stderr, "用法：imaging_frames_test <样本目录> record|capture|desktop|tampered|sha256\n"); return 2; }
    const fs::path sample = fs::u8path(argv[1]);
    const std::string which = argv[2];
    const fs::path work = fs::temp_directory_path() / ("osn-imaging-frames-test-" + which);
    try {
        if (which == "record") record_case(sample);
        else if (which == "capture") capture_case(sample);
        else if (which == "desktop") desktop_case(sample, work);
        else if (which == "tampered") tampered_case(sample, work);
        else if (which == "sha256") sha_case();
        else { std::fprintf(stderr, "不认识的用例：%s\n", which.c_str()); return 2; }
    } catch (const std::exception& e) {
        std::printf("失败  出错：%s\n", e.what());
        return 1;
    }
    return failures ? 1 : 0;
}

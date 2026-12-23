// 示例：读成像声呐画面（imaging_frames.hpp，只用标准库）。把每一幅（波束 × 距离单元）按方位、斜距换成笛卡尔的扇形图存成 PGM，打印几何。
//
//   read_sonar_frames                                   读本仓库自带的小样本（从可执行文件往上找 sdk/samples/imaging-frames；找不到就用 --record）
//   read_sonar_frames --record <记录目录> [--out sonar]  运行记录：命令行的参与者目录（imaging.ndjson），或桌面记录的运行目录（imaging-frames-NNNN.ndjson）
//   read_sonar_frames --capture <接收记录.ndjson>        外部程序收到的报文（样本 + sensor.frames、sensor.imaging）
//   read_sonar_frames --record <目录> --list             不存图：每幅一行「来源 设备 采样步 编码 宽 高 通道 字节数 SHA-256」（所有设备，测试用）
//   选项：--device <标识> 只看这台声呐；--height <像素> 扇形图的高（缺省 400，对应 0～maxRangeM）
//
// u8-beam-major：一行一个波束（由左到右，行号 b 的方位 = −H/2 + (b + 0.5)·H/波束数），行内是距离单元（由近到远，
// 单元 n 的斜距 = minRangeM + (n + 0.5)·(maxRangeM − minRangeM)/单元数）。扇形图和 Python 示例 read_sonar_frames.py 用同一个算法。
#include "imaging_frames.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using oceansim::frames::Frame;

namespace {

// 扇形图：下边中点是声呐，向上是安装方向，向右是右舷；纵向 height 个像素对应 0～maxRangeM。最近邻取值，扇形外为 0。
std::vector<std::uint8_t> fan_image(const Frame& f, int height, int* width_out) {
    const double pi = 3.14159265358979323846;
    const double h = f.geo("horizontalDeg"), lo = f.geo("minRangeM"), hi = f.geo("maxRangeM");
    const std::size_t beams = f.height, bins = f.width;
    const double scale = hi / height;
    const double half = std::sin(std::min(h / 2, 90.0) * pi / 180);
    const int width = 2 * std::max(1, static_cast<int>(std::ceil(height * half)));
    std::vector<std::uint8_t> out(static_cast<std::size_t>(width) * height, 0);
    for (int row = 0; row < height; ++row) {
        const double forward = (height - row - 0.5) * scale;
        for (int col = 0; col < width; ++col) {
            const double right = (col + 0.5 - width / 2.0) * scale;
            const double r = std::hypot(forward, right);
            if (!(r >= lo && r < hi)) continue;
            const double azimuth = std::atan2(right, forward) * 180 / pi;
            if (!(azimuth >= -h / 2 && azimuth < h / 2)) continue;
            const std::size_t beam = std::min(beams - 1, static_cast<std::size_t>((azimuth + h / 2) / h * beams));
            const std::size_t cell = std::min(bins - 1, static_cast<std::size_t>((r - lo) / (hi - lo) * bins));
            out[static_cast<std::size_t>(row) * width + col] = f.sonar_cell(beam, cell);
        }
    }
    *width_out = width;
    return out;
}

void write_pgm(const fs::path& path, int width, int height, const std::vector<std::uint8_t>& data) {
    std::ofstream out(path, std::ios::binary);
    out << "P5\n" << width << ' ' << height << "\n255\n";
    out.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    if (!out) throw std::runtime_error("写不了 " + path.u8string());
}

void describe(const Frame& f) {
    std::printf("%s 第 %llu 步（帧号 %llu，来自 %s）：%u 束 × %u 单元，%zu 字节，SHA-256 %.16s…\n", f.id.c_str(), static_cast<unsigned long long>(f.step),
                static_cast<unsigned long long>(f.frame), f.source.c_str(), f.height, f.width, f.data.size(), oceansim::frames::detail::sha256_hex(f.data).c_str());
    std::printf("    水平 %g°（波束中心 %.3f° … %.3f°）、垂直 %g°；斜距 %g～%g m（单元中心 %.4f … %.4f m）\n", f.geo("horizontalDeg"), f.beam_azimuth_deg(0),
                f.beam_azimuth_deg(f.height - 1), f.geo("verticalDeg"), f.geo("minRangeM"), f.geo("maxRangeM"), f.bin_range_m(0), f.bin_range_m(f.width - 1));
    std::printf("    安装 偏航 %g° 俯仰 %g°；噪声级 %.2f dB，动态范围 %g dB", f.geo("mountYawDeg"), f.geo("mountPitchDeg"), f.geo("noiseLevelDb"), f.geo("dynamicRangeDb"));
    if (f.has("directivityIndexDb")) std::printf("；指向性指数 %.2f dB", f.geo("directivityIndexDb"));
    if (f.has("rangeResolutionM")) std::printf("；距离分辨率 %.4f m", f.geo("rangeResolutionM"));
    std::printf("\n");
}

fs::path find_sample(const char* argv0) {
    for (fs::path at = fs::absolute(argv0).parent_path(); !at.empty(); at = at.parent_path()) {
        const fs::path candidate = at / "sdk" / "samples" / "imaging-frames" / "record";
        if (fs::exists(candidate)) return candidate;
        if (at == at.root_path()) break;
    }
    return {};
}

}  // namespace

int main(int argc, char** argv) {
    try {
        fs::path record, capture, out = "sonar-frames";
        std::string device;
        int height = 400;
        bool list = false;
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            auto value = [&]() -> std::string { if (i + 1 >= argc) throw std::runtime_error(a + " 后面要跟一个值"); return argv[++i]; };
            if (a == "--record") record = fs::u8path(value());
            else if (a == "--capture") capture = fs::u8path(value());
            else if (a == "--out") out = fs::u8path(value());
            else if (a == "--device") device = value();
            else if (a == "--height") height = std::stoi(value());
            else if (a == "--list") list = true;
            else throw std::runtime_error("不认识的参数：" + a);
        }
        if (record.empty() && capture.empty()) record = find_sample(argv[0]);
        if (record.empty() && capture.empty()) throw std::runtime_error("没有找到自带的小样本：用 --record 或 --capture 指定输入");
        const std::vector<Frame> frames = capture.empty() ? oceansim::frames::read_record(record) : oceansim::frames::read_capture(capture);
        if (list) {
            for (const auto& f : frames)
                std::printf("%s %s %llu %s %u %u %u %zu %s\n", f.source.c_str(), f.id.c_str(), static_cast<unsigned long long>(f.step), f.encoding.c_str(),
                            f.width, f.height, f.channels, f.data.size(), oceansim::frames::detail::sha256_hex(f.data).c_str());
            return 0;
        }
        fs::create_directories(out);
        int count = 0;
        for (const auto& f : frames) {
            if (f.kind != "imaging-sonar" || (!device.empty() && f.id != device)) continue;
            describe(f);
            int width = 0;
            const auto fan = fan_image(f, height, &width);
            char name[64];
            std::snprintf(name, sizeof name, "-%06llu-", static_cast<unsigned long long>(f.step));
            const fs::path path = out / fs::u8path(f.id + name + f.source + "-fan.pgm");
            write_pgm(path, width, height, fan);
            std::printf("    扇形图 %d×%d（一个像素 %.3f m）存成 %s\n", width, height, f.geo("maxRangeM") / height, path.u8string().c_str());
            ++count;
        }
        std::printf("共 %d 幅声呐画面\n", count);
        return count ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "read_sonar_frames：%s\n", e.what());
        return 2;
    }
}

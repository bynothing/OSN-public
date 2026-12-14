#pragma once
#include <array>
#include <cstdint>
#include <string>
namespace ocean {
struct Measurement {
    uint64_t source_step=0;
    std::array<double,4> values{};
    std::string quality="ideal";
};
}

#pragma once
#include <windows.h>
#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Foundation.Collections.h>
#include <winrt/Windows.Data.Json.h>
#include <winrt/Windows.Security.Cryptography.Core.h>
#include <winrt/Windows.Security.Cryptography.h>
#include <winrt/Windows.Storage.Streams.h>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;
using namespace winrt::Windows::Data::Json;
using Force = std::array<double, 6>;

static std::string read_file(const fs::path& path, size_t limit) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    const auto length = input.tellg();
    if (!input || length < 0 || static_cast<uint64_t>(length) > limit)
        throw std::runtime_error("Missing or oversized input: " + path.u8string());
    std::string contents(static_cast<size_t>(length), '\0');
    input.seekg(0);
    if (!input.read(contents.data(), static_cast<std::streamsize>(contents.size())))
        throw std::runtime_error("Incomplete input: " + path.u8string());
    return contents;
}

static uint32_t integer(double value, uint32_t maximum) {
    if (!std::isfinite(value) || value < 0 || value > maximum || std::floor(value) != value)
        throw std::runtime_error("Invalid integer in experiment data");
    return static_cast<uint32_t>(value);
}

template <size_t N>
static void numbers(const JsonArray& input, double (&out)[N]) {
    if (input.Size() != N) throw std::runtime_error("Wrong number of components in experiment data");
    for (uint32_t i = 0; i < N; ++i) out[i] = input.GetNumberAt(i);
}

static winrt::hstring sha256(const std::string& bytes) {
    using namespace winrt::Windows::Security::Cryptography;
    const auto* first = reinterpret_cast<const uint8_t*>(bytes.data());
    auto input = CryptographicBuffer::CreateFromByteArray({first, first + bytes.size()});
    auto provider = Core::HashAlgorithmProvider::OpenAlgorithm(Core::HashAlgorithmNames::Sha256());
    return CryptographicBuffer::EncodeToHexString(provider.HashData(input));
}

class Module {
    HMODULE handle{};
public:
    Module(const fs::path& path, const winrt::hstring& expected) {
        const std::wstring digest(expected);
        if(digest.size()!=64 || digest.find_first_not_of(L"0123456789abcdef")!=std::wstring::npos)
            throw std::runtime_error("Invalid plugin SHA-256 identity");
        auto location = fs::absolute(path);
        if(!fs::is_regular_file(location) || sha256(read_file(location,64u<<20))!=expected) {
            wchar_t executable[32768]{};
            const auto length=GetModuleFileNameW(nullptr,executable,32768);
            if(!length || length>=32768) throw std::runtime_error("Cannot locate versioned plugin cache");
            location=fs::path(executable).parent_path()/L"plugin-cache"/digest/path.filename();
        }
        winrt::handle lock{CreateFileW(location.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr,
                                        OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
        if (!lock || sha256(read_file(location, 64u << 20)) != expected)
            throw std::runtime_error("Cannot verify published algorithm SHA-256");
        handle = LoadLibraryExW(location.c_str(), nullptr, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
        if (!handle) throw std::runtime_error("Cannot load verified plugin");
    }
    Module(const Module&) = delete;
    Module& operator=(const Module&) = delete;
    ~Module() { if (handle) FreeLibrary(handle); }
    template<class T> T optional(const char* name)const{return reinterpret_cast<T>(GetProcAddress(handle,name));}
    template<class T> T load(const char* name) const {
        auto proc = GetProcAddress(handle, name);
        if (!proc) throw std::runtime_error(std::string("Missing plugin function: ") + name);
        return reinterpret_cast<T>(proc);
    }
};

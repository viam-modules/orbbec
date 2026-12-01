#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace orbbec {

struct Resolution {
    uint32_t width{};
    uint32_t height{};

    bool operator>(const Resolution& other) const;

    std::string to_string() const;
};

struct DeviceResolution {
    std::optional<Resolution> color_resolution{};
    std::optional<Resolution> depth_resolution{};

    std::string to_string() const;
};

struct DeviceFormat {
    std::optional<std::string> color_format{};
    std::optional<std::string> depth_format{};

    std::string to_string() const;
};

}  // namespace orbbec

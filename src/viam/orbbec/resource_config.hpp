#pragma once

#include <viam/orbbec/device_properties.hpp>

#include <optional>
#include <string>

namespace orbbec {

// The native config struct for orbbec resources.
struct ObResourceConfig {
    std::string resource_name;
    std::string serial_number;
    std::optional<DeviceResolution> device_resolution;
    std::optional<DeviceFormat> device_format;

    explicit ObResourceConfig(std::string const& serial_number,
                              std::string const& resource_name,
                              std::optional<DeviceResolution> device_resolution,
                              std::optional<DeviceFormat> device_format);

    std::string to_string() const;
};

}  // namespace orbbec

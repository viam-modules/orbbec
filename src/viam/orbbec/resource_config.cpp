// Copyright 2025 Viam Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <viam/orbbec/resource_config.hpp>

#include <sstream>

namespace orbbec {

ObResourceConfig::ObResourceConfig(std::string const& serial_number,
                                   std::string const& resource_name,
                                   std::optional<DeviceResolution> device_resolution,
                                   std::optional<DeviceFormat> device_format)
    : serial_number(serial_number),
      resource_name(resource_name),
      device_resolution(device_resolution),
      device_format(std::move(device_format)) {}

std::string ObResourceConfig::to_string() const {
    std::ostringstream os;
    os << "(resource_name=" << resource_name << ", serial_number=" << serial_number;
    if (device_resolution.has_value()) {
        os << ", device_resolution=" << device_resolution->to_string();
    } else {
        os << ", device_resolution=nullopt";
    }
    if (device_format.has_value()) {
        os << ", device_format=" << device_format->to_string();
    } else {
        os << ", device_format=nullopt";
    }
    os << ")";
    return os.str();
}

}  // namespace orbbec

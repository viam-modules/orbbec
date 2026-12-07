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

#include <viam/orbbec/device_properties.hpp>

#include <sstream>

namespace orbbec {

bool Resolution::operator>(const Resolution& other) const {
    return (width > other.width) || (width == other.width && height > other.height);
}

std::string Resolution::to_string() const {
    std::ostringstream os;
    os << "(" << width << "x" << height << ")";
    return os.str();
}

std::string DeviceResolution::to_string() const {
    std::ostringstream os;
    os << "DeviceResolution(";
    if (color_resolution.has_value())
        os << "color_resolution=" << color_resolution->width << "x" << color_resolution->height;
    else
        os << "color_resolution=nullopt";
    if (depth_resolution.has_value())
        os << ", depth_resolution=" << depth_resolution->width << "x" << depth_resolution->height;
    else
        os << ", depth_resolution=nullopt";
    os << ")";
    return os.str();
}

std::string DeviceFormat::to_string() const {
    std::ostringstream os;
    os << "(";
    if (color_format.has_value())
        os << "color_format=" << *color_format;
    else
        os << "color_format=nullopt";
    if (depth_format.has_value())
        os << ", depth_format=" << *depth_format;
    else
        os << ", depth_format=nullopt";
    os << ")";
    return os.str();
}

}  // namespace orbbec

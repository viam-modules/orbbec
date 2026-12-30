#pragma once

#include <viam/orbbec/device_properties.hpp>

#include <viam/sdk/common/pose.hpp>
#include <viam/sdk/spatialmath/geometry.hpp>

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>

namespace orbbec {

struct OrbbecModelConfig {
    std::unordered_set<std::string> model_names;  // "Astra 2", "Gemini 335Le" or "Gemini 335"
    std::string viam_model_suffix;                // "astra2", "gemini_335le" or "gemini_335"
    Resolution default_color_resolution;
    Resolution default_depth_resolution;
    std::optional<std::string> firmware_url;
    std::string min_firmware_version;
    std::map<Resolution, std::set<Resolution, std::greater<Resolution>>, std::greater<Resolution>> color_to_depth_supported_resolutions;
    std::unordered_set<std::string> supported_color_formats;
    std::unordered_set<std::string> supported_depth_formats;
    std::string default_color_format;
    std::string default_depth_format;

    // Bounding box of the camera body, and the pose of that box's center. The pose is expressed
    // in the color sensor's optical frame, since that is the frame this module reports all of its
    // data in: get_properties returns the RGB intrinsics and the point cloud is depth-to-color
    // aligned. The color sensor is not centered on the body, so the box center is offset from it.
    viam::sdk::box body_box;
    viam::sdk::pose body_box_pose;

    // Get config for a device name
    static std::optional<OrbbecModelConfig> forDevice(const std::string& device_name);

    // Check if a device name is supported
    static bool isSupported(const std::string& device_name);
};

extern const OrbbecModelConfig ASTRA2_CONFIG;
extern const OrbbecModelConfig GEMINI_335LE_CONFIG;
extern const OrbbecModelConfig GEMINI_335_CONFIG;

}  // namespace orbbec

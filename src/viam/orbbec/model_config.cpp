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

#include <viam/orbbec/model_config.hpp>

#include <viam/sdk/log/logging.hpp>

#include <vector>

namespace orbbec {

// Model configurations
//
// The body_box / body_box_pose values are derived from the vendor mechanical drawings:
//   Astra 2:      https://d1cd332k3pgc17.cloudfront.net/wp-content/uploads/2023/04/ORBBEC_Datasheet_Astra-2_V1.1.pdf
//   Gemini 335Le: https://new-orbbec3d-s3.s3.amazonaws.com/wp-content/uploads/2025/03/24023151/Orbbec-Gemini-335Le-Datasheet-V1-2.pdf
//   Gemini 335:   sensor positions from Orbbec's URDF,
//                 https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_description/urdf/gemini_335_336.urdf.xacro
// Both use the optical frame convention the Gemini 335Le datasheet spells out in section 4.8:
// +X to the right, +Y down, +Z out of the lens.
//
// If a firmware_url is changed to a new version, also change min_firmware_version.
const OrbbecModelConfig ASTRA2_CONFIG{
    {"Orbbec Astra 2", "Orbbec Astra2"},                                                   // model_names
    "astra2",                                                                              // viam_model_suffix
    {1280, 720},                                                                           // default_color_resolution
    {1600, 1200},                                                                          // default_depth_resolution
    "https://orbbec-debian-repos-aws.s3.amazonaws.com/product/Astra2_Release_2.8.20.zip",  // firmware_url
    "2.8.20",                                                                              // min_firmware_version
    {{{1920, 1080}, {{1600, 1200}, {800, 600}, {400, 300}}},                               // Supported resolutions, 16:9 aspect ratio
     {{1440, 1080}, {{1600, 1200}, {800, 600}, {400, 300}}},                               // Supported resolutions, 16:9 aspect ratio
     {{1280, 720}, {{1600, 1200}, {800, 600}, {400, 300}}},                                // Supported resolutions, 16:9 aspect ratio
     {{800, 600}, {{800, 600}, {400, 300}}},                                               // Supported resolutions, 4:3 aspect ratio
     {{640, 480}, {{800, 600}, {400, 300}}},                                               // Supported resolutions, 4:3 aspect ratio
     {{640, 360}, {{800, 600}, {400, 300}}}},                                              // Supported resolutions, 4:3 aspect ratio
    {"RGB", "MJPG"},                                                                       // supported_color_formats
    {"Y16"},                                                                               // supported_depth_formats
    "MJPG",                                                                                // default_color_format
    "Y16",                                                                                 // default_depth_format
    // Body measures 144.54 x 45.35 x 38.64mm including the mounting base, which the box covers
    // because it is bolted to the camera.
    {144.54, 45.35, 38.64},  // body_box
    // x: the LDM and IR modules straddle the body symmetrically (75mm baseline), putting the body
    //    center 37.50mm from the LDM. RGB sits 56.50mm from the LDM, so the body center is 19.00mm
    //    towards the LDM from RGB.
    // y: the modules sit on the body's horizontal centerline, which is 5.47mm above the center of
    //    the box because the box also spans the mounting base hanging below the body.
    // z: assumes the optical center lies on the front glass, which is the front face of the box.
    //    Orbbec does not publish a start point offset for the Astra 2 the way it does for the
    //    Gemini 335Le, so this is out by however far the sensor sits behind the glass.
    {{19.00, 5.47, -19.32}}  // body_box_pose
};

const OrbbecModelConfig GEMINI_335LE_CONFIG{
    {"Orbbec Gemini 335Le"},                                                                  // model_names
    "gemini_335le",                                                                           // viam_model_suffix
    {1280, 800},                                                                              // default_color_resolution
    {1280, 800},                                                                              // default_depth_resolution
    "https://orbbec-debian-repos-aws.s3.amazonaws.com/product/Gemini330_Release_1.5.55.zip",  // firmware_url
    "1.5.55",                                                                                 // min_firmware_version
    {{{1280, 800}, {{1280, 800}, {848, 530}, {640, 400}, {424, 266}, {320, 200}}},            // Supported resolutions, 16:10 aspect ratio
     {{848, 530}, {{848, 530}, {640, 400}, {424, 266}, {320, 200}}},                          // 16:10 aspect ratio
     {{640, 400}, {{640, 400}, {424, 266}, {320, 200}}},                                      // 16:10 aspect ratio
     {{640, 480}, {{640, 480}}}},                                                             // 4:3 aspect ratio
    {"MJPG"},                                                                                 // supported_color_formats
    {"Y16"},                                                                                  // supported_depth_formats
    "MJPG",                                                                                   // default_color_format
    "Y16",                                                                                    // default_depth_format
    // Body measures 124.02 x 29.03 x 51.20mm. The depth is taken from the right view rather than
    // the 50mm quoted in the spec table, because the rear M12 connector protrudes 1.20mm past the
    // housing.
    {124.02, 29.03, 51.20},  // body_box
    // x: the two IR modules straddle the body symmetrically (95mm baseline), putting the body
    //    center 47.50mm from the right IR module. RGB sits 71.25mm from it, so the body center is
    //    23.75mm towards the right IR module from RGB.
    // y: the modules sit on the body's horizontal centerline and nothing hangs below the body, so
    //    the box center is on the optical axis.
    // z: datasheet section 4.9 puts the RGB start point 4.08mm behind the front glass, and the box
    //    center is half of 51.20mm behind that same glass.
    {{23.75, 0.00, -21.52}}  // body_box_pose
};

const OrbbecModelConfig GEMINI_335_CONFIG{
    {"Orbbec Gemini 335"},  // model_names
    "gemini_335",           // viam_model_suffix
    {1280, 720},            // default_color_resolution
    {848, 480},             // default_depth_resolution
    // We leave the firmware url empty because the only Gemini 330 series image we have flashed is
    // on a 335Le, and we do not know that the same file is right for the USB camera.
    std::nullopt,  // firmware_url
    // We have not found a firmware the module fails on, so every version passes the check.
    "0.0.0",                                                            // min_firmware_version
    {{{1280, 800}, {{1280, 800}, {640, 400}}},                          // Supported resolutions, 16:10 aspect ratio
     {{1280, 720}, {{1280, 720}, {848, 480}, {640, 480}, {640, 360}}},  // 16:9 color
     {{848, 480}, {{848, 480}, {640, 480}, {640, 360}}},                // 16:9 color
     {{640, 480}, {{640, 480}}},                                        // 4:3 aspect ratio
     {{640, 400}, {{640, 400}}},                                        // 16:10 aspect ratio
     {{640, 360}, {{640, 360}}}},                                       // 16:9 aspect ratio
    {"MJPG"},                                                           // supported_color_formats
    {"Y16"},                                                            // supported_depth_formats
    "MJPG",                                                             // default_color_format
    "Y16",                                                              // default_depth_format
    // Body measures 90 x 25 x 30mm.
    {90.00, 25.00, 30.00},  // body_box
    // x: the two IR modules straddle the body symmetrically (50mm baseline), putting the body
    //    center 25.00mm from the left IR module. The URDF puts RGB 14.00mm from the left IR
    //    module, so the body center is 11.00mm towards the right IR module from RGB.
    // y: the URDF puts all three modules on one horizontal line, which we take to be the body's
    //    centerline.
    // z: assumes the optical center lies on the front glass, as for the Astra 2, so this is out
    //    by however far the sensor sits behind the glass.
    {{11.00, 0.00, -15.00}}  // body_box_pose
};

namespace {
const std::vector<OrbbecModelConfig> all_model_configs = {ASTRA2_CONFIG, GEMINI_335LE_CONFIG, GEMINI_335_CONFIG};
}  // namespace

std::optional<OrbbecModelConfig> OrbbecModelConfig::forDevice(const std::string& device_name) {
    VIAM_SDK_LOG(debug) << "OrbbecModelConfig::forDevice called with device_name: '" << device_name << "'";

    std::string name = device_name;
    static const std::string playbackSuffix = "(Playback)";
    if (name.ends_with(playbackSuffix)) {
        name.erase(name.size() - playbackSuffix.size());
    }

    // Check each model config
    for (const auto& config : all_model_configs) {
        // First, try exact match on any model name in the set
        if (config.model_names.contains(name)) {
            VIAM_SDK_LOG(debug) << "Found exact match for device_name";
            return config;
        }
    }

    VIAM_SDK_LOG(debug) << "No match found for device_name";
    return std::nullopt;
}

}  // namespace orbbec

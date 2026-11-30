#pragma once

#include <string>

namespace orbbec {

// Attribute key constants shared across translation units
inline const std::string kAttrSerialNumber = "serial_number";
inline const std::string kAttrSensors = "sensors";
inline const std::string kAttrWidth = "width";
inline const std::string kAttrHeight = "height";
inline const std::string kAttrFormat = "format";

// Source name constants
inline const std::string kColorSourceName = "color";
inline const std::string kDepthSourceName = "depth";

}  // namespace orbbec

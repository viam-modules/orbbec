#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ob {

class Align;
class Config;
class Context;
class Device;
class DeviceInfo;
class Filter;
class Pipeline;
class PointCloudFilter;

}  // namespace ob

namespace orbbec {

struct ViamOBDevice {
    ~ViamOBDevice();
    std::string serialNumber{};
    std::shared_ptr<ob::Device> device{};
    bool started{};
    std::shared_ptr<ob::Pipeline> pipe{};
    std::shared_ptr<ob::PointCloudFilter> pointCloudFilter{};
    std::shared_ptr<ob::Align> align{};
    std::shared_ptr<ob::Config> config{};
    std::vector<std::shared_ptr<ob::Filter>> postProcessDepthFilters{};
    bool applyEnabledPostProcessDepthFilters{};
    bool dumpPCLFiles{};
    uint64_t lastTimestampLogTime{};
};

void startOrbbecSDK(ob::Context& ctx);
void printDeviceInfo(const std::shared_ptr<ob::DeviceInfo> info);

}  // namespace orbbec

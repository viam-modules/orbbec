#pragma once

#include <viam/orbbec/constants.hpp>
#include <viam/orbbec/device_properties.hpp>
#include <viam/orbbec/model_config.hpp>
#include <viam/orbbec/ob_device.hpp>
#include <viam/orbbec/resource_config.hpp>

#include <viam/sdk/components/camera.hpp>
#include <viam/sdk/config/resource.hpp>
#include <viam/sdk/spatialmath/geometry.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace orbbec {

// viam-server rebuilds the resource on a config change rather than calling a reconfigure method,
// so everything a reconfigure would have done lives in the constructor and destructor. The SDK
// destroys the old instance before constructing the replacement, so the destructor must leave the
// device in a state the constructor can start from.
class Orbbec final : public viam::sdk::Camera {
   public:
    Orbbec(viam::sdk::Dependencies deps, viam::sdk::ResourceConfig cfg, std::shared_ptr<ob::Context> ctx);
    ~Orbbec();
    viam::sdk::ProtoStruct do_command(const viam::sdk::ProtoStruct& command) override;
    viam::sdk::ProtoStruct get_status() override;
    image_collection get_images(std::vector<std::string> filter_source_names, const viam::sdk::ProtoStruct& extra) override;
    point_cloud get_point_cloud(std::string mime_type, const viam::sdk::ProtoStruct& extra) override;
    properties get_properties() override;
    std::vector<viam::sdk::GeometryConfig> get_geometries(const viam::sdk::ProtoStruct& extra) override;
    static std::vector<std::string> validateAstra2(viam::sdk::ResourceConfig const& cfg);
    static std::vector<std::string> validateGemini335Le(viam::sdk::ResourceConfig const& cfg);
    static std::vector<std::string> validateOrbbecModel(viam::sdk::ResourceConfig const& cfg, OrbbecModelConfig const& modelConfig);
    static const viam::sdk::Model model_astra2;
    static const viam::sdk::Model model_gemini_335le;

   private:
    std::shared_ptr<ob::Context> ob_ctx_;
    std::string firmware_version_;
    std::mutex serial_number_mu_;
    std::string serial_number_;
    std::optional<OrbbecModelConfig> model_config_;
    static std::unique_ptr<ObResourceConfig> configure(viam::sdk::Dependencies const& deps, viam::sdk::ResourceConfig const& cfg);
    static void validate_sensor(std::pair<std::string, viam::sdk::ProtoValue> const& sensor_pair, const OrbbecModelConfig& modelConfig);

    // Create a config for hardware depth-to-color alignment
    static std::shared_ptr<ob::Config> createHwD2CAlignConfig(std::shared_ptr<ob::Pipeline> pipe,
                                                              std::optional<DeviceResolution> deviceRes,
                                                              std::optional<DeviceFormat> deviceFormat,
                                                              const OrbbecModelConfig& modelConfig);
};

}  // namespace orbbec
